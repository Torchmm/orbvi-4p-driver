#include "orbvi_time_sync/adapter_core.hpp"
#include "orbvi_time_sync/node_factory.hpp"

#include "orbvi_timesync/clock_sync.hpp"
#include "orbvi_time_sync_msgs/msg/clock_model.hpp"
#include "orbvi_time_sync_msgs/msg/clock_observation.hpp"

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/header.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace orbvi::time_sync::ros2 {
namespace {

using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using diagnostic_msgs::msg::KeyValue;
using orbvi::timesync::AffineClockSync;
using orbvi::timesync::ClockDomain;
using orbvi::timesync::ClockModel;
using orbvi::timesync::EstimatorConfig;
using orbvi::timesync::Observation;
using orbvi::timesync::SyncState;
using orbvi_time_sync_msgs::msg::ClockObservation;

constexpr std::size_t kCameraCount = 4;

std::int64_t steady_now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

std::optional<ClockDomain> domain_from_wire(std::uint8_t value) noexcept {
  switch (static_cast<ClockDomain>(value)) {
    case ClockDomain::orbvi_camera:
    case ClockDomain::orbvi_imu_iio:
    case ClockDomain::orbvi_imu_sensor_ticks:
    case ClockDomain::board_monotonic:
    case ClockDomain::board_realtime:
    case ClockDomain::host_monotonic:
    case ClockDomain::host_realtime:
    case ClockDomain::gnss_utc:
    case ClockDomain::x5_sif_counter:
    case ClockDomain::board_monotonic_raw:
      return static_cast<ClockDomain>(value);
    case ClockDomain::livox_device:  // Reserved historical tags.
    case ClockDomain::livox_ptp:
    case ClockDomain::unknown: return std::nullopt;
  }
  return std::nullopt;
}

KeyValue key_value(std::string key, std::string value) {
  KeyValue output;
  output.key = std::move(key);
  output.value = std::move(value);
  return output;
}

template <typename Value>
KeyValue numeric_value(std::string key, Value value) {
  return key_value(std::move(key), std::to_string(value));
}

std::string model_key(const std::string& source_id,
                      ClockDomain source_domain) {
  return source_id + "#" +
         std::to_string(static_cast<unsigned>(source_domain));
}

}  // namespace

class TimeSyncNode final : public rclcpp::Node {
 public:
  explicit TimeSyncNode(const rclcpp::NodeOptions& options)
      : Node("orbvi_time_sync", options) {
    configure();
  }

 private:
  struct ModelEntry {
    std::string source_id;
    ClockDomain source_domain = ClockDomain::unknown;
    std::unique_ptr<AffineClockSync> estimator;
  };

  void configure() {
    const auto target_value = declare_parameter<std::int64_t>(
        "mapping.target_domain", static_cast<std::int64_t>(ClockDomain::gnss_utc));
    if (target_value <= 0 || target_value > 255 ||
        !domain_from_wire(static_cast<std::uint8_t>(target_value))) {
      throw std::invalid_argument("mapping.target_domain is invalid");
    }
    target_domain_ = *domain_from_wire(static_cast<std::uint8_t>(target_value));
    require_absolute_ =
        declare_parameter<bool>("mapping.require_absolute", true);
    estimator_config_.window_size = static_cast<std::size_t>(
        positive_parameter("mapping.window_size", 128, 2, 65536));
    estimator_config_.minimum_lock_samples = static_cast<std::size_t>(
        positive_parameter("mapping.minimum_lock_samples", 8, 2, 65536));
    if (estimator_config_.minimum_lock_samples > estimator_config_.window_size) {
      throw std::invalid_argument(
          "minimum lock samples cannot exceed the model window");
    }
    estimator_config_.maximum_absolute_drift_ppm =
        declare_parameter<double>("mapping.maximum_absolute_drift_ppm", 2000.0);
    estimator_config_.lock_p95_residual_ns = positive_parameter(
        "mapping.lock_p95_residual_ns", 1000000, 1, 1000000000);
    estimator_config_.outlier_residual_ns = positive_parameter(
        "mapping.outlier_residual_ns", 10000000, 1, 10000000000LL);
    estimator_config_.holdover_after_ns = positive_parameter(
        "mapping.holdover_after_ns", 2000000000LL, 1, 3600000000000LL);
    estimator_config_.invalid_after_ns = positive_parameter(
        "mapping.invalid_after_ns", 30000000000LL, 2, 86400000000000LL);
    if (estimator_config_.maximum_absolute_drift_ppm < 0.0 ||
        estimator_config_.invalid_after_ns <=
            estimator_config_.holdover_after_ns) {
      throw std::invalid_argument("invalid mapping drift/holdover parameters");
    }

    observation_topic_ = declare_parameter<std::string>(
        "mapping.observation_topic", "/orbvi/clock_sync/observation");
    model_topic_ = declare_parameter<std::string>(
        "mapping.model_topic", "/orbvi/clock_sync/model");
    diagnostics_input_topic_ = declare_parameter<std::string>(
        "orbvi.diagnostics_topic", "/orbvi/diagnostics");
    diagnostics_output_topic_ = declare_parameter<std::string>(
        "diagnostics.output_topic", "/orbvi/time_sync/diagnostics");
    orbvi_input_mode_ = declare_parameter<std::string>(
        "orbvi.input_stamp_mode", "r2_diagnostic_inverse");
    if (orbvi_input_mode_ != "r2_diagnostic_inverse" &&
        orbvi_input_mode_ != "source_header") {
      throw std::invalid_argument(
          "orbvi.input_stamp_mode must be r2_diagnostic_inverse or source_header");
    }
    orbvi_source_id_ =
        declare_parameter<std::string>("orbvi.source_id", "orbvi");
    const auto orbvi_domain = declare_parameter<std::int64_t>(
        "orbvi.source_domain",
        static_cast<std::int64_t>(ClockDomain::board_monotonic));
    if (orbvi_domain <= 0 || orbvi_domain > 255 ||
        !domain_from_wire(static_cast<std::uint8_t>(orbvi_domain))) {
      throw std::invalid_argument("orbvi.source_domain is invalid");
    }
    const auto legacy_orbvi_domain =
        *domain_from_wire(static_cast<std::uint8_t>(orbvi_domain));
    const auto camera_domain = declare_parameter<std::int64_t>(
        "orbvi.camera_source_domain", static_cast<std::int64_t>(legacy_orbvi_domain));
    const auto imu_domain = declare_parameter<std::int64_t>(
        "orbvi.imu_source_domain", static_cast<std::int64_t>(legacy_orbvi_domain));
    if (camera_domain <= 0 || camera_domain > 255 ||
        !domain_from_wire(static_cast<std::uint8_t>(camera_domain)) ||
        imu_domain <= 0 || imu_domain > 255 ||
        !domain_from_wire(static_cast<std::uint8_t>(imu_domain))) {
      throw std::invalid_argument("ORBVI camera/IMU source domain is invalid");
    }
    orbvi_camera_source_domain_ =
        *domain_from_wire(static_cast<std::uint8_t>(camera_domain));
    orbvi_imu_source_domain_ =
        *domain_from_wire(static_cast<std::uint8_t>(imu_domain));

    const auto input_images = string_array_parameter(
        "orbvi.input_image_topics",
        {"/orbvi/cam0/image_raw", "/orbvi/cam1/image_raw", "/orbvi/cam2/image_raw",
         "/orbvi/cam3/image_raw"});
    const auto output_images = string_array_parameter(
        "orbvi.output_image_topics",
        {"/orbvi/time_sync/cam0/image_raw", "/orbvi/time_sync/cam1/image_raw",
         "/orbvi/time_sync/cam2/image_raw", "/orbvi/time_sync/cam3/image_raw"});
    if (input_images.size() != kCameraCount || output_images.size() != kCameraCount) {
      throw std::invalid_argument("ORBVI camera topic arrays must contain four items");
    }

    const auto sensor_depth = static_cast<std::size_t>(
        positive_parameter("qos.sensor_depth", 5, 1, 65536));
    auto sensor_qos = rclcpp::SensorDataQoS();
    sensor_qos.keep_last(sensor_depth);
    sensor_qos.best_effort();
    for (std::size_t camera = 0; camera < kCameraCount; ++camera) {
      image_publishers_[camera] = create_publisher<sensor_msgs::msg::Image>(
          output_images[camera], sensor_qos);
      const auto image_stream = output_images[camera];
      image_subscriptions_[camera] = create_subscription<sensor_msgs::msg::Image>(
          input_images[camera], sensor_qos,
          [this, camera, image_stream](sensor_msgs::msg::Image::SharedPtr message) {
            republish_orbvi(message, image_publishers_[camera], image_stream,
                            orbvi_camera_source_domain_);
          });
    }

    const auto input_imu = declare_parameter<std::string>(
        "orbvi.input_imu_topic", "/orbvi/imu0");
    const auto output_imu = declare_parameter<std::string>(
        "orbvi.output_imu_topic", "/orbvi/time_sync/imu0");
    auto imu_qos = sensor_qos;
    imu_qos.reliable();
    imu_publisher_ =
        create_publisher<sensor_msgs::msg::Imu>(output_imu, imu_qos);
    imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
        input_imu, imu_qos,
        [this, output_imu](sensor_msgs::msg::Imu::SharedPtr message) {
          republish_orbvi(message, imu_publisher_, output_imu,
                          orbvi_imu_source_domain_);
        });

    observation_subscription_ = create_subscription<ClockObservation>(
        observation_topic_, rclcpp::QoS(100).reliable(),
        [this](ClockObservation::SharedPtr observation) {
          on_observation(*observation);
        });
    model_publisher_ =
        create_publisher<orbvi_time_sync_msgs::msg::ClockModel>(
            model_topic_, rclcpp::QoS(20).reliable().transient_local());
    diagnostic_subscription_ = create_subscription<DiagnosticArray>(
        diagnostics_input_topic_, rclcpp::QoS(10).reliable(),
        [this](DiagnosticArray::SharedPtr diagnostics) {
          std::lock_guard<std::mutex> lock(recoverer_mutex_);
          std::string error;
          recoverer_.update(*diagnostics, error);
        });
    diagnostic_publisher_ = create_publisher<DiagnosticArray>(
        diagnostics_output_topic_, rclcpp::QoS(10).reliable());
    const auto diagnostic_ms = positive_parameter(
        "diagnostics.period_ms", 1000, 100, 60000);
    diagnostic_timer_ = create_wall_timer(
        std::chrono::milliseconds(diagnostic_ms),
        [this] { publish_diagnostics_and_tick(); });
  }

  std::int64_t positive_parameter(const std::string& name,
                                  std::int64_t default_value,
                                  std::int64_t minimum,
                                  std::int64_t maximum) {
    const auto value = declare_parameter<std::int64_t>(name, default_value);
    if (value < minimum || value > maximum) {
      throw std::invalid_argument(name + " is outside its valid range");
    }
    return value;
  }

  std::vector<std::string> string_array_parameter(
      const std::string& name, std::vector<std::string> defaults) {
    auto value = declare_parameter<std::vector<std::string>>(name, defaults);
    for (const auto& item : value) {
      if (item.empty()) throw std::invalid_argument(name + " contains an empty topic");
    }
    return value;
  }

  void on_observation(const ClockObservation& message) {
    const auto source = domain_from_wire(message.source_domain);
    const auto target = domain_from_wire(message.target_domain);
    if (message.source_id.empty() || !source || !target ||
        *target != target_domain_ || message.session_id == 0) {
      ++observation_rejections_;
      return;
    }
    orbvi_time_sync_msgs::msg::ClockModel published;
    {
      std::lock_guard<std::mutex> lock(models_mutex_);
      const auto key = model_key(message.source_id, *source);
      auto found = models_.find(key);
      if (found == models_.end()) {
        ModelEntry entry;
        entry.source_id = message.source_id;
        entry.source_domain = *source;
        entry.estimator = std::make_unique<AffineClockSync>(
            *source, target_domain_, estimator_config_);
        found = models_.emplace(key, std::move(entry)).first;
      }
      auto& estimator = *found->second.estimator;
      const auto before = estimator.snapshot();
      if (message.reset || before.session_id != message.session_id) {
        estimator.reset(message.session_id, message.receive_monotonic_ns);
      }
      Observation observation;
      observation.sensor_time_ns = message.source_time_ns;
      observation.global_time_ns = message.target_time_ns;
      observation.receive_monotonic_ns = message.receive_monotonic_ns;
      observation.uncertainty_ns = message.uncertainty_ns;
      observation.sequence = message.sequence;
      observation.session_id = message.session_id;
      observation.global_time_is_absolute = message.target_is_absolute;
      std::string error;
      if (!estimator.observe(observation, error)) ++observation_rejections_;
      published = model_message(found->second.source_id, estimator.snapshot());
    }
    model_publisher_->publish(std::move(published));
  }

  orbvi_time_sync_msgs::msg::ClockModel model_message(
      const std::string& source_id, const ClockModel& model) const {
    orbvi_time_sync_msgs::msg::ClockModel output;
    output.source_id = source_id;
    output.source_domain = static_cast<std::uint8_t>(model.source_domain);
    output.target_domain = static_cast<std::uint8_t>(model.target_domain);
    output.state = static_cast<std::uint8_t>(model.state);
    output.version = model.version;
    output.session_id = model.session_id;
    output.scale = model.scale;
    output.offset_ns = model.offset_ns;
    output.drift_ppm = model.drift_ppm;
    output.accepted_observations = model.accepted_observations;
    output.rejected_observations = model.rejected_observations;
    output.reset_count = model.reset_count;
    output.absolute_time_valid = model.absolute_time_valid;
    output.last_observation_monotonic_ns =
        model.last_observation_monotonic_ns;
    output.residual_samples = model.residuals.samples;
    output.residual_mean_ns = model.residuals.mean_ns;
    output.residual_standard_deviation_ns =
        model.residuals.standard_deviation_ns;
    output.residual_p95_absolute_ns = model.residuals.p95_absolute_ns;
    output.residual_p99_absolute_ns = model.residuals.p99_absolute_ns;
    output.residual_maximum_absolute_ns =
        model.residuals.maximum_absolute_ns;
    output.status = model.status;
    return output;
  }

  std::optional<std::int64_t> map_time(const std::string& source_id,
                                       ClockDomain source_domain,
                                       std::int64_t source_time_ns,
                                       std::string& error) {
    std::lock_guard<std::mutex> lock(models_mutex_);
    const auto found = models_.find(model_key(source_id, source_domain));
    if (found == models_.end()) {
      error = "no clock model for source";
      return std::nullopt;
    }
    const auto model = found->second.estimator->snapshot();
    if (model.state != SyncState::locked && model.state != SyncState::holdover) {
      error = "clock model is not LOCKED/HOLDOVER";
      return std::nullopt;
    }
    if (require_absolute_ && !model.absolute_time_valid) {
      error = "clock model is not trusted absolute time";
      return std::nullopt;
    }
    const auto mapped = found->second.estimator->map(source_time_ns);
    if (!mapped) error = "clock mapping rejected source timestamp";
    else error.clear();
    return mapped;
  }

  template <typename Message>
  void republish_orbvi(
      const std::shared_ptr<Message>& input,
      const std::shared_ptr<rclcpp::Publisher<Message>>& publisher,
      const std::string& stream, ClockDomain source_domain) {
    republish_source(input, publisher, stream, orbvi_source_id_,
                     source_domain, true);
  }

  template <typename Message>
  void republish_source(
      const std::shared_ptr<Message>& input,
      const std::shared_ptr<rclcpp::Publisher<Message>>& publisher,
      const std::string& stream, const std::string& source_id,
      ClockDomain source_domain, bool is_orbvi) {
    std::int64_t source_time = 0;
    if (!stamp_to_nanoseconds(input->header.stamp.sec,
                              input->header.stamp.nanosec, source_time)) {
      ++mapping_drops_;
      return;
    }
    if (is_orbvi && orbvi_input_mode_ == "r2_diagnostic_inverse") {
      std::lock_guard<std::mutex> lock(recoverer_mutex_);
      std::string error;
      const auto recovered = recoverer_.recover(source_time, error);
      if (!recovered) {
        ++mapping_drops_;
        return;
      }
      source_time = *recovered;
    }
    std::string error;
    const auto mapped = map_time(source_id, source_domain, source_time, error);
    if (!mapped) {
      ++mapping_drops_;
      return;
    }
    {
      std::lock_guard<std::mutex> lock(gate_mutex_);
      if (!gate_.accept(stream, *mapped)) {
        ++nonmonotonic_drops_;
        return;
      }
    }
    auto output = *input;
    if (!nanoseconds_to_stamp(*mapped, output.header.stamp.sec,
                              output.header.stamp.nanosec)) {
      ++mapping_drops_;
      return;
    }
    publisher->publish(std::move(output));
    ++published_;
  }

  void publish_diagnostics_and_tick() {
    const auto now = steady_now_ns();
    std::vector<std::pair<std::string, ClockModel>> models;
    std::vector<orbvi_time_sync_msgs::msg::ClockModel> messages;
    {
      std::lock_guard<std::mutex> lock(models_mutex_);
      for (auto& item : models_) {
        item.second.estimator->tick(now);
        const auto model = item.second.estimator->snapshot();
        models.emplace_back(item.second.source_id, model);
        messages.push_back(model_message(item.second.source_id, model));
      }
    }
    for (auto& message : messages) model_publisher_->publish(std::move(message));

    DiagnosticArray array;
    array.header.stamp = now_ros_stamp();
    DiagnosticStatus summary;
    summary.name = "orbvi_time_sync/summary";
    summary.hardware_id = "ORBVI-4P+Mid-360S";
    bool usable = false;
    bool absolute = false;
    for (const auto& item : models) {
      usable = usable || item.second.state == SyncState::locked ||
               item.second.state == SyncState::holdover;
      absolute = absolute || item.second.absolute_time_valid;
    }
    summary.level = !usable || (require_absolute_ && !absolute)
                        ? DiagnosticStatus::WARN
                        : DiagnosticStatus::OK;
    summary.message = !usable
                          ? "no usable clock model; synchronized output suppressed"
                          : (require_absolute_ && !absolute
                                 ? "no trusted absolute model; output suppressed"
                                 : "time adapter active");
    summary.values = {
        key_value("target_domain", orbvi::timesync::to_string(target_domain_)),
        numeric_value("require_absolute", require_absolute_ ? 1 : 0),
        numeric_value("published", published_.load()),
        numeric_value("mapping_drops", mapping_drops_.load()),
        numeric_value("nonmonotonic_drops", nonmonotonic_drops_.load()),
        numeric_value("observation_rejections",
                      observation_rejections_.load())};
    array.status.push_back(std::move(summary));

    {
      std::lock_guard<std::mutex> lock(recoverer_mutex_);
      const auto recovered = recoverer_.snapshot();
      DiagnosticStatus status;
      status.name = "orbvi_time_sync/r2_inverse";
      status.hardware_id = "ORBVI-4P";
      status.level = orbvi_input_mode_ == "source_header" ||
                             (recovered.valid && recovered.ready)
                         ? DiagnosticStatus::OK
                         : DiagnosticStatus::WARN;
      status.message = orbvi_input_mode_ == "source_header"
                           ? "source_header mode; r2 inversion bypassed"
                           : (recovered.valid && recovered.ready
                                  ? "r2 header inversion ready"
                                  : recovered.error);
      status.values = {
          key_value("mode", orbvi_input_mode_),
          numeric_value("version", recovered.version),
          numeric_value("producer_start_monotonic_ns",
                        recovered.producer_start_monotonic_ns),
          numeric_value("board_to_host_steady_offset_ns",
                        recovered.board_to_host_steady_offset_ns),
          numeric_value("ros_to_host_steady_offset_ns",
                        recovered.ros_to_host_steady_offset_ns)};
      array.status.push_back(std::move(status));
    }
    for (const auto& item : models) {
      const auto& model = item.second;
      DiagnosticStatus status;
      status.name = "orbvi_time_sync/model/" + item.first;
      status.hardware_id = item.first;
      status.level = model.state == SyncState::invalid
                         ? DiagnosticStatus::ERROR
                         : ((model.state == SyncState::locked &&
                             (!require_absolute_ || model.absolute_time_valid))
                                ? DiagnosticStatus::OK
                                : DiagnosticStatus::WARN);
      status.message = model.status;
      status.values = {
          key_value("state", orbvi::timesync::to_string(model.state)),
          key_value("source_domain",
                    orbvi::timesync::to_string(model.source_domain)),
          key_value("target_domain",
                    orbvi::timesync::to_string(model.target_domain)),
          numeric_value("session_id", model.session_id),
          numeric_value("version", model.version),
          numeric_value("absolute_time_valid",
                        model.absolute_time_valid ? 1 : 0),
          numeric_value("scale", model.scale),
          numeric_value("offset_ns", model.offset_ns),
          numeric_value("drift_ppm", model.drift_ppm),
          numeric_value("residual_mean_ns", model.residuals.mean_ns),
          numeric_value("residual_stddev_ns",
                        model.residuals.standard_deviation_ns),
          numeric_value("residual_p95_abs_ns",
                        model.residuals.p95_absolute_ns),
          numeric_value("residual_p99_abs_ns",
                        model.residuals.p99_absolute_ns),
          numeric_value("residual_max_abs_ns",
                        model.residuals.maximum_absolute_ns)};
      array.status.push_back(std::move(status));
    }
    diagnostic_publisher_->publish(std::move(array));
  }

  builtin_interfaces::msg::Time now_ros_stamp() const {
    const auto now = get_clock()->now().nanoseconds();
    builtin_interfaces::msg::Time stamp;
    if (!nanoseconds_to_stamp(now, stamp.sec, stamp.nanosec)) {
      return builtin_interfaces::msg::Time();
    }
    return stamp;
  }

  EstimatorConfig estimator_config_;
  ClockDomain target_domain_ = ClockDomain::gnss_utc;
  ClockDomain orbvi_camera_source_domain_ = ClockDomain::board_monotonic;
  ClockDomain orbvi_imu_source_domain_ = ClockDomain::board_monotonic;
  bool require_absolute_ = true;
  std::string observation_topic_;
  std::string model_topic_;
  std::string diagnostics_input_topic_;
  std::string diagnostics_output_topic_;
  std::string orbvi_input_mode_;
  std::string orbvi_source_id_;

  std::mutex models_mutex_;
  std::map<std::string, ModelEntry> models_;
  std::mutex recoverer_mutex_;
  OrbviHeaderRecoverer recoverer_;
  std::mutex gate_mutex_;
  MonotonicStampGate gate_;

  rclcpp::Subscription<ClockObservation>::SharedPtr observation_subscription_;
  rclcpp::Publisher<orbvi_time_sync_msgs::msg::ClockModel>::SharedPtr
      model_publisher_;
  rclcpp::Subscription<DiagnosticArray>::SharedPtr diagnostic_subscription_;
  rclcpp::Publisher<DiagnosticArray>::SharedPtr diagnostic_publisher_;
  rclcpp::TimerBase::SharedPtr diagnostic_timer_;

  std::array<rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr,
             kCameraCount>
      image_subscriptions_;
  std::array<rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr,
             kCameraCount>
      image_publishers_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;

  std::atomic<std::uint64_t> published_{0};
  std::atomic<std::uint64_t> mapping_drops_{0};
  std::atomic<std::uint64_t> nonmonotonic_drops_{0};
  std::atomic<std::uint64_t> observation_rejections_{0};
};

std::shared_ptr<rclcpp::Node> make_time_sync_node(
    const rclcpp::NodeOptions& options) {
  return std::make_shared<TimeSyncNode>(options);
}

}  // namespace orbvi::time_sync::ros2

#ifndef ORBVI_TIME_SYNC_NO_MAIN
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(orbvi::time_sync::ros2::make_time_sync_node());
  } catch (const std::exception& error) {
    std::cerr << "orbvi_time_sync_node: " << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
#endif
