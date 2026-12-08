#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <orbvi_usb_msgs/msg/four_camera_group.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

namespace {

using Group = orbvi_usb_msgs::msg::FourCameraGroup;
using diagnostic_msgs::msg::DiagnosticStatus;

diagnostic_msgs::msg::KeyValue value(std::string key, std::uint64_t number) {
  diagnostic_msgs::msg::KeyValue output;
  output.key = std::move(key);
  output.value = std::to_string(number);
  return output;
}

diagnostic_msgs::msg::KeyValue text(std::string key, std::string content) {
  diagnostic_msgs::msg::KeyValue output;
  output.key = std::move(key);
  output.value = std::move(content);
  return output;
}

bool same_stamp(const builtin_interfaces::msg::Time& left,
                const builtin_interfaces::msg::Time& right) {
  return left.sec == right.sec && left.nanosec == right.nanosec;
}

std::uint64_t stamp_ns(const builtin_interfaces::msg::Time& stamp) {
  if (stamp.sec < 0) return 0;
  return static_cast<std::uint64_t>(stamp.sec) * 1000000000ULL +
         stamp.nanosec;
}

std::uint64_t span_ns(const std::array<std::uint64_t, 4>& timestamps) {
  const auto limits = std::minmax_element(timestamps.begin(), timestamps.end());
  return *limits.second - *limits.first;
}

std::int64_t signed_delta(std::uint64_t value, std::uint64_t reference) {
  const auto magnitude = value >= reference ? value - reference : reference - value;
  const auto bounded = std::min<std::uint64_t>(
      magnitude, static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max()));
  return value >= reference ? static_cast<std::int64_t>(bounded)
                            : -static_cast<std::int64_t>(bounded);
}

std::string selected_source_name(std::uint8_t source) {
  if (source == Group::SELECTED_TIME_SOURCE_DEVICE_SYNC) return "DEVICE_SYNC";
  if (source == Group::SELECTED_TIME_SOURCE_HOST_FALLBACK) return "HOST_FALLBACK";
  if (source == Group::SELECTED_TIME_SOURCE_BOARD_CLOCK) return "BOARD_CLOCK";
  if (source == Group::SELECTED_TIME_SOURCE_HOST_MAPPED) return "HOST_MAPPED";
  return "UNKNOWN";
}

std::string sync_state_name(std::uint8_t state) {
  switch (state) {
    case Group::SYNC_STATE_UNSYNCED: return "UNSYNCED";
    case Group::SYNC_STATE_PPS_LOCKED_SIMULATED: return "PPS_LOCKED_SIMULATED";
    case Group::SYNC_STATE_UTC_LOCKED: return "UTC_LOCKED";
    case Group::SYNC_STATE_HOLDOVER: return "HOLDOVER";
    case Group::SYNC_STATE_INVALID: return "INVALID";
    default: return "UNKNOWN";
  }
}

std::uint64_t percentile(std::vector<std::uint64_t> values, double fraction) {
  if (values.empty()) return 0;
  std::sort(values.begin(), values.end());
  const auto index = static_cast<std::size_t>(
      std::min<double>(values.size() - 1, fraction * (values.size() - 1)));
  return values[index];
}

std::string session_string(const std::array<std::uint8_t, 16>& session) {
  std::ostringstream output;
  output << std::hex << std::setfill('0');
  for (const auto byte : session) {
    output << std::setw(2) << static_cast<unsigned>(byte);
  }
  return output.str();
}

class FourCameraGroupAudit final : public rclcpp::Node {
 public:
  FourCameraGroupAudit() : Node("orbvi_four_camera_group_audit") {
    const auto topic = declare_parameter<std::string>(
        "topic", "/orbvi/four_camera_group");
    const auto reliability =
        declare_parameter<std::string>("reliability", "best_effort");
    const auto depth = declare_parameter<std::int64_t>("depth", 2);
    summary_path_ = declare_parameter<std::string>("summary_path", "");
    timestamp_csv_path_ =
        declare_parameter<std::string>("timestamp_csv_path", "");
    const auto threshold_ns =
        declare_parameter<std::int64_t>("sync_threshold_ns", 1000000);
    if (topic.empty() || (reliability != "best_effort" &&
                          reliability != "reliable") ||
        depth <= 0 || depth > 64 || threshold_ns <= 0) {
      throw std::invalid_argument(
          "invalid topic/reliability/depth/sync_threshold_ns parameter");
    }
    reliability_ = reliability;
    depth_ = static_cast<std::size_t>(depth);
    sync_threshold_ns_ = static_cast<std::uint64_t>(threshold_ns);
    if (!timestamp_csv_path_.empty()) {
      timestamp_csv_.rdbuf()->pubsetbuf(timestamp_csv_buffer_.data(),
                                        timestamp_csv_buffer_.size());
      timestamp_csv_.open(timestamp_csv_path_, std::ios::out | std::ios::trunc);
      if (!timestamp_csv_) {
        throw std::runtime_error("cannot open timestamp CSV: " +
                                 timestamp_csv_path_);
      }
      timestamp_csv_
          << "host_receive_ros_ns,host_receive_steady_ns,group_sequence,boot_id,"
             "session_id,group_stamp_ns,group_period_ns,"
             "cam0_image_stamp_ns,cam1_image_stamp_ns,cam2_image_stamp_ns,"
             "cam3_image_stamp_ns,image_stamp_span_ns,image_stamp_within_1ms,"
             "cam0_raw_timestamp_ns,cam1_raw_timestamp_ns,cam2_raw_timestamp_ns,"
             "cam3_raw_timestamp_ns,raw_cam1_minus_cam0_ns,"
             "raw_cam2_minus_cam0_ns,raw_cam3_minus_cam0_ns,raw_span_ns,"
             "raw_within_1ms,cam0_synchronized_timestamp_ns,"
             "cam1_synchronized_timestamp_ns,cam2_synchronized_timestamp_ns,"
             "cam3_synchronized_timestamp_ns,synchronized_span_ns,"
             "synchronized_within_1ms,cam0_exposure_duration_us,"
             "cam1_exposure_duration_us,cam2_exposure_duration_us,"
             "cam3_exposure_duration_us,cam0_exposure_valid,"
             "cam1_exposure_valid,cam2_exposure_valid,cam3_exposure_valid,"
             "selected_time_source,sync_state,"
             "clock_domain,device_time_source,sync_generation,sync_age_ms,"
             "estimated_error_ns,absolute_time_valid,"
             "sensor_time_mapping_valid,sequence_gap_before\n";
    }
    auto qos = rclcpp::QoS(rclcpp::KeepLast(depth_));
    if (reliability == "reliable") {
      qos.reliable();
    } else {
      qos.best_effort();
    }
    subscription_ = create_subscription<Group>(
        topic, qos, [this](Group::ConstSharedPtr message) { receive(*message); });
    diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        "/orbvi/diagnostics", rclcpp::QoS(10).reliable());
    timer_ = create_wall_timer(std::chrono::seconds(1),
                               [this] { publish_diagnostic(); });
  }

  ~FourCameraGroupAudit() override { write_summary(); }

 private:
  bool validate(const Group& message, std::string& error) const {
    const bool device_sync =
        message.selected_time_source == Group::SELECTED_TIME_SOURCE_DEVICE_SYNC;
    if (device_sync &&
        (!message.absolute_time_valid || !message.sensor_time_mapping_valid ||
         message.sync_state != Group::SYNC_STATE_UTC_LOCKED)) {
      error = "DEVICE_SYNC without trusted UTC mapping";
      return false;
    }
    for (std::size_t camera = 0; camera < message.images.size(); ++camera) {
      const auto& image = message.images[camera];
      const auto expected = static_cast<std::uint64_t>(image.step) * image.height;
      if (!same_stamp(image.header.stamp, message.header.stamp) ||
          image.width == 0 || image.height == 0 || image.step == 0 ||
          image.data.size() != expected) {
        error = "incomplete camera member or inconsistent group stamp";
        return false;
      }
    }
    error.clear();
    return true;
  }

  void receive(const Group& message) {
    const auto now_ns = get_clock()->now().nanoseconds();
    const auto steady_now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    std::lock_guard<std::mutex> lock(mutex_);
    ++received_;
    std::string error;
    if (!validate(message, error)) {
      ++invalid_;
      last_error_ = std::move(error);
      return;
    }
    ++valid_;
    std::uint64_t sequence_gap = 0;
    if (valid_ == 1U) {
      first_sequence_ = message.group_sequence;
      first_receive_steady_ns_ = steady_now_ns;
    }
    last_receive_steady_ns_ = steady_now_ns;
    if (message.selected_time_source == Group::SELECTED_TIME_SOURCE_DEVICE_SYNC) {
      ++device_sync_;
    } else if (message.selected_time_source == Group::SELECTED_TIME_SOURCE_HOST_MAPPED) {
      ++host_mapped_;
    } else if (message.selected_time_source == Group::SELECTED_TIME_SOURCE_BOARD_CLOCK) {
      ++board_clock_;
    } else if (message.selected_time_source == Group::SELECTED_TIME_SOURCE_HOST_FALLBACK) {
      ++host_fallback_;
    }
    const auto session = session_string(message.session_id);
    if (have_sequence_ && session == last_session_ &&
        message.boot_id == last_boot_id_) {
      if (message.group_sequence > last_sequence_ + 1U) {
        sequence_gap = message.group_sequence - last_sequence_ - 1U;
        sequence_gaps_ += sequence_gap;
      } else if (message.group_sequence <= last_sequence_) {
        ++sequence_reorders_;
      }
    } else if (have_sequence_) {
      ++session_transitions_;
    }
    have_sequence_ = true;
    last_sequence_ = message.group_sequence;
    last_session_ = session;
    last_boot_id_ = message.boot_id;
    record_timestamps(message, session, now_ns, steady_now_ns, sequence_gap);
    const auto stamp_ns = rclcpp::Time(message.header.stamp).nanoseconds();
    if (now_ns >= stamp_ns) {
      const auto latency = static_cast<std::uint64_t>(now_ns - stamp_ns);
      latency_total_ns_ += latency;
      latency_max_ns_ = std::max(latency_max_ns_, latency);
      ++latency_samples_;
    } else {
      ++negative_latency_;
    }
  }

  void record_timestamps(const Group& message, const std::string& session,
                         std::int64_t receive_ros_ns,
                         std::int64_t receive_steady_ns,
                         std::uint64_t sequence_gap) {
    if (!timestamp_csv_) return;
    std::array<std::uint64_t, 4> image_stamps{};
    for (std::size_t camera = 0; camera < image_stamps.size(); ++camera) {
      image_stamps[camera] = stamp_ns(message.images[camera].header.stamp);
    }
    const auto image_span = span_ns(image_stamps);
    const auto raw_span = span_ns(message.raw_timestamp_ns);
    const bool synchronized_available = std::all_of(
        message.synchronized_timestamp_ns.begin(),
        message.synchronized_timestamp_ns.end(),
        [](std::uint64_t value) { return value != 0; });
    const auto synchronized_span = synchronized_available
                                       ? span_ns(message.synchronized_timestamp_ns)
                                       : 0U;
    const auto group_stamp = stamp_ns(message.header.stamp);
    const auto group_period = have_group_stamp_ && group_stamp >= last_group_stamp_ns_
                                  ? group_stamp - last_group_stamp_ns_
                                  : 0U;
    last_group_stamp_ns_ = group_stamp;
    have_group_stamp_ = true;

    image_stamp_spans_.push_back(image_span);
    raw_spans_.push_back(raw_span);
    image_stamp_span_max_ns_ = std::max(image_stamp_span_max_ns_, image_span);
    raw_span_max_ns_ = std::max(raw_span_max_ns_, raw_span);
    if (image_span > sync_threshold_ns_) ++image_stamp_over_threshold_;
    if (raw_span > sync_threshold_ns_) ++raw_over_threshold_;
    if (synchronized_available) {
      synchronized_spans_.push_back(synchronized_span);
      synchronized_span_max_ns_ =
          std::max(synchronized_span_max_ns_, synchronized_span);
      if (synchronized_span > sync_threshold_ns_) {
        ++synchronized_over_threshold_;
      }
    }

    timestamp_csv_ << receive_ros_ns << ',' << receive_steady_ns << ','
                   << message.group_sequence << ',' << message.boot_id << ','
                   << session << ',' << group_stamp << ',';
    if (group_period != 0) timestamp_csv_ << group_period;
    for (const auto value : image_stamps) timestamp_csv_ << ',' << value;
    timestamp_csv_ << ',' << image_span << ','
                   << (image_span <= sync_threshold_ns_ ? 1 : 0);
    for (const auto value : message.raw_timestamp_ns) timestamp_csv_ << ',' << value;
    timestamp_csv_ << ',' << signed_delta(message.raw_timestamp_ns[1],
                                           message.raw_timestamp_ns[0])
                   << ',' << signed_delta(message.raw_timestamp_ns[2],
                                           message.raw_timestamp_ns[0])
                   << ',' << signed_delta(message.raw_timestamp_ns[3],
                                           message.raw_timestamp_ns[0])
                   << ',' << raw_span << ','
                   << (raw_span <= sync_threshold_ns_ ? 1 : 0);
    for (const auto value : message.synchronized_timestamp_ns) {
      timestamp_csv_ << ',';
      if (value != 0) timestamp_csv_ << value;
    }
    timestamp_csv_ << ',';
    if (synchronized_available) timestamp_csv_ << synchronized_span;
    timestamp_csv_ << ',';
    if (synchronized_available) {
      timestamp_csv_ << (synchronized_span <= sync_threshold_ns_ ? 1 : 0);
    }
    for (const auto value : message.exposure_duration_us) {
      timestamp_csv_ << ',' << value;
    }
    for (const auto value : message.exposure_duration_valid) {
      timestamp_csv_ << ',' << (value ? 1 : 0);
    }
    timestamp_csv_ << ',' << selected_source_name(message.selected_time_source)
                   << ',' << sync_state_name(message.sync_state) << ','
                   << static_cast<unsigned>(message.clock_domain) << ','
                   << static_cast<unsigned>(message.device_time_source) << ','
                   << message.sync_generation << ',' << message.sync_age_ms << ','
                   << message.estimated_error_ns << ','
                   << (message.absolute_time_valid ? 1 : 0) << ','
                   << (message.sensor_time_mapping_valid ? 1 : 0) << ','
                   << sequence_gap << '\n';
    ++timestamp_rows_;
    if (timestamp_rows_ % 30U == 0U) timestamp_csv_.flush();
  }

  void publish_diagnostic() {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = now();
    DiagnosticStatus status;
    status.name = "orbvi_4p_driver/four_camera_group_subscriber";
    status.hardware_id = "ORBVI-4P";
    {
      std::lock_guard<std::mutex> lock(mutex_);
      status.level = invalid_ == 0 && sequence_reorders_ == 0
                         ? DiagnosticStatus::OK
                         : DiagnosticStatus::ERROR;
      status.message = received_ == 0
                           ? "waiting for complete four-camera groups"
                           : (invalid_ == 0 ? "complete atomic groups received"
                                            : last_error_);
      status.values = {
          text("qos_reliability", reliability_), value("qos_depth", depth_),
          value("groups_received", received_), value("groups_valid", valid_),
          value("groups_invalid", invalid_), value("group_sequence_gaps", sequence_gaps_),
          value("group_sequence_reorders", sequence_reorders_),
          value("first_group_sequence", first_sequence_),
          value("last_group_sequence", last_sequence_),
          value("session_transitions", session_transitions_),
          value("host_fallback_groups", host_fallback_),
          value("host_mapped_groups", host_mapped_),
          value("board_clock_groups", board_clock_),
          value("device_sync_groups", device_sync_),
          value("latency_samples", latency_samples_),
          value("latency_mean_ns", latency_samples_ == 0
                                       ? 0
                                       : latency_total_ns_ / latency_samples_),
          value("latency_max_ns", latency_max_ns_),
          value("negative_latency_samples", negative_latency_)};
    }
    array.status.push_back(std::move(status));
    diagnostics_->publish(std::move(array));
  }

  void write_summary() noexcept {
    if (summary_path_.empty()) return;
    try {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto receive_span_ns =
          last_receive_steady_ns_ >= first_receive_steady_ns_
              ? static_cast<std::uint64_t>(last_receive_steady_ns_ -
                                           first_receive_steady_ns_)
              : 0U;
      const auto expected_groups = valid_ + sequence_gaps_;
      const auto delivery_ratio = expected_groups == 0
                                      ? 0.0
                                      : static_cast<double>(valid_) /
                                            static_cast<double>(expected_groups);
      const auto receive_rate_hz = valid_ <= 1U || receive_span_ns == 0U
                                       ? 0.0
                                       : static_cast<double>(valid_ - 1U) * 1e9 /
                                             static_cast<double>(receive_span_ns);
      std::ofstream output(summary_path_, std::ios::trunc);
      output << "{\n"
             << "  \"groups_received\": " << received_ << ",\n"
             << "  \"groups_valid\": " << valid_ << ",\n"
             << "  \"groups_invalid\": " << invalid_ << ",\n"
             << "  \"group_sequence_gaps\": " << sequence_gaps_ << ",\n"
             << "  \"group_sequence_reorders\": " << sequence_reorders_ << ",\n"
             << "  \"first_group_sequence\": " << first_sequence_ << ",\n"
             << "  \"last_group_sequence\": " << last_sequence_ << ",\n"
             << "  \"receive_span_ns\": " << receive_span_ns << ",\n"
             << "  \"receive_rate_hz\": " << receive_rate_hz << ",\n"
             << "  \"delivery_ratio\": " << delivery_ratio << ",\n"
             << "  \"session_transitions\": " << session_transitions_ << ",\n"
             << "  \"host_fallback_groups\": " << host_fallback_ << ",\n"
             << "  \"host_mapped_groups\": " << host_mapped_ << ",\n"
             << "  \"board_clock_groups\": " << board_clock_ << ",\n"
             << "  \"device_sync_groups\": " << device_sync_ << ",\n"
             << "  \"timestamp_csv_rows\": " << timestamp_rows_ << ",\n"
             << "  \"sync_threshold_ns\": " << sync_threshold_ns_ << ",\n"
             << "  \"image_stamp_span_p95_ns\": "
             << percentile(image_stamp_spans_, 0.95) << ",\n"
             << "  \"image_stamp_span_p99_ns\": "
             << percentile(image_stamp_spans_, 0.99) << ",\n"
             << "  \"image_stamp_span_max_ns\": "
             << image_stamp_span_max_ns_ << ",\n"
             << "  \"image_stamp_spans_over_threshold\": "
             << image_stamp_over_threshold_ << ",\n"
             << "  \"raw_timestamp_span_p95_ns\": "
             << percentile(raw_spans_, 0.95) << ",\n"
             << "  \"raw_timestamp_span_p99_ns\": "
             << percentile(raw_spans_, 0.99) << ",\n"
             << "  \"raw_timestamp_span_max_ns\": " << raw_span_max_ns_ << ",\n"
             << "  \"raw_timestamp_spans_over_threshold\": "
             << raw_over_threshold_ << ",\n"
             << "  \"synchronized_timestamp_samples\": "
             << synchronized_spans_.size() << ",\n"
             << "  \"synchronized_timestamp_span_p95_ns\": "
             << percentile(synchronized_spans_, 0.95) << ",\n"
             << "  \"synchronized_timestamp_span_p99_ns\": "
             << percentile(synchronized_spans_, 0.99) << ",\n"
             << "  \"synchronized_timestamp_span_max_ns\": "
             << synchronized_span_max_ns_ << ",\n"
             << "  \"synchronized_timestamp_spans_over_threshold\": "
             << synchronized_over_threshold_ << ",\n"
             << "  \"latency_mean_ns\": "
             << (latency_samples_ == 0 ? 0 : latency_total_ns_ / latency_samples_)
             << ",\n"
             << "  \"latency_max_ns\": " << latency_max_ns_ << "\n}\n";
    } catch (...) {
    }
  }

  std::mutex mutex_;
  std::uint64_t received_ = 0;
  std::uint64_t valid_ = 0;
  std::uint64_t invalid_ = 0;
  std::uint64_t sequence_gaps_ = 0;
  std::uint64_t sequence_reorders_ = 0;
  std::uint64_t session_transitions_ = 0;
  std::uint64_t host_fallback_ = 0;
  std::uint64_t host_mapped_ = 0;
  std::uint64_t board_clock_ = 0;
  std::uint64_t device_sync_ = 0;
  std::uint64_t latency_samples_ = 0;
  std::uint64_t latency_total_ns_ = 0;
  std::uint64_t latency_max_ns_ = 0;
  std::uint64_t negative_latency_ = 0;
  std::uint64_t timestamp_rows_ = 0;
  std::uint64_t sync_threshold_ns_ = 1000000;
  std::uint64_t image_stamp_span_max_ns_ = 0;
  std::uint64_t raw_span_max_ns_ = 0;
  std::uint64_t synchronized_span_max_ns_ = 0;
  std::uint64_t image_stamp_over_threshold_ = 0;
  std::uint64_t raw_over_threshold_ = 0;
  std::uint64_t synchronized_over_threshold_ = 0;
  std::uint64_t last_group_stamp_ns_ = 0;
  std::uint64_t last_sequence_ = 0;
  std::uint64_t first_sequence_ = 0;
  std::uint64_t last_boot_id_ = 0;
  std::int64_t first_receive_steady_ns_ = 0;
  std::int64_t last_receive_steady_ns_ = 0;
  bool have_sequence_ = false;
  bool have_group_stamp_ = false;
  std::string last_session_;
  std::string last_error_;
  std::string reliability_;
  std::string summary_path_;
  std::string timestamp_csv_path_;
  std::size_t depth_ = 0;
  std::vector<std::uint64_t> image_stamp_spans_;
  std::vector<std::uint64_t> raw_spans_;
  std::vector<std::uint64_t> synchronized_spans_;
  std::array<char, 1024 * 1024> timestamp_csv_buffer_{};
  std::ofstream timestamp_csv_;
  rclcpp::Subscription<Group>::SharedPtr subscription_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<FourCameraGroupAudit>());
  } catch (const std::exception& exception) {
    std::cerr << "four-camera group audit failed: " << exception.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
