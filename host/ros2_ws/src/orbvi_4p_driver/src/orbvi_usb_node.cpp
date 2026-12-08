#include "orbvi_4p_driver/core.hpp"
#include "orbvi_4p_driver/orbvi_usb_node_factory.hpp"
#include "orbvi_4p_driver/usb_bulk_source.hpp"

#include "orbvi_usb/image_group_queue.hpp"
#include "orbvi_usb/control_protocol.hpp"
#include "orbvi_usb/protocol.hpp"
#include "orbvi_usb/stream_parser.hpp"
#include "orbvi_usb/v4l2_raw8_source.hpp"

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <orbvi_usb_msgs/msg/four_camera_group.hpp>
#include <orbvi_usb_msgs/msg/image_group.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace orbvi::usb::ros2 {
namespace {

using diagnostic_msgs::msg::DiagnosticStatus;
using orbvi::usb::ImageGroup;
using orbvi::usb::Message;
using orbvi::usb::MessageType;

std::uint64_t steady_now_ns() {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

std::uint64_t session_boot_id_u64(const SessionInfo& info) noexcept {
  std::uint64_t result = 0;
  for (unsigned index = 0; index < 8; ++index) {
    result |= static_cast<std::uint64_t>(info.boot_id[index]) <<
              (index * 8U);
  }
  return result;
}

ColorFilter raw8_color_filter(std::uint16_t pixel_format) noexcept {
  if ((pixel_format & 0xff00U) != 0x0800U) return ColorFilter::unknown;
  switch (static_cast<Raw8UvcColorFilter>(pixel_format & 0x00ffU)) {
    case Raw8UvcColorFilter::mono:
      return ColorFilter::mono;
    case Raw8UvcColorFilter::rggb:
      return ColorFilter::rggb;
    case Raw8UvcColorFilter::grbg:
      return ColorFilter::grbg;
    case Raw8UvcColorFilter::gbrg:
      return ColorFilter::gbrg;
    case Raw8UvcColorFilter::bggr:
      return ColorFilter::bggr;
    default:
      return ColorFilter::unknown;
  }
}

std::string session_id_string(const SessionId& session_id) {
  std::ostringstream output;
  output << std::hex << std::setfill('0');
  for (const auto byte : session_id.bytes) {
    output << std::setw(2) << static_cast<unsigned>(byte);
  }
  return output.str();
}

diagnostic_msgs::msg::KeyValue key_value(std::string key, std::string value) {
  diagnostic_msgs::msg::KeyValue result;
  result.key = std::move(key);
  result.value = std::move(value);
  return result;
}

template <typename Value>
diagnostic_msgs::msg::KeyValue numeric_value(const char* key,
                                              const Value& value) {
  std::ostringstream text;
  text << value;
  return key_value(key, text.str());
}

template <typename T>
class BoundedQueue {
 public:
  explicit BoundedQueue(std::size_t capacity) : capacity_(capacity) {
    if (capacity_ == 0) throw std::invalid_argument("queue capacity is zero");
  }

  std::uint64_t push(T&& value) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stopping_) return 1;
    std::uint64_t dropped = 0;
    if (queue_.size() >= capacity_) {
      queue_.pop_front();
      dropped = 1;
    }
    queue_.push_back(std::move(value));
    high_watermark_ = std::max(high_watermark_, queue_.size());
    condition_.notify_one();
    return dropped;
  }

  bool wait_pop(T& output) {
    std::unique_lock<std::mutex> lock(mutex_);
    condition_.wait(lock, [this] { return stopping_ || !queue_.empty(); });
    if (queue_.empty()) return false;
    output = std::move(queue_.front());
    queue_.pop_front();
    return true;
  }

  std::uint64_t clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto result = static_cast<std::uint64_t>(queue_.size());
    queue_.clear();
    return result;
  }

  void stop() {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
    condition_.notify_all();
  }

  std::size_t size() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return queue_.size();
  }

  std::size_t capacity() const noexcept { return capacity_; }

  std::size_t high_watermark() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return high_watermark_;
  }

 private:
  const std::size_t capacity_;
  mutable std::mutex mutex_;
  std::condition_variable condition_;
  std::deque<T> queue_;
  std::size_t high_watermark_ = 0;
  bool stopping_ = false;
};

struct ImuWork {
  Message message;
  std::uint64_t session_generation = 0;
};

struct Raw8Work {
  orbvi::usb::V4l2Raw8Frame frame;
  std::uint64_t session_generation = 0;
  std::int64_t host_receive_ros_ns = 0;
};

struct ImagePublication {
  std::unique_ptr<sensor_msgs::msg::Image> image;
  bool present = false;
};

struct Counters {
  std::atomic<std::uint64_t> sessions{0};
  std::atomic<std::uint64_t> periodic_sessions{0};
  std::atomic<std::uint64_t> image_groups_received{0};
  std::atomic<std::uint64_t> image_groups_published{0};
  std::atomic<std::uint64_t> aggregate_groups_published{0};
  std::atomic<std::uint64_t> aggregate_groups_rejected{0};
  std::atomic<std::uint64_t> aggregate_copy_wall_ns_total{0};
  std::atomic<std::uint64_t> aggregate_copy_wall_ns_max{0};
  std::atomic<std::uint64_t> image_group_id_gaps{0};
  std::atomic<std::uint64_t> image_group_id_reorders{0};
  std::array<std::atomic<std::uint64_t>, 4> camera_frame_id_gaps{};
  std::array<std::atomic<std::uint64_t>, 4> camera_frame_id_reorders{};
  std::atomic<std::uint64_t> image_groups_crc_dropped{0};
  std::atomic<std::uint64_t> image_groups_queue_dropped{0};
  std::atomic<std::uint64_t> image_groups_stale_dropped{0};
  std::atomic<std::uint64_t> image_groups_mapping_dropped{0};
  std::atomic<std::uint64_t> image_groups_transform_dropped{0};
  std::atomic<std::uint64_t> image_groups_processing{0};
  std::atomic<std::uint64_t> image_prepare_batches{0};
  std::atomic<std::uint64_t> image_crc_worker_ns_total{0};
  std::atomic<std::uint64_t> image_crc_worker_ns_max{0};
  std::atomic<std::uint64_t> image_transform_worker_ns_total{0};
  std::atomic<std::uint64_t> image_transform_worker_ns_max{0};
  std::atomic<std::uint64_t> image_prepare_group_wall_ns_total{0};
  std::atomic<std::uint64_t> image_prepare_group_wall_ns_max{0};
  std::atomic<std::uint64_t> image_publish_group_wall_ns_total{0};
  std::atomic<std::uint64_t> image_publish_group_wall_ns_max{0};
  std::atomic<std::uint64_t> image_pipeline_group_wall_ns_total{0};
  std::atomic<std::uint64_t> image_pipeline_group_wall_ns_max{0};
  std::atomic<std::uint64_t> image_queue_wait_ns_max{0};
  std::atomic<std::uint64_t> imu_received{0};
  std::atomic<std::uint64_t> imu_published{0};
  std::atomic<std::uint64_t> imu_queue_dropped{0};
  std::atomic<std::uint64_t> imu_stale_dropped{0};
  std::atomic<std::uint64_t> imu_mapping_dropped{0};
  std::atomic<std::uint64_t> imu_decode_dropped{0};
  std::atomic<std::uint64_t> image_device_sync_stamps{0};
  std::atomic<std::uint64_t> image_board_clock_stamps{0};
  std::atomic<std::uint64_t> image_host_mapped_stamps{0};
  std::atomic<std::uint64_t> image_host_fallback_stamps{0};
  std::atomic<std::uint64_t> imu_device_sync_stamps{0};
  std::atomic<std::uint64_t> imu_board_clock_stamps{0};
  std::atomic<std::uint64_t> imu_host_mapped_stamps{0};
  std::atomic<std::uint64_t> time_host_map_waiting{0};
  std::atomic<std::uint8_t> selected_time_source{0};
  std::atomic<std::uint64_t> imu_host_fallback_stamps{0};
  std::atomic<std::uint64_t> time_metadata_invalid{0};
  std::atomic<std::uint64_t> time_metadata_expired{0};
  std::atomic<std::uint64_t> time_source_transitions{0};
  std::atomic<std::uint64_t> time_generation_transitions{0};
  std::atomic<std::uint64_t> time_obsolete_generations{0};
  std::atomic<std::uint64_t> time_strict_rejected{0};
  std::atomic<std::uint64_t> time_regressions{0};
  std::atomic<std::uint64_t> time_timeline_jumps{0};
  std::atomic<std::uint64_t> time_session_mismatches{0};
  std::atomic<std::uint64_t> unsupported_messages{0};
  std::atomic<std::uint64_t> image_queue_high_watermark{0};
  std::atomic<std::uint64_t> parser_input_overflows{0};
  std::atomic<std::uint64_t> parser_input_worker_errors{0};
};

void update_maximum(std::atomic<std::uint64_t>& target,
                    std::uint64_t candidate) noexcept {
  auto current = target.load(std::memory_order_relaxed);
  while (current < candidate &&
         !target.compare_exchange_weak(current, candidate,
                                       std::memory_order_relaxed)) {
  }
}

class AtomicGaugeGuard {
 public:
  explicit AtomicGaugeGuard(std::atomic<std::uint64_t>& gauge) noexcept
      : gauge_(gauge) {
    gauge_.fetch_add(1, std::memory_order_relaxed);
  }
  ~AtomicGaugeGuard() { gauge_.fetch_sub(1, std::memory_order_relaxed); }

  AtomicGaugeGuard(const AtomicGaugeGuard&) = delete;
  AtomicGaugeGuard& operator=(const AtomicGaugeGuard&) = delete;

 private:
  std::atomic<std::uint64_t>& gauge_;
};

}  // namespace

class OrbviUsbNode final : public rclcpp::Node {
 public:
  explicit OrbviUsbNode(const rclcpp::NodeOptions& options)
      : Node("orbvi_4p_driver", options) {
    configure();
    start_pipeline();
  }

  ~OrbviUsbNode() override {
    if (diagnostic_timer_) diagnostic_timer_->cancel();
    if (raw8_source_) raw8_source_->stop();
    if (usb_source_) usb_source_->stop();
    replay_stopping_.store(true);
    if (replay_worker_.joinable()) replay_worker_.join();
    {
      std::lock_guard<std::mutex> lock(parser_input_mutex_);
      parser_input_stopping_ = true;
    }
    parser_input_condition_.notify_all();
    if (parser_input_worker_.joinable()) parser_input_worker_.join();
    {
      std::lock_guard<std::mutex> lock(session_mutex_);
      workers_stopping_ = true;
    }
    time_mapper_condition_.notify_all();
    if (image_queue_) image_queue_->stop();
    if (raw8_queue_) raw8_queue_->stop();
    if (imu_queue_) imu_queue_->stop();
    if (image_worker_.joinable()) image_worker_.join();
    if (imu_worker_.joinable()) imu_worker_.join();
  }

 private:
  enum class MappingWaitResult { mapped, stale, invalid, stopping };

  void configure() {
    transport_mode_ =
        declare_parameter<std::string>("transport.mode", "usb");
    replay_path_ =
        declare_parameter<std::string>("transport.replay_path", "");
    const auto replay_chunk_bytes = declare_parameter<std::int64_t>(
        "transport.replay_chunk_bytes", 1048576);
    const auto replay_chunk_delay_ms = declare_parameter<std::int64_t>(
        "transport.replay_chunk_delay_ms", 0);
    if ((transport_mode_ != "usb" && transport_mode_ != "replay") ||
        replay_chunk_bytes <= 0 || replay_chunk_bytes > 16 * 1024 * 1024 ||
        replay_chunk_delay_ms < 0 || replay_chunk_delay_ms > 60000 ||
        (transport_mode_ == "replay" && replay_path_.empty())) {
      throw std::invalid_argument("invalid transport.* parameters");
    }
    replay_chunk_bytes_ = static_cast<std::size_t>(replay_chunk_bytes);
    replay_chunk_delay_ = std::chrono::milliseconds(replay_chunk_delay_ms);

    camera_transport_ =
        declare_parameter<std::string>("cameras.transport", "x5us");
    if (camera_transport_ != "x5us" && camera_transport_ != "uvc-raw8") {
      throw std::invalid_argument(
          "cameras.transport must be x5us or uvc-raw8");
    }
    if (camera_transport_ == "uvc-raw8" && transport_mode_ != "usb") {
      throw std::invalid_argument(
          "cameras.transport=uvc-raw8 requires transport.mode=usb");
    }
    raw8_options_.device =
        declare_parameter<std::string>("uvc.device", "/dev/video0");
    const auto raw8_buffers =
        declare_parameter<std::int64_t>("uvc.buffers", 8);
    const auto raw8_poll_timeout =
        declare_parameter<std::int64_t>("uvc.poll_timeout_ms", 250);
    const auto raw8_reconnect =
        declare_parameter<std::int64_t>("uvc.reconnect_ms", 1000);
    if (raw8_options_.device.empty() || raw8_buffers < 2 ||
        raw8_buffers > 64 || raw8_poll_timeout <= 0 ||
        raw8_poll_timeout > 60000 || raw8_reconnect <= 0 ||
        raw8_reconnect > 60000) {
      throw std::invalid_argument("invalid uvc.* parameters");
    }
    raw8_options_.buffers = static_cast<unsigned>(raw8_buffers);
    raw8_options_.poll_timeout =
        std::chrono::milliseconds(raw8_poll_timeout);
    raw8_options_.reconnect_interval =
        std::chrono::milliseconds(raw8_reconnect);

    const auto vid = declare_parameter<std::int64_t>("usb.vid", 0x3652);
    const auto pids = declare_parameter<std::vector<std::int64_t>>(
        "usb.pids", {0x1056, 0x1055});
    const auto transfers =
        declare_parameter<std::int64_t>("usb.transfers", 8);
    const auto transfer_size =
        declare_parameter<std::int64_t>("usb.transfer_size", 1048576);
    const auto reconnect_ms =
        declare_parameter<std::int64_t>("usb.reconnect_ms", 1000);
    const auto bus_number =
        declare_parameter<std::int64_t>("usb.bus_number", 0);
    const auto device_address =
        declare_parameter<std::int64_t>("usb.device_address", 0);
    usb_options_.require_superspeed =
        declare_parameter<bool>("usb.require_superspeed", true);
    usb_options_.manage_stream =
        declare_parameter<bool>("usb.control.enabled", true);
    const auto control_timeout_ms = declare_parameter<std::int64_t>(
        "usb.control.timeout_ms", 1000);
    const auto lease_timeout_ms = declare_parameter<std::int64_t>(
        "usb.control.lease_timeout_ms", 5000);
    const auto keepalive_ms = declare_parameter<std::int64_t>(
        "usb.control.keepalive_ms", 1000);
    const auto parser_queue_bytes = declare_parameter<std::int64_t>(
        "usb.parser_queue_bytes", 64 * 1024 * 1024);
    if (vid <= 0 || vid > 0xffff || pids.empty() || transfers < 2 ||
        transfers > 64 || transfer_size < 16384 ||
        transfer_size > 16 * 1024 * 1024 || reconnect_ms <= 0 ||
        bus_number < 0 || bus_number > 255 || device_address < 0 ||
        device_address > 255 || control_timeout_ms <= 0 ||
        control_timeout_ms > 10000 || lease_timeout_ms < 2000 ||
        lease_timeout_ms > 30000 || keepalive_ms <= 0 ||
        keepalive_ms >= lease_timeout_ms ||
        parser_queue_bytes < transfer_size * 2 ||
        parser_queue_bytes > 1024LL * 1024LL * 1024LL) {
      throw std::invalid_argument("invalid USB parameters");
    }
    usb_options_.vid = static_cast<std::uint16_t>(vid);
    usb_options_.pids.clear();
    for (const auto pid : pids) {
      if (pid <= 0 || pid > 0xffff) {
        throw std::invalid_argument("usb.pids contains an invalid PID");
      }
      usb_options_.pids.push_back(static_cast<std::uint16_t>(pid));
    }
    usb_options_.transfers = static_cast<unsigned>(transfers);
    usb_options_.transfer_size = static_cast<unsigned>(transfer_size);
    usb_options_.reconnect_ms = static_cast<unsigned>(reconnect_ms);
    usb_options_.bus_number = static_cast<std::uint8_t>(bus_number);
    usb_options_.device_address = static_cast<std::uint8_t>(device_address);
    usb_options_.control_timeout_ms =
        static_cast<unsigned>(control_timeout_ms);
    usb_options_.lease_timeout_ms = static_cast<unsigned>(lease_timeout_ms);
    usb_options_.keepalive_ms = static_cast<unsigned>(keepalive_ms);
    parser_input_capacity_bytes_ =
        static_cast<std::size_t>(parser_queue_bytes);

    const auto image_groups =
        declare_parameter<std::int64_t>("queues.image_groups", 2);
    const auto image_bytes =
        declare_parameter<std::int64_t>("queues.image_bytes", 33554432);
    const auto imu_samples =
        declare_parameter<std::int64_t>("queues.imu_samples", 4096);
    if (image_groups <= 0 || image_groups > 64 || image_bytes <= 0 ||
        imu_samples <= 0) {
      throw std::invalid_argument("invalid queue parameters");
    }
    image_queue_ = std::make_unique<AtomicImageGroupQueue>(
        static_cast<std::size_t>(image_groups),
        static_cast<std::size_t>(image_bytes));
    image_preparer_ = std::make_unique<ImagePreparationPool>(4);
    raw8_queue_ = std::make_unique<BoundedQueue<Raw8Work>>(
        static_cast<std::size_t>(image_groups));
    imu_queue_ = std::make_unique<BoundedQueue<ImuWork>>(
        static_cast<std::size_t>(imu_samples));
    image_queue_max_groups_ = static_cast<std::size_t>(image_groups);
    image_queue_max_bytes_ = static_cast<std::size_t>(image_bytes);

    frame_ids_ = declare_parameter<std::vector<std::string>>(
        "cameras.frame_ids",
        {"orbvi_camera0_optical_frame", "orbvi_camera1_optical_frame",
         "orbvi_camera2_optical_frame", "orbvi_camera3_optical_frame"});
    image_topics_ = declare_parameter<std::vector<std::string>>(
        "cameras.image_topics",
        {"/orbvi/cam0/image_raw", "/orbvi/cam1/image_raw", "/orbvi/cam2/image_raw",
         "/orbvi/cam3/image_raw"});
    const auto rotations = declare_parameter<std::vector<std::int64_t>>(
        "cameras.rotation_degrees", {0, 0, 0, 0});
    if (frame_ids_.size() != 4 || image_topics_.size() != 4 || rotations.size() != 4) {
      throw std::invalid_argument("every cameras.* array must contain four entries");
    }
    for (std::size_t camera = 0; camera < 4; ++camera) {
      if (frame_ids_[camera].empty() || image_topics_[camera].empty()) {
        throw std::invalid_argument("camera frame IDs and topics cannot be empty");
      }
      std::string error;
      if (!parse_rotation(rotations[camera], rotations_[camera], error)) {
        throw std::invalid_argument("camera" + std::to_string(camera) + ": " +
                                    error);
      }
    }

    imu_topic_ = declare_parameter<std::string>("imu.topic", "/orbvi/imu0");
    imu_frame_id_ =
        declare_parameter<std::string>("imu.frame_id", "orbvi_imu_frame");
    diagnostic_topic_ =
        declare_parameter<std::string>("diagnostics.topic", "/orbvi/diagnostics");
    const auto diagnostic_ms =
        declare_parameter<std::int64_t>("diagnostics.period_ms", 1000);
    if (imu_topic_.empty() || imu_frame_id_.empty() || diagnostic_topic_.empty() ||
        diagnostic_ms < 100 || diagnostic_ms > 60000) {
      throw std::invalid_argument("invalid topic or diagnostic parameters");
    }
    diagnostic_period_ = std::chrono::milliseconds(diagnostic_ms);

    const auto calibration_samples =
        declare_parameter<std::int64_t>("time.calibration_samples", 32);
    const auto ros_jump_ms = declare_parameter<std::int64_t>(
        "time.maximum_ros_steady_jump_ms", 100);
    const auto residual_ms = declare_parameter<std::int64_t>(
        "time.maximum_delivery_residual_ms", 50);
    if (calibration_samples <= 0 || calibration_samples > 100000 ||
        ros_jump_ms < 0 || residual_ms < 0) {
      throw std::invalid_argument("invalid time mapping parameters");
    }
    TimeMapperConfig mapper_config;
    mapper_config.calibration_samples =
        static_cast<std::size_t>(calibration_samples);
    mapper_config.maximum_ros_steady_jump_ns = ros_jump_ms * 1000000;
    mapper_config.maximum_delivery_residual_ns = residual_ms * 1000000;
    time_mapper_ = std::make_unique<MonotonicTimeMapper>(mapper_config);

    const auto selection_policy = declare_parameter<std::string>(
        "time.selection_policy", "device_or_host_mapped");
    if (selection_policy == "device_or_host_mapped" ||
        selection_policy == "device_or_board" || selection_policy == "require_device_sync") {
      require_device_sync_ = true;
      allow_board_clock_ = selection_policy != "require_device_sync";
      map_board_clock_to_host_ = selection_policy == "device_or_host_mapped";
      automatic_timestamp_selection_ = true;
    } else if (selection_policy == "auto_device_or_host") {
      automatic_timestamp_selection_ = true;
    } else if (selection_policy == "legacy_monotonic_map") {
      automatic_timestamp_selection_ = false;
    } else {
      throw std::invalid_argument(
          "time.selection_policy must be device_or_host_mapped, device_or_board, require_device_sync, auto_device_or_host or "
          "legacy_monotonic_map");
    }
    const auto maximum_sync_age_ms = declare_parameter<std::int64_t>(
        "time.maximum_sync_age_ms", 2500);
    const auto maximum_estimated_error_ns = declare_parameter<std::int64_t>(
        "time.maximum_estimated_error_ns", 5000000);
    const auto maximum_timeline_jump_ms = declare_parameter<std::int64_t>(
        "time.maximum_timeline_jump_ms", 100);
    if (maximum_sync_age_ms < 0 || maximum_sync_age_ms > 600000 ||
        maximum_estimated_error_ns < 0 ||
        maximum_timeline_jump_ms < 0 || maximum_timeline_jump_ms > 60000) {
      throw std::invalid_argument("invalid automatic timestamp parameters");
    }
    TimestampSelectionConfig selection_config;
    selection_config.require_device_sync = require_device_sync_;
    selection_config.allow_board_clock = allow_board_clock_;
    selection_config.maximum_sync_age_ms =
        static_cast<std::uint32_t>(maximum_sync_age_ms);
    selection_config.maximum_estimated_error_ns =
        static_cast<std::uint64_t>(maximum_estimated_error_ns);
    selection_config.maximum_timeline_jump_ns =
        maximum_timeline_jump_ms * 1000000;
    const auto host_calibration_ms = declare_parameter<std::int64_t>(
        "time.host_mapping_calibration_ms", 500);
    if (host_calibration_ms < 0 || host_calibration_ms > 60000)
      throw std::invalid_argument("invalid host clock mapping calibration span");
    BoardToHostTimeMapperConfig host_mapper_config;
    host_mapper_config.calibration_samples = static_cast<std::size_t>(calibration_samples);
    host_mapper_config.minimum_calibration_span_ns =
        static_cast<std::uint64_t>(host_calibration_ms) * 1000000;
    host_mapper_config.maximum_host_clock_jump_ns = ros_jump_ms * 1000000;
    host_mapper_config.maximum_sync_age_ms = selection_config.maximum_sync_age_ms;
    host_mapper_config.maximum_estimated_error_ns = selection_config.maximum_estimated_error_ns;
    board_host_mapper_ = std::make_unique<BoardToHostTimeMapper>(host_mapper_config);
    image_timestamp_selector_ =
        std::make_unique<TimestampSelector>(selection_config);
    imu_timestamp_selector_ =
        std::make_unique<TimestampSelector>(selection_config);
    use_sim_time_ = has_parameter("use_sim_time") &&
                    get_parameter("use_sim_time").as_bool();
    if (automatic_timestamp_selection_ && use_sim_time_) {
      throw std::invalid_argument(
          "automatic system/device timestamp selection cannot use use_sim_time; "
          "choose legacy_monotonic_map explicitly for simulation/replay");
    }

    const auto sensor_depth =
        declare_parameter<std::int64_t>("qos.sensor_depth", 5);
    if (sensor_depth <= 0 || sensor_depth > 65536) {
      throw std::invalid_argument("qos.sensor_depth must be in [1, 65536]");
    }
    sensor_qos_depth_ = static_cast<std::size_t>(sensor_depth);
    publish_individual_ = declare_parameter<bool>("cameras.publish_individual", true);
    image_group_enabled_ = declare_parameter<bool>("image_group.enabled", false);
    const auto image_group_topic = declare_parameter<std::string>(
        "image_group.topic", "/orbvi/image_group");
    const auto image_group_depth = declare_parameter<std::int64_t>(
        "image_group.qos_depth", 2);
    const auto image_group_reliability = declare_parameter<std::string>(
        "image_group.reliability", "best_effort");
    if (image_group_topic.empty() || image_group_depth < 1 || image_group_depth > 64 ||
        (image_group_reliability != "best_effort" && image_group_reliability != "reliable"))
      throw std::invalid_argument("invalid image_group.* parameters");
    if (image_group_enabled_) {
      auto qos = rclcpp::QoS(rclcpp::KeepLast(static_cast<std::size_t>(image_group_depth)));
      if (image_group_reliability == "reliable") qos.reliable();
      else qos.best_effort();
      image_group_publisher_ = create_publisher<orbvi_usb_msgs::msg::ImageGroup>(image_group_topic, qos);
      RCLCPP_INFO(
          get_logger(),
          "Fast DDS 配置提示：请在本电脑将共享内存段设置为 64 MiB；"
          "发布端和独立接收端（算法、rosbag、预览）均应使用该配置。"
          "建议配置路径 /etc/fastdds/fastdds.xml，设置方法见 host/README.md。");
    }
    aggregate_enabled_ =
        declare_parameter<bool>("four_camera_group.enabled", false);
    aggregate_topic_ = declare_parameter<std::string>(
        "four_camera_group.topic", "/orbvi/four_camera_group");
    aggregate_frame_id_ = declare_parameter<std::string>(
        "four_camera_group.frame_id", "orbvi_four_camera_group");
    const auto aggregate_depth = declare_parameter<std::int64_t>(
        "four_camera_group.qos_depth", 2);
    aggregate_reliability_ = declare_parameter<std::string>(
        "four_camera_group.reliability", "best_effort");
    if (aggregate_topic_.empty() || aggregate_frame_id_.empty() ||
        aggregate_depth <= 0 || aggregate_depth > 64 ||
        (aggregate_reliability_ != "best_effort" &&
         aggregate_reliability_ != "reliable")) {
      throw std::invalid_argument("invalid four_camera_group.* parameters");
    }
    aggregate_qos_depth_ = static_cast<std::size_t>(aggregate_depth);
    auto sensor_qos = rclcpp::SensorDataQoS();
    sensor_qos.keep_last(sensor_qos_depth_);
    sensor_qos.best_effort();
    if (publish_individual_) {
      for (std::size_t camera = 0; camera < 4; ++camera) {
        image_publishers_[camera] = create_publisher<sensor_msgs::msg::Image>(
            image_topics_[camera], sensor_qos);
      }
    }
    auto imu_qos = sensor_qos;
    imu_qos.reliable();
    imu_publisher_ =
        create_publisher<sensor_msgs::msg::Imu>(imu_topic_, imu_qos);
    if (aggregate_enabled_) {
      auto aggregate_qos = rclcpp::QoS(
          rclcpp::KeepLast(aggregate_qos_depth_));
      if (aggregate_reliability_ == "reliable") {
        aggregate_qos.reliable();
      } else {
        aggregate_qos.best_effort();
      }
      aggregate_publisher_ =
          create_publisher<orbvi_usb_msgs::msg::FourCameraGroup>(
              aggregate_topic_, aggregate_qos);
    }
    diagnostic_publisher_ =
        create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
            diagnostic_topic_, rclcpp::QoS(10).reliable());
  }

  void start_pipeline() {
    parser_ = std::make_unique<StreamParser>(
        [this](Message&& message) { on_x5us_message(std::move(message)); },
        ProtocolMode::v2,
        [this](const SessionEvent& event) { on_x5us_session(event); },
        true);
    image_worker_ = camera_transport_ == "uvc-raw8"
                        ? std::thread(&OrbviUsbNode::raw8_image_loop, this)
                        : std::thread(&OrbviUsbNode::image_loop, this);
    imu_worker_ = std::thread(&OrbviUsbNode::imu_loop, this);
    diagnostic_timer_ = create_wall_timer(
        diagnostic_period_, [this] { publish_diagnostics(); });
    if (transport_mode_ == "usb") {
      // Keep libusb completion callbacks bounded. Preallocate enough reusable
      // chunks for every in-flight transfer plus an equally deep parser
      // backlog; the callback only copies/enqueues and returns so libusb can
      // immediately resubmit Bulk-IN.
      {
        std::lock_guard<std::mutex> lock(parser_input_mutex_);
        parser_input_pool_.clear();
        for (unsigned index = 0; index < usb_options_.transfers * 2U;
             ++index) {
          std::vector<std::uint8_t> chunk;
          chunk.reserve(usb_options_.transfer_size);
          parser_input_pool_.push_back(std::move(chunk));
        }
      }
      usb_source_ = std::make_unique<UsbBulkSource>(
          usb_options_,
          [this](const std::uint8_t* bytes, std::size_t size) {
            enqueue_parser_input(bytes, size);
          },
          [this](const UsbConnectionEvent& event) { on_usb_connection(event); });
      if (camera_transport_ == "uvc-raw8") {
        raw8_source_ = std::make_unique<orbvi::usb::V4l2Raw8Source>(
            raw8_options_,
            [this](orbvi::usb::V4l2Raw8Frame&& frame) {
              return on_raw8_frame(std::move(frame));
            },
            [this](bool connected, const std::string& detail) {
              on_raw8_connection(connected, detail);
            });
      }
      try {
        parser_input_worker_ =
            std::thread(&OrbviUsbNode::parser_input_loop, this);
        usb_source_->start();
        if (raw8_source_) raw8_source_->start();
      } catch (...) {
        if (raw8_source_) raw8_source_->stop();
        usb_source_->stop();
        {
          std::lock_guard<std::mutex> lock(parser_input_mutex_);
          parser_input_stopping_ = true;
        }
        parser_input_condition_.notify_all();
        if (parser_input_worker_.joinable()) parser_input_worker_.join();
        throw;
      }
    } else {
      replay_worker_ = std::thread(&OrbviUsbNode::replay_loop, this);
    }
  }

  void enqueue_parser_input(const std::uint8_t* bytes, std::size_t size) {
    if (!bytes || size == 0) {
      throw std::invalid_argument("invalid USB parser input chunk");
    }
    std::vector<std::uint8_t> chunk;
    {
      std::lock_guard<std::mutex> lock(parser_input_mutex_);
      if (parser_input_stopping_) {
        throw std::runtime_error("USB parser input queue is stopping");
      }
      if (parser_input_failed_) {
        throw std::runtime_error("USB parser worker failed: " +
                                 parser_input_error_);
      }
      if (!parser_input_pool_.empty()) {
        chunk = std::move(parser_input_pool_.back());
        parser_input_pool_.pop_back();
      }
    }
    chunk.resize(size);
    std::copy_n(bytes, size, chunk.data());
    {
      std::lock_guard<std::mutex> lock(parser_input_mutex_);
      if (parser_input_stopping_) {
        throw std::runtime_error("USB parser input queue is stopping");
      }
      if (size > parser_input_capacity_bytes_ -
                     std::min(parser_input_bytes_,
                              parser_input_capacity_bytes_)) {
        parser_input_pool_.push_back(std::move(chunk));
        ++counters_.parser_input_overflows;
        throw std::runtime_error("USB parser input queue overflow");
      }
      parser_input_bytes_ += size;
      parser_input_queue_.push_back(std::move(chunk));
      parser_input_high_watermark_bytes_ =
          std::max(parser_input_high_watermark_bytes_, parser_input_bytes_);
      parser_input_high_watermark_chunks_ = std::max(
          parser_input_high_watermark_chunks_, parser_input_queue_.size());
    }
    parser_input_condition_.notify_one();
  }

  void parser_input_loop() noexcept {
    for (;;) {
      std::vector<std::uint8_t> chunk;
      {
        std::unique_lock<std::mutex> lock(parser_input_mutex_);
        parser_input_condition_.wait(lock, [this] {
          return parser_input_stopping_ || !parser_input_queue_.empty();
        });
        if (parser_input_queue_.empty()) {
          if (parser_input_stopping_) break;
          continue;
        }
        chunk = std::move(parser_input_queue_.front());
        parser_input_queue_.pop_front();
        parser_input_bytes_ -= chunk.size();
        parser_input_processing_ = true;
      }
      try {
        std::lock_guard<std::mutex> lock(parser_mutex_);
        parser_->feed(chunk.data(), chunk.size());
      } catch (const std::exception& exception) {
        std::lock_guard<std::mutex> lock(parser_input_mutex_);
        parser_input_failed_ = true;
        parser_input_error_ = exception.what();
        ++counters_.parser_input_worker_errors;
      } catch (...) {
        std::lock_guard<std::mutex> lock(parser_input_mutex_);
        parser_input_failed_ = true;
        parser_input_error_ = "unknown parser worker failure";
        ++counters_.parser_input_worker_errors;
      }
      {
        std::lock_guard<std::mutex> lock(parser_input_mutex_);
        chunk.clear();
        parser_input_pool_.push_back(std::move(chunk));
        parser_input_processing_ = false;
      }
      parser_input_idle_condition_.notify_all();
    }
    parser_input_idle_condition_.notify_all();
  }

  void wait_for_parser_input_idle() {
    std::unique_lock<std::mutex> lock(parser_input_mutex_);
    parser_input_idle_condition_.wait(lock, [this] {
      return parser_input_queue_.empty() && !parser_input_processing_;
    });
  }

  void replay_loop() noexcept {
    try {
      std::ifstream input(replay_path_, std::ios::binary);
      if (!input) {
        throw std::runtime_error("cannot open X5US replay file: " + replay_path_);
      }
      UsbConnectionEvent event;
      event.connected = true;
      event.detail = "X5US file replay (not USB hardware)";
      on_usb_connection(event);
      std::vector<std::uint8_t> buffer(replay_chunk_bytes_);
      while (!replay_stopping_.load() && input) {
        input.read(reinterpret_cast<char*>(buffer.data()),
                   static_cast<std::streamsize>(buffer.size()));
        const auto count = input.gcount();
        if (count <= 0) break;
        {
          std::lock_guard<std::mutex> lock(parser_mutex_);
          parser_->feed(buffer.data(), static_cast<std::size_t>(count));
        }
        replay_bytes_.fetch_add(static_cast<std::uint64_t>(count));
        if (replay_chunk_delay_.count() != 0) {
          std::this_thread::sleep_for(replay_chunk_delay_);
        }
      }
      replay_complete_.store(!replay_stopping_.load());
      RCLCPP_INFO(get_logger(),
                  "X5US replay complete (%llu bytes); this is not a USB test",
                  static_cast<unsigned long long>(replay_bytes_.load()));
    } catch (const std::exception& exception) {
      {
        std::lock_guard<std::mutex> lock(replay_status_mutex_);
        replay_error_ = exception.what();
      }
      RCLCPP_ERROR(get_logger(), "X5US replay failed: %s", exception.what());
    } catch (...) {
      {
        std::lock_guard<std::mutex> lock(replay_status_mutex_);
        replay_error_ = "unknown replay failure";
      }
      RCLCPP_ERROR(get_logger(), "X5US replay failed");
    }
  }

  std::int64_t ros_time_at_steady(std::uint64_t receive_steady_ns) const {
    const auto current_steady = steady_now_ns();
    const auto current_ros = automatic_timestamp_selection_
        ? std::chrono::duration_cast<std::chrono::nanoseconds>(
              std::chrono::system_clock::now().time_since_epoch()).count()
        : this->now().nanoseconds();
    if (receive_steady_ns > current_steady || current_ros <= 0) return 0;
    const auto age = current_steady - receive_steady_ns;
    if (age > static_cast<std::uint64_t>(
                  std::numeric_limits<std::int64_t>::max()) ||
        current_ros < static_cast<std::int64_t>(age)) {
      return 0;
    }
    return current_ros - static_cast<std::int64_t>(age);
  }

  void reset_time_mapper_locked(std::uint64_t producer_start_monotonic_ns) {
    time_mapper_->reset(producer_start_monotonic_ns);
    if (board_host_mapper_) board_host_mapper_->reset();
    external_capture_active_.store(false);
    device_timeline_.reset();
    if (image_timestamp_selector_) image_timestamp_selector_->reset();
    if (imu_timestamp_selector_) imu_timestamp_selector_->reset();
    const auto state = time_mapper_->status();
    time_mapper_ready_ = state.ready;
    time_mapper_valid_ = state.valid;
  }

  bool observe_time_mapper_locked(std::uint64_t producer_monotonic_ns,
                                  std::uint64_t host_receive_steady_ns,
                                  std::int64_t host_receive_ros_ns) {
    const bool previous_ready = time_mapper_ready_;
    const bool previous_valid = time_mapper_valid_;
    time_mapper_->observe(producer_monotonic_ns, host_receive_steady_ns,
                          host_receive_ros_ns);
    const auto state = time_mapper_->status();
    time_mapper_ready_ = state.ready;
    time_mapper_valid_ = state.valid;
    return previous_ready != time_mapper_ready_ ||
           previous_valid != time_mapper_valid_;
  }

  MappingWaitResult wait_for_mapped_time(std::uint64_t producer_monotonic_ns,
                                         std::uint64_t session_generation,
                                         std::int64_t& output) {
    std::unique_lock<std::mutex> lock(session_mutex_);
    time_mapper_condition_.wait(lock, [this, session_generation] {
      return workers_stopping_ || !session_active_ ||
             session_generation != session_generation_.load() ||
             time_mapper_ready_ || !time_mapper_valid_;
    });
    if (workers_stopping_) return MappingWaitResult::stopping;
    if (!session_active_ ||
        session_generation != session_generation_.load()) {
      return MappingWaitResult::stale;
    }
    if (!time_mapper_valid_ || !time_mapper_ready_) {
      return MappingWaitResult::invalid;
    }
    const auto mapped = time_mapper_->to_ros_time(producer_monotonic_ns);
    if (!mapped) return MappingWaitResult::invalid;
    output = *mapped;
    return MappingWaitResult::mapped;
  }

  bool select_automatic_timestamp(TimestampSelector& selector,
                                  const TimeSyncMetadata& metadata,
                                  std::int64_t host_receive_ros_ns,
                                  bool image_group,
                                  std::int64_t& output,
                                  SelectedTimeSource* selected_source = nullptr) {
    // Strict callers hold strict_timeline_gate_ until publication completes.
    if (require_device_sync_ && valid_time_sync_metadata(metadata) &&
        metadata.sync_generation != 0) {
      const auto decision = device_timeline_.observe(metadata);
      if (decision == DeviceTimelineGate::Decision::obsolete) {
        ++counters_.time_obsolete_generations;
        return false;
      }
      if (decision == DeviceTimelineGate::Decision::transition) {
        image_timestamp_selector_->reset();
        imu_timestamp_selector_->reset();
        ++counters_.time_generation_transitions;
      }
    }
    auto selected =
        selector.select(metadata, host_receive_ros_ns,
                        get_clock()->get_clock_type() == RCL_ROS_TIME &&
                        get_clock()->ros_time_is_active());
    if (map_board_clock_to_host_)
      external_capture_active_.store(selected.valid && selected.source == SelectedTimeSource::device_sync);
    if (metadata.version != 0 && !selected.metadata_valid) {
      ++counters_.time_metadata_invalid;
    }
    if (metadata.version != 0 && selected.metadata_expired) {
      ++counters_.time_metadata_expired;
    }
    if (selected.source_changed) ++counters_.time_source_transitions;
    if (selected.generation_changed) ++counters_.time_generation_transitions;
    if (selected.timestamp_regressed) ++counters_.time_regressions;
    if (selected.timeline_jumped) ++counters_.time_timeline_jumps;
    if (!selected.valid) {
      if (require_device_sync_) ++counters_.time_strict_rejected;
      return false;
    }
    if (map_board_clock_to_host_ && selected.source == SelectedTimeSource::board_clock) {
      const auto mapped = board_host_mapper_->to_host_time(metadata);
      if (!mapped) {
        ++counters_.time_host_map_waiting;
        return false;
      }
      selected.timestamp_ns = *mapped;
      selected.source = SelectedTimeSource::host_mapped;
    }
    output = selected.timestamp_ns;
    counters_.selected_time_source = static_cast<std::uint8_t>(selected.source);
    if (selected_source != nullptr) *selected_source = selected.source;
    if (selected.source == SelectedTimeSource::device_sync) {
      if (image_group) {
        ++counters_.image_device_sync_stamps;
      } else {
        ++counters_.imu_device_sync_stamps;
      }
    } else if (selected.source == SelectedTimeSource::host_mapped) {
      if (image_group) ++counters_.image_host_mapped_stamps;
      else ++counters_.imu_host_mapped_stamps;
    } else if (selected.source == SelectedTimeSource::board_clock) {
      if (image_group) ++counters_.image_board_clock_stamps;
      else ++counters_.imu_board_clock_stamps;
    } else if (image_group) {
      ++counters_.image_host_fallback_stamps;
    } else {
      ++counters_.imu_host_fallback_stamps;
    }
    return true;
  }

  void on_raw8_connection(bool connected, const std::string& detail) {
    if (connected) {
      RCLCPP_INFO(get_logger(), "RAW8 UVC capture connected: %s",
                  detail.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "RAW8 UVC capture disconnected: %s",
                  detail.empty() ? "unknown error" : detail.c_str());
    }
  }

  bool on_raw8_frame(orbvi::usb::V4l2Raw8Frame&& frame) noexcept {
    try {
      Raw8Work work;
      bool notify_mapper = false;
      {
        std::lock_guard<std::mutex> lock(session_mutex_);
        if (workers_stopping_) return false;
        if (!session_active_ ||
            frame.metadata.boot_id != session_boot_id_u64(active_session_info_)) {
          ++counters_.image_groups_stale_dropped;
          return true;
        }
        if ((frame.metadata.status & kRaw8GroupComplete) == 0 ||
            frame.metadata.time_domain == Raw8UvcTimeDomain::unknown) {
          ++counters_.image_groups_transform_dropped;
          return true;
        }
        work.session_generation = session_generation_.load();
        const auto receive_ros =
            ros_time_at_steady(frame.host_receive_steady_ns);
        work.host_receive_ros_ns = receive_ros;
        if (frame.metadata.time_sync.version != 0 &&
            frame.metadata.time_sync.session_id != active_session_info_.boot_id) {
          ++counters_.time_session_mismatches;
          ++counters_.image_groups_stale_dropped;
          return true;
        }
        for (const auto& camera : frame.metadata.camera) {
          if ((camera.status & kRaw8CameraTimestampValid) == 0 ||
              camera.exposure_start_ns == 0) {
            ++counters_.image_groups_transform_dropped;
            return true;
          }
          notify_mapper =
              observe_time_mapper_locked(camera.exposure_start_ns,
                                         frame.host_receive_steady_ns,
                                         receive_ros) ||
              notify_mapper;
        }
        if (map_board_clock_to_host_) {
          auto common_time = frame.metadata.time_sync;
          for (std::size_t camera = 0; camera < 4; ++camera) {
            if (frame.metadata.camera_synchronized_timestamp_ns[camera] > common_time.synchronized_timestamp_ns) {
              common_time.synchronized_timestamp_ns = frame.metadata.camera_synchronized_timestamp_ns[camera];
              common_time.raw_timestamp_ns = frame.metadata.camera[camera].exposure_start_ns;
            }
          }
          if (common_time.state == TimeSyncState::board_clock)
            board_host_mapper_->observe(common_time, frame.host_receive_steady_ns, receive_ros);
        }
      }
      if (notify_mapper) time_mapper_condition_.notify_all();
      work.frame = std::move(frame);
      ++counters_.image_groups_received;
      const auto dropped = raw8_queue_->push(std::move(work));
      counters_.image_groups_queue_dropped.fetch_add(dropped);
      if (dropped == 0) {
        update_maximum(counters_.image_queue_high_watermark,
                       raw8_queue_->size());
      }
      return true;
    } catch (...) {
      ++counters_.image_groups_transform_dropped;
      return true;
    }
  }

  void on_usb_connection(const UsbConnectionEvent& event) {
    // Drain every chunk from the old connection before resetting framing.
    // The parser worker remains alive during UsbBulkSource::stop(), which is
    // also required for it to observe the Producer's STOP acknowledgement.
    if (!event.connected) wait_for_parser_input_idle();
    std::lock_guard<std::mutex> parser_lock(parser_mutex_);
    if (!connection_transition_.update(event.connected)) {
      // An initial open/claim failure is a diagnostic update, not a transport
      // boundary. In particular, it must not make the first successful USB
      // claim + first SESSION look like local generation 3 or higher.
      if (!event.connected && !event.detail.empty()) {
        RCLCPP_WARN(get_logger(), "USB still not connected: %s",
                    event.detail.c_str());
      }
      return;
    }
    std::lock_guard<std::mutex> timeline_barrier(strict_timeline_gate_);
    parser_->reset();
    {
      std::lock_guard<std::mutex> lock(parser_input_mutex_);
      parser_input_failed_ = false;
      parser_input_error_.clear();
    }
    reset_image_sequence_tracking();
    if (raw8_source_) raw8_source_->reset_sequence_tracking();
    image_assembler_.reset_session(
        session_generation_.fetch_add(1, std::memory_order_acq_rel) + 1U);
    {
      std::lock_guard<std::mutex> lock(session_mutex_);
      session_active_ = false;
      session_accepting_images_ = false;
      active_session_id_ = SessionId{};
      active_session_info_ = SessionInfo{};
      reset_time_mapper_locked(0);
    }
    time_mapper_condition_.notify_all();
    image_queue_->clear_for_new_session();
    raw8_queue_->clear();
    imu_queue_->clear();
    if (event.connected) {
      if (transport_mode_ == "usb") {
        RCLCPP_INFO(get_logger(), "USB connected at %u Mbps: %s",
                    event.speed_mbps, event.detail.c_str());
      } else {
        RCLCPP_INFO(get_logger(), "%s", event.detail.c_str());
      }
    } else if (!event.detail.empty()) {
      RCLCPP_WARN(get_logger(), "USB not connected: %s", event.detail.c_str());
    }
  }

  void on_x5us_session(const SessionEvent& event) {
    if (!event.changed) {
      ++counters_.periodic_sessions;
      return;
    }
    const auto generation =
        session_generation_.fetch_add(1, std::memory_order_acq_rel) + 1U;
    // Wait for an already-started ROS publish call to complete. This is only a
    // session-boundary barrier; ordinary USB records never wait on publishers.
    std::lock_guard<std::mutex> timeline_barrier(strict_timeline_gate_);
    std::scoped_lock publish_barrier(image_publish_gate_, imu_publish_gate_);
    image_queue_->clear_for_new_session();
    raw8_queue_->clear();
    imu_queue_->clear();
    reset_image_sequence_tracking();
    if (raw8_source_) raw8_source_->reset_sequence_tracking();
    const bool session_has_images =
        (event.info.capabilities & kSessionCapabilityImage) != 0;
    try {
      if (session_has_images) {
        image_assembler_.reset_session(generation, event.info.camera_mask);
      } else {
        image_assembler_.reset_session(generation);
      }
    } catch (const std::invalid_argument& exception) {
      image_assembler_.reset_session(generation);
      {
        std::lock_guard<std::mutex> lock(session_mutex_);
        session_active_ = false;
        session_accepting_images_ = false;
        active_session_id_ = SessionId{};
        active_session_info_ = SessionInfo{};
        reset_time_mapper_locked(0);
      }
      time_mapper_condition_.notify_all();
      ++counters_.unsupported_messages;
      RCLCPP_ERROR(get_logger(), "invalid SESSION camera mask: %s",
                   exception.what());
      return;
    }
    const auto receive_steady = steady_now_ns();
    const auto receive_ros = ros_time_at_steady(receive_steady);
    {
      std::lock_guard<std::mutex> lock(session_mutex_);
      active_session_id_ = event.session_id;
      active_session_info_ = event.info;
      session_active_ = true;
      session_accepting_images_ = session_has_images;
      reset_time_mapper_locked(event.info.producer_start_monotonic_ns);
      observe_time_mapper_locked(event.info.producer_start_monotonic_ns,
                                 receive_steady, receive_ros);
    }
    time_mapper_condition_.notify_all();
    ++counters_.sessions;
    RCLCPP_INFO(get_logger(),
                "X5US session=%s generation=%llu camera_mask=0x%x%s",
                session_id_string(event.session_id).c_str(),
                static_cast<unsigned long long>(event.info.producer_generation),
                event.info.camera_mask, event.late_attach ? " late-attach" : "");
  }

  void on_x5us_message(Message&& message) {
    message.host_receive_ros_ns =
        ros_time_at_steady(message.host_receive_steady_ns);
    if (message.header.type == MessageType::command) {
      ControlResponse response;
      std::string error;
      if (!decode_control_response_payload(message.payload.data(),
                                           message.payload.size(), response,
                                           error)) {
        ++counters_.unsupported_messages;
        return;
      }
      RCLCPP_INFO(get_logger(),
                  "USB control response command=%s status=%s state=%s request=%llu",
                  to_string(response.opcode), to_string(response.status),
                  to_string(response.state),
                  static_cast<unsigned long long>(response.request_id));
      if (usb_source_) usb_source_->note_control_response(response);
      if (response.opcode == ControlOpcode::start &&
          (response.status == ControlStatus::accepted ||
           response.status == ControlStatus::already_in_state)) {
        // This handler runs synchronously inside parser_->feed() with
        // parser_mutex_ held. Stale bytes from a previous host process have
        // already been resynchronized before this acknowledged boundary.
        parser_->clear_statistics();
      }
      return;
    }
    if (message.header.type == MessageType::image) {
      bool notify_mapper = false;
      {
        std::lock_guard<std::mutex> lock(session_mutex_);
        if (!session_active_ || !session_accepting_images_ ||
            message.header.session_id != active_session_id_) {
          ++counters_.image_groups_stale_dropped;
          return;
        }
        // Bind each image record to the negotiated SESSION payload version;
        // accepting v1 here in a v2 session would silently discard time trust.
        if (message.payload.size() < sizeof(std::uint32_t) ||
            load_le32(message.payload.data()) != active_session_info_.image_payload_version) {
          ++counters_.unsupported_messages;
          return;
        }
      }
      std::optional<ImageGroup> complete;
      std::string error;
      const auto result = image_assembler_.accept_image(
          std::move(message), complete, error);
      if (result == ImageGroupAcceptResult::rejected) {
        ++counters_.unsupported_messages;
        return;
      }
      if (result != ImageGroupAcceptResult::complete) return;
      {
        std::lock_guard<std::mutex> lock(session_mutex_);
        if (!session_active_ ||
            complete->session_id != active_session_id_ ||
            complete->session_generation != session_generation_.load()) {
          ++counters_.image_groups_stale_dropped;
          return;
        }
        for (std::size_t camera = 0; camera < 4; ++camera) {
          if ((complete->camera_mask & (1U << camera)) == 0) continue;
          const auto& frame = complete->frames[camera].message;
          if (map_board_clock_to_host_ &&
              complete->frames[camera].descriptor.time_sync.session_id == frame.header.session_id.bytes &&
              complete->frames[camera].descriptor.time_sync.state == TimeSyncState::board_clock)
            board_host_mapper_->observe(complete->frames[camera].descriptor.time_sync,
                frame.host_receive_steady_ns, frame.host_receive_ros_ns);
          notify_mapper =
              observe_time_mapper_locked(
                  frame.header.timestamp_ns, frame.host_receive_steady_ns,
                  ros_time_at_steady(frame.host_receive_steady_ns)) ||
              notify_mapper;
        }
      }
      if (notify_mapper) time_mapper_condition_.notify_all();
      observe_image_sequence(*complete);
      ++counters_.image_groups_received;
      const auto push = image_queue_->push(std::move(*complete));
      counters_.image_groups_queue_dropped.fetch_add(push.evicted_groups);
      if (!push.accepted()) ++counters_.image_groups_queue_dropped;
      if (push.accepted()) {
        update_maximum(counters_.image_queue_high_watermark,
                       image_queue_->size());
      }
      return;
    }
    if (message.header.type == MessageType::imu) {
      ImuWork work;
      bool notify_mapper = false;
      {
        std::lock_guard<std::mutex> lock(session_mutex_);
        if (!session_active_ || message.header.session_id != active_session_id_) {
          ++counters_.imu_stale_dropped;
          return;
        }
        work.session_generation = session_generation_.load();
        if (map_board_clock_to_host_) {
          ImuSample acquisition;
          std::string decode_error;
          if (decode_imu_payload(message.payload.data(), message.payload.size(), acquisition, decode_error) &&
              acquisition.time_sync.session_id == message.header.session_id.bytes &&
              acquisition.time_sync.state == TimeSyncState::board_clock)
            board_host_mapper_->observe(acquisition.time_sync,
                message.host_receive_steady_ns, message.host_receive_ros_ns);
        }
        notify_mapper = observe_time_mapper_locked(
            message.header.timestamp_ns, message.host_receive_steady_ns,
            ros_time_at_steady(message.host_receive_steady_ns));
      }
      if (notify_mapper) time_mapper_condition_.notify_all();
      work.message = std::move(message);
      ++counters_.imu_received;
      counters_.imu_queue_dropped.fetch_add(imu_queue_->push(std::move(work)));
      return;
    }
    ++counters_.unsupported_messages;
  }

  void reset_image_sequence_tracking() {
    std::lock_guard<std::mutex> lock(image_sequence_mutex_);
    have_image_group_id_ = false;
    last_image_group_id_ = 0;
    have_camera_frame_id_.fill(false);
    last_camera_frame_id_.fill(0);
  }

  void observe_image_sequence(const ImageGroup& group) {
    std::lock_guard<std::mutex> lock(image_sequence_mutex_);
    if (have_image_group_id_) {
      const auto expected = last_image_group_id_ + 1U;
      if (group.group_id != expected) {
        const auto forward = group.group_id - expected;
        if (forward < 0x80000000U) {
          counters_.image_group_id_gaps.fetch_add(forward);
        } else {
          ++counters_.image_group_id_reorders;
        }
      }
    }
    have_image_group_id_ = true;
    last_image_group_id_ = group.group_id;
    for (std::size_t camera = 0; camera < 4; ++camera) {
      if ((group.camera_mask & (1U << camera)) == 0) continue;
      const auto frame_id = group.frames[camera].descriptor.frame_id;
      if (have_camera_frame_id_[camera]) {
        const auto expected = last_camera_frame_id_[camera] + 1U;
        if (frame_id != expected) {
          const auto forward = frame_id - expected;
          if (forward < 0x80000000U) {
            counters_.camera_frame_id_gaps[camera].fetch_add(forward);
          } else {
            ++counters_.camera_frame_id_reorders[camera];
          }
        }
      }
      have_camera_frame_id_[camera] = true;
      last_camera_frame_id_[camera] = frame_id;
    }
  }

  bool publish_aggregate_group(
      std::uint64_t group_sequence, std::uint64_t boot_id,
      const TimeSyncMetadata& time_sync,
      SelectedTimeSource selected_source,
      const std::array<std::uint64_t, 4>& raw_timestamps,
      const std::array<std::uint64_t, 4>& synchronized_timestamps,
      const std::array<std::uint32_t, 4>& exposure_duration_us,
      const std::array<bool, 4>& exposure_duration_valid,
      std::array<ImagePublication, 4>& publications) {
    if (aggregate_enabled_ && !aggregate_publisher_) {
      ++counters_.aggregate_groups_rejected;
      return false;
    }

    // Validate the complete publication before the first DDS write, even when
    // only individual topics are enabled. NV12 planes are exact and bounded.
    for (const auto& publication : publications) {
      if (!publication.present) continue;
      if (!publication.image) return false;
      const auto& image = *publication.image;
      if (image.encoding == "nv12") {
        const auto bytes = std::uint64_t(image.step) * (image.height + image.height / 2ULL);
        if (image.width < 2 || image.height < 2 || (image.width & 1U) ||
            (image.height & 1U) || image.width > 16384 || image.height > 16384 ||
            image.step < image.width || image.step > 65536 ||
            bytes > 128ULL * 1024 * 1024 || bytes != image.data.size()) return false;
      }
    }
    if (!aggregate_enabled_ && !image_group_enabled_) return true;
    const auto& first = publications.front();
    if (!first.present || !first.image) return false;
    const auto& stamp = first.image->header.stamp;
    for (const auto& publication : publications) {
      if (!publication.present || !publication.image ||
          publication.image->data.empty() ||
          publication.image->header.stamp.sec != stamp.sec ||
          publication.image->header.stamp.nanosec != stamp.nanosec) {
        ++counters_.aggregate_groups_rejected;
        return false;
      }
    }

    const auto copy_start = steady_now_ns();
    orbvi_usb_msgs::msg::FourCameraGroup message;
    message.header.stamp = stamp;
    message.header.frame_id = aggregate_frame_id_;
    message.group_sequence = group_sequence;
    {
      std::lock_guard<std::mutex> lock(session_mutex_);
      message.boot_id = boot_id == 0 ? session_boot_id_u64(active_session_info_)
                                     : boot_id;
      std::copy(active_session_id_.bytes.begin(), active_session_id_.bytes.end(),
                message.session_id.begin());
    }
    message.sync_state = static_cast<std::uint8_t>(time_sync.state);
    message.clock_domain = static_cast<std::uint8_t>(time_sync.clock_domain);
    message.device_time_source = static_cast<std::uint8_t>(time_sync.source);
    message.selected_time_source = static_cast<std::uint8_t>(selected_source);
    message.sync_generation = time_sync.sync_generation;
    message.sync_age_ms = time_sync.sync_age_ms;
    message.estimated_error_ns = time_sync.estimated_error_ns;
    message.absolute_time_valid = time_sync.absolute_time_valid();
    message.sensor_time_mapping_valid =
        time_sync.sensor_time_mapping_valid();
    message.raw_timestamp_ns = raw_timestamps;
    message.synchronized_timestamp_ns = synchronized_timestamps;
    message.exposure_duration_us = exposure_duration_us;
    message.exposure_duration_valid = exposure_duration_valid;
    for (std::size_t camera = 0; camera < publications.size(); ++camera) {
      if (aggregate_enabled_) message.images[camera] = *publications[camera].image;
    }
    const auto copy_wall_ns = steady_now_ns() - copy_start;
    counters_.aggregate_copy_wall_ns_total.fetch_add(copy_wall_ns);
    update_maximum(counters_.aggregate_copy_wall_ns_max, copy_wall_ns);
    if (image_group_enabled_) {
      orbvi_usb_msgs::msg::ImageGroup group_message;
      group_message.header = message.header;
      group_message.group_sequence = message.group_sequence;
      group_message.boot_id = message.boot_id;
      group_message.session_id = message.session_id;
      group_message.sync_state = message.sync_state;
      group_message.clock_domain = message.clock_domain;
      group_message.device_time_source = message.device_time_source;
      group_message.selected_time_source = message.selected_time_source;
      group_message.sync_generation = message.sync_generation;
      group_message.sync_age_ms = message.sync_age_ms;
      group_message.estimated_error_ns = message.estimated_error_ns;
      group_message.absolute_time_valid = message.absolute_time_valid;
      group_message.sensor_time_mapping_valid = message.sensor_time_mapping_valid;
      group_message.raw_timestamp_ns = message.raw_timestamp_ns;
      group_message.synchronized_timestamp_ns = message.synchronized_timestamp_ns;
      group_message.exposure_duration_us = message.exposure_duration_us;
      group_message.exposure_duration_valid = message.exposure_duration_valid;
      for (std::size_t camera = 0; camera < 4; ++camera) {
        auto& image = *publications[camera].image;
        auto& frame = group_message.frames[camera];
        frame.header = image.header;
        frame.camera_id = static_cast<std::uint32_t>(camera);
        frame.width = image.width; frame.height = image.height;
        frame.encoding = image.encoding; frame.stride_y = image.step;
        frame.stride_uv = image.encoding == "nv12" ? image.step : 0;
        if (publish_individual_) frame.data = image.data;
        else frame.data = std::move(image.data);
      }
      image_group_publisher_->publish(std::move(group_message));
    }
    if (aggregate_enabled_) aggregate_publisher_->publish(std::move(message));
    ++counters_.aggregate_groups_published;
    return true;
  }

  void image_loop() {
    ImageGroup group;
    while (image_queue_->wait_pop(group)) {
      // Serialize strict selection through publication for both streams. A
      // timeline transition cannot overtake an in-flight old-generation group.
      std::unique_lock<std::mutex> timeline_lock(strict_timeline_gate_, std::defer_lock);
      if (require_device_sync_) timeline_lock.lock();
      AtomicGaugeGuard processing(counters_.image_groups_processing);
      const auto pipeline_start = steady_now_ns();
      std::uint64_t latest_receive_ns = 0;
      for (std::size_t camera = 0; camera < 4; ++camera) {
        if ((group.camera_mask & (1U << camera)) == 0) continue;
        latest_receive_ns = std::max(
            latest_receive_ns,
            group.frames[camera].message.host_receive_steady_ns);
      }
      if (pipeline_start >= latest_receive_ns) {
        update_maximum(counters_.image_queue_wait_ns_max,
                       pipeline_start - latest_receive_ns);
      }
      if (!group.complete()) {
        ++counters_.image_groups_crc_dropped;
        continue;
      }
      if (group.session_generation != session_generation_.load()) {
        ++counters_.image_groups_stale_dropped;
        continue;
      }
      std::array<ImagePublication, 4> publications;
      std::array<std::int64_t, 4> mapped_times{};
      std::array<std::uint64_t, 4> raw_timestamps{};
      std::array<std::uint64_t, 4> synchronized_timestamps{};
      std::size_t reference_camera = 0;
      while (reference_camera < 4 && !(group.camera_mask & (1U << reference_camera))) ++reference_camera;
      TimeSyncMetadata group_time_sync = group.frames[reference_camera].descriptor.time_sync;
      std::array<std::uint32_t, 4> exposure_duration_us{};
      std::array<bool, 4> exposure_duration_valid{};
      bool consistent = true;
      for (std::size_t camera = 0; camera < 4; ++camera) {
        if (!(group.camera_mask & (1U << camera))) continue;
        const auto& frame = group.frames[camera];
        const auto& metadata = frame.descriptor.time_sync;
        const auto& reference = group_time_sync;
        if (frame.descriptor.camera_id != camera ||
            frame.message.header.session_id != group.frames[reference_camera].message.header.session_id ||
            (frame.descriptor.pixel_format == PixelFormat::nv12 && group.camera_mask != 0x0f) ||
            metadata.version != reference.version || metadata.state != reference.state ||
            metadata.clock_domain != reference.clock_domain || metadata.source != reference.source ||
            metadata.flags != reference.flags || metadata.sync_generation != reference.sync_generation ||
            metadata.sync_age_ms != reference.sync_age_ms ||
            metadata.estimated_error_ns != reference.estimated_error_ns ||
            metadata.session_id != reference.session_id ||
            (metadata.version != 0 && metadata.session_id != frame.message.header.session_id.bytes)) {
          consistent = false; break;
        }
        synchronized_timestamps[camera] = metadata.synchronized_timestamp_ns;
        exposure_duration_us[camera] = frame.descriptor.exposure_duration_us;
        exposure_duration_valid[camera] = frame.descriptor.exposure_duration_valid;
      }
      if (!consistent) {
        ++counters_.time_session_mismatches;
        continue;
      }
      // One group timestamp is selected from the latest original capture time.
      for (const auto& frame : group.frames)
        if (frame.descriptor.time_sync.synchronized_timestamp_ns > group_time_sync.synchronized_timestamp_ns)
          group_time_sync = frame.descriptor.time_sync;
      SelectedTimeSource selected_source =
          SelectedTimeSource::host_fallback;
      std::array<ImagePreparationRequest, 4> requests;
      std::array<ImagePreparationResult, 4> results;
      bool valid = true;
      if (automatic_timestamp_selection_) {
        std::int64_t latest_receive_ros = 0;
        for (std::size_t camera = 0; camera < 4; ++camera) {
          if ((group.camera_mask & (1U << camera)) == 0) continue;
          latest_receive_ros = std::max(
              latest_receive_ros,
              group.frames[camera].message.host_receive_ros_ns);
        }
        std::int64_t group_stamp = 0;
        if (!select_automatic_timestamp(*image_timestamp_selector_,
                                        group_time_sync,
                                        latest_receive_ros, true,
                                        group_stamp, &selected_source)) {
          ++counters_.image_groups_mapping_dropped;
          continue;
        }
        mapped_times.fill(group_stamp);
      }
      for (std::size_t camera = 0; camera < 4; ++camera) {
        if ((group.camera_mask & (1U << camera)) == 0) continue;
        const auto& frame = group.frames[camera];
        raw_timestamps[camera] = frame.message.header.timestamp_ns;
        if (!automatic_timestamp_selection_) {
          const auto mapping = wait_for_mapped_time(
              frame.message.header.timestamp_ns, group.session_generation,
              mapped_times[camera]);
          if (mapping == MappingWaitResult::stopping) return;
          if (mapping == MappingWaitResult::stale) {
            ++counters_.image_groups_stale_dropped;
            valid = false;
            break;
          }
          if (mapping == MappingWaitResult::invalid) {
            ++counters_.image_groups_mapping_dropped;
            valid = false;
            break;
          }
        }
        auto& request = requests[camera];
        request.present = true;
        request.descriptor = frame.descriptor;
        request.pixels =
            frame.message.payload.data() + image_descriptor_size(frame.descriptor.payload_version);
        request.pixel_bytes = frame.descriptor.data_size;
        request.rotation = rotations_[camera];
        request.verify_data_crc = true;
        request.expected_data_crc32 = frame.descriptor.data_crc32;
      }
      if (!valid) continue;

      if (!automatic_timestamp_selection_ && (image_group_enabled_ || aggregate_enabled_)) {
        // Keep per-camera capture times in metadata, but choose one latest
        // mapped publication stamp for this complete atomic sample.
        const auto group_stamp = *std::max_element(mapped_times.begin(), mapped_times.end());
        mapped_times.fill(group_stamp);
      }

      const auto prepare_start = steady_now_ns();
      std::string preparation_error;
      if (!image_preparer_->prepare(requests, results, preparation_error)) {
        ++counters_.image_groups_transform_dropped;
        RCLCPP_ERROR(get_logger(), "image group preparation failed: %s",
                     preparation_error.c_str());
        continue;
      }
      const auto prepare_wall_ns = steady_now_ns() - prepare_start;
      ++counters_.image_prepare_batches;
      counters_.image_prepare_group_wall_ns_total.fetch_add(prepare_wall_ns);
      update_maximum(counters_.image_prepare_group_wall_ns_max,
                     prepare_wall_ns);

      for (std::size_t camera = 0; camera < 4; ++camera) {
        if (!results[camera].present) continue;
        counters_.image_crc_worker_ns_total.fetch_add(
            results[camera].crc_wall_ns);
        update_maximum(counters_.image_crc_worker_ns_max,
                       results[camera].crc_wall_ns);
        counters_.image_transform_worker_ns_total.fetch_add(
            results[camera].transform_wall_ns);
        update_maximum(counters_.image_transform_worker_ns_max,
                       results[camera].transform_wall_ns);
        if (results[camera].crc_mismatch) {
          ++counters_.image_groups_crc_dropped;
          RCLCPP_ERROR(get_logger(), "camera%zu image rejected: %s", camera,
                       results[camera].error.c_str());
          valid = false;
          break;
        }
        if (!results[camera].success) {
          ++counters_.image_groups_transform_dropped;
          RCLCPP_ERROR(get_logger(), "camera%zu image rejected: %s", camera,
                       results[camera].error.c_str());
          valid = false;
          break;
        }
      }
      if (!valid) continue;

      for (std::size_t camera = 0; camera < 4; ++camera) {
        if (!results[camera].present) continue;
        const auto& frame = group.frames[camera];
        auto& prepared = results[camera].image;
        auto& publication = publications[camera];
        publication.present = true;
        publication.image = std::make_unique<sensor_msgs::msg::Image>();
        publication.image->header.stamp =
            rclcpp::Time(mapped_times[camera], get_clock()->get_clock_type());
        publication.image->header.frame_id = frame_ids_[camera];
        publication.image->height = prepared.height;
        publication.image->width = prepared.width;
        publication.image->encoding = prepared.ros_encoding;
        publication.image->is_bigendian = 0;
        publication.image->step = prepared.step;
        publication.image->data = std::move(prepared.data);
        {
          std::lock_guard<std::mutex> lock(camera_status_mutex_);
          last_encodings_[camera] = publication.image->encoding;
          last_pixel_formats_[camera] = frame.descriptor.pixel_format;
          last_widths_[camera] = publication.image->width;
          last_heights_[camera] = publication.image->height;
        }
      }
      std::lock_guard<std::mutex> publish_lock(image_publish_gate_);
      if (group.session_generation != session_generation_.load()) {
        ++counters_.image_groups_stale_dropped;
        continue;
      }
      const auto publish_start = steady_now_ns();
      if (!publish_aggregate_group(group.group_id, 0, group_time_sync,
                                   selected_source, raw_timestamps,
                                   synchronized_timestamps,
                                   exposure_duration_us,
                                   exposure_duration_valid, publications)) {
        continue;
      }
      for (std::size_t camera = 0; camera < 4; ++camera) {
        if (!publications[camera].present) continue;
        if (publish_individual_) image_publishers_[camera]->publish(std::move(publications[camera].image));
      }
      const auto publish_wall_ns = steady_now_ns() - publish_start;
      counters_.image_publish_group_wall_ns_total.fetch_add(publish_wall_ns);
      update_maximum(counters_.image_publish_group_wall_ns_max,
                     publish_wall_ns);
      const auto pipeline_wall_ns = steady_now_ns() - pipeline_start;
      counters_.image_pipeline_group_wall_ns_total.fetch_add(pipeline_wall_ns);
      update_maximum(counters_.image_pipeline_group_wall_ns_max,
                     pipeline_wall_ns);
      ++counters_.image_groups_published;
    }
  }

  void raw8_image_loop() {
    Raw8Work work;
    while (raw8_queue_->wait_pop(work)) {
      // Serialize strict selection through publication for both streams. A
      // timeline transition cannot overtake an in-flight old-generation group.
      std::unique_lock<std::mutex> timeline_lock(strict_timeline_gate_, std::defer_lock);
      if (require_device_sync_) timeline_lock.lock();
      AtomicGaugeGuard processing(counters_.image_groups_processing);
      const auto pipeline_start = steady_now_ns();
      if (pipeline_start >= work.frame.host_receive_steady_ns) {
        update_maximum(counters_.image_queue_wait_ns_max,
                       pipeline_start - work.frame.host_receive_steady_ns);
      }
      if (work.session_generation != session_generation_.load()) {
        ++counters_.image_groups_stale_dropped;
        continue;
      }

      std::array<const Raw8UvcCameraMetadata*, 4> metadata{};
      bool valid = true;
      for (const auto& camera : work.frame.metadata.camera) {
        if (camera.camera_id >= metadata.size() ||
            metadata[camera.camera_id] != nullptr ||
            (camera.status & kRaw8CameraValid) == 0) {
          valid = false;
          break;
        }
        metadata[camera.camera_id] = &camera;
      }
      if (!valid ||
          std::any_of(metadata.begin(), metadata.end(),
                      [](const auto* value) { return value == nullptr; })) {
        ++counters_.image_groups_transform_dropped;
        continue;
      }

      std::array<ImageDescriptor, 4> descriptors;
      std::array<std::int64_t, 4> mapped_times{};
      std::array<std::uint64_t, 4> raw_timestamps{};
      std::array<std::uint64_t, 4> synchronized_timestamps =
          work.frame.metadata.camera_synchronized_timestamp_ns;
      auto group_time_sync = work.frame.metadata.time_sync;
      for (std::size_t camera = 0; camera < 4; ++camera) {
        if (synchronized_timestamps[camera] > group_time_sync.synchronized_timestamp_ns) {
          group_time_sync.synchronized_timestamp_ns = synchronized_timestamps[camera];
          group_time_sync.raw_timestamp_ns = metadata[camera]->exposure_start_ns;
        }
      }
      std::array<std::uint32_t, 4> exposure_duration_us{};
      std::array<bool, 4> exposure_duration_valid{};
      std::array<ImagePreparationRequest, 4> requests;
      std::array<ImagePreparationResult, 4> results;
      SelectedTimeSource selected_source =
          SelectedTimeSource::host_fallback;
      if (automatic_timestamp_selection_) {
        std::int64_t group_stamp = 0;
        if (!select_automatic_timestamp(
                *image_timestamp_selector_, group_time_sync,
                work.host_receive_ros_ns, true, group_stamp,
                &selected_source)) {
          ++counters_.image_groups_mapping_dropped;
          continue;
        }
        // Selection is intentionally atomic for all four cameras. Per-camera
        // raw/synchronized values remain available in the UVC metadata.
        mapped_times.fill(group_stamp);
      }
      for (std::size_t camera = 0; camera < 4; ++camera) {
        raw_timestamps[camera] = metadata[camera]->exposure_start_ns;
        exposure_duration_us[camera] = metadata[camera]->exposure_us;
        exposure_duration_valid[camera] =
            (metadata[camera]->status &
             kRaw8CameraExposureDurationValid) != 0;
        const auto filter = raw8_color_filter(metadata[camera]->pixel_format);
        if (filter == ColorFilter::unknown ||
            work.frame.planes[camera].size() !=
                static_cast<std::size_t>(kRaw8CameraWidth) *
                    kRaw8CameraHeight) {
          valid = false;
          break;
        }
        if (!automatic_timestamp_selection_) {
          const auto mapping = wait_for_mapped_time(
              metadata[camera]->exposure_start_ns, work.session_generation,
              mapped_times[camera]);
          if (mapping == MappingWaitResult::stopping) return;
          if (mapping == MappingWaitResult::stale) {
            ++counters_.image_groups_stale_dropped;
            valid = false;
            break;
          }
          if (mapping == MappingWaitResult::invalid) {
            ++counters_.image_groups_mapping_dropped;
            valid = false;
            break;
          }
        }

        auto& descriptor = descriptors[camera];
        descriptor.payload_version = 1;
        descriptor.camera_id = static_cast<std::uint32_t>(camera);
        descriptor.frame_id = static_cast<std::uint32_t>(
            work.frame.metadata.group_sequence);
        descriptor.sync_group_id = descriptor.frame_id;
        descriptor.width = kRaw8CameraWidth;
        descriptor.height = kRaw8CameraHeight;
        descriptor.stride = kRaw8CameraWidth;
        descriptor.pixel_format = PixelFormat::raw8;
        descriptor.data_size = static_cast<std::uint32_t>(
            work.frame.planes[camera].size());
        descriptor.system_timestamp_ns =
            work.frame.metadata.device_send_time_ns;
        descriptor.color_filter = filter;
        descriptor.orientation = ImageOrientation::native;

        auto& request = requests[camera];
        request.present = true;
        request.descriptor = descriptor;
        request.pixels = work.frame.planes[camera].data();
        request.pixel_bytes = work.frame.planes[camera].size();
        request.rotation = rotations_[camera];
      }
      if (!valid) {
        ++counters_.image_groups_transform_dropped;
        continue;
      }

      if (!automatic_timestamp_selection_ && (image_group_enabled_ || aggregate_enabled_)) {
        // Keep per-camera capture times in metadata, but choose one latest
        // mapped publication stamp for this complete atomic sample.
        const auto group_stamp = *std::max_element(mapped_times.begin(), mapped_times.end());
        mapped_times.fill(group_stamp);
      }

      const auto prepare_start = steady_now_ns();
      std::string preparation_error;
      if (!image_preparer_->prepare(requests, results, preparation_error)) {
        ++counters_.image_groups_transform_dropped;
        RCLCPP_ERROR(get_logger(), "RAW8 image preparation failed: %s",
                     preparation_error.c_str());
        continue;
      }
      const auto prepare_wall_ns = steady_now_ns() - prepare_start;
      ++counters_.image_prepare_batches;
      counters_.image_prepare_group_wall_ns_total.fetch_add(prepare_wall_ns);
      update_maximum(counters_.image_prepare_group_wall_ns_max,
                     prepare_wall_ns);

      std::array<ImagePublication, 4> publications;
      for (std::size_t camera = 0; camera < 4; ++camera) {
        if (!results[camera].success) {
          ++counters_.image_groups_transform_dropped;
          RCLCPP_ERROR(get_logger(), "RAW8 camera%zu rejected: %s", camera,
                       results[camera].error.c_str());
          valid = false;
          break;
        }
        counters_.image_transform_worker_ns_total.fetch_add(
            results[camera].transform_wall_ns);
        update_maximum(counters_.image_transform_worker_ns_max,
                       results[camera].transform_wall_ns);
        auto& prepared = results[camera].image;
        auto& publication = publications[camera];
        publication.present = true;
        publication.image = std::make_unique<sensor_msgs::msg::Image>();
        publication.image->header.stamp =
            rclcpp::Time(mapped_times[camera], get_clock()->get_clock_type());
        publication.image->header.frame_id = frame_ids_[camera];
        publication.image->height = prepared.height;
        publication.image->width = prepared.width;
        publication.image->encoding = prepared.ros_encoding;
        publication.image->is_bigendian = 0;
        publication.image->step = prepared.step;
        publication.image->data = std::move(prepared.data);
        {
          std::lock_guard<std::mutex> lock(camera_status_mutex_);
          last_encodings_[camera] = publication.image->encoding;
          last_pixel_formats_[camera] = PixelFormat::raw8;
          last_widths_[camera] = publication.image->width;
          last_heights_[camera] = publication.image->height;
        }
      }
      if (!valid) continue;

      std::lock_guard<std::mutex> publish_lock(image_publish_gate_);
      if (work.session_generation != session_generation_.load()) {
        ++counters_.image_groups_stale_dropped;
        continue;
      }
      const auto publish_start = steady_now_ns();
      if (!publish_aggregate_group(
              work.frame.metadata.group_sequence,
              work.frame.metadata.boot_id, group_time_sync,
              selected_source, raw_timestamps, synchronized_timestamps,
              exposure_duration_us, exposure_duration_valid,
              publications)) {
        continue;
      }
      for (std::size_t camera = 0; camera < 4; ++camera) {
        if (publish_individual_) image_publishers_[camera]->publish(
            std::move(publications[camera].image));
      }
      const auto publish_wall_ns = steady_now_ns() - publish_start;
      counters_.image_publish_group_wall_ns_total.fetch_add(publish_wall_ns);
      update_maximum(counters_.image_publish_group_wall_ns_max,
                     publish_wall_ns);
      const auto pipeline_wall_ns = steady_now_ns() - pipeline_start;
      counters_.image_pipeline_group_wall_ns_total.fetch_add(pipeline_wall_ns);
      update_maximum(counters_.image_pipeline_group_wall_ns_max,
                     pipeline_wall_ns);
      ++counters_.image_groups_published;
    }
  }

  void imu_loop() {
    ImuWork work;
    while (imu_queue_->wait_pop(work)) {
      // Serialize strict selection through publication for both streams. A
      // timeline transition cannot overtake an in-flight old-generation group.
      std::unique_lock<std::mutex> timeline_lock(strict_timeline_gate_, std::defer_lock);
      if (require_device_sync_) timeline_lock.lock();
      if (work.session_generation != session_generation_.load()) {
        ++counters_.imu_stale_dropped;
        continue;
      }
      ImuSample sample;
      std::string error;
      if (!decode_imu_payload(work.message.payload.data(),
                              work.message.payload.size(), sample, error)) {
        ++counters_.imu_decode_dropped;
        continue;
      }
      if (sample.time_sync.version != 0 &&
          sample.time_sync.session_id != work.message.header.session_id.bytes) {
        ++counters_.time_session_mismatches;
        ++counters_.imu_stale_dropped;
        continue;
      }
      std::int64_t mapped = 0;
      if (automatic_timestamp_selection_) {
        if (!select_automatic_timestamp(
                *imu_timestamp_selector_, sample.time_sync,
                work.message.host_receive_ros_ns, false, mapped)) {
          ++counters_.imu_mapping_dropped;
          continue;
        }
      } else {
        const auto mapping = wait_for_mapped_time(
            work.message.header.timestamp_ns, work.session_generation, mapped);
        if (mapping == MappingWaitResult::stopping) return;
        if (mapping == MappingWaitResult::stale) {
          ++counters_.imu_stale_dropped;
          continue;
        }
        if (mapping == MappingWaitResult::invalid) {
          ++counters_.imu_mapping_dropped;
          continue;
        }
      }
      auto message = std::make_unique<sensor_msgs::msg::Imu>();
      message->header.stamp =
          rclcpp::Time(mapped, get_clock()->get_clock_type());
      message->header.frame_id = imu_frame_id_;
      message->linear_acceleration.x = sample.accel_mps2[0];
      message->linear_acceleration.y = sample.accel_mps2[1];
      message->linear_acceleration.z = sample.accel_mps2[2];
      message->angular_velocity.x = sample.gyro_radps[0];
      message->angular_velocity.y = sample.gyro_radps[1];
      message->angular_velocity.z = sample.gyro_radps[2];
      message->orientation_covariance[0] = -1.0;
      std::lock_guard<std::mutex> publish_lock(imu_publish_gate_);
      if (work.session_generation != session_generation_.load()) {
        ++counters_.imu_stale_dropped;
        continue;
      }
      imu_publisher_->publish(std::move(message));
      {
        std::lock_guard<std::mutex> lock(imu_status_mutex_);
        last_temperature_c_ = sample.temperature_c;
        last_imu_sequence_ = sample.sample_sequence;
        last_fsync_sequence_ = sample.fsync_sequence;
        last_fsync_valid_ = (sample.status & kImuStatusFsyncValid) != 0;
      }
      ++counters_.imu_published;
    }
  }

  DiagnosticStatus mapper_diagnostic(const std::string& name,
                                     const TimeMapperStatus& state) const {
    DiagnosticStatus status;
    status.name = name;
    status.hardware_id = "ORBVI-4P";
    if (map_board_clock_to_host_) {
      const auto mapped = board_host_mapper_->status();
      const bool external = external_capture_active_.load();
      const bool residual_ok = mapped.latest_delivery_residual_ns >= -state.delivery_residual_limit_ns &&
          mapped.latest_delivery_residual_ns <= state.delivery_residual_limit_ns;
      status.level = external || (mapped.ready && residual_ok)
          ? DiagnosticStatus::OK : DiagnosticStatus::WARN;
      status.message = external ? "external UTC acquisition time active; software mapper on standby"
          : !mapped.ready ? mapped.error
          : residual_ok ? "shared acquisition-to-host offset ready"
                        : "shared offset ready; delivery/drift residual exceeds audit limit";
      status.values = {
          numeric_value("valid", external || mapped.observations != 0),
          numeric_value("ready", external || mapped.ready),
          numeric_value("host_mapping_ready", mapped.ready),
          numeric_value("model_revision", mapped.model_revision),
          numeric_value("sync_generation", mapped.sync_generation),
          numeric_value("accepted_observations", mapped.observations),
          numeric_value("rejected_observations", mapped.invalid_observations + mapped.obsolete_observations),
          numeric_value("calibration_span_ns", mapped.calibration_span_ns),
          numeric_value("board_to_host_offset_ns", mapped.board_to_host_offset_ns),
          numeric_value("latest_delivery_residual_ns", mapped.latest_delivery_residual_ns),
          numeric_value("minimum_delivery_residual_ns", mapped.minimum_delivery_residual_ns),
          numeric_value("maximum_delivery_residual_ns", mapped.maximum_delivery_residual_ns),
          numeric_value("delivery_residual_limit_ns", state.delivery_residual_limit_ns),
          numeric_value("residual_within_limit", external || residual_ok),
          numeric_value("model_resets", mapped.resets),
          numeric_value("host_clock_jumps", mapped.host_clock_jumps),
          numeric_value("obsolete_observations", mapped.obsolete_observations),
          key_value("mapping_model", "host = board_common_acquisition + frozen lower-envelope offset; identical offset for images and IMU"),
          key_value("source_clock_domain", "synchronized_timestamp_ns in shared board realtime; raw sensor clock domains are not mixed"),
          key_value("accuracy_limit", "one-way fixed USB delay is not separable; no continuous frequency-drift correction")};
      return status;
    }
    if (!state.valid) {
      status.level = DiagnosticStatus::ERROR;
      status.message = state.error.empty() ? "mapping invalid" : state.error;
    } else if (!state.ready) {
      status.level = DiagnosticStatus::WARN;
      status.message = "warming up; sensor publication is suppressed";
    } else if (!state.residual_within_limit) {
      status.level = DiagnosticStatus::WARN;
      status.message = "delivery residual exceeds configured audit limit";
    } else {
      status.level = DiagnosticStatus::OK;
      status.message = "lower-envelope monotonic-to-ROS mapping ready";
    }
    status.values.push_back(numeric_value(
        "producer_start_monotonic_ns", state.producer_start_monotonic_ns));
    status.values.push_back(
        numeric_value("accepted_observations", state.accepted_observations));
    status.values.push_back(
        numeric_value("rejected_observations", state.rejected_observations));
    status.values.push_back(numeric_value(
        "board_to_host_steady_offset_ns",
        state.board_to_host_steady_offset_ns));
    status.values.push_back(numeric_value(
        "ros_to_host_steady_offset_ns", state.ros_to_host_steady_offset_ns));
    status.values.push_back(numeric_value(
        "latest_delivery_residual_ns", state.latest_delivery_residual_ns));
    status.values.push_back(numeric_value(
        "maximum_delivery_residual_ns", state.maximum_delivery_residual_ns));
    status.values.push_back(
        numeric_value("delivery_residual_limit_ns",
                      state.delivery_residual_limit_ns));
    status.values.push_back(numeric_value("valid", state.valid));
    status.values.push_back(numeric_value("ready", state.ready));
    status.values.push_back(numeric_value("residual_within_limit",
                                          state.residual_within_limit));
    status.values.push_back(key_value(
        "mapping_model",
        "ROS = board_monotonic + lower-envelope(board_to_host_steady) + "
        "ROS_minus_host_steady; fixed minimum one-way delay is not separable"));
    status.values.push_back(key_value(
        "source_clock_domain",
        camera_transport_ == "uvc-raw8"
            ? "UVC image metadata identifies sensor_hardware; Bulk IMU uses "
              "its original sample clock; shared-domain accuracy remains "
              "subject to hardware time-sync validation"
            : "shared producer timestamp domain used by X5US images and IMU"));
    return status;
  }

  void publish_diagnostics() {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = get_clock()->now();
    DiagnosticStatus usb_status;
    usb_status.name = transport_mode_ == "usb" ? "orbvi_4p_driver/usb"
                                                : "orbvi_4p_driver/replay";
    usb_status.hardware_id = "ORBVI-4P";
    if (transport_mode_ == "replay") {
      std::string replay_error;
      {
        std::lock_guard<std::mutex> lock(replay_status_mutex_);
        replay_error = replay_error_;
      }
      usb_status.level = replay_error.empty() ? DiagnosticStatus::WARN
                                               : DiagnosticStatus::ERROR;
      usb_status.message = replay_error.empty()
                               ? "file replay; not a USB or live-hardware test"
                               : replay_error;
      usb_status.values = {
          key_value("transport_mode", "replay"),
          key_value("path", replay_path_),
          numeric_value("bytes", replay_bytes_.load()),
          numeric_value("complete", replay_complete_.load()),
          key_value("evidence_limit",
                    "validates parser/ROS publication only; proves no USB "
                    "throughput, live timing, or hardware behavior")};
    } else {
      const auto usb = usb_source_->snapshot();
      if (!usb.connected) {
        usb_status.level = DiagnosticStatus::ERROR;
        usb_status.message = usb.last_error.empty() ? "USB disconnected"
                                                     : usb.last_error;
      } else if (!usb.superspeed) {
        usb_status.level = DiagnosticStatus::ERROR;
        usb_status.message = "USB is below SuperSpeed";
      } else {
        usb_status.level = DiagnosticStatus::OK;
        usb_status.message = camera_transport_ == "uvc-raw8"
                                 ? "Bulk IMU/control connected"
                                 : "Bulk image/IMU/control connected";
      }
      usb_status.values = {
          key_value("transport_mode", "usb"),
          key_value("direction", "bulk_in_data_x5uc_control_out"),
          numeric_value("running", usb.running),
          numeric_value("connected", usb.connected),
          numeric_value("superspeed", usb.superspeed),
          numeric_value("require_superspeed", usb_options_.require_superspeed),
          numeric_value("configured_transfers", usb_options_.transfers),
          numeric_value("configured_transfer_size", usb_options_.transfer_size),
          numeric_value("control_enabled", usb_options_.manage_stream),
          numeric_value("control_requests", usb.control_requests),
          numeric_value("control_errors", usb.control_errors),
          numeric_value("speed_mbps", usb.speed_mbps),
          numeric_value("connections", usb.connections),
          numeric_value("disconnects", usb.disconnects),
          numeric_value("bytes", usb.bytes),
          numeric_value("transfers", usb.transfers),
          numeric_value("errors", usb.errors)};
      {
        std::lock_guard<std::mutex> lock(parser_input_mutex_);
        usb_status.values.push_back(numeric_value(
            "parser_queue_capacity_bytes", parser_input_capacity_bytes_));
        usb_status.values.push_back(
            numeric_value("parser_queue_bytes", parser_input_bytes_));
        usb_status.values.push_back(numeric_value(
            "parser_queue_chunks", parser_input_queue_.size()));
        usb_status.values.push_back(numeric_value(
            "parser_queue_high_watermark_bytes",
            parser_input_high_watermark_bytes_));
        usb_status.values.push_back(numeric_value(
            "parser_queue_high_watermark_chunks",
            parser_input_high_watermark_chunks_));
        usb_status.values.push_back(numeric_value(
            "parser_queue_overflows",
            counters_.parser_input_overflows.load()));
        usb_status.values.push_back(numeric_value(
            "parser_worker_errors",
            counters_.parser_input_worker_errors.load()));
      }
    }
    array.status.push_back(std::move(usb_status));

    if (camera_transport_ == "uvc-raw8") {
      DiagnosticStatus uvc_status;
      uvc_status.name = "orbvi_4p_driver/uvc_raw8";
      uvc_status.hardware_id = "ORBVI-4P";
      const auto metrics = raw8_source_->metrics();
      if (!metrics.connected) {
        uvc_status.level = DiagnosticStatus::ERROR;
        uvc_status.message = metrics.last_error.empty()
                                 ? "RAW8 UVC capture disconnected"
                                 : metrics.last_error;
      } else if (metrics.malformed_frames != 0 ||
                 metrics.sequence_regressions != 0) {
        uvc_status.level = DiagnosticStatus::ERROR;
        uvc_status.message = "RAW8 UVC integrity errors observed";
      } else if (metrics.sequence_gaps != 0 ||
                 metrics.callback_rejections != 0) {
        uvc_status.level = DiagnosticStatus::WARN;
        uvc_status.message = "RAW8 UVC frame loss observed";
      } else {
        uvc_status.level = DiagnosticStatus::OK;
        uvc_status.message = "four-camera RAW8 UVC stream connected";
      }
      uvc_status.values = {
          key_value("device", raw8_options_.device),
          key_value("declared_container", "YUYV 2560x1089@30"),
          key_value("effective_payload", "four 1280x1088 RAW8 planes"),
          key_value("transport_order", "cam0,cam1,cam3,cam2"),
          key_value("conversion", "RAW10 sample >> 2 (lossy, explicit)"),
          numeric_value("connected", metrics.connected),
          numeric_value("connections", metrics.connections),
          numeric_value("reconnects", metrics.reconnects),
          numeric_value("frames_dequeued", metrics.frames_dequeued),
          numeric_value("frames_delivered", metrics.frames_delivered),
          numeric_value("empty_frames", metrics.empty_frames),
          numeric_value("startup_discarded_frames",
                        metrics.startup_discarded_frames),
          numeric_value("malformed_frames", metrics.malformed_frames),
          numeric_value("callback_rejections", metrics.callback_rejections),
          numeric_value("sequence_gaps", metrics.sequence_gaps),
          numeric_value("sequence_regressions",
                        metrics.sequence_regressions),
          numeric_value("last_sequence", metrics.last_sequence),
          numeric_value("last_boot_id", metrics.last_boot_id),
          numeric_value("bytes", metrics.bytes),
          numeric_value("queue_groups", raw8_queue_->size()),
          numeric_value("queue_capacity_groups", raw8_queue_->capacity()),
          numeric_value("queue_high_watermark_groups",
                        raw8_queue_->high_watermark())};
      array.status.push_back(std::move(uvc_status));
    }

    DiagnosticStatus stream_status;
    stream_status.name = "orbvi_4p_driver/x5us";
    stream_status.hardware_id = "ORBVI-4P";
    bool active = false;
    SessionId session;
    SessionInfo info;
    TimeMapperStatus shared_mapper_state;
    {
      std::lock_guard<std::mutex> lock(session_mutex_);
      active = session_active_;
      session = active_session_id_;
      info = active_session_info_;
      shared_mapper_state = time_mapper_->status();
    }
    std::uint64_t malformed = 0;
    std::uint64_t discarded = 0;
    std::uint64_t checksum_errors = 0;
    std::uint64_t inactive_session_records = 0;
    std::uint64_t sequence_errors = 0;
    std::uint64_t sequence_gaps = 0;
    std::size_t parser_buffer = 0;
    {
      std::lock_guard<std::mutex> lock(parser_mutex_);
      malformed = parser_->malformed_headers();
      discarded = parser_->discarded_bytes();
      checksum_errors = parser_->checksum_errors();
      inactive_session_records = parser_->inactive_session_records();
      sequence_errors = parser_->sequence_errors();
      sequence_gaps = parser_->sequence_gaps();
      parser_buffer = parser_->buffered_bytes();
    }
    const auto protocol_drops = malformed + discarded + checksum_errors +
                                inactive_session_records + sequence_errors +
                                counters_.image_groups_crc_dropped.load() +
                                counters_.aggregate_groups_rejected.load() +
                                counters_.unsupported_messages.load();
    std::uint64_t camera_frame_id_gaps = 0;
    std::uint64_t camera_frame_id_reorders = 0;
    for (std::size_t camera = 0; camera < 4; ++camera) {
      camera_frame_id_gaps +=
          counters_.camera_frame_id_gaps[camera].load();
      camera_frame_id_reorders +=
          counters_.camera_frame_id_reorders[camera].load();
    }
    stream_status.level = !active || protocol_drops != 0
                              ? DiagnosticStatus::ERROR
                              : (counters_.image_groups_queue_dropped.load() != 0 ||
                                         counters_.imu_queue_dropped.load() != 0
                                     ? DiagnosticStatus::WARN
                                     : DiagnosticStatus::OK);
    stream_status.message = !active
                                ? "no active X5US v2 SESSION"
                                : (protocol_drops != 0
                                       ? "protocol/data integrity errors observed"
                                       : "strict X5US v2 session active");
    stream_status.values = {
        key_value("transport_mode", transport_mode_),
        key_value("camera_transport", camera_transport_),
        key_value("session_id", session_id_string(session)),
        numeric_value("session_generation_local", session_generation_.load()),
        numeric_value("producer_generation", info.producer_generation),
        numeric_value("camera_mask", info.camera_mask),
        numeric_value("parser_malformed_records", malformed),
        numeric_value("parser_discarded_bytes", discarded),
        numeric_value("parser_checksum_errors", checksum_errors),
        numeric_value("inactive_session_records", inactive_session_records),
        numeric_value("parser_sequence_errors", sequence_errors),
        numeric_value("parser_sequence_gaps", sequence_gaps),
        numeric_value("parser_buffered_bytes", parser_buffer),
        numeric_value("image_queue_groups",
                      camera_transport_ == "uvc-raw8" ? raw8_queue_->size()
                                                       : image_queue_->size()),
        numeric_value("image_queue_bytes",
                      camera_transport_ == "uvc-raw8" ? 0
                                                       : image_queue_->bytes()),
        numeric_value("image_queue_max_groups", image_queue_max_groups_),
        numeric_value("image_queue_max_bytes", image_queue_max_bytes_),
        numeric_value("image_queue_high_watermark_groups",
                      counters_.image_queue_high_watermark.load()),
        numeric_value("image_prepare_worker_threads",
                      image_preparer_->worker_count()),
        numeric_value("image_groups_processing",
                      counters_.image_groups_processing.load()),
        numeric_value("image_prepare_batches",
                      counters_.image_prepare_batches.load()),
        numeric_value("image_queue_wait_ns_max",
                      counters_.image_queue_wait_ns_max.load()),
        numeric_value("image_crc_worker_ns_total",
                      counters_.image_crc_worker_ns_total.load()),
        numeric_value("image_crc_worker_ns_max",
                      counters_.image_crc_worker_ns_max.load()),
        numeric_value("image_transform_worker_ns_total",
                      counters_.image_transform_worker_ns_total.load()),
        numeric_value("image_transform_worker_ns_max",
                      counters_.image_transform_worker_ns_max.load()),
        numeric_value("image_prepare_group_wall_ns_total",
                      counters_.image_prepare_group_wall_ns_total.load()),
        numeric_value("image_prepare_group_wall_ns_max",
                      counters_.image_prepare_group_wall_ns_max.load()),
        numeric_value("image_publish_group_wall_ns_total",
                      counters_.image_publish_group_wall_ns_total.load()),
        numeric_value("image_publish_group_wall_ns_max",
                      counters_.image_publish_group_wall_ns_max.load()),
        numeric_value("image_pipeline_group_wall_ns_total",
                      counters_.image_pipeline_group_wall_ns_total.load()),
        numeric_value("image_pipeline_group_wall_ns_max",
                      counters_.image_pipeline_group_wall_ns_max.load()),
        numeric_value("imu_queue_samples", imu_queue_->size()),
        numeric_value("imu_queue_capacity_samples", imu_queue_->capacity()),
        numeric_value("imu_queue_high_watermark_samples",
                      imu_queue_->high_watermark()),
        numeric_value("sensor_data_qos_depth", sensor_qos_depth_),
        key_value("image_qos_reliability", "best_effort"),
        key_value("imu_qos_reliability", "reliable"),
        key_value("dds_subscriber_drop_visibility",
                  "downstream DDS drops are not observable by this publisher"),
        numeric_value("image_groups_received",
                      counters_.image_groups_received.load()),
        numeric_value("image_groups_published",
                      counters_.image_groups_published.load()),
        numeric_value("aggregate_enabled", aggregate_enabled_),
        key_value("aggregate_topic", aggregate_topic_),
        key_value("aggregate_qos_reliability", aggregate_reliability_),
        numeric_value("aggregate_qos_depth", aggregate_qos_depth_),
        numeric_value("aggregate_groups_published",
                      counters_.aggregate_groups_published.load()),
        numeric_value("aggregate_groups_rejected",
                      counters_.aggregate_groups_rejected.load()),
        numeric_value("aggregate_copy_wall_ns_total",
                      counters_.aggregate_copy_wall_ns_total.load()),
        numeric_value("aggregate_copy_wall_ns_max",
                      counters_.aggregate_copy_wall_ns_max.load()),
        numeric_value("image_group_id_gaps",
                      counters_.image_group_id_gaps.load()),
        numeric_value("image_group_id_reorders",
                      counters_.image_group_id_reorders.load()),
        numeric_value("camera_frame_id_gaps", camera_frame_id_gaps),
        numeric_value("camera_frame_id_reorders", camera_frame_id_reorders),
        numeric_value("image_groups_crc_dropped",
                      counters_.image_groups_crc_dropped.load()),
        numeric_value("image_groups_queue_dropped",
                      counters_.image_groups_queue_dropped.load()),
        numeric_value("image_groups_stale_dropped",
                      counters_.image_groups_stale_dropped.load()),
        numeric_value("image_groups_mapping_dropped",
                      counters_.image_groups_mapping_dropped.load()),
        numeric_value("image_groups_transform_dropped",
                      counters_.image_groups_transform_dropped.load()),
        numeric_value("imu_received", counters_.imu_received.load()),
        numeric_value("imu_published", counters_.imu_published.load()),
        numeric_value("imu_queue_dropped",
                      counters_.imu_queue_dropped.load()),
        numeric_value("imu_stale_dropped",
                      counters_.imu_stale_dropped.load()),
        numeric_value("imu_mapping_dropped",
                      counters_.imu_mapping_dropped.load()),
        numeric_value("imu_decode_dropped",
                      counters_.imu_decode_dropped.load()),
        numeric_value("unsupported_messages",
                      counters_.unsupported_messages.load())};
    array.status.push_back(std::move(stream_status));

    for (std::size_t camera = 0; camera < 4; ++camera) {
      DiagnosticStatus status;
      status.name = "orbvi_4p_driver/camera" + std::to_string(camera);
      status.hardware_id = "ORBVI-4P";
      std::string encoding;
      PixelFormat format = PixelFormat::unknown;
      std::uint32_t width = 0;
      std::uint32_t height = 0;
      {
        std::lock_guard<std::mutex> lock(camera_status_mutex_);
        encoding = last_encodings_[camera];
        format = last_pixel_formats_[camera];
        width = last_widths_[camera];
        height = last_heights_[camera];
      }
      status.level = width && height ? DiagnosticStatus::OK : DiagnosticStatus::WARN;
      status.message = width && height ? "camera images received" : "no camera image received yet";
      status.values = {
          key_value("frame_id", frame_ids_[camera]),
          key_value("image_topic", image_topics_[camera]),
          numeric_value("additional_rotation_cw_degrees",
                        static_cast<unsigned>(rotations_[camera])),
          key_value("encoding", encoding.empty() ? "not-yet-received" : encoding),
          key_value("x5us_pixel_format", to_string(format)),
          numeric_value("width", width), numeric_value("height", height),
          key_value("wire_orientation_contract",
                    "descriptor orientation is already applied; configured "
                    "rotation is additional host-side rotation"),
          numeric_value("frame_id_gaps",
                        counters_.camera_frame_id_gaps[camera].load()),
          numeric_value("frame_id_reorders",
                        counters_.camera_frame_id_reorders[camera].load())};
      array.status.push_back(std::move(status));

      DiagnosticStatus mapper_status;
      const auto& state = shared_mapper_state;
      mapper_status.name = "orbvi_4p_driver/time/camera" +
                           std::to_string(camera);
      mapper_status.hardware_id = "ORBVI-4P";
      mapper_status.level = !state.valid
                                ? DiagnosticStatus::ERROR
                                : (!state.ready || !state.residual_within_limit
                                       ? DiagnosticStatus::WARN
                                       : DiagnosticStatus::OK);
      mapper_status.message = !state.valid
                                  ? (state.error.empty() ? "mapping invalid"
                                                         : state.error)
                                  : (!state.ready
                                         ? "warming up; publication suppressed"
                                         : (state.residual_within_limit
                                                ? "mapping ready"
                                                : "delivery residual too large"));
      if (map_board_clock_to_host_) mapper_status = mapper_diagnostic(mapper_status.name, state);
      else mapper_status.values = mapper_diagnostic("unused", state).values;
      array.status.push_back(std::move(mapper_status));
    }

    auto imu_time = mapper_diagnostic("orbvi_4p_driver/time/imu",
                                      shared_mapper_state);
    array.status.push_back(std::move(imu_time));
    DiagnosticStatus imu_status;
    imu_status.name = "orbvi_4p_driver/imu";
    imu_status.hardware_id = "ORBVI-4P";
    const auto imu_published = counters_.imu_published.load();
    if (counters_.imu_decode_dropped.load() != 0) {
      imu_status.level = DiagnosticStatus::ERROR;
      imu_status.message = "IMU payload decode errors observed";
    } else if (imu_published == 0) {
      imu_status.level = DiagnosticStatus::WARN;
      imu_status.message = "no IMU sample published yet";
    } else {
      imu_status.level = DiagnosticStatus::OK;
      imu_status.message = "orientation unavailable; covariance[0] is -1";
    }
    imu_status.values = {
        key_value("frame_id", imu_frame_id_),
        key_value("topic", imu_topic_),
        numeric_value("published_samples", imu_published)};
    if (imu_published != 0) {
      std::lock_guard<std::mutex> lock(imu_status_mutex_);
      imu_status.values.push_back(
          numeric_value("last_temperature_c", last_temperature_c_));
      imu_status.values.push_back(
          numeric_value("last_sample_sequence", last_imu_sequence_));
      imu_status.values.push_back(
          numeric_value("last_fsync_valid", last_fsync_valid_));
      imu_status.values.push_back(
          numeric_value("last_fsync_sequence", last_fsync_sequence_));
    }
    array.status.push_back(std::move(imu_status));
    DiagnosticStatus timestamp_status;
    timestamp_status.name = "orbvi_4p_driver/timestamp_selection";
    timestamp_status.hardware_id = "ORBVI-4P";
    const auto regressions = counters_.time_regressions.load();
    const auto mismatches = counters_.time_session_mismatches.load();
    const auto jumps = counters_.time_timeline_jumps.load();
    if (regressions != 0 || mismatches != 0) {
      timestamp_status.level = DiagnosticStatus::ERROR;
      timestamp_status.message =
          "timestamp regression or time-metadata session mismatch";
    } else if (counters_.time_strict_rejected.load() != 0 ||
               counters_.time_obsolete_generations.load() != 0 || jumps != 0 ||
               counters_.time_metadata_invalid.load() != 0 ||
               counters_.time_metadata_expired.load() != 0) {
      timestamp_status.level = DiagnosticStatus::WARN;
      timestamp_status.message =
          require_device_sync_ ? "device-time records rejected; inspect mapping/freshness and generation"
                               : "host fallback active or timestamp transition observed";
    } else if (map_board_clock_to_host_ && !external_capture_active_.load() &&
               !board_host_mapper_->status().ready) {
      timestamp_status.level = DiagnosticStatus::WARN;
      timestamp_status.message = "warming up the shared acquisition-to-host clock mapping";
    } else if (require_device_sync_ && counters_.selected_time_source.load() == 0) {
      timestamp_status.level = DiagnosticStatus::WARN;
      timestamp_status.message = "waiting for a usable board acquisition clock model";
    } else {
      timestamp_status.level = DiagnosticStatus::OK;
      timestamp_status.message = map_board_clock_to_host_
                                     ? (external_capture_active_.load()
                                            ? "external synchronized acquisition timestamps active"
                                            : "shared board acquisition timestamps mapped into host system epoch")
                                     : allow_board_clock_
                                     ? (counters_.selected_time_source.load() == static_cast<std::uint8_t>(SelectedTimeSource::board_clock)
                                            ? "board clock acquisition timestamps active; external UTC not locked"
                                            : "external acquisition timestamps active")
                                     : require_device_sync_ ? "strict device acquisition timestamps active" : automatic_timestamp_selection_
                                     ? (counters_.selected_time_source.load() == static_cast<std::uint8_t>(SelectedTimeSource::device_sync)
                                            ? "external synchronized acquisition timestamps active"
                                            : "host system receive timestamps active; external UTC unavailable")
                                     : "legacy monotonic mapping active";
    }
    timestamp_status.values = {
        key_value("policy", map_board_clock_to_host_ ? "device_or_host_mapped" : allow_board_clock_ ? "device_or_board" : require_device_sync_ ? "require_device_sync" : automatic_timestamp_selection_
                                ? "auto_device_or_host"
                                : "legacy_monotonic_map"),
        numeric_value("use_sim_time", use_sim_time_),
        numeric_value("image_device_sync_groups",
                      counters_.image_device_sync_stamps.load()),
        numeric_value("image_board_clock_groups", counters_.image_board_clock_stamps.load()),
        numeric_value("image_host_mapped_groups", counters_.image_host_mapped_stamps.load()),
        numeric_value("image_host_fallback_groups",
                      counters_.image_host_fallback_stamps.load()),
        numeric_value("imu_device_sync_samples",
                      counters_.imu_device_sync_stamps.load()),
        numeric_value("imu_board_clock_samples", counters_.imu_board_clock_stamps.load()),
        numeric_value("imu_host_mapped_samples", counters_.imu_host_mapped_stamps.load()),
        numeric_value("host_mapping_waiting", counters_.time_host_map_waiting.load()),
        numeric_value("selected_time_source", static_cast<unsigned>(counters_.selected_time_source.load())),
        numeric_value("imu_host_fallback_samples",
                      counters_.imu_host_fallback_stamps.load()),
        numeric_value("metadata_invalid",
                      counters_.time_metadata_invalid.load()),
        numeric_value("metadata_expired",
                      counters_.time_metadata_expired.load()),
        numeric_value("source_transitions",
                      counters_.time_source_transitions.load()),
        numeric_value("generation_transitions",
                      counters_.time_generation_transitions.load()),
        numeric_value("strict_rejected", counters_.time_strict_rejected.load()),
        numeric_value("obsolete_generation_rejected", counters_.time_obsolete_generations.load()),
        numeric_value("timestamp_regressions", regressions),
        numeric_value("timeline_jumps", jumps),
        numeric_value("session_mismatches", mismatches),
        key_value("host_fallback_semantics",
                  map_board_clock_to_host_ ? "receive-time fallback disabled; wait for valid shared acquisition mapping" :
                  "host system receive time when a complete UVC group or X5US "
                  "record reaches the host adapter; USB batching is included")};
    array.status.push_back(std::move(timestamp_status));

    if (map_board_clock_to_host_)
      array.status.push_back(mapper_diagnostic("orbvi_4p_driver/time/board_to_host", shared_mapper_state));

    diagnostic_publisher_->publish(std::move(array));
  }

  UsbBulkSourceOptions usb_options_;
  std::unique_ptr<UsbBulkSource> usb_source_;
  V4l2Raw8SourceOptions raw8_options_;
  std::unique_ptr<V4l2Raw8Source> raw8_source_;
  std::string transport_mode_;
  std::string camera_transport_ = "x5us";
  std::string replay_path_;
  std::size_t replay_chunk_bytes_ = 1024U * 1024U;
  std::chrono::milliseconds replay_chunk_delay_{0};
  std::atomic<bool> replay_stopping_{false};
  std::atomic<bool> replay_complete_{false};
  std::atomic<std::uint64_t> replay_bytes_{0};
  std::thread replay_worker_;
  mutable std::mutex replay_status_mutex_;
  std::string replay_error_;
  std::unique_ptr<StreamParser> parser_;
  mutable std::mutex parser_mutex_;
  mutable std::mutex parser_input_mutex_;
  std::condition_variable parser_input_condition_;
  std::condition_variable parser_input_idle_condition_;
  std::deque<std::vector<std::uint8_t>> parser_input_queue_;
  std::vector<std::vector<std::uint8_t>> parser_input_pool_;
  std::thread parser_input_worker_;
  std::size_t parser_input_capacity_bytes_ = 64U * 1024U * 1024U;
  std::size_t parser_input_bytes_ = 0;
  std::size_t parser_input_high_watermark_bytes_ = 0;
  std::size_t parser_input_high_watermark_chunks_ = 0;
  bool parser_input_processing_ = false;
  bool parser_input_stopping_ = false;
  bool parser_input_failed_ = false;
  std::string parser_input_error_;
  ImageGroupAssembler image_assembler_;
  std::unique_ptr<AtomicImageGroupQueue> image_queue_;
  std::unique_ptr<BoundedQueue<Raw8Work>> raw8_queue_;
  std::unique_ptr<ImagePreparationPool> image_preparer_;
  std::unique_ptr<BoundedQueue<ImuWork>> imu_queue_;
  std::size_t image_queue_max_groups_ = 0;
  std::size_t image_queue_max_bytes_ = 0;
  std::size_t sensor_qos_depth_ = 5;
  std::thread image_worker_;
  std::thread imu_worker_;

  std::array<rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr, 4>
      image_publishers_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
  rclcpp::Publisher<orbvi_usb_msgs::msg::FourCameraGroup>::SharedPtr
      aggregate_publisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
      diagnostic_publisher_;
  rclcpp::TimerBase::SharedPtr diagnostic_timer_;
  std::chrono::milliseconds diagnostic_period_{1000};

  std::vector<std::string> frame_ids_;
  std::vector<std::string> image_topics_;
  std::array<Rotation, 4> rotations_{};
  std::string imu_topic_;
  std::string imu_frame_id_;
  std::string diagnostic_topic_;
  bool aggregate_enabled_ = false;
  bool image_group_enabled_ = false;
  bool publish_individual_ = true;
  rclcpp::Publisher<orbvi_usb_msgs::msg::ImageGroup>::SharedPtr image_group_publisher_;
  std::string aggregate_topic_ = "/orbvi/four_camera_group";
  std::string aggregate_frame_id_ = "orbvi_four_camera_group";
  std::string aggregate_reliability_ = "best_effort";
  std::size_t aggregate_qos_depth_ = 2;

  mutable std::mutex session_mutex_;
  std::atomic<std::uint64_t> session_generation_{0};
  ConnectionTransitionTracker connection_transition_;
  bool session_active_ = false;
  bool session_accepting_images_ = false;
  SessionId active_session_id_{};
  SessionInfo active_session_info_{};
  std::unique_ptr<MonotonicTimeMapper> time_mapper_;
  std::unique_ptr<BoardToHostTimeMapper> board_host_mapper_;
  std::unique_ptr<TimestampSelector> image_timestamp_selector_;
  std::unique_ptr<TimestampSelector> imu_timestamp_selector_;
  bool automatic_timestamp_selection_ = true;
  bool require_device_sync_ = false;
  bool allow_board_clock_ = false;
  bool map_board_clock_to_host_ = false;
  std::atomic<bool> external_capture_active_{false};
  std::mutex strict_timeline_gate_;
  DeviceTimelineGate device_timeline_;
  bool use_sim_time_ = false;
  std::condition_variable time_mapper_condition_;
  bool time_mapper_ready_ = false;
  bool time_mapper_valid_ = false;
  bool workers_stopping_ = false;
  std::mutex image_publish_gate_;
  std::mutex imu_publish_gate_;

  std::mutex image_sequence_mutex_;
  bool have_image_group_id_ = false;
  std::uint32_t last_image_group_id_ = 0;
  std::array<bool, 4> have_camera_frame_id_{};
  std::array<std::uint32_t, 4> last_camera_frame_id_{};

  mutable std::mutex camera_status_mutex_;
  std::array<std::string, 4> last_encodings_{};
  std::array<PixelFormat, 4> last_pixel_formats_{};
  std::array<std::uint32_t, 4> last_widths_{};
  std::array<std::uint32_t, 4> last_heights_{};
  mutable std::mutex imu_status_mutex_;
  float last_temperature_c_ = 0.0F;
  std::uint64_t last_imu_sequence_ = 0;
  std::uint32_t last_fsync_sequence_ = 0;
  bool last_fsync_valid_ = false;
  Counters counters_;
};

std::shared_ptr<rclcpp::Node> make_orbvi_usb_node(
    const rclcpp::NodeOptions& options) {
  return std::make_shared<OrbviUsbNode>(options);
}

}  // namespace orbvi::usb::ros2

#ifdef ORBVI_USB_ROS_COMPONENT
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(orbvi::usb::ros2::OrbviUsbNode)
#endif
