#pragma once

#include "orbvi_usb/protocol.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace orbvi::usb::ros2 {

// Filters connection notifications down to actual false<->true transitions.
// UsbBulkSource reports useful errors while it is still disconnected, so its
// callback can legitimately receive repeated false states before the first
// successful claim. Those notifications must not create local data-session
// generations or clear parser/worker state.
class ConnectionTransitionTracker {
 public:
  [[nodiscard]] bool update(bool connected) noexcept {
    if (connected_ == connected) return false;
    connected_ = connected;
    return true;
  }

  [[nodiscard]] bool connected() const noexcept { return connected_; }

 private:
  bool connected_ = false;
};

enum class Rotation : std::uint16_t {
  deg0 = 0,
  deg90_cw = 90,
  deg180 = 180,
  deg270_cw = 270,
};

bool parse_rotation(std::int64_t degrees, Rotation& output,
                    std::string& error) noexcept;

struct PreparedImage {
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  std::uint32_t step = 0;
  PixelFormat pixel_format = PixelFormat::unknown;
  ColorFilter color_filter = ColorFilter::unknown;
  std::string ros_encoding;
  std::vector<std::uint8_t> data;
};

// Converts only formats which can be represented without sample loss in a
// standard sensor_msgs/Image. RAW10 in a 16-bit little-endian container stays
// bit-for-bit unchanged; packed MIPI RAW10 is losslessly unpacked into the
// canonical LSB-aligned 16-bit container before publication or rotation.
bool prepare_image(const ImageDescriptor& descriptor,
                   const std::uint8_t* pixels, std::size_t pixel_bytes,
                   Rotation additional_rotation, PreparedImage& output,
                   std::string& error);

// A preparation request owns only metadata. The pixel storage remains owned by
// the caller and must stay alive until ImagePreparationPool::prepare returns.
// When verify_data_crc is true, the worker verifies the descriptor's per-image
// CRC before decoding or rotating any pixels.
struct ImagePreparationRequest {
  bool present = false;
  ImageDescriptor descriptor;
  const std::uint8_t* pixels = nullptr;
  std::size_t pixel_bytes = 0;
  Rotation rotation = Rotation::deg0;
  bool verify_data_crc = false;
  std::uint32_t expected_data_crc32 = 0;
};

struct ImagePreparationResult {
  bool present = false;
  bool success = false;
  bool crc_mismatch = false;
  std::uint64_t crc_wall_ns = 0;
  std::uint64_t transform_wall_ns = 0;
  PreparedImage image;
  std::string error;
};

// Fixed-size persistent worker pool for one atomic four-camera group. A group
// is still published by one ordered consumer, but its independent CRC and
// lossless pixel transforms run concurrently without creating threads for
// every frame. prepare() is serialized and is safe to call repeatedly.
class ImagePreparationPool {
 public:
  explicit ImagePreparationPool(std::size_t worker_count = 4);
  ~ImagePreparationPool();

  ImagePreparationPool(const ImagePreparationPool&) = delete;
  ImagePreparationPool& operator=(const ImagePreparationPool&) = delete;

  bool prepare(const std::array<ImagePreparationRequest, 4>& requests,
               std::array<ImagePreparationResult, 4>& results,
               std::string& error);

  [[nodiscard]] std::size_t worker_count() const noexcept {
    return workers_.size();
  }

 private:
  void worker_loop();
  void stop_and_join() noexcept;

  std::mutex submit_mutex_;
  std::mutex state_mutex_;
  std::condition_variable work_condition_;
  std::condition_variable done_condition_;
  std::vector<std::thread> workers_;
  const std::array<ImagePreparationRequest, 4>* requests_ = nullptr;
  std::array<ImagePreparationResult, 4>* results_ = nullptr;
  std::uint64_t generation_ = 0;
  std::size_t next_job_ = 0;
  std::size_t completed_jobs_ = 0;
  bool stopping_ = false;
};

struct TimeMapperConfig {
  std::size_t calibration_samples = 32;
  std::int64_t maximum_ros_steady_jump_ns = 100000000;
  std::int64_t maximum_delivery_residual_ns = 50000000;
};

struct TimeMapperStatus {
  bool valid = false;
  bool ready = false;
  bool residual_within_limit = false;
  std::uint64_t producer_start_monotonic_ns = 0;
  std::uint64_t accepted_observations = 0;
  std::uint64_t rejected_observations = 0;
  std::int64_t board_to_host_steady_offset_ns = 0;
  std::int64_t ros_to_host_steady_offset_ns = 0;
  std::int64_t latest_delivery_residual_ns = 0;
  std::int64_t maximum_delivery_residual_ns = 0;
  std::int64_t delivery_residual_limit_ns = 0;
  std::string error;
};

enum class SelectedTimeSource : std::uint8_t {
  host_fallback = 0,
  device_sync = 1,
  board_clock = 2,
  host_mapped = 3,
};

struct BoardToHostTimeMapperConfig {
  std::size_t calibration_samples = 32;
  std::uint64_t minimum_calibration_span_ns = 500000000;
  std::int64_t maximum_host_clock_jump_ns = 100000000;
  std::uint32_t maximum_sync_age_ms = 2500;
  std::uint64_t maximum_estimated_error_ns = 5000000;
};

struct BoardToHostTimeMapperStatus {
  bool ready = false;
  std::uint64_t model_revision = 0;
  std::uint64_t sync_generation = 0;
  std::uint64_t observations = 0;
  std::uint64_t calibration_span_ns = 0;
  std::uint64_t resets = 0;
  std::uint64_t host_clock_jumps = 0;
  std::uint64_t invalid_observations = 0;
  std::uint64_t obsolete_observations = 0;
  std::int64_t board_to_host_offset_ns = 0;
  std::int64_t latest_delivery_residual_ns = 0;
  std::int64_t minimum_delivery_residual_ns = 0;
  std::int64_t maximum_delivery_residual_ns = 0;
  std::string error;
};

// Both streams already carry acquisition time in the common board realtime
// epoch. Raw camera/IMU timestamp domains must never be used here. Calibrate
// one lower-envelope offset, then freeze it for exact interval preservation.
// A one-way observation cannot separate clock offset from fixed USB latency.
class BoardToHostTimeMapper {
 public:
  explicit BoardToHostTimeMapper(BoardToHostTimeMapperConfig config = {});
  void reset() noexcept;
  bool observe(const TimeSyncMetadata& metadata,
               std::uint64_t host_receive_steady_ns,
               std::int64_t host_receive_system_ns) noexcept;
  [[nodiscard]] std::optional<std::int64_t> to_host_time(
      const TimeSyncMetadata& metadata) const noexcept;
  [[nodiscard]] BoardToHostTimeMapperStatus status() const;

 private:
  bool eligible(const TimeSyncMetadata& metadata) const noexcept;
  void begin_epoch(const TimeSyncMetadata& metadata) noexcept;
  mutable std::mutex mutex_;
  BoardToHostTimeMapperConfig config_;
  BoardToHostTimeMapperStatus state_;
  std::array<std::uint8_t, 16> session_id_{};
  bool have_epoch_ = false;
  bool have_observation_ = false;
  std::uint64_t first_receive_steady_ns_ = 0;
  std::uint64_t last_receive_steady_ns_ = 0;
  std::int64_t last_system_minus_steady_ns_ = 0;
  std::int64_t minimum_candidate_offset_ns_ = 0;
};

struct TimestampSelectionConfig {
  std::uint32_t maximum_sync_age_ms = 2500;
  std::uint64_t maximum_estimated_error_ns = 5000000;
  std::int64_t maximum_timeline_jump_ns = 100000000;
  bool require_device_sync = false;
  bool allow_board_clock = false;
};

struct TimestampSelection {
  bool valid = false;
  std::int64_t timestamp_ns = 0;
  SelectedTimeSource source = SelectedTimeSource::host_fallback;
  bool metadata_valid = false;
  bool metadata_expired = false;
  bool source_changed = false;
  bool generation_changed = false;
  bool timestamp_regressed = false;
  bool timeline_jumped = false;
};

// Caller holds the shared camera/IMU publication barrier while observing and
// publishing. Generations are monotonic within a transport session; reset()
// must run under that same barrier at a session boundary.
class DeviceTimelineGate {
 public:
  enum class Decision { current, transition, obsolete };
  Decision observe(const TimeSyncMetadata& metadata) noexcept {
    const bool explicitly_lost_lock = metadata.state == TimeSyncState::holdover;
    const bool eligible = metadata.state == TimeSyncState::utc_locked &&
        metadata.absolute_time_valid() && metadata.sensor_time_mapping_valid();
    if (have_generation_ &&
        (metadata.sync_generation < generation_ ||
         (metadata.sync_generation == generation_ && metadata.source != source_)))
      return Decision::obsolete;
    if (!have_generation_ || metadata.sync_generation != generation_) {
      have_generation_ = true;
      generation_ = metadata.sync_generation;
      source_ = metadata.source;
      blocked_ = explicitly_lost_lock;
      return Decision::transition;
    }
    // Once explicit lock state is lost, queued UTC records from the same model
    // cannot resume publication. Relock must advance the producer generation.
    if (explicitly_lost_lock) blocked_ = true;
    else if (eligible && blocked_) return Decision::obsolete;
    return Decision::current;
  }
  void reset() noexcept { have_generation_ = false; }
 private:
  bool have_generation_ = false;
  bool blocked_ = false;
  std::uint64_t generation_ = 0;
  TimeSource source_ = TimeSource::unknown;
};

// Selects one timestamp for one complete unit (a four-camera group or one IMU
// sample). Fresh trusted UTC or explicitly allowed local board-clock metadata
// selects acquisition time. External-only strict mode also rejects local time.
// Both device policies reject legacy, simulated, stale, or malformed metadata.
// Compatibility mode explicitly permits host receive time fallback.
class TimestampSelector {
 public:
  explicit TimestampSelector(TimestampSelectionConfig config = {});

  TimestampSelection select(const TimeSyncMetadata& metadata,
                            std::int64_t host_receive_ros_ns,
                            bool use_sim_time) noexcept;
  void reset() noexcept;

 private:
  std::mutex mutex_;
  TimestampSelectionConfig config_;
  bool have_previous_ = false;
  SelectedTimeSource previous_source_ = SelectedTimeSource::host_fallback;
  std::uint64_t previous_generation_ = 0;
  TimeSource previous_device_source_ = TimeSource::unknown;
  std::array<std::uint8_t, 16> previous_session_id_{};
  std::int64_t previous_timestamp_ns_ = 0;
  std::int64_t previous_host_receive_ros_ns_ = 0;
};

// Maps the producer's CLOCK_MONOTONIC domain to ROS time using the lower
// envelope of (host receive steady - producer timestamp). The estimated offset
// necessarily includes the smallest observed one-way transport delay. Status
// exposes every assumption needed to audit that estimate; no timestamp is
// returned before the configured calibration sample count is reached.
class MonotonicTimeMapper {
 public:
  explicit MonotonicTimeMapper(TimeMapperConfig config = {});

  void reset(std::uint64_t producer_start_monotonic_ns) noexcept;

  bool observe(std::uint64_t producer_monotonic_ns,
               std::uint64_t host_receive_steady_ns,
               std::int64_t host_receive_ros_ns) noexcept;

  [[nodiscard]] std::optional<std::int64_t> to_ros_time(
      std::uint64_t producer_monotonic_ns) const noexcept;

  [[nodiscard]] TimeMapperStatus status() const;

 private:
  bool fail_observation(const char* message) noexcept;

  TimeMapperConfig config_;
  std::uint64_t producer_start_monotonic_ns_ = 0;
  std::uint64_t accepted_observations_ = 0;
  std::uint64_t rejected_observations_ = 0;
  std::int64_t minimum_candidate_offset_ns_ = 0;
  std::int64_t frozen_board_to_steady_offset_ns_ = 0;
  std::int64_t ros_to_steady_offset_ns_ = 0;
  std::int64_t latest_residual_ns_ = 0;
  std::int64_t maximum_residual_ns_ = 0;
  bool have_candidate_ = false;
  bool have_ros_offset_ = false;
  bool valid_ = false;
  bool ready_ = false;
  std::string error_;
};

}  // namespace orbvi::usb::ros2
