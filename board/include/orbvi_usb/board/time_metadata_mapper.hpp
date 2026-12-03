#pragma once

#include "orbvi_timesync/board_clock_sync.hpp"
#include "orbvi_usb/time_metadata.hpp"

#include <array>
#include <cstdint>
#include <mutex>
#include <optional>

namespace orbvi::usb::board {

enum class BoardTimeAuthority : std::uint8_t {
  disabled = 0,
  simulated_mcu = 1,
  trusted_gnss = 2,
  external_pps_uart = 3,
};

struct BoardTimeMetadataConfig {
  BoardTimeAuthority authority = BoardTimeAuthority::external_pps_uart;
  // Configurable engineering budget; commissioning must validate this bound.
  std::uint64_t source_capture_uncertainty_ns = 1000000;
  std::uint32_t lock_freshness_ms = 2500;
  std::int64_t maximum_clock_step_ns = 10000000;
  orbvi::timesync::BoardClockSyncConfig clock_sync = [] {
    orbvi::timesync::BoardClockSyncConfig value;
    value.realtime_source_is_absolute = true;
    return value;
  }();
};

// Thread-safe adapter around the independent cross-clock estimator. The ntpd
// observer supplies only lock/unlock evidence; it never changes a clock here.
// External mode accepts the configured PPS/UART calendar authority without
// claiming GNSS provenance. Explicit simulated/GNSS compatibility modes remain.
class BoardTimeMetadataMapper {
 public:
  BoardTimeMetadataMapper(BoardTimeMetadataConfig config,
                          std::array<std::uint8_t, 16> boot_id,
                          std::uint64_t model_session_id,
                          std::int64_t start_monotonic_ns);

  bool observe_clock(const orbvi::timesync::BoardClockObservation& observation,
                     std::string& error) noexcept;
  void update_ntpd_lock(bool locked, std::int64_t now_monotonic_ns) noexcept;
  void tick(std::int64_t now_monotonic_ns) noexcept;

  [[nodiscard]] TimeSyncMetadata camera(
      std::uint64_t raw_timestamp_ns,
      bool common_trigger_valid) const noexcept;
  [[nodiscard]] TimeSyncMetadata camera_group(
      const std::array<std::uint64_t, 4>& raw_timestamp_ns,
      bool common_trigger_valid,
      std::array<std::uint64_t, 4>& synchronized_timestamp_ns) const noexcept;
  [[nodiscard]] TimeSyncMetadata imu(std::uint64_t monotonic_timestamp_ns,
                                    bool fsync_valid) const noexcept;

 private:
  TimeSyncMetadata make(std::uint64_t raw_timestamp_ns,
                        TimestampClockDomain domain, bool trigger_valid,
                        bool fsync_valid) const noexcept;
  TimeSyncMetadata make_locked(std::uint64_t raw_timestamp_ns,
                               TimestampClockDomain domain,
                               bool trigger_valid,
                               bool fsync_valid) const noexcept;

  mutable std::mutex mutex_;
  BoardTimeMetadataConfig config_;
  std::array<std::uint8_t, 16> boot_id_{};
  orbvi::timesync::BoardClockSync sync_;
  std::uint64_t model_generation_ = 1;
  std::int64_t last_lock_monotonic_ns_ = 0;
  std::int64_t now_monotonic_ns_ = 0;
  bool locked_ = false;
  bool ever_locked_ = false;
  std::uint64_t model_session_id_ = 0;
  std::int64_t previous_clock_offset_ns_ = 0;
  std::int64_t latest_observation_monotonic_ns_ = 0;
  std::uint64_t latest_observation_imu_ns_ = 0;
  std::uint64_t latest_observation_raw_ns_ = 0;
  std::uint64_t latest_observation_sequence_ = 0;
  std::uint64_t minimum_camera_timestamp_ns_ = 0;
  std::uint64_t minimum_imu_timestamp_ns_ = 0;
};

}  // namespace orbvi::usb::board
