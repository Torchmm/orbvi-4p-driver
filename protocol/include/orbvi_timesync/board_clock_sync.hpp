#pragma once

#include "orbvi_timesync/clock_sync.hpp"

#include <cstdint>
#include <optional>
#include <string>

namespace orbvi::timesync {

struct BoardClockObservation {
  std::int64_t monotonic_raw_ns = 0;
  std::int64_t monotonic_at_raw_ns = 0;
  std::int64_t monotonic_at_realtime_ns = 0;
  std::int64_t realtime_ns = 0;
  std::int64_t raw_monotonic_uncertainty_ns = 0;
  std::int64_t monotonic_realtime_uncertainty_ns = 0;
  std::int64_t receive_monotonic_ns = 0;
  std::uint64_t sequence = 0;
  std::uint64_t session_id = 0;
};

struct BoardClockSyncConfig {
  EstimatorConfig raw_to_monotonic;
  EstimatorConfig monotonic_to_realtime;
  std::int64_t maximum_cross_read_uncertainty_ns = 100000;
  bool realtime_source_is_absolute = false;
};

struct BoardClockSyncStatus {
  ClockModel raw_to_monotonic;
  ClockModel monotonic_to_realtime;
  SyncState state = SyncState::unsynced;
  bool camera_mapping_valid = false;
  bool imu_mapping_valid = false;
  bool absolute_time_valid = false;
  std::uint64_t accepted_observations = 0;
  std::uint64_t rejected_observations = 0;
  std::string status;
};

// Read-only software mapping for the currently exposed timestamps:
// camera ktime_get_raw_ns() -> CLOCK_MONOTONIC -> disciplined REALTIME,
// and IMU CLOCK_MONOTONIC -> disciplined REALTIME. This class deliberately
// makes no hardware-exposure or hardware-PPS claim.
class BoardClockSync {
 public:
  explicit BoardClockSync(BoardClockSyncConfig config = {});

  void reset(std::uint64_t session_id,
             std::int64_t receive_monotonic_ns) noexcept;
  bool observe(const BoardClockObservation& observation,
               std::string& error) noexcept;
  void tick(std::int64_t receive_monotonic_ns) noexcept;

  [[nodiscard]] std::optional<std::int64_t> camera_raw_to_realtime(
      std::int64_t raw_ns) const noexcept;
  [[nodiscard]] std::optional<std::int64_t> imu_monotonic_to_realtime(
      std::int64_t monotonic_ns) const noexcept;
  [[nodiscard]] BoardClockSyncStatus snapshot() const;

 private:
  void refresh_status() noexcept;

  BoardClockSyncConfig config_;
  AffineClockSync raw_to_monotonic_;
  AffineClockSync monotonic_to_realtime_;
  BoardClockSyncStatus status_;
  std::uint64_t active_session_id_ = 0;
};

}  // namespace orbvi::timesync
