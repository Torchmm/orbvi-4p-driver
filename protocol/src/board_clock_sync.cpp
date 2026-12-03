#include "orbvi_timesync/board_clock_sync.hpp"

#include <stdexcept>
#include <utility>

namespace orbvi::timesync {
namespace {

bool usable(SyncState state) noexcept {
  return state == SyncState::locked || state == SyncState::holdover;
}

SyncState combined_state(SyncState first, SyncState second) noexcept {
  if (first == SyncState::invalid || second == SyncState::invalid) {
    return SyncState::invalid;
  }
  if (first == SyncState::unsynced || second == SyncState::unsynced) {
    return SyncState::unsynced;
  }
  if (first == SyncState::acquiring || second == SyncState::acquiring) {
    return SyncState::acquiring;
  }
  if (first == SyncState::holdover || second == SyncState::holdover) {
    return SyncState::holdover;
  }
  return SyncState::locked;
}

}  // namespace

BoardClockSync::BoardClockSync(BoardClockSyncConfig config)
    : config_(std::move(config)),
      raw_to_monotonic_(ClockDomain::board_monotonic_raw,
                        ClockDomain::board_monotonic,
                        config_.raw_to_monotonic),
      monotonic_to_realtime_(ClockDomain::board_monotonic,
                             ClockDomain::board_realtime,
                             config_.monotonic_to_realtime) {
  if (config_.maximum_cross_read_uncertainty_ns <= 0) {
    throw std::invalid_argument("cross-clock uncertainty limit must be positive");
  }
  refresh_status();
}

void BoardClockSync::reset(std::uint64_t session_id,
                           std::int64_t receive_monotonic_ns) noexcept {
  active_session_id_ = session_id;
  raw_to_monotonic_.reset(session_id, receive_monotonic_ns);
  monotonic_to_realtime_.reset(session_id, receive_monotonic_ns);
  status_.accepted_observations = 0;
  status_.rejected_observations = 0;
  refresh_status();
}

bool BoardClockSync::observe(const BoardClockObservation& value,
                             std::string& error) noexcept {
  if (value.session_id == 0 || value.receive_monotonic_ns <= 0 ||
      value.raw_monotonic_uncertainty_ns < 0 ||
      value.monotonic_realtime_uncertainty_ns < 0 ||
      value.raw_monotonic_uncertainty_ns >
          config_.maximum_cross_read_uncertainty_ns ||
      value.monotonic_realtime_uncertainty_ns >
          config_.maximum_cross_read_uncertainty_ns) {
    ++status_.rejected_observations;
    error = "invalid session, timestamp, or cross-read uncertainty";
    return false;
  }
  if (active_session_id_ == 0) {
    reset(value.session_id, value.receive_monotonic_ns);
  }
  if (value.session_id != active_session_id_) {
    ++status_.rejected_observations;
    error = "clock observation belongs to a different boot/session";
    return false;
  }

  Observation raw;
  raw.sensor_time_ns = value.monotonic_raw_ns;
  raw.global_time_ns = value.monotonic_at_raw_ns;
  raw.receive_monotonic_ns = value.receive_monotonic_ns;
  raw.uncertainty_ns = value.raw_monotonic_uncertainty_ns;
  raw.sequence = value.sequence;
  raw.session_id = value.session_id;
  raw.global_time_is_absolute = false;
  if (!raw_to_monotonic_.observe(raw, error)) {
    ++status_.rejected_observations;
    refresh_status();
    return false;
  }

  Observation realtime;
  realtime.sensor_time_ns = value.monotonic_at_realtime_ns;
  realtime.global_time_ns = value.realtime_ns;
  realtime.receive_monotonic_ns = value.receive_monotonic_ns;
  realtime.uncertainty_ns = value.monotonic_realtime_uncertainty_ns;
  realtime.sequence = value.sequence;
  realtime.session_id = value.session_id;
  realtime.global_time_is_absolute = config_.realtime_source_is_absolute;
  if (!monotonic_to_realtime_.observe(realtime, error)) {
    ++status_.rejected_observations;
    refresh_status();
    return false;
  }
  ++status_.accepted_observations;
  refresh_status();
  error.clear();
  return true;
}

void BoardClockSync::tick(std::int64_t receive_monotonic_ns) noexcept {
  raw_to_monotonic_.tick(receive_monotonic_ns);
  monotonic_to_realtime_.tick(receive_monotonic_ns);
  refresh_status();
}

std::optional<std::int64_t> BoardClockSync::camera_raw_to_realtime(
    std::int64_t raw_ns) const noexcept {
  const auto monotonic = raw_to_monotonic_.map(raw_ns);
  if (!monotonic) return std::nullopt;
  return monotonic_to_realtime_.map(*monotonic);
}

std::optional<std::int64_t> BoardClockSync::imu_monotonic_to_realtime(
    std::int64_t monotonic_ns) const noexcept {
  return monotonic_to_realtime_.map(monotonic_ns);
}

void BoardClockSync::refresh_status() noexcept {
  status_.raw_to_monotonic = raw_to_monotonic_.snapshot();
  status_.monotonic_to_realtime = monotonic_to_realtime_.snapshot();
  status_.state = combined_state(status_.raw_to_monotonic.state,
                                 status_.monotonic_to_realtime.state);
  status_.camera_mapping_valid = usable(status_.state);
  status_.imu_mapping_valid = usable(status_.monotonic_to_realtime.state);
  status_.absolute_time_valid = status_.camera_mapping_valid &&
                                status_.monotonic_to_realtime.absolute_time_valid;
  if (status_.state == SyncState::locked) {
    status_.status = "software cross-clock models locked";
  } else if (status_.state == SyncState::holdover) {
    status_.status = "software cross-clock models in holdover";
  } else if (status_.state == SyncState::invalid) {
    status_.status = "software cross-clock model invalid; reset required";
  } else {
    status_.status = "collecting software cross-clock observations";
  }
}

BoardClockSyncStatus BoardClockSync::snapshot() const { return status_; }

}  // namespace orbvi::timesync
