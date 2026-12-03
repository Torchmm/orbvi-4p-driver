#include "orbvi_usb/board/time_metadata_mapper.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace orbvi::usb::board {
namespace {

std::uint64_t nonnegative(std::int64_t value) noexcept {
  return value > 0 ? static_cast<std::uint64_t>(value) : 0;
}

std::uint64_t mapping_error(
    const orbvi::timesync::BoardClockSyncStatus& status,
    std::uint64_t source_error) noexcept {
  const auto raw = nonnegative(
      status.raw_to_monotonic.residuals.p99_absolute_ns);
  const auto realtime = nonnegative(
      status.monotonic_to_realtime.residuals.p99_absolute_ns);
  if (raw > std::numeric_limits<std::uint64_t>::max() - realtime ||
      raw + realtime >
          std::numeric_limits<std::uint64_t>::max() - source_error) {
    return std::numeric_limits<std::uint64_t>::max();
  }
  return raw + realtime + source_error;
}

}  // namespace

BoardTimeMetadataMapper::BoardTimeMetadataMapper(
    BoardTimeMetadataConfig config, std::array<std::uint8_t, 16> boot_id,
    std::uint64_t model_session_id, std::int64_t start_monotonic_ns)
    : config_(std::move(config)), boot_id_(boot_id), sync_(config_.clock_sync) {
  if (model_session_id == 0 || start_monotonic_ns <= 0 ||
      zero_time_session(boot_id_) || config_.lock_freshness_ms == 0 ||
      config_.maximum_clock_step_ns <= 0) {
    throw std::invalid_argument("invalid board time metadata configuration");
  }
  const bool absolute = config_.authority == BoardTimeAuthority::trusted_gnss ||
                        config_.authority == BoardTimeAuthority::external_pps_uart;
  if (absolute &&
      config_.source_capture_uncertainty_ns == 0) {
    throw std::invalid_argument(
        "external time requires a nonzero capture uncertainty budget");
  }
  if (config_.clock_sync.realtime_source_is_absolute !=
      absolute) {
    throw std::invalid_argument("clock-sync trust configuration mismatch");
  }
  now_monotonic_ns_ = start_monotonic_ns;
  model_session_id_ = model_session_id;
  sync_.reset(model_session_id, start_monotonic_ns);
}

bool BoardTimeMetadataMapper::observe_clock(
    const orbvi::timesync::BoardClockObservation& observation,
    std::string& error) noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  if (observation.session_id != model_session_id_ ||
      observation.monotonic_raw_ns <= 0 || observation.monotonic_at_realtime_ns <= 0 ||
      observation.realtime_ns <= 0 ||
      observation.sequence <= latest_observation_sequence_ ||
      observation.receive_monotonic_ns <= latest_observation_monotonic_ns_ ||
      observation.raw_monotonic_uncertainty_ns < 0 ||
      observation.monotonic_realtime_uncertainty_ns < 0 ||
      observation.raw_monotonic_uncertainty_ns > config_.clock_sync.maximum_cross_read_uncertainty_ns ||
      observation.monotonic_realtime_uncertainty_ns > config_.clock_sync.maximum_cross_read_uncertainty_ns) {
    error = "stale, foreign or invalid clock observation";
    return false;
  }
  const auto offset = observation.realtime_ns - observation.monotonic_at_realtime_ns;
  const auto distance = offset >= previous_clock_offset_ns_
      ? std::uint64_t(offset) - std::uint64_t(previous_clock_offset_ns_)
      : std::uint64_t(previous_clock_offset_ns_) - std::uint64_t(offset);
  const auto reset_mapping = [&] {
    // System-time steps invalidate the whole capture timeline, including
    // buffered frames captured before this observation. Relearn automatically.
    sync_.reset(model_session_id_, observation.receive_monotonic_ns);
    ++model_generation_;
    locked_ = false;
    ever_locked_ = false;
    last_lock_monotonic_ns_ = 0;
    minimum_camera_timestamp_ns_ = static_cast<std::uint64_t>(observation.monotonic_raw_ns);
    minimum_imu_timestamp_ns_ = static_cast<std::uint64_t>(observation.monotonic_at_realtime_ns);
  };
  // A step smaller than the nominal step threshold can still exceed the
  // estimator's residual gate. Relearn instead of leaving it INVALID forever.
  const auto step_limit = std::min(config_.maximum_clock_step_ns,
                                   config_.clock_sync.monotonic_to_realtime.outlier_residual_ns);
  if (sync_.snapshot().state == orbvi::timesync::SyncState::invalid ||
      (latest_observation_sequence_ != 0 && distance > static_cast<std::uint64_t>(step_limit)))
    reset_mapping();
  now_monotonic_ns_ =
      std::max(now_monotonic_ns_, observation.receive_monotonic_ns);
  bool accepted = sync_.observe(observation, error);
  if (!accepted && sync_.snapshot().state == orbvi::timesync::SyncState::invalid) {
    reset_mapping();
    accepted = sync_.observe(observation, error);
  }
  if (accepted) {
    previous_clock_offset_ns_ = offset;
    latest_observation_sequence_ = observation.sequence;
    latest_observation_monotonic_ns_ = observation.receive_monotonic_ns;
    latest_observation_imu_ns_ = static_cast<std::uint64_t>(observation.monotonic_at_raw_ns);
    latest_observation_raw_ns_ = static_cast<std::uint64_t>(observation.monotonic_raw_ns);
  }
  return accepted;
}

void BoardTimeMetadataMapper::update_ntpd_lock(
    bool locked, std::int64_t now_monotonic_ns) noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  now_monotonic_ns_ = std::max(now_monotonic_ns_, now_monotonic_ns);
  if (locked != locked_) ++model_generation_;
  if (locked && !locked_) {
    minimum_camera_timestamp_ns_ = latest_observation_raw_ns_;
    minimum_imu_timestamp_ns_ = latest_observation_imu_ns_;
  }
  locked_ = locked;
  if (locked) {
    ever_locked_ = true;
    last_lock_monotonic_ns_ = now_monotonic_ns;
  }
}

void BoardTimeMetadataMapper::tick(std::int64_t now_monotonic_ns) noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  now_monotonic_ns_ = std::max(now_monotonic_ns_, now_monotonic_ns);
  if (locked_ && last_lock_monotonic_ns_ > 0 &&
      now_monotonic_ns_ - last_lock_monotonic_ns_ >
          static_cast<std::int64_t>(config_.lock_freshness_ms) * 1000000LL) {
    locked_ = false;
    ++model_generation_;
  }
  sync_.tick(now_monotonic_ns_);
}

TimeSyncMetadata BoardTimeMetadataMapper::camera(
    std::uint64_t raw_timestamp_ns, bool common_trigger_valid) const noexcept {
  return make(raw_timestamp_ns, TimestampClockDomain::board_monotonic_raw,
              common_trigger_valid, false);
}

TimeSyncMetadata BoardTimeMetadataMapper::camera_group(
    const std::array<std::uint64_t, 4>& raw_timestamp_ns,
    bool common_trigger_valid,
    std::array<std::uint64_t, 4>& synchronized_timestamp_ns) const noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  synchronized_timestamp_ns.fill(0);
  auto group = make_locked(raw_timestamp_ns[0],
                           TimestampClockDomain::board_monotonic_raw,
                           common_trigger_valid, false);
  if (!group.sensor_time_mapping_valid()) return group;
  for (std::size_t camera_index = 0;
       camera_index < raw_timestamp_ns.size(); ++camera_index) {
    const auto camera_value = make_locked(
        raw_timestamp_ns[camera_index],
        TimestampClockDomain::board_monotonic_raw,
        common_trigger_valid, false);
    if (!camera_value.sensor_time_mapping_valid() ||
        camera_value.state != group.state ||
        camera_value.sync_generation != group.sync_generation ||
        camera_value.session_id != group.session_id) {
      auto fallback = make_unsynchronized_time_metadata(
          TimestampClockDomain::board_monotonic_raw,
          raw_timestamp_ns[0], boot_id_);
      if (common_trigger_valid) {
        fallback.flags |= kTimeCameraCommonTriggerValid;
      }
      fallback.source = group.source;
      fallback.sync_generation = group.sync_generation;
      synchronized_timestamp_ns.fill(0);
      return fallback;
    }
    synchronized_timestamp_ns[camera_index] =
        camera_value.synchronized_timestamp_ns;
  }
  return group;
}

TimeSyncMetadata BoardTimeMetadataMapper::imu(
    std::uint64_t monotonic_timestamp_ns, bool fsync_valid) const noexcept {
  return make(monotonic_timestamp_ns, TimestampClockDomain::board_monotonic,
              false, fsync_valid);
}

TimeSyncMetadata BoardTimeMetadataMapper::make(
    std::uint64_t raw_timestamp_ns, TimestampClockDomain domain,
    bool trigger_valid, bool fsync_valid) const noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  return make_locked(raw_timestamp_ns, domain, trigger_valid, fsync_valid);
}

TimeSyncMetadata BoardTimeMetadataMapper::make_locked(
    std::uint64_t raw_timestamp_ns, TimestampClockDomain domain,
    bool trigger_valid, bool fsync_valid) const noexcept {
  auto result = make_unsynchronized_time_metadata(domain, raw_timestamp_ns,
                                                   boot_id_);
  // Carry invalidation boundaries even when no synchronized timestamp exists.
  // Otherwise a receiver cannot evict older queued locked samples coherently.
  result.sync_generation = model_generation_;
  if (trigger_valid) result.flags |= kTimeCameraCommonTriggerValid;
  if (fsync_valid) result.flags |= kTimeImuFsyncValid;
  if (config_.authority == BoardTimeAuthority::disabled) return result;
  result.source = config_.authority == BoardTimeAuthority::trusted_gnss
                      ? TimeSource::gnss
                      : config_.authority == BoardTimeAuthority::external_pps_uart
                          ? TimeSource::external_pps_uart : TimeSource::mcu;
  const bool local_fallback = config_.authority == BoardTimeAuthority::external_pps_uart && !locked_;
  if (local_fallback) result.source = TimeSource::system_clock;
  const auto minimum = domain == TimestampClockDomain::board_monotonic_raw
      ? minimum_camera_timestamp_ns_ : minimum_imu_timestamp_ns_;
  if (raw_timestamp_ns < minimum) return result;

  const auto status = sync_.snapshot();
  const auto mapped =
      raw_timestamp_ns >
              static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())
          ? std::optional<std::int64_t>{}
          : domain == TimestampClockDomain::board_monotonic_raw
                          ? sync_.camera_raw_to_realtime(
                                static_cast<std::int64_t>(raw_timestamp_ns))
                          : sync_.imu_monotonic_to_realtime(
                                static_cast<std::int64_t>(raw_timestamp_ns));
  const auto freshness_origin = local_fallback ? latest_observation_monotonic_ns_ : last_lock_monotonic_ns_;
  const auto age_ns = freshness_origin > 0 &&
                              now_monotonic_ns_ >= freshness_origin
                          ? now_monotonic_ns_ - freshness_origin
                          : std::numeric_limits<std::int64_t>::max();
  const auto age_ms64 = age_ns / 1000000;
  result.sync_age_ms = static_cast<std::uint32_t>(std::min<std::int64_t>(
      age_ms64, std::numeric_limits<std::uint32_t>::max()));
  result.estimated_error_ns =
      mapping_error(status, local_fallback ? 0 : config_.source_capture_uncertainty_ns);
  if (status.state == orbvi::timesync::SyncState::invalid) {
    result.state = TimeSyncState::invalid;
    return result;
  }
  if (!ever_locked_ && !local_fallback) return result;

  const bool fresh = locked_ &&
                     result.sync_age_ms <= config_.lock_freshness_ms;
  const bool mapping_valid = mapped.has_value() &&
      ((domain == TimestampClockDomain::board_monotonic_raw &&
        status.camera_mapping_valid) ||
       (domain == TimestampClockDomain::board_monotonic &&
        status.imu_mapping_valid));
  if (!mapping_valid) return result;

  result.flags |= kTimeSensorMappingValid;
  result.synchronized_timestamp_ns =
      static_cast<std::uint64_t>(std::max<std::int64_t>(*mapped, 0));
  result.sync_generation = model_generation_;
  if (local_fallback) {
    result.state = TimeSyncState::board_clock;
  } else if (fresh) {
    result.flags |= kTimePpsUartPaired | kTimeSystemClockDisciplined;
    if (config_.authority == BoardTimeAuthority::trusted_gnss ||
        config_.authority == BoardTimeAuthority::external_pps_uart) {
      result.state = TimeSyncState::utc_locked;
      result.flags |= kTimeAbsoluteValid;
    } else {
      result.state = TimeSyncState::pps_locked_simulated;
    }
  } else if (ever_locked_) {
    result.state = TimeSyncState::holdover;
  }
  if (result.synchronized_timestamp_ns == 0) {
    result.flags &= ~kTimeSensorMappingValid;
  }
  return result;
}

}  // namespace orbvi::usb::board
