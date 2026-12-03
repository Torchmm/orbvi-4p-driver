#pragma once

#include <algorithm>
#include <array>
#include <cstdint>

namespace orbvi::usb {

enum class TimeSyncState : std::uint8_t {
  unsynced = 0,
  pps_locked_simulated = 1,
  utc_locked = 2,
  holdover = 3,
  invalid = 4,
  board_clock = 5,  // mapped board CLOCK_REALTIME, without external UTC trust
};

enum class TimestampClockDomain : std::uint8_t {
  unknown = 0,
  board_monotonic_raw = 1,
  board_monotonic = 2,
  board_realtime = 3,
  sensor_hardware = 4,
  gnss_utc = 5,
  ptp = 6,
};

enum class TimeSource : std::uint8_t {
  unknown = 0,
  mcu = 1,
  gnss = 2,
  ptp = 3,
  system_clock = 4,
  external_pps_uart = 5,  // configured external calendar time; no GNSS provenance implied
};

constexpr std::uint16_t kTimeMetadataVersion = 1;
constexpr std::uint32_t kTimeAbsoluteValid = 1U << 0U;
constexpr std::uint32_t kTimeSensorMappingValid = 1U << 1U;
constexpr std::uint32_t kTimeCameraCommonTriggerValid = 1U << 2U;
constexpr std::uint32_t kTimeImuFsyncValid = 1U << 3U;
constexpr std::uint32_t kTimePpsUartPaired = 1U << 4U;
constexpr std::uint32_t kTimeSystemClockDisciplined = 1U << 5U;
constexpr std::uint32_t kTimeMetadataKnownFlags =
    kTimeAbsoluteValid | kTimeSensorMappingValid |
    kTimeCameraCommonTriggerValid | kTimeImuFsyncValid |
    kTimePpsUartPaired | kTimeSystemClockDisciplined;

struct TimeSyncMetadata {
  std::uint16_t version = kTimeMetadataVersion;
  TimeSyncState state = TimeSyncState::unsynced;
  TimestampClockDomain clock_domain = TimestampClockDomain::unknown;
  TimeSource source = TimeSource::unknown;
  std::uint32_t flags = 0;
  std::uint64_t raw_timestamp_ns = 0;
  std::uint64_t synchronized_timestamp_ns = 0;
  std::uint64_t sync_generation = 0;
  std::uint32_t sync_age_ms = 0;
  std::uint64_t estimated_error_ns = 0;
  std::array<std::uint8_t, 16> session_id{};

  [[nodiscard]] bool absolute_time_valid() const noexcept {
    return (flags & kTimeAbsoluteValid) != 0;
  }
  [[nodiscard]] bool sensor_time_mapping_valid() const noexcept {
    return (flags & kTimeSensorMappingValid) != 0;
  }
};

inline bool valid_time_sync_state(TimeSyncState value) noexcept {
  return value == TimeSyncState::unsynced ||
         value == TimeSyncState::pps_locked_simulated ||
         value == TimeSyncState::utc_locked ||
         value == TimeSyncState::holdover ||
         value == TimeSyncState::invalid || value == TimeSyncState::board_clock;
}

inline bool valid_timestamp_clock_domain(TimestampClockDomain value) noexcept {
  return value == TimestampClockDomain::board_monotonic_raw ||
         value == TimestampClockDomain::board_monotonic ||
         value == TimestampClockDomain::board_realtime ||
         value == TimestampClockDomain::sensor_hardware ||
         value == TimestampClockDomain::gnss_utc ||
         value == TimestampClockDomain::ptp;
}

inline bool valid_time_source(TimeSource value) noexcept {
  return value == TimeSource::unknown || value == TimeSource::mcu ||
         value == TimeSource::gnss || value == TimeSource::ptp ||
         value == TimeSource::system_clock || value == TimeSource::external_pps_uart;
}

inline bool zero_time_session(
    const std::array<std::uint8_t, 16>& value) noexcept {
  return std::all_of(value.begin(), value.end(),
                     [](std::uint8_t byte) { return byte == 0; });
}

// Semantic gate used only after framing/CRC validation. Trigger-valid bits
// remain independent of trusted UTC validity.
inline bool valid_time_sync_metadata(const TimeSyncMetadata& value) noexcept {
  if (value.version != kTimeMetadataVersion ||
      !valid_time_sync_state(value.state) ||
      !valid_timestamp_clock_domain(value.clock_domain) ||
      !valid_time_source(value.source) ||
      (value.flags & ~kTimeMetadataKnownFlags) != 0 ||
      value.raw_timestamp_ns == 0) {
    return false;
  }
  if (!value.sensor_time_mapping_valid()) {
    if (value.synchronized_timestamp_ns != 0 ||
        value.absolute_time_valid()) {
      return false;
    }
  } else if (value.synchronized_timestamp_ns == 0 ||
             value.sync_generation == 0 ||
             zero_time_session(value.session_id)) {
    return false;
  }
  if (value.absolute_time_valid() &&
      (value.state != TimeSyncState::utc_locked ||
       (value.source != TimeSource::gnss &&
        value.source != TimeSource::ptp &&
        value.source != TimeSource::external_pps_uart))) {
    return false;
  }
  if (value.state == TimeSyncState::pps_locked_simulated &&
      (value.source != TimeSource::mcu || value.absolute_time_valid())) {
    return false;
  }
  if (value.state == TimeSyncState::board_clock &&
      (value.source != TimeSource::system_clock ||
       !value.sensor_time_mapping_valid() || value.absolute_time_valid() ||
       (value.flags & (kTimePpsUartPaired | kTimeSystemClockDisciplined)) != 0)) {
    return false;
  }
  if ((value.state == TimeSyncState::unsynced ||
       value.state == TimeSyncState::invalid) &&
      value.sensor_time_mapping_valid()) {
    return false;
  }
  return true;
}

inline TimeSyncMetadata make_unsynchronized_time_metadata(
    TimestampClockDomain domain, std::uint64_t raw_timestamp_ns,
    const std::array<std::uint8_t, 16>& session_id = {}) noexcept {
  TimeSyncMetadata value;
  value.clock_domain = domain;
  value.raw_timestamp_ns = raw_timestamp_ns;
  value.session_id = session_id;
  return value;
}

}  // namespace orbvi::usb
