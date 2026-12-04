#pragma once

#include "orbvi_timesync/clock_sync.hpp"
#include "orbvi_timesync/gnss_observer.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace orbvi::timesync {

struct PpsAssertRecord {
  bool valid = false;
  std::int64_t realtime_ns = 0;
  std::uint64_t sequence = 0;
  std::string error;
};

PpsAssertRecord parse_pps_assert(std::string_view text) noexcept;
NmeaRmcResult parse_ntpq_rmc(std::string_view clock_variables) noexcept;

struct NtpqStatus {
  bool query_valid = false;
  bool gps_peer_selected = false;
  bool system_synchronized = false;
  bool locked = false;
  unsigned peer_reach = 0;
  int peer_stratum = 16;
  int system_stratum = 16;
  std::string status;
};

// Parses read-only `ntpq -pn` and `ntpq -c rv` output. LOCKED requires the
// selected 127.127.20.0/.GPS. peer, nonzero reach, leap_none, a non-unspecified
// synchronization state, and system stratum 1..15.
NtpqStatus parse_ntpq_status(std::string_view peers,
                            std::string_view system_variables,
                            std::string_view refid = ".GPS.") noexcept;

// Read-only PPS freshness gate. A baseline plus a strictly advancing sequence
// and assertion timestamp are required; unchanged sysfs expires on MONOTONIC.
class FreshPpsEvidence {
 public:
  explicit FreshPpsEvidence(std::int64_t maximum_age_ns = 2500000000LL)
      : maximum_age_ns_(maximum_age_ns) {}
  bool observe(const PpsAssertRecord& pps, std::int64_t monotonic_ns,
               std::int64_t realtime_ns) noexcept;
 private:
  std::int64_t maximum_age_ns_;
  std::uint64_t sequence_ = 0;
  std::int64_t assertion_ns_ = 0;
  std::int64_t advanced_at_ns_ = 0;
  bool advancing_ = false;
};

// Requires checksum-valid RMC calendar seconds to advance; PPS alone cannot
// certify a live UART calendar source. Missing cv/timecode fails closed.
class FreshNmeaEvidence {
 public:
  bool observe(std::string_view clock_variables, std::int64_t monotonic_ns,
               std::int64_t realtime_ns) noexcept;
 private:
  FreshPpsEvidence freshness_;
};

struct NtpdObserverConfig {
  EstimatorConfig estimator;
  std::int64_t capture_uncertainty_ns = 0;
  std::int64_t maximum_cross_clock_step_ns = 10000000;
  std::uint64_t base_session_id = 1;
  bool trusted_utc_source = false;
};

struct NtpdObserverStatus {
  SyncState state = SyncState::unsynced;
  ClockModel model;
  NtpqStatus ntp;
  std::uint64_t active_session_id = 0;
  std::uint64_t pps_samples = 0;
  std::uint64_t emitted_observations = 0;
  std::uint64_t rejected_samples = 0;
  std::uint64_t sequence_gaps = 0;
  std::uint64_t cross_clock_steps = 0;
  bool trusted_utc_source = false;
  std::string status;
};

struct NtpdObserverUpdate {
  bool accepted = false;
  std::optional<Observation> observation;
  NtpdObserverStatus status;
  std::string error;
};

// Observes a vendor-managed ntpd without opening its UART or PPS character
// device. PPS assert timestamps are read through sysfs, ntpd lock is checked
// through ntpq, and all system clocks are sampled read-only. This class never
// calls clock_settime, adjtimex, settimeofday, or any USB/Gadget API.
class NtpdClockObserver {
 public:
  explicit NtpdClockObserver(NtpdObserverConfig config = {});

  void update_ntp_status(const NtpqStatus& status,
                         std::int64_t receive_monotonic_ns) noexcept;
  NtpdObserverUpdate on_pps(
      const PpsAssertRecord& pps, std::int64_t receive_monotonic_ns,
      std::int64_t realtime_minus_monotonic_ns,
      std::int64_t cross_timestamp_uncertainty_ns) noexcept;
  void tick(std::int64_t receive_monotonic_ns) noexcept;
  [[nodiscard]] NtpdObserverStatus snapshot() const;

 private:
  void invalidate(const char* reason,
                  std::int64_t receive_monotonic_ns) noexcept;
  std::uint64_t next_session_id() noexcept;

  NtpdObserverConfig config_;
  AffineClockSync estimator_;
  NtpdObserverStatus status_;
  std::uint64_t session_generation_ = 0;
  std::uint64_t previous_pps_sequence_ = 0;
  std::int64_t previous_cross_offset_ns_ = 0;
  bool have_cross_offset_ = false;
  bool ntp_was_locked_ = false;
};

}  // namespace orbvi::timesync
