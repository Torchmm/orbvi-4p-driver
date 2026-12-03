#pragma once

#include "orbvi_timesync/clock_sync.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace orbvi::timesync {

struct NmeaRmcResult {
  bool syntax_valid = false;
  bool fix_valid = false;
  std::int64_t utc_seconds = 0;
  std::uint32_t fractional_nanoseconds = 0;
  std::string sentence_type;
  char mode = '\0';
  std::string error;
};

// Parses a checksum-protected NMEA RMC sentence without consulting or changing
// any system clock. UTC seconds use the Unix epoch; leap-second value 60 is
// rejected because a separate leap-second policy is required for unambiguous
// POSIX/ROS conversion.
NmeaRmcResult parse_nmea_rmc(std::string_view sentence) noexcept;

struct PpsKernelSample {
  std::uint64_t sequence = 0;
  std::int64_t assert_realtime_ns = 0;
  std::int64_t fetch_monotonic_ns = 0;
  std::int64_t realtime_minus_monotonic_ns = 0;
  std::int64_t cross_timestamp_uncertainty_ns = 0;
};

struct GnssObserverConfig {
  PpsPairerConfig pairer;
  EstimatorConfig estimator;
  // Explicitly documents which UTC second an RMC message names relative to
  // its associated PPS edge. Valid commissioning values are -1, 0 or +1 and
  // must come from the GNSS device manual/measurement.
  int rmc_utc_second_offset = 0;
  std::int64_t pps_capture_uncertainty_ns = 0;
  std::int64_t maximum_cross_clock_step_ns = 10000000;
  std::uint64_t base_session_id = 1;
  bool trusted_utc_source = false;
};

struct GnssObserverStatus {
  SyncState pairing_state = SyncState::unsynced;
  ClockModel model;
  std::uint64_t active_session_id = 0;
  std::uint64_t pps_samples = 0;
  std::uint64_t rmc_sentences = 0;
  std::uint64_t emitted_observations = 0;
  std::uint64_t rejected_events = 0;
  std::uint64_t cross_clock_steps = 0;
  std::int64_t latest_pairing_latency_ns = 0;
  bool trusted_utc_source = false;
  std::string status;
};

struct GnssObserverUpdate {
  bool accepted = false;
  std::optional<Observation> observation;
  GnssObserverStatus status;
  std::string error;
};

// Converts LinuxPPS CLOCK_REALTIME assert timestamps into board monotonic time
// using an explicit cross-clock sample, pairs them with validated RMC seconds,
// and produces BOARD_MONOTONIC -> GNSS_UTC observations. It never calls
// clock_settime/adjtimex and has no USB, Gadget or camera dependency.
class GnssClockObserver {
 public:
  explicit GnssClockObserver(GnssObserverConfig config = {});

  GnssObserverUpdate on_pps(const PpsKernelSample& sample) noexcept;
  GnssObserverUpdate on_rmc(std::string_view sentence,
                            std::int64_t receive_monotonic_ns) noexcept;
  void tick(std::int64_t receive_monotonic_ns) noexcept;
  void reset(std::uint64_t base_session_id,
             std::int64_t receive_monotonic_ns) noexcept;
  [[nodiscard]] GnssObserverStatus snapshot() const;

 private:
  GnssObserverUpdate finish(
      const std::optional<PpsAssociation>& association,
      std::int64_t receive_monotonic_ns, bool event_accepted,
      std::string error) noexcept;
  void invalidate_pairing(const char* reason,
                          std::int64_t receive_monotonic_ns) noexcept;
  std::uint64_t next_session_id() noexcept;

  GnssObserverConfig config_;
  PpsUtcPairer pairer_;
  AffineClockSync estimator_;
  GnssObserverStatus status_;
  std::uint64_t session_generation_ = 0;
  std::uint64_t latest_pps_sequence_ = 0;
  std::int64_t latest_pps_uncertainty_ns_ = 0;
  std::int64_t previous_cross_offset_ns_ = 0;
  bool have_cross_offset_ = false;
  bool pairer_was_locked_ = false;
};

}  // namespace orbvi::timesync
