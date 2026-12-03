#pragma once

#include "orbvi_timesync/clock_sync.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace orbvi::timesync {

// Describes how a pair of timestamps was obtained. A fit made from Linux
// callback/IRQ timestamps is useful diagnostically, but is never promoted to
// a verified sensor hardware-time link.
enum class EventTimingEvidence : std::uint8_t {
  linux_software_timestamp = 0,
  same_hardware_edge = 1,
};

const char* to_string(EventTimingEvidence evidence) noexcept;

struct CounterClockConfig {
  ClockDomain source_domain = ClockDomain::unknown;
  ClockDomain target_domain = ClockDomain::unknown;
  unsigned source_bit_width = 64;
  unsigned target_bit_width = 64;
  double source_frequency_hz = 1.0;
  double target_frequency_hz = 1.0;
  std::uint64_t source_maximum_forward_ticks = 1;
  std::uint64_t target_maximum_forward_ticks = 1;
  EventTimingEvidence evidence =
      EventTimingEvidence::linux_software_timestamp;
  EstimatorConfig estimator;
};

struct CounterPairObservation {
  std::uint64_t source_raw_ticks = 0;
  std::uint64_t target_raw_ticks = 0;
  std::int64_t receive_monotonic_ns = 0;
  std::int64_t uncertainty_ns = 0;
  std::uint64_t sequence = 0;
  std::uint64_t session_id = 0;
  bool target_is_absolute = false;
};

struct CounterClockStatus {
  ClockModel model;
  EventTimingEvidence evidence =
      EventTimingEvidence::linux_software_timestamp;
  bool hardware_link_valid = false;
  CounterEvent last_source_event = CounterEvent::invalid;
  CounterEvent last_target_event = CounterEvent::invalid;
  std::uint64_t counter_resets = 0;
  std::string status;
};

// Fits one counter to another only from paired observations of the same
// physical edge. Typical uses are ICM42688 TMST_FSYNC -> X5 SIF trigger count,
// and X5 SIF PPS count -> GNSS UTC. It has no device I/O.
class CounterClockMapper {
 public:
  explicit CounterClockMapper(CounterClockConfig config);

  void reset(std::uint64_t session_id,
             std::int64_t receive_monotonic_ns) noexcept;
  bool observe(const CounterPairObservation& observation,
               std::string& error) noexcept;
  std::optional<std::int64_t> map_source_ticks(
      std::uint64_t raw_ticks, std::string& error) noexcept;
  void tick(std::int64_t receive_monotonic_ns) noexcept;
  [[nodiscard]] CounterClockStatus snapshot() const;

 private:
  static double tick_period_ns(double frequency_hz);
  static bool counter_event_usable(CounterEvent event) noexcept;

  CounterClockConfig config_;
  CounterUnwrapper source_counter_;
  CounterUnwrapper target_counter_;
  AffineClockSync estimator_;
  CounterClockStatus status_;
  std::uint64_t active_session_id_ = 0;
};

struct PhaseLockConfig {
  double event_frequency_hz = 30.0;
  std::int64_t p95_residual_limit_ns = 100000;
  EventTimingEvidence evidence =
      EventTimingEvidence::linux_software_timestamp;
};

struct PhaseLockResult {
  std::size_t reference_intervals = 0;
  std::size_t complete_intervals = 0;
  std::uint64_t expected_events = 0;
  std::uint64_t observed_events = 0;
  std::uint64_t missing_events = 0;
  std::uint64_t extra_events = 0;
  double phase_offset_ns = 0.0;
  ResidualStatistics phase_residuals;
  bool cadence_locked = false;
  bool hardware_phase_lock_valid = false;
  std::string status;
};

// Offline/batch diagnostic for route B. Reference and event timestamps must
// already be expressed in one counter domain. A software timestamp input may
// show cadence lock but can never prove hardware phase lock.
PhaseLockResult analyze_phase_lock(
    const std::vector<std::int64_t>& reference_edges_ns,
    const std::vector<std::int64_t>& event_edges_ns,
    const PhaseLockConfig& config);

}  // namespace orbvi::timesync
