#include "orbvi_timesync/sensor_event_sync.hpp"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

using namespace orbvi::timesync;

namespace {

CounterClockConfig mapping_config(EventTimingEvidence evidence) {
  CounterClockConfig config;
  config.source_domain = ClockDomain::orbvi_imu_sensor_ticks;
  config.target_domain = ClockDomain::x5_sif_counter;
  config.source_frequency_hz = 32000.0;
  config.target_frequency_hz = 24000000.0;
  config.source_maximum_forward_ticks = 64000;
  config.target_maximum_forward_ticks = 48000000;
  config.evidence = evidence;
  config.estimator.minimum_lock_samples = 8;
  config.estimator.lock_p95_residual_ns = 10000;
  config.estimator.outlier_residual_ns = 1000000;
  return config;
}

void test_shared_edge_counter_mapping() {
  CounterClockMapper mapper(
      mapping_config(EventTimingEvidence::same_hardware_edge));
  std::string error;
  for (std::uint64_t second = 1; second <= 16; ++second) {
    CounterPairObservation pair;
    pair.source_raw_ticks = second * 32000U;
    pair.target_raw_ticks = second * 24000000U + 240U;
    pair.receive_monotonic_ns = static_cast<std::int64_t>(second * 1000000000U);
    pair.uncertainty_ns = 2000;
    pair.sequence = second;
    pair.session_id = 7;
    assert(mapper.observe(pair, error));
  }
  const auto status = mapper.snapshot();
  assert(status.model.state == SyncState::locked);
  assert(status.hardware_link_valid);
  assert(std::fabs(status.model.drift_ppm) < 0.01);
  const auto mapped = mapper.map_source_ticks(17U * 32000U, error);
  assert(mapped);
  assert(std::llabs(*mapped - 17000010000LL) < 1000);
}

void test_software_fit_never_claims_hardware_link() {
  CounterClockMapper mapper(
      mapping_config(EventTimingEvidence::linux_software_timestamp));
  std::string error;
  for (std::uint64_t second = 1; second <= 12; ++second) {
    assert(mapper.observe({second * 32000U, second * 24000000U,
                           static_cast<std::int64_t>(second * 1000000000U),
                           100000, second, 9, false},
                          error));
  }
  assert(mapper.snapshot().model.state == SyncState::locked);
  assert(!mapper.snapshot().hardware_link_valid);
}

void test_counter_reset_requires_new_session() {
  CounterClockMapper mapper(
      mapping_config(EventTimingEvidence::same_hardware_edge));
  std::string error;
  assert(mapper.observe({32000, 24000000, 1000000000, 0, 1, 2, false},
                        error));
  assert(!mapper.observe({10, 48000000, 2000000000, 0, 2, 2, false}, error));
  assert(mapper.snapshot().counter_resets == 1);
  assert(!mapper.snapshot().hardware_link_valid);
}

std::vector<std::int64_t> references() {
  std::vector<std::int64_t> output;
  for (std::int64_t second = 0; second <= 10; ++second) {
    output.push_back(1000000000LL + second * 1000000000LL);
  }
  return output;
}

std::vector<std::int64_t> locked_events() {
  std::vector<std::int64_t> output;
  constexpr long double period = 1000000000.0L / 30.0L;
  for (std::int64_t second = 0; second < 10; ++second) {
    const auto start = 1000000000LL + second * 1000000000LL;
    for (int index = 0; index < 30; ++index) {
      const auto jitter = static_cast<std::int64_t>((index % 5) - 2) * 500;
      output.push_back(start + 5000000LL +
                       static_cast<std::int64_t>(std::llround(index * period)) +
                       jitter);
    }
  }
  return output;
}

void test_phase_lock_trust_gate() {
  PhaseLockConfig config;
  config.evidence = EventTimingEvidence::same_hardware_edge;
  config.p95_residual_limit_ns = 5000;
  const auto result = analyze_phase_lock(references(), locked_events(), config);
  assert(result.reference_intervals == 10);
  assert(result.complete_intervals == 10);
  assert(result.missing_events == 0 && result.extra_events == 0);
  assert(result.cadence_locked);
  assert(result.hardware_phase_lock_valid);
  assert(std::fabs(result.phase_offset_ns - 5000000.0) < 1000.0);

  config.evidence = EventTimingEvidence::linux_software_timestamp;
  const auto software =
      analyze_phase_lock(references(), locked_events(), config);
  assert(software.cadence_locked);
  assert(!software.hardware_phase_lock_valid);

  auto missing = locked_events();
  missing.erase(missing.begin() + 44);
  const auto incomplete = analyze_phase_lock(references(), missing, config);
  assert(!incomplete.cadence_locked);
  assert(incomplete.missing_events == 1);
}

}  // namespace

int main() {
  test_shared_edge_counter_mapping();
  test_software_fit_never_claims_hardware_link();
  test_counter_reset_requires_new_session();
  test_phase_lock_trust_gate();
  std::cout << "PASS: shared-edge counter mapping and PPS phase diagnostics\n";
  return 0;
}
