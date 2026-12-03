#include "orbvi_timesync/board_clock_sync.hpp"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>

using namespace orbvi::timesync;

namespace {

BoardClockSyncConfig config(bool absolute) {
  BoardClockSyncConfig output;
  output.raw_to_monotonic.minimum_lock_samples = 8;
  output.raw_to_monotonic.lock_p95_residual_ns = 10000;
  output.raw_to_monotonic.outlier_residual_ns = 1000000;
  output.monotonic_to_realtime = output.raw_to_monotonic;
  output.realtime_source_is_absolute = absolute;
  return output;
}

void test_camera_and_imu_chain() {
  BoardClockSync sync(config(false));
  std::string error;
  constexpr std::int64_t epoch = 1700000000000000000LL;
  constexpr long double raw_scale = 1.000022L;
  for (std::uint64_t index = 1; index <= 40; ++index) {
    const auto raw = static_cast<std::int64_t>(index * 100000000ULL);
    const auto mono = static_cast<std::int64_t>(
        std::llround(raw_scale * raw)) + 5000000LL;
    BoardClockObservation observation;
    observation.monotonic_raw_ns = raw;
    observation.monotonic_at_raw_ns = mono;
    observation.monotonic_at_realtime_ns = mono + 100;
    observation.realtime_ns = epoch + mono + 100;
    observation.raw_monotonic_uncertainty_ns = 100;
    observation.monotonic_realtime_uncertainty_ns = 100;
    observation.receive_monotonic_ns = mono + 1000;
    observation.sequence = index;
    observation.session_id = 77;
    assert(sync.observe(observation, error));
  }
  const auto status = sync.snapshot();
  assert(status.state == SyncState::locked);
  assert(status.camera_mapping_valid && status.imu_mapping_valid);
  assert(!status.absolute_time_valid);
  assert(std::fabs(status.raw_to_monotonic.drift_ppm - 22.0) < 0.1);
  const auto camera = sync.camera_raw_to_realtime(5000000000LL);
  const auto imu = sync.imu_monotonic_to_realtime(5005110000LL);
  assert(camera && imu);
  assert(std::llabs(*camera - *imu) < 1000);
}

void test_trust_and_jump_handling() {
  BoardClockSync sync(config(true));
  std::string error;
  for (std::uint64_t index = 1; index <= 12; ++index) {
    const auto time = static_cast<std::int64_t>(index * 100000000ULL);
    assert(sync.observe({time, time + 1, time + 2,
                         1700000000000000000LL + time + 2,
                         10, 10, time + 3, index, 88}, error));
  }
  assert(sync.snapshot().absolute_time_valid);
  for (std::uint64_t index = 13; index <= 15; ++index) {
    const auto time = static_cast<std::int64_t>(index * 100000000ULL);
    (void)sync.observe({time, time + 1, time + 2,
                        1700000000005000000LL + time + 2,
                        10, 10, time + 3, index, 88}, error);
  }
  assert(sync.snapshot().state == SyncState::invalid);
  assert(!sync.snapshot().camera_mapping_valid);
}

}  // namespace

int main() {
  test_camera_and_imu_chain();
  test_trust_and_jump_handling();
  std::cout << "PASS: board RAW/MONOTONIC/REALTIME mapping and jump gate\n";
  return 0;
}
