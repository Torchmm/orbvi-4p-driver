#include "orbvi_timesync/clock_sync.hpp"
#include "orbvi_timesync/session_identity.hpp"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>
#include <iostream>
#include <string>

using namespace orbvi::timesync;

namespace {

void test_affine_lock_holdover_and_reset() {
  EstimatorConfig config;
  config.minimum_lock_samples = 8;
  config.lock_p95_residual_ns = 200000;
  config.outlier_residual_ns = 2000000;
  config.holdover_after_ns = 2000000000LL;
  config.invalid_after_ns = 5000000000LL;
  AffineClockSync sync(ClockDomain::board_monotonic,
                       ClockDomain::gnss_utc, config);
  sync.reset(7, 1000000000);
  std::string error;
  constexpr long double scale = 1.000025L;
  constexpr std::int64_t offset = 1700000000000000000LL;
  for (std::uint64_t index = 1; index <= 32; ++index) {
    const auto sensor = static_cast<std::int64_t>(index * 1000000000ULL);
    const auto jitter = static_cast<std::int64_t>((index % 5) * 1000) - 2000;
    Observation observation;
    observation.sensor_time_ns = sensor;
    observation.global_time_ns = static_cast<std::int64_t>(
        std::llround(scale * sensor)) + offset + jitter;
    observation.receive_monotonic_ns = sensor + 10000000;
    observation.uncertainty_ns = 50000;
    observation.sequence = index;
    observation.session_id = 7;
    observation.global_time_is_absolute = true;
    assert(sync.observe(observation, error));
  }
  auto model = sync.snapshot();
  assert(model.state == SyncState::locked);
  assert(model.absolute_time_valid);
  assert(std::fabs(model.drift_ppm - 25.0) < 1.0);
  assert(model.residuals.p99_absolute_ns < 10000);
  const auto mapped = sync.map(40000000000LL);
  assert(mapped);
  const auto expected = static_cast<std::int64_t>(
      std::llround(scale * 40000000000LL)) + offset;
  assert(std::llabs(*mapped - expected) < 10000);

  sync.tick(model.last_observation_monotonic_ns + 3000000000LL);
  assert(sync.snapshot().state == SyncState::holdover);
  assert(sync.map(41000000000LL));
  sync.tick(model.last_observation_monotonic_ns + 6000000000LL);
  assert(sync.snapshot().state == SyncState::invalid);
  assert(!sync.map(42000000000LL));

  sync.reset(8, model.last_observation_monotonic_ns + 7000000000LL);
  assert(sync.snapshot().state == SyncState::unsynced);
  assert(sync.snapshot().reset_count == 1);
}

void test_affine_rejects_clock_reset() {
  AffineClockSync sync(ClockDomain::orbvi_imu_iio,
                       ClockDomain::board_monotonic);
  sync.reset(1, 1);
  std::string error;
  Observation first{100, 200, 10, 0, 1, 1, false};
  Observation second{90, 300, 20, 0, 2, 1, false};
  assert(sync.observe(first, error));
  assert(!sync.observe(second, error));
  assert(sync.snapshot().state == SyncState::invalid);
}

void test_counter_wrap_and_reset() {
  CounterUnwrapper counter(8, 10.0, 32);
  auto value = counter.observe(250);
  assert(value.event == CounterEvent::first && value.time_ns == 2500);
  value = counter.observe(255);
  assert(value.event == CounterEvent::normal && value.unwrapped_ticks == 255);
  value = counter.observe(3);
  assert(value.event == CounterEvent::wrapped && value.unwrapped_ticks == 259);
  value = counter.observe(3);
  assert(value.event == CounterEvent::duplicate);
  value = counter.observe(100);
  assert(value.event == CounterEvent::reset && value.unwrapped_ticks == 100);
}

void test_pps_pairer_lock_and_holdover() {
  PpsPairerConfig config;
  config.holdover_after_ns = 2000000000LL;
  config.invalid_after_ns = 5000000000LL;
  PpsUtcPairer pairer(config);
  for (std::uint64_t index = 1; index <= 3; ++index) {
    const auto base = static_cast<std::int64_t>(index * 1000000000ULL);
    assert(!pairer.on_pps({index, base + 100, base}));
    const auto association = pairer.on_time_message(
        {1700000000LL + static_cast<std::int64_t>(index), base + 200000000,
         true, true});
    assert(association);
    assert(association->sequence == index);
    assert(association->state ==
           (index == 3 ? SyncState::locked : SyncState::acquiring));
  }
  assert(pairer.state() == SyncState::locked);
  pairer.tick(6200000000LL);
  assert(pairer.state() == SyncState::holdover);
  pairer.tick(9200000000LL);
  assert(pairer.state() == SyncState::invalid);

  // Loss is recoverable only through a fresh run of consecutive pairs. An
  // untrusted UTC message may reacquire timing but must never become absolute.
  for (std::uint64_t index = 10; index <= 12; ++index) {
    const auto base = static_cast<std::int64_t>(index * 1000000000ULL);
    assert(!pairer.on_pps({index, base + 100, base}));
    const auto association = pairer.on_time_message(
        {1700000100LL + static_cast<std::int64_t>(index), base + 200000000,
         true, false});
    assert(association);
    assert(!association->absolute_time_valid);
  }
  assert(pairer.state() == SyncState::locked);
}

void test_usb_four_timestamp_mapping() {
  EstimatorConfig config;
  config.minimum_lock_samples = 4;
  config.lock_p95_residual_ns = 1000;
  UsbClockMapper mapper(config, 1000000);
  for (std::uint64_t index = 1; index <= 8; ++index) {
    const std::int64_t host_send = index * 1000000000LL;
    UsbExchange exchange;
    exchange.host_send_ns = host_send;
    exchange.board_receive_ns = host_send + 5000000 + 100000;
    exchange.board_send_ns = exchange.board_receive_ns + 20000;
    exchange.host_receive_ns = host_send + 220000;
    exchange.receive_monotonic_ns = exchange.host_receive_ns;
    exchange.sequence = index;
    exchange.board_session_id = 3;
    const auto result = mapper.observe(exchange);
    assert(result.accepted);
    assert(result.round_trip_ns == 200000);
    assert(result.board_minus_host_ns == 5000000);
  }
  const auto model = mapper.snapshot();
  assert(model.state == SyncState::locked);
  assert(!model.absolute_time_valid);
  const auto host = mapper.board_to_host(9005000000LL);
  assert(host && std::llabs(*host - 9000000000LL) < 1000);

  UsbExchange delayed;
  delayed.host_send_ns = 10000000000LL;
  delayed.board_receive_ns = 10005100000LL;
  delayed.board_send_ns = 10005120000LL;
  delayed.host_receive_ns = 10002000000LL;
  delayed.receive_monotonic_ns = delayed.host_receive_ns;
  delayed.sequence = 9;
  delayed.board_session_id = 3;
  const auto rejected = mapper.observe(delayed);
  assert(!rejected.accepted);
  assert(rejected.round_trip_ns > 1000000);
}

void test_process_session_identity() {
  const auto first = derive_process_session_id("boot-a", 100, 1000000);
  assert(first != 0);
  assert(first == derive_process_session_id("boot-a", 100, 1000000));
  assert(first != derive_process_session_id("boot-b", 100, 1000000));
  assert(first != derive_process_session_id("boot-a", 101, 1000000));
  assert(first != derive_process_session_id("boot-a", 100, 1000001));
  bool rejected = false;
  try {
    (void)derive_process_session_id("", 100, 1000000);
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  assert(rejected);
}

}  // namespace

int main() {
  test_affine_lock_holdover_and_reset();
  test_affine_rejects_clock_reset();
  test_counter_wrap_and_reset();
  test_pps_pairer_lock_and_holdover();
  test_usb_four_timestamp_mapping();
  test_process_session_identity();
  std::cout << "PASS: affine drift, residuals, PPS, wrap/reset and USB RTT\n";
  return 0;
}
