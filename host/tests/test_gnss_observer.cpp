#include "orbvi_timesync/gnss_observer.hpp"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

using namespace orbvi::timesync;

namespace {

std::string nmea(std::string payload) {
  unsigned checksum = 0;
  for (const char value : payload) {
    checksum ^= static_cast<unsigned char>(value);
  }
  std::ostringstream output;
  output << '$' << payload << '*' << std::uppercase << std::hex
         << std::setw(2) << std::setfill('0') << checksum;
  return output.str();
}

std::string rmc(unsigned second, char status = 'A', char mode = 'A') {
  std::ostringstream payload;
  payload << "GNRMC,0000" << std::setw(2) << std::setfill('0') << second
          << ".000," << status
          << ",4807.038,N,01131.000,E,0.0,0.0,010124,,," << mode;
  return nmea(payload.str());
}

void test_parser_and_checksum() {
  const auto canonical = parse_nmea_rmc(
      "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A");
  assert(canonical.syntax_valid);
  assert(canonical.fix_valid);
  assert(canonical.utc_seconds == 764426119LL);
  assert(canonical.fractional_nanoseconds == 0);
  assert(canonical.sentence_type == "GPRMC");

  auto current = parse_nmea_rmc(rmc(1));
  assert(current.syntax_valid && current.fix_valid);
  assert(current.utc_seconds == 1704067201LL);

  auto invalid_fix = parse_nmea_rmc(rmc(2, 'V', 'N'));
  assert(invalid_fix.syntax_valid && !invalid_fix.fix_valid);

  const auto fractional = parse_nmea_rmc(nmea(
      "GNRMC,000002.125,A,4807.038,N,01131.000,E,0.0,0.0,010124,,,A"));
  assert(fractional.syntax_valid && fractional.fix_valid);
  assert(fractional.fractional_nanoseconds == 125000000U);

  auto bad_checksum = rmc(3);
  bad_checksum.back() = bad_checksum.back() == '0' ? '1' : '0';
  const auto rejected = parse_nmea_rmc(bad_checksum);
  assert(!rejected.syntax_valid);
}

GnssObserverUpdate feed_pair(GnssClockObserver& observer,
                             std::uint64_t sequence, bool trusted_rmc = true) {
  const std::int64_t local_edge =
      5000000000LL + static_cast<std::int64_t>(sequence) * 1000000000LL;
  const std::int64_t cross_offset = 946684800000000000LL;
  PpsKernelSample pps;
  pps.sequence = sequence;
  pps.assert_realtime_ns = local_edge + cross_offset;
  pps.fetch_monotonic_ns = local_edge + 1000000;
  pps.realtime_minus_monotonic_ns = cross_offset;
  pps.cross_timestamp_uncertainty_ns = 1000;
  const auto pps_update = observer.on_pps(pps);
  assert(pps_update.accepted);
  const auto message = trusted_rmc
                           ? rmc(static_cast<unsigned>(sequence))
                           : rmc(static_cast<unsigned>(sequence), 'V', 'N');
  return observer.on_rmc(message, local_edge + 200000000);
}

void test_trusted_lock_model_and_holdover() {
  GnssObserverConfig config;
  config.base_session_id = 100;
  config.trusted_utc_source = true;
  config.pps_capture_uncertainty_ns = 5000;
  config.estimator.minimum_lock_samples = 8;
  config.estimator.lock_p95_residual_ns = 10000;
  config.estimator.holdover_after_ns = 2000000000LL;
  config.estimator.invalid_after_ns = 5000000000LL;
  config.pairer.holdover_after_ns = 2000000000LL;
  config.pairer.invalid_after_ns = 5000000000LL;
  GnssClockObserver observer(config);

  std::uint64_t observations = 0;
  for (std::uint64_t sequence = 1; sequence <= 10; ++sequence) {
    const auto update = feed_pair(observer, sequence);
    assert(update.accepted);
    if (update.observation) {
      ++observations;
      assert(update.observation->global_time_is_absolute);
      assert(update.observation->uncertainty_ns == 6000);
      assert(update.observation->session_id == 100);
    }
  }
  assert(observations == 8);
  auto status = observer.snapshot();
  assert(status.pairing_state == SyncState::locked);
  assert(status.model.state == SyncState::locked);
  assert(status.model.absolute_time_valid);
  assert(status.model.residuals.maximum_absolute_ns == 0);

  const auto last_receive =
      5000000000LL + 10 * 1000000000LL + 200000000LL;
  observer.tick(last_receive + 3000000000LL);
  status = observer.snapshot();
  assert(status.pairing_state == SyncState::holdover);
  assert(status.model.state == SyncState::holdover);
  observer.tick(last_receive + 6000000000LL);
  status = observer.snapshot();
  assert(status.pairing_state == SyncState::invalid);
  assert(status.model.state == SyncState::invalid);
}

void test_untrusted_source_never_absolute() {
  GnssObserverConfig config;
  config.base_session_id = 200;
  config.trusted_utc_source = false;
  config.estimator.minimum_lock_samples = 4;
  GnssClockObserver observer(config);
  for (std::uint64_t sequence = 1; sequence <= 6; ++sequence) {
    const auto update = feed_pair(observer, sequence);
    if (update.observation) assert(!update.observation->global_time_is_absolute);
  }
  const auto status = observer.snapshot();
  assert(status.model.state == SyncState::locked);
  assert(!status.model.absolute_time_valid);
}

void test_cross_clock_step_starts_new_acquisition() {
  GnssObserverConfig config;
  config.base_session_id = 300;
  config.maximum_cross_clock_step_ns = 1000000;
  GnssClockObserver observer(config);
  assert(observer.on_pps(
      {1, 10000000000LL, 5000000000LL, 5000000000LL, 1000})
             .accepted);
  const auto jump = observer.on_pps(
      {2, 11000000000LL, 6000000000LL, 5010000001LL, 1000});
  assert(!jump.accepted);
  assert(jump.status.cross_clock_steps == 1);
  assert(jump.status.active_session_id == 0);
  assert(jump.status.pairing_state == SyncState::invalid);
  assert(jump.error.find("offset jumped") != std::string::npos);
}

void test_invalid_rmc_is_rejected() {
  GnssClockObserver observer;
  assert(observer.on_pps(
      {1, 10000000000LL, 5000000000LL, 5000000000LL, 1000})
             .accepted);
  auto update = observer.on_rmc(rmc(1, 'V', 'N'), 5200000000LL);
  assert(!update.accepted);
  assert(!update.observation);
}

}  // namespace

int main() {
  test_parser_and_checksum();
  test_trusted_lock_model_and_holdover();
  test_untrusted_source_never_absolute();
  test_cross_clock_step_starts_new_acquisition();
  test_invalid_rmc_is_rejected();
  std::cout << "PASS: NMEA checksum/fix, PPS pairing, trust, drift and reset\n";
  return 0;
}
