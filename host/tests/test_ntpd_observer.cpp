#include "orbvi_timesync/ntpd_observer.hpp"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cstdint>
#include <iostream>
#include <string>

using namespace orbvi::timesync;

namespace {

const std::string locked_peers =
    "     remote           refid      st t when poll reach   delay   offset  jitter\n"
    "==============================================================================\n"
    "*127.127.20.0    .GPS.            0 l    8   16  377    0.000   +0.010   0.002\n";

const std::string locked_variables =
    "associd=0 status=0015 leap_none, sync_pps, 1 event, clock_sync,\n"
    "stratum=1, precision=-21, rootdelay=0.000, rootdisp=1.000\n";

void test_pps_assert_parser() {
  const auto record = parse_pps_assert("1704067200.123456789#42\n");
  assert(record.valid);
  assert(record.realtime_ns == 1704067200123456789LL);
  assert(record.sequence == 42);
  assert(!parse_pps_assert("0.000000000#0").valid);
  assert(!parse_pps_assert("1704067200.12#2").valid);
}

void test_ntpq_lock_gates() {
  const auto locked = parse_ntpq_status(locked_peers, locked_variables);
  assert(locked.query_valid);
  assert(locked.gps_peer_selected);
  assert(locked.system_synchronized);
  assert(locked.locked);
  assert(locked.peer_reach == 255U);

  auto pps_selected = locked_peers;
  pps_selected[pps_selected.find("*127")] = 'o';
  assert(parse_ntpq_status(pps_selected, locked_variables).locked);
  assert(parse_ntpq_status("o127.127.20.0 .EXT. 0 l 1 16 377 0 0 0", locked_variables, ".EXT.").locked);
  assert(!parse_ntpq_status("+127.127.20.0 .GPS. 0 l 1 16 377 0 0 0", locked_variables).locked);
  const auto current = parse_ntpq_status(
      " 127.127.20.0 .GPS. 0 l - 16 0 0.000 +0.000 0.000\n",
      "associd=0 status=c016 leap_alarm, sync_unspec, restart, stratum=16\n");
  assert(current.query_valid);
  assert(!current.gps_peer_selected);
  assert(!current.system_synchronized);
  assert(!current.locked);
}

NtpdObserverUpdate feed(NtpdClockObserver& observer,
                        std::uint64_t sequence,
                        std::int64_t cross_offset) {
  const auto local =
      5000000000LL + static_cast<std::int64_t>(sequence) * 1000000000LL;
  PpsAssertRecord pps;
  pps.valid = true;
  pps.sequence = sequence;
  pps.realtime_ns = local + cross_offset;
  return observer.on_pps(pps, local + 1000000LL, cross_offset, 1000);
}

std::string clockvar(const std::string& time) {
  std::string rmc = "GPRMC," + time + ",A,4807.038,N,01131.000,E,0,0,010124,,,A";
  unsigned checksum = 0; for (char c : rmc) checksum ^= static_cast<unsigned char>(c);
  const char hex[] = "0123456789ABCDEF";
  return "timecode=\"$" + rmc + "*" + hex[checksum >> 4] + hex[checksum & 15] + "\"";
}
void test_fresh_nmea_evidence() {
  FreshNmeaEvidence evidence;
  const auto first = clockvar("000000.00");
  const auto second = clockvar("000001.00");
  const auto epoch = 1704067200000000000LL;
  assert(!evidence.observe(first, 1000000000LL, epoch));
  assert(evidence.observe(second, 2000000000LL, epoch + 1000000000LL));
  assert(evidence.observe(second, 3000000000LL, epoch + 2000000000LL));
  assert(!evidence.observe(second, 5000000000LL, epoch + 4000000000LL));
  assert(!evidence.observe("timecode=garbage", 6000000000LL, epoch + 5000000000LL));
  assert(!evidence.observe(clockvar("000010.00"), 7000000000LL, epoch + 6000000000LL));
}

void test_fresh_pps_evidence() {
  FreshPpsEvidence evidence;
  auto pps = parse_pps_assert("1704067200.000000000#42");
  const auto epoch = pps.realtime_ns;
  assert(!evidence.observe(pps, 1000000000LL, epoch)); // Need actual advancement.
  ++pps.sequence; pps.realtime_ns += 1000000000LL;
  assert(evidence.observe(pps, 2000000000LL, epoch + 1000000000LL));
  assert(evidence.observe(pps, 3000000000LL, epoch + 2000000000LL));
  assert(!evidence.observe(pps, 5000000000LL, epoch + 4000000000LL)); // Frozen sysfs.
  ++pps.sequence; pps.realtime_ns += 1000000000LL;
  assert(!evidence.observe(pps, 6000000000LL, epoch + 5000000000LL)); // Advancing stale timestamps.
  ++pps.sequence; pps.realtime_ns = epoch + 6000000000LL;
  assert(!evidence.observe(pps, 7000000000LL, epoch + 6000000000LL)); // reacquire baseline
  ++pps.sequence; pps.realtime_ns += 1000000000LL;
  assert(evidence.observe(pps, 8000000000LL, epoch + 7000000000LL));
  --pps.sequence;
  assert(!evidence.observe(pps, 8100000000LL, epoch + 7100000000LL));
  assert(!evidence.observe(PpsAssertRecord{}, 8200000000LL, epoch + 7200000000LL));
}

void test_trusted_model_and_loss() {
  NtpdObserverConfig config;
  config.base_session_id = 700;
  config.trusted_utc_source = true;
  config.capture_uncertainty_ns = 5000;
  config.estimator.minimum_lock_samples = 4;
  config.estimator.lock_p95_residual_ns = 10000;
  NtpdClockObserver observer(config);
  const auto locked = parse_ntpq_status(locked_peers, locked_variables);
  observer.update_ntp_status(locked, 5000000000LL);
  constexpr std::int64_t offset = 1700000000000000000LL;
  for (std::uint64_t sequence = 1; sequence <= 6; ++sequence) {
    const auto update = feed(observer, sequence, offset);
    assert(update.accepted);
    assert(update.observation);
    assert(update.observation->global_time_is_absolute);
    assert(update.observation->uncertainty_ns == 6000);
  }
  auto status = observer.snapshot();
  assert(status.state == SyncState::locked);
  assert(status.model.absolute_time_valid);
  assert(status.model.residuals.maximum_absolute_ns <= 256);

  auto lost = locked;
  lost.locked = false;
  lost.system_synchronized = false;
  lost.status = "test loss";
  observer.update_ntp_status(lost, 12000000000LL);
  status = observer.snapshot();
  assert(status.state == SyncState::invalid);
  assert(status.active_session_id == 0);
}

void test_untrusted_and_clock_step() {
  NtpdObserverConfig config;
  config.base_session_id = 800;
  config.trusted_utc_source = false;
  config.maximum_cross_clock_step_ns = 1000000;
  NtpdClockObserver observer(config);
  observer.update_ntp_status(parse_ntpq_status(locked_peers, locked_variables),
                             5000000000LL);
  constexpr std::int64_t offset = 1700000000000000000LL;
  const auto first = feed(observer, 1, offset);
  assert(first.accepted && first.observation);
  assert(!first.observation->global_time_is_absolute);
  const auto jump = feed(observer, 2, offset + 1000001LL);
  assert(!jump.accepted);
  assert(jump.status.state == SyncState::invalid);
  assert(jump.status.cross_clock_steps == 1);
}

}  // namespace

int main() {
  test_pps_assert_parser();
  test_fresh_pps_evidence();
  test_fresh_nmea_evidence();
  test_ntpq_lock_gates();
  test_trusted_model_and_loss();
  test_untrusted_and_clock_step();
  std::cout << "PASS: PPS sysfs, ntpq trust gates, affine lock and loss\n";
  return 0;
}
