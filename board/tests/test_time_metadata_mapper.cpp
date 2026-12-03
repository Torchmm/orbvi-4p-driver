#include "orbvi_usb/board/time_metadata_mapper.hpp"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

using namespace orbvi::usb;
using namespace orbvi::usb::board;

BoardTimeMetadataConfig config(BoardTimeAuthority authority) {
  BoardTimeMetadataConfig value;
  value.authority = authority;
  value.lock_freshness_ms = 2500;
  value.source_capture_uncertainty_ns =
      (authority == BoardTimeAuthority::trusted_gnss ||
       static_cast<unsigned>(authority) == 3) ? 5000 : 0;
  value.clock_sync.raw_to_monotonic.minimum_lock_samples = 8;
  value.clock_sync.raw_to_monotonic.lock_p95_residual_ns = 10000;
  value.clock_sync.raw_to_monotonic.outlier_residual_ns = 1000000;
  value.clock_sync.monotonic_to_realtime =
      value.clock_sync.raw_to_monotonic;
  value.clock_sync.realtime_source_is_absolute =
      authority == BoardTimeAuthority::trusted_gnss || static_cast<unsigned>(authority) == 3;
  return value;
}

void feed(BoardTimeMetadataMapper& mapper, std::uint64_t session,
          std::uint64_t first=1, std::uint64_t last=40,
          std::int64_t epoch=1700000000000000000LL) {
  std::string error;
  for (std::uint64_t sequence = first; sequence <= last; ++sequence) {
    const auto raw = static_cast<std::int64_t>(sequence * 100000000ULL);
    const auto mono = raw + 5000000;
    orbvi::timesync::BoardClockObservation observation;
    observation.monotonic_raw_ns = raw;
    observation.monotonic_at_raw_ns = mono;
    observation.monotonic_at_realtime_ns = mono + 10;
    observation.realtime_ns = epoch + mono + 10;
    observation.raw_monotonic_uncertainty_ns = 100;
    observation.monotonic_realtime_uncertainty_ns = 100;
    observation.receive_monotonic_ns = mono + 1000;
    observation.sequence = sequence;
    observation.session_id = session;
    assert(mapper.observe_clock(observation, error));
  }
}

void test_simulated_lock_never_claims_utc() {
  std::array<std::uint8_t, 16> boot{};
  boot[0] = 1;
  BoardTimeMetadataMapper mapper(config(BoardTimeAuthority::simulated_mcu),
                                 boot, 77, 1);
  feed(mapper, 77);
  auto before_lock = mapper.camera(4000000000ULL, true);
  assert(before_lock.state == TimeSyncState::unsynced);
  assert(!before_lock.sensor_time_mapping_valid());

  mapper.update_ntpd_lock(true, 4100000000LL);
  mapper.tick(4100000000LL);
  const auto camera = mapper.camera(4000000000ULL, true);
  assert(valid_time_sync_metadata(camera));
  assert(camera.state == TimeSyncState::pps_locked_simulated);
  assert(camera.sensor_time_mapping_valid());
  assert(!camera.absolute_time_valid());
  assert(camera.source == TimeSource::mcu);
  assert((camera.flags & kTimeCameraCommonTriggerValid) != 0);

  const auto imu = mapper.imu(4005000000ULL, true);
  assert(valid_time_sync_metadata(imu));
  assert((imu.flags & kTimeImuFsyncValid) != 0);

  mapper.update_ntpd_lock(false, 4200000000LL);
  mapper.tick(4200000000LL);
  const auto holdover = mapper.camera(4100000000ULL, true);
  assert(valid_time_sync_metadata(holdover));
  assert(holdover.state == TimeSyncState::holdover);
  assert(!holdover.absolute_time_valid());
}

void test_trusted_mode_requires_explicit_uncertainty() {
  std::array<std::uint8_t, 16> boot{};
  boot[0] = 2;
  BoardTimeMetadataMapper mapper(config(BoardTimeAuthority::trusted_gnss),
                                 boot, 88, 1);
  feed(mapper, 88);
  mapper.update_ntpd_lock(true, 4100000000LL);
  mapper.tick(4100000000LL);
  const auto metadata = mapper.camera(4000000000ULL, true);
  assert(valid_time_sync_metadata(metadata));
  assert(metadata.state == TimeSyncState::utc_locked);
  assert(metadata.absolute_time_valid());
  assert(metadata.source == TimeSource::gnss);

  auto invalid = config(BoardTimeAuthority::trusted_gnss);
  invalid.source_capture_uncertainty_ns = 0;
  bool threw = false;
  try {
    BoardTimeMetadataMapper rejected(invalid, boot, 99, 1);
    (void)rejected;
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  assert(threw);
}

void test_camera_group_uses_one_mapping_snapshot() {
  std::array<std::uint8_t, 16> boot{};
  boot[0] = 3;
  BoardTimeMetadataMapper mapper(config(BoardTimeAuthority::trusted_gnss),
                                 boot, 101, 1);
  feed(mapper, 101);
  mapper.update_ntpd_lock(true, 4100000000LL);
  mapper.tick(4100000000LL);
  const std::array<std::uint64_t, 4> raw{
      4000000000ULL, 4000001000ULL, 4000002000ULL, 4000003000ULL};
  std::array<std::uint64_t, 4> synchronized{};
  const auto group = mapper.camera_group(raw, true, synchronized);
  assert(valid_time_sync_metadata(group));
  assert(group.state == TimeSyncState::utc_locked);
  assert(group.absolute_time_valid());
  for (std::size_t index = 0; index < synchronized.size(); ++index) {
    assert(synchronized[index] != 0);
    if (index != 0) {
      assert(synchronized[index] > synchronized[index - 1]);
    }
  }
}

void test_external_source_and_clock_step_recovery(std::int64_t step_ns) {
  TimeSyncMetadata value = make_unsynchronized_time_metadata(
      TimestampClockDomain::board_monotonic, 100, {{1}});
  value.source = static_cast<TimeSource>(5);
  value.state = TimeSyncState::utc_locked;
  value.flags = kTimeAbsoluteValid | kTimeSensorMappingValid;
  value.synchronized_timestamp_ns = 1700000000000000000ULL;
  value.sync_generation = 1;
  assert(valid_time_sync_metadata(value));

  std::array<std::uint8_t,16> boot{}; boot[0]=7;
  BoardTimeMetadataMapper mapper(config(static_cast<BoardTimeAuthority>(3)),boot,707,1);
  feed(mapper,707);
  mapper.update_ntpd_lock(true,4100000000LL);
  const auto camera=mapper.camera(4000000000ULL,true);
  const auto imu=mapper.imu(4005000000ULL,true);
  assert(camera.absolute_time_valid() && imu.absolute_time_valid());
  assert(camera.source == static_cast<TimeSource>(5));
  const auto close=[](std::uint64_t a,std::uint64_t b) { return (a>b?a-b:b-a)<=1000; };
  assert(close(camera.synchronized_timestamp_ns,1700000004005000000ULL));
  assert(close(imu.synchronized_timestamp_ns,camera.synchronized_timestamp_ns));
  const auto generation=camera.sync_generation;

  const std::int64_t stepped_epoch=1700000000000000000LL+step_ns;
  std::string error;
  for(std::uint64_t sequence=41;sequence<=80;++sequence) {
    const auto raw=static_cast<std::int64_t>(sequence*100000000ULL);
    const auto mono=raw+5000000;
    orbvi::timesync::BoardClockObservation o;
    o.monotonic_raw_ns=raw; o.monotonic_at_raw_ns=mono;
    o.monotonic_at_realtime_ns=mono+10; o.realtime_ns=stepped_epoch+mono+10;
    o.raw_monotonic_uncertainty_ns=100; o.monotonic_realtime_uncertainty_ns=100;
    o.receive_monotonic_ns=mono+1000; o.sequence=sequence; o.session_id=707;
    assert(mapper.observe_clock(o,error));
    if(sequence==41) {
      assert(!mapper.camera(raw,true).absolute_time_valid());
      assert(mapper.camera(raw,true).sync_generation>generation);
      assert(!mapper.imu(mono,true).absolute_time_valid());
    }
  }
  mapper.update_ntpd_lock(true,8100000000LL);
  const auto recovered=mapper.camera(8000000000ULL,true);
  assert(recovered.absolute_time_valid());
  assert(recovered.sync_generation>generation);
  assert(close(recovered.synchronized_timestamp_ns,std::uint64_t(stepped_epoch)+8005000000ULL));
  assert(!mapper.camera(4000000000ULL,true).sensor_time_mapping_valid());
  assert(!mapper.imu(4005000000ULL,true).sensor_time_mapping_valid());
  mapper.tick(11000000001LL);
  assert(!mapper.imu(8005000000ULL,true).absolute_time_valid());
  assert(mapper.imu(8005000000ULL,true).sync_generation>recovered.sync_generation);
  mapper.update_ntpd_lock(false,8200000000LL);
  const auto lost=mapper.imu(8005000000ULL,true);
  assert(lost.state==TimeSyncState::board_clock && !lost.absolute_time_valid());
  mapper.tick(50000000000LL);
  assert(mapper.camera(8000000000ULL,true).state==TimeSyncState::invalid);
  feed(mapper,707,501,540,stepped_epoch);
  mapper.update_ntpd_lock(true,54100000000LL);
  const auto after_expiry=mapper.camera(54000000000ULL,true);
  assert(after_expiry.absolute_time_valid());
  assert(after_expiry.sync_generation>lost.sync_generation);
}

void test_external_mode_uses_local_clock_without_reference() {
  std::array<std::uint8_t, 16> boot{}; boot[0] = 9;
  BoardTimeMetadataMapper mapper(config(BoardTimeAuthority::external_pps_uart), boot, 909, 1);
  feed(mapper, 909);
  const auto local = mapper.camera(4010000000ULL, true);
  assert(local.source == TimeSource::system_clock);
  assert(valid_time_sync_metadata(local) && local.sensor_time_mapping_valid());
  assert(!local.absolute_time_valid());
  assert(local.sync_age_ms < 2500);
  const auto local_imu = mapper.imu(4015000000ULL, true);
  assert(local_imu.sensor_time_mapping_valid() && !local_imu.absolute_time_valid());
  assert(std::llabs(static_cast<long long>(local.synchronized_timestamp_ns) -
                    static_cast<long long>(local_imu.synchronized_timestamp_ns)) <= 1000);
  mapper.update_ntpd_lock(true, 4020000000LL);
  const auto external = mapper.camera(4030000000ULL, true);
  assert(external.absolute_time_valid() && external.source == TimeSource::external_pps_uart);
  assert(external.sync_generation > local.sync_generation);
  mapper.update_ntpd_lock(false, 4040000000LL);
  const auto lost = mapper.camera(4050000000ULL, true);
  assert(lost.source == TimeSource::system_clock && lost.sensor_time_mapping_valid());
  assert(!lost.absolute_time_valid() && lost.sync_generation > external.sync_generation);
  feed(mapper, 909, 41, 80);
  mapper.tick(8010000000LL);
  const auto continuing = mapper.camera(8020000000ULL, true);
  assert(continuing.sensor_time_mapping_valid() && continuing.sync_age_ms < 2500);
  mapper.update_ntpd_lock(true, 8030000000LL);
  assert(mapper.camera(8040000000ULL, true).absolute_time_valid());
}

}  // namespace

int main() {
  test_external_mode_uses_local_clock_without_reference();
  test_external_source_and_clock_step_recovery(3600000000000LL);
  test_external_source_and_clock_step_recovery(-3600000000000LL);
  test_external_source_and_clock_step_recovery(5000000);
  test_external_source_and_clock_step_recovery(-5000000);
  test_simulated_lock_never_claims_utc();
  test_trusted_mode_requires_explicit_uncertainty();
  test_camera_group_uses_one_mapping_snapshot();
  std::cout << "PASS: board time metadata trust, loss, and holdover gates\n";
  return 0;
}
