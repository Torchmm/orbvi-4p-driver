#include "orbvi_4p_driver/core.hpp"
#include "orbvi_usb/board/time_metadata_mapper.hpp"
#include "orbvi_usb/board/wire_encoder.hpp"
#include "orbvi_usb/stream_parser.hpp"
#include <cstdlib>
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <iostream>
#include <limits>
using namespace orbvi::usb;
using namespace orbvi::usb::ros2;
TimeSyncMetadata locked(std::uint64_t stamp, std::uint64_t generation = 1) {
  TimeSyncMetadata m;
  m.state = TimeSyncState::utc_locked;
  m.clock_domain = TimestampClockDomain::board_monotonic_raw;
  m.source = TimeSource::gnss;
  m.flags = kTimeAbsoluteValid | kTimeSensorMappingValid;
  m.raw_timestamp_ns = 100; m.synchronized_timestamp_ns = stamp;
  m.sync_generation = generation; m.session_id[0] = 1;
  return m;
}
namespace board = orbvi::usb::board;
void test_mapper_wire_selection() {
  board::BoardTimeMetadataConfig board_config;
  board_config.clock_sync.raw_to_monotonic.minimum_lock_samples = 8;
  board_config.clock_sync.monotonic_to_realtime.minimum_lock_samples = 8;
  std::array<std::uint8_t, 16> boot{}; boot[0] = 7;
  board::BoardTimeMetadataMapper mapper(board_config, boot, 77, 1);
  constexpr std::int64_t epoch = 1700000000000000000LL;
  const auto feed = [&](std::uint64_t first, std::uint64_t last, std::int64_t offset) {
    std::string error;
    for (auto sequence = first; sequence <= last; ++sequence) {
      const auto raw = static_cast<std::int64_t>(sequence * 100000000ULL);
      orbvi::timesync::BoardClockObservation o;
      o.monotonic_raw_ns = raw; o.monotonic_at_raw_ns = raw + 5000000;
      o.monotonic_at_realtime_ns = raw + 5000010;
      o.realtime_ns = offset + o.monotonic_at_realtime_ns;
      o.raw_monotonic_uncertainty_ns = 100; o.monotonic_realtime_uncertainty_ns = 100;
      o.receive_monotonic_ns = raw + 5001000; o.sequence = sequence; o.session_id = 77;
      assert(mapper.observe_clock(o, error));
    }
  };
  feed(1, 40, epoch);
  // Explicit device_or_board compatibility policy keeps local board time.
  TimestampSelectionConfig board_policy;
  board_policy.require_device_sync = true;
  board_policy.allow_board_clock = true;
  TimestampSelector board_camera(board_policy), board_imu(board_policy);
  const auto local = mapper.camera(4010000000ULL, true);
  const auto local_selected = board_camera.select(local, 1800000000000000000LL, false);
  assert(local_selected.valid && local_selected.source == SelectedTimeSource::board_clock);
  assert(std::llabs(local_selected.timestamp_ns - (epoch + 4015000000LL)) <= 1000);
  const auto local_imu_before_lock = mapper.imu(4015000000ULL, false);
  assert(board_imu.select(local_imu_before_lock, 1800000000000000000LL, false).valid);
  TimestampSelectionConfig config; config.require_device_sync = true;
  TimestampSelector camera(config), imu(config);
  assert(!camera.select(mapper.camera(4010000000ULL, true), 1800000000000000000LL, false).valid);
  mapper.update_ntpd_lock(true, 4010000000LL);
  mapper.tick(4010000000LL);
  const std::array<std::uint64_t, 4> raw{{4010000000,4010001000,4010002000,4010003000}};
  std::array<std::uint64_t, 4> synchronized{};
  auto group = mapper.camera_group(raw, true, synchronized);
  // The host common stamp uses the latest acquisition, preserving all four.
  group.raw_timestamp_ns = raw[3];
  group.synchronized_timestamp_ns = synchronized[3];
  assert(group.source == TimeSource::external_pps_uart && group.absolute_time_valid());
  assert(group.synchronized_timestamp_ns == synchronized[3]);
  assert(synchronized[3] > synchronized[0]);
  const auto imu_metadata = mapper.imu(raw[3] + 5000000, false);
  assert(std::llabs(static_cast<std::int64_t>(imu_metadata.synchronized_timestamp_ns) -
                    static_cast<std::int64_t>(group.synchronized_timestamp_ns)) <= 1000);
  board::SessionMetadata session;
  session.capabilities = board::kCapabilityImage | board::kCapabilityImu | board::kCapabilityFourCameraFsync | board::kCapabilityTimeMetadata;
  session.generation = 1; session.boot_id = boot; session.producer_start_monotonic_ns = 1;
  session.camera_mask = 0x0f; session.group_tolerance_ns = 100000;
  session.image_payload_version = 2; session.imu_payload_version = 3;
  board::WireEncoder encoder(boot, session);
  std::vector<Message> decoded;
  StreamParser parser([&](Message&& message) { decoded.push_back(std::move(message)); }, ProtocolMode::v2);
  const auto send = [&](const std::vector<std::uint8_t>& bytes) { parser.feed(bytes.data(), bytes.size()); };
  send(encoder.initial_session());
  for (std::size_t c = 0; c < 4; ++c) {
    board::OwnedRawFrame frame;
    frame.camera_id = static_cast<std::uint32_t>(c); frame.frame_id = 1;
    frame.width = 2; frame.height = 2; frame.stride = 2;
    frame.pixel_format = board::RawPixelFormat::raw8; frame.color_filter = board::RawColorFilter::mono;
    frame.sensor_timestamp_ns = raw[c]; frame.time_sync = mapper.camera(raw[c], true);
    frame.pixels = {1,2,3,4}; send(encoder.image(frame, 1));
  }
  board::ImuSample sample; sample.sample_sequence = 1;
  sample.accel_timestamp_ns = static_cast<std::int64_t>(raw[3] + 5000000);
  sample.gyro_timestamp_ns = sample.accel_timestamp_ns; sample.time_sync = imu_metadata;
  send(encoder.imu(sample));
  assert(decoded.size() == 5 && parser.checksum_errors() == 0 && parser.malformed_headers() == 0);
  std::string error;
  for (std::size_t c = 0; c < 4; ++c) {
    ImageDescriptor descriptor;
    assert(decode_image_descriptor(decoded[c].payload.data(), decoded[c].payload.size(), descriptor, error));
    assert(descriptor.time_sync.source == TimeSource::external_pps_uart);
    assert(descriptor.time_sync.raw_timestamp_ns == raw[c]);
    assert(descriptor.time_sync.synchronized_timestamp_ns == synchronized[c]);
  }
  orbvi::usb::ImuSample decoded_imu;
  assert(decode_imu_payload(decoded[4].payload.data(), decoded[4].payload.size(), decoded_imu, error));
  // Local board time must survive the same wire format, without UTC trust.
  board::OwnedRawFrame local_frame;
  local_frame.camera_id = 0; local_frame.frame_id = 2;
  local_frame.width = 2; local_frame.height = 2; local_frame.stride = 2;
  local_frame.pixel_format = board::RawPixelFormat::raw8;
  local_frame.color_filter = board::RawColorFilter::mono;
  local_frame.sensor_timestamp_ns = local.raw_timestamp_ns;
  local_frame.time_sync = local; local_frame.pixels = {1,2,3,4};
  send(encoder.image(local_frame, 2));
  ImageDescriptor local_descriptor;
  assert(decode_image_descriptor(decoded.back().payload.data(), decoded.back().payload.size(), local_descriptor, error));
  assert(local_descriptor.time_sync.state == TimeSyncState::board_clock);
  TimestampSelector local_wire_selector(board_policy);
  assert(local_wire_selector.select(local_descriptor.time_sync, 0, false).valid);
  auto local_sample = sample;
  local_sample.time_sync = local_imu_before_lock;
  local_sample.accel_timestamp_ns = local_imu_before_lock.raw_timestamp_ns;
  local_sample.gyro_timestamp_ns = local_sample.accel_timestamp_ns;
  send(encoder.imu(local_sample));
  orbvi::usb::ImuSample local_decoded_imu;
  assert(decode_imu_payload(decoded.back().payload.data(), decoded.back().payload.size(), local_decoded_imu, error));
  TimestampSelector local_imu_wire_selector(board_policy);
  assert(local_imu_wire_selector.select(local_decoded_imu.time_sync, 0, false).valid);
  DeviceTimelineGate timeline;
  assert(timeline.observe(group) == DeviceTimelineGate::Decision::transition);
  auto old_capture = group;
  old_capture.state = TimeSyncState::unsynced;
  old_capture.flags = 0; old_capture.synchronized_timestamp_ns = 0;
  assert(timeline.observe(old_capture) == DeviceTimelineGate::Decision::current);
  assert(timeline.observe(group) == DeviceTimelineGate::Decision::current);
  const auto image_stamp = camera.select(group, 1800000000000000000LL, false);
  const auto imu_stamp = imu.select(decoded_imu.time_sync, 1800000000000100000LL, false);
  assert(image_stamp.valid && imu_stamp.valid);
  assert(std::llabs(image_stamp.timestamp_ns - (epoch + static_cast<std::int64_t>(raw[3]) + 5000000)) <= 1000);
  assert(std::llabs(image_stamp.timestamp_ns - imu_stamp.timestamp_ns) <= 1000);
  // An explicit lock-loss observation closes the entire generation, even if
  // another stream still has a previously encoded UTC record in its queue.
  auto loss_metadata = group; loss_metadata.state = TimeSyncState::holdover;
  loss_metadata.flags &= ~kTimeAbsoluteValid;
  assert(timeline.observe(loss_metadata) == DeviceTimelineGate::Decision::current);
  assert(timeline.observe(group) == DeviceTimelineGate::Decision::obsolete);
  mapper.update_ntpd_lock(false, 4020000000LL);
  const auto local_after_loss = mapper.camera(4020000000ULL, true);
  assert(timeline.observe(local_after_loss) == DeviceTimelineGate::Decision::transition);
  assert(timeline.observe(group) == DeviceTimelineGate::Decision::obsolete);
  const auto loss_selected = board_camera.select(local_after_loss, 1800000000000200000LL, false);
  assert(loss_selected.valid && loss_selected.source == SelectedTimeSource::board_clock);
  assert(!local_after_loss.absolute_time_valid());
  assert(!imu.select(mapper.imu(raw[3] + 5000000, true), 1800000000000200000LL, false).valid);
  mapper.update_ntpd_lock(true, 4030000000LL);
  auto relocked = mapper.camera(4040000000ULL, true);
  assert(timeline.observe(relocked) == DeviceTimelineGate::Decision::transition);
  camera.reset(); imu.reset();
  assert(camera.select(relocked, 1800000000000300000LL, false).valid);
  assert(timeline.observe(group) == DeviceTimelineGate::Decision::obsolete);
  assert(board_camera.select(relocked, 1800000000000300000LL, false).source == SelectedTimeSource::device_sync);
  // Relearning after a backwards system clock step must be publishable on
  // both streams, while earlier queued records remain obsolete.
  feed(41, 80, epoch - 10000000000LL);
  mapper.update_ntpd_lock(true, 8010000000LL); mapper.tick(8010000000LL);
  auto stepped = mapper.camera(8020000000ULL, true);
  assert(stepped.absolute_time_valid());
  assert(timeline.observe(stepped) == DeviceTimelineGate::Decision::transition);
  camera.reset(); imu.reset();
  auto selected_step = camera.select(stepped, 1800000000000400000LL, false);
  assert(selected_step.valid && selected_step.timestamp_ns < image_stamp.timestamp_ns);
  assert(imu.select(mapper.imu(8025000000ULL, true), 1800000000000500000LL, false).valid);
  assert(timeline.observe(relocked) == DeviceTimelineGate::Decision::obsolete);
  mapper.tick(11000000000LL);
  assert(!camera.select(mapper.camera(11010000000ULL, true), 1800000000000600000LL, false).valid);
  timeline.reset();
  assert(timeline.observe(group) == DeviceTimelineGate::Decision::transition);
}
void test_selectors() {
  test_mapper_wire_selection();
  // The product fallback uses the onboard computer's receive clock, even when
  // the board has a usable but externally unsynchronised clock mapping.
  TimestampSelector product_camera, product_imu;
  auto unsynchronised = locked(1700000000000000000ULL);
  unsynchronised.state = TimeSyncState::board_clock;
  unsynchronised.source = TimeSource::system_clock;
  unsynchronised.flags = kTimeSensorMappingValid;
  for (auto* selector : {&product_camera, &product_imu}) {
    const auto host = selector->select(unsynchronised, 1800000000000000000LL, false);
    assert(host.valid && host.source == SelectedTimeSource::host_fallback);
    assert(host.timestamp_ns == 1800000000000000000LL);
    const auto same_batch = selector->select(unsynchronised, 1800000000000000000LL, false);
    assert(same_batch.valid && same_batch.timestamp_ns == host.timestamp_ns);
    // A valid external epoch must be selected even when behind the host clock.
    const auto external = selector->select(locked(1700000000000000000ULL),
                                           1800000000001000000LL, false);
    assert(external.valid && external.source == SelectedTimeSource::device_sync);
    assert(external.timestamp_ns == 1700000000000000000LL);
    const auto host_again = selector->select(unsynchronised, 1800000000002000000LL, false);
    assert(host_again.valid && host_again.source == SelectedTimeSource::host_fallback);
    assert(host_again.timestamp_ns == 1800000000002000000LL);
  }
  TimestampSelector host_behind;
  assert(host_behind.select(locked(1800000000000000000ULL),
                            1700000000000000000LL, false).valid);
  const auto fallback_behind = host_behind.select(unsynchronised,
                                                 1700000000001000000LL, false);
  assert(fallback_behind.valid && fallback_behind.source == SelectedTimeSource::host_fallback);
  TimestampSelector bad_external_sequence;
  assert(bad_external_sequence.select(locked(1700000000000000000ULL),
                                       1800000000000000000LL, false).valid);
  const auto bad_external = bad_external_sequence.select(locked(1699999999999999999ULL),
                                                         1800000000001000000LL, false);
  assert(!bad_external.valid && bad_external.timestamp_regressed);
  assert(bad_external.source == SelectedTimeSource::device_sync);
  TimestampSelector invalid_external;
  for (int failure = 0; failure < 4; ++failure) {
    auto metadata = locked(1700000000000000000ULL);
    if (failure == 0) metadata.sync_age_ms = 2501;
    if (failure == 1) metadata.estimated_error_ns = 5000001;
    if (failure == 2) metadata.flags &= ~kTimeAbsoluteValid;
    if (failure == 3) metadata.flags &= ~kTimeSensorMappingValid;
    invalid_external.reset();
    const auto selected = invalid_external.select(metadata, 1800000000000000000LL, false);
    assert(selected.valid && selected.source == SelectedTimeSource::host_fallback);
    assert(selected.timestamp_ns == 1800000000000000000LL);
  }
  TimestampSelectionConfig config;
  config.require_device_sync = true;
  TimestampSelector camera(config), imu(config);
  constexpr auto epoch = 1700000000000000000ULL;
  assert(camera.select(locked(epoch), 123, false).timestamp_ns == epoch);
  auto loss = locked(epoch + 1);
  loss.state = TimeSyncState::holdover; loss.flags &= ~kTimeAbsoluteValid;
  assert(!camera.select(loss, 999999999999999999LL, false).valid);
  auto stale = locked(epoch + 2); stale.sync_age_ms = 2501;
  assert(!camera.select(stale, 234, false).valid);
  assert(camera.select(locked(epoch + 2), 235, false).valid);
  auto malformed = locked(epoch + 3); malformed.flags |= 0x80000000U;
  assert(!camera.select(malformed, 345, false).valid);
  assert(camera.select(locked(epoch + 3), 346, false).valid);
  auto excessive_error = locked(epoch + 4); excessive_error.estimated_error_ns = 5000001;
  assert(!camera.select(excessive_error, 347, false).valid);
  assert(camera.select(locked(epoch + 4), 348, false).valid);
  assert(!camera.select(locked(epoch + 4), 456, true).valid);
  auto regressed = camera.select(locked(epoch - 1), 1800000000000000000LL, false);
  assert(!regressed.valid && regressed.timestamp_regressed);
  auto stepped = camera.select(locked(epoch - 10000000000ULL, 2), 567, false);
  assert(stepped.valid && stepped.source == SelectedTimeSource::device_sync);
  assert(stepped.generation_changed);
  auto next = camera.select(locked(epoch - 9990000000ULL, 2), 568, false);
  assert(next.valid && !next.timeline_jumped);
  assert(imu.select(locked(epoch - 10000000000ULL, 2), 678, false).valid);
  camera.reset();
  assert(camera.select(locked(epoch / 2), 789, false).valid);
  TimestampSelector compatibility;
  assert(compatibility.select(loss, 890, false).source == SelectedTimeSource::host_fallback);
  TimestampSelectionConfig board_policy;
  board_policy.require_device_sync = true;
  board_policy.allow_board_clock = true;
  TimestampSelector local(board_policy);
  auto local_metadata = locked(epoch);
  local_metadata.state = TimeSyncState::board_clock;
  local_metadata.source = TimeSource::system_clock;
  local_metadata.flags = kTimeSensorMappingValid;
  assert(local.select(local_metadata, 0, false).timestamp_ns == epoch);
  auto fake_utc = local_metadata; fake_utc.flags |= kTimeAbsoluteValid;
  assert(!local.select(fake_utc, 0, false).valid);
  auto expired = local_metadata; expired.sync_age_ms = 2501;
  assert(!local.select(expired, 0, false).valid);
  auto backwards = local_metadata; backwards.synchronized_timestamp_ns = epoch - 10;
  assert(!local.select(backwards, 0, false).valid);
  backwards.sync_generation++;
  assert(local.select(backwards, 0, false).valid);
  assert(!local.select(local_metadata, 0, true).valid);
  std::cout << "Strict timestamp selector tests passed\n";
}


void test_shared_host_capture_mapping() {
  constexpr std::uint64_t board_epoch = 946684800000000000ULL;
  constexpr std::int64_t host_epoch = 1790000000000000000LL;
  BoardToHostTimeMapperConfig config;
  config.calibration_samples = 3;
  config.minimum_calibration_span_ns = 500000000;
  BoardToHostTimeMapper mapper(config);
  auto local = locked(board_epoch);
  local.state = TimeSyncState::board_clock;
  local.source = TimeSource::system_clock;
  local.flags = kTimeSensorMappingValid;
  local.clock_domain = TimestampClockDomain::board_monotonic_raw;
  const auto observation = [&](std::uint64_t capture, std::uint64_t delivery_delay,
                               TimestampClockDomain domain = TimestampClockDomain::board_monotonic_raw) {
    auto value = local;
    value.synchronized_timestamp_ns = board_epoch + capture;
    value.raw_timestamp_ns = capture + 1;
    value.clock_domain = domain;
    assert(mapper.observe(value, 10000000000ULL + capture + delivery_delay,
                          host_epoch + static_cast<std::int64_t>(capture + delivery_delay)));
    return value;
  };
  observation(0, 60000000);
  observation(1000000, 59000000, TimestampClockDomain::board_monotonic);
  observation(2000000, 58000000);
  assert(!mapper.status().ready); // Three records from one burst are not calibration.
  auto camera = observation(600000000, 2000000);
  assert(mapper.status().ready);
  assert(mapper.to_host_time(camera) == host_epoch + 602000000);
  auto imu = camera;
  imu.clock_domain = TimestampClockDomain::board_monotonic;
  imu.raw_timestamp_ns += 5000000;
  imu.synchronized_timestamp_ns += 1000000;
  assert(mapper.to_host_time(imu) == host_epoch + 603000000);
  // A later lower-delay observation never changes already-established spacing.
  observation(700000000, 0, TimestampClockDomain::board_monotonic);
  assert(mapper.to_host_time(imu) == host_epoch + 603000000);
  for (std::uint64_t i = 0; i < 1000; ++i) {
    auto sample = imu;
    sample.synchronized_timestamp_ns += i * 1000000;
    assert(mapper.to_host_time(sample) == host_epoch + 603000000 + static_cast<std::int64_t>(i * 1000000));
  }
  auto stale = camera; stale.sync_age_ms = 2501;
  assert(!mapper.to_host_time(stale));
  auto invalid = camera; invalid.flags = 0; invalid.synchronized_timestamp_ns = 0;
  assert(!mapper.to_host_time(invalid));
  auto next = local; next.sync_generation = 2;
  next.synchronized_timestamp_ns = board_epoch - 1000000000;
  assert(mapper.observe(next, 12000000000ULL, host_epoch + 2000000000));
  assert(!mapper.status().ready);
  assert(!mapper.to_host_time(camera));
  assert(!mapper.observe(camera, 12001000000ULL, host_epoch + 2001000000));
  next.synchronized_timestamp_ns += 600000000;
  assert(mapper.observe(next, 12600000000ULL, host_epoch + 2600000000));
  next.synchronized_timestamp_ns += 1000000;
  assert(mapper.observe(next, 12601000000ULL, host_epoch + 2601000000));
  assert(mapper.status().ready);
  // A host wall-clock step invalidates the shared anchor and starts warmup.
  next.synchronized_timestamp_ns += 1000000;
  assert(mapper.observe(next, 12602000000ULL, host_epoch + 4602000000));
  assert(!mapper.status().ready);
  assert(mapper.status().host_clock_jumps == 1);
  assert(!mapper.to_host_time(next));
  // Invalid acquisition metadata cannot calibrate the mapper or become receive-time output.
  auto expired = local; expired.sync_age_ms = 2501;
  assert(!mapper.observe(expired, 13000000000ULL, host_epoch + 5000000000));
  auto excessive_error = local; excessive_error.estimated_error_ns = 5000001;
  assert(!mapper.observe(excessive_error, 13000000000ULL, host_epoch + 5000000000));
  auto too_large = local;
  too_large.synchronized_timestamp_ns = std::numeric_limits<std::uint64_t>::max();
  assert(!mapper.observe(too_large, 13000000000ULL, host_epoch + 5000000000));
  mapper.reset();
  assert(!mapper.status().ready && !mapper.to_host_time(imu));
  // External UTC selection bypasses the host mapper without adding its offset.
  TimestampSelectionConfig external_policy;
  external_policy.require_device_sync = true;
  external_policy.allow_board_clock = true;
  TimestampSelector selector(external_policy);
  const auto external = selector.select(locked(1700000000000000000ULL), host_epoch, false);
  assert(external.valid && external.source == SelectedTimeSource::device_sync);
  assert(external.timestamp_ns == 1700000000000000000LL);
  std::cout << "Shared host capture-clock tests passed\n";
}

int main() {
  try { test_selectors(); test_shared_host_capture_mapping(); }
  catch (const std::exception& e) { std::cerr << e.what() << "\n"; return 1; }
  return 0;
}


