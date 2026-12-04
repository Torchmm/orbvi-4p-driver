#include "orbvi_usb/board/wire_encoder.hpp"
#include "orbvi_usb/protocol.hpp"
#include "orbvi_usb/device_control.hpp"
#include "orbvi_usb/stream_parser.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace board = orbvi::usb::board;

namespace {

void check(bool value, const char* expression, int line) {
  if (!value) {
    throw std::runtime_error("check failed at line " + std::to_string(line) +
                             ": " + expression);
  }
}
#define CHECK(expression) check(static_cast<bool>(expression), #expression, __LINE__)

template <typename Callable>
void expect_invalid_argument(Callable&& callable) {
  try {
    callable();
  } catch (const std::invalid_argument&) {
    return;
  }
  throw std::runtime_error("expected std::invalid_argument");
}

std::vector<std::uint8_t> hex(const char* text) {
  std::istringstream input(text);
  std::vector<std::uint8_t> result;
  std::string byte;
  while (input >> byte) {
    result.push_back(static_cast<std::uint8_t>(std::stoul(byte, nullptr, 16)));
  }
  return result;
}

void test_cobs_vectors() {
  auto encoded = board::cobs_encode(nullptr, 0);
  CHECK(encoded == std::vector<std::uint8_t>({1}));
  const std::array<std::uint8_t, 1> zero{{0}};
  encoded = board::cobs_encode(zero.data(), zero.size());
  CHECK(encoded == std::vector<std::uint8_t>({1, 1}));
  const std::array<std::uint8_t, 4> mixed{{0x11, 0x22, 0, 0x33}};
  encoded = board::cobs_encode(mixed.data(), mixed.size());
  CHECK(encoded == std::vector<std::uint8_t>({3, 0x11, 0x22, 2, 0x33}));
}

std::array<std::uint8_t, 16> vector_session_id() {
  std::array<std::uint8_t, 16> session_id{};
  for (std::size_t index = 0; index < session_id.size(); ++index) {
    session_id[index] = static_cast<std::uint8_t>(index);
  }
  return session_id;
}

board::SessionMetadata valid_metadata() {
  std::array<std::uint8_t, 16> boot_id{};
  for (std::size_t index = 0; index < boot_id.size(); ++index) {
    boot_id[index] = static_cast<std::uint8_t>(0x10 + index);
  }
  board::SessionMetadata metadata;
  metadata.capabilities = board::kCapabilityImage | board::kCapabilityImu |
                          board::kCapabilityFourCameraFsync |
                          board::kCapabilityPeriodicSession;
  metadata.generation = 7;
  metadata.boot_id = boot_id;
  metadata.producer_start_monotonic_ns = 0x0102030405060708ULL;
  metadata.group_tolerance_ns = 78125;
  metadata.camera_mask = 0x0f;
  metadata.maximum_payload_size = 64U * 1024U * 1024U;
  metadata.image_payload_version = 1;
  metadata.imu_payload_version = 2;
  return metadata;
}

board::WireEncoder vector_encoder() {
  return board::WireEncoder(vector_session_id(), valid_metadata());
}

board::ImuSample make_imu(std::uint64_t sequence) {
  board::ImuSample sample;
  sample.sample_sequence = sequence;
  sample.accel_mps2 = {1.0F + static_cast<float>(sequence), 2.0F, 3.0F};
  sample.gyro_radps = {4.0F, 5.0F, 6.0F};
  sample.temperature_c = 25.0F;
  sample.accel_timestamp_ns = 2001 + static_cast<std::int64_t>(sequence);
  sample.gyro_timestamp_ns = 3002 + static_cast<std::int64_t>(sequence);
  sample.fsync_valid = (sequence & 1U) != 0;
  if (sample.fsync_valid) {
    sample.fsync_timestamp_ns = sample.accel_timestamp_ns - 10;
    sample.sensor_timestamp_ticks = 12345 + sequence;
    sample.fsync_sequence = static_cast<std::uint32_t>(sequence);
    sample.fsync_generation = 4;
    sample.fsync_delta_ticks = 5;
    sample.fsync_event = 1;
  }
  return sample;
}

std::vector<std::uint8_t> reference_image_record(
    const board::OwnedRawFrame& frame, std::uint32_t group_id,
    std::uint64_t sequence) {
  // Deliberately retain the pre-optimization algorithm: materialize payload,
  // concatenate header+payload, then run the contiguous COBS encoder. This is
  // independent of WireEncoder::image()'s scatter encoder and CRC combine.
  std::vector<std::uint8_t> payload(
      board::kImagePayloadDescriptorSize + frame.pixels.size(), 0);
  auto* descriptor = payload.data();
  orbvi::usb::store_le32(descriptor + 0, 1);
  orbvi::usb::store_le32(descriptor + 4, frame.camera_id);
  orbvi::usb::store_le32(descriptor + 8, frame.frame_id);
  orbvi::usb::store_le32(descriptor + 12, group_id);
  orbvi::usb::store_le32(descriptor + 16, frame.width);
  orbvi::usb::store_le32(descriptor + 20, frame.height);
  orbvi::usb::store_le32(descriptor + 24, frame.stride);
  orbvi::usb::store_le32(
      descriptor + 28, static_cast<std::uint32_t>(frame.pixel_format));
  orbvi::usb::store_le32(
      descriptor + 32, static_cast<std::uint32_t>(frame.pixels.size()));
  orbvi::usb::store_le32(descriptor + 36, 3);
  orbvi::usb::store_le64(descriptor + 40, frame.system_timestamp_ns);
  orbvi::usb::store_le32(
      descriptor + 48,
      orbvi::usb::crc32_iso_hdlc(frame.pixels.data(), frame.pixels.size()));
  orbvi::usb::store_le32(
      descriptor + 56, static_cast<std::uint32_t>(frame.color_filter));
  orbvi::usb::store_le32(
      descriptor + 52,
      orbvi::usb::crc32_iso_hdlc(descriptor,
                                 board::kImagePayloadDescriptorSize));
  std::copy(frame.pixels.begin(), frame.pixels.end(),
            payload.begin() + board::kImagePayloadDescriptorSize);

  std::vector<std::uint8_t> decoded(board::kV2HeaderSize + payload.size(), 0);
  auto* header = decoded.data();
  std::copy_n("X5US", 4, header);
  header[4] = 2;
  header[5] = 4;
  header[7] = static_cast<std::uint8_t>(board::kV2HeaderSize);
  orbvi::usb::store_le32(header + 8,
                         static_cast<std::uint32_t>(payload.size()));
  orbvi::usb::store_le64(header + 16, sequence);
  orbvi::usb::store_le64(header + 24, frame.sensor_timestamp_ns);
  const auto session_id = vector_session_id();
  std::copy(session_id.begin(), session_id.end(), header + 32);
  orbvi::usb::store_le32(
      header + 48,
      orbvi::usb::crc32_iso_hdlc(payload.data(), payload.size()));
  std::copy(payload.begin(), payload.end(),
            decoded.begin() + board::kV2HeaderSize);
  orbvi::usb::store_le32(
      header + 12,
      orbvi::usb::crc32_iso_hdlc(header, board::kV2HeaderSize));
  auto encoded = board::cobs_encode(decoded.data(), decoded.size());
  encoded.push_back(0);
  return encoded;
}

board::OwnedRawFrame make_frame(std::uint32_t width, std::uint32_t height,
                                board::RawPixelFormat format,
                                std::uint8_t fill) {
  board::OwnedRawFrame frame;
  frame.camera_id = 2;
  frame.frame_id = 0x10203040U;
  frame.width = width;
  frame.height = height;
  frame.stride = width * 2U;
  frame.pixel_format = format;
  frame.color_filter = board::RawColorFilter::gbrg;
  frame.sensor_timestamp_ns = 0x0102030405060708ULL;
  frame.system_timestamp_ns = 0x1112131415161718ULL;
  frame.pixels.assign(static_cast<std::size_t>(frame.stride) * height, fill);
  return frame;
}

void test_crc32_combine() {
  const std::string check_text = "123456789";
  CHECK(orbvi::usb::crc32_iso_hdlc(
            reinterpret_cast<const std::uint8_t*>(check_text.data()),
            check_text.size()) == 0xcbf43926U);
  for (std::size_t cut = 0; cut <= check_text.size(); ++cut) {
    const auto* bytes =
        reinterpret_cast<const std::uint8_t*>(check_text.data());
    const std::uint32_t first = orbvi::usb::crc32_iso_hdlc(bytes, cut);
    const std::uint32_t second =
        orbvi::usb::crc32_iso_hdlc(bytes + cut, check_text.size() - cut);
    CHECK(board::crc32_combine_iso_hdlc(
              first, second, check_text.size() - cut) == 0xcbf43926U);
  }

  std::vector<std::uint8_t> bytes(4097);
  std::uint32_t state = 0x12345678U;
  for (auto& byte : bytes) {
    state = state * 1664525U + 1013904223U;
    byte = static_cast<std::uint8_t>(state >> 24U);
  }
  const std::uint32_t whole =
      orbvi::usb::crc32_iso_hdlc(bytes.data(), bytes.size());
  for (std::size_t cut = 0; cut <= bytes.size(); ++cut) {
    const std::uint32_t first =
        orbvi::usb::crc32_iso_hdlc(bytes.data(), cut);
    const std::uint32_t second = orbvi::usb::crc32_iso_hdlc(
        bytes.data() + cut, bytes.size() - cut);
    CHECK(board::crc32_combine_iso_hdlc(first, second,
                                         bytes.size() - cut) == whole);
  }
}

void test_session_metadata_validation() {
  const auto id = vector_session_id();
  const auto expect_bad = [&](const board::SessionMetadata& metadata) {
    expect_invalid_argument(
        [&] { static_cast<void>(board::WireEncoder(id, metadata)); });
  };

  auto metadata = valid_metadata();
  expect_invalid_argument([&] {
    static_cast<void>(board::WireEncoder({}, metadata));
  });
  metadata = valid_metadata();
  metadata.boot_id.fill(0);
  expect_bad(metadata);
  metadata = valid_metadata();
  metadata.producer_start_monotonic_ns = 0;
  expect_bad(metadata);
  metadata = valid_metadata();
  metadata.camera_mask = 0x10;
  expect_bad(metadata);
  metadata = valid_metadata();
  metadata.maximum_payload_size = 0;
  expect_bad(metadata);
  metadata = valid_metadata();
  metadata.maximum_payload_size = 64U * 1024U * 1024U + 1U;
  expect_bad(metadata);

  metadata = valid_metadata();
  metadata.image_payload_version = 0;
  expect_bad(metadata);
  metadata = valid_metadata();
  metadata.capabilities &= ~board::kCapabilityImage;
  expect_bad(metadata);
  metadata = valid_metadata();
  metadata.image_payload_version = 2;
  expect_bad(metadata);
  metadata = valid_metadata();
  metadata.imu_payload_version = 0;
  expect_bad(metadata);
  metadata = valid_metadata();
  metadata.capabilities &= ~board::kCapabilityImu;
  expect_bad(metadata);
  metadata = valid_metadata();
  metadata.imu_payload_version = 3;
  expect_bad(metadata);

  metadata = valid_metadata();
  metadata.capabilities &= ~board::kCapabilityFourCameraFsync;
  metadata.group_tolerance_ns = 0;
  metadata.camera_mask = 0;
  expect_bad(metadata);
  metadata = valid_metadata();
  metadata.capabilities &= ~board::kCapabilityImage;
  metadata.image_payload_version = 0;
  expect_bad(metadata);
  metadata = valid_metadata();
  metadata.camera_mask = 0x07;
  expect_bad(metadata);
  metadata = valid_metadata();
  metadata.group_tolerance_ns = 0;
  expect_bad(metadata);
  metadata = valid_metadata();
  metadata.capabilities &= ~board::kCapabilityFourCameraFsync;
  expect_bad(metadata);

  // These host-valid non-FSYNC session shapes must remain constructible.
  metadata = valid_metadata();
  metadata.capabilities = 0;
  metadata.camera_mask = 0;
  metadata.group_tolerance_ns = 0;
  metadata.image_payload_version = 0;
  metadata.imu_payload_version = 0;
  CHECK(!board::WireEncoder(id, metadata).initial_session().empty());
  metadata.capabilities = board::kCapabilityImage;
  metadata.camera_mask = 0x01;
  metadata.image_payload_version = 1;
  CHECK(!board::WireEncoder(id, metadata).initial_session().empty());
  metadata.capabilities = board::kCapabilityImu;
  metadata.camera_mask = 0;
  metadata.image_payload_version = 0;
  metadata.imu_payload_version = 2;
  CHECK(!board::WireEncoder(id, metadata).initial_session().empty());
}

void test_optimized_image_matches_reference() {
  std::array<board::OwnedRawFrame, 3> frames{
      make_frame(128, 2, board::RawPixelFormat::raw10_le16_msb, 0x7f),
      make_frame(127, 3, board::RawPixelFormat::raw10_le16_lsb, 0),
      make_frame(1088, 1280, board::RawPixelFormat::raw10_le16_lsb, 0xa5),
  };
  std::uint32_t state = 0x5eed1234U;
  for (auto& byte : frames[1].pixels) {
    state = state * 1103515245U + 12345U;
    byte = static_cast<std::uint8_t>(state >> 24U);
  }
  for (const auto& frame : frames) {
    auto encoder = vector_encoder();
    encoder.initial_session();
    const auto expected = reference_image_record(frame, 0xaabbccddU, 1);
    const auto actual = encoder.image(frame, 0xaabbccddU);
    CHECK(actual == expected);
  }
}

void test_explicit_sequence_is_transactional() {
  auto encoder = vector_encoder();
  static_cast<void>(encoder.initial_session());
  const auto frame =
      make_frame(4, 2, board::RawPixelFormat::raw10_le16_lsb, 0);
  const auto expected = reference_image_record(frame, 123, 1);
  const auto prepared = encoder.image_at_sequence(frame, 123, 1);
  CHECK(prepared == expected);
  CHECK(encoder.next_sequence() == 1);
  encoder.commit_image_sequences(1, 1);
  CHECK(encoder.next_sequence() == 2);

  bool stale = false;
  try {
    encoder.commit_image_sequences(1, 1);
  } catch (const std::logic_error&) {
    stale = true;
  }
  CHECK(stale);
  CHECK(encoder.next_sequence() == 2);
  expect_invalid_argument([&] { encoder.commit_image_sequences(2, 0); });
  CHECK(encoder.next_sequence() == 2);
}

void test_frozen_session_vector() {
  auto encoder = vector_encoder();
  const auto actual = encoder.initial_session();
  // Frozen in docs/X5US_V2.md. This excludes the separate leading flush zero;
  // initial_session() returns COBS(record) plus its trailing delimiter.
  const auto expected = hex(
      "06 58 35 55 53 02 04 01 38 40 01 01 05 5b 49 dd 07 "
      "01 01 01 01 01 01 01 09 08 07 06 05 04 03 02 01 "
      "14 01 02 03 04 05 06 07 08 09 0a 0b 0c 0d 0e 0f "
      "c6 4f 76 07 01 01 01 02 01 01 01 02 1b 01 01 02 "
      "07 01 01 01 01 01 01 1c 10 11 12 13 14 15 16 17 "
      "18 19 1a 1b 1c 1d 1e 1f 08 07 06 05 04 03 02 01 "
      "2d 31 01 01 01 01 01 02 0f 01 01 01 01 01 03 04 "
      "01 01 01 02 02 01 01 01 00");
  CHECK(actual == expected);
  CHECK(encoder.next_sequence() == 1);
  const auto periodic = encoder.periodic_session();
  CHECK(!periodic.empty() && periodic.back() == 0);
  CHECK(encoder.next_sequence() == 2);
}

void test_image_and_imu_records() {
  auto encoder = vector_encoder();
  encoder.initial_session();

  board::OwnedRawFrame frame;
  frame.camera_id = 0;
  frame.frame_id = 42;
  frame.width = 4;
  frame.height = 2;
  frame.stride = 8;
  frame.pixel_format = board::RawPixelFormat::raw10_le16_lsb;
  frame.color_filter = board::RawColorFilter::rggb;
  frame.sensor_timestamp_ns = 1000;
  frame.system_timestamp_ns = 1100;
  frame.pixels.resize(16);
  for (std::size_t index = 0; index < frame.pixels.size(); ++index) {
    frame.pixels[index] = static_cast<std::uint8_t>(index);
  }
  const auto image = encoder.image(frame, 7);
  CHECK(!image.empty() && image.back() == 0);
  const auto frozen_image = hex(
      "07 58 35 55 53 02 04 03 38 50 01 01 06 e9 c2 cd ea "
      "01 01 01 01 01 01 01 03 e8 03 01 01 01 01 01 01 "
      "14 01 02 03 04 05 06 07 08 09 0a 0b 0c 0d 0e 0f "
      "64 7e e9 92 01 01 01 02 01 01 01 01 01 01 01 02 "
      "2a 01 01 02 07 01 01 02 04 01 01 02 02 01 01 02 "
      "08 01 01 02 01 01 01 02 10 01 01 02 03 01 01 03 "
      "4c 04 01 01 01 01 01 0a 88 e2 ce ce f2 f1 51 07 "
      "02 01 01 01 01 01 01 01 10 01 02 03 04 05 06 07 "
      "08 09 0a 0b 0c 0d 0e 0f 00");
  CHECK(image == frozen_image);

  board::ImuSample imu;
  imu.sample_sequence = 99;
  imu.accel_mps2 = {1.0F, 2.0F, 3.0F};
  imu.gyro_radps = {4.0F, 5.0F, 6.0F};
  imu.temperature_c = 25.0F;
  imu.accel_timestamp_ns = 2001;
  imu.gyro_timestamp_ns = 2002;
  imu.fsync_valid = true;
  imu.fsync_timestamp_ns = 1990;
  imu.sensor_timestamp_ticks = 12345;
  imu.fsync_sequence = 3;
  imu.fsync_generation = 4;
  imu.fsync_delta_ticks = 5;
  imu.fsync_event = 1;
  const auto imu_record = encoder.imu(imu);
  CHECK(!imu_record.empty() && imu_record.back() == 0);
  CHECK(std::find(image.begin(), image.end() - 1, 0) == image.end() - 1);
  CHECK(std::find(imu_record.begin(), imu_record.end() - 1, 0) ==
        imu_record.end() - 1);
  CHECK(encoder.next_sequence() == 3);
}

void test_imu_v3_time_metadata_and_v2_compatibility() {
  auto v3_metadata = valid_metadata();
  v3_metadata.capabilities |= board::kCapabilityTimeMetadata;
  v3_metadata.imu_payload_version = 3;
  board::WireEncoder encoder(vector_session_id(), v3_metadata);
  static_cast<void>(encoder.initial_session());
  auto sample = make_imu(77);
  const auto raw_timestamp = static_cast<std::uint64_t>(
      std::min(sample.accel_timestamp_ns, sample.gyro_timestamp_ns));
  sample.time_sync.state = orbvi::usb::TimeSyncState::utc_locked;
  sample.time_sync.clock_domain =
      orbvi::usb::TimestampClockDomain::board_monotonic;
  sample.time_sync.source = orbvi::usb::TimeSource::gnss;
  sample.time_sync.flags = orbvi::usb::kTimeAbsoluteValid |
                           orbvi::usb::kTimeSensorMappingValid |
                           orbvi::usb::kTimeImuFsyncValid;
  sample.time_sync.raw_timestamp_ns = raw_timestamp;
  sample.time_sync.synchronized_timestamp_ns = 1700000000000000077ULL;
  sample.time_sync.sync_generation = 4;
  sample.time_sync.sync_age_ms = 5;
  sample.time_sync.estimated_error_ns = 40000;
  sample.time_sync.session_id = vector_session_id();

  const auto record = encoder.imu(sample);
  std::vector<std::uint8_t> decoded;
  std::string error;
  CHECK(orbvi::usb::cobs_decode(record.data(), record.size() - 1U, decoded,
                                orbvi::usb::kMaxV2DecodedRecordSize, error));
  orbvi::usb::MessageHeader header;
  CHECK(orbvi::usb::decode_header_v2(decoded.data(), decoded.size(), header,
                                     error));
  CHECK(header.payload_size == orbvi::usb::kImuPayloadV3Size);
  orbvi::usb::ImuSample host_sample;
  CHECK(orbvi::usb::decode_imu_payload(
      decoded.data() + orbvi::usb::kWireHeaderV2Size, header.payload_size,
      host_sample, error));
  CHECK(host_sample.payload_version == 3);
  CHECK(host_sample.time_sync.absolute_time_valid());
  CHECK(host_sample.time_sync.sensor_time_mapping_valid());
  CHECK(host_sample.time_sync.synchronized_timestamp_ns ==
        sample.time_sync.synchronized_timestamp_ns);
  CHECK(host_sample.time_sync.session_id == vector_session_id());

  auto simulated = sample;
  simulated.time_sync.state =
      orbvi::usb::TimeSyncState::pps_locked_simulated;
  simulated.time_sync.source = orbvi::usb::TimeSource::mcu;
  simulated.time_sync.flags &= ~orbvi::usb::kTimeAbsoluteValid;
  CHECK(!encoder.imu(simulated).empty());
  simulated.time_sync.flags |= orbvi::usb::kTimeAbsoluteValid;
  expect_invalid_argument([&] { static_cast<void>(encoder.imu(simulated)); });

  // The unchanged v2 encoder/decoder remains accepted and exposes no time
  // metadata validity.
  auto v2_encoder = vector_encoder();
  static_cast<void>(v2_encoder.initial_session());
  const auto v2_record = v2_encoder.imu(make_imu(78));
  CHECK(orbvi::usb::cobs_decode(v2_record.data(), v2_record.size() - 1U,
                                decoded,
                                orbvi::usb::kMaxV2DecodedRecordSize, error));
  CHECK(orbvi::usb::decode_header_v2(decoded.data(), decoded.size(), header,
                                     error));
  CHECK(orbvi::usb::decode_imu_payload(
      decoded.data() + orbvi::usb::kWireHeaderV2Size, header.payload_size,
      host_sample, error));
  CHECK(host_sample.payload_version == 2);
  CHECK(host_sample.time_sync.version == 0);
  CHECK(!host_sample.time_sync.absolute_time_valid());
}

void test_reusable_imu_output_is_byte_exact_and_retains_capacity() {
  auto compatibility_encoder = vector_encoder();
  auto reusable_encoder = vector_encoder();
  CHECK(compatibility_encoder.initial_session() ==
        reusable_encoder.initial_session());

  std::vector<std::uint8_t> reused;
  const std::uint8_t* storage = nullptr;
  std::size_t capacity = 0;
  for (std::uint64_t index = 0; index < 64; ++index) {
    const auto sample = make_imu(1000 + index);
    const auto expected = compatibility_encoder.imu(sample);
    reusable_encoder.imu(sample, reused);
    CHECK(reused == expected);
    CHECK(!reused.empty() && reused.back() == 0);
    if (index == 0) {
      storage = reused.data();
      capacity = reused.capacity();
      CHECK(capacity >= reused.size());
    } else {
      CHECK(reused.data() == storage);
      CHECK(reused.capacity() == capacity);
    }
  }
  CHECK(reusable_encoder.next_sequence() ==
        compatibility_encoder.next_sequence());

  auto invalid = make_imu(2000);
  invalid.gyro_timestamp_ns = 0;
  const auto next_sequence = reusable_encoder.next_sequence();
  expect_invalid_argument([&] { reusable_encoder.imu(invalid, reused); });
  CHECK(reusable_encoder.next_sequence() == next_sequence);
  CHECK(reused.data() == storage);
  CHECK(reused.capacity() == capacity);
}

void test_boot_id() {
  std::array<std::uint8_t, 16> value{};
  CHECK(board::parse_linux_boot_id("00112233-4455-6677-8899-aabbccddeeff\n",
                                   value));
  CHECK(value[0] == 0x00 && value[15] == 0xff);
  CHECK(!board::parse_linux_boot_id("not-a-uuid", value));
}

void test_command_between_image_and_lookahead() {
  using namespace orbvi::usb;
  auto encoder = vector_encoder();
  StreamParser parser([](Message&&) {}, ProtocolMode::v2);
  auto feed = [&](const std::vector<std::uint8_t>& b) { parser.feed(b.data(), b.size()); };
  feed(encoder.initial_session());
  auto frame = make_frame(4, 2, board::RawPixelFormat::raw10_le16_lsb, 0);
  // Same reservation order as the publisher: group, commands, IMU, lookahead.
  const auto image = encoder.image(frame, 1);
  ControlResponse response;
  response.opcode = ControlOpcode::get_time_status;
  response.request_id = 7; response.status = ControlStatus::accepted;
  const auto body = encode_device_reply(response, encode_time_status({}));
  const auto command = encoder.command(body, 5000);
  const auto imu = encoder.imu(make_imu(1));
  auto lookahead = encoder;
  const auto next = lookahead.image_at_sequence(frame, 2, encoder.next_sequence());
  feed(image); feed(command); feed(imu);
  encoder.commit_image_sequences(encoder.next_sequence(), 1);
  feed(next); feed(encoder.periodic_session());
  CHECK(parser.sequence_errors() == 0 && parser.sequence_gaps() == 0);
  CHECK(parser.malformed_headers() == 0 && parser.checksum_errors() == 0);
}

}  // namespace

int main() {
  test_cobs_vectors();
  test_crc32_combine();
  test_session_metadata_validation();
  test_frozen_session_vector();
  test_image_and_imu_records();
  test_imu_v3_time_metadata_and_v2_compatibility();
  test_reusable_imu_output_is_byte_exact_and_retains_capacity();
  test_optimized_image_matches_reference();
  test_explicit_sequence_is_transactional();
  test_boot_id();
  test_command_between_image_and_lookahead();
  std::cout << "board wire encoder tests passed\n";
  return 0;
}
