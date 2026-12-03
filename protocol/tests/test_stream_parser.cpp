#include "orbvi_usb/protocol.hpp"
#include "orbvi_usb/stream_parser.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using orbvi::usb::Message;
using orbvi::usb::MessageType;

namespace {

void check(bool condition, const char* expression, int line) {
  if (!condition) {
    throw std::runtime_error("CHECK failed at line " + std::to_string(line) +
                             ": " + expression);
  }
}

#define CHECK(expression) check(static_cast<bool>(expression), #expression, __LINE__)

std::vector<std::uint8_t> make_message(MessageType type, std::uint32_t sequence,
                                       std::uint64_t timestamp,
                                       const std::vector<std::uint8_t>& payload) {
  auto header = orbvi::usb::encode_header(
      type, static_cast<std::uint32_t>(payload.size()), sequence, timestamp);
  std::vector<std::uint8_t> result(header.begin(), header.end());
  result.insert(result.end(), payload.begin(), payload.end());
  return result;
}

orbvi::usb::SessionId make_session_id(std::uint8_t first = 0) {
  orbvi::usb::SessionId id;
  for (std::size_t index = 0; index < id.bytes.size(); ++index) {
    id.bytes[index] = static_cast<std::uint8_t>(first + index);
  }
  return id;
}

std::vector<std::uint8_t> make_session_payload() {
  std::vector<std::uint8_t> payload(orbvi::usb::kSessionPayloadV1Size, 0);
  orbvi::usb::store_le32(payload.data() + 0, 1);
  orbvi::usb::store_le32(
      payload.data() + 4,
      orbvi::usb::kSessionCapabilityImage |
          orbvi::usb::kSessionCapabilityImu |
          orbvi::usb::kSessionCapabilityFourCameraFsync |
          orbvi::usb::kSessionCapabilityPeriodicSession);
  orbvi::usb::store_le64(payload.data() + 8, 7);
  for (std::size_t index = 0; index < 16; ++index) {
    payload[16 + index] = static_cast<std::uint8_t>(0x10U + index);
  }
  orbvi::usb::store_le64(payload.data() + 32, 0x0102030405060708ULL);
  orbvi::usb::store_le64(payload.data() + 40, 78125);
  orbvi::usb::store_le32(payload.data() + 48, 0x0f);
  orbvi::usb::store_le32(payload.data() + 52,
                         orbvi::usb::kMaxPayloadSize);
  orbvi::usb::store_le32(payload.data() + 56, 1);
  orbvi::usb::store_le32(payload.data() + 60, 2);
  return payload;
}

std::vector<std::uint8_t> make_imu_v1_payload() {
  std::vector<std::uint8_t> payload(orbvi::usb::kImuPayloadV1Size, 0);
  orbvi::usb::store_le32(payload.data(), 1);
  const std::array<float, 7> values{{1.0F, 2.0F, 3.0F, 4.0F,
                                      5.0F, 6.0F, 25.0F}};
  for (std::size_t index = 0; index < values.size(); ++index) {
    std::uint32_t bits = 0;
    std::memcpy(&bits, &values[index], sizeof(bits));
    const std::size_t offset = index < 3 ? 8 + index * 4
                              : index < 6 ? 20 + (index - 3) * 4
                                          : 32;
    orbvi::usb::store_le32(payload.data() + offset, bits);
  }
  return payload;
}

std::vector<std::uint8_t> parse_hex(const std::string& text) {
  std::istringstream input(text);
  std::vector<std::uint8_t> bytes;
  std::string token;
  while (input >> token) {
    bytes.push_back(static_cast<std::uint8_t>(std::stoul(token, nullptr, 16)));
  }
  return bytes;
}

std::vector<std::uint8_t> decode_v2_wire(const std::vector<std::uint8_t>& wire,
                                         bool has_leading_zero = false) {
  const std::size_t begin = has_leading_zero ? 1U : 0U;
  CHECK(wire.size() > begin && wire.back() == 0);
  std::vector<std::uint8_t> decoded;
  std::string error;
  CHECK(orbvi::usb::cobs_decode(wire.data() + begin,
                                wire.size() - begin - 1U, decoded,
                                orbvi::usb::kMaxV2DecodedRecordSize, error));
  return decoded;
}

std::vector<std::uint8_t> encode_decoded_v2(
    const std::vector<std::uint8_t>& decoded) {
  auto wire = orbvi::usb::cobs_encode(decoded.data(), decoded.size());
  wire.push_back(0);
  return wire;
}

void test_split_and_coalesced_messages() {
  std::vector<Message> messages;
  orbvi::usb::StreamParser parser(
      [&](Message&& message) { messages.push_back(std::move(message)); });
  std::vector<std::uint8_t> imu(orbvi::usb::kImuPayloadV1Size, 0);
  orbvi::usb::store_le32(imu.data(), 1);
  std::vector<std::uint8_t> vio(72, 0);
  orbvi::usb::store_le32(vio.data(), 1);
  const auto first = make_message(MessageType::imu, 7, 1234, imu);
  const auto second = make_message(MessageType::vio, 8, 5678, vio);
  std::vector<std::uint8_t> stream = first;
  stream.insert(stream.end(), second.begin(), second.end());
  parser.feed(stream.data(), 3);
  parser.feed(stream.data() + 3, 19);
  parser.feed(stream.data() + 22, stream.size() - 22);
  CHECK(messages.size() == 2);
  CHECK(messages[0].header.type == MessageType::imu);
  CHECK(messages[0].header.sequence == 7);
  CHECK(messages[0].header.timestamp_ns == 1234);
  CHECK(messages[0].payload == imu);
  CHECK(messages[0].host_receive_steady_ns != 0);
  CHECK(messages[1].header.type == MessageType::vio);
  CHECK(messages[1].header.sequence == 8);
  CHECK(messages[1].payload == vio);
}

void test_resynchronization() {
  std::vector<Message> messages;
  orbvi::usb::StreamParser parser(
      [&](Message&& message) { messages.push_back(std::move(message)); });
  const std::array<std::uint8_t, 6> garbage{{9, 8, 'X', '5', 7, 6}};
  parser.feed(garbage.data(), garbage.size());
  std::vector<std::uint8_t> payload(orbvi::usb::kImuPayloadV1Size, 0);
  orbvi::usb::store_le32(payload.data(), 1);
  payload.back() = 42;
  const auto good = make_message(MessageType::imu, 1, 1, payload);
  parser.feed(good.data(), good.size());
  CHECK(messages.size() == 1);
  CHECK(messages[0].payload.back() == 42);
  CHECK(parser.discarded_bytes() >= garbage.size());
}

void test_bad_header_then_good() {
  std::vector<Message> messages;
  orbvi::usb::StreamParser parser(
      [&](Message&& message) { messages.push_back(std::move(message)); });
  auto bad = orbvi::usb::encode_header(MessageType::imu, 4, 1, 2);
  bad[4] = 99;
  parser.feed(bad.data(), bad.size());
  std::vector<std::uint8_t> payload(72, 0);
  orbvi::usb::store_le32(payload.data(), 1);
  const auto good = make_message(MessageType::vio, 2, 3, payload);
  parser.feed(good.data(), good.size());
  CHECK(messages.size() == 1);
  CHECK(parser.malformed_headers() >= 1);
}

void test_image_descriptor() {
  std::vector<std::uint8_t> payload(orbvi::usb::kImageDescriptorV1Size + 8, 0);
  orbvi::usb::store_le32(payload.data() + 0, 1);
  orbvi::usb::store_le32(payload.data() + 4, 2);
  orbvi::usb::store_le32(payload.data() + 8, 77);
  orbvi::usb::store_le32(payload.data() + 12, 19);
  orbvi::usb::store_le32(payload.data() + 16, 4);
  orbvi::usb::store_le32(payload.data() + 20, 1);
  orbvi::usb::store_le32(payload.data() + 24, 8);
  orbvi::usb::store_le32(payload.data() + 28,
                         static_cast<std::uint32_t>(orbvi::usb::PixelFormat::raw10_le16));
  orbvi::usb::store_le32(payload.data() + 32, 8);
  orbvi::usb::store_le32(payload.data() + 36,
                         orbvi::usb::kImageRequiredFlags);
  orbvi::usb::store_le64(payload.data() + 40, 987654321);
  for (std::size_t i = orbvi::usb::kImageDescriptorV1Size; i < payload.size(); ++i) {
    payload[i] = static_cast<std::uint8_t>(i);
  }
  orbvi::usb::store_le32(
      payload.data() + 48,
      orbvi::usb::crc32_iso_hdlc(payload.data() + orbvi::usb::kImageDescriptorV1Size, 8));
  orbvi::usb::store_le32(
      payload.data() + 56,
      static_cast<std::uint32_t>(orbvi::usb::ColorFilter::mono));
  orbvi::usb::store_le32(
      payload.data() + 60,
      static_cast<std::uint32_t>(orbvi::usb::ImageOrientation::native));
  orbvi::usb::store_le32(
      payload.data() + 52,
      orbvi::usb::crc32_iso_hdlc(payload.data(),
                                 orbvi::usb::kImageDescriptorV1Size));
  orbvi::usb::ImageDescriptor image;
  std::string error;
  CHECK(orbvi::usb::decode_image_descriptor(payload.data(), payload.size(), image, error));
  CHECK(image.camera_id == 2);
  CHECK(image.frame_id == 77);
  CHECK(image.sync_group_id == 19);
  CHECK(image.data_size == 8);
  CHECK(image.system_timestamp_ns == 987654321);
  CHECK(image.color_filter == orbvi::usb::ColorFilter::mono);
  orbvi::usb::store_le32(
      payload.data() + 28,
      static_cast<std::uint32_t>(orbvi::usb::PixelFormat::raw10_le16_msb));
  orbvi::usb::store_le32(payload.data() + 52, 0);
  orbvi::usb::store_le32(
      payload.data() + 52,
      orbvi::usb::crc32_iso_hdlc(payload.data(),
                                 orbvi::usb::kImageDescriptorV1Size));
  CHECK(orbvi::usb::decode_image_descriptor(payload.data(), payload.size(), image,
                                             error));
  CHECK(image.pixel_format == orbvi::usb::PixelFormat::raw10_le16_msb);
  CHECK(std::string(orbvi::usb::to_string(image.pixel_format)) ==
        "RAW10_LE16_MSB");
  payload[56] = 99;
  CHECK(!orbvi::usb::decode_image_descriptor(payload.data(), payload.size(), image, error));
}

void store_float(std::uint8_t* data, float value) {
  std::uint32_t bits = 0;
  static_assert(sizeof(bits) == sizeof(value));
  std::memcpy(&bits, &value, sizeof(bits));
  orbvi::usb::store_le32(data, bits);
}

void test_imu_versions() {
  std::vector<std::uint8_t> v1(orbvi::usb::kImuPayloadV1Size, 0);
  orbvi::usb::store_le32(v1.data(), 1);
  for (unsigned axis = 0; axis < 3; ++axis) {
    store_float(v1.data() + 8 + axis * 4, 1.0F + axis);
    store_float(v1.data() + 20 + axis * 4, 4.0F + axis);
  }
  store_float(v1.data() + 32, 25.0F);
  orbvi::usb::ImuSample sample;
  std::string error;
  CHECK(orbvi::usb::decode_imu_payload(v1.data(), v1.size(), sample, error));
  CHECK(sample.payload_version == 1);
  CHECK(sample.time_sync.version == 0);
  CHECK(sample.accel_mps2[2] == 3.0F);
  CHECK(sample.temperature_c == 25.0F);

  std::vector<std::uint8_t> v2(orbvi::usb::kImuPayloadV2Size, 0);
  std::copy(v1.begin(), v1.end(), v2.begin());
  orbvi::usb::store_le32(v2.data(), 2);
  orbvi::usb::store_le32(v2.data() + 4,
                         orbvi::usb::kImuStatusFsyncValid |
                             orbvi::usb::kImuStatusPairValidated);
  orbvi::usb::store_le64(v2.data() + 40, 1234);
  orbvi::usb::store_le64(v2.data() + 48, 1001);
  orbvi::usb::store_le64(v2.data() + 56, 1002);
  orbvi::usb::store_le64(v2.data() + 64, 990);
  orbvi::usb::store_le64(v2.data() + 72, 123456);
  orbvi::usb::store_le32(v2.data() + 80, 77);
  orbvi::usb::store_le32(v2.data() + 84, 9);
  v2[88] = 3;
  v2[90] = 1;
  orbvi::usb::store_le32(v2.data() + 92,
                         orbvi::usb::crc32_iso_hdlc(v2.data(), 92));
  CHECK(orbvi::usb::decode_imu_payload(v2.data(), v2.size(), sample, error));
  CHECK(sample.payload_version == 2);
  CHECK(sample.time_sync.version == 0);
  CHECK(sample.sample_sequence == 1234);
  CHECK(sample.accel_timestamp_ns == 1001);
  CHECK(sample.gyro_timestamp_ns == 1002);
  CHECK(sample.fsync_sequence == 77);
  CHECK(sample.fsync_event == 1);
  CHECK(sample.crc_valid);
  v2[8] ^= 1;
  CHECK(!orbvi::usb::decode_imu_payload(v2.data(), v2.size(), sample, error));
}

void test_crc_and_type_length_validation() {
  constexpr std::array<std::uint8_t, 9> check_bytes{
      {'1', '2', '3', '4', '5', '6', '7', '8', '9'}};
  CHECK(orbvi::usb::crc32_iso_hdlc(check_bytes.data(), check_bytes.size()) ==
        0xcbf43926U);

  std::string error;
  CHECK(orbvi::usb::validate_payload_size(
      MessageType::imu, orbvi::usb::kImuPayloadV1Size, error));
  CHECK(!orbvi::usb::validate_payload_size(MessageType::imu, 1024, error));
  CHECK(!orbvi::usb::validate_payload_size(
      static_cast<MessageType>(0x55), 16, error));

  auto oversized = orbvi::usb::encode_header(
      MessageType::mjpeg, orbvi::usb::kMaxPayloadSize + 1U, 1, 1);
  orbvi::usb::MessageHeader header;
  error.clear();
  CHECK(!orbvi::usb::decode_header(oversized.data(), oversized.size(), header,
                                   error));
  CHECK(!error.empty());
}

void test_cobs_vectors_and_v2_deterministic_vectors() {
  const std::vector<std::uint8_t> empty;
  CHECK(orbvi::usb::cobs_encode(empty.data(), empty.size()) ==
        parse_hex("01"));
  const auto one_zero = parse_hex("00");
  CHECK(orbvi::usb::cobs_encode(one_zero.data(), one_zero.size()) ==
        parse_hex("01 01"));
  const auto mixed = parse_hex("11 22 00 33");
  CHECK(orbvi::usb::cobs_encode(mixed.data(), mixed.size()) ==
        parse_hex("03 11 22 02 33"));
  std::vector<std::uint8_t> decoded;
  std::string error;
  const auto mixed_encoded = parse_hex("03 11 22 02 33");
  CHECK(orbvi::usb::cobs_decode(mixed_encoded.data(), mixed_encoded.size(),
                                decoded, 4, error));
  CHECK(decoded == mixed);
  for (std::size_t size = 0; size <= 1024; ++size) {
    std::vector<std::uint8_t> source(size);
    for (std::size_t index = 0; index < size; ++index) {
      source[index] = static_cast<std::uint8_t>((index * 37U + size) & 0xffU);
    }
    const auto encoded =
        orbvi::usb::cobs_encode(source.data(), source.size());
    CHECK(encoded.size() <= orbvi::usb::cobs_max_encoded_size(source.size()));
    CHECK(std::find(encoded.begin(), encoded.end(), std::uint8_t{0}) ==
          encoded.end());
    CHECK(orbvi::usb::cobs_decode(encoded.data(), encoded.size(), decoded,
                                  source.size(), error));
    CHECK(decoded == source);
    if (!source.empty()) {
      CHECK(!orbvi::usb::cobs_decode(encoded.data(), encoded.size(), decoded,
                                     source.size() - 1U, error));
    }
  }

  const auto session_id = make_session_id();
  const auto session_payload = make_session_payload();
  const auto session_wire = orbvi::usb::encode_v2_record(
      MessageType::session, orbvi::usb::kV2FlagSessionInitial, 0,
      0x0102030405060708ULL, session_id, session_payload, true);
  const auto expected_session_wire = parse_hex(
      "00 06 58 35 55 53 02 04 01 38 40 01 01 05 5b 49 "
      "dd 07 01 01 01 01 01 01 01 09 08 07 06 05 04 03 "
      "02 01 14 01 02 03 04 05 06 07 08 09 0a 0b 0c 0d "
      "0e 0f c6 4f 76 07 01 01 01 02 01 01 01 02 1b 01 "
      "01 02 07 01 01 01 01 01 01 1c 10 11 12 13 14 15 "
      "16 17 18 19 1a 1b 1c 1d 1e 1f 08 07 06 05 04 03 "
      "02 01 2d 31 01 01 01 01 01 02 0f 01 01 01 01 01 "
      "03 04 01 01 01 02 02 01 01 01 00");
  CHECK(session_wire == expected_session_wire);
  const auto decoded_session = decode_v2_wire(session_wire, true);
  CHECK(orbvi::usb::load_le32(decoded_session.data() + 12) == 0x07dd495bU);
  CHECK(orbvi::usb::load_le32(decoded_session.data() + 48) == 0x07764fc6U);

  const auto imu_payload = make_imu_v1_payload();
  const auto imu_wire = orbvi::usb::encode_v2_record(
      MessageType::imu, 0, 1, 123456789, session_id, imu_payload);
  const auto expected_imu_wire = parse_hex(
      "07 58 35 55 53 02 03 03 38 24 01 01 06 e3 15 1b "
      "74 01 01 01 01 01 01 01 05 15 cd 5b 07 01 01 01 "
      "01 14 01 02 03 04 05 06 07 08 09 0a 0b 0c 0d 0e "
      "0f ad ed 9c b6 01 01 01 02 01 01 01 01 01 01 01 "
      "01 01 03 80 3f 01 01 02 40 01 03 40 40 01 03 80 "
      "40 01 03 a0 40 01 03 c0 40 01 03 c8 41 00");
  CHECK(imu_wire == expected_imu_wire);
}

void test_v2_every_split_and_bytewise() {
  const auto session_id = make_session_id();
  const auto session_wire = orbvi::usb::encode_v2_record(
      MessageType::session, orbvi::usb::kV2FlagSessionInitial, 0,
      0x0102030405060708ULL, session_id, make_session_payload(), true);
  const auto imu_payload = make_imu_v1_payload();
  const auto imu_wire = orbvi::usb::encode_v2_record(
      MessageType::imu, 0, 1, 123456789, session_id, imu_payload);
  std::vector<std::uint8_t> stream = session_wire;
  stream.insert(stream.end(), imu_wire.begin(), imu_wire.end());

  for (std::size_t split = 0; split <= stream.size(); ++split) {
    std::vector<Message> messages;
    orbvi::usb::StreamParser parser(
        [&](Message&& message) { messages.push_back(std::move(message)); },
        orbvi::usb::ProtocolMode::v2);
    parser.feed(stream.data(), split);
    parser.feed(stream.data() + split, stream.size() - split);
    CHECK(messages.size() == 1);
    CHECK(messages[0].header.version == 2);
    CHECK(messages[0].header.sequence == 1);
    CHECK(messages[0].header.session_id == session_id);
    CHECK(messages[0].payload == imu_payload);
  }

  std::vector<Message> messages;
  std::vector<orbvi::usb::SessionEvent> sessions;
  orbvi::usb::StreamParser parser(
      [&](Message&& message) { messages.push_back(std::move(message)); },
      orbvi::usb::ProtocolMode::v2,
      [&](const orbvi::usb::SessionEvent& event) { sessions.push_back(event); });
  for (const auto byte : stream) parser.feed(&byte, 1);
  CHECK(messages.size() == 1);
  CHECK(sessions.size() == 1);
  CHECK(sessions[0].initial);
  CHECK(sessions[0].changed);
  CHECK(!sessions[0].late_attach);
  CHECK(parser.buffered_bytes() == 0);
}

void test_v2_restart_at_every_partial_cut() {
  const auto old_id = make_session_id(1);
  const auto new_id = make_session_id(0x80);
  const auto payload = make_imu_v1_payload();
  const auto old_session = orbvi::usb::encode_v2_record(
      MessageType::session, orbvi::usb::kV2FlagSessionInitial, 0, 100,
      old_id, make_session_payload(), true);
  const auto old_record = orbvi::usb::encode_v2_record(
      MessageType::imu, 0, 1, 101, old_id, payload);
  CHECK(old_record.back() == 0);
  const auto new_session = orbvi::usb::encode_v2_record(
      MessageType::session, orbvi::usb::kV2FlagSessionInitial, 0, 200,
      new_id, make_session_payload(), true);
  const auto new_record = orbvi::usb::encode_v2_record(
      MessageType::imu, 0, 1, 201, new_id, payload);

  // Exclude the complete COBS body: if all bytes were sent, the next producer's
  // leading zero legitimately completes that old record.
  for (std::size_t cut = 0; cut + 1U < old_record.size(); ++cut) {
    std::vector<Message> messages;
    orbvi::usb::StreamParser parser(
        [&](Message&& message) { messages.push_back(std::move(message)); },
        orbvi::usb::ProtocolMode::v2);
    parser.feed(old_session.data(), old_session.size());
    parser.feed(old_record.data(), cut);
    parser.feed(new_session.data(), new_session.size());
    parser.feed(new_record.data(), new_record.size());
    CHECK(messages.size() == 1);
    CHECK(messages[0].header.session_id == new_id);
    CHECK(messages[0].header.timestamp_ns == 201);
    CHECK(parser.session_changes() == 2);
  }
}

void test_v2_crc_damage_and_delimiter_recovery() {
  const auto session_id = make_session_id();
  const auto session_wire = orbvi::usb::encode_v2_record(
      MessageType::session, orbvi::usb::kV2FlagSessionInitial, 0, 100,
      session_id, make_session_payload(), true);
  const auto payload = make_imu_v1_payload();

  std::vector<Message> messages;
  orbvi::usb::StreamParser parser(
      [&](Message&& message) { messages.push_back(std::move(message)); },
      orbvi::usb::ProtocolMode::v2);
  parser.feed(session_wire.data(), session_wire.size());

  auto header_bad = decode_v2_wire(orbvi::usb::encode_v2_record(
      MessageType::imu, 0, 1, 101, session_id, payload));
  header_bad[24] ^= 1U;
  auto header_bad_wire = encode_decoded_v2(header_bad);
  parser.feed(header_bad_wire.data(), header_bad_wire.size());
  auto good2 = orbvi::usb::encode_v2_record(
      MessageType::imu, 0, 2, 102, session_id, payload);
  parser.feed(good2.data(), good2.size());
  CHECK(messages.size() == 1);
  CHECK(messages[0].header.sequence == 2);
  CHECK(parser.checksum_errors() == 1);
  CHECK(parser.sequence_gaps() == 1);

  auto payload_bad = decode_v2_wire(orbvi::usb::encode_v2_record(
      MessageType::imu, 0, 3, 103, session_id, payload));
  payload_bad[orbvi::usb::kWireHeaderV2Size + 8] ^= 1U;
  auto payload_bad_wire = encode_decoded_v2(payload_bad);
  parser.feed(payload_bad_wire.data(), payload_bad_wire.size());
  auto good4 = orbvi::usb::encode_v2_record(
      MessageType::imu, 0, 4, 104, session_id, payload);
  parser.feed(good4.data(), good4.size());
  CHECK(messages.size() == 2);
  CHECK(messages.back().header.sequence == 4);
  CHECK(parser.checksum_errors() == 2);
  CHECK(parser.sequence_gaps() == 2);

  // Removing a delimiter concatenates two COBS frames. Both are dropped; the
  // following intact frame is the recovery point.
  std::vector<Message> deleted_messages;
  orbvi::usb::StreamParser deleted(
      [&](Message&& message) { deleted_messages.push_back(std::move(message)); },
      orbvi::usb::ProtocolMode::v2);
  deleted.feed(session_wire.data(), session_wire.size());
  auto first = orbvi::usb::encode_v2_record(
      MessageType::imu, 0, 1, 201, session_id, payload);
  auto second = orbvi::usb::encode_v2_record(
      MessageType::imu, 0, 2, 202, session_id, payload);
  first.pop_back();
  first.insert(first.end(), second.begin(), second.end());
  deleted.feed(first.data(), first.size());
  auto third = orbvi::usb::encode_v2_record(
      MessageType::imu, 0, 3, 203, session_id, payload);
  deleted.feed(third.data(), third.size());
  CHECK(deleted_messages.size() == 1);
  CHECK(deleted_messages[0].header.sequence == 3);

  // Inserting a delimiter splits one record; both fragments are dropped.
  std::vector<Message> inserted_messages;
  orbvi::usb::StreamParser inserted(
      [&](Message&& message) { inserted_messages.push_back(std::move(message)); },
      orbvi::usb::ProtocolMode::v2);
  inserted.feed(session_wire.data(), session_wire.size());
  auto split = orbvi::usb::encode_v2_record(
      MessageType::imu, 0, 1, 301, session_id, payload);
  split.insert(split.begin() + static_cast<std::ptrdiff_t>(split.size() / 2U), 0);
  inserted.feed(split.data(), split.size());
  auto after_split = orbvi::usb::encode_v2_record(
      MessageType::imu, 0, 2, 302, session_id, payload);
  inserted.feed(after_split.data(), after_split.size());
  CHECK(inserted_messages.size() == 1);
  CHECK(inserted_messages[0].header.sequence == 2);
}

void test_v2_session_gating_and_periodic_sync() {
  const auto first_id = make_session_id();
  const auto second_id = make_session_id(0x40);
  const auto payload = make_imu_v1_payload();
  std::vector<Message> messages;
  std::vector<orbvi::usb::SessionEvent> sessions;
  orbvi::usb::StreamParser parser(
      [&](Message&& message) { messages.push_back(std::move(message)); },
      orbvi::usb::ProtocolMode::v2,
      [&](const orbvi::usb::SessionEvent& event) { sessions.push_back(event); });

  auto before = orbvi::usb::encode_v2_record(
      MessageType::imu, 0, 1, 1, first_id, payload);
  parser.feed(before.data(), before.size());
  CHECK(messages.empty());
  CHECK(parser.inactive_session_records() == 1);

  auto initial = orbvi::usb::encode_v2_record(
      MessageType::session, orbvi::usb::kV2FlagSessionInitial, 0, 2,
      first_id, make_session_payload(), true);
  parser.feed(initial.data(), initial.size());
  auto wrong = orbvi::usb::encode_v2_record(
      MessageType::imu, 0, 1, 3, second_id, payload);
  parser.feed(wrong.data(), wrong.size());
  auto reset_without_session = orbvi::usb::encode_v2_record(
      MessageType::imu, 0, 0, 4, first_id, payload);
  parser.feed(reset_without_session.data(), reset_without_session.size());
  auto valid = orbvi::usb::encode_v2_record(
      MessageType::imu, 0, 1, 5, first_id, payload);
  parser.feed(valid.data(), valid.size());
  CHECK(messages.size() == 1);
  CHECK(parser.inactive_session_records() == 2);
  CHECK(parser.sequence_errors() == 1);

  parser.reset();
  auto periodic = orbvi::usb::encode_v2_record(
      MessageType::session, 0, 10, 10, first_id, make_session_payload());
  parser.feed(periodic.data(), periodic.size());
  auto after_periodic = orbvi::usb::encode_v2_record(
      MessageType::imu, 0, 11, 11, first_id, payload);
  parser.feed(after_periodic.data(), after_periodic.size());
  CHECK(messages.size() == 2);
  CHECK(sessions.back().late_attach);

  auto periodic_same = orbvi::usb::encode_v2_record(
      MessageType::session, 0, 12, 12, first_id, make_session_payload());
  parser.feed(periodic_same.data(), periodic_same.size());
  CHECK(!sessions.back().changed);
  auto periodic_new = orbvi::usb::encode_v2_record(
      MessageType::session, 0, 20, 20, second_id, make_session_payload());
  parser.feed(periodic_new.data(), periodic_new.size());
  auto new_data = orbvi::usb::encode_v2_record(
      MessageType::imu, 0, 21, 21, second_id, payload);
  parser.feed(new_data.data(), new_data.size());
  CHECK(messages.size() == 3);
  CHECK(messages.back().header.session_id == second_id);
  CHECK(parser.session_changes() == 3);

  // A correctly CRC-protected but all-zero ID is still structurally invalid.
  orbvi::usb::SessionId zero_id;
  auto zero_session = orbvi::usb::encode_v2_record(
      MessageType::session, orbvi::usb::kV2FlagSessionInitial, 0, 1,
      zero_id, make_session_payload(), true);
  std::vector<Message> zero_messages;
  orbvi::usb::StreamParser zero_parser(
      [&](Message&& message) { zero_messages.push_back(std::move(message)); },
      orbvi::usb::ProtocolMode::v2);
  zero_parser.feed(zero_session.data(), zero_session.size());
  CHECK(!zero_parser.has_active_session());
  CHECK(zero_parser.malformed_headers() == 1);
}

void test_v2_oversize_discard_until_delimiter() {
  std::vector<Message> messages;
  orbvi::usb::StreamParser parser(
      [&](Message&& message) { messages.push_back(std::move(message)); },
      orbvi::usb::ProtocolMode::v2);
  const std::vector<std::uint8_t> chunk(1024U * 1024U, 0x7e);
  std::size_t remaining = orbvi::usb::kMaxV2EncodedRecordSize + 1U;
  while (remaining != 0) {
    const std::size_t amount = std::min(remaining, chunk.size());
    parser.feed(chunk.data(), amount);
    remaining -= amount;
  }
  CHECK(parser.buffered_bytes() == 0);
  const std::uint8_t delimiter = 0;
  parser.feed(&delimiter, 1);
  const auto session_id = make_session_id();
  auto session = orbvi::usb::encode_v2_record(
      MessageType::session, orbvi::usb::kV2FlagSessionInitial, 0, 1,
      session_id, make_session_payload(), true);
  parser.feed(session.data(), session.size());
  CHECK(parser.has_active_session());
  CHECK(parser.malformed_headers() >= 1);

  parser.clear_statistics();
  CHECK(parser.has_active_session());
  CHECK(parser.malformed_headers() == 0);
  CHECK(parser.discarded_bytes() == 0);
  CHECK(parser.checksum_errors() == 0);
  CHECK(parser.session_changes() == 0);
  CHECK(parser.inactive_session_records() == 0);
  CHECK(parser.sequence_errors() == 0);
  CHECK(parser.sequence_gaps() == 0);
}

}  // namespace

int main() {
  test_split_and_coalesced_messages();
  test_resynchronization();
  test_bad_header_then_good();
  test_image_descriptor();
  test_imu_versions();
  test_crc_and_type_length_validation();
  test_cobs_vectors_and_v2_deterministic_vectors();
  test_v2_every_split_and_bytewise();
  test_v2_restart_at_every_partial_cut();
  test_v2_crc_damage_and_delimiter_recovery();
  test_v2_session_gating_and_periodic_sync();
  test_v2_oversize_discard_until_delimiter();
  std::cout << "stream parser tests passed\n";
  return 0;
}
