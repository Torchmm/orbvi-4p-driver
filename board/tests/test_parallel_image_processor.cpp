#include "orbvi_usb/board/parallel_image_processor.hpp"

#include "orbvi_usb/board/wire_encoder.hpp"
#include "orbvi_usb/raw10.hpp"
#include "orbvi_usb/stream_parser.hpp"

#include <array>
#include <algorithm>
#include <iostream>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace board = orbvi::usb::board;
namespace usb = orbvi::usb;

namespace {

void check(bool value, const char* expression, int line) {
  if (!value) {
    throw std::runtime_error("check failed at line " + std::to_string(line) +
                             ": " + expression);
  }
}
#define CHECK(expression) check(static_cast<bool>(expression), #expression, __LINE__)

board::SessionMetadata metadata() {
  board::SessionMetadata result;
  result.capabilities = board::kCapabilityImage |
                        board::kCapabilityFourCameraFsync |
                        board::kCapabilityPeriodicSession;
  result.generation = 5;
  for (std::size_t index = 0; index < result.boot_id.size(); ++index) {
    result.boot_id[index] = static_cast<std::uint8_t>(0x30U + index);
  }
  result.producer_start_monotonic_ns = 1000;
  result.group_tolerance_ns = 100;
  result.camera_mask = 0x0f;
  result.image_payload_version = 1;
  result.imu_payload_version = 0;
  return result;
}

board::OwnedRawFrame frame(std::uint32_t camera,
                           board::RawPixelFormat format) {
  board::OwnedRawFrame result;
  result.camera_id = camera;
  result.frame_id = 100U + camera;
  result.width = 4;
  result.height = 2;
  result.stride = 10;  // exercise removal of zero container padding
  result.pixel_format = format;
  result.color_filter = board::RawColorFilter::rggb;
  result.sensor_timestamp_ns = 10000U + camera;
  result.system_timestamp_ns = 11000U + camera;
  result.pixels.assign(static_cast<std::size_t>(result.stride) * result.height,
                       0);
  for (std::uint32_t y = 0; y < result.height; ++y) {
    for (std::uint32_t x = 0; x < result.width; ++x) {
      const std::uint16_t sample = static_cast<std::uint16_t>(
          camera * 100U + y * result.width + x);
      const std::uint16_t word =
          format == board::RawPixelFormat::raw10_le16_msb
              ? static_cast<std::uint16_t>(sample << 6U)
              : sample;
      const std::size_t offset = static_cast<std::size_t>(y) * result.stride +
                                 static_cast<std::size_t>(x) * 2U;
      result.pixels[offset] = static_cast<std::uint8_t>(word);
      result.pixels[offset + 1U] = static_cast<std::uint8_t>(word >> 8U);
    }
  }
  if (format == board::RawPixelFormat::raw10_le16_lsb) {
    const std::uint16_t carrier =
        static_cast<std::uint16_t>(result.frame_id);
    result.pixels[0] = static_cast<std::uint8_t>(carrier);
    result.pixels[1] = static_cast<std::uint8_t>(carrier >> 8U);
  }
  return result;
}

board::RawFrameGroup group() {
  board::RawFrameGroup result;
  result.group_id = 77;
  result.camera_mask = 0x0f;
  result.max_skew_ns = 12;
  result.frames[0] = frame(0, board::RawPixelFormat::raw10_le16_lsb);
  result.frames[1] = frame(1, board::RawPixelFormat::raw10_le16_lsb);
  result.frames[2] = frame(2, board::RawPixelFormat::raw10_le16_lsb);
  result.frames[3] = frame(3, board::RawPixelFormat::raw10_le16_lsb);
  return result;
}

void test_parallel_prepare_commit_and_order() {
  std::array<std::uint8_t, 16> session_id{};
  for (std::size_t index = 0; index < session_id.size(); ++index) {
    session_id[index] = static_cast<std::uint8_t>(index + 1U);
  }
  board::WireEncoder encoder(session_id, metadata());
  std::vector<std::uint8_t> wire = encoder.initial_session();
  CHECK(encoder.next_sequence() == 1);

  board::ParallelImageGroupProcessor processor(4);
  CHECK(processor.worker_count() == 4);
  board::PreparedImageGroup prepared;
  std::string error;
  const auto input = group();
  CHECK(processor.prepare(encoder, input, encoder.next_sequence(), true,
                          prepared, error));
  CHECK(encoder.next_sequence() == 1);  // preparation is non-mutating
  CHECK(prepared.group_id == input.group_id);
  CHECK(prepared.camera_mask == input.camera_mask);
  CHECK(prepared.first_sequence == 1);
  CHECK(prepared.frame_count == 4);
  CHECK(prepared.input_bytes == 80);
  CHECK(prepared.packed_bytes == 40);
  CHECK(prepared.wire_bytes > prepared.packed_bytes);
  CHECK(prepared.wall_nanoseconds > 0);
  CHECK(prepared.worker_nanoseconds > 0);
  CHECK(prepared.x5_frame_id_carriers_verified == 4);
  CHECK(prepared.x5_frame_id_carriers_normalized == 0);
  CHECK(prepared.x5_frame_id_carrier_mismatches == 0);
  for (const auto& record : prepared.records) {
    CHECK(!record.empty() && record.back() == 0);
    wire.insert(wire.end(), record.begin(), record.end());
  }
  encoder.commit_image_sequences(prepared.first_sequence,
                                 prepared.frame_count);
  CHECK(encoder.next_sequence() == 5);

  std::vector<usb::Message> messages;
  usb::StreamParser parser(
      [&](usb::Message&& message) { messages.push_back(std::move(message)); },
      usb::ProtocolMode::v2);
  parser.feed(wire.data(), wire.size());
  CHECK(messages.size() == 4);
  for (std::size_t camera = 0; camera < messages.size(); ++camera) {
    CHECK(messages[camera].header.sequence == camera + 1U);
    usb::ImageDescriptor descriptor;
    CHECK(usb::decode_image_descriptor(
        messages[camera].payload.data(), messages[camera].payload.size(),
        descriptor, error));
    CHECK(descriptor.camera_id == camera);
    CHECK(descriptor.sync_group_id == input.group_id);
    CHECK(descriptor.pixel_format == usb::PixelFormat::raw10_mipi_packed);
    CHECK(descriptor.stride == 5);
    CHECK(descriptor.data_size == 10);
    const usb::Raw10ImageView view{
        messages[camera].payload.data() + usb::kImageDescriptorV1Size,
        descriptor.data_size,
        descriptor.width,
        descriptor.height,
        descriptor.stride,
        descriptor.pixel_format,
        descriptor.color_filter,
        descriptor.orientation};
    std::vector<std::uint16_t> samples;
    CHECK(usb::decode_raw10_samples(view, samples, error));
    CHECK(samples.size() == 8);
    for (std::size_t pixel = 0; pixel < samples.size(); ++pixel) {
      const std::uint16_t expected =
          pixel == 0 ? static_cast<std::uint16_t>(100U + camera)
                     : static_cast<std::uint16_t>(camera * 100U + pixel);
      CHECK(samples[pixel] == expected);
    }
  }
  CHECK(parser.malformed_headers() == 0);
  CHECK(parser.checksum_errors() == 0);

  bool stale_rejected = false;
  try {
    encoder.commit_image_sequences(1, 4);
  } catch (const std::logic_error&) {
    stale_rejected = true;
  }
  CHECK(stale_rejected);
}

void test_failure_is_transactional_and_container_mode_remains_available() {
  std::array<std::uint8_t, 16> session_id{};
  session_id[0] = 1;
  board::WireEncoder encoder(session_id, metadata());
  static_cast<void>(encoder.initial_session());
  board::ParallelImageGroupProcessor processor(2);
  std::string error;

  auto invalid = group();
  invalid.frames[2].pixel_format = board::RawPixelFormat::unknown;
  board::PreparedImageGroup sentinel;
  sentinel.group_id = 999;
  sentinel.records[0] = {0xaa};
  CHECK(!processor.prepare(encoder, invalid, encoder.next_sequence(), true,
                           sentinel, error));
  CHECK(error.find("camera2") != std::string::npos);
  CHECK(encoder.next_sequence() == 1);
  CHECK(sentinel.group_id == 999);
  CHECK(sentinel.records[0] == std::vector<std::uint8_t>{0xaa});
  CHECK(sentinel.x5_frame_id_carriers_verified == 3);
  CHECK(sentinel.x5_frame_id_carriers_normalized == 0);
  CHECK(sentinel.x5_frame_id_carrier_mismatches == 0);

  auto mismatch = group();
  mismatch.frames[2].pixels[0] ^= 1U;
  CHECK(!processor.prepare(encoder, mismatch, encoder.next_sequence(), true,
                           sentinel, error));
  CHECK(error.find("camera2: X5 frame-ID carrier mismatch") !=
        std::string::npos);
  CHECK(sentinel.group_id == 999);
  CHECK(sentinel.records[0] == std::vector<std::uint8_t>{0xaa});
  CHECK(sentinel.x5_frame_id_carriers_verified == 3);
  CHECK(sentinel.x5_frame_id_carriers_normalized == 0);
  CHECK(sentinel.x5_frame_id_carrier_mismatches == 1);

  auto one_camera = group();
  one_camera.camera_mask = 0x01;
  auto one_camera_metadata = metadata();
  one_camera_metadata.capabilities = board::kCapabilityImage;
  one_camera_metadata.camera_mask = 0x01;
  one_camera_metadata.group_tolerance_ns = 0;
  board::WireEncoder container_encoder(session_id, one_camera_metadata);
  static_cast<void>(container_encoder.initial_session());
  board::PreparedImageGroup container;
  CHECK(processor.prepare(container_encoder, one_camera,
                          container_encoder.next_sequence(), false, container,
                          error));
  CHECK(container.frame_count == 1);
  CHECK(container.input_bytes == 20);
  CHECK(container.packed_bytes == 20);
  CHECK(container.records[0].size() > container.packed_bytes);
  CHECK(container.x5_frame_id_carriers_verified == 0);
  CHECK(container.x5_frame_id_carriers_normalized == 0);
  CHECK(container.x5_frame_id_carrier_mismatches == 0);
}

void test_nv12_metadata_and_raw_packing_bypass() {
  auto session = metadata();
  session.image_payload_version = 2;
  session.capabilities |= board::kCapabilityTimeMetadata;
  std::array<std::uint8_t,16> session_id{};
  session_id[0] = 0x55;
  board::WireEncoder encoder(session_id, session);
  auto wire = encoder.initial_session();
  auto input = group();
  input.time_sync.state = usb::TimeSyncState::pps_locked_simulated;
  input.time_sync.source = usb::TimeSource::mcu;
  input.time_sync.clock_domain = usb::TimestampClockDomain::board_monotonic;
  input.time_sync.flags = usb::kTimeSensorMappingValid;
  input.time_sync.sync_generation = 17;
  input.time_sync.session_id[0] = 0xaa; // Capture session is rebound for transport.
  for (unsigned camera = 0; camera < 4; ++camera) {
    auto& f = input.frames[camera];
    f.pixel_format = board::RawPixelFormat::nv12;
    f.color_filter = board::RawColorFilter::unknown;
    f.stride = 6;
    f.pixels.assign(18, static_cast<std::uint8_t>(camera + 10U));
    f.exposure_duration_us = 300U + camera;
    f.exposure_duration_valid = true;
    input.camera_synchronized_timestamp_ns[camera] = 50000U + camera;
  }
  board::ParallelImageGroupProcessor processor(4);
  board::PreparedImageGroup prepared;
  std::string error;
  CHECK(processor.prepare(encoder, input, encoder.next_sequence(), true, prepared, error));
  CHECK(prepared.x5_frame_id_carriers_verified == 0);
  CHECK(prepared.input_bytes == 72 && prepared.packed_bytes == 72);
  for (const auto& record : prepared.records) wire.insert(wire.end(), record.begin(), record.end());
  unsigned camera = 0;
  usb::StreamParser parser([&](usb::Message&& message) {
    usb::ImageDescriptor d;
    CHECK(usb::decode_image_descriptor(message.payload.data(), message.payload.size(), d, error));
    CHECK(d.camera_id == camera && d.pixel_format == usb::PixelFormat::nv12);
    CHECK(d.time_sync.session_id == session_id);
    CHECK(d.time_sync.raw_timestamp_ns == input.frames[camera].sensor_timestamp_ns);
    CHECK(d.time_sync.synchronized_timestamp_ns == input.camera_synchronized_timestamp_ns[camera]);
    CHECK(d.time_sync.flags == input.time_sync.flags && d.time_sync.sync_generation == 17);
    CHECK(d.exposure_duration_valid && d.exposure_duration_us == 300U + camera);
    CHECK(std::equal(input.frames[camera].pixels.begin(), input.frames[camera].pixels.end(),
        message.payload.begin() + usb::image_descriptor_size(d.payload_version)));
    ++camera;
  }, usb::ProtocolMode::v2);
  parser.feed(wire.data(), wire.size());
  CHECK(camera == 4);
}

void test_worker_count_is_bounded_by_camera_count() {
  bool zero_rejected = false;
  try {
    board::ParallelImageGroupProcessor invalid(0);
  } catch (const std::invalid_argument&) {
    zero_rejected = true;
  }
  CHECK(zero_rejected);

  bool excess_rejected = false;
  try {
    board::ParallelImageGroupProcessor invalid(5);
  } catch (const std::invalid_argument&) {
    excess_rejected = true;
  }
  CHECK(excess_rejected);
}

}  // namespace

int main() {
  try {
  test_parallel_prepare_commit_and_order();
  test_failure_is_transactional_and_container_mode_remains_available();
  test_worker_count_is_bounded_by_camera_count();
  test_nv12_metadata_and_raw_packing_bypass();
  return 0;
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << std::endl;
    return 1;
  }
}
