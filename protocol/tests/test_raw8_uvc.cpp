#include "orbvi_usb/raw8_uvc.hpp"

#include <array>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace usb = orbvi::usb;

namespace {

void check(bool value, const char* expression, int line) {
  if (!value) {
    throw std::runtime_error("check failed at line " +
                             std::to_string(line) + ": " + expression);
  }
}
#define CHECK(expression) check(static_cast<bool>(expression), #expression, __LINE__)

void store_le16(std::uint8_t* data, std::uint16_t value) {
  data[0] = static_cast<std::uint8_t>(value);
  data[1] = static_cast<std::uint8_t>(value >> 8U);
}

struct OwnedSource {
  std::vector<std::uint8_t> bytes;
  usb::Raw8UvcSourceFrameView view;
};

OwnedSource source(unsigned camera, usb::Raw8UvcAlignment alignment) {
  OwnedSource result;
  result.view.width = usb::kRaw8NativeWidth;
  result.view.height = usb::kRaw8NativeHeight;
  result.view.stride = usb::kRaw8NativeWidth * 2U + 16U;
  result.view.size = static_cast<std::size_t>(result.view.stride) *
                     result.view.height;
  result.view.alignment = alignment;
  result.view.color_filter = usb::Raw8UvcColorFilter::rggb;
  result.view.camera_id = static_cast<std::uint16_t>(camera);
  result.view.frame_id = 0x12340000U + camera;
  result.view.sensor_timestamp_ns = 1000000U + camera;
  result.view.system_timestamp_ns = 2000000U + camera;
  result.bytes.assign(result.view.size, 0);
  for (std::uint32_t y = 0; y < result.view.height; ++y) {
    for (std::uint32_t x = 0; x < result.view.width; ++x) {
      const std::uint16_t sample = static_cast<std::uint16_t>(
          (camera * 113U + x * 3U + y * 5U) & 0x03ffU);
      const std::uint16_t word =
          alignment == usb::Raw8UvcAlignment::low_10_bits
              ? sample
              : static_cast<std::uint16_t>(sample << 6U);
      store_le16(result.bytes.data() + static_cast<std::size_t>(y) *
                                           result.view.stride + x * 2U,
                 word);
    }
  }
  // X5 VIN replaces the first sensor sample with uint16_t(frame_id).
  store_le16(result.bytes.data(),
             static_cast<std::uint16_t>(result.view.frame_id));
  result.view.data = result.bytes.data();
  return result;
}

std::uint8_t expected(unsigned camera, std::uint32_t output_x,
                      std::uint32_t output_y) {
  const std::uint32_t source_x = output_y;
  const std::uint32_t source_y = usb::kRaw8NativeHeight - 1U - output_x;
  if (source_x == 0 && source_y == 0) {
    return static_cast<std::uint8_t>(camera >> 2U);
  }
  return static_cast<std::uint8_t>(
      ((camera * 113U + source_x * 3U + source_y * 5U) & 0x03ffU) >> 2U);
}

}  // namespace

int main() {
  CHECK(usb::crc32c_castagnoli(
            reinterpret_cast<const std::uint8_t*>("123456789"), 9) ==
        0xe3069283U);
  const auto socket_header = usb::encode_raw8_uvc_socket_header(
      0x1122334455667788ULL, 0x8877665544332211ULL);
  usb::Raw8UvcSocketHeader decoded_socket_header;
  std::string error;
  CHECK(usb::decode_raw8_uvc_socket_header(
      socket_header.data(), socket_header.size(), decoded_socket_header,
      error));
  CHECK(decoded_socket_header.payload_bytes == usb::kRaw8UvcFrameBytes);
  CHECK(decoded_socket_header.group_sequence == 0x1122334455667788ULL);
  CHECK(decoded_socket_header.boot_id == 0x8877665544332211ULL);
  CHECK(usb::rotate_raw8_color_filter_90_cw(
            usb::Raw8UvcColorFilter::rggb, 1088, 1280) ==
        usb::Raw8UvcColorFilter::grbg);

  std::array<OwnedSource, 4> owned{
      source(0, usb::Raw8UvcAlignment::low_10_bits),
      source(1, usb::Raw8UvcAlignment::high_10_bits),
      source(2, usb::Raw8UvcAlignment::low_10_bits),
      source(3, usb::Raw8UvcAlignment::high_10_bits)};
  std::array<usb::Raw8UvcSourceFrameView, 4> views;
  for (unsigned camera = 0; camera < views.size(); ++camera) {
    views[camera] = owned[camera].view;
  }
  views[0].exposure_us = 4321;
  views[0].exposure_duration_valid = true;
  usb::Raw8UvcEncodeOptions options;
  options.group_sequence = 99;
  options.image_time_ns = 1000000;
  options.device_send_time_ns = 1100000;
  options.boot_id = 0x0102030405060708ULL;
  options.hardware_version = 7;
  options.firmware_version = 8;

  std::vector<std::uint8_t> frame;
  CHECK(usb::encode_raw8_uvc_frame(views, options, frame, error));
  CHECK(frame.size() == usb::kRaw8UvcFrameBytes);

  usb::Raw8UvcMetadata metadata;
  CHECK(usb::decode_raw8_uvc_metadata(
      frame.data() + usb::kRaw8UvcImageBytes, usb::kRaw8UvcRowBytes,
      metadata, error));
  CHECK(metadata.version == usb::kRaw8UvcProtocolVersion);
  CHECK(metadata.group_sequence == 99);
  CHECK(metadata.image_time_ns == 1000000);
  CHECK(metadata.boot_id == 0x0102030405060708ULL);
  CHECK(metadata.width == 1280 && metadata.height == 1088);
  CHECK((metadata.status & usb::kRaw8LossyTenToEightConversion) != 0);
  CHECK((metadata.status & usb::kRaw8ExposureSemanticsVerified) == 0);
  CHECK(metadata.time_sync.version == usb::kTimeMetadataVersion);
  CHECK(metadata.time_sync.state == usb::TimeSyncState::unsynced);
  CHECK(metadata.time_sync.raw_timestamp_ns == options.image_time_ns);
  CHECK(!metadata.time_sync.absolute_time_valid());
  CHECK(!metadata.time_sync.sensor_time_mapping_valid());
  CHECK(metadata.camera[0].camera_id == 0);
  CHECK(metadata.camera[1].camera_id == 1);
  CHECK(metadata.camera[2].camera_id == 3);
  CHECK(metadata.camera[3].camera_id == 2);
  CHECK(metadata.camera[0].pixel_format == 0x0803U);  // GRBG8
  CHECK(metadata.camera[0].exposure_us == 4321);
  CHECK((metadata.camera[0].status &
         usb::kRaw8CameraExposureDurationValid) != 0);
  CHECK((metadata.camera[1].status &
         usb::kRaw8CameraExposureDurationValid) == 0);
  for (const auto& camera : metadata.camera) {
    CHECK((camera.status & usb::kRaw8CameraFrameCarrierVerified) != 0);
    CHECK((camera.status & usb::kRaw8CameraExposureStartValid) == 0);
  }
  CHECK((metadata.camera[0].status &
         usb::kRaw8CameraFrameCarrierNormalized) == 0);
  CHECK((metadata.camera[1].status &
         usb::kRaw8CameraFrameCarrierNormalized) != 0);

  // A trusted UTC model is explicit, versioned and covers all four cameras.
  options.time_sync.state = usb::TimeSyncState::utc_locked;
  options.time_sync.clock_domain =
      usb::TimestampClockDomain::board_monotonic_raw;
  options.time_sync.source = usb::TimeSource::gnss;
  options.time_sync.flags = usb::kTimeAbsoluteValid |
                            usb::kTimeSensorMappingValid |
                            usb::kTimeCameraCommonTriggerValid;
  options.time_sync.raw_timestamp_ns = options.image_time_ns;
  options.time_sync.synchronized_timestamp_ns = 1700000000000000000ULL;
  options.time_sync.sync_generation = 9;
  options.time_sync.sync_age_ms = 12;
  options.time_sync.estimated_error_ns = 25000;
  for (std::size_t index = 0; index < options.time_sync.session_id.size();
       ++index) {
    options.time_sync.session_id[index] =
        static_cast<std::uint8_t>(index + 1U);
  }
  for (std::size_t camera = 0;
       camera < options.camera_synchronized_timestamp_ns.size(); ++camera) {
    options.camera_synchronized_timestamp_ns[camera] =
        options.time_sync.synchronized_timestamp_ns + camera;
  }
  CHECK(usb::encode_raw8_uvc_frame(views, options, frame, error));
  CHECK(usb::decode_raw8_uvc_metadata(
      frame.data() + usb::kRaw8UvcImageBytes, usb::kRaw8UvcRowBytes,
      metadata, error));
  CHECK(metadata.time_sync.absolute_time_valid());
  CHECK(metadata.time_sync.sensor_time_mapping_valid());
  CHECK(metadata.time_sync.sync_generation == 9);
  CHECK(metadata.camera_mapping_valid_mask == 0x0fU);
  CHECK(metadata.camera_synchronized_timestamp_ns[3] ==
        options.time_sync.synchronized_timestamp_ns + 3U);

  // The current frame deliberately retains the v2 base profile.  An r8.6
  // forwarding daemon validates the base/full-row CRC and ignores the reserved
  // extension, while a new host recognizes the independently protected TSM3
  // extension above.
  CHECK(metadata.version == usb::kRaw8UvcProtocolVersionV2);
  CHECK(metadata.metadata_words == usb::kRaw8UvcMetadataV2ValidWords);

  // v0x0200 remains decodable, but no undefined extension byte is promoted to
  // valid synchronization state.
  auto legacy = frame;
  auto* legacy_row = legacy.data() + usb::kRaw8UvcImageBytes;
  store_le16(legacy_row + 4U, usb::kRaw8UvcProtocolVersionV2);
  store_le16(legacy_row + 60U, usb::kRaw8UvcMetadataV2ValidWords);
  std::fill(legacy_row + 196U, legacy_row + usb::kRaw8UvcRowBytes, 0);
  legacy_row[192] = legacy_row[193] = legacy_row[194] = legacy_row[195] = 0;
  const auto legacy_crc =
      usb::crc32c_castagnoli(legacy_row, usb::kRaw8UvcRowBytes);
  legacy_row[192] = static_cast<std::uint8_t>(legacy_crc);
  legacy_row[193] = static_cast<std::uint8_t>(legacy_crc >> 8U);
  legacy_row[194] = static_cast<std::uint8_t>(legacy_crc >> 16U);
  legacy_row[195] = static_cast<std::uint8_t>(legacy_crc >> 24U);
  CHECK(usb::decode_raw8_uvc_metadata(legacy_row, usb::kRaw8UvcRowBytes,
                                      metadata, error));
  CHECK(metadata.version == usb::kRaw8UvcProtocolVersionV2);
  CHECK(metadata.time_sync.version == 0);
  CHECK(!metadata.time_sync.absolute_time_valid());

  // Even with a recomputed outer row CRC, damage inside TSM3 is rejected by
  // its own CRC and can never promote undefined v2 bytes to trusted time.
  auto corrupt_extension = frame;
  auto* corrupt_extension_row =
      corrupt_extension.data() + usb::kRaw8UvcImageBytes;
  corrupt_extension_row[196U + 16U] ^= 1U;
  corrupt_extension_row[192] = corrupt_extension_row[193] =
      corrupt_extension_row[194] = corrupt_extension_row[195] = 0;
  const auto repaired_outer_crc = usb::crc32c_castagnoli(
      corrupt_extension_row, usb::kRaw8UvcRowBytes);
  corrupt_extension_row[192] =
      static_cast<std::uint8_t>(repaired_outer_crc);
  corrupt_extension_row[193] =
      static_cast<std::uint8_t>(repaired_outer_crc >> 8U);
  corrupt_extension_row[194] =
      static_cast<std::uint8_t>(repaired_outer_crc >> 16U);
  corrupt_extension_row[195] =
      static_cast<std::uint8_t>(repaired_outer_crc >> 24U);
  CHECK(!usb::decode_raw8_uvc_metadata(
      corrupt_extension_row, usb::kRaw8UvcRowBytes, metadata, error));
  CHECK(error == "RAW8 UVC time metadata extension CRC32C mismatch");

  std::array<std::vector<std::uint8_t>, 4> planes;
  CHECK(usb::deinterleave_raw8_uvc_frame(frame.data(), frame.size(), planes,
                                          error));
  for (unsigned camera = 0; camera < planes.size(); ++camera) {
    CHECK(planes[camera].size() ==
          static_cast<std::size_t>(1280U) * 1088U);
    for (const auto point :
         std::array<std::array<std::uint32_t, 2>, 4>{{
             {{0, 0}}, {{1279, 0}}, {{17, 31}}, {{1278, 1087}}}}) {
      const std::size_t offset =
          static_cast<std::size_t>(point[1]) * 1280U + point[0];
      CHECK(planes[camera][offset] ==
            expected(camera, point[0], point[1]));
    }
  }

  auto corrupt = frame;
  corrupt[usb::kRaw8UvcImageBytes + 200] ^= 1U;
  CHECK(!usb::decode_raw8_uvc_metadata(
      corrupt.data() + usb::kRaw8UvcImageBytes, usb::kRaw8UvcRowBytes,
      metadata, error));
  CHECK(error == "RAW8 UVC metadata CRC32C mismatch");

  // A non-carrier word with bits outside the selected 10-bit alignment is a
  // hard error; conversion never hides corrupt container layout.
  store_le16(owned[0].bytes.data() + owned[0].view.stride + 2U, 0xfc01U);
  views[0].data = owned[0].bytes.data();
  CHECK(!usb::encode_raw8_uvc_frame(views, options, frame, error));
  CHECK(error.find("non-canonical RAW10 word") != std::string::npos);

  std::cout << "PASS: RAW8 UVC interleave, rotation, metadata and CRC32C\n";
  return 0;
}
