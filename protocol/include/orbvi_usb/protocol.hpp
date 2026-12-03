#pragma once

#include "orbvi_usb/time_metadata.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace orbvi::usb {

constexpr std::array<std::uint8_t, 4> kMagic{{'X', '5', 'U', 'S'}};
constexpr std::uint8_t kProtocolVersionV1 = 1;
constexpr std::uint8_t kProtocolVersionV2 = 2;
// Backward-compatible names refer to the deployed legacy-v1 header.
constexpr std::uint8_t kProtocolVersion = kProtocolVersionV1;
constexpr std::size_t kWireHeaderV1Size = 24;
constexpr std::size_t kWireHeaderV2Size = 56;
constexpr std::size_t kWireHeaderSize = kWireHeaderV1Size;
constexpr std::size_t kSessionPayloadV1Size = 64;
constexpr std::uint32_t kMaxPayloadSize = 64U * 1024U * 1024U;
constexpr std::uint32_t kMaxImageDataSize = 16U * 1024U * 1024U;
constexpr std::uint32_t kMaxMjpegPayloadSize = 16U * 1024U * 1024U;
constexpr std::uint32_t kMaxCommandPayloadSize = 1024U * 1024U;
constexpr std::size_t kImageDescriptorV1Size = 64;
constexpr std::size_t kImageDescriptorV2Size = 144;
constexpr std::size_t image_descriptor_size(std::uint32_t version) noexcept {
  return version == 1 ? kImageDescriptorV1Size :
         version == 2 ? kImageDescriptorV2Size : 0;
}
constexpr std::size_t kImuPayloadV1Size = 36;
constexpr std::size_t kImuPayloadV2Size = 96;
constexpr std::size_t kImuPayloadV3Size = 168;

constexpr std::uint32_t kImageFlagDataCrcPresent = 1U << 0U;
constexpr std::uint32_t kImageFlagDescriptorCrcPresent = 1U << 1U;
constexpr std::uint32_t kImageRequiredFlags =
    kImageFlagDataCrcPresent | kImageFlagDescriptorCrcPresent;

constexpr std::uint32_t kImuStatusFsyncValid = 1U << 0U;
constexpr std::uint32_t kImuStatusPairValidated = 1U << 1U;

constexpr std::uint8_t kV2FlagSessionInitial = 1U << 0U;

constexpr std::uint32_t kSessionCapabilityImage = 1U << 0U;
constexpr std::uint32_t kSessionCapabilityImu = 1U << 1U;
constexpr std::uint32_t kSessionCapabilityVio = 1U << 2U;
constexpr std::uint32_t kSessionCapabilityFourCameraFsync = 1U << 3U;
constexpr std::uint32_t kSessionCapabilityPeriodicSession = 1U << 4U;
constexpr std::uint32_t kSessionCapabilityTimeMetadata = 1U << 5U;

constexpr std::size_t cobs_max_encoded_size(std::size_t decoded_size) noexcept {
  return decoded_size + decoded_size / 254U + 1U;
}

constexpr std::size_t kMaxV2DecodedRecordSize =
    kWireHeaderV2Size + static_cast<std::size_t>(kMaxPayloadSize);
constexpr std::size_t kMaxV2EncodedRecordSize =
    cobs_max_encoded_size(kMaxV2DecodedRecordSize);

constexpr std::size_t wire_header_size(std::uint8_t version) noexcept {
  return version == kProtocolVersionV1
             ? kWireHeaderV1Size
             : (version == kProtocolVersionV2 ? kWireHeaderV2Size : 0U);
}

enum class MessageType : std::uint8_t {
  session = 0,
  mjpeg = 1,
  vio = 2,
  imu = 3,
  image = 4,  // Proposed lossless-image extension; not deployed on the board yet.
  command = 0x80,
};

struct SessionId {
  std::array<std::uint8_t, 16> bytes{};

  [[nodiscard]] bool empty() const noexcept;
};

bool operator==(const SessionId& lhs, const SessionId& rhs) noexcept;
bool operator!=(const SessionId& lhs, const SessionId& rhs) noexcept;

enum class PixelFormat : std::uint32_t {
  unknown = 0,
  raw10_le16 = 1,
  raw10_mipi_packed = 2,
  raw8 = 3,
  // One little-endian 16-bit word per pixel; valid RAW10 bits are 15..6.
  raw10_le16_msb = 4,
  nv12 = 5,
};

enum class ColorFilter : std::uint32_t {
  unknown = 0,
  mono = 1,
  rggb = 2,
  grbg = 3,
  gbrg = 4,
  bggr = 5,
};

enum class ImageOrientation : std::uint32_t {
  native = 0,
  rotate_90_cw = 1,
  rotate_180 = 2,
  rotate_270_cw = 3,
};

struct MessageHeader {
  std::uint8_t version = 0;
  MessageType type = MessageType::command;
  std::uint8_t flags = 0;
  std::uint32_t payload_size = 0;
  std::uint64_t sequence = 0;
  std::uint64_t timestamp_ns = 0;
  SessionId session_id{};
  std::uint32_t payload_crc32 = 0;
};

struct Message {
  MessageHeader header;
  // Host steady-clock time when the complete message became available to the
  // parser. It is an arrival timestamp, never a sensor or Unix/ROS timestamp.
  std::uint64_t host_receive_steady_ns = 0;
  // Optional host ROS-clock snapshot assigned by the ROS adapter as soon as
  // the complete record callback runs. This field is never serialized.
  std::int64_t host_receive_ros_ns = 0;
  std::vector<std::uint8_t> payload;
};

// Proposed X5US image payload v1. The first 64 payload bytes are this descriptor
// in little-endian wire order, followed by exactly data_size bytes of pixels.
struct ImageDescriptor {
  std::uint32_t payload_version = 0;
  std::uint32_t camera_id = 0;
  std::uint32_t frame_id = 0;
  std::uint32_t sync_group_id = 0;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  std::uint32_t stride = 0;
  PixelFormat pixel_format = PixelFormat::unknown;
  std::uint32_t data_size = 0;
  std::uint32_t flags = 0;
  std::uint64_t system_timestamp_ns = 0;
  std::uint32_t data_crc32 = 0;
  std::uint32_t descriptor_crc32 = 0;
  ColorFilter color_filter = ColorFilter::unknown;
  ImageOrientation orientation = ImageOrientation::native;
  // Present in payload v2. Legacy v1 has no trustworthy mapping.
  TimeSyncMetadata time_sync;
  std::uint32_t exposure_duration_us = 0;
  bool exposure_duration_valid = false;
};

struct ImuSample {
  std::uint32_t payload_version = 0;
  std::uint32_t status = 0;
  std::array<float, 3> accel_mps2{};
  std::array<float, 3> gyro_radps{};
  float temperature_c = 0.0F;
  // Present in proposed payload v2. In deployed v1, the common-header timestamp
  // is the only sensor timestamp and these fields remain zero.
  std::uint64_t sample_sequence = 0;
  std::int64_t accel_timestamp_ns = 0;
  std::int64_t gyro_timestamp_ns = 0;
  std::int64_t fsync_timestamp_ns = 0;
  std::uint64_t sensor_timestamp_ticks = 0;
  std::uint32_t fsync_sequence = 0;
  std::uint32_t fsync_generation = 0;
  std::uint16_t fsync_delta_ticks = 0;
  std::uint8_t fsync_event = 0;
  bool crc_valid = true;
  // Present only in v3. v1/v2 decoding leaves the mapping explicitly invalid.
  TimeSyncMetadata time_sync;
};

struct SessionInfo {
  std::uint32_t payload_version = 0;
  std::uint32_t capabilities = 0;
  std::uint64_t producer_generation = 0;
  std::array<std::uint8_t, 16> boot_id{};
  std::uint64_t producer_start_monotonic_ns = 0;
  std::uint64_t group_tolerance_ns = 0;
  std::uint32_t camera_mask = 0;
  std::uint32_t maximum_payload_size = 0;
  std::uint32_t image_payload_version = 0;
  std::uint32_t imu_payload_version = 0;
};

bool operator==(const SessionInfo& lhs, const SessionInfo& rhs) noexcept;
bool operator!=(const SessionInfo& lhs, const SessionInfo& rhs) noexcept;

std::uint32_t load_le32(const std::uint8_t* bytes) noexcept;
std::uint64_t load_le64(const std::uint8_t* bytes) noexcept;
std::int64_t load_le_i64(const std::uint8_t* bytes) noexcept;
void store_le32(std::uint8_t* bytes, std::uint32_t value) noexcept;
void store_le64(std::uint8_t* bytes, std::uint64_t value) noexcept;
std::uint32_t crc32_iso_hdlc(const std::uint8_t* data, std::size_t size) noexcept;

bool decode_header(const std::uint8_t* data, std::size_t size,
                   MessageHeader& output, std::string& error) noexcept;
bool decode_header_v2(const std::uint8_t* data, std::size_t size,
                      MessageHeader& output, std::string& error) noexcept;
bool validate_payload_size(MessageType type, std::uint32_t payload_size,
                           std::string& error) noexcept;
bool decode_session_payload(const std::uint8_t* data, std::size_t size,
                            SessionInfo& output, std::string& error) noexcept;
bool decode_image_descriptor(const std::uint8_t* data, std::size_t size,
                             ImageDescriptor& output, std::string& error) noexcept;
bool decode_imu_payload(const std::uint8_t* data, std::size_t size,
                        ImuSample& output, std::string& error) noexcept;
std::array<std::uint8_t, kWireHeaderSize> encode_header(
    MessageType type, std::uint32_t payload_size, std::uint32_t sequence,
    std::uint64_t timestamp_ns) noexcept;
std::array<std::uint8_t, kWireHeaderV2Size> encode_header_v2(
    MessageType type, std::uint8_t flags, std::uint32_t payload_size,
    std::uint64_t sequence, std::uint64_t timestamp_ns,
    const SessionId& session_id, std::uint32_t payload_crc32) noexcept;

std::vector<std::uint8_t> cobs_encode(const std::uint8_t* data,
                                      std::size_t size);
bool cobs_decode(const std::uint8_t* data, std::size_t size,
                 std::vector<std::uint8_t>& output,
                 std::size_t maximum_decoded_size,
                 std::string& error);

// Encodes one complete v2 wire record and appends its zero delimiter. Set
// prepend_sync_zero on the first SESSION_INITIAL sent after connecting to the
// Unix byte stream so an old producer's partial COBS record is terminated.
std::vector<std::uint8_t> encode_v2_record(
    MessageType type, std::uint8_t flags, std::uint64_t sequence,
    std::uint64_t timestamp_ns, const SessionId& session_id,
    const std::vector<std::uint8_t>& payload,
    bool prepend_sync_zero = false);

const char* to_string(MessageType type) noexcept;
const char* to_string(PixelFormat format) noexcept;

}  // namespace orbvi::usb
