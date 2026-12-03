#include "orbvi_usb/protocol.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace orbvi::usb {

bool SessionId::empty() const noexcept {
  return std::all_of(bytes.begin(), bytes.end(),
                     [](std::uint8_t value) { return value == 0; });
}

bool operator==(const SessionId& lhs, const SessionId& rhs) noexcept {
  return lhs.bytes == rhs.bytes;
}

bool operator!=(const SessionId& lhs, const SessionId& rhs) noexcept {
  return !(lhs == rhs);
}

bool operator==(const SessionInfo& lhs, const SessionInfo& rhs) noexcept {
  return lhs.payload_version == rhs.payload_version &&
         lhs.capabilities == rhs.capabilities &&
         lhs.producer_generation == rhs.producer_generation &&
         lhs.boot_id == rhs.boot_id &&
         lhs.producer_start_monotonic_ns == rhs.producer_start_monotonic_ns &&
         lhs.group_tolerance_ns == rhs.group_tolerance_ns &&
         lhs.camera_mask == rhs.camera_mask &&
         lhs.maximum_payload_size == rhs.maximum_payload_size &&
         lhs.image_payload_version == rhs.image_payload_version &&
         lhs.imu_payload_version == rhs.imu_payload_version;
}

bool operator!=(const SessionInfo& lhs, const SessionInfo& rhs) noexcept {
  return !(lhs == rhs);
}

std::uint32_t load_le32(const std::uint8_t* bytes) noexcept {
  return static_cast<std::uint32_t>(bytes[0]) |
         (static_cast<std::uint32_t>(bytes[1]) << 8U) |
         (static_cast<std::uint32_t>(bytes[2]) << 16U) |
         (static_cast<std::uint32_t>(bytes[3]) << 24U);
}

std::uint64_t load_le64(const std::uint8_t* bytes) noexcept {
  return static_cast<std::uint64_t>(load_le32(bytes)) |
         (static_cast<std::uint64_t>(load_le32(bytes + 4)) << 32U);
}

std::int64_t load_le_i64(const std::uint8_t* bytes) noexcept {
  const std::uint64_t bits = load_le64(bytes);
  std::int64_t value = 0;
  static_assert(sizeof(value) == sizeof(bits));
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

void store_le32(std::uint8_t* bytes, std::uint32_t value) noexcept {
  bytes[0] = static_cast<std::uint8_t>(value);
  bytes[1] = static_cast<std::uint8_t>(value >> 8U);
  bytes[2] = static_cast<std::uint8_t>(value >> 16U);
  bytes[3] = static_cast<std::uint8_t>(value >> 24U);
}

void store_le64(std::uint8_t* bytes, std::uint64_t value) noexcept {
  store_le32(bytes, static_cast<std::uint32_t>(value));
  store_le32(bytes + 4, static_cast<std::uint32_t>(value >> 32U));
}

std::uint32_t crc32_iso_hdlc(const std::uint8_t* data, std::size_t size) noexcept {
  // Slicing-by-8 keeps the wire CRC identical while reducing the board
  // producer's per-byte dependency chain. The first table is the ordinary
  // reflected CRC-32 table; every following table advances that result by one
  // additional zero byte.
  static const std::array<std::array<std::uint32_t, 256>, 8> tables = [] {
    std::array<std::array<std::uint32_t, 256>, 8> result{};
    for (std::uint32_t index = 0; index < result[0].size(); ++index) {
      std::uint32_t value = index;
      for (unsigned bit = 0; bit < 8; ++bit) {
        value = (value >> 1U) ^ (0xedb88320U & (0U - (value & 1U)));
      }
      result[0][index] = value;
    }
    for (std::size_t slice = 1; slice < result.size(); ++slice) {
      for (std::size_t index = 0; index < result[slice].size(); ++index) {
        const std::uint32_t previous = result[slice - 1][index];
        result[slice][index] =
            (previous >> 8U) ^ result[0][previous & 0xffU];
      }
    }
    return result;
  }();
  std::uint32_t crc = 0xffffffffU;
  while (size >= 8U) {
    const std::uint32_t first = load_le32(data) ^ crc;
    const std::uint32_t second = load_le32(data + 4);
    crc = tables[7][first & 0xffU] ^
          tables[6][(first >> 8U) & 0xffU] ^
          tables[5][(first >> 16U) & 0xffU] ^
          tables[4][first >> 24U] ^
          tables[3][second & 0xffU] ^
          tables[2][(second >> 8U) & 0xffU] ^
          tables[1][(second >> 16U) & 0xffU] ^
          tables[0][second >> 24U];
    data += 8;
    size -= 8;
  }
  while (size-- != 0) {
    crc = (crc >> 8U) ^ tables[0][(crc ^ *data++) & 0xffU];
  }
  return crc ^ 0xffffffffU;
}

bool validate_payload_size(MessageType type, std::uint32_t payload_size,
                           std::string& error) noexcept {
  bool valid = false;
  switch (type) {
    case MessageType::session:
      valid = payload_size == kSessionPayloadV1Size;
      break;
    case MessageType::mjpeg:
      valid = payload_size > 0 && payload_size <= kMaxMjpegPayloadSize;
      break;
    case MessageType::vio:
      valid = payload_size == 72;
      break;
    case MessageType::imu:
      valid = payload_size == kImuPayloadV1Size ||
              payload_size == kImuPayloadV2Size ||
              payload_size == kImuPayloadV3Size;
      break;
    case MessageType::image:
      valid = payload_size >= kImageDescriptorV1Size &&
              payload_size <= kImageDescriptorV2Size + kMaxImageDataSize;
      break;
    case MessageType::command:
      valid = payload_size > 0 && payload_size <= kMaxCommandPayloadSize;
      break;
    default:
      error = "unknown X5US message type";
      return false;
  }
  if (!valid) {
    error = "invalid payload size for X5US message type";
    return false;
  }
  error.clear();
  return true;
}

bool decode_header(const std::uint8_t* data, std::size_t size,
                   MessageHeader& output, std::string& error) noexcept {
  output = MessageHeader{};
  if (!data || size < kWireHeaderSize) {
    error = "short X5US header";
    return false;
  }
  if (!std::equal(kMagic.begin(), kMagic.end(), data)) {
    error = "bad X5US magic";
    return false;
  }
  if (data[4] != kProtocolVersion) {
    error = "unsupported X5US version";
    return false;
  }
  if (data[6] != 0 || data[7] != 0) {
    error = "nonzero X5US reserved bytes";
    return false;
  }
  const std::uint32_t payload_size = load_le32(data + 8);
  const auto type = static_cast<MessageType>(data[5]);
  if (type == MessageType::session) {
    error = "SESSION is not valid in legacy X5US v1";
    return false;
  }
  if (payload_size > kMaxPayloadSize) {
    error = "X5US payload exceeds global limit";
    return false;
  }
  if (!validate_payload_size(type, payload_size, error)) {
    return false;
  }
  output.version = data[4];
  output.type = type;
  output.payload_size = payload_size;
  output.sequence = load_le32(data + 12);
  output.timestamp_ns = load_le64(data + 16);
  error.clear();
  return true;
}

bool decode_header_v2(const std::uint8_t* data, std::size_t size,
                      MessageHeader& output, std::string& error) noexcept {
  output = MessageHeader{};
  if (!data || size < kWireHeaderV2Size) {
    error = "short X5US v2 header";
    return false;
  }
  if (!std::equal(kMagic.begin(), kMagic.end(), data)) {
    error = "bad X5US v2 magic";
    return false;
  }
  if (data[4] != kProtocolVersionV2) {
    error = "unsupported X5US v2 version";
    return false;
  }
  if (data[7] != kWireHeaderV2Size) {
    error = "unsupported X5US v2 header size";
    return false;
  }

  // Verify integrity before interpreting type, flags, length, sequence or
  // session identity. Only the fixed magic/version/header-size prefix above is
  // used to select this decoder.
  std::array<std::uint8_t, kWireHeaderV2Size> header{};
  std::copy_n(data, header.size(), header.begin());
  const std::uint32_t expected_header_crc = load_le32(data + 12);
  std::fill(header.begin() + 12, header.begin() + 16, 0);
  if (expected_header_crc != crc32_iso_hdlc(header.data(), header.size())) {
    error = "X5US v2 header CRC mismatch";
    return false;
  }

  const auto type = static_cast<MessageType>(data[5]);
  const std::uint8_t flags = data[6];
  const std::uint64_t sequence = load_le64(data + 16);
  if (type == MessageType::session) {
    const bool initial = (flags & kV2FlagSessionInitial) != 0;
    if ((flags & ~kV2FlagSessionInitial) != 0 || initial != (sequence == 0)) {
      error = "invalid X5US v2 SESSION flags or sequence";
      return false;
    }
  } else if (flags != 0) {
    error = "nonzero X5US v2 data flags";
    return false;
  }
  if (load_le32(data + 52) != 0) {
    error = "nonzero X5US v2 reserved word";
    return false;
  }
  SessionId session_id;
  std::copy_n(data + 32, session_id.bytes.size(), session_id.bytes.begin());
  if (session_id.empty()) {
    error = "all-zero X5US v2 session ID";
    return false;
  }

  const std::uint32_t payload_size = load_le32(data + 8);
  if (payload_size > kMaxPayloadSize) {
    error = "X5US v2 payload exceeds global limit";
    return false;
  }
  if (!validate_payload_size(type, payload_size, error)) return false;

  output.version = data[4];
  output.type = type;
  output.flags = flags;
  output.payload_size = payload_size;
  output.sequence = sequence;
  output.timestamp_ns = load_le64(data + 24);
  output.session_id = session_id;
  output.payload_crc32 = load_le32(data + 48);
  error.clear();
  return true;
}

bool decode_session_payload(const std::uint8_t* data, std::size_t size,
                            SessionInfo& output, std::string& error) noexcept {
  output = SessionInfo{};
  if (!data || size != kSessionPayloadV1Size) {
    error = "invalid SESSION payload size";
    return false;
  }
  output.payload_version = load_le32(data + 0);
  output.capabilities = load_le32(data + 4);
  output.producer_generation = load_le64(data + 8);
  std::copy_n(data + 16, output.boot_id.size(), output.boot_id.begin());
  output.producer_start_monotonic_ns = load_le64(data + 32);
  output.group_tolerance_ns = load_le64(data + 40);
  output.camera_mask = load_le32(data + 48);
  output.maximum_payload_size = load_le32(data + 52);
  output.image_payload_version = load_le32(data + 56);
  output.imu_payload_version = load_le32(data + 60);

  if (output.payload_version != 1) {
    error = "unsupported SESSION payload version";
    return false;
  }
  if (std::all_of(output.boot_id.begin(), output.boot_id.end(),
                  [](std::uint8_t value) { return value == 0; })) {
    error = "all-zero SESSION boot ID";
    return false;
  }
  if (output.producer_start_monotonic_ns == 0 ||
      output.maximum_payload_size == 0 ||
      output.maximum_payload_size > kMaxPayloadSize ||
      (output.camera_mask & ~0x0fU) != 0) {
    error = "invalid SESSION timing, payload limit, or camera mask";
    return false;
  }
  const bool image =
      (output.capabilities & kSessionCapabilityImage) != 0;
  const bool imu = (output.capabilities & kSessionCapabilityImu) != 0;
  const bool fsync =
      (output.capabilities & kSessionCapabilityFourCameraFsync) != 0;
  if (image != (output.image_payload_version != 0) ||
      imu != (output.imu_payload_version != 0) ||
      (output.image_payload_version > 2) ||
      (output.imu_payload_version > 3) ||
      (output.image_payload_version == 2 &&
       (output.capabilities & kSessionCapabilityTimeMetadata) == 0) ||
      (output.imu_payload_version == 3 &&
       (output.capabilities & kSessionCapabilityTimeMetadata) == 0) ||
      (output.imu_payload_version < 3 && output.image_payload_version < 2 &&
       (output.capabilities & kSessionCapabilityTimeMetadata) != 0)) {
    error = "inconsistent or unsupported SESSION payload versions";
    return false;
  }
  if (image && output.camera_mask == 0) {
    error = "image SESSION has an empty camera mask";
    return false;
  }
  if (fsync) {
    if (!image || output.camera_mask != 0x0fU ||
        output.group_tolerance_ns == 0) {
      error = "invalid four-camera FSYNC SESSION metadata";
      return false;
    }
  } else if (output.group_tolerance_ns != 0) {
    error = "SESSION group tolerance present without FSYNC capability";
    return false;
  }
  error.clear();
  return true;
}

bool decode_image_descriptor(const std::uint8_t* data, std::size_t size,
                             ImageDescriptor& output, std::string& error) noexcept {
  output = ImageDescriptor{};
  if (!data || size < kImageDescriptorV1Size) {
    error = "short image descriptor";
    return false;
  }
  output.payload_version = load_le32(data + 0);
  output.camera_id = load_le32(data + 4);
  output.frame_id = load_le32(data + 8);
  output.sync_group_id = load_le32(data + 12);
  output.width = load_le32(data + 16);
  output.height = load_le32(data + 20);
  output.stride = load_le32(data + 24);
  output.pixel_format = static_cast<PixelFormat>(load_le32(data + 28));
  output.data_size = load_le32(data + 32);
  output.flags = load_le32(data + 36);
  output.system_timestamp_ns = load_le64(data + 40);
  output.data_crc32 = load_le32(data + 48);
  output.descriptor_crc32 = load_le32(data + 52);
  output.color_filter = static_cast<ColorFilter>(load_le32(data + 56));
  output.orientation = static_cast<ImageOrientation>(load_le32(data + 60));

  const auto descriptor_size = image_descriptor_size(output.payload_version);
  if (descriptor_size == 0 || size < descriptor_size) {
    error = "unsupported image payload version";
    return false;
  }
  if (output.camera_id >= 4) {
    error = "invalid image camera id";
    return false;
  }
  if (output.width == 0 || output.height == 0 || output.width > 8192 ||
      output.height > 8192 || output.stride == 0 || output.stride > 65536) {
    error = "invalid image dimensions";
    return false;
  }
  std::uint64_t minimum_stride = 0;
  switch (output.pixel_format) {
    case PixelFormat::raw10_le16:
    case PixelFormat::raw10_le16_msb:
      minimum_stride = static_cast<std::uint64_t>(output.width) * 2U;
      break;
    case PixelFormat::raw10_mipi_packed:
      if ((output.width % 4U) != 0) {
        error = "MIPI RAW10 width is not a multiple of four";
        return false;
      }
      minimum_stride = static_cast<std::uint64_t>(output.width / 4U) * 5U;
      break;
    case PixelFormat::nv12:
      if ((output.width & 1U) || (output.height & 1U) || (output.stride & 1U) ||
          output.color_filter != ColorFilter::unknown) {
        error = "NV12 requires even dimensions/stride and unknown color filter";
        return false;
      }
      minimum_stride = output.width;
      break;
    case PixelFormat::raw8:
      minimum_stride = output.width;
      break;
    default:
      error = "unsupported image pixel format";
      return false;
  }
  if (output.stride < minimum_stride) {
    error = "image stride is shorter than one row";
    return false;
  }
  const std::uint64_t geometry_size =
      static_cast<std::uint64_t>(output.stride) *
      (output.height + (output.pixel_format == PixelFormat::nv12 ? output.height / 2U : 0U));
  if (geometry_size > kMaxImageDataSize ||
      geometry_size != output.data_size) {
    error = "image geometry/data size mismatch";
    return false;
  }
  if (output.data_size != size - descriptor_size) {
    error = "image data size mismatch";
    return false;
  }
  if (output.flags != kImageRequiredFlags) {
    error = "unsupported image flags or required CRC missing";
    return false;
  }
  if (static_cast<std::uint32_t>(output.color_filter) >
      static_cast<std::uint32_t>(ColorFilter::bggr)) {
    error = "unsupported color filter";
    return false;
  }
  if (static_cast<std::uint32_t>(output.orientation) >
      static_cast<std::uint32_t>(ImageOrientation::rotate_270_cw)) {
    error = "unsupported image orientation";
    return false;
  }
  std::array<std::uint8_t, kImageDescriptorV2Size> descriptor{};
  std::copy_n(data, descriptor_size, descriptor.begin());
  std::fill(descriptor.begin() + 52, descriptor.begin() + 56, 0);
  if (output.descriptor_crc32 !=
      crc32_iso_hdlc(descriptor.data(), descriptor_size)) {
    error = "image descriptor CRC mismatch";
    return false;
  }
  if (output.payload_version == 2) {
    auto& t = output.time_sync;
    t.version = static_cast<std::uint16_t>(data[64] | (data[65] << 8U));
    t.state = static_cast<TimeSyncState>(data[66]);
    t.clock_domain = static_cast<TimestampClockDomain>(data[67]);
    t.source = static_cast<TimeSource>(data[68]);
    t.flags = load_le32(data + 72);
    t.raw_timestamp_ns = load_le64(data + 80);
    t.synchronized_timestamp_ns = load_le64(data + 88);
    t.sync_generation = load_le64(data + 96);
    t.sync_age_ms = load_le32(data + 104);
    t.estimated_error_ns = load_le64(data + 112);
    std::copy_n(data + 120, 16, t.session_id.begin());
    output.exposure_duration_us = load_le32(data + 136);
    output.exposure_duration_valid = load_le32(data + 140) == 1;
    if (!valid_time_sync_metadata(t) || load_le32(data + 140) > 1 ||
        data[69] || data[70] || data[71] || load_le32(data + 76) || load_le32(data + 108)) {
      error = "invalid image v2 metadata";
      return false;
    }
  } else {
    output.time_sync.version = 0;
  }
  error.clear();
  return true;
}

namespace {
float load_float_le(const std::uint8_t* data) noexcept {
  const std::uint32_t bits = load_le32(data);
  float value = 0.0F;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}
}  // namespace

bool decode_imu_payload(const std::uint8_t* data, std::size_t size,
                        ImuSample& output, std::string& error) noexcept {
  output = ImuSample{};
  if (!data || (size != kImuPayloadV1Size && size != kImuPayloadV2Size &&
                size != kImuPayloadV3Size)) {
    error = "invalid IMU payload size";
    return false;
  }
  output.payload_version = load_le32(data);
  if ((output.payload_version == 1 && size != kImuPayloadV1Size) ||
      (output.payload_version == 2 && size != kImuPayloadV2Size) ||
      (output.payload_version == 3 && size != kImuPayloadV3Size) ||
      (output.payload_version != 1 && output.payload_version != 2 &&
       output.payload_version != 3)) {
    error = "unsupported IMU payload version";
    return false;
  }
  output.status = load_le32(data + 4);
  for (std::size_t axis = 0; axis < 3; ++axis) {
    output.accel_mps2[axis] = load_float_le(data + 8 + axis * 4);
    output.gyro_radps[axis] = load_float_le(data + 20 + axis * 4);
    if (!std::isfinite(output.accel_mps2[axis]) ||
        !std::isfinite(output.gyro_radps[axis])) {
      error = "non-finite IMU axis";
      return false;
    }
  }
  output.temperature_c = load_float_le(data + 32);
  if (!std::isfinite(output.temperature_c)) {
    error = "non-finite IMU temperature";
    return false;
  }
  if (output.payload_version >= 2) {
    if (load_le32(data + 36) != 0) {
      error = "nonzero IMU v2 reserved word";
      return false;
    }
    output.sample_sequence = load_le64(data + 40);
    output.accel_timestamp_ns = load_le_i64(data + 48);
    output.gyro_timestamp_ns = load_le_i64(data + 56);
    output.fsync_timestamp_ns = load_le_i64(data + 64);
    output.sensor_timestamp_ticks = load_le64(data + 72);
    output.fsync_sequence = load_le32(data + 80);
    output.fsync_generation = load_le32(data + 84);
    output.fsync_delta_ticks = static_cast<std::uint16_t>(data[88]) |
                               static_cast<std::uint16_t>(data[89] << 8U);
    output.fsync_event = data[90];
    if ((output.status & ~(
            kImuStatusFsyncValid | kImuStatusPairValidated)) != 0 ||
        (output.status & kImuStatusPairValidated) == 0) {
      error = "invalid IMU v2 status flags";
      return false;
    }
    if (data[91] != 0 || output.accel_timestamp_ns <= 0 ||
        output.gyro_timestamp_ns <= 0) {
      error = "invalid IMU v2 timestamp or reserved byte";
      return false;
    }
    const bool fsync_valid = (output.status & kImuStatusFsyncValid) != 0;
    if (fsync_valid && output.fsync_timestamp_ns <= 0) {
      error = "invalid IMU v2 FSYNC timestamp";
      return false;
    }
    if (!fsync_valid &&
        (output.fsync_timestamp_ns != 0 || output.sensor_timestamp_ticks != 0 ||
         output.fsync_sequence != 0 || output.fsync_generation != 0 ||
         output.fsync_delta_ticks != 0 || output.fsync_event != 0)) {
      error = "IMU v2 FSYNC fields present without valid flag";
      return false;
    }
    const std::size_t crc_offset =
        output.payload_version == 2 ? 92U : 164U;
    if (output.payload_version == 3) {
      output.time_sync.version =
          static_cast<std::uint16_t>(data[92]) |
          static_cast<std::uint16_t>(data[93] << 8U);
      output.time_sync.state = static_cast<TimeSyncState>(data[94]);
      output.time_sync.clock_domain =
          static_cast<TimestampClockDomain>(data[95]);
      output.time_sync.source = static_cast<TimeSource>(data[96]);
      if (data[97] != 0 || data[98] != 0 || data[99] != 0 ||
          load_le32(data + 132) != 0 || load_le32(data + 160) != 0) {
        error = "nonzero IMU v3 reserved field";
        return false;
      }
      output.time_sync.flags = load_le32(data + 100);
      output.time_sync.raw_timestamp_ns = load_le64(data + 104);
      output.time_sync.synchronized_timestamp_ns = load_le64(data + 112);
      output.time_sync.sync_generation = load_le64(data + 120);
      output.time_sync.sync_age_ms = load_le32(data + 128);
      output.time_sync.estimated_error_ns = load_le64(data + 136);
      std::copy_n(data + 144, output.time_sync.session_id.size(),
                  output.time_sync.session_id.begin());
      const auto raw_timestamp = static_cast<std::uint64_t>(
          std::min(output.accel_timestamp_ns, output.gyro_timestamp_ns));
      if (!valid_time_sync_metadata(output.time_sync) ||
          output.time_sync.raw_timestamp_ns != raw_timestamp ||
          ((output.time_sync.flags & kTimeImuFsyncValid) != 0) !=
              fsync_valid) {
        error = "invalid IMU v3 time metadata semantics";
        return false;
      }
    } else {
      output.time_sync.version = 0;
      output.time_sync.state = TimeSyncState::unsynced;
      output.time_sync.clock_domain = TimestampClockDomain::unknown;
      output.time_sync.raw_timestamp_ns = static_cast<std::uint64_t>(
          std::min(output.accel_timestamp_ns, output.gyro_timestamp_ns));
    }
    const std::uint32_t expected_crc = load_le32(data + crc_offset);
    output.crc_valid = expected_crc == crc32_iso_hdlc(data, crc_offset);
    if (!output.crc_valid) {
      error = "IMU payload CRC mismatch";
      return false;
    }
  } else {
    // Legacy v1 predates all time metadata. Its default-constructed v1
    // extension must never be mistaken for a present (but malformed) v3
    // snapshot by session-aware consumers.
    output.time_sync.version = 0;
    output.time_sync.state = TimeSyncState::unsynced;
    output.time_sync.clock_domain = TimestampClockDomain::unknown;
  }
  error.clear();
  return true;
}

std::array<std::uint8_t, kWireHeaderSize> encode_header(
    MessageType type, std::uint32_t payload_size, std::uint32_t sequence,
    std::uint64_t timestamp_ns) noexcept {
  std::array<std::uint8_t, kWireHeaderSize> header{};
  std::copy(kMagic.begin(), kMagic.end(), header.begin());
  header[4] = kProtocolVersion;
  header[5] = static_cast<std::uint8_t>(type);
  store_le32(header.data() + 8, payload_size);
  store_le32(header.data() + 12, sequence);
  store_le64(header.data() + 16, timestamp_ns);
  return header;
}

std::array<std::uint8_t, kWireHeaderV2Size> encode_header_v2(
    MessageType type, std::uint8_t flags, std::uint32_t payload_size,
    std::uint64_t sequence, std::uint64_t timestamp_ns,
    const SessionId& session_id, std::uint32_t payload_crc32) noexcept {
  std::array<std::uint8_t, kWireHeaderV2Size> header{};
  std::copy(kMagic.begin(), kMagic.end(), header.begin());
  header[4] = kProtocolVersionV2;
  header[5] = static_cast<std::uint8_t>(type);
  header[6] = flags;
  header[7] = static_cast<std::uint8_t>(kWireHeaderV2Size);
  store_le32(header.data() + 8, payload_size);
  store_le64(header.data() + 16, sequence);
  store_le64(header.data() + 24, timestamp_ns);
  std::copy(session_id.bytes.begin(), session_id.bytes.end(),
            header.begin() + 32);
  store_le32(header.data() + 48, payload_crc32);
  store_le32(header.data() + 12,
             crc32_iso_hdlc(header.data(), header.size()));
  return header;
}

std::vector<std::uint8_t> cobs_encode(const std::uint8_t* data,
                                      std::size_t size) {
  if (!data && size != 0) {
    throw std::invalid_argument("COBS encoder received null data");
  }
  std::vector<std::uint8_t> output;
  output.reserve(cobs_max_encoded_size(size));
  output.push_back(0);
  std::size_t code_index = 0;
  std::uint8_t code = 1;
  for (std::size_t index = 0; index < size; ++index) {
    if (data[index] == 0) {
      output[code_index] = code;
      code_index = output.size();
      output.push_back(0);
      code = 1;
      continue;
    }
    output.push_back(data[index]);
    ++code;
    if (code == 0xffU) {
      output[code_index] = code;
      code_index = output.size();
      output.push_back(0);
      code = 1;
    }
  }
  output[code_index] = code;
  return output;
}

bool cobs_decode(const std::uint8_t* data, std::size_t size,
                 std::vector<std::uint8_t>& output,
                 std::size_t maximum_decoded_size,
                 std::string& error) {
  output.clear();
  if ((!data && size != 0) || size == 0) {
    error = "empty or null COBS frame";
    return false;
  }
  output.reserve(std::min(size, maximum_decoded_size));
  std::size_t index = 0;
  while (index < size) {
    const std::uint8_t code = data[index++];
    if (code == 0) {
      output.clear();
      error = "zero byte inside COBS frame";
      return false;
    }
    const std::size_t copy_size = static_cast<std::size_t>(code) - 1U;
    if (copy_size > size - index) {
      output.clear();
      error = "truncated COBS block";
      return false;
    }
    const bool append_zero = code != 0xffU && index + copy_size < size;
    const std::size_t additional = copy_size + (append_zero ? 1U : 0U);
    if (additional > maximum_decoded_size -
                         std::min(output.size(), maximum_decoded_size)) {
      output.clear();
      error = "COBS decoded record exceeds limit";
      return false;
    }
    output.insert(output.end(), data + index, data + index + copy_size);
    index += copy_size;
    if (append_zero) output.push_back(0);
  }
  error.clear();
  return true;
}

std::vector<std::uint8_t> encode_v2_record(
    MessageType type, std::uint8_t flags, std::uint64_t sequence,
    std::uint64_t timestamp_ns, const SessionId& session_id,
    const std::vector<std::uint8_t>& payload, bool prepend_sync_zero) {
  if (payload.size() > std::numeric_limits<std::uint32_t>::max() ||
      payload.size() > kMaxPayloadSize) {
    throw std::length_error("X5US v2 payload exceeds global limit");
  }
  const std::uint32_t payload_crc =
      crc32_iso_hdlc(payload.data(), payload.size());
  const auto header = encode_header_v2(
      type, flags, static_cast<std::uint32_t>(payload.size()), sequence,
      timestamp_ns, session_id, payload_crc);
  std::vector<std::uint8_t> decoded(header.begin(), header.end());
  decoded.insert(decoded.end(), payload.begin(), payload.end());
  auto encoded = cobs_encode(decoded.data(), decoded.size());
  std::vector<std::uint8_t> wire;
  wire.reserve(encoded.size() + 1U + (prepend_sync_zero ? 1U : 0U));
  if (prepend_sync_zero) wire.push_back(0);
  wire.insert(wire.end(), encoded.begin(), encoded.end());
  wire.push_back(0);
  return wire;
}

const char* to_string(MessageType type) noexcept {
  switch (type) {
    case MessageType::session: return "session";
    case MessageType::mjpeg: return "mjpeg";
    case MessageType::vio: return "vio";
    case MessageType::imu: return "imu";
    case MessageType::image: return "image";
    case MessageType::command: return "command";
  }
  return "unknown";
}

const char* to_string(PixelFormat format) noexcept {
  switch (format) {
    case PixelFormat::raw10_le16: return "RAW10_LE16";
    case PixelFormat::raw10_le16_msb: return "RAW10_LE16_MSB";
    case PixelFormat::nv12: return "NV12";
    case PixelFormat::raw10_mipi_packed: return "RAW10_MIPI_PACKED";
    case PixelFormat::raw8: return "RAW8";
    case PixelFormat::unknown: break;
  }
  return "UNKNOWN";
}

}  // namespace orbvi::usb
