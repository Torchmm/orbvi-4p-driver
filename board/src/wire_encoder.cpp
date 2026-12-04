#include "orbvi_usb/board/wire_encoder.hpp"

#include "orbvi_usb/protocol.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace orbvi::usb::board {
namespace {

constexpr std::uint8_t kMessageSession = 0;
constexpr std::uint8_t kMessageImu = 3;
constexpr std::uint8_t kMessageImage = 4;
constexpr std::uint8_t kFlagSessionInitial = 1U << 0U;
constexpr std::uint32_t kImageCrcFlags = 3;
constexpr std::uint32_t kImuStatusFsyncValid = 1U << 0U;
constexpr std::uint32_t kImuStatusPairValidated = 1U << 1U;
constexpr std::uint32_t kMaximumImageData = 16U * 1024U * 1024U;
constexpr std::uint32_t kMaximumPayload = 64U * 1024U * 1024U;
constexpr std::uint32_t kCrc32Polynomial = 0xedb88320U;

struct ByteRange {
  const std::uint8_t* data = nullptr;
  std::size_t size = 0;
};

void store_le16(std::uint8_t* output, std::uint16_t value) noexcept {
  output[0] = static_cast<std::uint8_t>(value);
  output[1] = static_cast<std::uint8_t>(value >> 8U);
}

void store_float(std::uint8_t* output, float value) noexcept {
  std::uint32_t bits = 0;
  static_assert(sizeof(bits) == sizeof(value));
  std::memcpy(&bits, &value, sizeof(bits));
  orbvi::usb::store_le32(output, bits);
}

bool all_zero(const std::array<std::uint8_t, 16>& value) noexcept {
  return std::all_of(value.begin(), value.end(),
                     [](std::uint8_t byte) { return byte == 0; });
}

std::uint32_t gf2_matrix_times(
    const std::array<std::uint32_t, 32>& matrix,
    std::uint32_t vector) noexcept {
  std::uint32_t result = 0;
  std::size_t index = 0;
  while (vector != 0) {
    if ((vector & 1U) != 0) result ^= matrix[index];
    vector >>= 1U;
    ++index;
  }
  return result;
}

void gf2_matrix_square(std::array<std::uint32_t, 32>& square,
                       const std::array<std::uint32_t, 32>& matrix) noexcept {
  for (std::size_t index = 0; index < square.size(); ++index) {
    square[index] = gf2_matrix_times(matrix, matrix[index]);
  }
}

std::array<std::uint8_t, kV2HeaderSize> make_header(
    const std::array<std::uint8_t, 16>& session_id, std::uint8_t type,
    std::uint8_t flags, std::uint64_t sequence, std::uint64_t timestamp_ns,
    std::uint32_t payload_size, std::uint32_t payload_crc) noexcept {
  std::array<std::uint8_t, kV2HeaderSize> header{};
  std::copy_n("X5US", 4, header.data());
  header[4] = 2;
  header[5] = type;
  header[6] = flags;
  header[7] = static_cast<std::uint8_t>(kV2HeaderSize);
  orbvi::usb::store_le32(header.data() + 8, payload_size);
  orbvi::usb::store_le64(header.data() + 16, sequence);
  orbvi::usb::store_le64(header.data() + 24, timestamp_ns);
  std::copy(session_id.begin(), session_id.end(), header.begin() + 32);
  orbvi::usb::store_le32(header.data() + 48, payload_crc);
  orbvi::usb::store_le32(
      header.data() + 12,
      orbvi::usb::crc32_iso_hdlc(header.data(), header.size()));
  return header;
}

// COBS-encode discontiguous input as one record. State deliberately spans
// range boundaries, so this is byte-for-byte identical to first concatenating
// all ranges and calling cobs_encode(). Caller-owned output storage lets small
// high-rate records retain capacity across calls.
void encode_record_ranges(const ByteRange* ranges, std::size_t range_count,
                          std::vector<std::uint8_t>& output) {
  std::size_t decoded_size = 0;
  for (std::size_t range_index = 0; range_index < range_count; ++range_index) {
    const auto& range = ranges[range_index];
    if (range.size != 0 && !range.data) {
      throw std::invalid_argument("null X5US record range");
    }
    if (range.size > std::numeric_limits<std::size_t>::max() - decoded_size) {
      throw std::length_error("X5US record size overflow");
    }
    decoded_size += range.size;
  }

  // Size the vector once and write by index. push_back() retains a capacity
  // branch for every pixel byte even after reserve(), which is measurable on
  // the X5 A55 cores at RAW frame sizes.
  output.resize(orbvi::usb::cobs_max_encoded_size(decoded_size) + 1U);
  std::size_t write_index = 1;
  std::size_t code_index = 0;
  std::uint8_t code = 1;
  for (std::size_t range_index = 0; range_index < range_count; ++range_index) {
    const auto& range = ranges[range_index];
    for (std::size_t index = 0; index < range.size; ++index) {
      const std::uint8_t byte = range.data[index];
      if (byte == 0) {
        output[code_index] = code;
        code_index = write_index++;
        code = 1;
      } else {
        output[write_index++] = byte;
        ++code;
        if (code == 0xffU) {
          output[code_index] = code;
          code_index = write_index++;
          code = 1;
        }
      }
    }
  }
  output[code_index] = code;
  output[write_index++] = 0;  // record delimiter, not part of COBS input
  output.resize(write_index);
}

std::vector<std::uint8_t> encode_record_ranges(const ByteRange* ranges,
                                               std::size_t range_count) {
  std::vector<std::uint8_t> output;
  encode_record_ranges(ranges, range_count, output);
  return output;
}

std::uint8_t hex_value(char value) noexcept {
  if (value >= '0' && value <= '9') return static_cast<std::uint8_t>(value - '0');
  if (value >= 'a' && value <= 'f') return static_cast<std::uint8_t>(value - 'a' + 10);
  if (value >= 'A' && value <= 'F') return static_cast<std::uint8_t>(value - 'A' + 10);
  return 0xffU;
}

}  // namespace

std::vector<std::uint8_t> cobs_encode(const std::uint8_t* data,
                                      std::size_t size) {
  if (size != 0 && !data) throw std::invalid_argument("null COBS input");
  std::vector<std::uint8_t> output;
  output.resize(size + size / 254U + 2U);
  std::size_t read = 0;
  std::size_t write = 1;
  std::size_t code_index = 0;
  std::uint8_t code = 1;
  while (read < size) {
    if (data[read] == 0) {
      output[code_index] = code;
      code_index = write++;
      code = 1;
      ++read;
    } else {
      output[write++] = data[read++];
      ++code;
      if (code == 0xffU) {
        output[code_index] = code;
        code_index = write++;
        code = 1;
      }
    }
  }
  output[code_index] = code;
  output.resize(write);
  return output;
}

std::uint32_t crc32_combine_iso_hdlc(std::uint32_t prefix_crc,
                                     std::uint32_t suffix_crc,
                                     std::size_t suffix_size) noexcept {
  if (suffix_size == 0) return prefix_crc;

  // Apply suffix_size zero bytes to prefix_crc in GF(2), then XOR the suffix
  // CRC. This is Mark Adler's zlib crc32_combine construction for the
  // reflected CRC-32/ISO-HDLC polynomial.
  std::array<std::uint32_t, 32> odd{};
  std::array<std::uint32_t, 32> even{};
  odd[0] = kCrc32Polynomial;
  std::uint32_t row = 1;
  for (std::size_t index = 1; index < odd.size(); ++index) {
    odd[index] = row;
    row <<= 1U;
  }
  gf2_matrix_square(even, odd);  // operator for two zero bits
  gf2_matrix_square(odd, even);  // operator for four zero bits
  do {
    gf2_matrix_square(even, odd);  // operator for one zero byte
    if ((suffix_size & 1U) != 0) {
      prefix_crc = gf2_matrix_times(even, prefix_crc);
    }
    suffix_size >>= 1U;
    if (suffix_size == 0) break;
    gf2_matrix_square(odd, even);
    if ((suffix_size & 1U) != 0) {
      prefix_crc = gf2_matrix_times(odd, prefix_crc);
    }
    suffix_size >>= 1U;
  } while (suffix_size != 0);
  return prefix_crc ^ suffix_crc;
}

bool parse_linux_boot_id(const std::string& text,
                         std::array<std::uint8_t, 16>& output) noexcept {
  output.fill(0);
  std::array<std::uint8_t, 32> digits{};
  std::size_t count = 0;
  for (char character : text) {
    if (character == '-' || character == '\n' || character == '\r') continue;
    const std::uint8_t value = hex_value(character);
    if (value == 0xffU || count >= digits.size()) return false;
    digits[count++] = value;
  }
  if (count != digits.size()) return false;
  for (std::size_t index = 0; index < output.size(); ++index) {
    output[index] = static_cast<std::uint8_t>(
        (digits[index * 2] << 4U) | digits[index * 2 + 1]);
  }
  return true;
}

WireEncoder::WireEncoder(std::array<std::uint8_t, 16> session_id,
                         const SessionMetadata& metadata)
    : session_id_(session_id), metadata_(metadata) {
  if (all_zero(session_id_)) {
    throw std::invalid_argument("X5US v2 session ID is all zero");
  }
  if (all_zero(metadata_.boot_id)) {
    throw std::invalid_argument("X5US SESSION boot ID is all zero");
  }
  if (metadata_.producer_start_monotonic_ns == 0) {
    throw std::invalid_argument("X5US SESSION producer start time is zero");
  }
  if ((metadata_.camera_mask & ~0x0fU) != 0) {
    throw std::invalid_argument("invalid X5US camera mask");
  }
  if (metadata_.maximum_payload_size == 0 ||
      metadata_.maximum_payload_size > kMaximumPayload) {
    throw std::invalid_argument("invalid X5US maximum payload");
  }
  const bool image = (metadata_.capabilities & kCapabilityImage) != 0;
  const bool imu = (metadata_.capabilities & kCapabilityImu) != 0;
  const bool fsync =
      (metadata_.capabilities & kCapabilityFourCameraFsync) != 0;
  if (image != (metadata_.image_payload_version != 0) ||
      imu != (metadata_.imu_payload_version != 0) ||
      metadata_.image_payload_version > 2 ||
      metadata_.imu_payload_version > 3 ||
      (metadata_.image_payload_version == 2 &&
       (metadata_.capabilities & kCapabilityTimeMetadata) == 0) ||
      (metadata_.imu_payload_version == 3 &&
       (metadata_.capabilities & kCapabilityTimeMetadata) == 0) ||
      (metadata_.imu_payload_version < 3 && metadata_.image_payload_version < 2 &&
       (metadata_.capabilities & kCapabilityTimeMetadata) != 0)) {
    throw std::invalid_argument(
        "inconsistent or unsupported X5US SESSION payload versions");
  }
  if (image && metadata_.camera_mask == 0) {
    throw std::invalid_argument("image X5US SESSION has an empty camera mask");
  }
  if (fsync) {
    if (!image || metadata_.camera_mask != 0x0fU ||
        metadata_.group_tolerance_ns == 0) {
      throw std::invalid_argument("invalid four-camera FSYNC SESSION metadata");
    }
  } else if (metadata_.group_tolerance_ns != 0) {
    throw std::invalid_argument(
        "X5US SESSION group tolerance present without FSYNC capability");
  }
}

std::vector<std::uint8_t> WireEncoder::initial_session() {
  if (initial_emitted_) {
    throw std::logic_error("initial X5US session was already emitted");
  }
  return session(true);
}

std::vector<std::uint8_t> WireEncoder::periodic_session() {
  if (!initial_emitted_) {
    throw std::logic_error("periodic X5US session precedes initial session");
  }
  return session(false);
}

std::vector<std::uint8_t> WireEncoder::session(bool initial) {
  std::array<std::uint8_t, kSessionPayloadSize> payload{};
  orbvi::usb::store_le32(payload.data() + 0, 1);
  orbvi::usb::store_le32(payload.data() + 4, metadata_.capabilities);
  orbvi::usb::store_le64(payload.data() + 8, metadata_.generation);
  std::copy(metadata_.boot_id.begin(), metadata_.boot_id.end(),
            payload.begin() + 16);
  orbvi::usb::store_le64(payload.data() + 32,
                         metadata_.producer_start_monotonic_ns);
  orbvi::usb::store_le64(payload.data() + 40,
                         metadata_.group_tolerance_ns);
  orbvi::usb::store_le32(payload.data() + 48, metadata_.camera_mask);
  orbvi::usb::store_le32(payload.data() + 52,
                         metadata_.maximum_payload_size);
  orbvi::usb::store_le32(payload.data() + 56,
                         metadata_.image_payload_version);
  orbvi::usb::store_le32(payload.data() + 60,
                         metadata_.imu_payload_version);
  const std::uint64_t sequence = initial ? 0 : next_sequence_;
  auto encoded = record(kMessageSession,
                        initial ? kFlagSessionInitial : 0,
                        sequence, metadata_.producer_start_monotonic_ns,
                        payload.data(), payload.size());
  initial_emitted_ = true;
  next_sequence_ = sequence + 1U;
  return encoded;
}

std::vector<std::uint8_t> WireEncoder::image(const OwnedRawFrame& frame,
                                             std::uint32_t group_id) {
  const std::uint64_t sequence = next_sequence_;
  auto encoded = image_at_sequence(frame, group_id, sequence);
  commit_image_sequences(sequence, 1);
  return encoded;
}

std::vector<std::uint8_t> WireEncoder::image_at_sequence(
    const OwnedRawFrame& frame, std::uint32_t group_id,
    std::uint64_t sequence, const TimeSyncMetadata* time_sync_override) const {
  if (!initial_emitted_) throw std::logic_error("image precedes X5US session");
  if (frame.camera_id >= 4 ||
      (metadata_.camera_mask & (1U << frame.camera_id)) == 0) {
    throw std::invalid_argument("image camera is outside session mask");
  }
  if (frame.width == 0 || frame.height == 0 || frame.stride == 0 ||
      frame.width > 8192 || frame.height > 8192 || frame.stride > 65536) {
    throw std::invalid_argument("invalid image geometry");
  }
  const std::uint64_t expected =
      static_cast<std::uint64_t>(frame.stride) *
      (frame.height + (frame.pixel_format == RawPixelFormat::nv12 ? frame.height / 2U : 0U));
  if (expected != frame.pixels.size() || expected > kMaximumImageData) {
    throw std::invalid_argument("image bytes do not match stride times height");
  }
  std::uint64_t minimum_stride = 0;
  switch (frame.pixel_format) {
    case RawPixelFormat::raw10_le16_lsb:
    case RawPixelFormat::raw10_le16_msb:
      minimum_stride = static_cast<std::uint64_t>(frame.width) * 2U;
      break;
    case RawPixelFormat::raw10_mipi_packed:
      if ((frame.width % 4U) != 0) {
        throw std::invalid_argument("packed RAW10 width is not a multiple of four");
      }
      minimum_stride = static_cast<std::uint64_t>(frame.width / 4U) * 5U;
      break;
    case RawPixelFormat::nv12:
      if ((frame.width & 1U) || (frame.height & 1U) || (frame.stride & 1U) ||
          frame.color_filter != RawColorFilter::unknown) {
        throw std::invalid_argument("NV12 requires even dimensions/stride and unknown color filter");
      }
      minimum_stride = frame.width;
      break;
    case RawPixelFormat::raw8:
      minimum_stride = frame.width;
      break;
    default:
      throw std::invalid_argument("RAW layout was not established");
  }
  if (frame.stride < minimum_stride) {
    throw std::invalid_argument("image stride is shorter than one row");
  }
  if (frame.pixel_format != RawPixelFormat::nv12 && frame.color_filter == RawColorFilter::unknown) {
    throw std::invalid_argument("Bayer/color-filter order was not established");
  }

  std::vector<std::uint8_t> descriptor(orbvi::usb::image_descriptor_size(metadata_.image_payload_version));
  if (descriptor.empty()) throw std::logic_error("image payload disabled");
  auto* descriptor_data = descriptor.data();
  orbvi::usb::store_le32(descriptor_data + 0, metadata_.image_payload_version);
  orbvi::usb::store_le32(descriptor_data + 4, frame.camera_id);
  orbvi::usb::store_le32(descriptor_data + 8, frame.frame_id);
  orbvi::usb::store_le32(descriptor_data + 12, group_id);
  orbvi::usb::store_le32(descriptor_data + 16, frame.width);
  orbvi::usb::store_le32(descriptor_data + 20, frame.height);
  orbvi::usb::store_le32(descriptor_data + 24, frame.stride);
  orbvi::usb::store_le32(descriptor_data + 28,
                         static_cast<std::uint32_t>(frame.pixel_format));
  orbvi::usb::store_le32(descriptor_data + 32,
                         static_cast<std::uint32_t>(frame.pixels.size()));
  orbvi::usb::store_le32(descriptor_data + 36, kImageCrcFlags);
  orbvi::usb::store_le64(descriptor_data + 40,
                         frame.system_timestamp_ns);
  // This is the only CRC pass over the multi-megabyte pixel buffer. The
  // common payload CRC is derived below with GF(2) combination.
  const std::uint32_t data_crc = orbvi::usb::crc32_iso_hdlc(
      frame.pixels.data(), frame.pixels.size());
  orbvi::usb::store_le32(descriptor_data + 48, data_crc);
  orbvi::usb::store_le32(descriptor_data + 52, 0);
  orbvi::usb::store_le32(descriptor_data + 56,
                         static_cast<std::uint32_t>(frame.color_filter));
  if (static_cast<std::uint32_t>(frame.orientation) > 3)
    throw std::invalid_argument("unsupported stored image orientation");
  orbvi::usb::store_le32(descriptor_data + 60, static_cast<std::uint32_t>(frame.orientation));
  if (metadata_.image_payload_version == 2) {
    auto t = time_sync_override ? *time_sync_override : frame.time_sync;
    if (t.raw_timestamp_ns == 0) t.raw_timestamp_ns = frame.sensor_timestamp_ns;
    if (t.clock_domain == TimestampClockDomain::unknown) t.clock_domain = TimestampClockDomain::board_monotonic;
    if (zero_time_session(t.session_id)) t.session_id = session_id_;
    if (!valid_time_sync_metadata(t) || t.raw_timestamp_ns != frame.sensor_timestamp_ns || t.session_id != session_id_)
      throw std::invalid_argument("invalid image v2 time metadata");
    store_le16(descriptor_data + 64, t.version);
    descriptor[66] = static_cast<std::uint8_t>(t.state);
    descriptor[67] = static_cast<std::uint8_t>(t.clock_domain);
    descriptor[68] = static_cast<std::uint8_t>(t.source);
    orbvi::usb::store_le32(descriptor_data + 72, t.flags);
    orbvi::usb::store_le64(descriptor_data + 80, t.raw_timestamp_ns);
    orbvi::usb::store_le64(descriptor_data + 88, t.synchronized_timestamp_ns);
    orbvi::usb::store_le64(descriptor_data + 96, t.sync_generation);
    orbvi::usb::store_le32(descriptor_data + 104, t.sync_age_ms);
    orbvi::usb::store_le64(descriptor_data + 112, t.estimated_error_ns);
    std::copy(t.session_id.begin(), t.session_id.end(), descriptor.begin() + 120);
    orbvi::usb::store_le32(descriptor_data + 136, frame.exposure_duration_us);
    orbvi::usb::store_le32(descriptor_data + 140, frame.exposure_duration_valid ? 1U : 0U);
  }
  orbvi::usb::store_le32(
      descriptor_data + 52,
      orbvi::usb::crc32_iso_hdlc(descriptor.data(), descriptor.size()));

  const std::size_t payload_size = descriptor.size() + frame.pixels.size();
  if (payload_size > metadata_.maximum_payload_size ||
      payload_size > std::numeric_limits<std::uint32_t>::max()) {
    throw std::length_error("X5US payload exceeds session limit");
  }
  const std::uint32_t descriptor_wire_crc =
      orbvi::usb::crc32_iso_hdlc(descriptor.data(), descriptor.size());
  const std::uint32_t payload_crc = crc32_combine_iso_hdlc(
      descriptor_wire_crc, data_crc, frame.pixels.size());
  const auto header = make_header(
      session_id_, kMessageImage, 0, sequence,
      frame.sensor_timestamp_ns, static_cast<std::uint32_t>(payload_size),
      payload_crc);
  const std::array<ByteRange, 3> ranges{{
      {header.data(), header.size()},
      {descriptor.data(), descriptor.size()},
      {frame.pixels.data(), frame.pixels.size()},
  }};
  return encode_record_ranges(ranges.data(), ranges.size());
}

void WireEncoder::commit_image_sequences(std::uint64_t first_sequence,
                                         std::size_t count) {
  if (!initial_emitted_) {
    throw std::logic_error("image sequence commit precedes X5US session");
  }
  if (count == 0) {
    throw std::invalid_argument("empty X5US image sequence commit");
  }
  if (first_sequence != next_sequence_) {
    throw std::logic_error("stale X5US image sequence commit");
  }
  if (count > std::numeric_limits<std::uint64_t>::max() - next_sequence_) {
    throw std::length_error("X5US sequence exhausted");
  }
  next_sequence_ += static_cast<std::uint64_t>(count);
}

std::vector<std::uint8_t> WireEncoder::imu(const ImuSample& sample) {
  std::vector<std::uint8_t> output;
  imu(sample, output);
  return output;
}

void WireEncoder::imu(const ImuSample& sample,
                      std::vector<std::uint8_t>& output) {
  if (!initial_emitted_) throw std::logic_error("IMU precedes X5US session");
  if (sample.accel_timestamp_ns <= 0 || sample.gyro_timestamp_ns <= 0) {
    throw std::invalid_argument("IMU has no real sample timestamp");
  }
  for (float value : sample.accel_mps2) {
    if (!std::isfinite(value)) throw std::invalid_argument("non-finite accelerometer");
  }
  for (float value : sample.gyro_radps) {
    if (!std::isfinite(value)) throw std::invalid_argument("non-finite gyroscope");
  }
  if (!std::isfinite(sample.temperature_c)) {
    throw std::invalid_argument("non-finite IMU temperature");
  }
  if (sample.fsync_valid && sample.fsync_timestamp_ns <= 0) {
    throw std::invalid_argument("invalid IMU FSYNC timestamp");
  }

  const bool version3 = metadata_.imu_payload_version == 3;
  if (metadata_.imu_payload_version != 2 && !version3) {
    throw std::logic_error("board encoder requires IMU v2 or v3");
  }
  const std::size_t payload_size =
      version3 ? kImuV3PayloadSize : kImuV2PayloadSize;
  std::array<std::uint8_t, kImuV3PayloadSize> payload{};
  orbvi::usb::store_le32(payload.data() + 0,
                         metadata_.imu_payload_version);
  std::uint32_t status = kImuStatusPairValidated;
  if (sample.fsync_valid) status |= kImuStatusFsyncValid;
  orbvi::usb::store_le32(payload.data() + 4, status);
  for (std::size_t axis = 0; axis < 3; ++axis) {
    store_float(payload.data() + 8 + axis * 4, sample.accel_mps2[axis]);
    store_float(payload.data() + 20 + axis * 4, sample.gyro_radps[axis]);
  }
  store_float(payload.data() + 32, sample.temperature_c);
  orbvi::usb::store_le64(payload.data() + 40, sample.sample_sequence);
  orbvi::usb::store_le64(payload.data() + 48,
                         static_cast<std::uint64_t>(sample.accel_timestamp_ns));
  orbvi::usb::store_le64(payload.data() + 56,
                         static_cast<std::uint64_t>(sample.gyro_timestamp_ns));
  if (sample.fsync_valid) {
    orbvi::usb::store_le64(payload.data() + 64,
                           static_cast<std::uint64_t>(sample.fsync_timestamp_ns));
    orbvi::usb::store_le64(payload.data() + 72,
                           sample.sensor_timestamp_ticks);
    orbvi::usb::store_le32(payload.data() + 80, sample.fsync_sequence);
    orbvi::usb::store_le32(payload.data() + 84, sample.fsync_generation);
    store_le16(payload.data() + 88, sample.fsync_delta_ticks);
    payload[90] = sample.fsync_event;
  }
  const std::uint64_t timestamp = static_cast<std::uint64_t>(
      std::min(sample.accel_timestamp_ns, sample.gyro_timestamp_ns));
  const std::size_t crc_offset = version3 ? 164U : 92U;
  if (version3) {
    auto time_sync = sample.time_sync;
    if (time_sync.raw_timestamp_ns == 0) {
      time_sync.raw_timestamp_ns = timestamp;
    }
    if (time_sync.clock_domain == TimestampClockDomain::unknown) {
      time_sync.clock_domain = TimestampClockDomain::board_monotonic;
    }
    if (sample.fsync_valid) time_sync.flags |= kTimeImuFsyncValid;
    if (time_sync.session_id != session_id_ ||
        !valid_time_sync_metadata(time_sync) ||
        time_sync.raw_timestamp_ns != timestamp) {
      throw std::invalid_argument("invalid IMU v3 time metadata");
    }
    store_le16(payload.data() + 92, time_sync.version);
    payload[94] = static_cast<std::uint8_t>(time_sync.state);
    payload[95] = static_cast<std::uint8_t>(time_sync.clock_domain);
    payload[96] = static_cast<std::uint8_t>(time_sync.source);
    orbvi::usb::store_le32(payload.data() + 100, time_sync.flags);
    orbvi::usb::store_le64(payload.data() + 104,
                           time_sync.raw_timestamp_ns);
    orbvi::usb::store_le64(payload.data() + 112,
                           time_sync.synchronized_timestamp_ns);
    orbvi::usb::store_le64(payload.data() + 120,
                           time_sync.sync_generation);
    orbvi::usb::store_le32(payload.data() + 128, time_sync.sync_age_ms);
    orbvi::usb::store_le64(payload.data() + 136,
                           time_sync.estimated_error_ns);
    std::copy(time_sync.session_id.begin(), time_sync.session_id.end(),
              payload.begin() + 144);
  }
  orbvi::usb::store_le32(payload.data() + crc_offset,
                         orbvi::usb::crc32_iso_hdlc(payload.data(),
                                                   crc_offset));
  record(kMessageImu, 0, next_sequence_, timestamp, payload.data(),
         payload_size, output);
  ++next_sequence_;
}

std::vector<std::uint8_t> WireEncoder::command(const std::vector<std::uint8_t>& payload,
                                               std::uint64_t timestamp) {
  if (!initial_emitted_) throw std::logic_error("command precedes X5US session");
  if (payload.empty() || payload.size() > 556 ||
      next_sequence_ == std::numeric_limits<std::uint64_t>::max())
    throw std::invalid_argument("invalid command payload or exhausted sequence");
  auto bytes = record(0x80, 0, next_sequence_, timestamp, payload.data(), payload.size());
  ++next_sequence_;
  return bytes;
}

std::vector<std::uint8_t> WireEncoder::record(
    std::uint8_t type, std::uint8_t flags, std::uint64_t sequence,
    std::uint64_t timestamp_ns, const std::uint8_t* payload,
    std::size_t payload_size) const {
  std::vector<std::uint8_t> output;
  record(type, flags, sequence, timestamp_ns, payload, payload_size, output);
  return output;
}

void WireEncoder::record(std::uint8_t type, std::uint8_t flags,
                         std::uint64_t sequence, std::uint64_t timestamp_ns,
                         const std::uint8_t* payload,
                         std::size_t payload_size,
                         std::vector<std::uint8_t>& output) const {
  if (payload_size > metadata_.maximum_payload_size ||
      payload_size > std::numeric_limits<std::uint32_t>::max()) {
    throw std::length_error("X5US payload exceeds session limit");
  }
  if (payload_size != 0 && !payload) {
    throw std::invalid_argument("null X5US payload");
  }
  const auto header = make_header(
      session_id_, type, flags, sequence, timestamp_ns,
      static_cast<std::uint32_t>(payload_size),
      orbvi::usb::crc32_iso_hdlc(payload, payload_size));
  const std::array<ByteRange, 2> ranges{{
      {header.data(), header.size()},
      {payload, payload_size},
  }};
  encode_record_ranges(ranges.data(), ranges.size(), output);
}

}  // namespace orbvi::usb::board
