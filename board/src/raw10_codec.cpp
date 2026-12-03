#include "orbvi_usb/board/raw10_codec.hpp"

#include "orbvi_usb/raw10.hpp"

#include <limits>
#include <utility>

namespace orbvi::usb::board {
namespace {

static_assert(static_cast<std::uint32_t>(RawPixelFormat::raw10_le16_lsb) ==
              static_cast<std::uint32_t>(PixelFormat::raw10_le16));
static_assert(static_cast<std::uint32_t>(RawPixelFormat::raw10_mipi_packed) ==
              static_cast<std::uint32_t>(PixelFormat::raw10_mipi_packed));
static_assert(static_cast<std::uint32_t>(RawPixelFormat::raw8) ==
              static_cast<std::uint32_t>(PixelFormat::raw8));
static_assert(static_cast<std::uint32_t>(RawPixelFormat::raw10_le16_msb) ==
              static_cast<std::uint32_t>(PixelFormat::raw10_le16_msb));
static_assert(static_cast<std::uint32_t>(RawColorFilter::bggr) ==
              static_cast<std::uint32_t>(ColorFilter::bggr));

PixelFormat host_format(RawPixelFormat format) noexcept {
  return static_cast<PixelFormat>(static_cast<std::uint32_t>(format));
}

RawPixelFormat board_format(PixelFormat format) noexcept {
  return static_cast<RawPixelFormat>(static_cast<std::uint32_t>(format));
}

ColorFilter host_color_filter(RawColorFilter filter) noexcept {
  return static_cast<ColorFilter>(static_cast<std::uint32_t>(filter));
}

std::uint16_t load_le16(const std::uint8_t* bytes) noexcept {
  return static_cast<std::uint16_t>(bytes[0]) |
         static_cast<std::uint16_t>(
             static_cast<std::uint16_t>(bytes[1]) << 8U);
}

bool reject_noncanonical_group(std::uint16_t sample0,
                               std::uint16_t sample1,
                               std::uint16_t sample2,
                               std::uint16_t sample3,
                               std::uint32_t row,
                               std::uint32_t column,
                               std::string& error) {
  const std::uint16_t samples[] = {sample0, sample1, sample2, sample3};
  for (std::uint32_t index = 0; index < 4U; ++index) {
    if ((samples[index] & 0xfc00U) == 0) continue;
    error = "non-canonical RAW10 container bits during conversion at row=" +
            std::to_string(row) + " column=" +
            std::to_string(column + index) + " word=" +
            std::to_string(samples[index]);
    return true;
  }
  return false;
}

void pack_four_samples(std::uint16_t sample0, std::uint16_t sample1,
                       std::uint16_t sample2, std::uint16_t sample3,
                       std::uint8_t* destination) noexcept {
  destination[0] = static_cast<std::uint8_t>(sample0 >> 2U);
  destination[1] = static_cast<std::uint8_t>(sample1 >> 2U);
  destination[2] = static_cast<std::uint8_t>(sample2 >> 2U);
  destination[3] = static_cast<std::uint8_t>(sample3 >> 2U);
  destination[4] = static_cast<std::uint8_t>(
      (sample0 & 0x03U) | ((sample1 & 0x03U) << 2U) |
      ((sample2 & 0x03U) << 4U) | ((sample3 & 0x03U) << 6U));
}

}  // namespace

bool convert_raw10_frame(const OwnedRawFrame& input,
                         RawPixelFormat target_format,
                         std::uint32_t target_stride,
                         OwnedRawFrame& output, std::string& error) {
  const Raw10ImageView source{
      input.pixels.data(), input.pixels.size(), input.width, input.height,
      input.stride, host_format(input.pixel_format),
      host_color_filter(input.color_filter), ImageOrientation::native};
  Raw10Image converted;
  if (!convert_raw10(source, host_format(target_format), target_stride,
                     converted, error)) {
    return false;
  }

  OwnedRawFrame candidate;
  candidate.camera_id = input.camera_id;
  candidate.frame_id = input.frame_id;
  candidate.width = converted.width;
  candidate.height = converted.height;
  candidate.stride = converted.stride;
  candidate.pixel_format = board_format(converted.pixel_format);
  candidate.color_filter = input.color_filter;
  candidate.sensor_timestamp_ns = input.sensor_timestamp_ns;
  candidate.system_timestamp_ns = input.system_timestamp_ns;
  candidate.time_sync = input.time_sync;
  candidate.exposure_duration_us = input.exposure_duration_us;
  candidate.exposure_duration_valid = input.exposure_duration_valid;
  candidate.exposure_lines = input.exposure_lines;
  candidate.pixels = std::move(converted.data);
  output = std::move(candidate);
  error.clear();
  return true;
}

bool pack_x5_raw10_frame(const OwnedRawFrame& input, OwnedRawFrame& output,
                         X5FrameIdCarrierResult& carrier,
                         std::string& error) {
  carrier = X5FrameIdCarrierResult{};
  if (input.pixel_format != RawPixelFormat::raw10_le16_lsb) {
    error = "X5 frame-ID carrier packing requires RAW10_LE16_LSB input";
    return false;
  }
  if (static_cast<std::uint32_t>(input.color_filter) >
      static_cast<std::uint32_t>(RawColorFilter::bggr)) {
    error = "invalid RAW10 color filter";
    return false;
  }
  if (input.width == 0 || input.width > 8192) {
    error = "invalid RAW10 width";
    return false;
  }
  if ((input.width % 4U) != 0) {
    error = "MIPI packed RAW10 width is not divisible by four";
    return false;
  }
  const std::size_t input_active_row_bytes =
      static_cast<std::size_t>(input.width) * 2U;
  if (input.height == 0 || input.height > 8192 || input.stride == 0 ||
      input.stride > 65536) {
    error = "invalid RAW10 height or stride";
    return false;
  }
  if (input.stride < input_active_row_bytes) {
    error = "RAW10 stride is shorter than the active row";
    return false;
  }
  const std::uint64_t input_byte_count =
      static_cast<std::uint64_t>(input.stride) * input.height;
  if (input_byte_count > kMaxImageDataSize ||
      input_byte_count != input.pixels.size()) {
    error = "RAW10 buffer size does not equal stride times height";
    return false;
  }

  const std::uint16_t word = load_le16(input.pixels.data());
  const std::uint16_t expected = static_cast<std::uint16_t>(input.frame_id);
  if (word != expected) {
    carrier.mismatch = true;
    error = "X5 frame-ID carrier mismatch at row=0 column=0: word=" +
            std::to_string(word) + " expected_uint16_frame_id=" +
            std::to_string(expected) + " frame_id=" +
            std::to_string(input.frame_id);
    return false;
  }
  carrier.verified = true;
  carrier.normalized = (word & 0xfc00U) != 0;

  const std::size_t packed_stride =
      static_cast<std::size_t>(input.width / 4U) * 5U;
  const std::uint64_t packed_byte_count =
      static_cast<std::uint64_t>(packed_stride) * input.height;
  if (packed_byte_count > kMaxImageDataSize ||
      packed_stride > std::numeric_limits<std::uint32_t>::max()) {
    error = "target RAW10 image exceeds the X5US image limit";
    return false;
  }

  OwnedRawFrame candidate;
  candidate.camera_id = input.camera_id;
  candidate.frame_id = input.frame_id;
  candidate.width = input.width;
  candidate.height = input.height;
  candidate.stride = static_cast<std::uint32_t>(packed_stride);
  candidate.pixel_format = RawPixelFormat::raw10_mipi_packed;
  candidate.color_filter = input.color_filter;
  candidate.sensor_timestamp_ns = input.sensor_timestamp_ns;
  candidate.system_timestamp_ns = input.system_timestamp_ns;
  candidate.time_sync = input.time_sync;
  candidate.exposure_duration_us = input.exposure_duration_us;
  candidate.exposure_duration_valid = input.exposure_duration_valid;
  candidate.exposure_lines = input.exposure_lines;
  candidate.pixels.assign(static_cast<std::size_t>(packed_byte_count), 0);

  for (std::uint32_t row = 0; row < input.height; ++row) {
    const std::uint8_t* source =
        input.pixels.data() + static_cast<std::size_t>(row) * input.stride;
    std::uint8_t* destination =
        candidate.pixels.data() + static_cast<std::size_t>(row) * packed_stride;
    std::uint32_t column = 0;

    // VIN owns exactly the first source word.  Handle it once, outside the
    // active-pixel loop, so every subsequent four-pixel group follows the
    // same strict canonical-container path without a per-pixel carrier test.
    if (row == 0) {
      const std::uint16_t sample0 = static_cast<std::uint16_t>(word & 0x03ffU);
      const std::uint16_t sample1 = load_le16(source + 2U);
      const std::uint16_t sample2 = load_le16(source + 4U);
      const std::uint16_t sample3 = load_le16(source + 6U);
      if (((sample1 | sample2 | sample3) & 0xfc00U) != 0 &&
          reject_noncanonical_group(0, sample1, sample2, sample3, row,
                                    column, error)) {
        return false;
      }
      pack_four_samples(sample0, sample1, sample2, sample3, destination);
      source += 8U;
      destination += 5U;
      column = 4U;
    }

    for (; column < input.width; column += 4U) {
      const std::uint16_t sample0 = load_le16(source);
      const std::uint16_t sample1 = load_le16(source + 2U);
      const std::uint16_t sample2 = load_le16(source + 4U);
      const std::uint16_t sample3 = load_le16(source + 6U);
      if (((sample0 | sample1 | sample2 | sample3) & 0xfc00U) != 0 &&
          reject_noncanonical_group(sample0, sample1, sample2, sample3, row,
                                    column, error)) {
        return false;
      }
      pack_four_samples(sample0, sample1, sample2, sample3, destination);
      source += 8U;
      destination += 5U;
    }
  }

  output = std::move(candidate);
  error.clear();
  return true;
}

bool pack_raw10_group(const RawFrameGroup& input, RawFrameGroup& output,
                      std::string& error) {
  if (input.camera_mask == 0 || (input.camera_mask & ~0x0fU) != 0) {
    error = "invalid RAW10 group camera mask";
    return false;
  }
  RawFrameGroup candidate;
  candidate.group_id = input.group_id;
  candidate.camera_mask = input.camera_mask;
  candidate.max_skew_ns = input.max_skew_ns;
  for (std::size_t camera = 0; camera < input.frames.size(); ++camera) {
    if ((input.camera_mask & (1U << camera)) == 0) continue;
    if (input.frames[camera].camera_id != camera) {
      error = "RAW10 group camera identity mismatch";
      return false;
    }
    if (!convert_raw10_frame(input.frames[camera],
                             RawPixelFormat::raw10_mipi_packed, 0,
                             candidate.frames[camera], error)) {
      return false;
    }
  }
  output = std::move(candidate);
  error.clear();
  return true;
}

}  // namespace orbvi::usb::board
