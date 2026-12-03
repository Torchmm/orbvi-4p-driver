#include "orbvi_usb/raw10.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <limits>
#include <utility>

namespace orbvi::usb {
namespace {

std::uint16_t load_le16(const std::uint8_t* bytes) noexcept {
  return static_cast<std::uint16_t>(bytes[0]) |
         static_cast<std::uint16_t>(
             static_cast<std::uint16_t>(bytes[1]) << 8U);
}

void store_le16(std::uint8_t* bytes, std::uint16_t value) noexcept {
  bytes[0] = static_cast<std::uint8_t>(value);
  bytes[1] = static_cast<std::uint8_t>(value >> 8U);
}

bool valid_metadata(const Raw10ImageView& image, std::string& error) {
  if (static_cast<std::uint32_t>(image.color_filter) >
      static_cast<std::uint32_t>(ColorFilter::bggr)) {
    error = "invalid RAW10 color filter";
    return false;
  }
  if (static_cast<std::uint32_t>(image.orientation) >
      static_cast<std::uint32_t>(ImageOrientation::rotate_270_cw)) {
    error = "invalid RAW10 orientation";
    return false;
  }
  return true;
}

bool validate_geometry(const Raw10ImageView& image,
                       std::size_t active_row_bytes,
                       std::string& error) {
  if (!image.data) {
    error = "null RAW10 data";
    return false;
  }
  if (image.height == 0 || image.height > 8192 || image.stride == 0 ||
      image.stride > 65536) {
    error = "invalid RAW10 height or stride";
    return false;
  }
  if (image.stride < active_row_bytes) {
    error = "RAW10 stride is shorter than the active row";
    return false;
  }
  const std::uint64_t expected_size =
      static_cast<std::uint64_t>(image.stride) * image.height;
  if (expected_size > kMaxImageDataSize || expected_size != image.size) {
    error = "RAW10 buffer size does not equal stride times height";
    return false;
  }
  return valid_metadata(image, error);
}

Raw10Alignment classify_alignment(
    const Raw10ValidationReport& report) noexcept {
  const bool low_possible = report.low_alignment_violations == 0;
  const bool high_possible = report.high_alignment_violations == 0;
  if (low_possible && !high_possible) return Raw10Alignment::low_10_bits;
  if (high_possible && !low_possible) return Raw10Alignment::high_10_bits;
  if (low_possible && high_possible) return Raw10Alignment::ambiguous;
  return Raw10Alignment::invalid;
}

void inspect_padding(const Raw10ImageView& image,
                     Raw10ValidationReport& report) noexcept {
  const std::size_t padding = image.stride - report.active_row_bytes;
  report.padding_bytes = static_cast<std::uint64_t>(padding) * image.height;
  for (std::uint32_t row = 0; row < image.height; ++row) {
    const std::uint8_t* begin = image.data +
                                static_cast<std::size_t>(row) * image.stride +
                                report.active_row_bytes;
    for (std::size_t index = 0; index < padding; ++index) {
      if (begin[index] != 0) ++report.nonzero_padding_bytes;
    }
  }
}

std::uint16_t unpack_mipi_sample(const std::uint8_t* group,
                                 unsigned index) noexcept {
  return static_cast<std::uint16_t>(
      (static_cast<std::uint16_t>(group[index]) << 2U) |
      ((group[4] >> (index * 2U)) & 0x03U));
}

void update_sample_range(Raw10ValidationReport& report,
                         std::uint16_t sample, bool first) noexcept {
  if (first) {
    report.minimum_sample = sample;
    report.maximum_sample = sample;
  } else {
    report.minimum_sample = std::min(report.minimum_sample, sample);
    report.maximum_sample = std::max(report.maximum_sample, sample);
  }
}

enum class BayerColor : std::uint8_t { red, green, blue };

bool color_filter_matrix(ColorFilter filter,
                         std::array<BayerColor, 4>& matrix) noexcept {
  constexpr BayerColor r = BayerColor::red;
  constexpr BayerColor g = BayerColor::green;
  constexpr BayerColor b = BayerColor::blue;
  switch (filter) {
    case ColorFilter::rggb:
      matrix = {r, g, g, b};
      return true;
    case ColorFilter::grbg:
      matrix = {g, r, b, g};
      return true;
    case ColorFilter::gbrg:
      matrix = {g, b, r, g};
      return true;
    case ColorFilter::bggr:
      matrix = {b, g, g, r};
      return true;
    default:
      return false;
  }
}

ColorFilter matrix_color_filter(
    const std::array<BayerColor, 4>& matrix) noexcept {
  std::array<BayerColor, 4> candidate{};
  for (ColorFilter filter : {ColorFilter::rggb, ColorFilter::grbg,
                             ColorFilter::gbrg, ColorFilter::bggr}) {
    (void)color_filter_matrix(filter, candidate);
    if (candidate == matrix) return filter;
  }
  return ColorFilter::unknown;
}

}  // namespace

bool raw10_active_row_bytes(std::uint32_t width, PixelFormat format,
                            std::size_t& bytes, std::string& error) {
  bytes = 0;
  if (width == 0 || width > 8192) {
    error = "invalid RAW10 width";
    return false;
  }
  switch (format) {
    case PixelFormat::raw10_le16:
    case PixelFormat::raw10_le16_msb:
      bytes = static_cast<std::size_t>(width) * 2U;
      break;
    case PixelFormat::raw10_mipi_packed:
      if ((width % 4U) != 0) {
        error = "MIPI packed RAW10 width is not divisible by four";
        return false;
      }
      bytes = static_cast<std::size_t>(width / 4U) * 5U;
      break;
    case PixelFormat::nv12:
      error = "NV12 is not accepted by the RAW10 toolchain";
      return false;
    case PixelFormat::raw8:
      error = "RAW8 is lossy and is not accepted by the RAW10 toolchain";
      return false;
    case PixelFormat::unknown:
      error = "unknown RAW10 pixel format";
      return false;
  }
  error.clear();
  return true;
}

bool validate_raw10_image(const Raw10ImageView& image,
                          const Raw10ValidationOptions& options,
                          Raw10ValidationReport& report,
                          std::string& error) {
  report = Raw10ValidationReport{};
  if (!raw10_active_row_bytes(image.width, image.pixel_format,
                              report.active_row_bytes, error) ||
      !validate_geometry(image, report.active_row_bytes, error)) {
    return false;
  }
  report.active_pixels =
      static_cast<std::uint64_t>(image.width) * image.height;
  report.data_crc32 = crc32_iso_hdlc(image.data, image.size);
  inspect_padding(image, report);

  bool first_sample = true;
  if (image.pixel_format == PixelFormat::raw10_le16 ||
      image.pixel_format == PixelFormat::raw10_le16_msb) {
    report.minimum_container_word = std::numeric_limits<std::uint16_t>::max();
    for (std::uint32_t row = 0; row < image.height; ++row) {
      const std::uint8_t* source =
          image.data + static_cast<std::size_t>(row) * image.stride;
      for (std::uint32_t column = 0; column < image.width; ++column) {
        const std::uint16_t word = load_le16(source + column * 2U);
        if ((word & 0xfc00U) != 0) ++report.low_alignment_violations;
        if ((word & 0x003fU) != 0) ++report.high_alignment_violations;
        report.minimum_container_word =
            std::min(report.minimum_container_word, word);
        report.maximum_container_word =
            std::max(report.maximum_container_word, word);
        const std::uint16_t sample =
            image.pixel_format == PixelFormat::raw10_le16
                ? static_cast<std::uint16_t>(word & 0x03ffU)
                : static_cast<std::uint16_t>(word >> 6U);
        update_sample_range(report, sample, first_sample);
        first_sample = false;
      }
    }
    report.detected_alignment = classify_alignment(report);
  } else {
    for (std::uint32_t row = 0; row < image.height; ++row) {
      const std::uint8_t* source =
          image.data + static_cast<std::size_t>(row) * image.stride;
      for (std::uint32_t column = 0; column < image.width; column += 4U) {
        const std::uint8_t* group = source + (column / 4U) * 5U;
        for (unsigned index = 0; index < 4; ++index) {
          update_sample_range(report, unpack_mipi_sample(group, index),
                              first_sample);
          first_sample = false;
        }
      }
    }
  }

  if (options.require_canonical_container_bits) {
    if (image.pixel_format == PixelFormat::raw10_le16 &&
        report.low_alignment_violations != 0) {
      error = "RAW10_LE16 has non-zero bits above bit 9";
      return false;
    }
    if (image.pixel_format == PixelFormat::raw10_le16_msb &&
        report.high_alignment_violations != 0) {
      error = "RAW10_LE16_MSB has non-zero bits below bit 6";
      return false;
    }
  }
  if (options.require_zero_padding && report.nonzero_padding_bytes != 0) {
    error = "RAW10 row padding is not zero";
    return false;
  }
  error.clear();
  return true;
}

bool detect_raw10_le16_alignment(
    const std::uint8_t* data, std::size_t size, std::uint32_t width,
    std::uint32_t height, std::uint32_t stride, bool require_zero_padding,
    Raw10ValidationReport& report, std::string& error) {
  const Raw10ImageView image{data,
                             size,
                             width,
                             height,
                             stride,
                             PixelFormat::raw10_le16,
                             ColorFilter::unknown,
                             ImageOrientation::native};
  Raw10ValidationOptions options;
  options.require_zero_padding = require_zero_padding;
  options.require_canonical_container_bits = false;
  if (!validate_raw10_image(image, options, report, error)) return false;
  if (report.detected_alignment == Raw10Alignment::high_10_bits) {
    report.minimum_sample =
        static_cast<std::uint16_t>(report.minimum_container_word >> 6U);
    report.maximum_sample =
        static_cast<std::uint16_t>(report.maximum_container_word >> 6U);
  } else if (report.detected_alignment == Raw10Alignment::invalid) {
    report.minimum_sample = 0;
    report.maximum_sample = 0;
  }
  return true;
}

bool decode_raw10_samples(const Raw10ImageView& image,
                          std::vector<std::uint16_t>& samples,
                          std::string& error) {
  Raw10ValidationOptions options;
  options.require_zero_padding = false;
  Raw10ValidationReport report;
  if (!validate_raw10_image(image, options, report, error)) {
    samples.clear();
    return false;
  }

  samples.clear();
  samples.reserve(static_cast<std::size_t>(report.active_pixels));
  for (std::uint32_t row = 0; row < image.height; ++row) {
    const std::uint8_t* source =
        image.data + static_cast<std::size_t>(row) * image.stride;
    if (image.pixel_format == PixelFormat::raw10_le16 ||
        image.pixel_format == PixelFormat::raw10_le16_msb) {
      for (std::uint32_t column = 0; column < image.width; ++column) {
        const std::uint16_t word = load_le16(source + column * 2U);
        samples.push_back(image.pixel_format == PixelFormat::raw10_le16
                              ? static_cast<std::uint16_t>(word)
                              : static_cast<std::uint16_t>(word >> 6U));
      }
    } else {
      for (std::uint32_t column = 0; column < image.width; column += 4U) {
        const std::uint8_t* group = source + (column / 4U) * 5U;
        for (unsigned index = 0; index < 4; ++index) {
          samples.push_back(unpack_mipi_sample(group, index));
        }
      }
    }
  }
  error.clear();
  return true;
}

bool encode_raw10_samples(const std::vector<std::uint16_t>& samples,
                          std::uint32_t width, std::uint32_t height,
                          PixelFormat target_format,
                          std::uint32_t target_stride,
                          ColorFilter color_filter,
                          ImageOrientation orientation, Raw10Image& output,
                          std::string& error) {
  std::size_t active_row_bytes = 0;
  if (!raw10_active_row_bytes(width, target_format, active_row_bytes, error)) {
    return false;
  }
  if (height == 0 || height > 8192) {
    error = "invalid RAW10 height";
    return false;
  }
  const std::uint64_t sample_count =
      static_cast<std::uint64_t>(width) * height;
  if (sample_count != samples.size()) {
    error = "RAW10 sample count does not equal width times height";
    return false;
  }
  const std::size_t stride =
      target_stride == 0 ? active_row_bytes : target_stride;
  if (stride < active_row_bytes || stride > 65536) {
    error = "invalid target RAW10 stride";
    return false;
  }
  const std::uint64_t byte_count =
      static_cast<std::uint64_t>(stride) * height;
  if (byte_count > kMaxImageDataSize) {
    error = "target RAW10 image exceeds the X5US image limit";
    return false;
  }
  const Raw10ImageView metadata{nullptr, 0, width, height,
                                static_cast<std::uint32_t>(stride),
                                target_format, color_filter, orientation};
  if (!valid_metadata(metadata, error)) return false;
  if (std::any_of(samples.begin(), samples.end(),
                  [](std::uint16_t value) { return value > 1023U; })) {
    error = "RAW10 sample is greater than 1023";
    return false;
  }

  Raw10Image encoded;
  encoded.data.assign(static_cast<std::size_t>(byte_count), 0);
  encoded.width = width;
  encoded.height = height;
  encoded.stride = static_cast<std::uint32_t>(stride);
  encoded.pixel_format = target_format;
  encoded.color_filter = color_filter;
  encoded.orientation = orientation;
  for (std::uint32_t row = 0; row < height; ++row) {
    std::uint8_t* destination =
        encoded.data.data() + static_cast<std::size_t>(row) * stride;
    const std::size_t row_offset = static_cast<std::size_t>(row) * width;
    if (target_format == PixelFormat::raw10_le16 ||
        target_format == PixelFormat::raw10_le16_msb) {
      for (std::uint32_t column = 0; column < width; ++column) {
        const std::uint16_t sample = samples[row_offset + column];
        store_le16(destination + column * 2U,
                   target_format == PixelFormat::raw10_le16
                       ? sample
                       : static_cast<std::uint16_t>(sample << 6U));
      }
    } else {
      for (std::uint32_t column = 0; column < width; column += 4U) {
        std::uint8_t* group = destination + (column / 4U) * 5U;
        std::uint8_t low_bits = 0;
        for (unsigned index = 0; index < 4; ++index) {
          const std::uint16_t sample = samples[row_offset + column + index];
          group[index] = static_cast<std::uint8_t>(sample >> 2U);
          low_bits = static_cast<std::uint8_t>(
              low_bits | ((sample & 0x03U) << (index * 2U)));
        }
        group[4] = low_bits;
      }
    }
  }
  output = std::move(encoded);
  error.clear();
  return true;
}

bool convert_raw10(const Raw10ImageView& input, PixelFormat target_format,
                   std::uint32_t target_stride, Raw10Image& output,
                   std::string& error) {
  std::size_t input_active_row_bytes = 0;
  if (!raw10_active_row_bytes(input.width, input.pixel_format,
                              input_active_row_bytes, error) ||
      !validate_geometry(input, input_active_row_bytes, error)) {
    return false;
  }
  std::size_t output_active_row_bytes = 0;
  if (!raw10_active_row_bytes(input.width, target_format,
                              output_active_row_bytes, error)) {
    return false;
  }
  const std::size_t stride =
      target_stride == 0 ? output_active_row_bytes : target_stride;
  if (stride < output_active_row_bytes || stride > 65536) {
    error = "invalid target RAW10 stride";
    return false;
  }
  const std::uint64_t byte_count =
      static_cast<std::uint64_t>(stride) * input.height;
  if (byte_count > kMaxImageDataSize) {
    error = "target RAW10 image exceeds the X5US image limit";
    return false;
  }

  Raw10Image converted;
  converted.data.assign(static_cast<std::size_t>(byte_count), 0);
  converted.width = input.width;
  converted.height = input.height;
  converted.stride = static_cast<std::uint32_t>(stride);
  converted.pixel_format = target_format;
  converted.color_filter = input.color_filter;
  converted.orientation = input.orientation;

  for (std::uint32_t row = 0; row < input.height; ++row) {
    const std::uint8_t* source =
        input.data + static_cast<std::size_t>(row) * input.stride;
    std::uint8_t* destination =
        converted.data.data() + static_cast<std::size_t>(row) * stride;
    if (input.pixel_format == PixelFormat::raw10_mipi_packed) {
      if (target_format == PixelFormat::raw10_mipi_packed) {
        std::memcpy(destination, source, input_active_row_bytes);
        continue;
      }
      for (std::uint32_t column = 0; column < input.width; column += 4U) {
        const std::uint8_t* group = source + (column / 4U) * 5U;
        for (unsigned index = 0; index < 4; ++index) {
          const std::uint16_t sample = unpack_mipi_sample(group, index);
          store_le16(destination + (column + index) * 2U,
                     target_format == PixelFormat::raw10_le16
                         ? sample
                         : static_cast<std::uint16_t>(sample << 6U));
        }
      }
      continue;
    }

    if (target_format == PixelFormat::raw10_mipi_packed) {
      for (std::uint32_t column = 0; column < input.width; column += 4U) {
        std::uint8_t* group = destination + (column / 4U) * 5U;
        std::uint8_t low_bits = 0;
        for (unsigned index = 0; index < 4; ++index) {
          const std::uint16_t word =
              load_le16(source + (column + index) * 2U);
          if ((input.pixel_format == PixelFormat::raw10_le16 &&
               (word & 0xfc00U) != 0) ||
              (input.pixel_format == PixelFormat::raw10_le16_msb &&
               (word & 0x003fU) != 0)) {
            error =
                "non-canonical RAW10 container bits during conversion at row=" +
                std::to_string(row) + " column=" +
                std::to_string(column + index) + " word=" +
                std::to_string(word);
            return false;
          }
          const std::uint16_t sample =
              input.pixel_format == PixelFormat::raw10_le16
                  ? word
                  : static_cast<std::uint16_t>(word >> 6U);
          group[index] = static_cast<std::uint8_t>(sample >> 2U);
          low_bits = static_cast<std::uint8_t>(
              low_bits | ((sample & 0x03U) << (index * 2U)));
        }
        group[4] = low_bits;
      }
      continue;
    }

    for (std::uint32_t column = 0; column < input.width; ++column) {
      const std::uint16_t word = load_le16(source + column * 2U);
      if ((input.pixel_format == PixelFormat::raw10_le16 &&
           (word & 0xfc00U) != 0) ||
          (input.pixel_format == PixelFormat::raw10_le16_msb &&
           (word & 0x003fU) != 0)) {
        error =
            "non-canonical RAW10 container bits during conversion at row=" +
            std::to_string(row) + " column=" + std::to_string(column) +
            " word=" + std::to_string(word);
        return false;
      }
      const std::uint16_t sample =
          input.pixel_format == PixelFormat::raw10_le16
              ? word
              : static_cast<std::uint16_t>(word >> 6U);
      store_le16(destination + column * 2U,
                 target_format == PixelFormat::raw10_le16
                     ? sample
                     : static_cast<std::uint16_t>(sample << 6U));
    }
  }
  output = std::move(converted);
  error.clear();
  return true;
}

bool rotate_raw10_90(const Raw10ImageView& input, Raw10Rotation rotation,
                     PixelFormat target_format,
                     std::uint32_t target_stride, Raw10Image& output,
                     std::string& error) {
  if (rotation != Raw10Rotation::clockwise_90 &&
      rotation != Raw10Rotation::counterclockwise_90) {
    error = "invalid RAW10 rotation";
    return false;
  }
  std::vector<std::uint16_t> source;
  if (!decode_raw10_samples(input, source, error)) return false;
  const std::uint32_t rotated_width = input.height;
  const std::uint32_t rotated_height = input.width;
  std::vector<std::uint16_t> rotated(source.size());
  for (std::uint32_t y = 0; y < input.height; ++y) {
    for (std::uint32_t x = 0; x < input.width; ++x) {
      std::uint32_t output_x = 0;
      std::uint32_t output_y = 0;
      if (rotation == Raw10Rotation::clockwise_90) {
        output_x = input.height - 1U - y;
        output_y = x;
      } else {
        output_x = y;
        output_y = input.width - 1U - x;
      }
      rotated[static_cast<std::size_t>(output_y) * rotated_width + output_x] =
          source[static_cast<std::size_t>(y) * input.width + x];
    }
  }
  return encode_raw10_samples(
      rotated, rotated_width, rotated_height, target_format, target_stride,
      rotate_color_filter_90(input.color_filter, input.width, input.height,
                             rotation),
      rotate_orientation_90(input.orientation, rotation), output, error);
}

ColorFilter rotate_color_filter_90(ColorFilter input,
                                   std::uint32_t source_width,
                                   std::uint32_t source_height,
                                   Raw10Rotation rotation) noexcept {
  if (input == ColorFilter::unknown || input == ColorFilter::mono) return input;
  if (source_width == 0 || source_height == 0) return ColorFilter::unknown;
  std::array<BayerColor, 4> source{};
  if (!color_filter_matrix(input, source)) return ColorFilter::unknown;
  std::array<BayerColor, 4> destination{};
  for (unsigned output_y = 0; output_y < 2; ++output_y) {
    for (unsigned output_x = 0; output_x < 2; ++output_x) {
      unsigned source_y = 0;
      unsigned source_x = 0;
      if (rotation == Raw10Rotation::clockwise_90) {
        source_y = ((source_height - 1U) & 1U) ^ output_x;
        source_x = output_y;
      } else {
        source_y = output_x;
        source_x = ((source_width - 1U) & 1U) ^ output_y;
      }
      destination[output_y * 2U + output_x] =
          source[source_y * 2U + source_x];
    }
  }
  return matrix_color_filter(destination);
}

ImageOrientation rotate_orientation_90(ImageOrientation input,
                                       Raw10Rotation rotation) noexcept {
  const std::uint32_t value = static_cast<std::uint32_t>(input);
  if (value > static_cast<std::uint32_t>(ImageOrientation::rotate_270_cw)) {
    return ImageOrientation::native;
  }
  const std::uint32_t increment =
      rotation == Raw10Rotation::clockwise_90 ? 1U : 3U;
  return static_cast<ImageOrientation>((value + increment) & 3U);
}

const char* to_string(Raw10Alignment alignment) noexcept {
  switch (alignment) {
    case Raw10Alignment::not_applicable:
      return "not_applicable";
    case Raw10Alignment::low_10_bits:
      return "low_10_bits";
    case Raw10Alignment::high_10_bits:
      return "high_10_bits";
    case Raw10Alignment::ambiguous:
      return "ambiguous";
    case Raw10Alignment::invalid:
      return "invalid";
  }
  return "invalid";
}

}  // namespace orbvi::usb
