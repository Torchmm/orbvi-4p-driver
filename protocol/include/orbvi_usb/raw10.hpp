#pragma once

#include "orbvi_usb/protocol.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace orbvi::usb {

enum class Raw10Alignment {
  not_applicable,
  low_10_bits,
  high_10_bits,
  ambiguous,
  invalid,
};

enum class Raw10Rotation {
  clockwise_90,
  counterclockwise_90,
};

struct Raw10ImageView {
  const std::uint8_t* data = nullptr;
  std::size_t size = 0;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  std::uint32_t stride = 0;
  PixelFormat pixel_format = PixelFormat::unknown;
  ColorFilter color_filter = ColorFilter::unknown;
  ImageOrientation orientation = ImageOrientation::native;
};

struct Raw10Image {
  std::vector<std::uint8_t> data;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  std::uint32_t stride = 0;
  PixelFormat pixel_format = PixelFormat::unknown;
  ColorFilter color_filter = ColorFilter::unknown;
  ImageOrientation orientation = ImageOrientation::native;

  [[nodiscard]] Raw10ImageView view() const noexcept {
    return Raw10ImageView{data.data(), data.size(), width, height, stride,
                          pixel_format, color_filter, orientation};
  }
};

struct Raw10ValidationOptions {
  // X5US includes row padding in data_size and CRC. Requiring zero padding
  // detects stale-memory disclosure and makes byte-for-byte round trips
  // deterministic. Tools may disable this only to inspect legacy captures.
  bool require_zero_padding = true;
  // Reject non-zero unused bits in either 16-bit container representation.
  bool require_canonical_container_bits = true;
};

struct Raw10ValidationReport {
  std::size_t active_row_bytes = 0;
  std::uint64_t active_pixels = 0;
  std::uint64_t padding_bytes = 0;
  std::uint64_t nonzero_padding_bytes = 0;
  std::uint64_t low_alignment_violations = 0;
  std::uint64_t high_alignment_violations = 0;
  std::uint16_t minimum_container_word = 0;
  std::uint16_t maximum_container_word = 0;
  std::uint16_t minimum_sample = 0;
  std::uint16_t maximum_sample = 0;
  std::uint32_t data_crc32 = 0;
  Raw10Alignment detected_alignment = Raw10Alignment::not_applicable;
};

// Returns the number of active bytes in one row for a RAW10 format. RAW8, NV12
// and unknown formats are rejected; no API in this library silently discards two
// RAW10 bits.
bool raw10_active_row_bytes(std::uint32_t width, PixelFormat format,
                            std::size_t& bytes, std::string& error);

// Validate geometry, exact stride*height buffer size, unused container bits,
// and (by default) zero row padding. The CRC covers every byte, including row
// padding, exactly as X5US image descriptors do.
bool validate_raw10_image(const Raw10ImageView& image,
                          const Raw10ValidationOptions& options,
                          Raw10ValidationReport& report,
                          std::string& error);

// Detect whether an otherwise-untyped little-endian 16-bit RAW10 container
// stores samples in bits [9:0] or [15:6]. Ambiguous and invalid evidence are
// reported as successful inspection results; callers decide whether either is
// acceptable. Geometry and buffer size errors still return false.
bool detect_raw10_le16_alignment(
    const std::uint8_t* data, std::size_t size, std::uint32_t width,
    std::uint32_t height, std::uint32_t stride, bool require_zero_padding,
    Raw10ValidationReport& report, std::string& error);

// Decode active pixels in row-major order. Padding is ignored, but the input
// format and 16-bit unused bits must be canonical.
bool decode_raw10_samples(const Raw10ImageView& image,
                          std::vector<std::uint16_t>& samples,
                          std::string& error);

// Encode row-major 10-bit samples. target_stride==0 selects the tight active
// row size. Explicit larger strides are deterministically zero-filled.
bool encode_raw10_samples(const std::vector<std::uint16_t>& samples,
                          std::uint32_t width, std::uint32_t height,
                          PixelFormat target_format,
                          std::uint32_t target_stride,
                          ColorFilter color_filter,
                          ImageOrientation orientation, Raw10Image& output,
                          std::string& error);

// Losslessly convert active samples among the two 16-bit containers and MIPI
// packed RAW10. Packed output requires width divisible by four.
bool convert_raw10(const Raw10ImageView& input, PixelFormat target_format,
                   std::uint32_t target_stride, Raw10Image& output,
                   std::string& error);

// Rotate active pixels by exactly 90 degrees and regenerate deterministic row
// padding. The CFA phase and stored-pixel orientation are transformed with the
// pixels. Packed output is allowed only when the rotated width is divisible by
// four.
bool rotate_raw10_90(const Raw10ImageView& input, Raw10Rotation rotation,
                     PixelFormat target_format,
                     std::uint32_t target_stride, Raw10Image& output,
                     std::string& error);

ColorFilter rotate_color_filter_90(ColorFilter input,
                                   std::uint32_t source_width,
                                   std::uint32_t source_height,
                                   Raw10Rotation rotation) noexcept;
ImageOrientation rotate_orientation_90(ImageOrientation input,
                                       Raw10Rotation rotation) noexcept;

const char* to_string(Raw10Alignment alignment) noexcept;

}  // namespace orbvi::usb
