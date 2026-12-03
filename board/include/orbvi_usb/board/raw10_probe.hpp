#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace orbvi::usb::board {

// X5 VIN stores RAW10 in two bytes per pixel, but the public API documentation
// does not state whether the ten valid bits occupy bits 9:0 or bits 15:6.  Do
// not advertise either wire format until a real frame has been probed.
enum class Raw10Alignment {
  low_10_bits,
  high_10_bits,
  ambiguous,
  invalid,
};

struct Raw10ProbeResult {
  Raw10Alignment alignment = Raw10Alignment::invalid;
  std::uint64_t sampled_pixels = 0;
  std::uint64_t nonzero_pixels = 0;
  std::uint64_t low_alignment_violations = 0;
  std::uint64_t high_alignment_violations = 0;
  std::uint16_t minimum_word = 0;
  std::uint16_t maximum_word = 0;
};

// Probe little-endian 16-bit words from active pixels only. Row padding is
// deliberately excluded. max_pixels == 0 examines the complete frame;
// otherwise pixels are sampled at a deterministic, approximately uniform
// interval over the complete image.
Raw10ProbeResult probe_raw10_alignment(const void* data, std::uint32_t width,
                                       std::uint32_t height,
                                       std::uint32_t stride,
                                       std::size_t max_pixels = 0) noexcept;

const char* to_string(Raw10Alignment alignment) noexcept;
std::string describe(const Raw10ProbeResult& result);

}  // namespace orbvi::usb::board
