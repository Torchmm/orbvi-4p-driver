#include "orbvi_usb/board/raw10_probe.hpp"

#include <algorithm>
#include <limits>
#include <sstream>

namespace orbvi::usb::board {

namespace {

std::uint16_t load_le16(const std::uint8_t* bytes) noexcept {
  return static_cast<std::uint16_t>(bytes[0]) |
         static_cast<std::uint16_t>(static_cast<std::uint16_t>(bytes[1]) << 8U);
}

}  // namespace

Raw10ProbeResult probe_raw10_alignment(const void* data, std::uint32_t width,
                                       std::uint32_t height,
                                       std::uint32_t stride,
                                       std::size_t max_pixels) noexcept {
  Raw10ProbeResult result;
  if (!data || width == 0 || height == 0 ||
      stride < static_cast<std::uint64_t>(width) * 2U) {
    return result;
  }

  const std::uint64_t total_pixels =
      static_cast<std::uint64_t>(width) * height;
  const std::uint64_t target =
      max_pixels == 0
          ? total_pixels
          : std::min<std::uint64_t>(total_pixels, max_pixels);
  if (target == 0) return result;

  const auto* bytes = static_cast<const std::uint8_t*>(data);
  result.minimum_word = std::numeric_limits<std::uint16_t>::max();
  for (std::uint64_t sample = 0; sample < target; ++sample) {
    // Midpoint sampling avoids repeatedly selecting index zero when the probe
    // is capped and distributes evidence across all rows.
    const std::uint64_t pixel_index =
        (sample * total_pixels + total_pixels / 2U) / target;
    const std::uint64_t bounded_index =
        std::min<std::uint64_t>(pixel_index, total_pixels - 1U);
    const std::uint64_t row = bounded_index / width;
    const std::uint64_t column = bounded_index % width;
    const std::uint16_t word =
        load_le16(bytes + row * stride + column * 2U);

    ++result.sampled_pixels;
    if (word != 0) ++result.nonzero_pixels;
    if ((word & 0xfc00U) != 0) ++result.low_alignment_violations;
    if ((word & 0x003fU) != 0) ++result.high_alignment_violations;
    result.minimum_word = std::min(result.minimum_word, word);
    result.maximum_word = std::max(result.maximum_word, word);
  }

  const bool low_possible = result.low_alignment_violations == 0;
  const bool high_possible = result.high_alignment_violations == 0;
  if (low_possible && !high_possible) {
    result.alignment = Raw10Alignment::low_10_bits;
  } else if (high_possible && !low_possible) {
    result.alignment = Raw10Alignment::high_10_bits;
  } else if (low_possible && high_possible) {
    result.alignment = Raw10Alignment::ambiguous;
  } else {
    result.alignment = Raw10Alignment::invalid;
  }
  return result;
}

const char* to_string(Raw10Alignment alignment) noexcept {
  switch (alignment) {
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

std::string describe(const Raw10ProbeResult& result) {
  std::ostringstream output;
  output << "alignment=" << to_string(result.alignment)
         << " sampled=" << result.sampled_pixels
         << " nonzero=" << result.nonzero_pixels
         << " low_violations=" << result.low_alignment_violations
         << " high_violations=" << result.high_alignment_violations
         << " word_min=" << result.minimum_word
         << " word_max=" << result.maximum_word;
  return output.str();
}

}  // namespace orbvi::usb::board
