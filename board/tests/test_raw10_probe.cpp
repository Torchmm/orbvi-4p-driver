#include "orbvi_usb/board/raw10_probe.hpp"

#include <array>
#include <cassert>
#include <cstdint>
#include <iostream>
#include <vector>

namespace board = orbvi::usb::board;

namespace {

void store_le16(std::uint8_t* target, std::uint16_t value) {
  target[0] = static_cast<std::uint8_t>(value);
  target[1] = static_cast<std::uint8_t>(value >> 8U);
}

}  // namespace

int main() {
  constexpr std::uint32_t width = 4;
  constexpr std::uint32_t height = 2;
  constexpr std::uint32_t stride = 12;
  std::vector<std::uint8_t> bytes(stride * height, 0xff);

  const std::array<std::uint16_t, 8> low_words{
      1, 2, 17, 63, 64, 255, 512, 1023};
  for (std::size_t index = 0; index < low_words.size(); ++index) {
    store_le16(bytes.data() + (index / width) * stride +
                   (index % width) * 2U,
               low_words[index]);
  }
  auto result = board::probe_raw10_alignment(bytes.data(), width, height, stride);
  assert(result.alignment == board::Raw10Alignment::low_10_bits);
  assert(result.sampled_pixels == 8);
  assert(result.low_alignment_violations == 0);
  assert(result.high_alignment_violations != 0);
  // 0xff padding must not be examined.
  assert(result.maximum_word == 1023);

  const std::array<std::uint16_t, 8> high_words{
      64, 128, 256, 512, 1024, 8192, 32768, 65472};
  for (std::size_t index = 0; index < high_words.size(); ++index) {
    store_le16(bytes.data() + (index / width) * stride +
                   (index % width) * 2U,
               high_words[index]);
  }
  result = board::probe_raw10_alignment(bytes.data(), width, height, stride);
  assert(result.alignment == board::Raw10Alignment::high_10_bits);
  assert(result.low_alignment_violations != 0);
  assert(result.high_alignment_violations == 0);

  std::fill(bytes.begin(), bytes.end(), 0);
  result = board::probe_raw10_alignment(bytes.data(), width, height, stride);
  assert(result.alignment == board::Raw10Alignment::ambiguous);
  assert(result.nonzero_pixels == 0);

  store_le16(bytes.data(), 0x0401);
  result = board::probe_raw10_alignment(bytes.data(), width, height, stride);
  assert(result.alignment == board::Raw10Alignment::invalid);

  result = board::probe_raw10_alignment(bytes.data(), width, height, stride, 3);
  assert(result.sampled_pixels == 3);
  result = board::probe_raw10_alignment(nullptr, width, height, stride);
  assert(result.alignment == board::Raw10Alignment::invalid);
  result = board::probe_raw10_alignment(bytes.data(), width, height, width * 2U - 1U);
  assert(result.alignment == board::Raw10Alignment::invalid);

  std::cout << "PASS: RAW10 alignment probe and padding exclusion\n";
  return 0;
}
