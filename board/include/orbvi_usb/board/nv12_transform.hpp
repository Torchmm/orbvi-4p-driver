#pragma once
#include <cstddef>
#include <cstdint>

namespace orbvi::usb::board {
struct Nv12ConstView {
  const std::uint8_t* y = nullptr;
  const std::uint8_t* uv = nullptr;
  std::uint32_t width = 0, height = 0;
  std::size_t y_stride = 0, uv_stride = 0, y_size = 0, uv_size = 0;
};
struct Nv12MutablePlanes {
  std::uint8_t* y = nullptr;
  std::uint8_t* uv = nullptr;
  std::size_t y_stride = 0, uv_stride = 0, y_size = 0, uv_size = 0;
};
// Non-overlapping planes. Destination active dimensions are height x width.
// UV is rotated as pairs, so U/V order and chroma sampling are preserved.
void rotate_nv12_90_cw(const Nv12ConstView&, const Nv12MutablePlanes&);
}
