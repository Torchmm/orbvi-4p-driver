#include "orbvi_usb/board/nv12_transform.hpp"
#include <algorithm>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace orbvi::usb::board {
namespace {
bool fits(std::size_t width, std::size_t rows, std::size_t stride, std::size_t size) {
  return width && rows && stride >= width && size >= width &&
         rows - 1 <= (size - width) / stride;
}
void rotate_plane(const std::uint8_t* src, std::size_t width, std::size_t height,
    std::size_t src_stride, std::uint8_t* dst, std::size_t dst_stride, std::size_t cell) {
  // Tiles keep both source and destination cache lines live during transpose.
  constexpr std::size_t tile = 32;
  for (std::size_t x0 = 0; x0 < width; x0 += tile)
    for (std::size_t y0 = 0; y0 < height; y0 += tile)
      for (std::size_t x = x0; x < std::min(x0 + tile, width); ++x)
        for (std::size_t y = std::min(y0 + tile, height); y > y0; --y)
          std::memcpy(dst + x * dst_stride + (height - y) * cell,
                      src + (y - 1) * src_stride + x * cell, cell);
}
}
void rotate_nv12_90_cw(const Nv12ConstView& src, const Nv12MutablePlanes& dst) {
  if (!src.y || !src.uv || !dst.y || !dst.uv || (src.width & 1U) || (src.height & 1U) ||
      !fits(src.width, src.height, src.y_stride, src.y_size) ||
      !fits(src.width, src.height / 2U, src.uv_stride, src.uv_size) ||
      !fits(src.height, src.width, dst.y_stride, dst.y_size) ||
      !fits(src.height, src.width / 2U, dst.uv_stride, dst.uv_size))
    throw std::invalid_argument("invalid NV12 rotation geometry or plane storage");
  rotate_plane(src.y, src.width, src.height, src.y_stride, dst.y, dst.y_stride, 1);
  rotate_plane(src.uv, src.width / 2U, src.height / 2U, src.uv_stride, dst.uv, dst.uv_stride, 2);
}
}
