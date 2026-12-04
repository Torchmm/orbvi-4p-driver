#include "orbvi_usb/board/nv12_transform.hpp"
#include <algorithm>
#include <stdexcept>
#include <vector>
#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while (false)
int main() {
  using namespace orbvi::usb::board;
  for (const auto w : {2U, 6U, 32U, 34U, 1088U}) {
    const auto h = w == 1088U ? 1280U : 10U;
    const std::size_t stride = w + 16, dest_stride = h + 8;
    std::vector<std::uint8_t> y(stride * (h + 4), 0xee), uv(stride * (h / 2 + 2), 0xdd);
    std::vector<std::uint8_t> dy(dest_stride * w, 0xcc), duv(dest_stride * w / 2, 0xbb);
    for (unsigned row = 0; row < h; ++row)
      for (unsigned x = 0; x < w; ++x) y[row * stride + x] = static_cast<std::uint8_t>((row * 7 + x) % 251);
    for (unsigned row = 0; row < h / 2; ++row)
      for (unsigned x = 0; x < w / 2; ++x) {
        uv[row * stride + x * 2] = static_cast<std::uint8_t>(x % 113);
        uv[row * stride + x * 2 + 1] = static_cast<std::uint8_t>(128 + row % 113);
      }
    Nv12ConstView source{y.data(), uv.data(), w, h, stride, stride, y.size(), uv.size()};
    Nv12MutablePlanes dest{dy.data(), duv.data(), dest_stride, dest_stride, dy.size(), duv.size()};
    rotate_nv12_90_cw(source, dest);
    for (unsigned row = 0; row < h; ++row)
      for (unsigned x = 0; x < w; ++x)
        CHECK(dy[x * dest_stride + h - 1 - row] == y[row * stride + x]);
    for (unsigned row = 0; row < h / 2; ++row)
      for (unsigned x = 0; x < w / 2; ++x)
        for (unsigned c = 0; c < 2; ++c)
          CHECK(duv[x * dest_stride + (h / 2 - 1 - row) * 2 + c] == uv[row * stride + x * 2 + c]);
    for (unsigned row = 0; row < w; ++row)
      CHECK(std::all_of(dy.begin() + row * dest_stride + h, dy.begin() + (row + 1) * dest_stride,
                        [](auto v) { return v == 0xcc; }));
    bool invalid = false;
    source.uv_size = 1;
    try { rotate_nv12_90_cw(source, dest); } catch (const std::invalid_argument&) { invalid = true; }
    CHECK(invalid);
  }
}
