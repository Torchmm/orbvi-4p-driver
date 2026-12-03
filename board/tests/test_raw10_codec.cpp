#include "orbvi_usb/board/raw10_codec.hpp"

#include "orbvi_usb/raw10.hpp"

#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace board = orbvi::usb::board;
namespace usb = orbvi::usb;

namespace {

void check(bool value, const char* expression, int line) {
  if (!value) {
    throw std::runtime_error("check failed at line " + std::to_string(line) +
                             ": " + expression);
  }
}
#define CHECK(expression) check(static_cast<bool>(expression), #expression, __LINE__)

board::OwnedRawFrame frame(std::uint32_t camera,
                           board::RawPixelFormat format,
                           const std::vector<std::uint16_t>& samples) {
  usb::Raw10Image encoded;
  std::string error;
  CHECK(usb::encode_raw10_samples(
      samples, 4, 2,
      static_cast<usb::PixelFormat>(static_cast<std::uint32_t>(format)), 12,
      usb::ColorFilter::rggb, usb::ImageOrientation::native, encoded, error));
  board::OwnedRawFrame result;
  result.camera_id = camera;
  result.frame_id = 100 + camera;
  result.width = encoded.width;
  result.height = encoded.height;
  result.stride = encoded.stride;
  result.pixel_format = format;
  result.color_filter = board::RawColorFilter::rggb;
  result.sensor_timestamp_ns = 1000000 + camera;
  result.system_timestamp_ns = 2000000 + camera;
  result.pixels = std::move(encoded.data);
  return result;
}

std::vector<std::uint16_t> decode(const board::OwnedRawFrame& frame) {
  usb::Raw10ImageView view{
      frame.pixels.data(), frame.pixels.size(), frame.width, frame.height,
      frame.stride,
      static_cast<usb::PixelFormat>(
          static_cast<std::uint32_t>(frame.pixel_format)),
      static_cast<usb::ColorFilter>(
          static_cast<std::uint32_t>(frame.color_filter)),
      usb::ImageOrientation::native};
  std::vector<std::uint16_t> result;
  std::string error;
  CHECK(usb::decode_raw10_samples(view, result, error));
  return result;
}

void store_word(board::OwnedRawFrame& frame, std::uint32_t row,
                std::uint32_t column, std::uint16_t word) {
  const std::size_t offset = static_cast<std::size_t>(row) * frame.stride +
                             static_cast<std::size_t>(column) * 2U;
  CHECK(offset + 1U < frame.pixels.size());
  frame.pixels[offset] = static_cast<std::uint8_t>(word);
  frame.pixels[offset + 1U] = static_cast<std::uint8_t>(word >> 8U);
}

void test_x5_frame_id_carrier_boundaries() {
  const std::vector<std::uint16_t> source{9, 1, 2, 3, 4, 255, 256, 1023};
  for (const std::uint32_t frame_id : {1023U, 1024U, 65535U, 65536U}) {
    auto input =
        frame(0, board::RawPixelFormat::raw10_le16_lsb, source);
    input.frame_id = frame_id;
    store_word(input, 0, 0, static_cast<std::uint16_t>(frame_id));

    board::OwnedRawFrame packed;
    board::X5FrameIdCarrierResult carrier;
    std::string error;
    CHECK(board::pack_x5_raw10_frame(input, packed, carrier, error));
    CHECK(carrier.verified);
    CHECK(carrier.normalized ==
          ((static_cast<std::uint16_t>(frame_id) & 0xfc00U) != 0));
    CHECK(!carrier.mismatch);
    CHECK(packed.pixel_format ==
          board::RawPixelFormat::raw10_mipi_packed);
    CHECK(packed.frame_id == frame_id);
    auto expected = source;
    expected[0] = static_cast<std::uint16_t>(frame_id & 0x03ffU);
    CHECK(decode(packed) == expected);
  }
}

void test_x5_carrier_is_narrow_and_verified() {
  const std::vector<std::uint16_t> source{0, 1, 2, 3, 4, 5, 6, 7};
  std::string error;

  auto mismatch =
      frame(0, board::RawPixelFormat::raw10_le16_lsb, source);
  mismatch.frame_id = 1024;
  store_word(mismatch, 0, 0, 1025);
  board::OwnedRawFrame sentinel;
  sentinel.frame_id = 999;
  sentinel.pixels = {0xaa};
  board::X5FrameIdCarrierResult carrier;
  CHECK(!board::pack_x5_raw10_frame(mismatch, sentinel, carrier, error));
  CHECK(!carrier.verified);
  CHECK(!carrier.normalized);
  CHECK(carrier.mismatch);
  CHECK(error.find("word=1025") != std::string::npos);
  CHECK(error.find("expected_uint16_frame_id=1024") != std::string::npos);
  CHECK(sentinel.frame_id == 999);
  CHECK(sentinel.pixels == std::vector<std::uint8_t>{0xaa});

  auto noncarrier =
      frame(0, board::RawPixelFormat::raw10_le16_lsb, source);
  noncarrier.frame_id = 1024;
  store_word(noncarrier, 0, 0, 1024);
  store_word(noncarrier, 0, 1, 1024);
  carrier = board::X5FrameIdCarrierResult{};
  CHECK(!board::pack_x5_raw10_frame(noncarrier, sentinel, carrier, error));
  CHECK(carrier.verified);
  CHECK(carrier.normalized);
  CHECK(!carrier.mismatch);
  CHECK(error ==
        "non-canonical RAW10 container bits during conversion at row=0 "
        "column=1 word=1024");

  // The generic API remains strict: it does not know about VIN metadata and
  // therefore rejects the very same non-canonical carrier at (0,0).
  auto generic = noncarrier;
  store_word(generic, 0, 1, 1);
  CHECK(!board::convert_raw10_frame(
      generic, board::RawPixelFormat::raw10_mipi_packed, 0, sentinel, error));
  CHECK(error ==
        "non-canonical RAW10 container bits during conversion at row=0 "
        "column=0 word=1024");

  auto msb = frame(0, board::RawPixelFormat::raw10_le16_msb, source);
  msb.frame_id = 0;
  carrier = board::X5FrameIdCarrierResult{};
  CHECK(!board::pack_x5_raw10_frame(msb, sentinel, carrier, error));
  CHECK(error ==
        "X5 frame-ID carrier packing requires RAW10_LE16_LSB input");
  CHECK(!carrier.verified && !carrier.normalized && !carrier.mismatch);
}

void test_x5_noncarrier_error_location_and_stride_padding() {
  const std::vector<std::uint16_t> source{0, 1, 2, 3, 4, 5, 6, 7};
  auto input = frame(0, board::RawPixelFormat::raw10_le16_lsb, source);
  input.frame_id = 4096;
  store_word(input, 0, 0, static_cast<std::uint16_t>(input.frame_id));

  // The aggregate fast-path check must retain the exact first bad lane in a
  // later row when it enters the slow diagnostic path.
  store_word(input, 1, 2, 0x8401U);
  board::OwnedRawFrame sentinel;
  sentinel.frame_id = 999;
  sentinel.pixels = {0xaa};
  board::X5FrameIdCarrierResult carrier;
  std::string error;
  CHECK(!board::pack_x5_raw10_frame(input, sentinel, carrier, error));
  CHECK(error ==
        "non-canonical RAW10 container bits during conversion at row=1 "
        "column=2 word=33793");
  CHECK(carrier.verified && carrier.normalized && !carrier.mismatch);
  CHECK(sentinel.frame_id == 999);
  CHECK(sentinel.pixels == std::vector<std::uint8_t>{0xaa});

  // Only active pixels are validated.  DMA row padding is opaque and is not
  // serialized into the tight packed output.
  store_word(input, 1, 2, 6);
  input.pixels[10] = 0xff;
  input.pixels[11] = 0xff;
  board::OwnedRawFrame packed;
  carrier = board::X5FrameIdCarrierResult{};
  CHECK(board::pack_x5_raw10_frame(input, packed, carrier, error));
  CHECK(carrier.verified && carrier.normalized && !carrier.mismatch);
  auto expected = source;
  expected[0] = 0;
  CHECK(decode(packed) == expected);
}

}  // namespace

int main() {
  const std::vector<std::uint16_t> samples0{0, 1, 2, 3, 4, 255, 256, 1023};
  const std::vector<std::uint16_t> samples2{1023, 512, 257, 1, 5, 6, 7, 8};
  board::RawFrameGroup input;
  input.group_id = 77;
  input.camera_mask = 0x05;
  input.max_skew_ns = 123;
  input.frames[0] =
      frame(0, board::RawPixelFormat::raw10_le16_lsb, samples0);
  input.frames[2] =
      frame(2, board::RawPixelFormat::raw10_le16_msb, samples2);

  board::RawFrameGroup packed;
  std::string error;
  CHECK(board::pack_raw10_group(input, packed, error));
  CHECK(packed.group_id == input.group_id);
  CHECK(packed.camera_mask == input.camera_mask);
  CHECK(packed.max_skew_ns == input.max_skew_ns);
  CHECK(packed.frames[0].pixel_format ==
        board::RawPixelFormat::raw10_mipi_packed);
  CHECK(packed.frames[2].pixel_format ==
        board::RawPixelFormat::raw10_mipi_packed);
  CHECK(packed.frames[0].stride == 5 && packed.frames[2].stride == 5);
  CHECK(packed.frames[0].pixels.size() == 10);
  CHECK(packed.frames[2].pixels.size() == 10);
  CHECK(decode(packed.frames[0]) == samples0);
  CHECK(decode(packed.frames[2]) == samples2);
  CHECK(packed.frames[0].frame_id == input.frames[0].frame_id);
  CHECK(packed.frames[0].sensor_timestamp_ns ==
        input.frames[0].sensor_timestamp_ns);
  CHECK(packed.frames[0].system_timestamp_ns ==
        input.frames[0].system_timestamp_ns);
  CHECK(packed.frames[0].color_filter == input.frames[0].color_filter);
  CHECK(packed.frames[1].pixels.empty() && packed.frames[3].pixels.empty());

  // Failure is transactional: a selected two-pixel row cannot be represented
  // by the protocol's four-pixel MIPI groups, and the old output stays intact.
  board::RawFrameGroup invalid = input;
  invalid.frames[2].width = 2;
  invalid.frames[2].stride = 4;
  invalid.frames[2].pixels.resize(8);
  board::RawFrameGroup sentinel;
  sentinel.group_id = 999;
  sentinel.camera_mask = 1;
  sentinel.frames[0].pixels = {0xaa};
  CHECK(!board::pack_raw10_group(invalid, sentinel, error));
  CHECK(sentinel.group_id == 999);
  CHECK(sentinel.camera_mask == 1);
  CHECK(sentinel.frames[0].pixels == std::vector<std::uint8_t>{0xaa});

  test_x5_frame_id_carrier_boundaries();
  test_x5_carrier_is_narrow_and_verified();
  test_x5_noncarrier_error_location_and_stride_padding();

  std::cout << "PASS: producer RAW10 group packing and metadata update\n";
  return 0;
}
