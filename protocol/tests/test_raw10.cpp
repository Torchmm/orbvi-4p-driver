#include "orbvi_usb/raw10.hpp"

#include <array>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace usb = orbvi::usb;

namespace {

void check(bool value, const char* expression, int line) {
  if (!value) {
    throw std::runtime_error("check failed at line " + std::to_string(line) +
                             ": " + expression);
  }
}
#define CHECK(expression) check(static_cast<bool>(expression), #expression, __LINE__)

std::vector<std::uint16_t> decode(const usb::Raw10Image& image) {
  std::vector<std::uint16_t> result;
  std::string error;
  CHECK(usb::decode_raw10_samples(image.view(), result, error));
  return result;
}

void test_reversible_pack_and_crc() {
  const std::vector<std::uint16_t> samples{0, 1, 2, 3, 4, 255, 256, 1023};
  std::string error;
  usb::Raw10Image le16;
  CHECK(usb::encode_raw10_samples(
      samples, 4, 2, usb::PixelFormat::raw10_le16, 12,
      usb::ColorFilter::rggb, usb::ImageOrientation::native, le16, error));
  CHECK(le16.data.size() == 24);
  CHECK(decode(le16) == samples);

  usb::Raw10ValidationReport report;
  CHECK(usb::validate_raw10_image(le16.view(), {}, report, error));
  CHECK(report.active_row_bytes == 8);
  CHECK(report.active_pixels == samples.size());
  CHECK(report.padding_bytes == 8);
  CHECK(report.nonzero_padding_bytes == 0);
  CHECK(report.detected_alignment == usb::Raw10Alignment::low_10_bits);
  CHECK(report.minimum_sample == 0);
  CHECK(report.maximum_sample == 1023);
  // Independent zlib/CRC-32 check for the complete padded byte buffer.
  CHECK(report.data_crc32 == 0x73f333cdU);
  CHECK(report.data_crc32 ==
        usb::crc32_iso_hdlc(le16.data.data(), le16.data.size()));

  usb::Raw10Image packed;
  CHECK(usb::convert_raw10(le16.view(),
                           usb::PixelFormat::raw10_mipi_packed, 7, packed,
                           error));
  CHECK(packed.data.size() == 14);
  CHECK(packed.stride == 7);
  CHECK(decode(packed) == samples);
  const std::array<std::uint8_t, 5> first_group{{0, 0, 0, 0, 0xe4}};
  const std::array<std::uint8_t, 5> second_group{{1, 63, 64, 255, 0xcc}};
  CHECK(std::equal(first_group.begin(), first_group.end(),
                   packed.data.begin()));
  CHECK(std::equal(second_group.begin(), second_group.end(),
                   packed.data.begin() + packed.stride));
  CHECK(packed.data[5] == 0 && packed.data[6] == 0 &&
        packed.data[12] == 0 && packed.data[13] == 0);

  usb::Raw10Image restored;
  CHECK(usb::convert_raw10(packed.view(), usb::PixelFormat::raw10_le16, 12,
                           restored, error));
  CHECK(restored.data == le16.data);
  CHECK(usb::crc32_iso_hdlc(restored.data.data(), restored.data.size()) ==
        report.data_crc32);
  CHECK(decode(restored) == samples);

  usb::Raw10Image msb;
  CHECK(usb::convert_raw10(packed.view(),
                           usb::PixelFormat::raw10_le16_msb, 0, msb,
                           error));
  CHECK(decode(msb) == samples);
  usb::Raw10ValidationReport alignment;
  CHECK(usb::detect_raw10_le16_alignment(
      msb.data.data(), msb.data.size(), msb.width, msb.height, msb.stride,
      true, alignment, error));
  CHECK(alignment.detected_alignment == usb::Raw10Alignment::high_10_bits);
  CHECK(alignment.minimum_sample == 0);
  CHECK(alignment.maximum_sample == 1023);
}

void test_alignment_and_padding_fail_closed() {
  std::string error;
  usb::Raw10ValidationReport report;
  const std::vector<std::uint16_t> low_samples{1, 2, 17, 1023};
  usb::Raw10Image low;
  CHECK(usb::encode_raw10_samples(
      low_samples, 4, 1, usb::PixelFormat::raw10_le16, 12,
      usb::ColorFilter::mono, usb::ImageOrientation::native, low, error));
  CHECK(usb::detect_raw10_le16_alignment(
      low.data.data(), low.data.size(), low.width, low.height, low.stride, true,
      report, error));
  CHECK(report.detected_alignment == usb::Raw10Alignment::low_10_bits);

  std::vector<std::uint16_t> zero_samples(4, 0);
  usb::Raw10Image ambiguous;
  CHECK(usb::encode_raw10_samples(
      zero_samples, 4, 1, usb::PixelFormat::raw10_le16, 0,
      usb::ColorFilter::unknown, usb::ImageOrientation::native, ambiguous,
      error));
  CHECK(usb::detect_raw10_le16_alignment(
      ambiguous.data.data(), ambiguous.data.size(), ambiguous.width,
      ambiguous.height, ambiguous.stride, true, report, error));
  CHECK(report.detected_alignment == usb::Raw10Alignment::ambiguous);

  usb::Raw10Image invalid = ambiguous;
  invalid.data[0] = 0x01;
  invalid.data[1] = 0x04;  // word 0x0401 violates both canonical layouts.
  CHECK(usb::detect_raw10_le16_alignment(
      invalid.data.data(), invalid.data.size(), invalid.width, invalid.height,
      invalid.stride, true, report, error));
  CHECK(report.detected_alignment == usb::Raw10Alignment::invalid);
  CHECK(!usb::validate_raw10_image(invalid.view(), {}, report, error));

  low.data[8] = 0x5a;
  CHECK(!usb::validate_raw10_image(low.view(), {}, report, error));
  CHECK(report.nonzero_padding_bytes == 1);
  usb::Raw10ValidationOptions permissive;
  permissive.require_zero_padding = false;
  CHECK(usb::validate_raw10_image(low.view(), permissive, report, error));
  CHECK(report.nonzero_padding_bytes == 1);

  auto wrong_size = low.view();
  --wrong_size.size;
  CHECK(!usb::validate_raw10_image(wrong_size, permissive, report, error));
  auto short_stride = low.view();
  short_stride.stride = 7;
  CHECK(!usb::validate_raw10_image(short_stride, permissive, report, error));

  std::size_t bytes = 0;
  CHECK(!usb::raw10_active_row_bytes(4, usb::PixelFormat::raw8, bytes, error));
  usb::Raw10Image rejected;
  CHECK(!usb::encode_raw10_samples(
      low_samples, 4, 1, usb::PixelFormat::raw8, 0,
      usb::ColorFilter::mono, usb::ImageOrientation::native, rejected, error));
  CHECK(!usb::encode_raw10_samples(
      std::vector<std::uint16_t>{0, 1, 2}, 3, 1,
      usb::PixelFormat::raw10_mipi_packed, 0, usb::ColorFilter::mono,
      usb::ImageOrientation::native, rejected, error));
  CHECK(!usb::encode_raw10_samples(
      std::vector<std::uint16_t>{0, 1, 2, 1024}, 4, 1,
      usb::PixelFormat::raw10_le16, 0, usb::ColorFilter::mono,
      usb::ImageOrientation::native, rejected, error));
}

void test_nv12_is_rejected_by_raw10_toolchain() {
  std::size_t bytes = 123;
  std::string error;
  CHECK(!usb::raw10_active_row_bytes(4, usb::PixelFormat::nv12, bytes, error));
  CHECK(bytes == 0);
  CHECK(!error.empty());

  usb::Raw10Image output;
  CHECK(!usb::encode_raw10_samples(
      std::vector<std::uint16_t>{0, 1, 2, 3}, 4, 1,
      usb::PixelFormat::nv12, 0, usb::ColorFilter::unknown,
      usb::ImageOrientation::native, output, error));
  CHECK(!error.empty());
}

void test_lossless_rotation_and_cfa_phase() {
  const std::vector<std::uint16_t> samples{0, 1, 2, 3, 4, 5, 6, 1023};
  std::string error;
  usb::Raw10Image source;
  CHECK(usb::encode_raw10_samples(
      samples, 4, 2, usb::PixelFormat::raw10_le16, 0,
      usb::ColorFilter::rggb, usb::ImageOrientation::native, source, error));

  usb::Raw10Image clockwise;
  CHECK(usb::rotate_raw10_90(
      source.view(), usb::Raw10Rotation::clockwise_90,
      usb::PixelFormat::raw10_le16_msb, 6, clockwise, error));
  CHECK(clockwise.width == 2);
  CHECK(clockwise.height == 4);
  CHECK(clockwise.stride == 6);
  CHECK(clockwise.color_filter == usb::ColorFilter::grbg);
  CHECK(clockwise.orientation == usb::ImageOrientation::rotate_90_cw);
  CHECK(decode(clockwise) ==
        (std::vector<std::uint16_t>{4, 0, 5, 1, 6, 2, 1023, 3}));
  usb::Raw10ValidationReport report;
  CHECK(usb::validate_raw10_image(clockwise.view(), {}, report, error));
  CHECK(report.padding_bytes == 8);
  CHECK(report.nonzero_padding_bytes == 0);

  usb::Raw10Image restored;
  CHECK(usb::rotate_raw10_90(
      clockwise.view(), usb::Raw10Rotation::counterclockwise_90,
      usb::PixelFormat::raw10_le16, 0, restored, error));
  CHECK(restored.width == source.width && restored.height == source.height);
  CHECK(restored.color_filter == source.color_filter);
  CHECK(restored.orientation == source.orientation);
  CHECK(restored.data == source.data);
  CHECK(usb::crc32_iso_hdlc(restored.data.data(), restored.data.size()) ==
        usb::crc32_iso_hdlc(source.data.data(), source.data.size()));

  const std::array<usb::ColorFilter, 4> phases{
      usb::ColorFilter::rggb, usb::ColorFilter::grbg,
      usb::ColorFilter::gbrg, usb::ColorFilter::bggr};
  for (const auto phase : phases) {
    for (std::uint32_t width : {2U, 3U}) {
      for (std::uint32_t height : {2U, 3U}) {
        const auto rotated = usb::rotate_color_filter_90(
            phase, width, height, usb::Raw10Rotation::clockwise_90);
        CHECK(usb::rotate_color_filter_90(
                  rotated, height, width,
                  usb::Raw10Rotation::counterclockwise_90) == phase);
      }
    }
  }
  CHECK(usb::rotate_color_filter_90(
            usb::ColorFilter::mono, 4, 2,
            usb::Raw10Rotation::clockwise_90) == usb::ColorFilter::mono);

  // Rotating a 4x2 packed image yields width 2, which is not representable by
  // the X5US MIPI-packed contract. It must fail rather than pad fake pixels.
  usb::Raw10Image packed;
  CHECK(usb::convert_raw10(source.view(),
                           usb::PixelFormat::raw10_mipi_packed, 0, packed,
                           error));
  CHECK(!usb::rotate_raw10_90(
      packed.view(), usb::Raw10Rotation::clockwise_90,
      usb::PixelFormat::raw10_mipi_packed, 0, restored, error));
}

}  // namespace

int main() {
  try {
    test_reversible_pack_and_crc();
    test_alignment_and_padding_fail_closed();
    test_nv12_is_rejected_by_raw10_toolchain();
    test_lossless_rotation_and_cfa_phase();
    std::cout << "PASS: reversible RAW10 conversion, validation, rotation and CFA\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
