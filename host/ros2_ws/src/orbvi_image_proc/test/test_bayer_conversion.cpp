#include "orbvi_image_proc/bayer_conversion.hpp"

#include <gtest/gtest.h>
#include <opencv2/core.hpp>

#include <array>
#include <cstdint>
#include <string>

namespace {

enum class Color { red, green, blue };

struct Pattern {
  const char* encoding;
  std::array<Color, 4> pixels;
};

std::uint8_t value(Color color) {
  switch (color) {
    case Color::red: return 200;
    case Color::green: return 90;
    case Color::blue: return 30;
  }
  return 0;
}

TEST(BayerConversion, AllRosPhasesProduceTrueRgbChannelOrder) {
  const std::array<Pattern, 4> patterns{{
      {"bayer_rggb8", {Color::red, Color::green,
                        Color::green, Color::blue}},
      {"bayer_grbg8", {Color::green, Color::red,
                        Color::blue, Color::green}},
      {"bayer_gbrg8", {Color::green, Color::blue,
                        Color::red, Color::green}},
      {"bayer_bggr8", {Color::blue, Color::green,
                        Color::green, Color::red}},
  }};

  for (const auto& pattern : patterns) {
    cv::Mat source(8, 8, CV_8UC1);
    for (int y = 0; y < source.rows; ++y) {
      for (int x = 0; x < source.cols; ++x) {
        source.at<std::uint8_t>(y, x) =
            value(pattern.pixels[static_cast<std::size_t>(y % 2) * 2U +
                                 static_cast<std::size_t>(x % 2)]);
      }
    }
    orbvi::image_proc::BayerConversionResult output;
    std::string error;
    ASSERT_TRUE(orbvi::image_proc::convert_bayer8(
        source, pattern.encoding, true, true, output, error))
        << pattern.encoding << ": " << error;
    ASSERT_EQ(output.rgb.type(), CV_8UC3);
    ASSERT_EQ(output.mono.type(), CV_8UC1);
    ASSERT_EQ(output.rgb.size(), source.size());
    ASSERT_EQ(output.mono.size(), source.size());
    const auto pixel = output.rgb.at<cv::Vec3b>(3, 3);
    EXPECT_EQ(pixel[0], 200U) << pattern.encoding;
    EXPECT_EQ(pixel[1], 90U) << pattern.encoding;
    EXPECT_EQ(pixel[2], 30U) << pattern.encoding;
  }
}

TEST(BayerConversion, RejectsMislabeledOrMalformedInput) {
  orbvi::image_proc::BayerConversionResult output;
  std::string error;
  const cv::Mat valid(4, 4, CV_8UC1, cv::Scalar(0));
  EXPECT_FALSE(orbvi::image_proc::convert_bayer8(
      valid, "mono8", true, false, output, error));
  EXPECT_NE(error.find("unsupported"), std::string::npos);

  const cv::Mat wrong_type(4, 4, CV_8UC3, cv::Scalar(0, 0, 0));
  EXPECT_FALSE(orbvi::image_proc::convert_bayer8(
      wrong_type, "bayer_grbg8", false, true, output, error));
  EXPECT_NE(error.find("CV_8UC1"), std::string::npos);
}

}  // namespace
