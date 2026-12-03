#include "orbvi_image_proc/bayer_conversion.hpp"

#include <opencv2/imgproc.hpp>

#include <string>

namespace orbvi::image_proc {
namespace {

struct ConversionCodes {
  int mono = 0;
  int rgb = 0;
};

bool conversion_codes(const std::string& encoding, ConversionCodes& codes) {
  // OpenCV's Bayer constant naming is historically counter-intuitive: with
  // these physical ROS phases, the same-phase "2BGR" constants produce true
  // R,G,B byte order, while the complementary phase is required for the
  // correctly weighted grayscale result. Tests use unequal R/B values to
  // prevent either behavior from being changed into a label-only channel swap.
  if (encoding == "bayer_rggb8") {
    codes = {cv::COLOR_BayerBG2GRAY, cv::COLOR_BayerRG2BGR};
  } else if (encoding == "bayer_grbg8") {
    codes = {cv::COLOR_BayerGB2GRAY, cv::COLOR_BayerGR2BGR};
  } else if (encoding == "bayer_gbrg8") {
    codes = {cv::COLOR_BayerGR2GRAY, cv::COLOR_BayerGB2BGR};
  } else if (encoding == "bayer_bggr8") {
    codes = {cv::COLOR_BayerRG2GRAY, cv::COLOR_BayerBG2BGR};
  } else {
    return false;
  }
  return true;
}

}  // namespace

bool convert_bayer8(const cv::Mat& source, const std::string& ros_encoding,
                    bool make_mono, bool make_rgb,
                    BayerConversionResult& output, std::string& error) {
  output = {};
  error.clear();
  if (!make_mono && !make_rgb) return true;
  if (source.empty() || source.type() != CV_8UC1 || source.cols < 2 ||
      source.rows < 2) {
    error = "Bayer source must be a non-empty CV_8UC1 image of at least 2x2";
    return false;
  }
  ConversionCodes codes;
  if (!conversion_codes(ros_encoding, codes)) {
    error = "unsupported input encoding: " + ros_encoding;
    return false;
  }
  try {
    if (make_mono) cv::cvtColor(source, output.mono, codes.mono);
    if (make_rgb) cv::cvtColor(source, output.rgb, codes.rgb);
  } catch (const cv::Exception& exception) {
    error = exception.what();
    output = {};
    return false;
  }
  return true;
}

}  // namespace orbvi::image_proc
