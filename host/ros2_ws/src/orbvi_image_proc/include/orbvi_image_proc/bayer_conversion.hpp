#pragma once

#include <opencv2/core/mat.hpp>

#include <string>

namespace orbvi::image_proc {

struct BayerConversionResult {
  cv::Mat mono;
  cv::Mat rgb;
};

// Converts a standard ROS Bayer 8-bit image using OpenCV's bilinear
// demosaicer. OpenCV's historical Bayer constant naming is easy to
// misinterpret, so the ROS phase-to-true-RGB mapping is tested explicitly.
bool convert_bayer8(const cv::Mat& source, const std::string& ros_encoding,
                    bool make_mono, bool make_rgb,
                    BayerConversionResult& output, std::string& error);

}  // namespace orbvi::image_proc
