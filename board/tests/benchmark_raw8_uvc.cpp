#include "orbvi_usb/raw8_uvc.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

namespace usb = orbvi::usb;

namespace {

void store_le16(std::uint8_t* data, std::uint16_t value) {
  data[0] = static_cast<std::uint8_t>(value);
  data[1] = static_cast<std::uint8_t>(value >> 8U);
}

struct Source {
  std::vector<std::uint8_t> bytes;
  usb::Raw8UvcSourceFrameView view;
};

Source make_source(unsigned camera) {
  Source result;
  result.view.width = usb::kRaw8NativeWidth;
  result.view.height = usb::kRaw8NativeHeight;
  result.view.stride = usb::kRaw8NativeWidth * 2U;
  result.view.size = static_cast<std::size_t>(result.view.stride) *
                     result.view.height;
  result.view.camera_id = static_cast<std::uint16_t>(camera);
  result.view.frame_id = 100U + camera;
  result.view.sensor_timestamp_ns = 1000000U + camera;
  result.view.color_filter = usb::Raw8UvcColorFilter::rggb;
  result.bytes.resize(result.view.size);
  for (std::size_t offset = 0; offset < result.bytes.size(); offset += 2U) {
    const std::uint16_t sample =
        static_cast<std::uint16_t>((offset / 2U + camera * 17U) & 0x03ffU);
    store_le16(result.bytes.data() + offset, sample);
  }
  store_le16(result.bytes.data(),
             static_cast<std::uint16_t>(result.view.frame_id));
  result.view.data = result.bytes.data();
  return result;
}

}  // namespace

int main(int argc, char** argv) {
  unsigned iterations = 120;
  if (argc == 2) iterations = static_cast<unsigned>(std::stoul(argv[1]));
  if (iterations == 0) return 2;

  std::array<Source, 4> storage{
      make_source(0), make_source(1), make_source(2), make_source(3)};
  std::array<usb::Raw8UvcSourceFrameView, 4> source;
  for (unsigned camera = 0; camera < source.size(); ++camera) {
    source[camera] = storage[camera].view;
  }
  usb::Raw8UvcEncodeOptions options;
  options.boot_id = 1;
  options.image_time_ns = 1;
  options.device_send_time_ns = 1;
  usb::Raw8UvcEncoder encoder;
  std::vector<std::uint8_t> frame;
  std::string error;
  if (!encoder.encode(source, options, frame, error)) {
    std::cerr << error << '\n';
    return 1;
  }

  const auto begin = std::chrono::steady_clock::now();
  for (unsigned iteration = 0; iteration < iterations; ++iteration) {
    ++options.group_sequence;
    ++options.image_time_ns;
    ++options.device_send_time_ns;
    if (!encoder.encode(source, options, frame, error)) {
      std::cerr << error << '\n';
      return 1;
    }
  }
  const double seconds = std::chrono::duration<double>(
                             std::chrono::steady_clock::now() - begin)
                             .count();
  const double fps = static_cast<double>(iterations) / seconds;
  const double megabytes = static_cast<double>(iterations) *
                           usb::kRaw8UvcFrameBytes / 1000000.0;
  std::cout << std::fixed << std::setprecision(3)
            << "iterations=" << iterations << " seconds=" << seconds
            << " fps=" << fps << " payload_MBps=" << megabytes / seconds
            << " frame_bytes=" << frame.size() << '\n';
  return fps >= 30.0 ? 0 : 1;
}
