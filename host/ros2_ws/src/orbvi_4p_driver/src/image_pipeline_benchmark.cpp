#include "orbvi_4p_driver/core.hpp"

#include "orbvi_usb/raw10.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using orbvi::usb::ColorFilter;
using orbvi::usb::ImageDescriptor;
using orbvi::usb::ImageOrientation;
using orbvi::usb::PixelFormat;
using orbvi::usb::Raw10Image;
using orbvi::usb::ros2::ImagePreparationPool;
using orbvi::usb::ros2::ImagePreparationRequest;
using orbvi::usb::ros2::ImagePreparationResult;
using orbvi::usb::ros2::Rotation;

struct Options {
  std::size_t iterations = 60;
  std::size_t workers = 4;
  double minimum_groups_per_second = 30.0;
};

std::size_t parse_size(const char* text, const char* name) {
  std::size_t consumed = 0;
  const std::string value(text);
  const auto parsed = std::stoull(value, &consumed, 10);
  if (consumed != value.size() || parsed == 0 || parsed > 100000) {
    throw std::invalid_argument(std::string("invalid ") + name);
  }
  return static_cast<std::size_t>(parsed);
}

double parse_nonnegative_double(const char* text, const char* name) {
  std::size_t consumed = 0;
  const std::string value(text);
  const auto parsed = std::stod(value, &consumed);
  if (consumed != value.size() || !std::isfinite(parsed) || parsed < 0.0) {
    throw std::invalid_argument(std::string("invalid ") + name);
  }
  return parsed;
}

Options parse_options(int argc, char** argv) {
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument(argv[index]);
    if (argument == "--iterations" && index + 1 < argc) {
      options.iterations = parse_size(argv[++index], "iteration count");
    } else if (argument == "--workers" && index + 1 < argc) {
      options.workers = parse_size(argv[++index], "worker count");
      if (options.workers > 4) {
        throw std::invalid_argument("worker count must be in [1, 4]");
      }
    } else if (argument == "--minimum-groups-per-second" &&
               index + 1 < argc) {
      options.minimum_groups_per_second =
          parse_nonnegative_double(argv[++index], "throughput threshold");
    } else if (argument == "--help" || argument == "-h") {
      std::cout
          << "Usage: orbvi_4p_driver_image_benchmark [options]\n"
          << "  --iterations N                    timed four-camera groups (default 60)\n"
          << "  --workers N                       persistent workers, 1..4 (default 4)\n"
          << "  --minimum-groups-per-second RATE  failure gate (default 30)\n"
          << "\nMeasures CRC plus fused packed-RAW10 -> rotated-LE16 preparation. "
             "It does not measure DDS publication or live USB.\n";
      std::exit(0);
    } else {
      throw std::invalid_argument("unknown or incomplete option: " + argument);
    }
  }
  return options;
}

std::uint16_t load_le16(const std::vector<std::uint8_t>& bytes,
                        std::size_t offset) {
  return static_cast<std::uint16_t>(bytes.at(offset)) |
         static_cast<std::uint16_t>(bytes.at(offset + 1U) << 8U);
}

double percentile(std::vector<double> values, double fraction) {
  std::sort(values.begin(), values.end());
  const auto rank = static_cast<std::size_t>(
      std::ceil(fraction * static_cast<double>(values.size())));
  return values.at(std::max<std::size_t>(1, rank) - 1U);
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const auto options = parse_options(argc, argv);
    constexpr std::uint32_t source_width = 1088;
    constexpr std::uint32_t source_height = 1280;
    constexpr std::uint32_t packed_stride = source_width / 4U * 5U;
    constexpr std::uint32_t output_width = source_height;
    constexpr std::uint32_t output_height = source_width;
    constexpr std::uint64_t output_bytes_per_group =
        static_cast<std::uint64_t>(output_width) * output_height * 2U * 4U;

    std::array<std::vector<std::uint16_t>, 4> source_samples;
    std::array<Raw10Image, 4> packed_images;
    std::array<ImageDescriptor, 4> descriptors;
    std::string error;
    for (std::size_t camera = 0; camera < 4; ++camera) {
      auto& samples = source_samples[camera];
      samples.resize(static_cast<std::size_t>(source_width) * source_height);
      for (std::uint32_t y = 0; y < source_height; ++y) {
        for (std::uint32_t x = 0; x < source_width; ++x) {
          samples[static_cast<std::size_t>(y) * source_width + x] =
              static_cast<std::uint16_t>(
                  (camera * 193U + y * 17U + x * 29U) & 0x03ffU);
        }
      }
      if (!orbvi::usb::encode_raw10_samples(
              samples, source_width, source_height,
              PixelFormat::raw10_mipi_packed, packed_stride,
              ColorFilter::rggb, ImageOrientation::native,
              packed_images[camera], error)) {
        throw std::runtime_error("cannot create benchmark image: " + error);
      }
      auto& descriptor = descriptors[camera];
      descriptor.width = source_width;
      descriptor.height = source_height;
      descriptor.stride = packed_stride;
      descriptor.data_size =
          static_cast<std::uint32_t>(packed_images[camera].data.size());
      descriptor.pixel_format = PixelFormat::raw10_mipi_packed;
      descriptor.color_filter = ColorFilter::rggb;
      descriptor.data_crc32 = orbvi::usb::crc32_iso_hdlc(
          packed_images[camera].data.data(), packed_images[camera].data.size());
    }

    std::array<ImagePreparationRequest, 4> requests;
    for (std::size_t camera = 0; camera < 4; ++camera) {
      requests[camera].present = true;
      requests[camera].descriptor = descriptors[camera];
      requests[camera].pixels = packed_images[camera].data.data();
      requests[camera].pixel_bytes = packed_images[camera].data.size();
      requests[camera].rotation = Rotation::deg90_cw;
      requests[camera].verify_data_crc = true;
      requests[camera].expected_data_crc32 = descriptors[camera].data_crc32;
    }

    ImagePreparationPool pool(options.workers);
    std::array<ImagePreparationResult, 4> results;
    for (unsigned warmup = 0; warmup < 3; ++warmup) {
      if (!pool.prepare(requests, results, error)) {
        throw std::runtime_error("warmup failed: " + error);
      }
    }

    std::vector<double> latency_ms;
    latency_ms.reserve(options.iterations);
    std::uint64_t crc_worker_ns = 0;
    std::uint64_t transform_worker_ns = 0;
    const auto run_start = std::chrono::steady_clock::now();
    for (std::size_t iteration = 0; iteration < options.iterations;
         ++iteration) {
      const auto group_start = std::chrono::steady_clock::now();
      if (!pool.prepare(requests, results, error)) {
        throw std::runtime_error("preparation failed: " + error);
      }
      const auto group_elapsed = std::chrono::steady_clock::now() - group_start;
      latency_ms.push_back(
          std::chrono::duration<double, std::milli>(group_elapsed).count());
      for (std::size_t camera = 0; camera < 4; ++camera) {
        const auto& result = results[camera];
        if (!result.present || !result.success || result.crc_mismatch) {
          throw std::runtime_error("camera preparation failed: " +
                                   result.error);
        }
        if (result.image.width != output_width ||
            result.image.height != output_height ||
            result.image.step != output_width * 2U ||
            result.image.data.size() != output_bytes_per_group / 4U) {
          throw std::runtime_error("unexpected benchmark output geometry");
        }
        crc_worker_ns += result.crc_wall_ns;
        transform_worker_ns += result.transform_wall_ns;
      }
    }
    const auto run_elapsed = std::chrono::steady_clock::now() - run_start;
    const double elapsed_seconds =
        std::chrono::duration<double>(run_elapsed).count();
    const double groups_per_second =
        static_cast<double>(options.iterations) / elapsed_seconds;

    // Validate actual sample placement after the final timed group. This is a
    // correctness benchmark, not merely a byte-throughput loop.
    for (std::size_t camera = 0; camera < 4; ++camera) {
      for (const std::uint32_t sy : {0U, 31U, 32U, 511U, 1279U}) {
        for (const std::uint32_t sx : {0U, 31U, 32U, 511U, 1087U}) {
          const std::uint32_t dx = source_height - 1U - sy;
          const std::uint32_t dy = sx;
          const auto output_offset =
              (static_cast<std::size_t>(dy) * output_width + dx) * 2U;
          const auto source_offset =
              static_cast<std::size_t>(sy) * source_width + sx;
          if (load_le16(results[camera].image.data, output_offset) !=
              source_samples[camera][source_offset]) {
            throw std::runtime_error("rotated sample mismatch");
          }
        }
      }
    }

    const double mebibytes_per_second =
        static_cast<double>(output_bytes_per_group) *
        static_cast<double>(options.iterations) / elapsed_seconds /
        (1024.0 * 1024.0);
    std::cout << std::fixed << std::setprecision(3)
              << "mode=offline_core_not_usb_not_dds\n"
              << "workers=" << pool.worker_count() << "\n"
              << "iterations=" << options.iterations << "\n"
              << "groups_per_second=" << groups_per_second << "\n"
              << "output_mib_per_second=" << mebibytes_per_second << "\n"
              << "group_latency_ms_p50=" << percentile(latency_ms, 0.50)
              << "\n"
              << "group_latency_ms_p95=" << percentile(latency_ms, 0.95)
              << "\n"
              << "group_latency_ms_p99=" << percentile(latency_ms, 0.99)
              << "\n"
              << "group_latency_ms_max="
              << *std::max_element(latency_ms.begin(), latency_ms.end())
              << "\n"
              << "crc_worker_ms_total="
              << static_cast<double>(crc_worker_ns) / 1000000.0 << "\n"
              << "transform_worker_ms_total="
              << static_cast<double>(transform_worker_ns) / 1000000.0 << "\n"
              << "minimum_groups_per_second="
              << options.minimum_groups_per_second << "\n";
    if (groups_per_second < options.minimum_groups_per_second) {
      std::cerr << "FAIL: image preparation throughput is below the requested "
                   "gate; DDS publication headroom is not established\n";
      return 1;
    }
    std::cout << "result=PASS\n";
    return 0;
  } catch (const std::exception& exception) {
    std::cerr << "orbvi_4p_driver_image_benchmark: " << exception.what() << '\n';
    return 2;
  }
}
