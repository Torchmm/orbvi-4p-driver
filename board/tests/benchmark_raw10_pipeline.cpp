#include "orbvi_usb/board/raw10_codec.hpp"
#include "orbvi_usb/board/wire_encoder.hpp"

#include "benchmark_gate.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace board = orbvi::usb::board;

namespace {

using Clock = std::chrono::steady_clock;
constexpr std::uint32_t kWidth = 1088;
constexpr std::uint32_t kHeight = 1280;
constexpr std::uint32_t kContainerStride = kWidth * 2U;
constexpr double kRequiredPackedBytesPerSecond =
    static_cast<double>(kWidth) * kHeight * 5.0 / 4.0 * 4.0 * 30.0;
constexpr double kRequiredFramesPerSecond = 4.0 * 30.0;

std::uint64_t iterations() {
  constexpr std::uint64_t default_iterations = 32;
  const char* text = std::getenv("ORBVI_RAW10_BENCH_FRAMES");
  if (!text || !*text) return default_iterations;
  char* end = nullptr;
  const unsigned long long value = std::strtoull(text, &end, 10);
  if (!end || *end != '\0' || value == 0 || value > 10000) {
    throw std::invalid_argument(
        "ORBVI_RAW10_BENCH_FRAMES must be in 1..10000");
  }
  return static_cast<std::uint64_t>(value);
}

board::OwnedRawFrame source_frame() {
  board::OwnedRawFrame frame;
  frame.camera_id = 0;
  frame.frame_id = 1;
  frame.width = kWidth;
  frame.height = kHeight;
  frame.stride = kContainerStride;
  frame.pixel_format = board::RawPixelFormat::raw10_le16_lsb;
  frame.color_filter = board::RawColorFilter::rggb;
  frame.sensor_timestamp_ns = 1000000;
  frame.system_timestamp_ns = 1000100;
  frame.pixels.resize(static_cast<std::size_t>(frame.stride) * frame.height);
  for (std::uint32_t y = 0; y < frame.height; ++y) {
    for (std::uint32_t x = 0; x < frame.width; ++x) {
      const std::uint16_t sample =
          static_cast<std::uint16_t>((x * 17U + y * 13U) & 0x03ffU);
      std::uint8_t* destination =
          frame.pixels.data() + static_cast<std::size_t>(y) * frame.stride +
          x * 2U;
      destination[0] = static_cast<std::uint8_t>(sample);
      destination[1] = static_cast<std::uint8_t>(sample >> 8U);
    }
  }
  return frame;
}

board::SessionMetadata metadata() {
  board::SessionMetadata value;
  value.capabilities =
      board::kCapabilityImage | board::kCapabilityPeriodicSession;
  value.generation = 1;
  for (std::size_t index = 0; index < value.boot_id.size(); ++index) {
    value.boot_id[index] = static_cast<std::uint8_t>(index + 1U);
  }
  value.producer_start_monotonic_ns = 1;
  value.camera_mask = 1;
  value.group_tolerance_ns = 0;
  value.image_payload_version = 1;
  value.imu_payload_version = 0;
  return value;
}

board::WireEncoder encoder(std::uint8_t seed) {
  std::array<std::uint8_t, 16> session{};
  for (std::size_t index = 0; index < session.size(); ++index) {
    session[index] = static_cast<std::uint8_t>(seed + index);
  }
  return board::WireEncoder(session, metadata());
}

double seconds(Clock::time_point start, Clock::time_point finish) {
  return std::chrono::duration<double>(finish - start).count();
}

struct Rate {
  double frames_per_second = 0;
  double packed_megabytes_per_second = 0;
  double source_megabytes_per_second = 0;
};

Rate rate(std::uint64_t count, std::size_t source_bytes,
          std::size_t packed_bytes, double elapsed_seconds) {
  Rate result;
  result.frames_per_second = static_cast<double>(count) / elapsed_seconds;
  result.packed_megabytes_per_second =
      static_cast<double>(count) * packed_bytes / elapsed_seconds / 1.0e6;
  result.source_megabytes_per_second =
      static_cast<double>(count) * source_bytes / elapsed_seconds / 1.0e6;
  return result;
}

bool meets_target(const Rate& value) {
  return value.frames_per_second >= kRequiredFramesPerSecond &&
         value.packed_megabytes_per_second >=
             kRequiredPackedBytesPerSecond / 1.0e6;
}

}  // namespace

int main() {
  try {
    const std::uint64_t count = iterations();
    const board::OwnedRawFrame source = source_frame();
    board::OwnedRawFrame packed;
    std::string error;
    if (!board::convert_raw10_frame(
            source, board::RawPixelFormat::raw10_mipi_packed, 0, packed,
            error)) {
      throw std::runtime_error("RAW10 warm-up pack failed: " + error);
    }
    const std::size_t expected_packed_stride =
        static_cast<std::size_t>(kWidth / 4U) * 5U;
    if (packed.stride != expected_packed_stride ||
        packed.pixels.size() != expected_packed_stride * kHeight) {
      throw std::runtime_error("packed RAW10 geometry mismatch");
    }

    std::uint64_t sink = 0;
    const auto pack_start = Clock::now();
    for (std::uint64_t index = 0; index < count; ++index) {
      if (!board::convert_raw10_frame(
              source, board::RawPixelFormat::raw10_mipi_packed, 0, packed,
              error)) {
        throw std::runtime_error("RAW10 pack failed: " + error);
      }
      sink += packed.pixels[(index * 7919U) % packed.pixels.size()];
    }
    const auto pack_finish = Clock::now();
    const Rate pack_rate =
        rate(count, source.pixels.size(), packed.pixels.size(),
             seconds(pack_start, pack_finish));

    auto wire = encoder(1);
    sink += wire.initial_session().size();
    std::uint64_t wire_bytes = 0;
    const auto wire_start = Clock::now();
    for (std::uint64_t index = 0; index < count; ++index) {
      packed.frame_id = static_cast<std::uint32_t>(index);
      packed.sensor_timestamp_ns = 1000000U + index;
      packed.system_timestamp_ns = 2000000U + index;
      const auto encoded = wire.image(packed, static_cast<std::uint32_t>(index));
      wire_bytes += encoded.size();
      sink += encoded[(index * 3571U) % encoded.size()];
    }
    const auto wire_finish = Clock::now();
    const Rate wire_rate =
        rate(count, packed.pixels.size(), packed.pixels.size(),
             seconds(wire_start, wire_finish));

    auto pipeline_wire = encoder(33);
    sink += pipeline_wire.initial_session().size();
    std::uint64_t pipeline_wire_bytes = 0;
    const auto pipeline_start = Clock::now();
    for (std::uint64_t index = 0; index < count; ++index) {
      if (!board::convert_raw10_frame(
              source, board::RawPixelFormat::raw10_mipi_packed, 0, packed,
              error)) {
        throw std::runtime_error("pipeline RAW10 pack failed: " + error);
      }
      packed.frame_id = static_cast<std::uint32_t>(index);
      packed.sensor_timestamp_ns = 3000000U + index;
      packed.system_timestamp_ns = 4000000U + index;
      const auto encoded =
          pipeline_wire.image(packed, static_cast<std::uint32_t>(index));
      pipeline_wire_bytes += encoded.size();
      sink += encoded[(index * 1237U) % encoded.size()];
    }
    const auto pipeline_finish = Clock::now();
    const Rate pipeline_rate =
        rate(count, source.pixels.size(), packed.pixels.size(),
             seconds(pipeline_start, pipeline_finish));

    const bool pack_meets = meets_target(pack_rate);
    const bool wire_meets = meets_target(wire_rate);
    const bool pipeline_meets = meets_target(pipeline_rate);
    const int result = orbvi::usb::board::benchmark::exit_code(
        pack_meets, wire_meets, pipeline_meets);

#if defined(__aarch64__)
    constexpr const char* architecture = "aarch64";
#elif defined(__x86_64__)
    constexpr const char* architecture = "x86_64";
#else
    constexpr const char* architecture = "other";
#endif
    std::cout << std::fixed << std::setprecision(2)
              << "architecture=" << architecture << '\n'
              << "frames=" << count << '\n'
              << "source_bytes_per_frame=" << source.pixels.size() << '\n'
              << "packed_bytes_per_frame=" << packed.pixels.size() << '\n'
              << "required_frames_per_second=" << kRequiredFramesPerSecond
              << '\n'
              << "required_packed_MBps="
              << kRequiredPackedBytesPerSecond / 1.0e6 << '\n'
              << "pack_frames_per_second=" << pack_rate.frames_per_second
              << '\n'
              << "pack_source_MBps=" << pack_rate.source_megabytes_per_second
              << '\n'
              << "pack_output_MBps=" << pack_rate.packed_megabytes_per_second
              << '\n'
              << "pack_meets_4cam30=" << (pack_meets ? 1 : 0)
              << '\n'
              << "wire_frames_per_second=" << wire_rate.frames_per_second
              << '\n'
              << "wire_packed_input_MBps="
              << wire_rate.packed_megabytes_per_second << '\n'
              << "wire_output_MBps="
              << static_cast<double>(wire_bytes) /
                     seconds(wire_start, wire_finish) / 1.0e6
              << '\n'
              << "wire_meets_4cam30=" << (wire_meets ? 1 : 0)
              << '\n'
              << "pipeline_frames_per_second="
              << pipeline_rate.frames_per_second << '\n'
              << "pipeline_source_MBps="
              << pipeline_rate.source_megabytes_per_second << '\n'
              << "pipeline_packed_MBps="
              << pipeline_rate.packed_megabytes_per_second << '\n'
              << "pipeline_wire_MBps="
              << static_cast<double>(pipeline_wire_bytes) /
                     seconds(pipeline_start, pipeline_finish) / 1.0e6
              << '\n'
              << "pipeline_meets_4cam30="
              << (pipeline_meets ? 1 : 0) << '\n'
              << "overall_meets_4cam30=" << (result == 0 ? 1 : 0) << '\n'
              << "benchmark_exit_code=" << result << '\n'
              << "sink=" << sink << '\n';
    return result;
  } catch (const std::exception& error) {
    std::cerr << "benchmark_raw10_pipeline: " << error.what() << '\n';
    return 2;
  }
}
