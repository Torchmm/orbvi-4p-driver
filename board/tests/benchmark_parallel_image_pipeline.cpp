#include "orbvi_usb/board/parallel_image_processor.hpp"
#include "orbvi_usb/board/wire_encoder.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace board = orbvi::usb::board;

namespace {

using Clock = std::chrono::steady_clock;
constexpr std::uint32_t kWidth = 1088;
constexpr std::uint32_t kHeight = 1280;
constexpr std::uint32_t kContainerStride = kWidth * 2U;
constexpr double kRequiredFramesPerSecond = 4.0 * 30.0;
constexpr double kRequiredPackedBytesPerSecond =
    static_cast<double>(kWidth) * kHeight * 5.0 / 4.0 *
    kRequiredFramesPerSecond;

std::uint64_t environment_integer(const char* name,
                                  std::uint64_t default_value,
                                  std::uint64_t maximum) {
  const char* text = std::getenv(name);
  if (!text || !*text) return default_value;
  char* end = nullptr;
  const unsigned long long value = std::strtoull(text, &end, 10);
  if (!end || *end != '\0' || value == 0 || value > maximum) {
    throw std::invalid_argument(std::string(name) + " must be in 1.." +
                                std::to_string(maximum));
  }
  return static_cast<std::uint64_t>(value);
}

board::OwnedRawFrame source_frame(std::uint32_t camera) {
  board::OwnedRawFrame frame;
  frame.camera_id = camera;
  frame.frame_id = camera;
  frame.width = kWidth;
  frame.height = kHeight;
  frame.stride = kContainerStride;
  frame.pixel_format = board::RawPixelFormat::raw10_le16_lsb;
  frame.color_filter = board::RawColorFilter::rggb;
  frame.sensor_timestamp_ns = 1000000U + camera;
  frame.system_timestamp_ns = 1000100U + camera;
  frame.pixels.resize(static_cast<std::size_t>(frame.stride) * frame.height);
  for (std::uint32_t y = 0; y < frame.height; ++y) {
    for (std::uint32_t x = 0; x < frame.width; ++x) {
      const std::uint16_t sample = static_cast<std::uint16_t>(
          (x * 17U + y * 13U + camera * 101U) & 0x03ffU);
      std::uint8_t* destination =
          frame.pixels.data() + static_cast<std::size_t>(y) * frame.stride +
          x * 2U;
      destination[0] = static_cast<std::uint8_t>(sample);
      destination[1] = static_cast<std::uint8_t>(sample >> 8U);
    }
  }
  frame.pixels[0] = static_cast<std::uint8_t>(frame.frame_id);
  frame.pixels[1] = static_cast<std::uint8_t>(frame.frame_id >> 8U);
  return frame;
}

board::RawFrameGroup source_group() {
  board::RawFrameGroup group;
  group.camera_mask = 0x0f;
  group.max_skew_ns = 10;
  for (std::uint32_t camera = 0; camera < group.frames.size(); ++camera) {
    group.frames[camera] = source_frame(camera);
  }
  return group;
}

board::SessionMetadata metadata() {
  board::SessionMetadata value;
  value.capabilities = board::kCapabilityImage |
                       board::kCapabilityFourCameraFsync |
                       board::kCapabilityPeriodicSession;
  value.generation = 1;
  for (std::size_t index = 0; index < value.boot_id.size(); ++index) {
    value.boot_id[index] = static_cast<std::uint8_t>(index + 1U);
  }
  value.producer_start_monotonic_ns = 1;
  value.camera_mask = 0x0f;
  value.group_tolerance_ns = 1;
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

}  // namespace

int main() {
  try {
    const std::uint64_t groups = environment_integer(
        "ORBVI_PARALLEL_BENCH_GROUPS", 16, 10000);
    const std::size_t workers = static_cast<std::size_t>(environment_integer(
        "ORBVI_IMAGE_WORKERS", 4, 4));
    auto group = source_group();
    board::ParallelImageGroupProcessor processor(workers);
    std::string error;

    auto warm_encoder = encoder(1);
    static_cast<void>(warm_encoder.initial_session());
    board::PreparedImageGroup prepared;
    if (!processor.prepare(warm_encoder, group,
                           warm_encoder.next_sequence(), true, prepared,
                           error)) {
      throw std::runtime_error("parallel warm-up failed: " + error);
    }

    auto wire = encoder(33);
    std::uint64_t sink = wire.initial_session().size();
    std::uint64_t input_bytes = 0;
    std::uint64_t packed_bytes = 0;
    std::uint64_t wire_bytes = 0;
    std::uint64_t worker_nanoseconds = 0;
    std::uint64_t processor_wall_nanoseconds = 0;
    const auto start = Clock::now();
    for (std::uint64_t index = 0; index < groups; ++index) {
      group.group_id = static_cast<std::uint32_t>(index);
      for (std::uint32_t camera = 0; camera < group.frames.size(); ++camera) {
        group.frames[camera].frame_id =
            static_cast<std::uint32_t>(index * 4U + camera);
        const std::uint16_t carrier =
            static_cast<std::uint16_t>(group.frames[camera].frame_id);
        group.frames[camera].pixels[0] =
            static_cast<std::uint8_t>(carrier);
        group.frames[camera].pixels[1] =
            static_cast<std::uint8_t>(carrier >> 8U);
        group.frames[camera].sensor_timestamp_ns =
            1000000U + index * 100U + camera;
        group.frames[camera].system_timestamp_ns =
            2000000U + index * 100U + camera;
      }
      if (!processor.prepare(wire, group, wire.next_sequence(), true,
                             prepared, error)) {
        throw std::runtime_error("parallel group failed: " + error);
      }
      wire.commit_image_sequences(prepared.first_sequence,
                                  prepared.frame_count);
      input_bytes += prepared.input_bytes;
      packed_bytes += prepared.packed_bytes;
      wire_bytes += prepared.wire_bytes;
      worker_nanoseconds += prepared.worker_nanoseconds;
      processor_wall_nanoseconds += prepared.wall_nanoseconds;
      for (std::uint32_t camera = 0; camera < prepared.records.size(); ++camera) {
        const auto& record = prepared.records[camera];
        sink += record[(index * 7919U + camera * 3571U) % record.size()];
      }
    }
    const auto finish = Clock::now();
    const double elapsed = seconds(start, finish);
    const double frame_count = static_cast<double>(groups * 4U);
    const double frames_per_second = frame_count / elapsed;
    const double input_MBps =
        static_cast<double>(input_bytes) / elapsed / 1.0e6;
    const double packed_MBps =
        static_cast<double>(packed_bytes) / elapsed / 1.0e6;
    const double wire_MBps =
        static_cast<double>(wire_bytes) / elapsed / 1.0e6;
    const bool meets =
        frames_per_second >= kRequiredFramesPerSecond &&
        packed_MBps >= kRequiredPackedBytesPerSecond / 1.0e6;

#if defined(__aarch64__)
    constexpr const char* architecture = "aarch64";
#elif defined(__x86_64__)
    constexpr const char* architecture = "x86_64";
#else
    constexpr const char* architecture = "other";
#endif
    std::cout << std::fixed << std::setprecision(2)
              << "architecture=" << architecture << '\n'
              << "workers=" << workers << '\n'
              << "groups=" << groups << '\n'
              << "frames=" << groups * 4U << '\n'
              << "required_frames_per_second=" << kRequiredFramesPerSecond
              << '\n'
              << "required_packed_MBps="
              << kRequiredPackedBytesPerSecond / 1.0e6 << '\n'
              << "parallel_frames_per_second=" << frames_per_second << '\n'
              << "parallel_input_MBps=" << input_MBps << '\n'
              << "parallel_packed_MBps=" << packed_MBps << '\n'
              << "parallel_wire_MBps=" << wire_MBps << '\n'
              << "processor_wall_ms="
              << static_cast<double>(processor_wall_nanoseconds) / 1.0e6
              << '\n'
              << "worker_cpu_ms="
              << static_cast<double>(worker_nanoseconds) / 1.0e6 << '\n'
              << "parallel_meets_4cam30=" << (meets ? 1 : 0) << '\n'
              << "benchmark_exit_code=" << (meets ? 0 : 1) << '\n'
              << "sink=" << sink << '\n';
    return meets ? 0 : 1;
  } catch (const std::exception& exception) {
    std::cerr << "benchmark_parallel_image_pipeline: " << exception.what()
              << '\n';
    return 2;
  }
}
