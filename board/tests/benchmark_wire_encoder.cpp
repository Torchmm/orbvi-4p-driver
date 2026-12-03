#include "orbvi_usb/board/wire_encoder.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <new>
#include <stdexcept>
#include <vector>

namespace allocation_tracking {
thread_local bool enabled = false;
thread_local std::size_t calls = 0;
thread_local std::size_t requested_bytes = 0;
thread_local std::size_t largest_request = 0;

void account(std::size_t size) noexcept {
  if (!enabled) return;
  ++calls;
  requested_bytes += size;
  largest_request = std::max(largest_request, size);
}
}  // namespace allocation_tracking

void* operator new(std::size_t size) {
  const std::size_t allocation_size = size == 0 ? 1 : size;
  void* pointer = std::malloc(allocation_size);
  if (!pointer) throw std::bad_alloc();
  allocation_tracking::account(size);
  return pointer;
}

void* operator new[](std::size_t size) {
  return ::operator new(size);
}

void operator delete(void* pointer) noexcept { std::free(pointer); }
void operator delete[](void* pointer) noexcept { std::free(pointer); }
void operator delete(void* pointer, std::size_t) noexcept {
  std::free(pointer);
}
void operator delete[](void* pointer, std::size_t) noexcept {
  std::free(pointer);
}

namespace board = orbvi::usb::board;

namespace {

constexpr std::uint32_t kWidth = 1088;
constexpr std::uint32_t kHeight = 1280;
constexpr std::uint32_t kStride = 2176;
constexpr std::size_t kFrameBytes =
    static_cast<std::size_t>(kStride) * kHeight;
constexpr std::size_t kDefaultBatchFrames = 16;
constexpr std::size_t kMaximumBatchFrames = 256;

std::size_t batch_frame_count() {
  const char* text = std::getenv("ORBVI_WIRE_BENCH_FRAMES");
  if (!text || !*text) return kDefaultBatchFrames;
  char* end = nullptr;
  const unsigned long value = std::strtoul(text, &end, 10);
  if (!end || *end || value == 0 || value > kMaximumBatchFrames) {
    throw std::runtime_error(
        "ORBVI_WIRE_BENCH_FRAMES must be in the range 1..256");
  }
  return static_cast<std::size_t>(value);
}

std::array<std::uint8_t, 16> make_id(std::uint8_t base) {
  std::array<std::uint8_t, 16> result{};
  for (std::size_t index = 0; index < result.size(); ++index) {
    result[index] = static_cast<std::uint8_t>(base + index);
  }
  return result;
}

board::SessionMetadata make_metadata() {
  board::SessionMetadata result;
  result.capabilities =
      board::kCapabilityImage | board::kCapabilityImu |
      board::kCapabilityFourCameraFsync |
      board::kCapabilityPeriodicSession;
  result.generation = 1;
  result.boot_id = make_id(0x20);
  result.producer_start_monotonic_ns = 1000000000ULL;
  result.group_tolerance_ns = 100000;
  result.camera_mask = 0x0f;
  result.maximum_payload_size = 64U * 1024U * 1024U;
  result.image_payload_version = 1;
  result.imu_payload_version = 2;
  return result;
}

board::OwnedRawFrame make_frame() {
  board::OwnedRawFrame result;
  result.camera_id = 0;
  result.frame_id = 1;
  result.width = kWidth;
  result.height = kHeight;
  result.stride = kStride;
  result.pixel_format = board::RawPixelFormat::raw10_le16_lsb;
  result.color_filter = board::RawColorFilter::mono;
  result.sensor_timestamp_ns = 5000000000ULL;
  result.system_timestamp_ns = 5000000100ULL;
  result.pixels.resize(kFrameBytes);
  std::uint32_t state = 0x5eed1234U;
  for (auto& byte : result.pixels) {
    state = state * 1664525U + 1013904223U;
    byte = static_cast<std::uint8_t>(state >> 24U);
  }
  return result;
}

struct RunStatistics {
  std::size_t frames = 0;
  std::uint64_t input_bytes = 0;
  std::uint64_t wire_bytes = 0;
  std::size_t allocation_calls = 0;
  std::size_t allocated_bytes = 0;
  std::size_t largest_allocation = 0;
  std::size_t output_capacity = 0;
  std::uint64_t checksum = 0;
  double seconds = 0.0;
};

RunStatistics run(board::WireEncoder& encoder,
                  const board::OwnedRawFrame& frame,
                  std::size_t frames) {
  RunStatistics result;
  result.frames = frames;
  allocation_tracking::calls = 0;
  allocation_tracking::requested_bytes = 0;
  allocation_tracking::largest_request = 0;
  const auto start = std::chrono::steady_clock::now();
  allocation_tracking::enabled = true;
  for (std::size_t index = 0; index < frames; ++index) {
    const auto encoded = encoder.image(
        frame, static_cast<std::uint32_t>(100U + index / 4U));
    result.input_bytes += frame.pixels.size();
    result.wire_bytes += encoded.size();
    result.output_capacity = std::max(result.output_capacity,
                                      encoded.capacity());
    result.checksum += encoded[index % encoded.size()];
  }
  allocation_tracking::enabled = false;
  result.seconds = std::chrono::duration<double>(
                       std::chrono::steady_clock::now() - start)
                       .count();
  result.allocation_calls = allocation_tracking::calls;
  result.allocated_bytes = allocation_tracking::requested_bytes;
  result.largest_allocation = allocation_tracking::largest_request;
  return result;
}

void print_run(const char* label, const RunStatistics& run) {
  const double input_megabytes =
      static_cast<double>(run.input_bytes) / 1000000.0;
  const double wire_megabytes =
      static_cast<double>(run.wire_bytes) / 1000000.0;
  std::cout << label << ": frames=" << run.frames
            << " seconds=" << run.seconds
            << " input_MBps=" << input_megabytes / run.seconds
            << " wire_MBps=" << wire_megabytes / run.seconds
            << " allocation_calls=" << run.allocation_calls
            << " allocated_bytes=" << run.allocated_bytes
            << " largest_allocation=" << run.largest_allocation
            << " output_capacity=" << run.output_capacity
            << " checksum=" << run.checksum << '\n';
}

}  // namespace

int main() {
  auto frame = make_frame();
  board::WireEncoder encoder(make_id(0x80), make_metadata());
  static_cast<void>(encoder.initial_session());

  // Warm caches and one-time static CRC table initialization outside timing.
  static_cast<void>(encoder.image(frame, 0));
  const auto single = run(encoder, frame, 1);
  const auto batch = run(encoder, frame, batch_frame_count());

  std::cout << std::fixed << std::setprecision(2)
            << "WireEncoder host-memory benchmark only; this is not USB, "
               "FunctionFS, or board throughput.\n"
            << "geometry=" << kWidth << 'x' << kHeight
            << " stride=" << kStride << " frame_bytes=" << kFrameBytes
            << "\nAllocation counters cover WireEncoder::image() only; the "
               "input frame was allocated before measurement.\n";
  print_run("single", single);
  print_run("batch", batch);
  return 0;
}
