#include "orbvi_usb/board/async_publisher.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace board = orbvi::usb::board;

namespace {

using Clock = std::chrono::steady_clock;
constexpr std::uint32_t kWidth = 1088;
constexpr std::uint32_t kHeight = 1280;
constexpr std::uint32_t kContainerStride = kWidth * 2U;
constexpr double kDefaultTransportMBps = 215.68;
constexpr std::size_t kDefaultGroups = 12;
constexpr std::size_t kImuPerGroup = 34;
constexpr double kRequiredPackedMBps =
    static_cast<double>(kWidth) * kHeight * 5.0 / 4.0 * 4.0 * 30.0 / 1.0e6;

double environment_rate() {
  const char* text = std::getenv("ORBVI_PUBLISHER_BENCH_MBPS");
  if (!text || !*text) return kDefaultTransportMBps;
  char* end = nullptr;
  const double value = std::strtod(text, &end);
  if (!end || *end != '\0' || !std::isfinite(value) || value <= 1.0 ||
      value > 10000.0) {
    throw std::invalid_argument(
        "ORBVI_PUBLISHER_BENCH_MBPS must be in (1,10000]");
  }
  return value;
}

double environment_minimum_rate() {
  const char* text = std::getenv("ORBVI_PUBLISHER_BENCH_MIN_MBPS");
  if (!text || !*text) return kRequiredPackedMBps;
  char* end = nullptr;
  const double value = std::strtod(text, &end);
  if (!end || *end != '\0' || !std::isfinite(value) || value < 0.0 ||
      value > 10000.0) {
    throw std::invalid_argument(
        "ORBVI_PUBLISHER_BENCH_MIN_MBPS must be in [0,10000]");
  }
  return value;
}

std::size_t environment_groups() {
  const char* text = std::getenv("ORBVI_PUBLISHER_BENCH_GROUPS");
  if (!text || !*text) return kDefaultGroups;
  char* end = nullptr;
  const unsigned long value = std::strtoul(text, &end, 10);
  if (!end || *end != '\0' || value < 3 || value > 64) {
    throw std::invalid_argument(
        "ORBVI_PUBLISHER_BENCH_GROUPS must be in 3..64");
  }
  return static_cast<std::size_t>(value);
}

struct RateState {
  std::mutex mutex;
  Clock::time_point first_payload{};
  Clock::time_point last_payload{};
  std::uint64_t payload_bytes = 0;
  bool have_payload = false;
};

class RateLimitedStream final : public board::ByteStream {
 public:
  RateLimitedStream(std::shared_ptr<RateState> state, double bytes_per_second)
      : state_(std::move(state)), bytes_per_second_(bytes_per_second) {}

  bool connect(const std::string&, std::string& error) override {
    open_ = true;
    writes_ = 0;
    error.clear();
    return true;
  }

  bool write_all(const std::uint8_t* data, std::size_t size,
                 std::string& error) override {
    if (!open_ || (size != 0 && !data)) {
      error = "rate-limited stream is closed or has null input";
      return false;
    }
    ++writes_;
    // Restart delimiter and SESSION_INITIAL are setup, not sustained payload.
    if (writes_ <= 2 || size == 0) {
      error.clear();
      return true;
    }

    Clock::time_point deadline;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      if (!state_->have_payload) {
        state_->have_payload = true;
        state_->first_payload = Clock::now();
      }
      if (size > std::numeric_limits<std::uint64_t>::max() -
                     state_->payload_bytes) {
        error = "rate-limited byte counter overflow";
        return false;
      }
      state_->payload_bytes += size;
      const auto elapsed = std::chrono::duration<double>(
          static_cast<double>(state_->payload_bytes) / bytes_per_second_);
      deadline = state_->first_payload +
                 std::chrono::duration_cast<Clock::duration>(elapsed);
    }
    std::this_thread::sleep_until(deadline);
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      state_->last_payload = Clock::now();
    }
    error.clear();
    return true;
  }

  void close() noexcept override { open_ = false; }

 private:
  std::shared_ptr<RateState> state_;
  double bytes_per_second_ = 0.0;
  std::size_t writes_ = 0;
  bool open_ = false;
};

board::RawFrameGroup base_group() {
  board::RawFrameGroup group;
  group.camera_mask = 0x0f;
  group.max_skew_ns = 100;
  for (std::uint32_t camera = 0; camera < group.frames.size(); ++camera) {
    auto& frame = group.frames[camera];
    frame.camera_id = camera;
    frame.width = kWidth;
    frame.height = kHeight;
    frame.stride = kContainerStride;
    frame.pixel_format = board::RawPixelFormat::raw10_le16_lsb;
    frame.color_filter = board::RawColorFilter::rggb;
    frame.pixels.resize(static_cast<std::size_t>(frame.stride) * frame.height);
    for (std::uint32_t y = 0; y < frame.height; ++y) {
      for (std::uint32_t x = 0; x < frame.width; ++x) {
        const std::uint16_t sample = static_cast<std::uint16_t>(
            (x * 17U + y * 13U + camera * 101U) & 0x03ffU);
        auto* destination = frame.pixels.data() +
                            static_cast<std::size_t>(y) * frame.stride +
                            x * 2U;
        destination[0] = static_cast<std::uint8_t>(sample);
        destination[1] = static_cast<std::uint8_t>(sample >> 8U);
      }
    }
  }
  return group;
}

board::PublisherOptions options(std::size_t groups) {
  board::PublisherOptions result;
  result.image_queue_groups = groups;
  const std::size_t group_bytes =
      static_cast<std::size_t>(kContainerStride) * kHeight * 4U;
  result.image_queue_bytes = group_bytes * groups + 1U;
  result.image_workers = 4;
  result.pack_raw10 = true;
  result.imu_queue_samples = groups * kImuPerGroup + 1U;
  result.imu_burst_after_group = 64;
  result.reconnect_interval = std::chrono::milliseconds(10);
  result.send_timeout = std::chrono::seconds(2);
  result.session_interval = std::chrono::seconds(60);
  result.session.capabilities =
      board::kCapabilityImage | board::kCapabilityImu |
      board::kCapabilityFourCameraFsync |
      board::kCapabilityPeriodicSession;
  result.session.generation = 1;
  for (std::size_t index = 0; index < result.session.boot_id.size(); ++index) {
    result.session.boot_id[index] = static_cast<std::uint8_t>(index + 1U);
  }
  result.session.producer_start_monotonic_ns = 1;
  result.session.group_tolerance_ns = 1000;
  result.session.camera_mask = 0x0f;
  result.session.maximum_payload_size = 64U * 1024U * 1024U;
  result.session.image_payload_version = 1;
  result.session.imu_payload_version = 2;
  return result;
}

board::ImuSample imu_sample(std::uint64_t sequence) {
  board::ImuSample sample;
  sample.sample_sequence = sequence;
  sample.accel_mps2 = {1.0F, 2.0F, 3.0F};
  sample.gyro_radps = {4.0F, 5.0F, 6.0F};
  sample.temperature_c = 25.0F;
  sample.accel_timestamp_ns =
      1000000000LL + static_cast<std::int64_t>(sequence) * 1000000LL;
  sample.gyro_timestamp_ns = sample.accel_timestamp_ns;
  return sample;
}

}  // namespace

int main() {
  try {
    const double transport_MBps = environment_rate();
    const double minimum_MBps = environment_minimum_rate();
    const std::size_t groups = environment_groups();
    auto prototype = base_group();
    std::vector<board::RawFrameGroup> input;
    input.reserve(groups);
    for (std::size_t index = 0; index < groups; ++index) {
      auto group = prototype;
      group.group_id = static_cast<std::uint32_t>(index);
      for (std::size_t camera = 0; camera < group.frames.size(); ++camera) {
        auto& frame = group.frames[camera];
        frame.frame_id = static_cast<std::uint32_t>(index);
        const std::uint16_t carrier =
            static_cast<std::uint16_t>(frame.frame_id);
        frame.pixels[0] = static_cast<std::uint8_t>(carrier);
        frame.pixels[1] = static_cast<std::uint8_t>(carrier >> 8U);
        frame.sensor_timestamp_ns =
            1000000000ULL + index * 33333333ULL + camera * 100ULL;
        frame.system_timestamp_ns = frame.sensor_timestamp_ns + 1000ULL;
      }
      input.push_back(std::move(group));
    }

    auto state = std::make_shared<RateState>();
    board::AsyncPublisher publisher(
        options(groups), [state, transport_MBps] {
          return std::make_unique<RateLimitedStream>(
              state, transport_MBps * 1.0e6);
        });
    publisher.start();
    for (auto& group : input) {
      if (!publisher.enqueue_image_group(std::move(group))) {
        throw std::runtime_error("publisher rejected benchmark image group");
      }
    }
    const std::size_t imu_count = groups * kImuPerGroup;
    for (std::size_t index = 0; index < imu_count; ++index) {
      if (!publisher.enqueue_imu(imu_sample(index))) {
        throw std::runtime_error("publisher rejected benchmark IMU sample");
      }
    }
    if (!publisher.drain_for(std::chrono::seconds(30))) {
      throw std::runtime_error("publisher benchmark drain timed out: " +
                               publisher.last_error());
    }
    publisher.stop();

    const auto metrics = publisher.metrics();
    double transport_seconds = 0.0;
    std::uint64_t transported_bytes = 0;
    {
      std::lock_guard<std::mutex> lock(state->mutex);
      if (state->have_payload) {
        transport_seconds = std::chrono::duration<double>(
                                state->last_payload - state->first_payload)
                                .count();
      }
      transported_bytes = state->payload_bytes;
    }
    if (transport_seconds <= 0.0) {
      throw std::runtime_error("rate-limited stream observed no payload");
    }
    const double actual_wire_MBps =
        static_cast<double>(metrics.image_wire_bytes_prepared) /
        transport_seconds / 1.0e6;
    const double serialized_seconds =
        static_cast<double>(metrics.image_prepare_wall_nanoseconds +
                            metrics.image_send_wall_nanoseconds) /
        1.0e9;
    const double serialized_model_MBps =
        serialized_seconds > 0.0
            ? static_cast<double>(metrics.image_wire_bytes_prepared) /
                  serialized_seconds / 1.0e6
            : 0.0;
    const double pipeline_speedup =
        serialized_model_MBps > 0.0
            ? actual_wire_MBps / serialized_model_MBps
            : 0.0;
    const bool accounting_ok =
        metrics.image_groups_accepted == groups &&
        metrics.image_groups_sent == groups &&
        metrics.image_groups_evicted == 0 &&
        metrics.image_groups_encoding_dropped == 0 &&
        metrics.image_groups_shutdown_dropped == 0 &&
        metrics.imu_samples_accepted == imu_count &&
        metrics.imu_samples_sent == imu_count &&
        metrics.imu_samples_evicted == 0 &&
        metrics.imu_samples_encoding_dropped == 0 &&
        metrics.reconnects == 0 && metrics.fatal_errors == 0;
    const bool overlap_ok = metrics.image_pipeline_jobs >= groups - 1U &&
                            metrics.image_pipeline_stale_preparations == 0;
    // Allow normal sleep/timer jitter, but require the pipelined image stream
    // to stay above the four-camera packed-pixel requirement.
    const bool rate_ok = actual_wire_MBps >= minimum_MBps;
    const bool pass = accounting_ok && overlap_ok && rate_ok;

#if defined(__aarch64__)
    constexpr const char* architecture = "aarch64";
#elif defined(__x86_64__)
    constexpr const char* architecture = "x86_64";
#else
    constexpr const char* architecture = "other";
#endif
    std::cout << std::fixed << std::setprecision(3)
              << "architecture=" << architecture << '\n'
              << "groups=" << groups << '\n'
              << "imu_samples=" << imu_count << '\n'
              << "configured_transport_MBps=" << transport_MBps << '\n'
              << "required_packed_MBps=" << kRequiredPackedMBps << '\n'
              << "minimum_MBps=" << minimum_MBps << '\n'
              << "transported_bytes=" << transported_bytes << '\n'
              << "image_wire_bytes="
              << metrics.image_wire_bytes_prepared << '\n'
              << "transport_seconds=" << transport_seconds << '\n'
              << "pipeline_image_wire_MBps=" << actual_wire_MBps << '\n'
              << "serialized_model_MBps=" << serialized_model_MBps << '\n'
              << "pipeline_speedup=" << pipeline_speedup << '\n'
              << "prepare_wall_ms="
              << static_cast<double>(metrics.image_prepare_wall_nanoseconds) /
                     1.0e6
              << '\n'
              << "send_wall_ms="
              << static_cast<double>(metrics.image_send_wall_nanoseconds) /
                     1.0e6
              << '\n'
              << "pipeline_wait_ms="
              << static_cast<double>(metrics.image_pipeline_wait_nanoseconds) /
                     1.0e6
              << '\n'
              << "pipeline_jobs=" << metrics.image_pipeline_jobs << '\n'
              << "pipeline_stale="
              << metrics.image_pipeline_stale_preparations << '\n'
              << "accounting_ok=" << (accounting_ok ? 1 : 0) << '\n'
              << "overlap_ok=" << (overlap_ok ? 1 : 0) << '\n'
              << "rate_ok=" << (rate_ok ? 1 : 0) << '\n'
              << "benchmark_exit_code=" << (pass ? 0 : 1) << '\n';
    return pass ? 0 : 1;
  } catch (const std::exception& exception) {
    std::cerr << "benchmark_async_publisher_pipeline: " << exception.what()
              << '\n';
    return 2;
  }
}
