#pragma once

#include "orbvi_usb/board/types.hpp"

#include <array>
#include <atomic>
#include <cstdint>
#include <csignal>
#include <functional>
#include <memory>
#include <string>

namespace orbvi::usb::board {

struct IioFsyncTuple {
  std::uint8_t event = 0;
  std::uint16_t delta_ticks = 0;
  std::uint32_t sequence = 0;
  std::uint32_t generation = 0;
  std::uint64_t sensor_timestamp_ticks = 0;
  std::int64_t timestamp_ns = 0;
};

bool operator==(const IioFsyncTuple& left,
                const IioFsyncTuple& right) noexcept;
bool operator!=(const IioFsyncTuple& left,
                const IioFsyncTuple& right) noexcept;

struct IioSample {
  // Increments for every accel/gyro pairing attempt, including a rejected
  // attempt. A rejected attempt therefore creates an observable wire gap.
  std::uint64_t sample_sequence = 0;
  std::int64_t timestamp_ns = 0;
  std::int64_t accel_timestamp_ns = 0;
  std::int64_t gyro_timestamp_ns = 0;
  std::array<float, 3> accel_mps2{};
  std::array<float, 3> gyro_radps{};
  float temperature_c = 0.0F;
  bool pair_validated = false;
  bool fsync_valid = false;
  IioFsyncTuple fsync{};
};

// Convert a validated hardware sample to the transport-owned representation
// consumed by AsyncPublisher. WireEncoder derives the common X5US timestamp
// from the two original IIO timestamps.
ImuSample to_transport_sample(const IioSample& sample) noexcept;

struct IioSourceOptions {
  std::string sysfs_root = "/sys/bus/iio/devices";
  std::string device_root = "/dev";
  std::uint32_t sample_rate_hz = 1000;
  std::uint32_t buffer_length = 256;
  std::uint32_t watermark = 1;
  std::uint32_t poll_timeout_ms = 250;
  std::uint32_t stalled_timeout_ms = 3000;
  std::uint64_t maximum_pair_skew_ns = 2000000;
  std::uint64_t maximum_samples = 0;
  // When both devices expose the six FSYNC scan fields, reject a pair unless
  // the complete accel and gyro tuples are identical.
  bool require_matching_fsync_tuple = true;
};

struct IioSourceMetrics {
  std::uint64_t accel_rows = 0;
  std::uint64_t gyro_rows = 0;
  std::uint64_t pairing_attempts = 0;
  std::uint64_t emitted_samples = 0;
  std::uint64_t timestamp_pair_rejections = 0;
  std::uint64_t fsync_pair_rejections = 0;
  std::uint64_t fsync_events = 0;
  bool fsync_fields_available = false;
};

using IioSampleCallback = std::function<bool(IioSample&&)>;
using IioReadyCallback = std::function<void()>;

class IioSource {
 public:
  explicit IioSource(IioSourceOptions options = {});
  ~IioSource();
  IioSource(const IioSource&) = delete;
  IioSource& operator=(const IioSource&) = delete;

  // Single-use. The source refuses to steal an enabled IIO buffer. Every
  // sampling-frequency, buffer and scan-element setting it changes is restored
  // on all exit paths. Return values follow X5CameraGroup::run(). When
  // supplied, ready_callback runs exactly once on the run thread after both
  // buffers are configured and enabled, on entry to the sampling loop. It is
  // not invoked after initialization failure or a pre-existing stop request.
  // A thrown exception fails the run and still restores every saved setting.
  int run(const IioSampleCallback& callback,
          const volatile sig_atomic_t* signal_stop = nullptr,
          const IioReadyCallback& ready_callback = {});
  void request_stop() noexcept;
  [[nodiscard]] IioSourceMetrics metrics() const noexcept;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace orbvi::usb::board
