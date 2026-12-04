#pragma once

#include "orbvi_usb/time_metadata.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace orbvi::usb::board {

// The values intentionally match orbvi::usb::PixelFormat.  The board side is
// kept independent from libusb so it can be cross-compiled with only the X5
// BSP headers.
enum class RawPixelFormat : std::uint32_t {
  unknown = 0,
  raw10_le16_lsb = 1,       // valid samples are bits [9:0]
  raw10_mipi_packed = 2,    // four samples in five bytes
  raw8 = 3,
  nv12 = 5,
  raw10_le16_msb = 4,       // valid samples are bits [15:6]
};

enum class RawColorFilter : std::uint32_t {
  unknown = 0,
  mono = 1,
  rggb = 2,
  grbg = 3,
  gbrg = 4,
  bggr = 5,
};

struct OwnedRawFrame {
  enum class Orientation : std::uint32_t { native = 0, rotate_90_cw = 1, rotate_180 = 2, rotate_270_cw = 3 };
  std::uint32_t camera_id = 0;
  std::uint32_t frame_id = 0;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  std::uint32_t stride = 0;
  RawPixelFormat pixel_format = RawPixelFormat::unknown;
  RawColorFilter color_filter = RawColorFilter::unknown;
  // Already applied to the stored pixels; receivers must not apply it again.
  Orientation orientation = Orientation::native;
  // Original SDK/VIN timestamps.  Neither value is rewritten as host or ROS
  // time.  sensor_timestamp_ns is placed in the common X5US header and
  // system_timestamp_ns is retained in the image descriptor.
  std::uint64_t sensor_timestamp_ns = 0;
  std::uint64_t system_timestamp_ns = 0;
  TimeSyncMetadata time_sync;
  // Optional SC132GS register snapshot. The register value is an exposure
  // duration, but is not guaranteed to correspond to this exact frame.
  std::uint32_t exposure_duration_us = 0;
  std::uint32_t exposure_lines = 0;
  bool exposure_duration_valid = false;
  // Optional SIF IPI-VSYNC latch. The BSP exposes the common 24 MHz AON RTC
  // latch through timeval at microsecond precision. Preserve the original
  // seconds/useconds as well as the checked nanosecond conversion; this is an
  // SIF/MIPI frame event, not a claim about sensor exposure start.
  bool sif_vsync_timestamp_valid = false;
  std::int64_t sif_vsync_seconds = 0;
  std::int64_t sif_vsync_microseconds = 0;
  std::uint64_t sif_vsync_timestamp_ns = 0;
  std::vector<std::uint8_t> pixels;
};

struct RawFrameGroup {
  std::uint32_t group_id = 0;
  std::uint32_t camera_mask = 0;
  std::uint64_t max_skew_ns = 0;
  std::array<OwnedRawFrame, 4> frames;
  TimeSyncMetadata time_sync;
  std::array<std::uint64_t, 4> camera_synchronized_timestamp_ns{};

  [[nodiscard]] std::size_t byte_size() const noexcept {
    std::size_t result = 0;
    for (std::size_t camera = 0; camera < frames.size(); ++camera) {
      if ((camera_mask & (1U << camera)) != 0) {
        result += frames[camera].pixels.size();
      }
    }
    return result;
  }
};

struct ImuSample {
  std::uint64_t sample_sequence = 0;
  std::array<float, 3> accel_mps2{};
  std::array<float, 3> gyro_radps{};
  float temperature_c = 0.0F;
  std::int64_t accel_timestamp_ns = 0;
  std::int64_t gyro_timestamp_ns = 0;

  bool fsync_valid = false;
  std::int64_t fsync_timestamp_ns = 0;
  std::uint64_t sensor_timestamp_ticks = 0;
  std::uint32_t fsync_sequence = 0;
  std::uint32_t fsync_generation = 0;
  std::uint16_t fsync_delta_ticks = 0;
  std::uint8_t fsync_event = 0;
  TimeSyncMetadata time_sync;
};

struct SessionMetadata {
  std::uint32_t capabilities = 0;
  std::uint64_t generation = 0;
  std::array<std::uint8_t, 16> boot_id{};
  std::uint64_t producer_start_monotonic_ns = 0;
  std::uint64_t group_tolerance_ns = 0;
  std::uint32_t camera_mask = 0;
  std::uint32_t maximum_payload_size = 64U * 1024U * 1024U;
  std::uint32_t image_payload_version = 1;
  std::uint32_t imu_payload_version = 2;
};

constexpr std::uint32_t kCapabilityImage = 1U << 0U;
constexpr std::uint32_t kCapabilityImu = 1U << 1U;
constexpr std::uint32_t kCapabilityVio = 1U << 2U;
constexpr std::uint32_t kCapabilityFourCameraFsync = 1U << 3U;
constexpr std::uint32_t kCapabilityPeriodicSession = 1U << 4U;
constexpr std::uint32_t kCapabilityTimeMetadata = 1U << 5U;

}  // namespace orbvi::usb::board
