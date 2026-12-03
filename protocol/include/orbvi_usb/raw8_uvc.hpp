#pragma once

#include "orbvi_usb/time_metadata.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace orbvi::usb {

// ORBVI RAW8 UVC profile. New encoders retain the proven v0x0200 base header so
// the r8.6 UVC forwarding daemon can validate and forward the frame unchanged.
// A separately magic/version/length/CRC protected extension in the reserved
// metadata-row space carries trusted-time state. The short-lived v0x0300
// development format remains decodable for captured-test compatibility only.
// One advertised YUYV frame is a byte container; its image bytes are Bayer,
// not YUV.
constexpr std::uint16_t kRaw8UvcProtocolVersionV2 = 0x0200;
constexpr std::uint16_t kRaw8UvcProtocolVersionV3 = 0x0300;
constexpr std::uint16_t kRaw8UvcProtocolVersion = kRaw8UvcProtocolVersionV2;
constexpr std::uint32_t kRaw8NativeWidth = 1088;
constexpr std::uint32_t kRaw8NativeHeight = 1280;
constexpr std::uint32_t kRaw8CameraWidth = 1280;
constexpr std::uint32_t kRaw8CameraHeight = 1088;
constexpr std::uint32_t kRaw8UvcWidth = 2560;
constexpr std::uint32_t kRaw8UvcHeight = 1089;
constexpr std::size_t kRaw8UvcRowBytes = 5120;
constexpr std::size_t kRaw8UvcImageBytes =
    kRaw8UvcRowBytes * kRaw8CameraHeight;
constexpr std::size_t kRaw8UvcFrameBytes =
    kRaw8UvcRowBytes * kRaw8UvcHeight;
constexpr std::size_t kRaw8UvcMetadataWords = kRaw8UvcRowBytes / 2;
constexpr std::uint16_t kRaw8UvcMetadataV2ValidWords = 98;
constexpr std::uint16_t kRaw8UvcMetadataV3ValidWords = 150;
constexpr std::uint16_t kRaw8UvcMetadataValidWords =
    kRaw8UvcMetadataV2ValidWords;
constexpr std::size_t kRaw8UvcSocketHeaderBytes = 32;

enum class Raw8UvcAlignment : std::uint16_t {
  low_10_bits = 1,
  high_10_bits = 2,
};

enum class Raw8UvcColorFilter : std::uint16_t {
  unknown = 0,
  mono = 1,
  rggb = 2,
  grbg = 3,
  gbrg = 4,
  bggr = 5,
};

enum class Raw8UvcTimeDomain : std::uint16_t {
  unknown = 0,
  board_monotonic = 1,
  sensor_hardware = 2,
  board_monotonic_raw = 3,
};

// Global metadata status bits.  Unknown timestamp semantics stay explicit:
// the encoder never calls a VIN timestamp "exposure start" unless the caller
// has supplied that evidence.
constexpr std::uint32_t kRaw8GroupComplete = 1U << 0U;
constexpr std::uint32_t kRaw8HardwareSynchronized = 1U << 1U;
constexpr std::uint32_t kRaw8PerCameraTimestamps = 1U << 2U;
constexpr std::uint32_t kRaw8ExposureSemanticsVerified = 1U << 3U;
constexpr std::uint32_t kRaw8LossyTenToEightConversion = 1U << 4U;

constexpr std::uint32_t kRaw8CameraValid = 1U << 0U;
constexpr std::uint32_t kRaw8CameraSynchronized = 1U << 1U;
constexpr std::uint32_t kRaw8CameraTimestampValid = 1U << 2U;
constexpr std::uint32_t kRaw8CameraExposureStartValid = 1U << 3U;
constexpr std::uint32_t kRaw8CameraCaptureMidValid = 1U << 4U;
constexpr std::uint32_t kRaw8CameraFrameCarrierVerified = 1U << 5U;
constexpr std::uint32_t kRaw8CameraFrameCarrierNormalized = 1U << 6U;
// exposure_us was read from the sensor exposure registers. This does not
// claim that the register snapshot belongs to this exact VIN frame.
constexpr std::uint32_t kRaw8CameraExposureDurationValid = 1U << 7U;

struct Raw8UvcSourceFrameView {
  const std::uint8_t* data = nullptr;
  std::size_t size = 0;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  std::uint32_t stride = 0;
  Raw8UvcAlignment alignment = Raw8UvcAlignment::low_10_bits;
  Raw8UvcColorFilter color_filter = Raw8UvcColorFilter::unknown;
  std::uint16_t camera_id = 0;
  std::uint32_t frame_id = 0;
  // The original value supplied by the X5 VIN API.  Its exposure semantics
  // are not strengthened by this transport.
  std::uint64_t sensor_timestamp_ns = 0;
  std::uint64_t system_timestamp_ns = 0;
  std::uint32_t exposure_us = 0;
  std::uint32_t gain_q16 = 0;
  std::uint64_t capture_mid_ns = 0;
  bool exposure_start_semantics_verified = false;
  bool capture_mid_valid = false;
  bool exposure_duration_valid = false;
};

struct Raw8UvcEncodeOptions {
  std::uint64_t group_sequence = 0;
  std::uint64_t image_time_ns = 0;
  std::uint64_t device_send_time_ns = 0;
  std::uint64_t boot_id = 0;
  std::uint16_t hardware_version = 0;
  std::uint16_t firmware_version = 0;
  Raw8UvcTimeDomain time_domain = Raw8UvcTimeDomain::sensor_hardware;
  bool hardware_synchronized = true;
  TimeSyncMetadata time_sync;
  std::array<std::uint64_t, 4> camera_synchronized_timestamp_ns{};
};

struct Raw8UvcCameraMetadata {
  std::uint16_t camera_id = 0;
  std::uint16_t pixel_format = 0;
  std::uint64_t exposure_start_ns = 0;
  std::uint32_t exposure_us = 0;
  std::uint32_t gain_q16 = 0;
  std::uint64_t capture_mid_ns = 0;
  std::uint32_t status = 0;
};

struct Raw8UvcMetadata {
  std::uint16_t version = 0;
  std::uint16_t header_words = 0;
  std::uint16_t hardware_version = 0;
  std::uint16_t firmware_version = 0;
  std::uint16_t layout = 0;
  std::uint16_t flags = 0;
  Raw8UvcTimeDomain time_domain = Raw8UvcTimeDomain::unknown;
  std::uint16_t width = 0;
  std::uint16_t height = 0;
  std::uint16_t cameras = 0;
  std::uint64_t group_sequence = 0;
  std::uint64_t image_time_ns = 0;
  std::uint64_t device_send_time_ns = 0;
  std::uint64_t boot_id = 0;
  std::uint32_t status = 0;
  std::uint16_t metadata_words = 0;
  std::array<Raw8UvcCameraMetadata, 4> camera;
  // Present only when the independently protected TSM3 extension is valid.
  // A legacy v0x0200 frame without that extension remains explicitly UNSYNCED
  // and cannot be mistaken for trusted device time.
  TimeSyncMetadata time_sync;
  std::array<std::uint64_t, 4> camera_synchronized_timestamp_ns{};
  std::uint8_t camera_mapping_valid_mask = 0;
  std::uint32_t metadata_crc32c = 0;
};

struct Raw8UvcSocketHeader {
  std::uint16_t version = 0;
  std::uint16_t header_bytes = 0;
  std::uint32_t payload_bytes = 0;
  std::uint64_t group_sequence = 0;
  std::uint64_t boot_id = 0;
};

// Converts four native 1088x1280 RAW10 little-endian containers to RAW8 byte
// lanes in native row-major order. The host deinterleaver performs the logical
// clockwise rotation to four 1280x1088 planes. The UVC bytes contain
// C1/C2/C4/C3 at every native pixel; the last 5120-byte row contains versioned
// metadata. Conversion is deliberately lossy (sample >> 2), as authorized by
// the RAW8 product target. No sample is silently presented as RAW10.
bool encode_raw8_uvc_frame(
    const std::array<Raw8UvcSourceFrameView, 4>& source,
    const Raw8UvcEncodeOptions& options, std::vector<std::uint8_t>& output,
    std::string& error);

// Persistent four-worker encoder for the board hot path.  Each worker owns one
// destination-row range and writes all four byte lanes, so no temporary
// per-camera RAW8 planes, cache-line sharing, or per-frame thread creation is
// needed. The optional initializer lets a board runtime assign each worker to
// a distinct CPU without coupling this protocol library to that runtime.
using Raw8UvcWorkerInitializer =
    std::function<bool(unsigned worker_index, std::string& error)>;

class Raw8UvcEncoder {
 public:
  explicit Raw8UvcEncoder(Raw8UvcWorkerInitializer worker_initializer = {});
  ~Raw8UvcEncoder();
  Raw8UvcEncoder(const Raw8UvcEncoder&) = delete;
  Raw8UvcEncoder& operator=(const Raw8UvcEncoder&) = delete;

  bool encode(const std::array<Raw8UvcSourceFrameView, 4>& source,
              const Raw8UvcEncodeOptions& options,
              std::vector<std::uint8_t>& output, std::string& error);

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

// Validates magic, fixed profile geometry and CRC32C.  The CRC field is treated
// as zero while calculating CRC32C over the complete 5120-byte metadata row.
bool decode_raw8_uvc_metadata(const std::uint8_t* row, std::size_t size,
                              Raw8UvcMetadata& output,
                              std::string& error) noexcept;

// Splits the effective image area into physical camera order 0,1,2,3.  The
// transport byte order is 0,1,3,2 and is reversed here.  The metadata row is
// ignored by this function and should be validated separately.
bool deinterleave_raw8_uvc_frame(
    const std::uint8_t* frame, std::size_t size,
    std::array<std::vector<std::uint8_t>, 4>& planes,
    std::string& error);

// Local Producer -> UVC daemon stream framing.  AF_UNIX SOCK_STREAM preserves
// bytes but not record boundaries, so every fixed-size frame is prefixed by a
// small CRC32C-protected header.  The UVC payload retains its independent
// metadata CRC32C.
std::array<std::uint8_t, kRaw8UvcSocketHeaderBytes>
encode_raw8_uvc_socket_header(std::uint64_t group_sequence,
                              std::uint64_t boot_id) noexcept;
bool decode_raw8_uvc_socket_header(const std::uint8_t* data,
                                   std::size_t size,
                                   Raw8UvcSocketHeader& output,
                                   std::string& error) noexcept;

std::uint32_t crc32c_castagnoli(const std::uint8_t* data,
                                std::size_t size) noexcept;

Raw8UvcColorFilter rotate_raw8_color_filter_90_cw(
    Raw8UvcColorFilter input, std::uint32_t source_width,
    std::uint32_t source_height) noexcept;

}  // namespace orbvi::usb
