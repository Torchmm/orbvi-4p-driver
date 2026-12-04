#pragma once

#include "orbvi_usb/control_protocol.hpp"
#include <array>
#include <limits>

namespace orbvi::usb {

// SET: camera_mask = selected cameras (zero for global settings), flags = ID,
// maximum_skew_ns = integer value, lease_timeout_ms = expected revision
// (zero disables the compare). The legacy 40-byte framing is unchanged.
enum class ParameterId : std::uint32_t {
  trigger_hz = 1, imu_hz = 2, exposure_mode = 3, exposure_us = 4,
  analog_gain_milli = 5, digital_gain_milli = 6,
  resolution_profile = 7,
};
enum class ExposureMode : std::uint32_t { bsp_default = 0, automatic = 1, manual = 2 };
struct CameraParameters {
  ExposureMode exposure_mode = ExposureMode::bsp_default;
  std::uint32_t exposure_us = 10000;
  std::uint32_t analog_gain_milli = 1000;
  std::uint32_t digital_gain_milli = 1000;
};
struct DeviceParameters {
  std::uint32_t trigger_hz = 10;
  std::uint32_t imu_hz = 1000;
  std::uint32_t resolution_profile = 0;
  std::array<CameraParameters, 4> cameras{};
};
struct ImageResolution { std::uint32_t width, height; };
// Actual USB width/height: rotation is performed on the board, not the host.
inline constexpr std::array<ImageResolution, 9> kImageResolutions{{
    {1280, 1088}, {1200, 1020}, {1120, 952}, {1040, 884}, {960, 816},
    {880, 748}, {800, 680}, {720, 612}, {640, 544}}};
constexpr std::size_t kDeviceParametersSize = 80;
constexpr std::uint32_t kParametersSavedValid = 1U;
constexpr std::uint32_t kParametersStartupValid = 2U;
constexpr std::uint32_t kParametersLoadFailed = 4U;
constexpr std::uint32_t kParametersSaveUncertain = 8U;
struct ParameterSnapshot {
  std::uint32_t pending_revision = 1;
  std::uint32_t saved_revision = 0;
  // Configuration supplied to the current/last Producer, NOT hardware readback.
  std::uint32_t startup_revision = 0;
  std::uint32_t flags = 0;
  DeviceParameters pending, saved, startup;
};

constexpr std::uint32_t kTimeStatusEnabled = 1U << 0;
constexpr std::uint32_t kTimeStatusPpsSeen = 1U << 1;
constexpr std::uint32_t kTimeStatusPpsFresh = 1U << 2;
constexpr std::uint32_t kTimeStatusRmcFresh = 1U << 3;
constexpr std::uint32_t kTimeStatusNtpLocked = 1U << 4;
constexpr std::uint32_t kTimeStatusExternalLocked = 1U << 5;
constexpr std::uint32_t kTimeStatusNtpQueryValid = 1U << 6;
constexpr std::uint32_t kTimeStatusSimulated = 1U << 7;
constexpr std::uint32_t kUnknownTimeAge = std::numeric_limits<std::uint32_t>::max();
struct TimeStatus {
  std::uint32_t flags = 0;
  std::uint64_t board_realtime_ns = 0;
  std::uint64_t sampled_monotonic_ns = 0;
  std::uint64_t pps_sequence = 0;
  std::uint64_t pps_realtime_ns = 0;
  std::uint64_t rmc_utc_ns = 0;
  std::uint32_t pps_age_ms = kUnknownTimeAge;
  std::uint32_t rmc_age_ms = kUnknownTimeAge;
};

ControlRequest make_device_request(ControlOpcode opcode, std::uint64_t request_id,
                                   std::uint32_t expected_revision = 0);
ControlRequest make_set_parameter_request(std::uint64_t request_id, ParameterId id,
    std::uint32_t camera_mask, std::uint64_t value, std::uint32_t expected_revision = 0);
bool valid_device_parameters(const DeviceParameters&, std::string& error);
ControlStatus stage_parameter(DeviceParameters&, ParameterId, std::uint32_t camera_mask,
                               std::uint64_t value, std::string& error);
std::vector<std::uint8_t> encode_device_parameters(const DeviceParameters&);
bool decode_device_parameters(const std::uint8_t*, std::size_t, DeviceParameters&, std::string&);
std::vector<std::uint8_t> encode_parameter_snapshot(const ParameterSnapshot&);
bool decode_parameter_snapshot(const std::uint8_t*, std::size_t, ParameterSnapshot&, std::string&);
std::vector<std::uint8_t> encode_time_status(const TimeStatus&);
bool decode_time_status(const std::uint8_t*, std::size_t, TimeStatus&, std::string&);

// COMMAND v2: 40-byte header (body length at 36), bounded body, trailing CRC.
// v1 ACKs remain exactly 40 bytes. No native structs/floats cross the wire.
constexpr std::size_t kMaximumDeviceReplyBody = 512;
std::vector<std::uint8_t> encode_device_reply(const ControlResponse&,
                                             const std::vector<std::uint8_t>& body);
bool decode_device_reply(const std::uint8_t*, std::size_t, ControlResponse&,
                          std::vector<std::uint8_t>& body, std::string& error);
}  // namespace orbvi::usb
