#pragma once
#include "orbvi_usb/device_control.hpp"
#include "orbvi_usb/image_group_queue.hpp"
#include <chrono>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace orbvi::app {
namespace usb = orbvi::usb;
struct DeviceInfo {
  std::wstring path, label, serial, diagnostic;
  std::uint16_t vendor_id = 0x3652, product_id = 0x1056;
  bool winusb_ready = false;
  bool simulated = false;
};
struct BgraImage {
  std::uint32_t width = 0, height = 0;
  std::vector<std::uint8_t> pixels; // top-down BGRA, four bytes/pixel
};
struct CaptureGroup {
  usb::ImageGroup images;
  usb::SessionInfo session;
  bool simulated = false;
  std::uint64_t received_steady_ns = 0;
};
struct CaptureImu {
  usb::ImuSample sample;
  usb::SessionId session;
  std::uint64_t header_timestamp_ns = 0;
  bool simulated = false;
};
struct RecordingOptions {
  std::filesystem::path directory;
  bool video = true, imu = true;
  std::uint32_t fps = 10, bitrate_mbps = 12;
};
struct RecordingStatus {
  bool active = false, stopping = false;
  std::filesystem::path directory;
  std::uint64_t groups_written = 0, imu_written = 0, groups_dropped = 0, imu_dropped = 0;
  std::uint32_t parts = 0;
  std::wstring error;
};
struct ParameterEdit {
  usb::DeviceParameters desired;
  std::uint32_t camera_mask = 15;
};
struct ControllerSnapshot {
  std::vector<DeviceInfo> devices;
  DeviceInfo device;
  bool connected = false, streaming = false, busy = false, simulated = false;
  bool parameters_valid = false, time_valid = false, imu_valid = false;
  usb::ControlState device_state = usb::ControlState::idle;
  usb::ParameterSnapshot parameters;
  usb::TimeStatus time;
  usb::ImuSample imu;
  std::uint64_t time_received_steady_ns = 0;
  std::array<std::shared_ptr<const BgraImage>, 4> previews{};
  std::shared_ptr<const CaptureGroup> latest_group;
  std::uint64_t bytes_received = 0, groups_received = 0, imu_received = 0;
  std::uint64_t preview_dropped = 0, parser_errors = 0, sequence_errors = 0;
  double megabytes_per_second = 0, group_hz = 0, imu_hz = 0;
  RecordingStatus recording;
  std::wstring status = L"未连接", error;
  std::vector<std::wstring> log;
};
std::uint64_t steady_ns() noexcept;
std::wstring utf8_to_wide(const std::string&);
std::string wide_to_utf8(const std::wstring&);
std::wstring format_utc_ns(std::uint64_t);
std::string session_hex(const usb::SessionId&);
// No rotation: the board's stored orientation is descriptive only.
BgraImage nv12_to_bgra(const usb::ImageFrame&, std::uint32_t maximum_width = 0);
std::vector<std::uint8_t> compact_nv12(const usb::ImageFrame&);
}
