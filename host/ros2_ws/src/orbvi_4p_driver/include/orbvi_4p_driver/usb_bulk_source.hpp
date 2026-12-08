#pragma once

#include "orbvi_usb/control_protocol.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace orbvi::usb::ros2 {

struct UsbBulkSourceOptions {
  std::uint16_t vid = 0x3652;
  std::vector<std::uint16_t> pids{0x1056, 0x1055};
  unsigned transfers = 8;
  unsigned transfer_size = 1024U * 1024U;
  unsigned transfer_timeout_ms = 0;
  unsigned reconnect_ms = 1000;
  std::uint8_t bus_number = 0;
  std::uint8_t device_address = 0;
  bool require_superspeed = true;
  bool manage_stream = true;
  unsigned control_timeout_ms = 1000;
  unsigned lease_timeout_ms = 5000;
  unsigned keepalive_ms = 1000;
  std::uint32_t camera_mask = 0x0f;
  std::uint64_t maximum_skew_ns = 1000000;
};

struct UsbConnectionEvent {
  bool connected = false;
  bool superspeed = false;
  unsigned speed_mbps = 0;
  std::string detail;
};

struct UsbBulkSourceSnapshot {
  bool running = false;
  bool connected = false;
  bool superspeed = false;
  unsigned speed_mbps = 0;
  std::uint64_t connections = 0;
  std::uint64_t disconnects = 0;
  std::uint64_t bytes = 0;
  std::uint64_t transfers = 0;
  std::uint64_t errors = 0;
  std::uint64_t control_requests = 0;
  std::uint64_t control_errors = 0;
  std::string last_error;
};

// ff/58/35 source. It submits only bounded X5UC stream-lifecycle requests on
// Bulk OUT; image/IMU data remains Bulk IN. It never changes USB configuration
// or detaches a kernel driver.
class UsbBulkSource {
 public:
  using BytesHandler = std::function<void(const std::uint8_t*, std::size_t)>;
  using ConnectionHandler = std::function<void(const UsbConnectionEvent&)>;

  UsbBulkSource(UsbBulkSourceOptions options, BytesHandler bytes_handler,
                ConnectionHandler connection_handler = {});
  ~UsbBulkSource();

  UsbBulkSource(const UsbBulkSource&) = delete;
  UsbBulkSource& operator=(const UsbBulkSource&) = delete;

  void start();
  void stop() noexcept;
  void note_control_response(const orbvi::usb::ControlResponse& response) noexcept;
  [[nodiscard]] UsbBulkSourceSnapshot snapshot() const;

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace orbvi::usb::ros2
