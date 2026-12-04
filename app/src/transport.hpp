#pragma once
#include "model.hpp"
#include <functional>

namespace orbvi::app {
using BytesReceived = std::function<void(const std::uint8_t*, std::size_t)>;
using TransportFailed = std::function<void(const std::wstring&)>;
class DeviceTransport {
 public:
  virtual ~DeviceTransport() = default;
  virtual void open(const DeviceInfo&, BytesReceived, TransportFailed) = 0;
  // Cancel pending I/O and join the receiver; never invoke on receiver callback.
  virtual void close() noexcept = 0;
  // Thread-safe with receive and other send calls; bounded transfer timeout.
  virtual bool send(const std::vector<std::uint8_t>&, std::wstring& error) = 0;
};
// A PnP instance ID is diagnostic text, not an openable interface path.
bool can_connect_device(const DeviceInfo&);
bool matches_orbvi_hardware_id(const std::wstring&);
std::vector<DeviceInfo> enumerate_winusb_devices(std::wstring& note);
std::unique_ptr<DeviceTransport> make_winusb_transport();
std::unique_ptr<DeviceTransport> make_demo_transport(const std::filesystem::path& saved_parameters);
}
