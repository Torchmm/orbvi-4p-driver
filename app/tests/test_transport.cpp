#include "transport.hpp"
#include <atomic>
#include <iostream>
#include <stdexcept>
#include <thread>

namespace {
void require(bool value, const char* reason) {
  if (!value) throw std::runtime_error(reason);
}
void hardware_ids() {
  using orbvi::app::matches_orbvi_hardware_id;
  // Catches substring matching of a longer VID/PID or a different USB device.
  struct Case { const wchar_t* id; bool expected; };
  const Case cases[] = {
    {L"USB\\VID_3652&PID_1056", true},
    {L"USB\\VID_3652&PID_1055&REV_0100", true},
    {L"usb\\vid_3652&pid_1056&mi_01", true},
    {L"\\\\?\\usb#vid_3652&pid_1055&mi_00#serial#{12345678-1234-1234-1234-123456789abc}", true},
    {L"USB\\VID_3653&PID_1056", false},
    {L"USB\\VID_3652&PID_1057", false},
    {L"USB\\VID_36520&PID_1056", false},
    {L"USB\\VID_3652&PID_10560", false},
    {L"USB\\VID_3652&PID_1055A", false},
    {L"USB\\XVID_3652&PID_1056", false},
    {L"USB\\VID_3652&XPID_1056", false},
    {L"", false},
    {L"USB\\Class_ff&SubClass_58&Prot_35", false},
  };
  for (const auto& item : cases) {
    if (matches_orbvi_hardware_id(item.id) != item.expected) {
      std::wcerr << L"Hardware ID mismatch: " << item.id << L'\n';
      throw std::runtime_error("hardware ID must match exact VID and PID fields");
    }
  }
}
void closed_transport() {
  auto transport = orbvi::app::make_winusb_transport();
  std::atomic<bool> ok{true};
  auto send_closed = [&] {
    for (int i = 0; i != 20; ++i) {
      std::wstring error;
      if (transport->send({1, 2, 3}, error) || error.empty()) ok = false;
    }
  };
  std::thread first(send_closed), second(send_closed);
  first.join();
  second.join();
  require(ok, "sending without an open device must fail with a useful error");
  transport->close();
  transport->close();
}
void invalid_open() {
  auto transport = orbvi::app::make_winusb_transport();
  orbvi::app::DeviceInfo device;
  bool callback = false, threw = false;
  try {
    transport->open(device, {}, [&](const std::wstring&) { callback = true; });
  } catch (const std::runtime_error& ex) {
    threw = std::string(ex.what()).size() > 0;
  }
  require(threw, "an empty device path must throw runtime_error");
  require(!callback, "an open failure must throw before starting the receiver");
  device.path = L"\\\\?\\usb#vid_3653&pid_1056#orbvi-test-invalid";
  threw = false;
  try { transport->open(device, {}, {}); }
  catch (const std::runtime_error&) { threw = true; }
  require(threw, "a foreign VID must never be opened");
  transport->close();
}
void unavailable_rows_fail_before_createfile() {
  for (const bool ready : {false, true}) {
    auto transport = orbvi::app::make_winusb_transport();
    orbvi::app::DeviceInfo device;
    device.path = L"USB\\VID_3652&PID_1056&MI_02\\7&20AC09F2&0&0002";
    device.label = L"X5 Custom Bulk";
    device.winusb_ready = ready; // Even forged readiness cannot make a PnP ID a path.
    bool rejected = false;
    try { transport->open(device, {}, {}); }
    catch (const std::runtime_error& ex) {
      rejected = std::string(ex.what()).find("WINUSB_NOT_READY") != std::string::npos;
    }
    require(rejected, "diagnostic PnP rows must be rejected before CreateFile, with WINUSB_NOT_READY instead of Windows 3");
  }
}
void connection_selection_policy() {
  orbvi::app::DeviceInfo device;
  device.path = L"\\\\?\\usb#vid_3652&pid_1056&mi_02#serial#{12345678-1234-1234-1234-123456789abc}";
  require(!orbvi::app::can_connect_device(device), "unready symbolic paths must not enable Connect");
  device.winusb_ready = true;
  require(orbvi::app::can_connect_device(device), "verified symbolic capture paths must allow Connect");
  device.path = L"USB\\VID_3652&PID_1056&MI_02\\serial";
  require(!orbvi::app::can_connect_device(device), "diagnostic PnP IDs must not enable Connect");
  device.path = L"\\\\?\\usb#vid_3653&pid_1056&mi_02#serial#{12345678-1234-1234-1234-123456789abc}";
  require(!orbvi::app::can_connect_device(device), "foreign device paths must not enable Connect");
  device.simulated = true;
  device.path = L"demo";
  device.winusb_ready = false;
  require(orbvi::app::can_connect_device(device), "explicit demo remains connectable without WinUSB");
}
void enumeration_is_real() {
  std::wstring note;
  const auto devices = orbvi::app::enumerate_winusb_devices(note);
  if (!note.empty()) std::wcout << note << L'\n';
  for (const auto& device : devices) {
    require(!device.simulated, "enumeration must never fabricate a demo device");
    require(device.vendor_id == 0x3652 &&
            (device.product_id == 0x1055 || device.product_id == 0x1056),
            "enumeration must only report ORBVI USB devices");
    require(!device.path.empty(), "present devices must have a path or instance ID");
    require(orbvi::app::can_connect_device(device) == device.winusb_ready,
            "only successfully probed hardware rows can connect");
    require(device.winusb_ready || !device.diagnostic.empty(),
            "unready devices must explain the driver problem");
  }
}
}
int main() {
  try {
    hardware_ids();
    closed_transport();
    invalid_open();
    unavailable_rows_fail_before_createfile();
    connection_selection_policy();
    enumeration_is_real();
    std::cout << "WinUSB transport tests passed\n";
    return 0;
  } catch (const std::exception& ex) {
    std::cerr << "FAIL: " << ex.what() << '\n';
    return 1;
  }
}
