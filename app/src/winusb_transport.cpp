#include "transport.hpp"
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <setupapi.h>
#include <cfgmgr32.h>
#include <winusb.h>
#include <usb.h>
#include <objbase.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <cwctype>
#include <limits>
#include <map>
#include <mutex>
#include <set>
#include <stdexcept>
#include <thread>

namespace orbvi::app {
namespace {
constexpr GUID kUsbDeviceGuid{0xa5dcbf10, 0x6530, 0x11d2,
                              {0x90, 0x1f, 0x00, 0xc0, 0x4f, 0xb9, 0x51, 0xed}};
constexpr DWORD kWriteTimeoutMs = 2500;
constexpr std::size_t kReadCount = 4, kReadBytes = 512 * 1024;

std::wstring upper(std::wstring value) {
  std::transform(value.begin(), value.end(), value.begin(),
                 [](wchar_t c) { return static_cast<wchar_t>(std::towupper(c)); });
  return value;
}
std::wstring windows_error(const wchar_t* operation, DWORD code) {
  wchar_t* message = nullptr;
  FormatMessageW(FORMAT_MESSAGE_ALLOCATE_BUFFER | FORMAT_MESSAGE_FROM_SYSTEM |
                     FORMAT_MESSAGE_IGNORE_INSERTS, nullptr, code, 0,
                 reinterpret_cast<wchar_t*>(&message), 0, nullptr);
  std::wstring result = std::wstring(operation) + L" (Win32 error " + std::to_wstring(code) + L")";
  if (message) {
    result += L": ";
    result += message;
    LocalFree(message);
    while (!result.empty() && (result.back() == L'\r' || result.back() == L'\n')) result.pop_back();
  }
  if (code == ERROR_ACCESS_DENIED || code == ERROR_SHARING_VIOLATION)
    result += L". Close other USB capture applications and check device access.";
  return result;
}
[[noreturn]] void fail(const std::wstring& message) {
  const int size = WideCharToMultiByte(CP_UTF8, 0, message.data(),
      static_cast<int>(message.size()), nullptr, 0, nullptr, nullptr);
  std::string text(static_cast<std::size_t>(size), '\0');
  if (size) WideCharToMultiByte(CP_UTF8, 0, message.data(),
      static_cast<int>(message.size()), text.data(), size, nullptr, nullptr);
  throw std::runtime_error(text);
}
struct Handle {
  HANDLE value = nullptr;
  Handle() = default;
  explicit Handle(HANDLE h) : value(h) {}
  Handle(const Handle&) = delete;
  Handle& operator=(const Handle&) = delete;
  ~Handle() { reset(); }
  void reset(HANDLE next = nullptr) noexcept {
    if (value && value != INVALID_HANDLE_VALUE) CloseHandle(value);
    value = next;
  }
};
struct DeviceSet {
  HDEVINFO value;
  explicit DeviceSet(HDEVINFO h) : value(h) {}
  ~DeviceSet() { if (value != INVALID_HANDLE_VALUE) SetupDiDestroyDeviceInfoList(value); }
};
struct RegistryKey {
  HKEY value;
  ~RegistryKey() { if (value && value != INVALID_HANDLE_VALUE) RegCloseKey(value); }
};
struct UsbHandle {
  WINUSB_INTERFACE_HANDLE value = nullptr;
  ~UsbHandle() { reset(); }
  void reset() noexcept { if (value) WinUsb_Free(value); value = nullptr; }
};
std::vector<std::wstring> multi_strings(const std::vector<wchar_t>& buffer) {
  std::vector<std::wstring> values;
  for (std::size_t start = 0; start < buffer.size() && buffer[start];) {
    auto end = start;
    while (end < buffer.size() && buffer[end]) ++end;
    values.emplace_back(buffer.data() + start, end - start);
    start = end + 1;
  }
  return values;
}
std::vector<std::wstring> property(HDEVINFO set, SP_DEVINFO_DATA& device, DWORD id) {
  DWORD size = 0, type = 0;
  SetupDiGetDeviceRegistryPropertyW(set, &device, id, &type, nullptr, 0, &size);
  if (!size || size > 64 * 1024) return {};
  std::vector<wchar_t> buffer(size / sizeof(wchar_t) + 2, 0);
  if (!SetupDiGetDeviceRegistryPropertyW(set, &device, id, &type,
      reinterpret_cast<BYTE*>(buffer.data()), size, nullptr)) return {};
  if (type != REG_SZ && type != REG_MULTI_SZ && type != REG_EXPAND_SZ) return {};
  return multi_strings(buffer);
}
std::wstring first_property(HDEVINFO set, SP_DEVINFO_DATA& device, DWORD id) {
  const auto values = property(set, device, id);
  return values.empty() ? L"" : values.front();
}
std::wstring instance_id(HDEVINFO set, SP_DEVINFO_DATA& device) {
  DWORD needed = 0;
  SetupDiGetDeviceInstanceIdW(set, &device, nullptr, 0, &needed);
  if (!needed || needed > 32768) return {};
  std::vector<wchar_t> buffer(needed, 0);
  return SetupDiGetDeviceInstanceIdW(set, &device, buffer.data(), needed, nullptr)
      ? buffer.data() : std::wstring{};
}
std::wstring parent_id(DEVINST device) {
  DEVINST parent = 0;
  if (CM_Get_Parent(&parent, device, 0) != CR_SUCCESS) return {};
  std::array<wchar_t, MAX_DEVICE_ID_LEN> name{};
  return CM_Get_Device_IDW(parent, name.data(), static_cast<ULONG>(name.size()), 0) == CR_SUCCESS
      ? name.data() : std::wstring{};
}
void registry_guids(HKEY key, std::map<std::wstring, GUID>& guids) {
  for (const auto* name : {L"DeviceInterfaceGUIDs", L"DeviceInterfaceGUID"}) {
    DWORD size = 0, type = 0;
    if (RegQueryValueExW(key, name, nullptr, &type, nullptr, &size) != ERROR_SUCCESS ||
        !size || size > 64 * 1024 || (type != REG_SZ && type != REG_MULTI_SZ)) continue;
    std::vector<wchar_t> buffer(size / sizeof(wchar_t) + 2, 0);
    if (RegQueryValueExW(key, name, nullptr, &type,
        reinterpret_cast<BYTE*>(buffer.data()), &size) != ERROR_SUCCESS) continue;
    for (const auto& text : multi_strings(buffer)) {
      GUID guid{};
      if (SUCCEEDED(CLSIDFromString(text.c_str(), &guid))) guids.emplace(upper(text), guid);
    }
  }
}
void device_guids(HDEVINFO set, SP_DEVINFO_DATA& device, std::map<std::wstring, GUID>& guids) {
  RegistryKey key{SetupDiOpenDevRegKey(set, &device, DICS_FLAG_GLOBAL, 0, DIREG_DEV, KEY_READ)};
  if (key.value == INVALID_HANDLE_VALUE) return;
  registry_guids(key.value, guids);
  HKEY parameters = nullptr;
  if (RegOpenKeyExW(key.value, L"Device Parameters", 0, KEY_READ, &parameters) == ERROR_SUCCESS) {
    RegistryKey subkey{parameters};
    registry_guids(subkey.value, guids);
  }
}
bool target_interface(const USB_INTERFACE_DESCRIPTOR& descriptor) {
  return descriptor.bInterfaceClass == 0xff && descriptor.bInterfaceSubClass == 0x58 &&
         descriptor.bInterfaceProtocol == 0x35;
}
bool query_pipes(WINUSB_INTERFACE_HANDLE usb, UCHAR& input, UCHAR& output, USHORT& packet,
                 std::wstring& error) {
  USB_INTERFACE_DESCRIPTOR descriptor{};
  UCHAR alternate = 0;
  if (!WinUsb_GetCurrentAlternateSetting(usb, &alternate) ||
      !WinUsb_QueryInterfaceSettings(usb, alternate, &descriptor)) {
    error = windows_error(L"Query USB interface descriptor", GetLastError());
    return false;
  }
  if (!target_interface(descriptor)) {
    error = L"This is not the ORBVI ff/58/35 interface. Keep the composite parent and ADB drivers unchanged.";
    return false;
  }
  unsigned inputs = 0, outputs = 0;
  for (UCHAR i = 0; i < descriptor.bNumEndpoints; ++i) {
    WINUSB_PIPE_INFORMATION pipe{};
    if (!WinUsb_QueryPipe(usb, alternate, i, &pipe)) {
      error = windows_error(L"Query USB endpoint", GetLastError());
      return false;
    }
    if (pipe.PipeType != UsbdPipeTypeBulk) continue;
    if (pipe.PipeId & 0x80) { input = pipe.PipeId; packet = pipe.MaximumPacketSize; ++inputs; }
    else { output = pipe.PipeId; ++outputs; }
  }
  if (inputs != 1 || outputs != 1 || packet == 0) {
    error = L"ORBVI ff/58/35 must expose exactly one bulk IN and one bulk OUT endpoint.";
    return false;
  }
  return true;
}
bool initialize_path(const std::wstring& path, Handle& file, UsbHandle& usb,
                     UCHAR& input, UCHAR& output, USHORT& packet, std::wstring& error) {
  file.reset(CreateFileW(path.c_str(), GENERIC_READ | GENERIC_WRITE,
      FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_EXISTING, FILE_FLAG_OVERLAPPED, nullptr));
  if (file.value == INVALID_HANDLE_VALUE) {
    error = windows_error(L"Open ORBVI USB interface", GetLastError());
    return false;
  }
  if (!WinUsb_Initialize(file.value, &usb.value)) {
    error = windows_error(L"WinUsb_Initialize", GetLastError());
    return false;
  }
  USB_DEVICE_DESCRIPTOR descriptor{};
  ULONG size = 0;
  if (!WinUsb_GetDescriptor(usb.value, USB_DEVICE_DESCRIPTOR_TYPE, 0, 0,
          reinterpret_cast<PUCHAR>(&descriptor), sizeof(descriptor), &size) ||
      size != sizeof(descriptor)) {
    error = windows_error(L"Read USB device descriptor", GetLastError());
    return false;
  }
  if (descriptor.idVendor != 0x3652 ||
      (descriptor.idProduct != 0x1055 && descriptor.idProduct != 0x1056)) {
    error = L"USB descriptors do not identify an ORBVI 3652:1055/1056 device.";
    return false;
  }
  return query_pipes(usb.value, input, output, packet, error);
}
bool idle_error(DWORD error) {
  return error == ERROR_SEM_TIMEOUT || error == ERROR_TIMEOUT || error == WAIT_TIMEOUT;
}

class WinUsbTransport final : public DeviceTransport {
 public:
  ~WinUsbTransport() override { close(); }
  void open(const DeviceInfo& device, BytesReceived received, TransportFailed failed) override {
    std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
    close_locked();
    if (device.simulated || !can_connect_device(device))
      fail(L"WINUSB_NOT_READY：请选择已就绪的 ORBVI 数据接口。仅为 ff/58/35 安装 WinUSB 后刷新设备列表；PnP 诊断项不能作为连接路径。" +
          (device.diagnostic.empty() ? std::wstring{} : L" " + device.diagnostic));
    std::wstring error;
    USHORT packet = 0;
    if (!initialize_path(device.path, file_, usb_, in_, out_, packet, error)) {
      usb_.reset(); file_.reset(); fail(error);
    }
    try {
      stop_.reset(CreateEventW(nullptr, TRUE, FALSE, nullptr));
      if (!stop_.value) fail(windows_error(L"Create USB cancellation event", GetLastError()));
      ULONG read_timeout = 0, write_timeout = kWriteTimeoutMs;
      if (!WinUsb_SetPipePolicy(usb_.value, in_, PIPE_TRANSFER_TIMEOUT, sizeof(read_timeout), &read_timeout) ||
          !WinUsb_SetPipePolicy(usb_.value, out_, PIPE_TRANSFER_TIMEOUT, sizeof(write_timeout), &write_timeout))
        fail(windows_error(L"Set USB transfer timeout", GetLastError()));
      ULONG maximum = static_cast<ULONG>(kReadBytes), size = sizeof(maximum);
      if (!WinUsb_GetPipePolicy(usb_.value, in_, MAXIMUM_TRANSFER_SIZE, &size, &maximum))
        fail(windows_error(L"Query maximum USB transfer", GetLastError()));
      maximum = std::min(maximum, static_cast<ULONG>(kReadBytes));
      maximum -= maximum % packet;
      if (!maximum) fail(L"USB maximum transfer size is smaller than an endpoint packet.");
      UCHAR raw = TRUE;
      // A driver may decline RAW_IO; its normal ordered request queue is also correct.
      WinUsb_SetPipePolicy(usb_.value, in_, RAW_IO, sizeof(raw), &raw);
      for (auto& slot : reads_) {
        slot.buffer.resize(maximum);
        slot.event.reset(CreateEventW(nullptr, TRUE, FALSE, nullptr));
        if (!slot.event.value) fail(windows_error(L"Create USB read event", GetLastError()));
        slot.overlapped = {};
        slot.overlapped.hEvent = slot.event.value;
        slot.pending = false;
      }
      received_ = std::move(received);
      failed_ = std::move(failed);
      {
        std::lock_guard<std::mutex> state(state_mutex_);
        stopping_ = false;
        alive_ = true;
      }
      receiver_ = std::thread([this] { receive_loop(); });
    } catch (...) {
      close_locked();
      throw;
    }
  }
  void close() noexcept override {
    std::lock_guard<std::mutex> lifecycle(lifecycle_mutex_);
    close_locked();
  }
  bool send(const std::vector<std::uint8_t>& bytes, std::wstring& error) override {
    error.clear();
    std::unique_lock<std::timed_mutex> writer(write_mutex_, std::defer_lock);
    if (!writer.try_lock_for(std::chrono::milliseconds(kWriteTimeoutMs))) {
      error = L"USB OUT is busy; command was not submitted.";
      return false;
    }
    {
      std::lock_guard<std::mutex> state(state_mutex_);
      if (!alive_ || stopping_ || !usb_.value) {
        error = L"ORBVI WinUSB transport is not connected.";
        return false;
      }
    }
    if (bytes.empty()) return true;
    if (bytes.size() > std::numeric_limits<ULONG>::max()) {
      error = L"USB OUT request exceeds the Windows transfer length limit.";
      return false;
    }
    Handle event(CreateEventW(nullptr, TRUE, FALSE, nullptr));
    if (!event.value) { error = windows_error(L"Create USB write event", GetLastError()); return false; }
    OVERLAPPED operation{};
    operation.hEvent = event.value;
    const BOOL done = WinUsb_WritePipe(usb_.value, out_, const_cast<PUCHAR>(bytes.data()),
        static_cast<ULONG>(bytes.size()), nullptr, &operation);
    DWORD code = done ? ERROR_SUCCESS : GetLastError();
    if (!done && code != ERROR_IO_PENDING) {
      error = windows_error(L"Submit USB OUT", code);
      return false;
    }
    if (!done) {
      const HANDLE events[] = {stop_.value, event.value};
      const DWORD wait = WaitForMultipleObjects(2, events, FALSE, kWriteTimeoutMs);
      if (wait != WAIT_OBJECT_0 + 1) {
        const DWORD wait_error = wait == WAIT_FAILED ? GetLastError() : ERROR_TIMEOUT;
        CancelIoEx(file_.value, &operation);
        // Cancellation is asynchronous. Drain it before the caller's vector or this
        // stack OVERLAPPED can go away, even if the device was unplugged.
        DWORD ignored = 0;
        WinUsb_GetOverlappedResult(usb_.value, &operation, &ignored, TRUE);
        error = wait == WAIT_OBJECT_0 ? L"USB OUT canceled while closing the transport."
            : windows_error(L"USB OUT completion (delivery may be partial)", wait_error);
        return false;
      }
    }
    DWORD transferred = 0;
    if (!WinUsb_GetOverlappedResult(usb_.value, &operation, &transferred, FALSE)) {
      error = windows_error(L"Complete USB OUT (delivery may be partial)", GetLastError());
      return false;
    }
    if (transferred != bytes.size()) {
      error = L"Partial USB OUT transfer (" + std::to_wstring(transferred) + L"/" +
          std::to_wstring(bytes.size()) + L"); command delivery is incomplete. Do not blindly retry.";
      return false;
    }
    return true;
  }
 private:
  struct Read {
    Handle event;
    OVERLAPPED overlapped{};
    std::vector<std::uint8_t> buffer;
    bool pending = false;
  };
  bool submit(Read& slot, std::wstring& error) {
    ResetEvent(slot.event.value);
    slot.overlapped = {};
    slot.overlapped.hEvent = slot.event.value;
    const BOOL done = WinUsb_ReadPipe(usb_.value, in_, slot.buffer.data(),
        static_cast<ULONG>(slot.buffer.size()), nullptr, &slot.overlapped);
    const DWORD code = done ? ERROR_SUCCESS : GetLastError();
    slot.pending = done || code == ERROR_IO_PENDING;
    if (done) SetEvent(slot.event.value);
    if (!slot.pending && !idle_error(code)) error = windows_error(L"Submit USB IN", code);
    return slot.pending;
  }
  bool submit_until_queued(Read& slot, std::wstring& error) {
    // Keep the ring's submission order even if the driver immediately reports
    // an idle timeout. A later slot must not be requeued ahead of this one.
    while (!stopping_) {
      if (submit(slot, error)) return true;
      if (!error.empty() || WaitForSingleObject(stop_.value, 10) == WAIT_OBJECT_0) return false;
    }
    return false;
  }
  void receive_loop() noexcept {
    std::wstring error;
    try {
      for (auto& slot : reads_) {
        if (!submit_until_queued(slot, error)) break;
      }
      std::size_t next = 0;
      while (!stopping_ && error.empty()) {
        auto& slot = reads_[next];
        if (!slot.pending) {
          if (!submit_until_queued(slot, error)) break;
        }
        const HANDLE events[] = {stop_.value, slot.event.value};
        const DWORD wait = WaitForMultipleObjects(2, events, FALSE, 250);
        if (wait == WAIT_TIMEOUT) continue; // Normal idle, including before START.
        if (wait == WAIT_OBJECT_0) break;
        if (wait != WAIT_OBJECT_0 + 1) { error = windows_error(L"Wait for USB IN", GetLastError()); break; }
        DWORD transferred = 0;
        const BOOL done = WinUsb_GetOverlappedResult(usb_.value, &slot.overlapped, &transferred, FALSE);
        const DWORD code = done ? ERROR_SUCCESS : GetLastError();
        if (!done && code == ERROR_IO_INCOMPLETE) continue;
        slot.pending = false;
        if (!done && !idle_error(code)) { error = windows_error(L"Complete USB IN", code); break; }
        // Deliver in submission order, even if a later request's event fired first.
        // The buffer remains owned here and valid until the callback returns.
        if (done && transferred && received_ && !stopping_) received_(slot.buffer.data(), transferred);
        if (stopping_) break;
        if (!submit_until_queued(slot, error)) break;
        next = (next + 1) % reads_.size();
      }
    } catch (const std::exception&) {
      error = L"USB receiver or data callback failed.";
    } catch (...) {
      error = L"Unexpected USB receiver failure.";
    }
    alive_ = false;
    CancelIoEx(file_.value, nullptr);
    SetEvent(stop_.value);
    for (auto& slot : reads_) {
      if (!slot.pending) continue;
      DWORD ignored = 0;
      WinUsb_GetOverlappedResult(usb_.value, &slot.overlapped, &ignored, TRUE);
      slot.pending = false;
    }
    // No locks are held in callbacks. The owner posts disconnection to its own
    // thread; it must never call close() from this receiver callback.
    if (!stopping_ && !error.empty() && failed_) {
      try { failed_(error); } catch (...) {}
    }
  }
  void close_locked() noexcept {
    {
      std::lock_guard<std::mutex> state(state_mutex_);
      stopping_ = true;
      alive_ = false;
      if (stop_.value) SetEvent(stop_.value);
      if (file_.value && file_.value != INVALID_HANDLE_VALUE) CancelIoEx(file_.value, nullptr);
    }
    if (receiver_.joinable()) receiver_.join();
    // A sender may still be draining its cancellation. Keep all USB/event
    // handles alive until it releases the writer lock.
    std::lock_guard<std::timed_mutex> writer(write_mutex_);
    std::lock_guard<std::mutex> state(state_mutex_);
    usb_.reset();
    file_.reset();
    stop_.reset();
    for (auto& slot : reads_) { slot.event.reset(); slot.buffer.clear(); slot.pending = false; }
    received_ = {};
    failed_ = {};
  }
  std::mutex lifecycle_mutex_, state_mutex_;
  std::timed_mutex write_mutex_;
  std::atomic<bool> stopping_{true}, alive_{false};
  Handle file_, stop_;
  UsbHandle usb_;
  UCHAR in_ = 0, out_ = 0;
  std::array<Read, kReadCount> reads_;
  std::thread receiver_;
  BytesReceived received_;
  TransportFailed failed_;
};
} // namespace

bool can_connect_device(const DeviceInfo& device) {
  if (device.simulated) return true;
  return device.winusb_ready && device.path.compare(0, 4, L"\\\\?\\") == 0 &&
      device.path.find(L'#') != std::wstring::npos && matches_orbvi_hardware_id(device.path);
}

bool matches_orbvi_hardware_id(const std::wstring& hardware_id) {
  const auto id = upper(hardware_id);
  for (const auto* product : {L"VID_3652&PID_1056", L"VID_3652&PID_1055"}) {
    const std::wstring needle(product);
    const auto position = id.find(needle);
    if (position == std::wstring::npos) continue;
    const auto end = position + needle.size();
    const auto boundary = [](wchar_t ch) { return ch == L'\\' || ch == L'#' || ch == L'&'; };
    if ((position == 0 || boundary(id[position - 1])) &&
        (end == id.size() || boundary(id[end]))) return true;
  }
  return false;
}

std::vector<DeviceInfo> enumerate_winusb_devices(std::wstring& note) {
  struct Node {
    DeviceInfo device;
    std::wstring instance, parent, service;
    ULONG problem = 0;
    bool target = false, other_interface = false;
  };
  std::map<std::wstring, Node> nodes;
  std::map<std::wstring, GUID> guids;
  guids.emplace(L"USB_DEVICE", kUsbDeviceGuid);
  DeviceSet all(SetupDiGetClassDevsW(nullptr, L"USB", nullptr, DIGCF_PRESENT | DIGCF_ALLCLASSES));
  note.clear();
  if (all.value == INVALID_HANDLE_VALUE) {
    note = windows_error(L"Enumerate USB devices", GetLastError());
    return {};
  }
  for (DWORD i = 0;; ++i) {
    SP_DEVINFO_DATA data{};
    data.cbSize = sizeof(data);
    if (!SetupDiEnumDeviceInfo(all.value, i, &data)) break;
    const auto id = instance_id(all.value, data);
    const auto ids = property(all.value, data, SPDRP_HARDWAREID);
    if (!matches_orbvi_hardware_id(id) &&
        std::none_of(ids.begin(), ids.end(), matches_orbvi_hardware_id)) continue;
    Node node;
    node.instance = id;
    node.parent = upper(parent_id(data.DevInst));
    node.service = upper(first_property(all.value, data, SPDRP_SERVICE));
    ULONG status = 0;
    CM_Get_DevNode_Status(&status, &node.problem, data.DevInst, 0);
    node.device.path = id; // Diagnostic-only rows use their real PnP instance ID.
    node.device.product_id = upper(id).find(L"PID_1055") != std::wstring::npos ? 0x1055 : 0x1056;
    node.device.label = first_property(all.value, data, SPDRP_FRIENDLYNAME);
    if (node.device.label.empty()) node.device.label = first_property(all.value, data, SPDRP_DEVICEDESC);
    if (node.device.label.empty()) node.device.label = L"ORBVI USB";
    const auto slash = id.find_last_of(L'\\');
    node.device.serial = slash == std::wstring::npos ? id : id.substr(slash + 1);
    for (const auto& compatible : property(all.value, data, SPDRP_COMPATIBLEIDS)) {
      const auto text = upper(compatible);
      if (text == L"USB\\CLASS_FF&SUBCLASS_58&PROT_35") node.target = true;
      if (text.find(L"USB\\CLASS_") == 0 && text.find(L"&PROT_") != std::wstring::npos &&
          text != L"USB\\CLASS_FF&SUBCLASS_58&PROT_35") node.other_interface = true;
    }
    device_guids(all.value, data, guids);
    nodes.emplace(upper(id), std::move(node));
  }
  std::vector<DeviceInfo> devices;
  std::set<std::wstring> ready_instances, paths;
  for (const auto& entry : guids) {
    DeviceSet interfaces(SetupDiGetClassDevsW(&entry.second, nullptr, nullptr,
        DIGCF_PRESENT | DIGCF_DEVICEINTERFACE));
    if (interfaces.value == INVALID_HANDLE_VALUE) continue;
    for (DWORD i = 0;; ++i) {
      SP_DEVICE_INTERFACE_DATA interface_data{};
      interface_data.cbSize = sizeof(interface_data);
      if (!SetupDiEnumDeviceInterfaces(interfaces.value, nullptr, &entry.second, i, &interface_data)) break;
      DWORD required = 0;
      SetupDiGetDeviceInterfaceDetailW(interfaces.value, &interface_data, nullptr, 0, &required, nullptr);
      if (required < sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA_W) || required > 64 * 1024) continue;
      std::vector<BYTE> storage(required);
      auto* detail = reinterpret_cast<SP_DEVICE_INTERFACE_DETAIL_DATA_W*>(storage.data());
      detail->cbSize = sizeof(*detail);
      SP_DEVINFO_DATA data{};
      data.cbSize = sizeof(data);
      if (!SetupDiGetDeviceInterfaceDetailW(interfaces.value, &interface_data, detail, required, nullptr, &data)) continue;
      const auto id = upper(instance_id(interfaces.value, data));
      const auto found = nodes.find(id);
      // Never initialize the composite parent, ADB, UVC or an unbound function.
      // Otherwise a parent probe may produce ERROR_NOT_ENOUGH_MEMORY, which says
      // nothing about the actual capture interface's driver.
      if (found == nodes.end() || !found->second.target || found->second.service != L"WINUSB") continue;
      const std::wstring path(detail->DevicePath);
      if (!matches_orbvi_hardware_id(path) || !paths.insert(upper(path)).second) continue;
      Handle file;
      UsbHandle usb;
      UCHAR input = 0, output = 0;
      USHORT packet = 0;
      std::wstring error;
      if (!initialize_path(path, file, usb, input, output, packet, error)) {
        found->second.device.diagnostic = L"数据接口初始化失败：" + error + L"；接口=" + found->second.instance;
        continue;
      }
      auto device = found->second.device;
      device.path = path;
      device.winusb_ready = true;
      device.diagnostic.clear();
      if (ready_instances.insert(id).second) devices.push_back(std::move(device));
    }
  }
  std::set<std::wstring> target_parents;
  for (const auto& entry : nodes)
    if (entry.second.target || ready_instances.count(entry.first)) target_parents.insert(entry.second.parent);
  for (const auto& entry : nodes) {
    const auto& node = entry.second;
    if (ready_instances.count(entry.first)) continue;
    if (!node.target && target_parents.count(entry.first)) continue;
    // ADB and other composite functions are never offered as capture interfaces.
    if (!node.target && upper(node.instance).find(L"&MI_") != std::wstring::npos) continue;
    auto device = node.device;
    device.label += node.target && node.service.empty()
        ? L"（缺少 WinUSB 驱动 · Code " + std::to_wstring(node.problem) + L"）" : L"（WinUSB 未就绪）";
    if (node.target) {
      if (node.service.empty())
        device.diagnostic = L"X5 数据接口未安装驱动（Code " + std::to_wstring(node.problem) + L"）：" + node.instance +
            L"。请仅为 ff/58/35 安装 WinUSB；保留 ADB、UVC 和 USB 复合父设备。";
      else if (node.service != L"WINUSB")
        device.diagnostic = L"X5 数据接口当前驱动为 " + node.service + L"，本程序需要 WinUSB：" + node.instance;
      else if (device.diagnostic.empty())
        device.diagnostic = L"数据接口已有 WinUSB，但未找到可打开的接口路径：" + node.instance +
            L"。请检查 DeviceInterfaceGUIDs 注册和设备状态（Code " + std::to_wstring(node.problem) + L"），然后重新插拔、刷新。";
    } else {
      device.diagnostic = L"已发现 ORBVI 复合设备，但没有 ff/58/35 数据子接口。请检查板端 USB gadget 配置；不要给复合父设备安装 WinUSB。";
    }
    devices.push_back(std::move(device));
  }
  if (devices.empty()) note = L"No ORBVI 3652:1055/1056 vendor interface is present.";
  else {
    for (const auto& device : devices) if (!device.winusb_ready && !device.diagnostic.empty()) {
      if (!note.empty()) note += L"\n";
      note += device.diagnostic;
    }
  }
  return devices;
}

std::unique_ptr<DeviceTransport> make_winusb_transport() {
  return std::make_unique<WinUsbTransport>();
}
} // namespace orbvi::app
