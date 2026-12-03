#include "orbvi_usb/libusb_control.hpp"

#include <libusb.h>

#include <atomic>
#include <chrono>
#include <exception>
#include <limits>

namespace orbvi::usb {

bool send_libusb_control_request(libusb_device_handle* handle,
                                 std::uint8_t out_endpoint,
                                 const ControlRequest& request,
                                 unsigned timeout_ms,
                                 std::string& error) noexcept {
  if (!handle || (out_endpoint & LIBUSB_ENDPOINT_DIR_MASK) !=
                     LIBUSB_ENDPOINT_OUT ||
      timeout_ms == 0) {
    error = "invalid libusb control sender arguments";
    return false;
  }
  try {
    auto bytes = encode_control_request(request);
    int transferred = 0;
    const int result = libusb_bulk_transfer(
        handle, out_endpoint, bytes.data(), static_cast<int>(bytes.size()),
        &transferred, timeout_ms);
    if (result != LIBUSB_SUCCESS) {
      error = std::string("Bulk-OUT ") + to_string(request.opcode) +
              " failed: " + libusb_error_name(result);
      return false;
    }
    if (transferred != static_cast<int>(bytes.size())) {
      error = std::string("Bulk-OUT ") + to_string(request.opcode) +
              " was short";
      return false;
    }
    error.clear();
    return true;
  } catch (const std::exception& exception) {
    error = exception.what();
    return false;
  } catch (...) {
    error = "unknown Bulk-OUT control encoding failure";
    return false;
  }
}

std::uint64_t next_control_request_id() noexcept {
  static std::atomic<std::uint64_t> counter{1};
  const auto now = static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
  const auto value = now ^ counter.fetch_add(1, std::memory_order_relaxed);
  return value == 0 ? std::numeric_limits<std::uint64_t>::max() : value;
}

}  // namespace orbvi::usb
