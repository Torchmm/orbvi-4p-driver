#pragma once

#include "orbvi_usb/control_protocol.hpp"

#include <cstdint>
#include <string>

struct libusb_device_handle;

namespace orbvi::usb {

// Send one complete fixed-size X5UC request over the vendor Bulk OUT
// endpoint.  The caller owns/claims the libusb handle and serializes calls.
bool send_libusb_control_request(libusb_device_handle* handle,
                                 std::uint8_t out_endpoint,
                                 const ControlRequest& request,
                                 unsigned timeout_ms,
                                 std::string& error) noexcept;

std::uint64_t next_control_request_id() noexcept;

}  // namespace orbvi::usb
