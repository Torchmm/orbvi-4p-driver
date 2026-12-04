#pragma once

#include "orbvi_usb/control_protocol.hpp"
#include "orbvi_usb/device_control.hpp"

#include <cstdint>
#include <string>

struct libusb_device_handle;

namespace orbvi::usb {

// Includes make_device_request/make_set_parameter_request and typed reply
// decoders for a Windows/Linux client without ROS. Send and receive through
// the same claimed handle; the existing X5US parser delivers COMMAND replies.
// Match both opcode and request_id. Timeout means outcome unknown: GET before
// retrying a mutating request, using the returned revision for compare-and-set.
// Send one complete fixed-size X5UC request over the vendor Bulk OUT
// endpoint.  The caller owns/claims the libusb handle and serializes calls.
bool send_libusb_control_request(libusb_device_handle* handle,
                                 std::uint8_t out_endpoint,
                                 const ControlRequest& request,
                                 unsigned timeout_ms,
                                 std::string& error) noexcept;

std::uint64_t next_control_request_id() noexcept;

}  // namespace orbvi::usb
