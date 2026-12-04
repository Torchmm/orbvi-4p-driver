#include "orbvi_usb/control_protocol.hpp"
#include "orbvi_usb/device_control.hpp"

#include "orbvi_usb/protocol.hpp"

#include <algorithm>
#include <stdexcept>

namespace orbvi::usb {
namespace {

void store_le16(std::uint8_t* output, std::uint16_t value) noexcept {
  output[0] = static_cast<std::uint8_t>(value);
  output[1] = static_cast<std::uint8_t>(value >> 8U);
}

std::uint16_t load_le16(const std::uint8_t* input) noexcept {
  return static_cast<std::uint16_t>(input[0]) |
         static_cast<std::uint16_t>(input[1] << 8U);
}

bool valid_opcode(ControlOpcode opcode) noexcept {
  switch (opcode) {
    case ControlOpcode::start:
    case ControlOpcode::stop:
    case ControlOpcode::keepalive:
    case ControlOpcode::status:
    case ControlOpcode::get_parameters:
    case ControlOpcode::set_parameter:
    case ControlOpcode::save_parameters:
    case ControlOpcode::get_time_status:
      return true;
  }
  return false;
}

bool valid_status(ControlStatus status) noexcept {
  return static_cast<std::uint32_t>(status) <=
         static_cast<std::uint32_t>(ControlStatus::storage_error);
}

bool valid_state(ControlState state) noexcept {
  return static_cast<std::uint32_t>(state) <=
         static_cast<std::uint32_t>(ControlState::fault);
}

}  // namespace

std::array<std::uint8_t, kControlRequestSize> encode_control_request(
    const ControlRequest& request) {
  if (!valid_opcode(request.opcode) || request.request_id == 0) {
    throw std::invalid_argument("invalid USB control request");
  }
  std::array<std::uint8_t, kControlRequestSize> output{};
  std::copy(kControlMagic.begin(), kControlMagic.end(), output.begin());
  output[4] = kControlVersion;
  output[5] = static_cast<std::uint8_t>(request.opcode);
  store_le16(output.data() + 6,
             static_cast<std::uint16_t>(kControlRequestSize));
  store_le64(output.data() + 8, request.request_id);
  store_le32(output.data() + 16, request.camera_mask);
  store_le32(output.data() + 20, request.flags);
  store_le64(output.data() + 24, request.maximum_skew_ns);
  store_le32(output.data() + 32, request.lease_timeout_ms);
  store_le32(output.data() + 36,
             crc32_iso_hdlc(output.data(), kControlRequestSize - 4U));
  return output;
}

bool decode_control_request(const std::uint8_t* data, std::size_t size,
                            ControlRequest& output,
                            std::string& error) noexcept {
  output = ControlRequest{};
  if (!data || size != kControlRequestSize) {
    error = "invalid USB control request size";
    return false;
  }
  if (!std::equal(kControlMagic.begin(), kControlMagic.end(), data) ||
      data[4] != kControlVersion ||
      load_le16(data + 6) != kControlRequestSize) {
    error = "invalid USB control request prefix";
    return false;
  }
  if (load_le32(data + 36) !=
      crc32_iso_hdlc(data, kControlRequestSize - 4U)) {
    error = "USB control request CRC mismatch";
    return false;
  }
  const auto opcode = static_cast<ControlOpcode>(data[5]);
  if (!valid_opcode(opcode)) {
    error = "unknown USB control opcode";
    return false;
  }
  output.opcode = opcode;
  output.request_id = load_le64(data + 8);
  output.camera_mask = load_le32(data + 16);
  output.flags = load_le32(data + 20);
  output.maximum_skew_ns = load_le64(data + 24);
  output.lease_timeout_ms = load_le32(data + 32);
  if (output.request_id == 0) {
    error = "USB control request ID is zero";
    return false;
  }
  error.clear();
  return true;
}

std::array<std::uint8_t, kControlResponsePayloadSize>
encode_control_response_payload(const ControlResponse& response) {
  if (!valid_opcode(response.opcode) || !valid_status(response.status) ||
      !valid_state(response.state) || response.request_id == 0) {
    throw std::invalid_argument("invalid USB control response");
  }
  std::array<std::uint8_t, kControlResponsePayloadSize> output{};
  store_le32(output.data() + 0, 1);
  store_le32(output.data() + 4,
             static_cast<std::uint32_t>(response.opcode));
  store_le64(output.data() + 8, response.request_id);
  store_le32(output.data() + 16,
             static_cast<std::uint32_t>(response.status));
  store_le32(output.data() + 20,
             static_cast<std::uint32_t>(response.state));
  store_le32(output.data() + 24, response.producer_pid);
  store_le32(output.data() + 28, response.restart_count);
  store_le32(output.data() + 32, response.detail_code);
  store_le32(output.data() + 36,
             crc32_iso_hdlc(output.data(), kControlResponsePayloadSize - 4U));
  return output;
}

bool decode_control_response_payload(const std::uint8_t* data,
                                     std::size_t size,
                                     ControlResponse& output,
                                     std::string& error) noexcept {
  output = ControlResponse{};
  if (data && size >= 4 && load_le32(data) == 2) {
    std::vector<std::uint8_t> body;
    return decode_device_reply(data, size, output, body, error);
  }
  if (!data || size != kControlResponsePayloadSize || load_le32(data) != 1) {
    error = "invalid USB control response size or version";
    return false;
  }
  if (load_le32(data + 36) !=
      crc32_iso_hdlc(data, kControlResponsePayloadSize - 4U)) {
    error = "USB control response CRC mismatch";
    return false;
  }
  const auto opcode = static_cast<ControlOpcode>(load_le32(data + 4));
  const auto status = static_cast<ControlStatus>(load_le32(data + 16));
  const auto state = static_cast<ControlState>(load_le32(data + 20));
  if (load_le32(data + 4) != static_cast<std::uint32_t>(opcode) ||
      !valid_opcode(opcode) || !valid_status(status) || !valid_state(state)) {
    error = "invalid USB control response enum";
    return false;
  }
  output.opcode = opcode;
  output.request_id = load_le64(data + 8);
  output.status = status;
  output.state = state;
  output.producer_pid = load_le32(data + 24);
  output.restart_count = load_le32(data + 28);
  output.detail_code = load_le32(data + 32);
  if (output.request_id == 0) {
    error = "USB control response ID is zero";
    return false;
  }
  error.clear();
  return true;
}

ControlRequestParser::ControlRequestParser(Handler handler, void* context)
    : handler_(handler), context_(context) {
  if (!handler_) throw std::invalid_argument("control handler is empty");
  buffer_.reserve(kControlRequestSize * 2U);
}

void ControlRequestParser::feed(const std::uint8_t* data, std::size_t size) {
  if (size == 0) return;
  if (!data) throw std::invalid_argument("control parser received null data");
  buffer_.insert(buffer_.end(), data, data + size);
  parse();
}

void ControlRequestParser::reset() { buffer_.clear(); }

void ControlRequestParser::parse() {
  for (;;) {
    const auto magic =
        std::search(buffer_.begin(), buffer_.end(), kControlMagic.begin(),
                    kControlMagic.end());
    if (magic == buffer_.end()) {
      const std::size_t keep =
          std::min(buffer_.size(), kControlMagic.size() - 1U);
      discarded_bytes_ += buffer_.size() - keep;
      if (keep != 0) {
        std::vector<std::uint8_t> suffix(buffer_.end() -
                                             static_cast<std::ptrdiff_t>(keep),
                                         buffer_.end());
        buffer_.swap(suffix);
      } else {
        buffer_.clear();
      }
      return;
    }
    const auto prefix =
        static_cast<std::size_t>(std::distance(buffer_.begin(), magic));
    if (prefix != 0) {
      discarded_bytes_ += prefix;
      buffer_.erase(buffer_.begin(), magic);
    }
    if (buffer_.size() < kControlRequestSize) return;

    ControlRequest request;
    std::string error;
    if (!decode_control_request(buffer_.data(), kControlRequestSize, request,
                                error)) {
      ++rejected_;
      ++discarded_bytes_;
      buffer_.erase(buffer_.begin());
      continue;
    }
    buffer_.erase(buffer_.begin(),
                  buffer_.begin() +
                      static_cast<std::ptrdiff_t>(kControlRequestSize));
    ++accepted_;
    handler_(request, context_);
  }
}

const char* to_string(ControlOpcode opcode) noexcept {
  switch (opcode) {
    case ControlOpcode::start: return "start";
    case ControlOpcode::stop: return "stop";
    case ControlOpcode::keepalive: return "keepalive";
    case ControlOpcode::status: return "status";
    case ControlOpcode::get_parameters: return "get-parameters";
    case ControlOpcode::set_parameter: return "set-parameter";
    case ControlOpcode::save_parameters: return "save-parameters";
    case ControlOpcode::get_time_status: return "get-time-status";
  }
  return "unknown";
}

const char* to_string(ControlStatus status) noexcept {
  switch (status) {
    case ControlStatus::accepted: return "accepted";
    case ControlStatus::already_in_state: return "already-in-state";
    case ControlStatus::invalid_request: return "invalid-request";
    case ControlStatus::busy: return "busy";
    case ControlStatus::internal_error: return "internal-error";
    case ControlStatus::unsupported: return "unsupported";
    case ControlStatus::out_of_range: return "out-of-range";
    case ControlStatus::revision_conflict: return "revision-conflict";
    case ControlStatus::storage_error: return "storage-error";
  }
  return "unknown";
}

const char* to_string(ControlState state) noexcept {
  switch (state) {
    case ControlState::idle: return "idle";
    case ControlState::starting: return "starting";
    case ControlState::streaming: return "streaming";
    case ControlState::stopping: return "stopping";
    case ControlState::fault: return "fault";
  }
  return "unknown";
}

}  // namespace orbvi::usb
