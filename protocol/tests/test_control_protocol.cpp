#include "orbvi_usb/control_protocol.hpp"

#include <array>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

void check(bool value, const char* expression, int line) {
  if (!value) {
    throw std::runtime_error("check failed at line " + std::to_string(line) +
                             ": " + expression);
  }
}
#define CHECK(expression) check(static_cast<bool>(expression), #expression, __LINE__)

struct Captured {
  std::vector<orbvi::usb::ControlRequest> requests;
};

void capture(const orbvi::usb::ControlRequest& request, void* context) {
  static_cast<Captured*>(context)->requests.push_back(request);
}

}  // namespace

int main() {
  using namespace orbvi::usb;
  ControlRequest request;
  request.opcode = ControlOpcode::start;
  request.request_id = 0x0102030405060708ULL;
  request.camera_mask = 0x0f;
  request.flags = kControlProductionFlags;
  request.maximum_skew_ns = 1000000;
  request.lease_timeout_ms = 5000;
  const auto encoded = encode_control_request(request);
  CHECK(encoded.size() == kControlRequestSize);

  ControlRequest decoded;
  std::string error;
  CHECK(decode_control_request(encoded.data(), encoded.size(), decoded, error));
  CHECK(decoded.opcode == request.opcode);
  CHECK(decoded.request_id == request.request_id);
  CHECK(decoded.camera_mask == request.camera_mask);
  CHECK(decoded.flags == request.flags);
  CHECK(decoded.maximum_skew_ns == request.maximum_skew_ns);
  CHECK(decoded.lease_timeout_ms == request.lease_timeout_ms);

  auto corrupt = encoded;
  corrupt[24] ^= 0x80;
  CHECK(!decode_control_request(corrupt.data(), corrupt.size(), decoded, error));

  Captured captured;
  ControlRequestParser parser(&capture, &captured);
  const std::array<std::uint8_t, 5> garbage{{9, 8, 7, 6, 5}};
  parser.feed(garbage.data(), garbage.size());
  parser.feed(encoded.data(), 7);
  parser.feed(encoded.data() + 7, encoded.size() - 7);
  parser.feed(corrupt.data(), corrupt.size());
  parser.feed(encoded.data(), encoded.size());
  CHECK(captured.requests.size() == 2);
  CHECK(parser.accepted() == 2);
  CHECK(parser.rejected() >= 1);
  CHECK(parser.discarded_bytes() >= garbage.size() + 1);

  ControlResponse response;
  response.opcode = ControlOpcode::start;
  response.status = ControlStatus::accepted;
  response.state = ControlState::starting;
  response.request_id = request.request_id;
  response.producer_pid = 123;
  response.restart_count = 4;
  response.detail_code = 5;
  const auto payload = encode_control_response_payload(response);
  ControlResponse decoded_response;
  CHECK(decode_control_response_payload(payload.data(), payload.size(),
                                        decoded_response, error));
  CHECK(decoded_response.opcode == response.opcode);
  CHECK(decoded_response.status == response.status);
  CHECK(decoded_response.state == response.state);
  CHECK(decoded_response.request_id == response.request_id);
  CHECK(decoded_response.producer_pid == response.producer_pid);
  CHECK(decoded_response.restart_count == response.restart_count);
  CHECK(decoded_response.detail_code == response.detail_code);
  return 0;
}
