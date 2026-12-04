#include "orbvi_usb/device_control.hpp"
#include "orbvi_usb/protocol.hpp"
#include <iostream>
#include <stdexcept>

#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while (false)

int main() {
  using namespace orbvi::usb;
  std::string error;
  DeviceParameters parameters;
  CHECK(parameters.trigger_hz == 10);
  CHECK(parameters.resolution_profile == 0);
  const auto original = encode_device_parameters(parameters);
  CHECK(stage_parameter(parameters, ParameterId::trigger_hz, 1, 20, error) == ControlStatus::invalid_request);
  CHECK(stage_parameter(parameters, ParameterId::trigger_hz, 0, 31, error) == ControlStatus::out_of_range);
  CHECK(encode_device_parameters(parameters) == original);
  CHECK(stage_parameter(parameters, ParameterId::trigger_hz, 0, 20, error) == ControlStatus::accepted);
  CHECK(stage_parameter(parameters, ParameterId::exposure_mode, 0xf, 2, error) == ControlStatus::accepted);
  CHECK(stage_parameter(parameters, ParameterId::exposure_us, 2, 15000, error) == ControlStatus::accepted);
  CHECK(parameters.cameras[1].exposure_us == 15000);
  CHECK(parameters.cameras[0].exposure_us == 10000);
  CHECK(stage_parameter(parameters, ParameterId::analog_gain_milli, 0x10, 2000, error) == ControlStatus::invalid_request);
  CHECK(stage_parameter(parameters, ParameterId::analog_gain_milli, 1, 999, error) == ControlStatus::out_of_range);
  CHECK(stage_parameter(parameters, static_cast<ParameterId>(999), 0, 1, error) == ControlStatus::unsupported);
  CHECK(stage_parameter(parameters, ParameterId::exposure_us, 0xf, 100000, error) == ControlStatus::out_of_range);
  for (std::uint32_t profile = 0; profile < 9; ++profile) {
    CHECK(stage_parameter(parameters, ParameterId::resolution_profile, 0, profile, error) == ControlStatus::accepted);
    const auto config = encode_device_parameters(parameters);
    CHECK(load_le32(config.data()) == 2 && load_le32(config.data() + 12) == profile);
    DeviceParameters copy;
    CHECK(decode_device_parameters(config.data(), config.size(), copy, error));
    CHECK(copy.resolution_profile == profile);
    CHECK(copy.cameras[1].exposure_us == 15000);
  }
  CHECK(stage_parameter(parameters, ParameterId::resolution_profile, 0, 9, error) == ControlStatus::out_of_range);
  CHECK(parameters.resolution_profile == 8);
  CHECK(stage_parameter(parameters, ParameterId::resolution_profile, 1, 4, error) == ControlStatus::invalid_request);
  auto legacy_config = encode_device_parameters(parameters);
  store_le32(legacy_config.data(), 1); store_le32(legacy_config.data() + 12, 0);
  DeviceParameters migrated;
  CHECK(decode_device_parameters(legacy_config.data(), legacy_config.size(), migrated, error));
  CHECK(migrated.resolution_profile == 0 && migrated.cameras[1].exposure_us == 15000);
  store_le32(legacy_config.data() + 12, 4);
  CHECK(!decode_device_parameters(legacy_config.data(), legacy_config.size(), migrated, error));

  const auto request = make_set_parameter_request(42, ParameterId::exposure_us, 2, 12000, 7);
  const auto bytes = encode_control_request(request);
  ControlRequest decoded;
  CHECK(decode_control_request(bytes.data(), bytes.size(), decoded, error));
  CHECK(decoded.opcode == ControlOpcode::set_parameter);
  CHECK(decoded.flags == static_cast<unsigned>(ParameterId::exposure_us));
  CHECK(decoded.maximum_skew_ns == 12000 && decoded.lease_timeout_ms == 7);
  std::vector<ControlRequest> requests;
  ControlRequestParser parser([](const ControlRequest& r, void* context) {
    static_cast<std::vector<ControlRequest>*>(context)->push_back(r);
  }, &requests);
  auto corrupt_request = bytes;
  corrupt_request[24] ^= 1;
  parser.feed(corrupt_request.data(), corrupt_request.size());
  for (const auto opcode : {ControlOpcode::get_parameters, ControlOpcode::set_parameter,
                            ControlOpcode::save_parameters, ControlOpcode::get_time_status}) {
    auto r = request; r.opcode = opcode;
    const auto frame = encode_control_request(r);
    for (const auto byte : frame) parser.feed(&byte, 1);
  }
  CHECK(requests.size() == 4 && parser.rejected() >= 1);

  ParameterSnapshot snapshot;
  snapshot.pending = parameters;
  snapshot.pending_revision = 7;
  snapshot.saved_revision = 4;
  snapshot.flags = kParametersSavedValid;
  auto body = encode_parameter_snapshot(snapshot);
  ParameterSnapshot restored;
  CHECK(decode_parameter_snapshot(body.data(), body.size(), restored, error));
  CHECK(restored.pending_revision == 7 && restored.saved_revision == 4);
  CHECK(restored.pending.cameras[1].exposure_us == 15000);
  CHECK(!decode_parameter_snapshot(body.data(), body.size() - 1, restored, error));
  auto invalid_config = encode_device_parameters(parameters);
  store_le32(invalid_config.data() + 4, 0);
  DeviceParameters bad;
  CHECK(!decode_device_parameters(invalid_config.data(), invalid_config.size(), bad, error));

  ControlResponse response;
  response.opcode = ControlOpcode::get_parameters;
  response.request_id = 42;
  response.status = ControlStatus::accepted;
  auto reply = encode_device_reply(response, body);
  ControlResponse ack;
  std::vector<std::uint8_t> decoded_body;
  CHECK(decode_device_reply(reply.data(), reply.size(), ack, decoded_body, error));
  CHECK(ack.request_id == 42 && decoded_body == body);
  CHECK(decode_control_response_payload(reply.data(), reply.size(), ack, error));
  auto wrong_length = reply;
  store_le32(wrong_length.data() + 36, 0);
  store_le32(wrong_length.data() + wrong_length.size() - 4,
      crc32_iso_hdlc(wrong_length.data(), wrong_length.size() - 4));
  CHECK(!decode_device_reply(wrong_length.data(), wrong_length.size(), ack, decoded_body, error));
  auto wide_opcode = reply;
  store_le32(wide_opcode.data() + 4, 0x105);
  store_le32(wide_opcode.data() + wide_opcode.size() - 4,
      crc32_iso_hdlc(wide_opcode.data(), wide_opcode.size() - 4));
  CHECK(!decode_device_reply(wide_opcode.data(), wide_opcode.size(), ack, decoded_body, error));
  reply.back() ^= 1;
  CHECK(!decode_device_reply(reply.data(), reply.size(), ack, decoded_body, error));
  CHECK(!decode_device_reply(reply.data(), reply.size() - 1, ack, decoded_body, error));
  response.opcode = ControlOpcode::status;
  const auto legacy = encode_control_response_payload(response);
  CHECK(legacy.size() == 40 && load_le32(legacy.data()) == 1);
  CHECK(decode_control_response_payload(legacy.data(), legacy.size(), ack, error));
  bool oversized_rejected = false;
  try { (void)encode_device_reply(response, std::vector<std::uint8_t>(513)); }
  catch (const std::length_error&) { oversized_rejected = true; }
  CHECK(oversized_rejected);

  TimeStatus time;
  time.flags = kTimeStatusEnabled | kTimeStatusPpsFresh | kTimeStatusRmcFresh |
               kTimeStatusNtpLocked | kTimeStatusExternalLocked;
  time.board_realtime_ns = 123456789;
  time.rmc_utc_ns = 123456000;
  time.pps_sequence = 17;
  auto time_bytes = encode_time_status(time);
  TimeStatus time_copy;
  CHECK(decode_time_status(time_bytes.data(), time_bytes.size(), time_copy, error));
  CHECK(time_copy.pps_sequence == 17 && time_copy.rmc_utc_ns == 123456000);
  store_le32(time_bytes.data() + 4, kTimeStatusExternalLocked);
  CHECK(!decode_time_status(time_bytes.data(), time_bytes.size(), time_copy, error));
  std::cout << "device control contracts passed\n";
}
