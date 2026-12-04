#include "orbvi_usb/device_control.hpp"
#include "orbvi_usb/protocol.hpp"
#include <algorithm>
#include <stdexcept>

namespace orbvi::usb {
namespace {
bool fail(std::string& error, const char* message) { error = message; return false; }
bool valid_time(const TimeStatus& t) {
  constexpr auto required = kTimeStatusEnabled | kTimeStatusPpsFresh |
                            kTimeStatusRmcFresh | kTimeStatusNtpLocked;
  return (t.flags & ~255U) == 0 &&
      (!(t.flags & kTimeStatusExternalLocked) ||
       ((t.flags & required) == required && !(t.flags & kTimeStatusSimulated)));
}
}
ControlRequest make_device_request(ControlOpcode opcode, std::uint64_t id,
                                   std::uint32_t revision) {
  if (opcode != ControlOpcode::get_parameters && opcode != ControlOpcode::save_parameters &&
      opcode != ControlOpcode::get_time_status)
    throw std::invalid_argument("not a device query/save opcode");
  ControlRequest request;
  request.opcode = opcode; request.request_id = id; request.lease_timeout_ms = revision;
  return request;
}
ControlRequest make_set_parameter_request(std::uint64_t id, ParameterId parameter,
    std::uint32_t mask, std::uint64_t value, std::uint32_t revision) {
  ControlRequest request;
  request.opcode = ControlOpcode::set_parameter; request.request_id = id;
  request.camera_mask = mask; request.flags = static_cast<std::uint32_t>(parameter);
  request.maximum_skew_ns = value; request.lease_timeout_ms = revision;
  return request;
}
bool valid_device_parameters(const DeviceParameters& p, std::string& error) {
  if (p.trigger_hz < 1 || p.trigger_hz > 30) return fail(error, "trigger Hz must be 1..30");
  if (p.imu_hz < 1 || p.imu_hz > 4000) return fail(error, "IMU Hz must be 1..4000 (driver must support rate)");
  if (p.resolution_profile >= kImageResolutions.size()) return fail(error, "resolution profile must be 0..8");
  for (const auto& c : p.cameras) {
    if (static_cast<unsigned>(c.exposure_mode) > 2) return fail(error, "invalid exposure mode");
    if (c.exposure_us < 1 || c.exposure_us > 1000000 ||
        (c.exposure_mode == ExposureMode::manual && c.exposure_us > 1000000U / p.trigger_hz))
      return fail(error, "exposure exceeds protocol range or trigger period");
    if (c.analog_gain_milli < 1000 || c.analog_gain_milli > 256000 ||
        c.digital_gain_milli < 1000 || c.digital_gain_milli > 256000)
      return fail(error, "gain must be 1000..256000 (1000 = 1x; sensor limits also apply)");
  }
  error.clear(); return true;
}
ControlStatus stage_parameter(DeviceParameters& p, ParameterId id, std::uint32_t mask,
                               std::uint64_t value, std::string& error) {
  const auto n = static_cast<std::uint32_t>(id);
  if (n < 1 || n > 7) { error = "unknown parameter ID"; return ControlStatus::unsupported; }
  const bool global = n <= 2 || id == ParameterId::resolution_profile;
  if ((global && mask != 0) || (!global && (mask == 0 || (mask & ~15U) != 0))) {
    error = "invalid parameter camera scope"; return ControlStatus::invalid_request;
  }
  if (value > std::numeric_limits<std::uint32_t>::max()) {
    error = "parameter integer overflow"; return ControlStatus::out_of_range;
  }
  auto candidate = p;
  const auto v = static_cast<std::uint32_t>(value);
  if (id == ParameterId::trigger_hz) candidate.trigger_hz = v;
  if (id == ParameterId::imu_hz) candidate.imu_hz = v;
  if (id == ParameterId::resolution_profile) candidate.resolution_profile = v;
  for (unsigned i = 0; i < 4; ++i) {
    if (!(mask & (1U << i))) continue;
    auto& c = candidate.cameras[i];
    switch (id) {
      case ParameterId::exposure_mode: c.exposure_mode = static_cast<ExposureMode>(v); break;
      case ParameterId::exposure_us: c.exposure_us = v; break;
      case ParameterId::analog_gain_milli: c.analog_gain_milli = v; break;
      case ParameterId::digital_gain_milli: c.digital_gain_milli = v; break;
      default: break;
    }
  }
  if (!valid_device_parameters(candidate, error)) return ControlStatus::out_of_range;
  p = candidate; return ControlStatus::accepted;
}
std::vector<std::uint8_t> encode_device_parameters(const DeviceParameters& p) {
  std::string error;
  if (!valid_device_parameters(p, error)) throw std::invalid_argument(error);
  std::vector<std::uint8_t> out(kDeviceParametersSize, 0);
  store_le32(out.data(), 2); store_le32(out.data() + 4, p.trigger_hz);
  store_le32(out.data() + 8, p.imu_hz);
  store_le32(out.data() + 12, p.resolution_profile);
  for (unsigned i = 0; i < 4; ++i) {
    auto* b = out.data() + 16 + i * 16;
    const auto& c = p.cameras[i];
    store_le32(b, static_cast<std::uint32_t>(c.exposure_mode));
    store_le32(b + 4, c.exposure_us); store_le32(b + 8, c.analog_gain_milli);
    store_le32(b + 12, c.digital_gain_milli);
  }
  return out;
}
bool decode_device_parameters(const std::uint8_t* b, std::size_t size,
                              DeviceParameters& out, std::string& error) {
  if (!b || size != kDeviceParametersSize ||
      (load_le32(b) != 1 && load_le32(b) != 2) ||
      (load_le32(b) == 1 && load_le32(b + 12) != 0))
    return fail(error, "invalid device parameter body");
  DeviceParameters p;
  p.trigger_hz = load_le32(b + 4); p.imu_hz = load_le32(b + 8);
  p.resolution_profile = load_le32(b) == 2 ? load_le32(b + 12) : 0;
  for (unsigned i = 0; i < 4; ++i) {
    const auto* c = b + 16 + i * 16;
    p.cameras[i] = {static_cast<ExposureMode>(load_le32(c)), load_le32(c + 4),
                    load_le32(c + 8), load_le32(c + 12)};
  }
  if (!valid_device_parameters(p, error)) return false;
  out = p; return true;
}
std::vector<std::uint8_t> encode_parameter_snapshot(const ParameterSnapshot& p) {
  std::vector<std::uint8_t> out(16, 0);
  store_le32(out.data(), p.pending_revision); store_le32(out.data() + 4, p.saved_revision);
  store_le32(out.data() + 8, p.startup_revision); store_le32(out.data() + 12, p.flags);
  for (const auto* config : {&p.pending, &p.saved, &p.startup}) {
    const auto bytes = encode_device_parameters(*config);
    out.insert(out.end(), bytes.begin(), bytes.end());
  }
  return out;
}
bool decode_parameter_snapshot(const std::uint8_t* b, std::size_t size,
                               ParameterSnapshot& out, std::string& error) {
  if (!b || size != 16 + 3 * kDeviceParametersSize) return fail(error, "invalid parameter snapshot length");
  ParameterSnapshot p;
  p.pending_revision = load_le32(b); p.saved_revision = load_le32(b + 4);
  p.startup_revision = load_le32(b + 8); p.flags = load_le32(b + 12);
  if (p.pending_revision == 0 || (p.flags & ~15U) ||
      ((p.flags & kParametersSavedValid) && p.saved_revision == 0) ||
      ((p.flags & kParametersStartupValid) && p.startup_revision == 0))
    return fail(error, "invalid parameter snapshot revisions/flags");
  unsigned offset = 16;
  for (auto* config : {&p.pending, &p.saved, &p.startup}) {
    if (!decode_device_parameters(b + offset, kDeviceParametersSize, *config, error)) return false;
    offset += static_cast<unsigned>(kDeviceParametersSize);
  }
  out = p; error.clear(); return true;
}
std::vector<std::uint8_t> encode_time_status(const TimeStatus& t) {
  if (!valid_time(t)) throw std::invalid_argument("invalid time status flags");
  std::vector<std::uint8_t> out(56, 0);
  store_le32(out.data(), 1); store_le32(out.data() + 4, t.flags);
  store_le64(out.data() + 8, t.board_realtime_ns); store_le64(out.data() + 16, t.sampled_monotonic_ns);
  store_le64(out.data() + 24, t.pps_sequence); store_le64(out.data() + 32, t.pps_realtime_ns);
  store_le64(out.data() + 40, t.rmc_utc_ns);
  store_le32(out.data() + 48, t.pps_age_ms); store_le32(out.data() + 52, t.rmc_age_ms);
  return out;
}
bool decode_time_status(const std::uint8_t* b, std::size_t size, TimeStatus& out, std::string& error) {
  if (!b || size != 56 || load_le32(b) != 1) return fail(error, "invalid time status length/version");
  TimeStatus t;
  t.flags = load_le32(b + 4); t.board_realtime_ns = load_le64(b + 8);
  t.sampled_monotonic_ns = load_le64(b + 16); t.pps_sequence = load_le64(b + 24);
  t.pps_realtime_ns = load_le64(b + 32); t.rmc_utc_ns = load_le64(b + 40);
  t.pps_age_ms = load_le32(b + 48); t.rmc_age_ms = load_le32(b + 52);
  if (!valid_time(t)) return fail(error, "inconsistent time status flags");
  out = t; error.clear(); return true;
}
std::vector<std::uint8_t> encode_device_reply(const ControlResponse& r, const std::vector<std::uint8_t>& body) {
  if (body.size() > kMaximumDeviceReplyBody) throw std::length_error("device reply too large");
  const auto header = encode_control_response_payload(r);
  std::vector<std::uint8_t> out(header.begin(), header.end());
  store_le32(out.data(), 2); store_le32(out.data() + 36, static_cast<std::uint32_t>(body.size()));
  out.insert(out.end(), body.begin(), body.end());
  const auto crc = crc32_iso_hdlc(out.data(), out.size());
  out.resize(out.size() + 4); store_le32(out.data() + out.size() - 4, crc);
  return out;
}
bool decode_device_reply(const std::uint8_t* b, std::size_t size, ControlResponse& out,
                          std::vector<std::uint8_t>& body, std::string& error) {
  if (!b || size < 44 || size > 44 + kMaximumDeviceReplyBody || load_le32(b) != 2 ||
      load_le32(b + 36) != size - 44 ||
      load_le32(b + size - 4) != crc32_iso_hdlc(b, size - 4))
    return fail(error, "invalid device reply size/version/CRC");
  std::array<std::uint8_t, 40> legacy{};
  std::copy(b, b + 40, legacy.begin());
  store_le32(legacy.data(), 1);
  store_le32(legacy.data() + 36, crc32_iso_hdlc(legacy.data(), 36));
  if (!decode_control_response_payload(legacy.data(), legacy.size(), out, error)) return false;
  body.assign(b + 40, b + size - 4); error.clear(); return true;
}
}  // namespace orbvi::usb
