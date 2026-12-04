#include "orbvi_usb/board/device_control_manager.hpp"
#include <chrono>
#include <stdexcept>
#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while (false)
int main() {
  using namespace orbvi::usb;
  namespace fs = std::filesystem;
  const auto dir = fs::temp_directory_path() / ("orbvi-manager-" +
      std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  fs::create_directory(dir);
  const auto path = dir / "settings";
  board::DeviceControlManager manager(path, {}, true);
  auto set = make_set_parameter_request(1, ParameterId::trigger_hz, 0, 20, 1);
  CHECK(manager.handle(set).status == ControlStatus::accepted);
  CHECK(manager.snapshot().pending_revision == 2);
  CHECK(manager.handle(set).status == ControlStatus::revision_conflict);
  CHECK(manager.snapshot().pending_revision == 2);
  auto save = make_device_request(ControlOpcode::save_parameters, 2, 2);
  CHECK(manager.handle(save).status == ControlStatus::accepted);
  CHECK(manager.handle(save).status == ControlStatus::already_in_state);
  board::DeviceControlManager rebooted(path, {}, true);
  CHECK(rebooted.snapshot().pending.trigger_hz == 20);
  CHECK(rebooted.snapshot().saved_revision == 2);
  CHECK(rebooted.handle(make_set_parameter_request(20, ParameterId::resolution_profile, 0, 4)).status == ControlStatus::accepted);
  CHECK(rebooted.handle(make_device_request(ControlOpcode::save_parameters, 21)).status == ControlStatus::accepted);
  board::DeviceControlManager resolution_reboot(path, {}, true);
  CHECK(resolution_reboot.snapshot().pending.resolution_profile == 4);
  CHECK(resolution_reboot.snapshot().pending.trigger_hz == 20);
  std::string error;
  CHECK(manager.prepare_startup(dir / "startup", error));
  set = make_set_parameter_request(3, ParameterId::trigger_hz, 0, 15, 2);
  CHECK(manager.handle(set).status == ControlStatus::accepted);
  CHECK(manager.snapshot().startup.trigger_hz == 20);
  CHECK(manager.snapshot().startup_revision == 2 && manager.snapshot().pending_revision == 3);
  board::DeviceControlManager raw(dir / "raw", {}, false);
  CHECK(raw.handle(make_set_parameter_request(4, ParameterId::exposure_mode, 15, 2)).status == ControlStatus::unsupported);
  CHECK(raw.handle(make_set_parameter_request(22, ParameterId::resolution_profile, 0, 4)).status == ControlStatus::unsupported);
  auto bad = make_device_request(ControlOpcode::get_parameters, 5);
  bad.flags = 1;
  CHECK(manager.handle(bad).status == ControlStatus::invalid_request);
  bool fail_after_replace = true;
  board::DeviceControlManager uncertain(path, {}, true,
      [&](const fs::path& file, const DeviceParameters& p, std::uint32_t rev, std::string& err) {
        if (!board::save_device_parameters(file, p, rev, err)) return false;
        if (fail_after_replace) { err = "injected directory fsync failure after rename"; return false; }
        return true;
      });
  CHECK(uncertain.handle(make_set_parameter_request(6, ParameterId::trigger_hz, 0, 25)).status == ControlStatus::accepted);
  CHECK(uncertain.handle(make_device_request(ControlOpcode::save_parameters, 7)).status == ControlStatus::storage_error);
  CHECK(uncertain.snapshot().saved_revision == uncertain.snapshot().pending_revision);
  CHECK(uncertain.snapshot().saved.trigger_hz == 25);
  CHECK(uncertain.snapshot().flags & kParametersSaveUncertain);
  fail_after_replace = false;
  CHECK(uncertain.handle(make_device_request(ControlOpcode::save_parameters, 8)).status == ControlStatus::accepted);
  CHECK(!(uncertain.snapshot().flags & kParametersSaveUncertain));
  // Saved NV12 exposure overrides can be cleared through USB after switching
  // to a RAW transport; unsupported controls must not trap the device.
  CHECK(uncertain.handle(make_set_parameter_request(9, ParameterId::exposure_mode, 15, 2)).status == ControlStatus::accepted);
  CHECK(uncertain.handle(make_device_request(ControlOpcode::save_parameters, 10)).status == ControlStatus::accepted);
  board::DeviceControlManager switched(path, {}, false);
  CHECK(switched.handle(make_set_parameter_request(11, ParameterId::exposure_mode, 15, 0)).status == ControlStatus::accepted);
  const auto reset_resolution = switched.handle(make_set_parameter_request(23, ParameterId::resolution_profile, 0, 0)).status;
  CHECK(reset_resolution == ControlStatus::accepted || reset_resolution == ControlStatus::already_in_state);
  CHECK(switched.prepare_startup(dir / "startup", error));
  fs::remove(dir / "startup"); fs::remove(path); fs::remove(dir);
}
