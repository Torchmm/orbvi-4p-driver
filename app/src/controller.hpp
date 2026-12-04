#pragma once
#include "model.hpp"
#include "transport.hpp"
#include <functional>

namespace orbvi::app {
class AppController {
 public:
  AppController();
  explicit AppController(std::function<std::unique_ptr<DeviceTransport>(const DeviceInfo&)> transport_factory);
  ~AppController();
  AppController(const AppController&) = delete;
  AppController& operator=(const AppController&) = delete;
  void set_notify(std::function<void()>); // lightweight: UI PostMessage only
  void refresh_devices();
  void connect(const DeviceInfo&); // demo requires simulated=true; connection stays idle
  void disconnect();
  void start_capture();
  void stop_capture();
  void read_parameters();
  void stage_parameters(const ParameterEdit&);
  void save_parameters();
  void start_recording(const RecordingOptions&);
  void stop_recording();
  void screenshot(const std::filesystem::path&);
  ControllerSnapshot snapshot() const;
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
// Validated transient staging plan; disables manual modes while changing
// interdependent exposure/FPS values, restores all final modes at the end.
std::vector<usb::ControlRequest> parameter_update_plan(const usb::DeviceParameters& current,
    const ParameterEdit&, std::uint64_t first_request_id);
}
