#pragma once
#include "orbvi_usb/board/device_parameter_store.hpp"
#include <functional>

namespace orbvi::usb::board {
struct DeviceManagementResult {
  ControlStatus status = ControlStatus::accepted;
  std::vector<std::uint8_t> body;
  std::string error;
};
class DeviceControlManager {
 public:
  using Saver = std::function<bool(const std::filesystem::path&, const DeviceParameters&,
                                    std::uint32_t, std::string&)>;
  DeviceControlManager(std::filesystem::path persistent_path, DeviceParameters defaults,
                        bool isp_controls_supported, Saver saver = save_device_parameters);
  DeviceManagementResult handle(const ControlRequest&);
  bool prepare_startup(const std::filesystem::path& frozen_path, std::string& error);
  const ParameterSnapshot& snapshot() const noexcept { return parameters_; }
  const std::string& load_error() const noexcept { return load_error_; }
 private:
  std::filesystem::path persistent_path_;
  bool isp_controls_supported_;
  Saver saver_;
  ParameterSnapshot parameters_;
  std::string load_error_;
};
}
