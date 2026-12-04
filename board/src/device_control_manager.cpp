#include "orbvi_usb/board/device_control_manager.hpp"

namespace orbvi::usb::board {
DeviceControlManager::DeviceControlManager(std::filesystem::path path,
    DeviceParameters defaults, bool isp_supported, Saver saver)
    : persistent_path_(std::move(path)), isp_controls_supported_(isp_supported), saver_(std::move(saver)) {
  parameters_.pending = defaults;
  DeviceParameters loaded;
  std::uint32_t revision = 0;
  if (load_device_parameters(persistent_path_, loaded, revision, load_error_)) {
    parameters_.pending = parameters_.saved = loaded;
    parameters_.pending_revision = parameters_.saved_revision = revision;
    parameters_.flags |= kParametersSavedValid;
  } else if (!std::filesystem::exists(persistent_path_)) {
    load_error_.clear();
  } else { parameters_.flags |= kParametersLoadFailed; }
}
DeviceManagementResult DeviceControlManager::handle(const ControlRequest& r) {
  DeviceManagementResult result;
  const bool set = r.opcode == ControlOpcode::set_parameter;
  const bool save = r.opcode == ControlOpcode::save_parameters;
  if (!set && !save && r.opcode != ControlOpcode::get_parameters) {
    result.status = ControlStatus::unsupported; return result;
  }
  if ((!set && (r.camera_mask || r.flags || r.maximum_skew_ns)) ||
      (!set && !save && r.lease_timeout_ms)) {
    result.status = ControlStatus::invalid_request; return result;
  }
  if ((set || save) && r.lease_timeout_ms && r.lease_timeout_ms != parameters_.pending_revision) {
    result.status = ControlStatus::revision_conflict;
  } else if (set) {
    const bool clearing_override = r.flags == static_cast<std::uint32_t>(ParameterId::exposure_mode) &&
                                   r.maximum_skew_ns == 0;
    const bool reduced_raw = r.flags == static_cast<std::uint32_t>(ParameterId::resolution_profile) &&
                             r.maximum_skew_ns != 0 && !isp_controls_supported_;
    if ((r.flags >= 3 && r.flags <= 6 && !isp_controls_supported_ && !clearing_override) || reduced_raw) {
      result.status = ControlStatus::unsupported;
      result.error = "ISP controls and reduced resolutions require nv12-bulk";
    } else {
      auto candidate = parameters_.pending;
      result.status = stage_parameter(candidate, static_cast<ParameterId>(r.flags),
                                      r.camera_mask, r.maximum_skew_ns, result.error);
      if (result.status == ControlStatus::accepted) {
        if (encode_device_parameters(candidate) == encode_device_parameters(parameters_.pending)) {
          result.status = ControlStatus::already_in_state;
        } else if (parameters_.pending_revision == std::numeric_limits<std::uint32_t>::max()) {
          result.status = ControlStatus::internal_error;
          result.error = "parameter revision exhausted";
        } else { parameters_.pending = candidate; ++parameters_.pending_revision; }
      }
    }
  } else if (save) {
    if ((parameters_.flags & kParametersSavedValid) && !(parameters_.flags & kParametersSaveUncertain) &&
        parameters_.saved_revision == parameters_.pending_revision) {
      result.status = ControlStatus::already_in_state;
    } else if (!saver_(persistent_path_, parameters_.pending,
                                       parameters_.pending_revision, result.error)) {
      result.status = ControlStatus::storage_error;
      // Rename may have succeeded before directory fsync failed. Re-read what
      // is actually visible, but never call an unconfirmed save durable.
      DeviceParameters visible;
      std::uint32_t visible_revision = 0;
      std::string ignored;
      if (load_device_parameters(persistent_path_, visible, visible_revision, ignored)) {
        parameters_.saved = visible; parameters_.saved_revision = visible_revision;
        parameters_.flags |= kParametersSavedValid;
        if (visible_revision == parameters_.pending_revision &&
            encode_device_parameters(visible) == encode_device_parameters(parameters_.pending))
          parameters_.flags |= kParametersSaveUncertain;
      } else {
        parameters_.saved_revision = 0;
        parameters_.flags = (parameters_.flags & ~kParametersSavedValid) | kParametersSaveUncertain;
      }
    } else {
      parameters_.saved = parameters_.pending;
      parameters_.saved_revision = parameters_.pending_revision;
      parameters_.flags = (parameters_.flags | kParametersSavedValid) &
                          ~(kParametersLoadFailed | kParametersSaveUncertain);
      load_error_.clear();
    }
  }
  result.body = encode_parameter_snapshot(parameters_);
  return result;
}
bool DeviceControlManager::prepare_startup(const std::filesystem::path& path, std::string& error) {
  if (!save_device_parameters(path, parameters_.pending, parameters_.pending_revision, error)) return false;
  parameters_.startup = parameters_.pending;
  parameters_.startup_revision = parameters_.pending_revision;
  parameters_.flags |= kParametersStartupValid;
  return true;
}
}
