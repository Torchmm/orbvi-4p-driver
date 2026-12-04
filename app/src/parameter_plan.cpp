#include "controller.hpp"
#include <stdexcept>

namespace orbvi::app {
std::vector<usb::ControlRequest> parameter_update_plan(const usb::DeviceParameters& current,
    const ParameterEdit& edit, std::uint64_t id) {
  if(!edit.camera_mask || (edit.camera_mask&~15U) || !id)
    throw std::invalid_argument("select camera0..3 or all cameras");
  auto target=current;
  target.trigger_hz=edit.desired.trigger_hz; target.imu_hz=edit.desired.imu_hz;
  target.resolution_profile=edit.desired.resolution_profile;
  for(unsigned c=0;c<4;++c) if(edit.camera_mask&(1U<<c)) target.cameras[c]=edit.desired.cameras[c];
  std::string error;
  if(!usb::valid_device_parameters(target,error)) throw std::invalid_argument(error);
  if(usb::encode_device_parameters(target)==usb::encode_device_parameters(current)) return {};
  auto staged=current;
  std::vector<usb::ControlRequest> out;
  auto set=[&](usb::ParameterId parameter,unsigned mask,std::uint32_t value) {
    auto candidate=staged;
    const auto result=usb::stage_parameter(candidate,parameter,mask,value,error);
    if(result!=usb::ControlStatus::accepted) throw std::invalid_argument(error);
    if(usb::encode_device_parameters(candidate)==usb::encode_device_parameters(staged)) return;
    if(!id) throw std::overflow_error("request ID exhausted");
    out.push_back(usb::make_set_parameter_request(id++,parameter,mask,value)); staged=candidate;
  };
  if(target.trigger_hz!=current.trigger_hz)
    for(unsigned c=0;c<4;++c) if(staged.cameras[c].exposure_mode==usb::ExposureMode::manual)
      set(usb::ParameterId::exposure_mode,1U<<c,0);
  set(usb::ParameterId::trigger_hz,0,target.trigger_hz);
  set(usb::ParameterId::imu_hz,0,target.imu_hz);
  set(usb::ParameterId::resolution_profile,0,target.resolution_profile);
  for(unsigned c=0;c<4;++c) if(edit.camera_mask&(1U<<c)) {
    const auto& desired=target.cameras[c];
    // Leave manual mode before setting a latent time outside its current
    // period when the final mode is auto/BSP.
    if(desired.exposure_mode!=usb::ExposureMode::manual)
      set(usb::ParameterId::exposure_mode,1U<<c,static_cast<unsigned>(desired.exposure_mode));
    set(usb::ParameterId::exposure_us,1U<<c,desired.exposure_us);
    set(usb::ParameterId::analog_gain_milli,1U<<c,desired.analog_gain_milli);
    set(usb::ParameterId::digital_gain_milli,1U<<c,desired.digital_gain_milli);
  }
  for(unsigned c=0;c<4;++c)
    set(usb::ParameterId::exposure_mode,1U<<c,static_cast<unsigned>(target.cameras[c].exposure_mode));
  return out;
}
}
