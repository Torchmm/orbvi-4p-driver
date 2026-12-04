#include "controller.hpp"
#include <iostream>
#include <stdexcept>
#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while(false)
using namespace orbvi::app;
usb::ImageFrame frame() {
  usb::ImageFrame f;
  f.descriptor.payload_version=2; f.descriptor.width=4; f.descriptor.height=2;
  f.descriptor.stride=6; f.descriptor.data_size=18; f.descriptor.pixel_format=usb::PixelFormat::nv12;
  f.descriptor.orientation=usb::ImageOrientation::rotate_90_cw;
  f.message.payload.resize(144);
  const std::vector<std::uint8_t> pixels{16,235,81,81,99,99,16,235,81,81,99,99,128,128,90,240,99,99};
  f.message.payload.insert(f.message.payload.end(),pixels.begin(),pixels.end());
  return f;
}
void plan_check(usb::DeviceParameters current, const ParameterEdit& edit) {
  const auto requests=parameter_update_plan(current,edit,100);
  CHECK(!requests.empty());
  std::string error;
  for (const auto& r:requests) {
    CHECK(r.opcode==usb::ControlOpcode::set_parameter && r.request_id>=100);
    CHECK(usb::stage_parameter(current,static_cast<usb::ParameterId>(r.flags),r.camera_mask,r.maximum_skew_ns,error)==usb::ControlStatus::accepted);
  }
  CHECK(current.trigger_hz==edit.desired.trigger_hz);
  CHECK(current.cameras[0].exposure_us==edit.desired.cameras[0].exposure_us);
  CHECK(current.cameras[0].exposure_mode==edit.desired.cameras[0].exposure_mode);
}
int main() {
  auto f=frame();
  CHECK((compact_nv12(f)==std::vector<std::uint8_t>{16,235,81,81,16,235,81,81,128,128,90,240}));
  auto b=nv12_to_bgra(f);
  CHECK(b.width==4 && b.height==2 && b.pixels.size()==32);
  CHECK(b.pixels[0]==0 && b.pixels[1]==0 && b.pixels[2]==0 && b.pixels[3]==255);
  CHECK(b.pixels[4]==255 && b.pixels[5]==255 && b.pixels[6]==255);
  CHECK(b.pixels[8]<5 && b.pixels[9]<5 && b.pixels[10]>250);
  auto small=nv12_to_bgra(f,2); CHECK(small.width==2 && small.height==1);
  f.descriptor.width=3;
  bool invalid=false; try { compact_nv12(f); } catch(const std::invalid_argument&) { invalid=true; }
  CHECK(invalid);
  usb::DeviceParameters current;
  current.cameras[0].exposure_mode=usb::ExposureMode::manual;
  current.cameras[0].exposure_us=90000;
  ParameterEdit edit{current,1}; edit.desired.trigger_hz=30; edit.desired.cameras[0].exposure_us=10000;
  plan_check(current,edit);
  current=edit.desired; edit.desired.trigger_hz=10; edit.desired.cameras[0].exposure_us=80000;
  plan_check(current,edit);
  CHECK(parameter_update_plan(current,{current,15},1).empty());
  current.cameras[1].exposure_mode=usb::ExposureMode::manual;
  current.trigger_hz=10;
  current.cameras[1].exposure_us=30000;
  edit={current,1}; edit.desired.trigger_hz=30; edit.desired.cameras[0].exposure_us=1000;
  current.cameras[1].exposure_us=90000;
  edit.desired.cameras[1]=current.cameras[1];
  invalid=false; try { parameter_update_plan(current,edit,1); } catch(const std::invalid_argument&) { invalid=true; }
  CHECK(invalid);
  CHECK(utf8_to_wide(wide_to_utf8(L"四目相机"))==L"四目相机");
  CHECK(format_utc_ns(946684800000000000ULL).find(L"2000-01-01")==0);
  std::cout << "app model / NV12 / parameter ordering passed\n";
}
