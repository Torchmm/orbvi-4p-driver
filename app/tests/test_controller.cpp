#include "controller.hpp"
#include <windows.h>
#include <iostream>
#include <thread>
#include <stdexcept>
#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while(false)
using namespace orbvi::app;
template<class F> void wait_for(AppController& c,F predicate) {
  const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(8);
  while(std::chrono::steady_clock::now()<end) {
    auto s=c.snapshot(); if(predicate(s)) return;
    if(!s.error.empty()) std::wcerr << s.error << L'\n';
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  throw std::runtime_error("controller deadline");
}
int main() {
  auto state=std::filesystem::current_path()/L"test-controller-state"/std::to_wstring(steady_ns());
  SetEnvironmentVariableW(L"ORBVI_APP_STATE_DIR",state.c_str());
  AppController controller;
  DeviceInfo demo;demo.path=L"demo";demo.label=L"演示设备（模拟）";demo.simulated=true;
  controller.connect(demo);
  wait_for(controller,[](auto& s){return s.connected&&s.parameters_valid&&s.time_valid&&!s.busy;});
  std::this_thread::sleep_for(std::chrono::milliseconds(120));
  CHECK(controller.snapshot().groups_received==0 && !controller.snapshot().streaming);
  auto s=controller.snapshot();
  CHECK(s.simulated && (s.time.flags&usb::kTimeStatusSimulated));
  CHECK(!(s.time.flags&usb::kTimeStatusExternalLocked));
  ParameterEdit edit{s.parameters.pending,15};edit.desired.resolution_profile=8;
  controller.stage_parameters(edit);
  wait_for(controller,[](auto& s){return s.parameters.pending.resolution_profile==8&&!s.busy;});
  controller.save_parameters();
  wait_for(controller,[](auto& s){return (s.parameters.flags&usb::kParametersSavedValid)&&!s.busy;});
  controller.start_capture();
  wait_for(controller,[](auto& s){return s.streaming&&s.groups_received>=2&&s.previews[0]&&s.imu_received>0;});
  s=controller.snapshot();
  CHECK(s.latest_group && s.latest_group->images.complete());
  CHECK(s.latest_group->images.frames[0].descriptor.width==640);
  CHECK(s.latest_group->images.frames[0].descriptor.height==544);
  CHECK(s.parser_errors==0 && s.sequence_errors==0);
  controller.stop_capture();
  wait_for(controller,[](auto& s){return !s.streaming&&!s.busy&&s.device_state==usb::ControlState::idle;});
  const auto groups=controller.snapshot().groups_received;
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  CHECK(controller.snapshot().groups_received==groups);
  controller.disconnect();
  wait_for(controller,[](auto& s){return !s.connected&&!s.busy;});
  controller.connect(demo);
  wait_for(controller,[](auto& s){return s.connected&&s.parameters_valid&&!s.busy;});
  CHECK(controller.snapshot().parameters.pending.resolution_profile==8);
  CHECK(controller.snapshot().groups_received==0);
  std::cout << "controller explicit START / protocol / saved parameters / demo provenance passed\n";
}
