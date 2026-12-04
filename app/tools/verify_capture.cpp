#include "controller.hpp"
#include "recording.hpp"
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <thread>
using namespace orbvi::app;
namespace {
void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
template<class Predicate> ControllerSnapshot until(AppController& controller,Predicate test,unsigned seconds) {
  const auto deadline=steady_ns()+std::uint64_t(seconds)*1000000000;
  std::wstring last;
  while(steady_ns()<deadline) {
    auto state=controller.snapshot();
    if(!state.log.empty()&&state.log.back()!=last){last=state.log.back();std::cout<<wide_to_utf8(last)<<'\n';}
    if(!state.error.empty())throw std::runtime_error(wide_to_utf8(state.error));
    if(test(state))return state;
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
  }
  throw std::runtime_error("hardware verification deadline expired");
}
}
int wmain(int argc,wchar_t** argv) {
  bool run=false;unsigned duration=12,fps_override=0;int profile=-1;std::filesystem::path output;
  for(int i=1;i<argc;++i) {
    const std::wstring arg=argv[i];
    if(arg==L"--run")run=true;
    else if(arg==L"--seconds"&&i+1<argc)duration=static_cast<unsigned>(std::stoul(argv[++i]));
    else if(arg==L"--output"&&i+1<argc)output=argv[++i];
    else if(arg==L"--fps"&&i+1<argc)fps_override=static_cast<unsigned>(std::stoul(argv[++i]));
    else if(arg==L"--profile"&&i+1<argc)profile=std::stoi(argv[++i]);
    else {std::cerr<<"Usage: orbvi_verify_capture --run --seconds 12 --output NEW_DIRECTORY [--profile 0..8] [--fps 1..30]\n";return 2;}
  }
  if(!run||output.empty()||duration<3||duration>120){std::cerr<<"Explicit --run and a new output directory are required. Close the GUI first.\n";return 2;}
  AppController controller;
  try {
    check(!std::filesystem::exists(output),"output directory already exists");
    std::filesystem::create_directories(output);
    std::wstring note;const auto devices=enumerate_winusb_devices(note);
    std::vector<DeviceInfo> ready;
    for(const auto& device:devices)if(!device.simulated&&can_connect_device(device))ready.push_back(device);
    check(ready.size()==1,"exactly one ready real ORBVI capture interface is required");
    controller.connect(ready.front());
    auto state=until(controller,[](auto& s){return s.connected&&s.parameters_valid&&s.time_valid&&!s.busy;},8);
    check(!state.streaming&&state.device_state==usb::ControlState::idle,"board must be idle before verification");
    if(fps_override||profile>=0) {
      check((!fps_override||fps_override<=30)&&profile<=8,"fps/profile override outside protocol range");
      ParameterEdit edit{state.parameters.pending,15};
      if(fps_override)edit.desired.trigger_hz=fps_override;
      if(profile>=0)edit.desired.resolution_profile=static_cast<unsigned>(profile);
      controller.stage_parameters(edit);
      state=until(controller,[&](auto& s){return !s.busy&&s.parameters.pending.trigger_hz==edit.desired.trigger_hz&&
        s.parameters.pending.resolution_profile==edit.desired.resolution_profile;},8);
      std::cout<<"Debug parameters staged (not saved): fps="<<state.parameters.pending.trigger_hz<<" profile="<<state.parameters.pending.resolution_profile<<'\n';
    }
    const auto fps=state.parameters.pending.trigger_hz;
    controller.start_capture();
    state=until(controller,[](auto& s){return s.streaming&&s.groups_received>=2&&s.previews[0]&&s.imu_valid&&!s.busy;},25);
    check(state.latest_group&&!state.latest_group->simulated,"hardware verification received no real group");
    RecordingOptions recording;recording.directory=output/L"recording";recording.fps=fps;recording.bitrate_mbps=6;
    controller.start_recording(recording);
    state=until(controller,[](auto& s){return s.recording.active&&!s.busy;},5);
    const auto first_groups=state.groups_received,first_imu=state.imu_received,begin=steady_ns();
    while(steady_ns()-begin<std::uint64_t(duration)*1000000000) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));state=controller.snapshot();
      check(state.connected&&state.streaming,"capture stopped or USB disconnected");
      check(state.error.empty()&&state.recording.error.empty(),"controller or recording failed");
    }
    state=controller.snapshot();const auto groups=state.groups_received-first_groups,imus=state.imu_received-first_imu;
    const auto elapsed=static_cast<double>(steady_ns()-begin)/1e9;
    check(state.time_valid,"time-status queries stopped responding during capture");
    check(state.parser_errors==0&&state.sequence_errors==0,"protocol or sequence integrity error");
    check(groups>=duration&&imus>=duration,"capture did not continue throughout verification");
    for(const auto& entry:state.log)check(entry.find(L"reply timed out")==std::wstring::npos,"a command timed out during capture startup");
    auto group=state.latest_group;check(group&&group->images.complete(),"latest four-camera group is incomplete");
    for(unsigned c=0;c<4;++c)check(group->images.frames[c].descriptor.pixel_format==usb::PixelFormat::nv12,"camera did not deliver NV12");
    controller.stop_recording();
    auto stopped=until(controller,[](auto& s){return !s.recording.active&&!s.recording.stopping&&!s.busy;},15);
    check(stopped.recording.error.empty()&&stopped.recording.groups_written>0&&stopped.recording.imu_written>0,"recording failed to finalize real data");
    const auto snapshot=save_snapshot(*group,output/L"snapshots");
    controller.stop_capture();
    until(controller,[](auto& s){return !s.streaming&&!s.busy&&s.device_state==usb::ControlState::idle;},20);
    const auto& image=group->images.frames[0].descriptor;
    std::ofstream report(output/L"result.json");
    report<<"{\n  \"success\": true,\n  \"simulated\": false,\n  \"width\": "<<image.width<<",\n  \"height\": "<<image.height
      <<",\n  \"configured_hz\": "<<fps<<",\n  \"received_groups\": "<<groups<<",\n  \"received_imu\": "<<imus
      <<",\n  \"elapsed_seconds\": "<<elapsed<<",\n  \"measured_group_hz\": "<<groups/elapsed
      <<",\n  \"parser_errors\": "<<state.parser_errors<<",\n  \"sequence_errors\": "<<state.sequence_errors
      <<",\n  \"groups_written\": "<<stopped.recording.groups_written<<",\n  \"imu_written\": "<<stopped.recording.imu_written
      <<",\n  \"record_groups_dropped\": "<<stopped.recording.groups_dropped<<",\n  \"record_imu_dropped\": "<<stopped.recording.imu_dropped
      <<",\n  \"time_queries_fresh\": true,\n  \"stopped_idle\": true\n}\n";
    report.close();std::cout<<"PASS real hardware: "<<image.width<<'x'<<image.height<<" groups="<<groups<<" rate="<<groups/elapsed<<" imu="<<imus<<" snapshot="<<wide_to_utf8(snapshot.wstring())<<'\n';
    controller.disconnect();return 0;
  }catch(const std::exception& e) {
    std::cerr<<"FAIL real hardware: "<<e.what()<<'\n';
    controller.stop_recording();controller.stop_capture();
    try{until(controller,[](auto& s){return !s.busy&&!s.streaming&&!s.recording.active;},20);}catch(...){}
    return 1;
  }
}
