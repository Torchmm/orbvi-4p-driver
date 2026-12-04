#include "controller.hpp"
#include "recording.hpp"
#include "transport.hpp"
#include "orbvi_usb/stream_parser.hpp"
#include <windows.h>
#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <map>
#include <mutex>
#include <stdexcept>
#include <thread>

namespace orbvi::app {
namespace {
std::filesystem::path state_directory() {
  wchar_t buffer[32768]{};
  DWORD size=GetEnvironmentVariableW(L"ORBVI_APP_STATE_DIR",buffer,32768);
  if(size&&size<32768) return buffer;
  size=GetEnvironmentVariableW(L"LOCALAPPDATA",buffer,32768);
  if(!size||size>=32768) throw std::runtime_error("LOCALAPPDATA unavailable");
  return std::filesystem::path(buffer)/L"OrbviControl";
}
void require(bool condition,const char* text) {if(!condition)throw std::runtime_error(text);}
usb::ControlRequest control_request(usb::ControlOpcode opcode,std::uint64_t id,std::uint32_t revision=0) {
  if(static_cast<unsigned>(opcode)>=5)return usb::make_device_request(opcode,id,revision);
  usb::ControlRequest r;r.opcode=opcode;r.request_id=id;return r;
}
}
struct AppController::Impl {
  struct Reply {usb::ControlResponse response;std::vector<std::uint8_t> body;std::string invalid_body;};
  struct Pending {usb::ControlOpcode opcode;std::optional<Reply> reply;};
  struct Action {std::function<void()> run;std::wstring label;bool busy;};
  mutable std::mutex state_mutex;
  ControllerSnapshot state;
  std::function<void()> notification;
  std::atomic<std::uint64_t> last_notify{0},next_id{steady_ns()|1ULL},active_start{0},generation{0},invalid_records{0};
  std::atomic<bool> shutdown{false},failure_pending{false},poll_pending{false},fault_finalization_pending{false};
  std::mutex action_mutex,transport_mutex,pending_mutex,preview_mutex;
  std::condition_variable action_cv,pending_cv,preview_cv;
  std::deque<Action> actions;
  std::map<std::uint64_t,Pending> pending;
  std::unique_ptr<DeviceTransport> transport;
  Recorder recorder;
  std::function<std::unique_ptr<DeviceTransport>(const DeviceInfo&)> transport_factory;
  usb::SessionInfo session;
  usb::ImageGroupAssembler assembler;
  usb::StreamParser parser;
  std::shared_ptr<const CaptureGroup> preview_group;
  std::thread worker,maintenance,preview_worker;
  std::uint32_t capture_fps=10;
  bool have_session=false;
  explicit Impl(std::function<std::unique_ptr<DeviceTransport>(const DeviceInfo&)> factory):transport_factory(std::move(factory)),parser([this](usb::Message&& m){message(std::move(m));},usb::ProtocolMode::v2,
      [this](const usb::SessionEvent& e){session_event(e);},true) {
    worker=std::thread([this]{work();});
    maintenance=std::thread([this]{maintain();});
    preview_worker=std::thread([this]{preview();});
  }
  ~Impl() {
    {std::lock_guard<std::mutex> l(state_mutex);notification={};}
    shutdown.store(true);action_cv.notify_all();pending_cv.notify_all();preview_cv.notify_all();
    if(maintenance.joinable())maintenance.join();
    if(worker.joinable())worker.join();
    if(active_start.exchange(0)) {
      auto stop=control_request(usb::ControlOpcode::stop,id());
      std::wstring ignored;send(stop,ignored);
    }
    close_transport();
    if(preview_worker.joinable())preview_worker.join();
    recorder.stop();
  }
  std::uint64_t id(){return next_id.fetch_add(1);}
  void notify(bool force=false) {
    const auto now=steady_ns(),last=last_notify.load();
    if(!force&&now-last<50000000)return;
    last_notify.store(now);
    std::function<void()> f;{std::lock_guard<std::mutex> l(state_mutex);f=notification;}
    if(f&&!shutdown.load())f();
  }
  void log(const std::wstring& text) {
    std::lock_guard<std::mutex> l(state_mutex);
    if(state.log.size()>=100)state.log.erase(state.log.begin());
    state.log.push_back(text);
  }
  void enqueue(std::function<void()> fn,std::wstring label,bool busy=true) {
    {std::lock_guard<std::mutex> l(action_mutex);if(shutdown.load())return;
      actions.push_back({std::move(fn),std::move(label),busy});}
    action_cv.notify_one();
  }
  void work() {
    while(!shutdown.load()) {
      Action a;
      {std::unique_lock<std::mutex> l(action_mutex);
        action_cv.wait(l,[&]{return shutdown.load()||!actions.empty();});
        if(shutdown.load())break;a=std::move(actions.front());actions.pop_front();}
      if(a.busy) {std::lock_guard<std::mutex> l(state_mutex);state.busy=true;state.status=a.label;state.error.clear();}
      notify(true);
      try {a.run();if(a.busy)log(a.label+L"：完成");}
      catch(const std::exception& e) {
        if(!shutdown.load()) {
          const auto text=utf8_to_wide(e.what());
          if(a.busy){std::lock_guard<std::mutex> l(state_mutex);state.error=text;state.status=a.label+L"：失败";}
          log(a.label+L"："+text);
        }
      }
      if(a.busy){std::lock_guard<std::mutex> l(state_mutex);state.busy=false;}
      notify(true);
    }
  }
  bool send(const usb::ControlRequest& request,std::wstring& error) {
    const auto bytes=usb::encode_control_request(request);
    std::lock_guard<std::mutex> l(transport_mutex);
    if(!transport){error=L"设备未连接";return false;}
    return transport->send(std::vector<std::uint8_t>(bytes.begin(),bytes.end()),error);
  }
  Reply rpc(const usb::ControlRequest& request,unsigned timeout_ms=3500) {
    {std::lock_guard<std::mutex> l(pending_mutex);pending.emplace(request.request_id,Pending{request.opcode,{}});}
    std::wstring error;
    if(!send(request,error)) {
      {std::lock_guard<std::mutex> l(pending_mutex);pending.erase(request.request_id);}
      throw std::runtime_error(wide_to_utf8(error));
    }
    std::unique_lock<std::mutex> l(pending_mutex);
    const bool arrived=pending_cv.wait_for(l,std::chrono::milliseconds(timeout_ms),[&]{
      const auto it=pending.find(request.request_id);
      return shutdown.load()||failure_pending.load()||(it!=pending.end()&&it->second.reply.has_value());});
    const auto it=pending.find(request.request_id);
    if(!arrived||shutdown.load()||failure_pending.load()||it==pending.end()||!it->second.reply) {
      pending.erase(request.request_id);
      if(failure_pending.load())throw std::runtime_error("USB transport disconnected");
      throw std::runtime_error(std::string(usb::to_string(request.opcode))+" reply timed out (result unknown; read back before retry)");
    }
    auto result=std::move(*it->second.reply);pending.erase(it);l.unlock();
    if(!result.invalid_body.empty())throw std::runtime_error(result.invalid_body);
    const auto status=result.response.status;
    if(status!=usb::ControlStatus::accepted&&status!=usb::ControlStatus::already_in_state)
      throw std::runtime_error(std::string(usb::to_string(request.opcode))+": "+usb::to_string(status));
    return result;
  }
  void connected_required() {
    std::lock_guard<std::mutex> l(state_mutex);require(state.connected,"device is not connected");
  }
  void close_transport() {
    std::unique_ptr<DeviceTransport> old;
    {std::lock_guard<std::mutex> l(transport_mutex);old=std::move(transport);}
    if(old)old->close();
  }
  void disconnect(bool graceful=true) {
    const bool was_capturing=active_start.exchange(0)!=0;
    if(graceful&&was_capturing) {
      try {rpc(control_request(usb::ControlOpcode::stop,id()),20000);}
      catch(const std::exception& e){log(L"断开前 STOP："+utf8_to_wide(e.what()));}
    }
    active_start.store(0);close_transport();recorder.stop();
    ++generation;invalid_records.store(0);have_session=false;parser.reset();assembler.reset_session(generation.load(),15);
    {std::lock_guard<std::mutex> l(preview_mutex);preview_group.reset();}
    {std::lock_guard<std::mutex> l(state_mutex);
      state.connected=false;state.streaming=false;state.parameters_valid=false;state.time_valid=false;
      state.imu_valid=false;state.device_state=usb::ControlState::idle;state.status=L"未连接";
      state.previews={};state.latest_group.reset();}
    failure_pending.store(false);
  }
  void connect(const DeviceInfo& device) {
    if(!transport_factory&&!can_connect_device(device))
      throw std::runtime_error("WINUSB_NOT_READY: install WinUSB on ff/58/35 and refresh before connecting. "+wide_to_utf8(device.diagnostic));
    disconnect();
    {std::lock_guard<std::mutex> l(state_mutex);
      const auto devices=state.devices;const auto logs=state.log;const bool busy=state.busy;
      state=ControllerSnapshot{};state.devices=devices;state.log=logs;state.busy=busy;
      state.device=device;state.simulated=device.simulated;state.status=L"正在连接";}
    auto candidate=transport_factory?transport_factory(device):
      (device.simulated?make_demo_transport(state_directory()/L"demo-parameters.bin"):make_winusb_transport());
    candidate->open(device,[this](const std::uint8_t* data,std::size_t size){receive(data,size);},
        [this](const std::wstring& e){transport_failed(e);});
    {std::lock_guard<std::mutex> l(transport_mutex);transport=std::move(candidate);}
    {std::lock_guard<std::mutex> l(state_mutex);state.connected=true;state.status=device.simulated?L"演示设备已连接（模拟），等待开始":L"已连接，等待开始";}
    // Initial state discovery never sends START.
    read_parameters();query_time();
  }
  void read_parameters(){connected_required();rpc(control_request(usb::ControlOpcode::get_parameters,id()));}
  void query_time(){connected_required();rpc(control_request(usb::ControlOpcode::get_time_status,id()),1800);}
  void start() {
    connected_required();require(!active_start.load(),"capture is already active");
    {std::lock_guard<std::mutex> l(state_mutex);require(state.parameters_valid,"read parameters before START");capture_fps=state.parameters.pending.trigger_hz;
      state.parameters.flags&=~usb::kParametersStartupValid;}
    auto request=control_request(usb::ControlOpcode::start,id());
    request.camera_mask=15;request.flags=usb::kControlProductionFlags;
    request.maximum_skew_ns=1000000;request.lease_timeout_ms=10000;
    active_start.store(request.request_id);
    try {rpc(request,15000);} catch(...) {
      // START may have reached the board despite a lost ACK. STOP explicitly;
      // removing KEEPALIVE also guarantees the bounded board lease expires.
      active_start.store(0);std::wstring ignored;
      send(control_request(usb::ControlOpcode::stop,id()),ignored);throw;
    }
    try{read_parameters();}catch(const std::exception& e){log(L"启动配置查询："+utf8_to_wide(e.what()));}
    {std::lock_guard<std::mutex> l(state_mutex);
      if(active_start.load())state.status=L"已请求采集，等待完整四目数据";}
  }
  void stop() {
    connected_required();active_start.store(0);
    try {rpc(control_request(usb::ControlOpcode::stop,id()),20000);}
    catch(...) {active_start.store(0);recorder.stop();throw;}
    active_start.store(0);recorder.stop();
    {std::lock_guard<std::mutex> l(state_mutex);state.streaming=false;
      if(state.device_state!=usb::ControlState::fault)state.status=L"采集已停止";}
  }
  void stage(const ParameterEdit& edit) {
    connected_required();usb::DeviceParameters current;
    {std::lock_guard<std::mutex> l(state_mutex);require(state.parameters_valid,"read parameters first");current=state.parameters.pending;}
    auto requests=parameter_update_plan(current,edit,next_id.fetch_add(64));
    try {
      for(auto& r:requests) {
        {std::lock_guard<std::mutex> l(state_mutex);r.lease_timeout_ms=state.parameters.pending_revision;}
        rpc(r);
      }
    }catch(...) {try{read_parameters();}catch(...){}throw;}
    {std::lock_guard<std::mutex> l(state_mutex);
      if(state.device_state!=usb::ControlState::fault)state.status=L"参数已暂存；保存后持久化，下次 START 生效";}
  }
  void save() {
    connected_required();std::uint32_t revision;
    {std::lock_guard<std::mutex> l(state_mutex);require(state.parameters_valid,"read parameters first");revision=state.parameters.pending_revision;}
    rpc(control_request(usb::ControlOpcode::save_parameters,id(),revision));
    {std::lock_guard<std::mutex> l(state_mutex);
      if(state.device_state!=usb::ControlState::fault)state.status=L"参数已保存到板端，下次 START／重启生效";}
  }
  void receive(const std::uint8_t* data,std::size_t size) {
    if(shutdown.load())return;
    {std::lock_guard<std::mutex> l(state_mutex);state.bytes_received+=size;}
    parser.feed(data,size);
    {std::lock_guard<std::mutex> l(state_mutex);
      state.parser_errors=parser.malformed_headers()+parser.checksum_errors()+invalid_records.load();
      state.sequence_errors=parser.sequence_errors()+parser.sequence_gaps();}
  }
  void session_event(const usb::SessionEvent& e) {
    if(!have_session||e.changed||e.initial) {
      session=e.info;have_session=true;
      assembler.reset_session(++generation,15);
      {std::lock_guard<std::mutex> l(preview_mutex);preview_group.reset();}
      {std::lock_guard<std::mutex> l(state_mutex);state.previews={};state.latest_group.reset();
        state.streaming=false;state.imu_valid=false;
        state.device_state=active_start.load()?usb::ControlState::starting:usb::ControlState::idle;}
      notify(true);
      log(L"USB 会话："+utf8_to_wide(session_hex(e.session_id)));
    }
  }
  void message(usb::Message&& message) {
    std::string error;
    if(message.header.type==usb::MessageType::command) {
      Reply reply;
      const bool valid=message.payload.size()==usb::kControlResponsePayloadSize?
        usb::decode_control_response_payload(message.payload.data(),message.payload.size(),reply.response,error):
        usb::decode_device_reply(message.payload.data(),message.payload.size(),reply.response,reply.body,error);
      if(!valid) {
        ++invalid_records;log(L"控制应答无效："+utf8_to_wide(error));return;
      }
      const auto& r=reply.response;
      {std::lock_guard<std::mutex> l(pending_mutex);const auto it=pending.find(r.request_id);
        if(it==pending.end()||it->second.opcode!=r.opcode)return;}
      bool new_fault=false;
      {std::lock_guard<std::mutex> l(state_mutex);
        state.device_state=r.state;
        if(r.state==usb::ControlState::idle||r.state==usb::ControlState::fault){
          state.streaming=false;active_start.store(0);
        }
        if(r.state==usb::ControlState::fault) {
          auto text=state.groups_received?L"板端采集进程异常，采集已中止；请查看板端采集日志":
              L"板端采集进程异常，未收到四目数据；请查看板端采集日志";
          std::wstring detail=text;
          if(r.detail_code)detail+=L"；detail="+std::to_wstring(r.detail_code);
          if(r.restart_count)detail+=L"；restart="+std::to_wstring(r.restart_count);
          new_fault=state.error!=detail;
          state.status=L"板端采集进程异常";state.error=std::move(detail);state.imu_valid=false;
        }
        if(r.opcode==usb::ControlOpcode::get_parameters||r.opcode==usb::ControlOpcode::set_parameter||r.opcode==usb::ControlOpcode::save_parameters) {
          usb::ParameterSnapshot p;
          if(usb::decode_parameter_snapshot(reply.body.data(),reply.body.size(),p,error)){state.parameters=p;state.parameters_valid=true;}
          else if(r.status==usb::ControlStatus::accepted||r.status==usb::ControlStatus::already_in_state){
            ++invalid_records;state.parameters_valid=false;reply.invalid_body="invalid parameter reply: "+error;
          }
        }
        if(r.opcode==usb::ControlOpcode::get_time_status&&
            (r.status==usb::ControlStatus::accepted||r.status==usb::ControlStatus::already_in_state)) {
          usb::TimeStatus t;
          if(usb::decode_time_status(reply.body.data(),reply.body.size(),t,error)) {
            state.time=t;state.time_valid=true;state.time_received_steady_ns=steady_ns();
          }else {++invalid_records;state.time_valid=false;reply.invalid_body="invalid time-status reply: "+error;}
        }
      }
      if(r.state==usb::ControlState::fault) {
        if(new_fault)log(L"板端报告采集进程异常；START 租约已释放，请查看板端采集日志");
        // Receiver callbacks may update lightweight state, but MP4/CSV draining
        // and finalization belong to the controller worker. Coalesce repeated
        // fault ACKs while that action is already queued or running.
        const auto recording=recorder.status();
        if((recording.active||recording.stopping)&&!fault_finalization_pending.exchange(true)) {
          enqueue([this]{
            try {recorder.stop();}
            catch(...) {fault_finalization_pending.store(false);throw;}
            fault_finalization_pending.store(false);
          },L"板端异常，结束录制并保存",false);
        }
      }
      {std::lock_guard<std::mutex> l(pending_mutex);auto it=pending.find(r.request_id);
        if(it!=pending.end()&&it->second.opcode==r.opcode)it->second.reply=std::move(reply);}
      pending_cv.notify_all();notify();return;
    }
    if(message.header.type==usb::MessageType::image) {
      std::optional<usb::ImageGroup> complete;
      const auto result=assembler.accept_image(std::move(message),complete,error);
      if(result==usb::ImageGroupAcceptResult::rejected){++invalid_records;log(L"图像组无效："+utf8_to_wide(error));return;}
      if(!complete||!active_start.load())return;
      std::uint32_t bad=0;
      if(!usb::validate_image_group_data_crc(*complete,bad)) {++invalid_records;log(L"图像 CRC 错误：cam"+std::to_wstring(bad));return;}
      for(const auto& frame:complete->frames)if(frame.descriptor.pixel_format!=usb::PixelFormat::nv12) {
        log(L"当前上位机需要 NV12 固件");return;
      }
      auto group=std::make_shared<CaptureGroup>();group->images=std::move(*complete);group->session=session;
      group->received_steady_ns=steady_ns();
      {std::lock_guard<std::mutex> l(state_mutex);group->simulated=state.simulated;
        state.latest_group=group;++state.groups_received;state.streaming=true;state.device_state=usb::ControlState::streaming;
        state.status=state.simulated?L"正在采集（模拟数据）":L"正在采集";}
      recorder.enqueue_group(group);
      bool dropped=false;
      {std::lock_guard<std::mutex> l(preview_mutex);dropped=static_cast<bool>(preview_group);preview_group=group;}
      if(dropped){std::lock_guard<std::mutex> l(state_mutex);++state.preview_dropped;}
      preview_cv.notify_one();notify();return;
    }
    if(message.header.type==usb::MessageType::imu) {
      if(!active_start.load())return;
      CaptureImu imu;
      if(!usb::decode_imu_payload(message.payload.data(),message.payload.size(),imu.sample,error)){++invalid_records;return;}
      imu.session=message.header.session_id;imu.header_timestamp_ns=message.header.timestamp_ns;
      {std::lock_guard<std::mutex> l(state_mutex);imu.simulated=state.simulated;state.imu=imu.sample;state.imu_valid=true;++state.imu_received;}
      recorder.enqueue_imu(imu);notify();
    }
  }
  void transport_failed(const std::wstring& error) {
    if(shutdown.load()||failure_pending.exchange(true))return;
    active_start.store(0);
    {std::lock_guard<std::mutex> l(state_mutex);state.connected=false;state.streaming=false;state.time_valid=false;}
    pending_cv.notify_all();notify(true);
    enqueue([this,error]{disconnect(false);{std::lock_guard<std::mutex> l(state_mutex);state.error=error;state.status=L"USB 连接中断";}},L"处理 USB 中断",false);
  }
  void preview() {
    while(!shutdown.load()) {
      std::shared_ptr<const CaptureGroup> group;
      {std::unique_lock<std::mutex> l(preview_mutex);preview_cv.wait(l,[&]{return shutdown.load()||preview_group;});
        if(shutdown.load())break;group=std::move(preview_group);}
      try {
        std::array<std::shared_ptr<const BgraImage>,4> images;
        for(unsigned c=0;c<4;++c)images[c]=std::make_shared<BgraImage>(nv12_to_bgra(group->images.frames[c],640));
        {std::lock_guard<std::mutex> l(state_mutex);
          if(group->images.session_generation==generation.load())state.previews=std::move(images);}
        notify();
      }catch(const std::exception& e){log(L"预览转换："+utf8_to_wide(e.what()));}
    }
  }
  void maintain() {
    auto last=steady_ns(),keep=last,poll=last;std::uint64_t bytes=0,groups=0,imus=0;
    while(!shutdown.load()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));if(shutdown.load())break;
      const auto now=steady_ns();
      if(now-keep>=1000000000) {
        keep=now;const auto start=active_start.load();
        if(start) {auto r=control_request(usb::ControlOpcode::keepalive,start);std::wstring error;
          if(!send(r,error))log(L"KEEPALIVE："+error);}
      }
      if(now-poll>=1000000000) {
        poll=now;bool connected;
        {std::lock_guard<std::mutex> l(state_mutex);connected=state.connected;}
        if(connected&&!poll_pending.exchange(true))enqueue([this]{
          try{query_time();}catch(const std::exception& e){log(L"授时查询："+utf8_to_wide(e.what()));}
          poll_pending.store(false);
        },L"查询授时",false);
      }
      if(now-last>=1000000000) {
        {std::lock_guard<std::mutex> l(state_mutex);const auto seconds=static_cast<double>(now-last)/1e9;
          state.megabytes_per_second=static_cast<double>(state.bytes_received>=bytes?state.bytes_received-bytes:state.bytes_received)/seconds/1e6;
          state.group_hz=static_cast<double>(state.groups_received>=groups?state.groups_received-groups:state.groups_received)/seconds;
          state.imu_hz=static_cast<double>(state.imu_received>=imus?state.imu_received-imus:state.imu_received)/seconds;
          bytes=state.bytes_received;groups=state.groups_received;imus=state.imu_received;}
        last=now;notify(true);
      }
    }
  }
};
AppController::AppController():AppController(std::function<std::unique_ptr<DeviceTransport>(const DeviceInfo&)>{}){}
AppController::AppController(std::function<std::unique_ptr<DeviceTransport>(const DeviceInfo&)> factory):impl_(std::make_unique<Impl>(std::move(factory))){}
AppController::~AppController()=default;
void AppController::set_notify(std::function<void()> f){std::lock_guard<std::mutex> l(impl_->state_mutex);impl_->notification=std::move(f);}
void AppController::refresh_devices(){auto* p=impl_.get();p->enqueue([p]{std::wstring note;auto devices=enumerate_winusb_devices(note);
  DeviceInfo demo;demo.path=L"demo";demo.label=L"演示设备（模拟数据，非硬件）";demo.simulated=true;devices.push_back(demo);
  {std::lock_guard<std::mutex> l(p->state_mutex);p->state.devices=std::move(devices);}if(!note.empty())p->log(note);
},L"查找 USB 设备");}
void AppController::connect(const DeviceInfo& d){auto* p=impl_.get();p->enqueue([p,d]{p->connect(d);},L"连接设备");}
void AppController::disconnect(){auto* p=impl_.get();p->enqueue([p]{p->disconnect();},L"断开设备");}
void AppController::start_capture(){auto* p=impl_.get();p->enqueue([p]{p->start();},L"开始采集");}
void AppController::stop_capture(){auto* p=impl_.get();p->enqueue([p]{p->stop();},L"停止采集");}
void AppController::read_parameters(){auto* p=impl_.get();p->enqueue([p]{p->read_parameters();},L"读取参数");}
void AppController::stage_parameters(const ParameterEdit& e){auto* p=impl_.get();p->enqueue([p,e]{p->stage(e);},L"暂存参数");}
void AppController::save_parameters(){auto* p=impl_.get();p->enqueue([p]{p->save();},L"保存板端参数");}
void AppController::start_recording(const RecordingOptions& options){auto* p=impl_.get();p->enqueue([p,options]{
  auto actual=options;
  {std::lock_guard<std::mutex> l(p->state_mutex);require(p->state.connected&&p->state.streaming,"start capture before recording");
    actual.fps=(p->state.parameters_valid&&(p->state.parameters.flags&usb::kParametersStartupValid))?
      p->state.parameters.startup.trigger_hz:p->capture_fps;}
  p->recorder.start(actual);
},L"开始录制");}
void AppController::stop_recording(){auto* p=impl_.get();p->enqueue([p]{p->recorder.stop();},L"结束录制并保存");}
void AppController::screenshot(const std::filesystem::path& path){auto* p=impl_.get();p->enqueue([p,path]{
  std::shared_ptr<const CaptureGroup> group;{std::lock_guard<std::mutex> l(p->state_mutex);group=p->state.latest_group;}
  require(static_cast<bool>(group),"no complete image group available");const auto saved=save_snapshot(*group,path);p->log(L"截图已保存："+saved.wstring());
},L"保存四目截图");}
ControllerSnapshot AppController::snapshot() const {
  ControllerSnapshot result;{std::lock_guard<std::mutex> l(impl_->state_mutex);result=impl_->state;}
  result.recording=impl_->recorder.status();
  if(!result.connected||steady_ns()-result.time_received_steady_ns>2500000000ULL)result.time_valid=false;
  return result;
}
}
