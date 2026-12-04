#include "transport.hpp"
#include "orbvi_usb/board/device_control_manager.hpp"
#include "orbvi_usb/board/wire_encoder.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <mutex>
#include <thread>

namespace orbvi::app {
namespace board=usb::board;
namespace {
class DemoTransport final:public DeviceTransport {
 public:
  explicit DemoTransport(std::filesystem::path path):path_(std::move(path)){}
  ~DemoTransport() override {close();}
  void open(const DeviceInfo& info,BytesReceived received,TransportFailed failed) override {
    close();
    if(!info.simulated) throw std::invalid_argument("demo must be explicitly selected");
    std::lock_guard<std::mutex> lock(mutex_);
    received_=std::move(received); failed_=std::move(failed);
    manager_=std::make_unique<board::DeviceControlManager>(path_,usb::DeviceParameters{},true);
    streaming_=false; start_id_=0; sequence_=0; imu_sequence_=0;
    make_session(); running_.store(true);
    worker_=std::thread([this]{run();});
  }
  void close() noexcept override {
    running_.store(false);
    if(worker_.joinable()) worker_.join();
    std::lock_guard<std::mutex> lock(mutex_);
    streaming_=false; received_={}; failed_={}; encoder_.reset(); manager_.reset();
  }
  bool send(const std::vector<std::uint8_t>& bytes,std::wstring& error) override {
    try {
      std::lock_guard<std::mutex> lock(mutex_);
      if(!running_.load()||!encoder_) {error=L"演示设备未连接";return false;}
      usb::ControlRequest request; std::string parse_error;
      if(!usb::decode_control_request(bytes.data(),bytes.size(),request,parse_error))
        throw std::runtime_error(parse_error);
      if(request.opcode==usb::ControlOpcode::keepalive) {
        if(streaming_&&request.request_id==start_id_) lease_=steady_ns()+lease_ns_;
        return true;
      }
      usb::ControlResponse reply; reply.opcode=request.opcode;reply.request_id=request.request_id;
      reply.status=usb::ControlStatus::accepted;
      std::vector<std::uint8_t> body;
      switch(request.opcode) {
        case usb::ControlOpcode::start: {
          if(streaming_) {reply.status=usb::ControlStatus::already_in_state;break;}
          if(request.camera_mask!=15 || request.flags!=usb::kControlProductionFlags ||
              !request.maximum_skew_ns || request.lease_timeout_ms<2000 || request.lease_timeout_ms>30000) {
            reply.status=usb::ControlStatus::invalid_request;break;
          }
          std::string e;
          if(!manager_->prepare_startup(path_.parent_path()/L"demo-startup.bin",e))
            throw std::runtime_error(e);
          make_session(); frozen_=manager_->snapshot().startup;
          base_raw_=steady_ns(); base_utc_=unix_ns(); sequence_=0; imu_sequence_=0;
          next_group_=base_raw_; next_imu_=base_raw_; start_id_=request.request_id;
          lease_ns_=static_cast<std::uint64_t>(request.lease_timeout_ms)*1000000;
          lease_=steady_ns()+lease_ns_; streaming_=true;
          break;
        }
        case usb::ControlOpcode::stop: streaming_=false;start_id_=0;break;
        case usb::ControlOpcode::status: break;
        case usb::ControlOpcode::get_time_status: {
          usb::TimeStatus t;
          t.flags=usb::kTimeStatusEnabled|usb::kTimeStatusPpsSeen|usb::kTimeStatusPpsFresh|
              usb::kTimeStatusRmcFresh|usb::kTimeStatusNtpLocked|usb::kTimeStatusNtpQueryValid|usb::kTimeStatusSimulated;
          t.board_realtime_ns=unix_ns();t.sampled_monotonic_ns=steady_ns();
          t.pps_sequence=t.sampled_monotonic_ns/1000000000;t.pps_realtime_ns=t.board_realtime_ns;
          t.rmc_utc_ns=t.board_realtime_ns;t.pps_age_ms=0;t.rmc_age_ms=0;
          body=usb::encode_time_status(t);break;
        }
        default: {
          const auto result=manager_->handle(request);
          reply.status=result.status;body=result.body;break;
        }
      }
      reply.state=streaming_?usb::ControlState::streaming:usb::ControlState::idle;
      reply.producer_pid=streaming_?1:0;
      std::vector<std::uint8_t> payload;
      if(static_cast<unsigned>(request.opcode)>=5) payload=usb::encode_device_reply(reply,body);
      else {auto p=usb::encode_control_response_payload(reply);payload.assign(p.begin(),p.end());}
      emit(encoder_->command(payload,steady_ns())); error.clear();return true;
    } catch(const std::exception& e) {error=utf8_to_wide(e.what());return false;}
  }
 private:
  static std::uint64_t unix_ns() {
    return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count());
  }
  void make_session() {
    board::SessionMetadata metadata;
    metadata.capabilities=board::kCapabilityImage|board::kCapabilityImu|board::kCapabilityFourCameraFsync|
                          board::kCapabilityPeriodicSession|board::kCapabilityTimeMetadata;
    metadata.generation=++generation_;metadata.boot_id[0]=0x44;metadata.boot_id[1]=0x45;
    metadata.producer_start_monotonic_ns=steady_ns();metadata.group_tolerance_ns=1000000;
    metadata.camera_mask=15;metadata.image_payload_version=2;metadata.imu_payload_version=3;
    std::array<std::uint8_t,16> id{};
    const auto value=steady_ns();for(unsigned i=0;i<8;++i)id[i]=static_cast<std::uint8_t>(value>>(i*8));
    id[8]=0x44;id[9]=0x45;id[10]=0x4d;id[11]=0x4f;
    encoder_=std::make_unique<board::WireEncoder>(id,metadata);
    const std::uint8_t flush=0;if(received_)received_(&flush,1);
    emit(encoder_->initial_session());
    next_session_=steady_ns()+1000000000;
  }
  void emit(const std::vector<std::uint8_t>& bytes) {
    for(std::size_t offset=0;offset<bytes.size();offset+=65536) {
      const auto size=std::min<std::size_t>(65536,bytes.size()-offset);
      if(received_)received_(bytes.data()+offset,size);
    }
  }
  usb::TimeSyncMetadata time(std::uint64_t raw) {
    usb::TimeSyncMetadata t;
    t.state=usb::TimeSyncState::pps_locked_simulated;t.clock_domain=usb::TimestampClockDomain::board_monotonic_raw;
    t.source=usb::TimeSource::mcu;t.flags=usb::kTimeSensorMappingValid;
    t.raw_timestamp_ns=raw;t.synchronized_timestamp_ns=base_utc_+(raw-base_raw_);
    t.sync_generation=generation_;t.session_id=encoder_->session_id();return t;
  }
  void frames(std::uint64_t raw) {
    const auto size=usb::kImageResolutions[frozen_.resolution_profile];
    for(unsigned camera=0;camera<4;++camera) {
      board::OwnedRawFrame f;
      f.camera_id=camera;f.frame_id=sequence_;f.width=size.width;f.height=size.height;f.stride=size.width;
      f.pixel_format=board::RawPixelFormat::nv12;f.orientation=board::OwnedRawFrame::Orientation::rotate_90_cw;
      f.sensor_timestamp_ns=raw+camera*100;f.system_timestamp_ns=base_utc_+(raw-base_raw_)+camera*100;
      f.time_sync=time(f.sensor_timestamp_ns);f.time_sync.flags|=usb::kTimeCameraCommonTriggerValid;
      const auto y=static_cast<std::size_t>(f.width)*f.height;f.pixels.resize(y*3/2);
      for(unsigned row=0;row<f.height;++row) for(unsigned x=0;x<f.width;++x)
        f.pixels[static_cast<std::size_t>(row)*f.width+x]=static_cast<std::uint8_t>(40+((x/48+row/48+sequence_/2)%4)*40);
      constexpr std::array<std::array<std::uint8_t,2>,4> colors{{{{90,210}},{{70,70}},{{210,110}},{{128,128}}}};
      for(std::size_t i=y;i<f.pixels.size();i+=2) {f.pixels[i]=colors[camera][0];f.pixels[i+1]=colors[camera][1];}
      emit(encoder_->image(f,sequence_));
    }
    ++sequence_;
  }
  void imu(std::uint64_t raw) {
    board::ImuSample s;s.sample_sequence=++imu_sequence_;
    const auto phase=static_cast<double>(imu_sequence_)*0.007;
    s.accel_mps2={static_cast<float>(std::sin(phase)*0.3),0.02F,9.80665F};
    s.gyro_radps={0.01F,static_cast<float>(std::cos(phase)*0.02),0.003F};
    s.temperature_c=31.5F;s.accel_timestamp_ns=static_cast<std::int64_t>(raw);
    s.gyro_timestamp_ns=static_cast<std::int64_t>(raw+1000);s.time_sync=time(raw);
    s.time_sync.clock_domain=usb::TimestampClockDomain::board_monotonic;
    emit(encoder_->imu(s));
  }
  void run() {
    try {
      while(running_.load()) {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          const auto now=steady_ns();
          if(streaming_&&now>lease_) streaming_=false;
          if(streaming_) {
            if(now>=next_group_) {frames(next_group_);next_group_+=1000000000ULL/frozen_.trigger_hz;}
            for(unsigned burst=0;burst<256&&next_imu_<=now;++burst) {
              imu(next_imu_);next_imu_+=1000000000ULL/frozen_.imu_hz;
            }
          }
          if(now>=next_session_) {emit(encoder_->periodic_session());next_session_=now+1000000000;}
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
    } catch(const std::exception& e) {running_.store(false);if(failed_)failed_(utf8_to_wide(e.what()));}
  }
  std::filesystem::path path_;
  std::mutex mutex_;std::thread worker_;std::atomic<bool> running_{false};
  BytesReceived received_;TransportFailed failed_;
  std::unique_ptr<board::DeviceControlManager> manager_;
  std::unique_ptr<board::WireEncoder> encoder_;
  usb::DeviceParameters frozen_;
  bool streaming_=false;
  std::uint64_t start_id_=0,lease_=0,lease_ns_=0,generation_=0,next_group_=0,next_imu_=0,next_session_=0;
  std::uint64_t base_raw_=0,base_utc_=0,imu_sequence_=0;
  std::uint32_t sequence_=0;
};
}
std::unique_ptr<DeviceTransport> make_demo_transport(const std::filesystem::path& path) {
  return std::make_unique<DemoTransport>(path);
}
}
