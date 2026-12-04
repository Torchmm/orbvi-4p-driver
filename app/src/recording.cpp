#include "recording.hpp"
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mfapi.h>
#include <mferror.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <wincodec.h>
#include <wrl/client.h>
#include <algorithm>
#include <array>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <fstream>
#include <future>
#include <iomanip>
#include <limits>
#include <locale>
#include <mutex>
#include <sstream>
#include <thread>

namespace orbvi::app {
namespace {
using Microsoft::WRL::ComPtr;
namespace fs = std::filesystem;
constexpr std::size_t kGroupCapacity = 8, kImuCapacity = 8192;
constexpr std::size_t kGroupByteCapacity = 96U * 1024U * 1024U;
void checked(HRESULT result, const char* operation) {
  if (SUCCEEDED(result)) return;
  std::ostringstream out;
  out << operation << " failed (HRESULT 0x" << std::hex << std::uppercase
      << static_cast<unsigned long>(result) << ")";
  if (result == MF_E_TOPO_CODEC_NOT_FOUND || result == REGDB_E_CLASSNOTREG ||
      result == MF_E_INVALIDMEDIATYPE)
    out << "; Windows Media Foundation H.264/MP4 support is required for this geometry";
  throw std::runtime_error(out.str());
}
struct ComApartment {
  HRESULT result = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
  ComApartment() { if (result != RPC_E_CHANGED_MODE) checked(result, "CoInitializeEx"); }
  ~ComApartment() { if (SUCCEEDED(result)) CoUninitialize(); }
};
struct MediaRuntime {
  ComApartment com;
  bool started = false;
  explicit MediaRuntime(bool video) {
    if (video) { checked(MFStartup(MF_VERSION), "MFStartup"); started = true; }
  }
  ~MediaRuntime() { if (started) MFShutdown(); }
};
std::string json(const std::string& value) {
  std::ostringstream out; out << '"';
  for (unsigned char c : value) {
    if (c == '"' || c == '\\') out << '\\' << c;
    else if (c < 32) out << "\\u" << std::hex << std::setw(4) << std::setfill('0') << unsigned(c) << std::dec;
    else out << c;
  }
  out << '"'; return out.str();
}
void open_file(std::ofstream& out, const fs::path& path) {
  out.exceptions(std::ios::badbit | std::ios::failbit);
  out.imbue(std::locale::classic()); out.open(path, std::ios::binary | std::ios::trunc);
  out << std::setprecision(std::numeric_limits<float>::max_digits10);
}
std::string part_prefix(std::uint32_t index) {
  std::ostringstream out; out << "part_" << std::setw(4) << std::setfill('0') << index; return out.str();
}
void validate_group(const CaptureGroup& group) {
  if (!group.images.complete() || group.images.camera_mask != usb::kAllCameraMask)
    throw std::invalid_argument("Recording/snapshot requires one complete four-camera image group");
  for (const auto& frame : group.images.frames) {
    const auto& d = frame.descriptor;
    if (!d.width || !d.height || (d.width & 1U) || (d.height & 1U) ||
        d.width > 4096 || d.height > 4096 || d.pixel_format != usb::PixelFormat::nv12 ||
        d.stride < d.width || (d.stride & 1U) ||
        std::uint64_t(d.stride) * d.height * 3 / 2 != d.data_size)
      throw std::invalid_argument("Invalid NV12 recording geometry/stride/size (even dimensions up to 4096 required)");
    if (d.payload_version == 2 &&
        (d.time_sync.session_id != frame.message.header.session_id.bytes ||
         d.time_sync.raw_timestamp_ns != frame.message.header.timestamp_ns))
      throw std::invalid_argument("Frame source timestamp/session metadata disagrees with its wire header");
  }
  std::uint32_t bad_camera = 4;
  if (!usb::validate_image_group_data_crc(group.images, bad_camera))
    throw std::invalid_argument("Image pixel CRC failed for camera " + std::to_string(bad_camera));
}
void time_csv(std::ostream& out, const usb::TimeSyncMetadata& t) {
  out << t.synchronized_timestamp_ns << ',' << t.flags << ',' << unsigned(t.state) << ','
      << unsigned(t.clock_domain) << ',' << unsigned(t.source) << ',' << t.sync_generation << ','
      << t.sync_age_ms << ',' << t.estimated_error_ns;
}
void time_json(std::ostream& out, const usb::TimeSyncMetadata& t) {
  out << "\"mapped_timestamp_ns\": " << t.synchronized_timestamp_ns << ", \"sync_flags\": " << t.flags
      << ", \"sync_state\": " << unsigned(t.state) << ", \"clock_domain\": " << unsigned(t.clock_domain)
      << ", \"time_source\": " << unsigned(t.source) << ", \"sync_generation\": " << t.sync_generation
      << ", \"sync_age_ms\": " << t.sync_age_ms << ", \"estimated_error_ns\": " << t.estimated_error_ns;
}
void source_json(std::ostream& out, const usb::SessionInfo& s) {
  usb::SessionId boot; boot.bytes = s.boot_id;
  out << "\"producer_generation\": " << s.producer_generation << ", \"boot_id\": " << json(session_hex(boot))
      << ", \"producer_start_monotonic_ns\": " << s.producer_start_monotonic_ns
      << ", \"group_tolerance_ns\": " << s.group_tolerance_ns << ", \"camera_mask\": " << s.camera_mask
      << ", \"capabilities\": " << s.capabilities << ", \"image_payload_version\": " << s.image_payload_version
      << ", \"imu_payload_version\": " << s.imu_payload_version;
}

class VideoSink {
  ComPtr<IMFSinkWriter> writer_;
  DWORD stream_ = 0;
 public:
  ~VideoSink() { if (writer_) writer_->Finalize(); }
  void open(const fs::path& path, UINT32 width, UINT32 height, const RecordingOptions& options) {
    ComPtr<IMFAttributes> attributes;
    checked(MFCreateAttributes(&attributes, 2), "MFCreateAttributes");
    // Encoding may block this worker; the receiver only performs bounded enqueues.
    // Software transforms avoid adapter/device specific dimension restrictions.
    checked(attributes->SetUINT32(MF_READWRITE_ENABLE_HARDWARE_TRANSFORMS, FALSE), "Software encoder selection");
    checked(MFCreateSinkWriterFromURL(path.c_str(), nullptr, attributes.Get(), &writer_), "Create MP4 sink writer");
    ComPtr<IMFMediaType> output, input;
    checked(MFCreateMediaType(&output), "Create H.264 type");
    checked(output->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video), "H.264 major type");
    checked(output->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_H264), "H.264 subtype");
    checked(output->SetUINT32(MF_MT_AVG_BITRATE, options.bitrate_mbps * 1000000U), "H.264 bitrate");
    checked(output->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive), "H.264 progressive mode");
    checked(MFSetAttributeSize(output.Get(), MF_MT_FRAME_SIZE, width, height), "H.264 dimensions");
    checked(MFSetAttributeRatio(output.Get(), MF_MT_FRAME_RATE, options.fps, 1), "H.264 nominal frame rate");
    checked(MFSetAttributeRatio(output.Get(), MF_MT_PIXEL_ASPECT_RATIO, 1, 1), "H.264 pixel aspect");
    checked(writer_->AddStream(output.Get(), &stream_), "Add H.264 stream");
    checked(MFCreateMediaType(&input), "Create NV12 input type");
    checked(input->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video), "NV12 major type");
    checked(input->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_NV12), "NV12 subtype");
    checked(input->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive), "NV12 progressive mode");
    checked(input->SetUINT32(MF_MT_DEFAULT_STRIDE, width), "NV12 stride");
    checked(MFSetAttributeSize(input.Get(), MF_MT_FRAME_SIZE, width, height), "NV12 dimensions");
    checked(MFSetAttributeRatio(input.Get(), MF_MT_FRAME_RATE, options.fps, 1), "NV12 nominal frame rate");
    checked(MFSetAttributeRatio(input.Get(), MF_MT_PIXEL_ASPECT_RATIO, 1, 1), "NV12 pixel aspect");
    checked(writer_->SetInputMediaType(stream_, input.Get(), nullptr), "Configure H.264 encoder NV12 input");
    checked(writer_->BeginWriting(), "Begin MP4 writing");
  }
  void write(const usb::ImageFrame& frame, LONGLONG pts, LONGLONG duration) {
    const auto pixels = compact_nv12(frame);
    ComPtr<IMFMediaBuffer> buffer;
    checked(MFCreateMemoryBuffer(static_cast<DWORD>(pixels.size()), &buffer), "Allocate encoder input");
    BYTE* data = nullptr; checked(buffer->Lock(&data, nullptr, nullptr), "Lock encoder buffer");
    std::memcpy(data, pixels.data(), pixels.size()); checked(buffer->Unlock(), "Unlock encoder buffer");
    checked(buffer->SetCurrentLength(static_cast<DWORD>(pixels.size())), "Set encoder buffer size");
    ComPtr<IMFSample> sample; checked(MFCreateSample(&sample), "Create video sample");
    checked(sample->AddBuffer(buffer.Get()), "Set video sample buffer");
    checked(sample->SetSampleTime(pts), "Set source capture PTS");
    checked(sample->SetSampleDuration(duration), "Set nominal sample duration");
    checked(writer_->WriteSample(stream_, sample.Get()), "Encode video sample");
  }
  HRESULT finalize() noexcept {
    if (!writer_) return S_OK;
    const HRESULT result = writer_->Finalize(); writer_.Reset(); return result;
  }
};
struct Part {
  std::uint32_t index = 0;
  usb::SessionId id;
  usb::SessionInfo source;
  std::uint64_t generation = 0, origin = 0, groups = 0;
  bool simulated = false;
  std::string reason;
  std::array<UINT32, 4> width{}, height{};
  std::array<std::uint64_t, 4> last_raw{}, frames{};
  std::array<usb::TimestampClockDomain, 4> domains{};
};
std::string split_reason(const CaptureGroup& group, const Part& part) {
  if (group.images.session_id != part.id || group.images.session_generation != part.generation ||
      group.session != part.source || group.simulated != part.simulated) return "source_session_changed";
  for (std::size_t c = 0; c < 4; ++c) {
    const auto& f = group.images.frames[c];
    if (f.descriptor.width != part.width[c] || f.descriptor.height != part.height[c]) return "geometry_changed";
    if (f.descriptor.time_sync.clock_domain != part.domains[c]) return "clock_domain_changed";
    if (f.message.header.timestamp_ns < part.last_raw[c]) return "raw_timestamp_regressed";
  }
  return {};
}
}

struct Recorder::Impl {
  mutable std::mutex mutex;
  std::mutex lifecycle;
  std::condition_variable available;
  std::thread worker;
  RecordingOptions options;
  RecordingStatus state;
  std::deque<std::shared_ptr<const CaptureGroup>> groups;
  std::deque<CaptureImu> imus;
  std::size_t group_bytes = 0;
  bool finish = false;

  RecordingStatus status() const { std::lock_guard<std::mutex> lock(mutex); return state; }
  void error(const std::exception& failure) {
    std::lock_guard<std::mutex> lock(mutex);
    if (state.error.empty()) state.error = utf8_to_wide(failure.what());
  }
  void manifest(const std::vector<Part>& parts, bool real, bool simulated) {
    const auto s = status(); std::ofstream out; open_file(out, options.directory / "manifest.json");
    out << "{\n  \"format\": \"orbvi-native-recording-v1\",\n  \"simulated\": " << (simulated ? "true" : "false")
        << ",\n  \"contains_simulated_data\": " << (simulated ? "true" : "false")
        << ",\n  \"contains_device_data\": " << (real ? "true" : "false")
        << ",\n  \"video\": " << (options.video ? "true" : "false") << ",\n  \"imu\": " << (options.imu ? "true" : "false")
        << ",\n  \"fps\": " << options.fps << ",\n  \"bitrate_mbps_per_camera\": " << options.bitrate_mbps
        << ",\n  \"group_queue_capacity\": " << kGroupCapacity << ",\n  \"group_queue_bytes\": " << kGroupByteCapacity
        << ",\n  \"imu_queue_capacity\": " << kImuCapacity
        << ",\n  \"video_timebase\": \"100 ns; (source header capture ns - part origin ns) / 100; no UTC correction\""
        << ",\n  \"sample_duration\": \"nominal 1/fps; capture PTS gaps retained\""
        << ",\n  \"groups_written\": " << s.groups_written << ",\n  \"imu_written\": " << s.imu_written
        << ",\n  \"groups_dropped\": " << s.groups_dropped << ",\n  \"imu_dropped\": " << s.imu_dropped
        << ",\n  \"active\": " << (s.active ? "true" : "false") << ",\n  \"error\": " << json(wide_to_utf8(s.error))
        << ",\n  \"parts\": [";
    for (std::size_t i = 0; i < parts.size(); ++i) {
      const auto& p = parts[i]; if (i) out << ',';
      out << "\n    {\"part\": " << p.index << ", \"reason\": " << json(p.reason)
          << ", \"session_id\": " << json(session_hex(p.id)) << ", \"session_generation\": " << p.generation
          << ", \"simulated\": " << (p.simulated ? "true" : "false") << ", \"origin_raw_ns\": " << p.origin
          << ", \"groups_written\": " << p.groups << ", "; source_json(out, p.source); out << ", \"cameras\": [";
      for (std::size_t c = 0; c < 4; ++c) {
        if (c) out << ',';
        out << "{\"camera_id\": " << c << ", \"file\": " << json(part_prefix(p.index) + "_cam" + std::to_string(c) + ".mp4")
            << ", \"width\": " << p.width[c] << ", \"height\": " << p.height[c] << ", \"frames_written\": " << p.frames[c] << '}';
      }
      out << "]}";
    }
    out << "\n  ]\n}\n"; out.close();
  }

  void run(std::promise<void> ready) noexcept {
    bool announced = false, output_owned = false, in_group = false, in_imu = false, saw_real = false, saw_simulated = false;
    std::vector<Part> parts;
    try {
      MediaRuntime runtime(options.video);
      std::array<VideoSink, 4> sinks;
      std::ofstream frame_csv, imu_csv;
      auto finalize = [&] {
        HRESULT first = S_OK;
        for (auto& sink : sinks) { const auto result = sink.finalize(); if (FAILED(result) && SUCCEEDED(first)) first = result; }
        checked(first, "Finalize MP4");
      };
      try {
        if (fs::exists(options.directory) && (!fs::is_directory(options.directory) || !fs::is_empty(options.directory)))
          throw std::invalid_argument("Recording output directory must be new or empty");
        fs::create_directories(options.directory);
        output_owned = true;
        if (options.video) {
          // Detect missing Windows Media Feature Pack/encoder at start rather than after an entire capture.
          MFT_REGISTER_TYPE_INFO type{MFMediaType_Video, MFVideoFormat_H264};
          IMFActivate** encoders = nullptr; UINT32 count = 0;
          const auto result = MFTEnumEx(MFT_CATEGORY_VIDEO_ENCODER, MFT_ENUM_FLAG_SYNCMFT | MFT_ENUM_FLAG_SORTANDFILTER,
                                       nullptr, &type, &encoders, &count);
          for (UINT32 i = 0; i < count; ++i) encoders[i]->Release(); CoTaskMemFree(encoders);
          checked(result, "Enumerate Windows H.264 encoders");
          if (!count) throw std::runtime_error("Windows Media Foundation H.264 encoder unavailable; install Windows Media Feature Pack");
          open_file(frame_csv, options.directory / "frames.csv");
          frame_csv << "part,camera_id,session_id,session_generation,producer_generation,group_id,frame_id,wire_sequence,raw_timestamp_ns,descriptor_system_timestamp_ns,pts_100ns,mapped_timestamp_ns,sync_flags,sync_state,clock_domain,time_source,sync_generation,sync_age_ms,estimated_error_ns,width,height,stride,orientation,exposure_us,exposure_valid,simulated,received_steady_ns\n";
        }
        if (options.imu) {
          open_file(imu_csv, options.directory / "imu.csv");
          imu_csv << "session_id,sample_sequence,header_raw_timestamp_ns,accel_timestamp_ns,gyro_timestamp_ns,fsync_timestamp_ns,sensor_timestamp_ticks,fsync_sequence,fsync_generation,fsync_delta_ticks,fsync_event,status,crc_valid,ax_mps2,ay_mps2,az_mps2,gx_radps,gy_radps,gz_radps,temperature_c,mapped_timestamp_ns,sync_flags,sync_state,clock_domain,time_source,sync_generation,sync_age_ms,estimated_error_ns,simulated,payload_version,metadata_raw_timestamp_ns,metadata_session_id\n";
        }
        manifest(parts, saw_real, saw_simulated);
        ready.set_value(); announced = true;
        for (;;) {
          std::shared_ptr<const CaptureGroup> group;
          std::optional<CaptureImu> imu;
          {
            std::unique_lock<std::mutex> lock(mutex);
            available.wait(lock, [&] { return finish || !groups.empty() || !imus.empty(); });
            if (groups.empty() && imus.empty() && finish) break;
            if (!groups.empty()) { group = std::move(groups.front()); groups.pop_front(); group_bytes -= group->images.wire_bytes; in_group = true; }
            if (!imus.empty()) { imu = std::move(imus.front()); imus.pop_front(); in_imu = true; }
          }
          if (group) {
            validate_group(*group);
            saw_simulated |= group->simulated; saw_real |= !group->simulated;
            std::string reason = parts.empty() ? "recording_started" : split_reason(*group, parts.back());
            if (!reason.empty()) {
              finalize(); Part p; p.index = static_cast<std::uint32_t>(parts.size() + 1);
              p.id = group->images.session_id; p.generation = group->images.session_generation;
              p.source = group->session; p.simulated = group->simulated; p.reason = reason;
              p.origin = std::numeric_limits<std::uint64_t>::max();
              for (std::size_t c = 0; c < 4; ++c) {
                const auto& f = group->images.frames[c]; p.width[c] = f.descriptor.width; p.height[c] = f.descriptor.height;
                p.domains[c] = f.descriptor.time_sync.clock_domain; p.origin = std::min(p.origin, f.message.header.timestamp_ns);
              }
              parts.push_back(p);
              { std::lock_guard<std::mutex> lock(mutex); state.parts = p.index; }
              for (std::size_t c = 0; c < 4; ++c)
                sinks[c].open(options.directory / (part_prefix(p.index) + "_cam" + std::to_string(c) + ".mp4"), p.width[c], p.height[c], options);
            }
            auto& part = parts.back();
            for (std::size_t c = 0; c < 4; ++c) {
              const auto& f = group->images.frames[c]; const auto& d = f.descriptor;
              const auto pts = static_cast<LONGLONG>((f.message.header.timestamp_ns - part.origin) / 100);
              sinks[c].write(f, pts, 10000000LL / options.fps); ++part.frames[c];
              part.last_raw[c] = f.message.header.timestamp_ns;
              frame_csv << part.index << ',' << c << ',' << session_hex(part.id) << ',' << part.generation << ',' << part.source.producer_generation
                        << ',' << group->images.group_id << ',' << d.frame_id << ',' << f.message.header.sequence
                        << ',' << f.message.header.timestamp_ns << ',' << d.system_timestamp_ns << ',' << pts << ',';
              time_csv(frame_csv, d.time_sync);
              frame_csv << ',' << d.width << ',' << d.height << ',' << d.stride << ',' << unsigned(d.orientation)
                        << ',' << d.exposure_duration_us << ',' << d.exposure_duration_valid << ',' << group->simulated
                        << ',' << group->received_steady_ns << '\n';
            }
            ++part.groups;
            { std::lock_guard<std::mutex> lock(mutex); ++state.groups_written; }
            in_group = false;
          }
          if (imu) {
            const auto& i = *imu; const auto& s = i.sample;
            saw_simulated |= i.simulated; saw_real |= !i.simulated;
            imu_csv << session_hex(i.session) << ',' << s.sample_sequence << ',' << i.header_timestamp_ns
                    << ',' << s.accel_timestamp_ns << ',' << s.gyro_timestamp_ns << ',' << s.fsync_timestamp_ns
                    << ',' << s.sensor_timestamp_ticks << ',' << s.fsync_sequence << ',' << s.fsync_generation
                    << ',' << s.fsync_delta_ticks << ',' << unsigned(s.fsync_event) << ',' << s.status << ',' << s.crc_valid;
            for (float value : s.accel_mps2) imu_csv << ',' << value;
            for (float value : s.gyro_radps) imu_csv << ',' << value;
            usb::SessionId metadata_id; metadata_id.bytes = s.time_sync.session_id;
            imu_csv << ',' << s.temperature_c << ','; time_csv(imu_csv, s.time_sync);
            imu_csv << ',' << i.simulated << ',' << s.payload_version << ',' << s.time_sync.raw_timestamp_ns << ',' << session_hex(metadata_id) << '\n';
            { std::lock_guard<std::mutex> lock(mutex); ++state.imu_written; }
            in_imu = false;
          }
        }
      } catch (const std::exception& failure) {
        error(failure);
        if (!announced) { ready.set_exception(std::current_exception()); announced = true; }
      }
      try { finalize(); } catch (const std::exception& failure) { error(failure); }
      try { if (frame_csv.is_open()) frame_csv.close(); if (imu_csv.is_open()) imu_csv.close(); }
      catch (const std::exception& failure) { error(failure); }
      {
        std::lock_guard<std::mutex> lock(mutex);
        state.groups_dropped += groups.size() + (in_group ? 1 : 0);
        state.imu_dropped += imus.size() + (in_imu ? 1 : 0);
        groups.clear(); imus.clear(); group_bytes = 0; finish = true; state.active = false; state.stopping = false;
      }
      // Do not overwrite an unrelated output file after setup rejected a nonempty directory.
      if (output_owned)
        try { manifest(parts, saw_real, saw_simulated); } catch (const std::exception& failure) { error(failure); }
    } catch (const std::exception& failure) {
      error(failure);
      if (!announced) { try { ready.set_exception(std::current_exception()); } catch (...) {} }
      std::lock_guard<std::mutex> lock(mutex); state.active = false; state.stopping = false; finish = true;
    }
  }
  void stop_locked() {
    { std::lock_guard<std::mutex> lock(mutex); finish = true; if (state.active) state.stopping = true; }
    available.notify_one(); if (worker.joinable()) worker.join();
  }
};

Recorder::Recorder() : impl_(std::make_unique<Impl>()) {}
Recorder::~Recorder() { stop(); }
void Recorder::start(const RecordingOptions& options) {
  std::lock_guard<std::mutex> lifecycle(impl_->lifecycle);
  if ((!options.video && !options.imu) || options.directory.empty() ||
      (options.video && (!options.fps || options.fps > 240 || !options.bitrate_mbps || options.bitrate_mbps > 1000)))
    throw std::invalid_argument("Choose a recording directory, video and/or IMU, fps 1..240 and bitrate 1..1000 Mbps");
  { std::lock_guard<std::mutex> lock(impl_->mutex); if (impl_->state.active) throw std::logic_error("Recording is already active"); }
  impl_->stop_locked();
  {
    std::lock_guard<std::mutex> lock(impl_->mutex); impl_->options = options; impl_->state = {};
    impl_->state.directory = options.directory; impl_->state.active = true; impl_->finish = false;
  }
  std::promise<void> ready; auto future = ready.get_future();
  try {
    impl_->worker = std::thread([p = impl_.get(), ready = std::move(ready)]() mutable { p->run(std::move(ready)); });
    future.get();
  } catch (...) {
    impl_->stop_locked();
    std::lock_guard<std::mutex> lock(impl_->mutex); impl_->state.active = false; impl_->state.stopping = false;
    throw;
  }
}
void Recorder::enqueue_group(std::shared_ptr<const CaptureGroup> group) {
  if (!group) return;
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!impl_->state.active || impl_->finish || !impl_->options.video) return;
  if (impl_->groups.size() >= kGroupCapacity || group->images.wire_bytes > kGroupByteCapacity - impl_->group_bytes) {
    ++impl_->state.groups_dropped; return;
  }
  impl_->group_bytes += group->images.wire_bytes; impl_->groups.push_back(std::move(group)); impl_->available.notify_one();
}
void Recorder::enqueue_imu(const CaptureImu& imu) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!impl_->state.active || impl_->finish || !impl_->options.imu) return;
  if (impl_->imus.size() >= kImuCapacity) { ++impl_->state.imu_dropped; return; }
  impl_->imus.push_back(imu); impl_->available.notify_one();
}
void Recorder::stop() { std::lock_guard<std::mutex> lifecycle(impl_->lifecycle); impl_->stop_locked(); }
RecordingStatus Recorder::status() const { return impl_->status(); }

void save_bgra_png(const BgraImage& image, const fs::path& path) {
  if (!image.width || !image.height || std::uint64_t(image.width) * image.height * 4 != image.pixels.size() ||
      image.pixels.size() > std::numeric_limits<UINT>::max() || image.width > std::numeric_limits<UINT>::max() / 4)
    throw std::invalid_argument("Invalid BGRA image dimensions/buffer");
  ComApartment apartment;
  ComPtr<IWICImagingFactory> factory;
  checked(CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&factory)), "Create WIC factory");
  ComPtr<IWICStream> stream; checked(factory->CreateStream(&stream), "Create PNG stream");
  checked(stream->InitializeFromFilename(path.c_str(), GENERIC_WRITE), "Open PNG output");
  ComPtr<IWICBitmapEncoder> encoder;
  checked(factory->CreateEncoder(GUID_ContainerFormatPng, nullptr, &encoder), "Create PNG encoder");
  checked(encoder->Initialize(stream.Get(), WICBitmapEncoderNoCache), "Initialize PNG encoder");
  ComPtr<IWICBitmapFrameEncode> frame; checked(encoder->CreateNewFrame(&frame, nullptr), "Create PNG frame");
  checked(frame->Initialize(nullptr), "Initialize PNG frame");
  checked(frame->SetSize(image.width, image.height), "Set PNG dimensions");
  auto format = GUID_WICPixelFormat32bppBGRA; checked(frame->SetPixelFormat(&format), "Set PNG BGRA format");
  if (format != GUID_WICPixelFormat32bppBGRA) throw std::runtime_error("Windows PNG encoder does not support BGRA pixels");
  checked(frame->WritePixels(image.height, image.width * 4, static_cast<UINT>(image.pixels.size()), const_cast<BYTE*>(image.pixels.data())), "Write PNG pixels");
  checked(frame->Commit(), "Commit PNG frame"); checked(encoder->Commit(), "Commit PNG file");
}
fs::path save_snapshot(const CaptureGroup& group, const fs::path& parent) {
  validate_group(group); fs::create_directories(parent);
  GUID id{}; checked(CoCreateGuid(&id), "Create unique snapshot ID"); wchar_t token[40]{};
  if (!StringFromGUID2(id, token, 40)) throw std::runtime_error("Cannot format snapshot ID");
  const fs::path directory = parent / (L"snapshot_" + std::wstring(token));
  if (!fs::create_directory(directory)) throw std::runtime_error("Cannot create unique snapshot directory");
  try {
    for (std::size_t c = 0; c < 4; ++c)
      save_bgra_png(nv12_to_bgra(group.images.frames[c]), directory / ("cam" + std::to_string(c) + ".png"));
    std::ofstream out; open_file(out, directory / "metadata.json");
    out << "{\n  \"format\": \"orbvi-four-camera-snapshot-v1\",\n  \"simulated\": " << (group.simulated ? "true" : "false")
        << ",\n  \"session_id\": " << json(session_hex(group.images.session_id))
        << ",\n  \"session_generation\": " << group.images.session_generation << ",\n  \"group_id\": " << group.images.group_id
        << ",\n  \"received_steady_ns\": " << group.received_steady_ns << ",\n  ";
    source_json(out, group.session); out << ",\n  \"frames\": [";
    for (std::size_t c = 0; c < 4; ++c) {
      if (c) out << ','; const auto& f = group.images.frames[c]; const auto& d = f.descriptor;
      out << "\n    {\"camera_id\": " << c << ", \"file\": " << json("cam" + std::to_string(c) + ".png")
          << ", \"frame_id\": " << d.frame_id << ", \"wire_sequence\": " << f.message.header.sequence
          << ", \"raw_timestamp_ns\": " << f.message.header.timestamp_ns << ", \"descriptor_system_timestamp_ns\": " << d.system_timestamp_ns
          << ", \"width\": " << d.width << ", \"height\": " << d.height << ", \"stride\": " << d.stride
          << ", \"orientation\": " << unsigned(d.orientation) << ", \"exposure_us\": " << d.exposure_duration_us
          << ", \"exposure_valid\": " << (d.exposure_duration_valid ? "true" : "false") << ", ";
      time_json(out, d.time_sync); out << '}';
    }
    out << "\n  ]\n}\n"; out.close();
  } catch (...) {
    // Leave a diagnostic artifact without claiming that a partial set is complete.
    std::ofstream incomplete(directory / "INCOMPLETE.txt"); incomplete << "Snapshot failed; this directory is incomplete.\n";
    throw;
  }
  return directory;
}
}
