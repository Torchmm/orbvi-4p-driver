#include "recording.hpp"
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <wincodec.h>
#include <wrl/client.h>
#include <algorithm>
#include <fstream>
#include <iostream>
#include <iterator>
#include <map>
#include <sstream>
#include <stdexcept>
#include <thread>

using namespace orbvi::app;
using Microsoft::WRL::ComPtr;
namespace fs = std::filesystem;
namespace {
constexpr DWORD kVideoStream = static_cast<DWORD>(MF_SOURCE_READER_FIRST_VIDEO_STREAM);
void check(bool value, const char* expression, int line) {
  if (!value) throw std::runtime_error(std::string(expression) + " at line " + std::to_string(line));
}
#define CHECK(x) check(bool(x), #x, __LINE__)
void hr(HRESULT value) { CHECK(SUCCEEDED(value)); }
std::string read(const fs::path& path) {
  std::ifstream file(path, std::ios::binary); CHECK(file.good());
  return {std::istreambuf_iterator<char>(file), {}};
}
std::vector<fs::path> files(const fs::path& directory, const char* extension) {
  std::vector<fs::path> out;
  for (const auto& e : fs::directory_iterator(directory))
    if (e.path().extension() == extension) out.push_back(e.path());
  std::sort(out.begin(), out.end()); return out;
}
std::shared_ptr<CaptureGroup> group(std::uint32_t id, std::uint64_t timestamp,
                                  std::uint32_t width = 640, std::uint32_t height = 544,
                                  std::uint8_t session = 1) {
  auto out = std::make_shared<CaptureGroup>();
  out->simulated = true;
  out->images.group_id = id; out->images.session_id.bytes[0] = session;
  out->images.session_generation = session;
  out->session.producer_generation = session; out->session.camera_mask = 15;
  out->session.image_payload_version = 2;
  for (std::uint32_t camera = 0; camera < 4; ++camera) {
    auto& f = out->images.frames[camera]; auto& d = f.descriptor;
    d.payload_version = 2; d.camera_id = camera; d.frame_id = id * 4 + camera;
    d.sync_group_id = id; d.width = width; d.height = height;
    d.stride = width + 16; d.pixel_format = usb::PixelFormat::nv12;
    d.data_size = d.stride * height * 3 / 2; d.system_timestamp_ns = timestamp;
    d.flags = usb::kImageRequiredFlags;
    d.time_sync.raw_timestamp_ns = timestamp;
    d.time_sync.synchronized_timestamp_ns = 1700000000000000000ULL + id;
    d.time_sync.session_id = out->images.session_id.bytes;
    d.time_sync.state = usb::TimeSyncState::board_clock;
    d.time_sync.clock_domain = usb::TimestampClockDomain::board_monotonic;
    d.time_sync.source = usb::TimeSource::system_clock;
    d.time_sync.flags = usb::kTimeSensorMappingValid;
    d.time_sync.sync_generation = 1;
    auto& m = f.message; m.header.version = 2; m.header.type = usb::MessageType::image;
    m.header.timestamp_ns = timestamp; m.header.session_id = out->images.session_id;
    m.header.sequence = id * 4 + camera;
    m.payload.resize(usb::kImageDescriptorV2Size + d.data_size, 0xEE);
    auto* p = m.payload.data() + usb::kImageDescriptorV2Size;
    for (std::uint32_t y = 0; y < height; ++y)
      std::fill_n(p + y * d.stride, width, std::uint8_t(48 + camera * 32));
    for (std::uint32_t y = 0; y < height / 2; ++y)
      std::fill_n(p + (height + y) * d.stride, width, std::uint8_t(128));
    d.data_crc32 = usb::crc32_iso_hdlc(p, d.data_size);
    m.header.payload_size = static_cast<std::uint32_t>(m.payload.size());
    out->images.wire_bytes += usb::kWireHeaderV2Size + m.payload.size();
  }
  CHECK(out->images.complete()); return out;
}
std::vector<LONGLONG> decode(const fs::path& path, UINT32 width, UINT32 height) {
  const auto camera = path.stem().wstring().back() - L'0'; CHECK(camera >= 0 && camera < 4);
  const int expected_lumas[4]{48, 80, 112, 144};
  ComPtr<IMFSourceReader> reader;
  hr(MFCreateSourceReaderFromURL(path.c_str(), nullptr, &reader));
  ComPtr<IMFMediaType> native, requested;
  hr(reader->GetNativeMediaType(kVideoStream, 0, &native));
  UINT32 w = 0, h = 0; hr(MFGetAttributeSize(native.Get(), MF_MT_FRAME_SIZE, &w, &h));
  CHECK(w == width && h == height);
  GUID subtype{}; hr(native->GetGUID(MF_MT_SUBTYPE, &subtype)); CHECK(subtype == MFVideoFormat_H264);
  hr(MFCreateMediaType(&requested)); hr(requested->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video));
  hr(requested->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_NV12));
  hr(reader->SetCurrentMediaType(kVideoStream, nullptr, requested.Get()));
  std::vector<LONGLONG> times;
  for (;;) {
    DWORD flags = 0; LONGLONG time = 0; ComPtr<IMFSample> sample;
    hr(reader->ReadSample(kVideoStream, 0, nullptr, &flags, &time, &sample));
    if (sample) {
      ComPtr<IMFMediaBuffer> buffer; hr(sample->ConvertToContiguousBuffer(&buffer));
      DWORD length = 0; hr(buffer->GetCurrentLength(&length)); CHECK(length >= width * height * 3 / 2);
      BYTE* pixels = nullptr; hr(buffer->Lock(&pixels, nullptr, nullptr));
      const int luma = pixels[0]; hr(buffer->Unlock());
      CHECK(std::abs(luma - expected_lumas[camera]) <= 4); // allow H.264 quantization
      times.push_back(time);
    }
    if (flags & MF_SOURCE_READERF_ENDOFSTREAM) break;
  }
  return times;
}
void await_groups(Recorder& recorder, std::uint64_t count) {
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
  while (recorder.status().groups_written < count && recorder.status().error.empty()) {
    CHECK(std::chrono::steady_clock::now() < deadline);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  if (!recorder.status().error.empty())
    throw std::runtime_error(wide_to_utf8(recorder.status().error));
}
void test_capture_pts_and_provenance(const fs::path& root) {
  Recorder recorder; RecordingOptions options; options.directory = root / "video";
  recorder.start(options); CHECK(recorder.status().active);
  recorder.enqueue_group(group(7, 9000000000));
  auto second = group(8, 9130000000);
  // A clock mapping may jump backward: this must not change video PTS.
  for (auto& f : second->images.frames) f.descriptor.time_sync.synchronized_timestamp_ns = 1000000000;
  recorder.enqueue_group(second); recorder.enqueue_group(group(9, 9310000000));
  CaptureImu imu; imu.simulated = true; imu.session.bytes[0] = 1;
  imu.header_timestamp_ns = 9001234567; imu.sample.sample_sequence = 12345;
  imu.sample.accel_mps2 = {1.25F, -2.5F, 9.75F}; recorder.enqueue_imu(imu);
  recorder.stop(); const auto status = recorder.status();
  CHECK(status.error.empty()); CHECK(!status.active && !status.stopping);
  CHECK(status.groups_written == 3 && status.imu_written == 1 && status.parts == 1);
  const auto videos = files(options.directory, ".mp4"); CHECK(videos.size() == 4);
  for (const auto& video : videos) CHECK((decode(video, 640, 544) == std::vector<LONGLONG>{0, 1300000, 3100000}));
  const auto frame_csv = read(options.directory / "frames.csv");
  CHECK(frame_csv.find("raw_timestamp_ns") != std::string::npos);
  CHECK(frame_csv.find("mapped_timestamp_ns") != std::string::npos);
  CHECK(frame_csv.find("sync_flags") != std::string::npos);
  CHECK(frame_csv.find("9130000000") != std::string::npos);
  CHECK(frame_csv.find("1000000000") != std::string::npos);
  CHECK(frame_csv.find("01000000000000000000000000000000") != std::string::npos);
  CHECK(std::count(frame_csv.begin(), frame_csv.end(), '\n') == 13);
  CHECK(read(options.directory / "imu.csv").find("9001234567") != std::string::npos);
  const auto manifest = read(options.directory / "manifest.json");
  CHECK(manifest.find("\"simulated\": true") != std::string::npos);
  CHECK(manifest.find("\"groups_written\": 3") != std::string::npos);
}
void test_sessions_geometry_and_regression_split(const fs::path& root) {
  Recorder recorder; RecordingOptions o; o.directory = root / "split"; recorder.start(o);
  recorder.enqueue_group(group(1, 2000000000)); await_groups(recorder, 1);
  recorder.enqueue_group(group(2, 2000000000, 640, 544, 2)); await_groups(recorder, 2);
  recorder.enqueue_group(group(3, 3000000000, 720, 612, 2)); await_groups(recorder, 3);
  recorder.enqueue_group(group(4, 1000000000, 720, 612, 2)); recorder.stop();
  CHECK(recorder.status().error.empty()); CHECK(recorder.status().parts == 4);
  const auto videos = files(o.directory, ".mp4"); CHECK(videos.size() == 16);
  for (std::size_t i = 0; i < videos.size(); ++i)
    CHECK(decode(videos[i], i < 8 ? 640 : 720, i < 8 ? 544 : 612).size() == 1);
}
void test_all_resolution_profiles(const fs::path& root) {
  Recorder recorder; RecordingOptions o; o.directory = root / "profiles"; recorder.start(o);
  std::uint32_t id = 0;
  for (const auto& resolution : usb::kImageResolutions) {
    recorder.enqueue_group(group(++id, std::uint64_t(id) * 100000000, resolution.width, resolution.height));
    await_groups(recorder, id);
  }
  recorder.stop(); CHECK(recorder.status().error.empty()); CHECK(recorder.status().parts == 9);
  auto videos = files(o.directory, ".mp4"); CHECK(videos.size() == 36);
  for (std::size_t i = 0; i < videos.size(); ++i) {
    auto r = usb::kImageResolutions[i / 4]; CHECK(decode(videos[i], r.width, r.height).size() == 1);
  }
}
void test_snapshot(const fs::path& root) {
  auto fixture = group(4, 5000000000); const auto first = save_snapshot(*fixture, root / "snapshots");
  const auto second = save_snapshot(*fixture, root / "snapshots"); CHECK(first != second);
  const auto pngs = files(first, ".png"); CHECK(pngs.size() == 4);
  ComPtr<IWICImagingFactory> factory;
  hr(CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&factory)));
  std::size_t camera = 0;
  for (const auto& png : pngs) {
    ComPtr<IWICBitmapDecoder> decoder; hr(factory->CreateDecoderFromFilename(png.c_str(), nullptr, GENERIC_READ, WICDecodeMetadataCacheOnLoad, &decoder));
    ComPtr<IWICBitmapFrameDecode> frame; hr(decoder->GetFrame(0, &frame));
    UINT w = 0, h = 0; hr(frame->GetSize(&w, &h)); CHECK(w == 640 && h == 544);
    ComPtr<IWICFormatConverter> converter; hr(factory->CreateFormatConverter(&converter));
    hr(converter->Initialize(frame.Get(), GUID_WICPixelFormat32bppBGRA, WICBitmapDitherTypeNone,
                            nullptr, 0.0, WICBitmapPaletteTypeCustom));
    WICRect first_pixel{0, 0, 1, 1}, last_pixel{639, 543, 1, 1};
    BYTE a[4]{}, b[4]{}; hr(converter->CopyPixels(&first_pixel, 4, 4, a)); hr(converter->CopyPixels(&last_pixel, 4, 4, b));
    const BYTE values[4]{37, 75, 112, 149};
    CHECK(a[0] == values[camera] && a[1] == values[camera] && a[2] == values[camera] && a[3] == 255);
    CHECK(std::equal(std::begin(a), std::end(a), std::begin(b))); ++camera;
  }
  const auto metadata = read(first / "metadata.json");
  CHECK(metadata.find("\"simulated\": true") != std::string::npos);
  CHECK(metadata.find("5000000000") != std::string::npos);
  CHECK(metadata.find("\"group_id\": 4") != std::string::npos);
  auto bad = *fixture; bad.images.frames[0].message.payload.clear();
  bool threw = false; try { save_snapshot(bad, root / "invalid-snapshot"); } catch (const std::exception&) { threw = true; }
  CHECK(threw); CHECK(!fs::exists(root / "invalid-snapshot"));
}
void test_imu_only_and_invalid_setup(const fs::path& root) {
  Recorder recorder; RecordingOptions o; o.directory = root / "imu-only"; o.video = false;
  recorder.start(o); for (int i = 0; i < 20; ++i) recorder.enqueue_imu(CaptureImu{});
  recorder.enqueue_group(group(1, 1)); recorder.stop();
  CHECK(recorder.status().error.empty()); CHECK(recorder.status().imu_written == 20);
  CHECK(files(o.directory, ".mp4").empty()); CHECK(!fs::exists(o.directory / "frames.csv"));
  const auto original_manifest = read(o.directory / "manifest.json");
  bool threw = false; try { recorder.start(o); } catch (const std::exception&) { threw = true; } CHECK(threw);
  CHECK(read(o.directory / "manifest.json") == original_manifest);
  o.directory = root / "invalid"; o.video = false; o.imu = false;
  threw = false; try { recorder.start(o); } catch (const std::exception&) { threw = true; } CHECK(threw);
  o.imu = true; o.video = true; o.fps = 0;
  threw = false; try { recorder.start(o); } catch (const std::exception&) { threw = true; } CHECK(threw);
}
void test_bounded_queues_and_worker_error(const fs::path& root) {
  Recorder recorder; RecordingOptions o; o.directory = root / "pressure"; recorder.start(o);
  const auto before = std::chrono::steady_clock::now();
  auto fixture = group(1, 1000000000, 1280, 1088);
  for (int i = 0; i < 2000; ++i) recorder.enqueue_group(fixture);
  for (int i = 0; i < 100000; ++i) recorder.enqueue_imu(CaptureImu{});
  CHECK(std::chrono::steady_clock::now() - before < std::chrono::seconds(5));
  recorder.stop(); auto s = recorder.status();
  CHECK(s.error.empty()); CHECK(s.groups_dropped > 0); CHECK(s.imu_dropped > 0);
  CHECK(s.groups_written + s.groups_dropped == 2000); CHECK(s.imu_written + s.imu_dropped == 100000);
  o.directory = root / "worker-error"; recorder.start(o);
  recorder.enqueue_group(group(1, 1000000000)); await_groups(recorder, 1);
  auto bad = group(2, 1100000000); bad->images.frames[1].descriptor.width = 639;
  recorder.enqueue_group(bad); recorder.stop(); CHECK(!recorder.status().error.empty());
  CHECK(!recorder.status().active); CHECK(recorder.status().groups_dropped == 1);
  for (const auto& video : files(o.directory, ".mp4")) CHECK(decode(video, 640, 544).size() == 1);
  CHECK(read(o.directory / "manifest.json").find("\"error\": \"\"") == std::string::npos);
}
}
int main(int argc, char** argv) {
  const auto root = argc > 1 ? fs::path(argv[1]) : fs::temp_directory_path() / ("orbvi-recording-" + std::to_string(GetCurrentProcessId()) + "-" + std::to_string(GetTickCount64()));
  try {
    hr(CoInitializeEx(nullptr, COINIT_MULTITHREADED)); hr(MFStartup(MF_VERSION));
    fs::create_directories(root);
    test_imu_only_and_invalid_setup(root); test_capture_pts_and_provenance(root);
    test_sessions_geometry_and_regression_split(root); test_all_resolution_profiles(root);
    test_snapshot(root); test_bounded_queues_and_worker_error(root);
    MFShutdown(); CoUninitialize(); std::cout << "Recording tests passed: " << root << '\n'; return 0;
  } catch (const std::exception& e) {
    std::cerr << "Recording test failed: " << e.what() << "\nArtifacts: " << root << '\n'; return 1;
  }
}
