#include "controller.hpp"
#include "transport.hpp"
#include "orbvi_usb/board/wire_encoder.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <fstream>
#include <iostream>
#include <iterator>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace {
using namespace orbvi::app;
namespace board = orbvi::usb::board;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

void check(bool value, const char* reason) {
  if (!value) throw std::runtime_error(reason);
}
template<class Predicate>
void wait_until(Predicate predicate, const char* reason,
                std::chrono::milliseconds timeout = 1500ms) {
  const auto deadline = Clock::now() + timeout;
  do {
    if (predicate()) return;
    std::this_thread::sleep_for(5ms);
  } while (Clock::now() < deadline);
  throw std::runtime_error(reason);
}

// Only the external device is doubled. Its bytes use the board's production
// encoder and the controller's real parser, CRC checks, reply routing and queues.
struct DeviceWire {
  std::mutex mutex;
  BytesReceived received;
  TransportFailed failed;
  std::unique_ptr<board::WireEncoder> encoder;
  usb::ParameterSnapshot parameters;
  std::atomic<unsigned> parameter_requests{0}, start_requests{0}, stop_requests{0};
  std::atomic<unsigned> time_requests{0};
  std::atomic<unsigned> failed_parameter_sends{0};
  bool connected = false, streaming = false, corrupt_parameters = false, drop_stop_ack = false;
  bool fail_parameters_send = false;
  bool board_fault = false, fail_next_startup = false;
  std::uint32_t group_id = 0;
  std::uint64_t imu_sequence = 0, session_generation = 0;

  void emit(const std::vector<std::uint8_t>& bytes) {
    if (!received) return;
    // Deliberately split record boundaries: this is a byte transport, not a
    // shortcut that calls the controller's message/reply handlers directly.
    const auto first = std::min<std::size_t>(13, bytes.size());
    received(bytes.data(), first);
    if (first < bytes.size()) received(bytes.data() + first, bytes.size() - first);
  }
  void open(BytesReceived on_bytes, TransportFailed on_failure) {
    std::lock_guard<std::mutex> lock(mutex);
    received = std::move(on_bytes);
    failed = std::move(on_failure);
    connected = true;
    new_session_locked();
  }
  void new_session_locked() {
    board::SessionMetadata metadata;
    metadata.capabilities = board::kCapabilityImage | board::kCapabilityImu |
        board::kCapabilityFourCameraFsync | board::kCapabilityPeriodicSession;
    metadata.generation = ++session_generation;
    metadata.boot_id[0] = 0x28;
    metadata.producer_start_monotonic_ns = 1000000;
    metadata.group_tolerance_ns = 1000000;
    metadata.camera_mask = 15;
    // Legacy image/IMU payloads are valid inside the current v2 wire envelope.
    // They also keep these control regressions independent of time-lock claims.
    metadata.image_payload_version = 1;
    metadata.imu_payload_version = 2;
    std::array<std::uint8_t, 16> session{};
    session[0] = 0x71;
    session[15] = 0x39;
    session[1] = static_cast<std::uint8_t>(session_generation);
    encoder = std::make_unique<board::WireEncoder>(session, metadata);
    const std::uint8_t sync = 0;
    received(&sync, 1);
    emit(encoder->initial_session());
  }
  void close() {
    std::lock_guard<std::mutex> lock(mutex);
    connected = false;
    streaming = false;
    received = {};
    failed = {};
    encoder.reset();
  }
  void images_and_imu_locked() {
    const auto raw = 1000000000ULL + static_cast<std::uint64_t>(++group_id) * 100000000ULL;
    for (unsigned camera = 0; camera < 4; ++camera) {
      board::OwnedRawFrame frame;
      frame.camera_id = camera;
      frame.frame_id = group_id;
      frame.width = 4;
      frame.height = 4;
      frame.stride = 4;
      frame.pixel_format = board::RawPixelFormat::nv12;
      frame.sensor_timestamp_ns = raw + camera * 100;
      frame.system_timestamp_ns = raw + camera * 100;
      frame.pixels.assign(24, 128);
      emit(encoder->image(frame, group_id));
    }
    board::ImuSample imu;
    imu.sample_sequence = ++imu_sequence;
    imu.accel_mps2 = {0, 0, 9.80665F};
    imu.gyro_radps = {0, 0, 0};
    imu.temperature_c = 25;
    imu.accel_timestamp_ns = static_cast<std::int64_t>(raw);
    imu.gyro_timestamp_ns = static_cast<std::int64_t>(raw + 1000);
    emit(encoder->imu(imu));
  }
  void unsolicited_data() {
    std::lock_guard<std::mutex> lock(mutex);
    check(connected && encoder, "test device must be connected before emitting data");
    images_and_imu_locked();
  }
  bool send(const std::vector<std::uint8_t>& bytes, std::wstring& error) {
    std::lock_guard<std::mutex> lock(mutex);
    if (!connected || !encoder) { error = L"test device closed"; return false; }
    usb::ControlRequest request;
    std::string decode_error;
    if (!usb::decode_control_request(bytes.data(), bytes.size(), request, decode_error)) {
      error = utf8_to_wide(decode_error);
      return false;
    }
    if (request.opcode == usb::ControlOpcode::keepalive) return true;
    usb::ControlResponse response;
    response.opcode = request.opcode;
    response.request_id = request.request_id;
    response.status = usb::ControlStatus::accepted;
    std::vector<std::uint8_t> body;
    bool emit_capture = false;
    bool startup_failed = false;
    switch (request.opcode) {
      case usb::ControlOpcode::get_parameters:
        ++parameter_requests;
        if (fail_parameters_send) {
          fail_parameters_send = false;
          ++failed_parameter_sends;
          error = L"regression test: post-START parameter request could not be submitted";
          return false;
        }
        if (corrupt_parameters) {
          corrupt_parameters = false;
          body = {0x01, 0x02, 0x03}; // Valid outer reply/CRC, invalid required body.
        } else body = usb::encode_parameter_snapshot(parameters);
        break;
      case usb::ControlOpcode::get_time_status: {
        ++time_requests;
        usb::TimeStatus time;
        time.flags = usb::kTimeStatusEnabled;
        time.board_realtime_ns = 1700000000000000000ULL;
        time.sampled_monotonic_ns = 1000000000;
        body = usb::encode_time_status(time);
        break;
      }
      case usb::ControlOpcode::start:
        ++start_requests;
        board_fault = false;
        streaming = true;
        parameters.startup = parameters.pending;
        parameters.startup_revision = parameters.pending_revision;
        parameters.flags |= usb::kParametersStartupValid;
        startup_failed = fail_next_startup;
        fail_next_startup = false;
        emit_capture = !startup_failed;
        break;
      case usb::ControlOpcode::stop:
        ++stop_requests;
        streaming = false;
        board_fault = false;
        if (drop_stop_ack) return true;
        break;
      default:
        response.status = usb::ControlStatus::unsupported;
        break;
    }
    response.state = streaming ? usb::ControlState::streaming : usb::ControlState::idle;
    if (board_fault) {
      response.state = usb::ControlState::fault;
      response.detail_code = 17;
      response.restart_count = 3;
    }
    if (request.opcode == usb::ControlOpcode::start) response.state = usb::ControlState::starting;
    if (request.opcode == usb::ControlOpcode::get_parameters ||
        request.opcode == usb::ControlOpcode::get_time_status) {
      emit(encoder->command(usb::encode_device_reply(response, body), 1000000000));
    } else {
      const auto legacy = usb::encode_control_response_payload(response);
      emit(encoder->command({legacy.begin(), legacy.end()}, 1000000000));
    }
    if (emit_capture) images_and_imu_locked();
    if (startup_failed) { streaming = false; board_fault = true; }
    error.clear();
    return true;
  }
  void malformed_next_parameters() {
    std::lock_guard<std::mutex> lock(mutex);
    corrupt_parameters = true;
  }
  void fail_next_parameter_request() {
    std::lock_guard<std::mutex> lock(mutex);
    fail_parameters_send = true;
  }
  void set_pending_trigger_hz(std::uint32_t hz) {
    std::lock_guard<std::mutex> lock(mutex);
    parameters.pending.trigger_hz = hz;
    ++parameters.pending_revision;
    std::string error;
    check(usb::valid_device_parameters(parameters.pending, error),
          "test pending parameters must be valid");
  }
  void new_session_without_data() {
    std::lock_guard<std::mutex> lock(mutex);
    check(connected && encoder, "test session switch requires an open device");
    new_session_locked();
  }
  void board_became_idle() {
    std::lock_guard<std::mutex> lock(mutex);
    streaming = false;
    board_fault = false;
  }
  void board_became_fault() {
    std::lock_guard<std::mutex> lock(mutex);
    streaming = false;
    board_fault = true;
  }
  void fail_startup_before_images() {
    std::lock_guard<std::mutex> lock(mutex);
    fail_next_startup = true;
  }
  void lose_stop_reply() {
    std::lock_guard<std::mutex> lock(mutex);
    drop_stop_ack = true;
  }
  void unplug() {
    TransportFailed callback;
    {
      std::lock_guard<std::mutex> lock(mutex);
      callback = failed;
    }
    check(static_cast<bool>(callback), "test device must retain its failure callback");
    callback(L"regression test: USB unplugged");
  }
};
class FaultTransport final : public DeviceTransport {
 public:
  explicit FaultTransport(std::shared_ptr<DeviceWire> wire) : wire_(std::move(wire)) {}
  void open(const DeviceInfo&, BytesReceived bytes, TransportFailed failed) override {
    wire_->open(std::move(bytes), std::move(failed));
  }
  void close() noexcept override { wire_->close(); }
  bool send(const std::vector<std::uint8_t>& bytes, std::wstring& error) override {
    return wire_->send(bytes, error);
  }
 private:
  std::shared_ptr<DeviceWire> wire_;
};
struct Fixture {
  std::shared_ptr<DeviceWire> wire = std::make_shared<DeviceWire>();
  AppController controller{[this](const DeviceInfo&) {
    return std::make_unique<FaultTransport>(wire);
  }};
  Fixture() {
    DeviceInfo info;
    info.path = L"injected-test-device";
    info.label = L"Controller fault fixture";
    controller.connect(info);
    wait_until([&] {
      const auto s = controller.snapshot();
      if (!s.busy && !s.error.empty()) throw std::runtime_error(wide_to_utf8(s.error));
      return s.connected && s.parameters_valid && s.time_valid && !s.busy;
    }, "initial valid parameter/time discovery did not complete");
  }
  void start() {
    const auto expected = wire->start_requests.load() + 1;
    controller.start_capture();
    wait_until([&] {
      const auto s = controller.snapshot();
      return wire->start_requests >= expected && s.streaming && !s.busy && s.error.empty();
    }, "owned START did not complete with valid image data");
  }
};

void malformed_parameter_reply_is_an_error() {
  Fixture f;
  const auto expected = f.wire->parameter_requests.load() + 1;
  f.wire->malformed_next_parameters();
  f.controller.read_parameters();
  wait_until([&] {
    const auto s = f.controller.snapshot();
    return f.wire->parameter_requests >= expected && !s.busy && !s.error.empty();
  }, "accepted ACK with malformed parameters must fail the requested operation");
  check(!f.controller.snapshot().parameters_valid,
        "malformed parameter reply must invalidate previously cached parameters");
}
void terminal_board_state_releases_owned_start() {
  Fixture f;
  f.start();
  f.wire->board_became_idle();
  const auto expected = f.wire->parameter_requests.load() + 1;
  f.controller.read_parameters();
  wait_until([&] {
    const auto s = f.controller.snapshot();
    return f.wire->parameter_requests >= expected && !s.busy &&
        s.device_state == usb::ControlState::idle && !s.streaming;
  }, "controller did not observe the board's terminal idle state");
  f.start(); // An uncleared owned lease rejects this before another wire START.
  check(f.wire->start_requests == 2, "terminal idle must allow a new START");
}
void unplug_interrupts_stop_wait() {
  Fixture f;
  f.start();
  f.wire->lose_stop_reply();
  f.controller.stop_capture();
  wait_until([&] { return f.wire->stop_requests.load() != 0; }, "STOP was not submitted");
  std::this_thread::sleep_for(30ms); // Let the worker enter its pending-reply wait.
  const auto unplugged_at = Clock::now();
  f.wire->unplug();
  wait_until([&] {
    const auto s = f.controller.snapshot();
    return !s.connected && !s.busy && !s.error.empty();
  }, "unplug must interrupt STOP's long reply wait", 1500ms);
  check(Clock::now() - unplugged_at < 2s, "unplug teardown exceeded two seconds");
}
void data_requires_an_owned_start() {
  Fixture f;
  f.wire->unsolicited_data();
  auto state = f.controller.snapshot();
  check(!state.streaming && state.groups_received == 0 && state.imu_received == 0 && !state.latest_group,
        "unsolicited valid image/IMU records before START must not publish capture data");
  f.start();
  state = f.controller.snapshot();
  check(state.groups_received == 1 && state.imu_received == 1 && state.latest_group,
        "the same valid wire records must be accepted during an owned capture");
  f.controller.stop_capture();
  wait_until([&] {
    const auto s = f.controller.snapshot();
    return f.wire->stop_requests.load() != 0 && !s.streaming && !s.busy;
  }, "valid STOP ACK did not finish");
  const auto stopped = f.controller.snapshot();
  check(stopped.error.empty(), "normal STOP must not report a board capture failure");
  f.wire->unsolicited_data();
  state = f.controller.snapshot();
  check(!state.streaming && state.groups_received == stopped.groups_received &&
        state.imu_received == stopped.imu_received,
        "late valid records after STOP must not revive capture or publish samples");
  check(state.parser_errors == 0 && state.sequence_errors == 0,
        "capture gating must retain parser synchronization across ignored data");
}
void session_change_clears_published_capture() {
  Fixture f;
  f.start();
  wait_until([&] {
    const auto s = f.controller.snapshot();
    return s.latest_group && s.streaming && s.imu_valid &&
        std::all_of(s.previews.begin(), s.previews.end(), [](const auto& image) { return !!image; });
  }, "session reset test must first publish image, IMU and all previews");
  f.wire->new_session_without_data();
  const auto state = f.controller.snapshot();
  check(!state.latest_group && !state.streaming && !state.imu_valid &&
        std::none_of(state.previews.begin(), state.previews.end(), [](const auto& image) { return !!image; }),
        "new SESSION without data must clear the previous session's capture and previews");
  check(state.parser_errors == 0 && state.sequence_errors == 0,
        "the replacement SESSION must be accepted as valid wire input");
}
void recording_uses_new_start_rate_when_readback_fails() {
  Fixture f;
  f.start();
  auto state = f.controller.snapshot();
  check((state.parameters.flags & usb::kParametersStartupValid) &&
        state.parameters.startup.trigger_hz == 10,
        "recording rate test must establish the earlier 10 Hz startup");
  f.controller.stop_capture();
  wait_until([&] {
    const auto s = f.controller.snapshot();
    return f.wire->stop_requests.load() != 0 && !s.streaming && !s.busy;
  }, "first capture did not stop before staging a new rate");
  f.wire->set_pending_trigger_hz(20);
  f.controller.read_parameters();
  wait_until([&] {
    const auto s = f.controller.snapshot();
    return !s.busy && s.parameters.pending.trigger_hz == 20 &&
        (s.parameters.flags & usb::kParametersStartupValid) && s.parameters.startup.trigger_hz == 10;
  }, "test must retain old startup 10 Hz while pending parameters become 20 Hz");
  f.wire->fail_next_parameter_request();
  f.start();
  check(f.wire->failed_parameter_sends == 1,
        "test must exercise an actual post-START parameter send failure");

  RecordingOptions options;
  options.directory = std::filesystem::current_path() / L".build-controller-faults" /
      (L"recording-rate-" + std::to_wstring(steady_ns()));
  options.video = false;
  options.imu = true;
  options.fps = 7; // Caller value is deliberately different from both device rates.
  f.controller.start_recording(options);
  wait_until([&] {
    const auto s = f.controller.snapshot();
    return s.recording.active && !s.busy && s.error.empty() && s.recording.error.empty();
  }, "IMU-only recording did not start after the successful 20 Hz START");
  f.wire->unsolicited_data();
  wait_until([&] { return f.controller.snapshot().recording.imu_written != 0; },
             "IMU-only recording did not persist a sample");
  f.controller.stop_recording();
  wait_until([&] {
    const auto s = f.controller.snapshot();
    return !s.recording.active && !s.recording.stopping && !s.busy;
  }, "IMU-only recording did not finalize its manifest");
  check(f.controller.snapshot().recording.error.empty(), "recording finalization reported an error");
  std::ifstream file(options.directory / "manifest.json", std::ios::binary);
  check(file.good(), "recording must create a manifest");
  const std::string manifest{std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
  const auto key = manifest.find("\"fps\"");
  check(key != std::string::npos, "manifest must expose its nominal frame rate");
  const auto colon = manifest.find(':', key + 5);
  check(colon != std::string::npos, "manifest frame rate field must have a value");
  std::istringstream value(manifest.substr(colon + 1));
  unsigned fps = 0;
  value >> fps;
  check(!value.fail() && fps == 20,
        "new START with failed readback must record 20 Hz, not old startup 10 Hz or caller 7 Hz");
}
void board_fault_before_images_is_explicit_and_preserved() {
  Fixture f;
  f.wire->fail_startup_before_images();
  f.controller.start_capture();
  wait_until([&] {
    const auto s = f.controller.snapshot();
    return f.wire->start_requests == 1 && !s.busy && s.device_state == usb::ControlState::fault;
  }, "startup failure must be reported by the correlated parameter reply");
  auto state = f.controller.snapshot();
  check(state.connected && !state.streaming && state.groups_received == 0 && !state.latest_group,
        "startup fault must keep USB connected without pretending capture began");
  check(!state.error.empty() && state.error.find(L"板端采集日志") != std::wstring::npos &&
        state.status.find(L"等待") == std::wstring::npos,
        "fault before any images must show an actionable capture error instead of waiting");
  check(state.parameters_valid, "a valid parameter body must still decode when the board reports fault");
  const auto capture_error = state.error;
  const auto fault_time_requests = f.wire->time_requests.load();
  wait_until([&] {
    const auto s = f.controller.snapshot();
    return f.wire->time_requests > fault_time_requests && s.time_valid &&
        s.device_state == usb::ControlState::fault && !s.busy;
  }, "automatic time queries must stay fresh while board capture is faulted");
  check(f.controller.snapshot().error == capture_error,
        "automatic fault-state polling must preserve the capture error");
  f.wire->board_became_idle();
  const auto idle_time_requests = f.wire->time_requests.load();
  wait_until([&] {
    const auto s = f.controller.snapshot();
    return f.wire->time_requests > idle_time_requests && s.time_valid &&
        s.device_state == usb::ControlState::idle && !s.busy;
  }, "healthy idle polling must remain available after capture failure");
  check(f.controller.snapshot().error == capture_error && f.wire->start_requests == 1,
        "idle polls must neither erase capture failure nor automatically restart the board");
  f.start();
  check(f.wire->start_requests == 2 && f.controller.snapshot().error.empty(),
        "explicit user START must release the faulted lease and clear the prior error");
}
void board_fault_finalizes_active_recording() {
  Fixture f;
  f.start();
  RecordingOptions options;
  options.directory = std::filesystem::current_path() / L".build-controller-faults" /
      (L"fault-finalization-" + std::to_wstring(steady_ns()));
  options.video = false;
  options.imu = true;
  f.controller.start_recording(options);
  wait_until([&] {
    const auto s = f.controller.snapshot();
    return s.recording.active && !s.busy && s.error.empty();
  }, "fault-finalization test requires an active IMU recording");
  f.wire->unsolicited_data();
  wait_until([&] { return f.controller.snapshot().recording.imu_written != 0; },
             "fault-finalization test must write actual sample data");
  f.wire->board_became_fault();
  f.controller.read_parameters();
  wait_until([&] {
    const auto s = f.controller.snapshot();
    return s.device_state == usb::ControlState::fault && !s.busy && !s.streaming &&
        !s.recording.active && !s.recording.stopping && !s.error.empty();
  }, "board capture fault must finalize active recording without a user STOP");
  const auto state = f.controller.snapshot();
  check(state.connected && state.parameters_valid,
        "capture fault must retain the control connection and valid parameter readback");
  check(state.recording.error.empty() && state.recording.imu_written != 0 &&
        std::filesystem::exists(options.directory / "manifest.json"),
        "fault shutdown must preserve recorded samples and finalize the manifest");
}
}
int main() {
  struct Test { const char* name; void (*run)(); };
  const Test tests[] = {
    {"malformed accepted parameter reply", malformed_parameter_reply_is_an_error},
    {"terminal board idle releases START", terminal_board_state_releases_owned_start},
    {"unplug interrupts pending STOP", unplug_interrupts_stop_wait},
    {"capture requires owned START", data_requires_an_owned_start},
    {"new SESSION clears previous capture", session_change_clears_published_capture},
    {"recording uses new START rate after readback failure", recording_uses_new_start_rate_when_readback_fails},
    {"board fault before images is explicit and preserved", board_fault_before_images_is_explicit_and_preserved},
    {"board fault finalizes active recording", board_fault_finalizes_active_recording},
  };
  unsigned failures = 0;
  for (const auto& test : tests) {
    try { test.run(); std::cout << "PASS: " << test.name << '\n'; }
    catch (const std::exception& e) {
      ++failures;
      std::cerr << "FAIL: " << test.name << ": " << e.what() << '\n';
    }
  }
  return failures ? 1 : 0;
}
