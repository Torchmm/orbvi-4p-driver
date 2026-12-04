#include "orbvi_usb/board/producer_control_startup.hpp"
#include "orbvi_usb/device_control.hpp"
#include "orbvi_usb/stream_parser.hpp"

#include <chrono>
#include <condition_variable>
#include <deque>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

namespace {
namespace usb = orbvi::usb;
namespace board = usb::board;
using namespace std::chrono_literals;

void require(bool value, const char* error) {
  if (!value) throw std::runtime_error(error);
}
struct ReplyQueue {
  std::mutex mutex;
  std::deque<std::vector<std::uint8_t>> payloads;
  void push(usb::ControlOpcode opcode, std::uint64_t request_id) {
    usb::ControlResponse response;
    response.opcode = opcode;
    response.request_id = request_id;
    response.status = usb::ControlStatus::accepted;
    response.state = usb::ControlState::starting;
    std::vector<std::uint8_t> body;
    if (opcode == usb::ControlOpcode::get_parameters)
      body = usb::encode_parameter_snapshot(usb::ParameterSnapshot{});
    else if (opcode == usb::ControlOpcode::get_time_status)
      body = usb::encode_time_status(usb::TimeStatus{});
    auto payload = usb::encode_device_reply(response, body);
    std::lock_guard<std::mutex> lock(mutex);
    payloads.push_back(std::move(payload));
  }
  std::vector<std::uint8_t> take() {
    std::lock_guard<std::mutex> lock(mutex);
    if (payloads.empty()) return {};
    auto result = std::move(payloads.front());
    payloads.pop_front();
    return result;
  }
};
struct Output {
  std::mutex mutex;
  std::condition_variable changed;
  std::vector<usb::Message> records;
  std::vector<usb::SessionEvent> sessions;
  std::size_t bytes = 0;
  unsigned closes = 0;
  usb::StreamParser parser{
      [this](usb::Message&& message) { records.push_back(std::move(message)); },
      usb::ProtocolMode::v2,
      [this](const usb::SessionEvent& event) { sessions.push_back(event); }};
  bool wait_for(std::size_t replies, std::size_t session_count = 1) {
    std::unique_lock<std::mutex> lock(mutex);
    return changed.wait_for(lock, 750ms, [&] {
      return records.size() >= replies && sessions.size() >= session_count;
    });
  }
};
class MemoryStream final : public board::ByteStream {
 public:
  explicit MemoryStream(std::shared_ptr<Output> output) : output_(std::move(output)) {}
  bool connect(const std::string&, std::string& error) override {
    open_ = true;
    error.clear();
    return true;
  }
  bool write_all(const std::uint8_t* data, std::size_t size, std::string& error) override {
    std::lock_guard<std::mutex> lock(output_->mutex);
    if (!open_) { error = "test stream closed"; return false; }
    output_->bytes += size;
    // Exercise the real host stream parser, rather than assuming queued
    // service payloads become parseable COMMAND records on the USB stream.
    output_->parser.feed(data, size);
    output_->changed.notify_all();
    error.clear();
    return true;
  }
  void close() noexcept override {
    std::lock_guard<std::mutex> lock(output_->mutex);
    if (open_) ++output_->closes;
    open_ = false;
    output_->changed.notify_all();
  }
 private:
  std::shared_ptr<Output> output_;
  bool open_ = false;
};
board::PublisherOptions options() {
  board::PublisherOptions result;
  result.session_interval = 40ms;
  result.session.capabilities = board::kCapabilityImage | board::kCapabilityImu |
      board::kCapabilityFourCameraFsync | board::kCapabilityPeriodicSession |
      board::kCapabilityTimeMetadata;
  result.session.boot_id[0] = 0x67;
  result.session.producer_start_monotonic_ns = 1000000;
  result.session.group_tolerance_ns = 1000000;
  result.session.camera_mask = 15;
  result.session.image_payload_version = 2;
  result.session.imu_payload_version = 3;
  return result;
}
void replies_do_not_wait_for_camera_frames() {
  const auto output = std::make_shared<Output>();
  const auto queue = std::make_shared<ReplyQueue>();
  auto config = options();
  config.next_control_reply = [queue] { return queue->take(); };
  queue->push(usb::ControlOpcode::get_parameters, 41);
  queue->push(usb::ControlOpcode::get_time_status, 42);
  {
    board::AsyncPublisher publisher(config, [output] { return std::make_unique<MemoryStream>(output); });
    board::start_publisher_for_control_replies(publisher, config);
    // No camera frame or IMU sample is ever enqueued. This is the exact
    // warmup/failure condition which previously left the service relay unread.
    require(output->wait_for(2, 2), "GET_PARAMETERS/TIME ACKs must arrive before the first camera group");
    queue->push(usb::ControlOpcode::get_parameters, 43);
    require(output->wait_for(3), "control relay must remain responsive while camera warmup has no frames");
    publisher.stop();
    const auto metrics = publisher.metrics();
    require(metrics.image_groups_accepted == 0 && metrics.image_groups_sent == 0 &&
            metrics.imu_samples_accepted == 0 && metrics.imu_samples_sent == 0,
            "starting the control writer must not publish unverified sensor data");
    require(metrics.fatal_errors == 0 && metrics.transport_errors == 0,
            "control-only startup must not fail the publisher");
  }
  std::lock_guard<std::mutex> lock(output->mutex);
  require(output->records.size() == 3, "all queued management replies must reach the host exactly once");
  require(output->sessions.size() >= 2 && output->sessions.front().initial,
          "producer must establish and periodically advertise its own session during warmup");
  for (std::size_t i = 0; i < output->records.size(); ++i) {
    const auto& message = output->records[i];
    require(message.header.type == usb::MessageType::command,
            "no image or IMU may bypass the camera readiness gate");
    require(message.header.session_id == output->sessions.front().session_id,
            "management ACKs must use the active producer SID, not a service-only SID");
    usb::ControlResponse response;
    std::vector<std::uint8_t> body;
    std::string error;
    require(usb::decode_device_reply(message.payload.data(), message.payload.size(), response, body, error),
            "host must accept management reply CRC and envelope");
    require(response.request_id == 41 + i, "management replies must retain request order and correlation");
    if (response.opcode == usb::ControlOpcode::get_parameters) {
      usb::ParameterSnapshot parameters;
      require(usb::decode_parameter_snapshot(body.data(), body.size(), parameters, error),
              "parameter reply must preserve its full body");
    } else {
      usb::TimeStatus time;
      require(usb::decode_time_status(body.data(), body.size(), time, error),
              "time reply must preserve its full body");
    }
  }
  for (const auto& event : output->sessions)
    require(event.session_id == output->sessions.front().session_id,
            "each ACK must not replace the producer's active session");
  require(output->parser.sequence_errors() == 0 && output->parser.sequence_gaps() == 0 &&
          output->parser.checksum_errors() == 0 && output->parser.malformed_headers() == 0 &&
          output->parser.inactive_session_records() == 0,
          "control-only startup must retain strict host sequence/session integrity");
  require(output->closes == 1, "stopping the publisher must close its sole byte stream");
}
void camera_failure_unwinds_the_control_writer() {
  const auto output = std::make_shared<Output>();
  auto config = options();
  const auto queue = std::make_shared<ReplyQueue>();
  config.next_control_reply = [queue] { return queue->take(); };
  bool failed = false;
  try {
    board::AsyncPublisher publisher(config, [output] { return std::make_unique<MemoryStream>(output); });
    board::start_publisher_for_control_replies(publisher, config);
    queue->push(usb::ControlOpcode::get_time_status, 51);
    require(output->wait_for(1), "camera startup must not prevent an initial status ACK");
    throw std::runtime_error("camera initialization failed before any complete group");
  } catch (const std::runtime_error& error) {
    failed = std::string(error.what()) == "camera initialization failed before any complete group";
  }
  require(failed, "test must reach the camera failure after receiving a real status reply");
  std::size_t bytes_after_unwind;
  {
    std::lock_guard<std::mutex> lock(output->mutex);
    require(output->closes == 1, "camera failure must close the control writer during stack unwind");
    bytes_after_unwind = output->bytes;
  }
  queue->push(usb::ControlOpcode::get_parameters, 52);
  std::this_thread::sleep_for(60ms);
  std::lock_guard<std::mutex> lock(output->mutex);
  require(output->bytes == bytes_after_unwind,
          "no periodic session or reply may be written by a worker after camera-failure unwind");
}
void unmanaged_startup_still_waits_for_camera_validation() {
  const auto output = std::make_shared<Output>();
  const auto config = options();
  board::AsyncPublisher publisher(config, [output] { return std::make_unique<MemoryStream>(output); });
  board::start_publisher_for_control_replies(publisher, config);
  std::this_thread::sleep_for(60ms);
  std::lock_guard<std::mutex> lock(output->mutex);
  require(output->bytes == 0 && publisher.metrics().connections == 0,
          "standalone producer without a management relay must retain lazy startup");
}
} // namespace

int main() {
  try {
    replies_do_not_wait_for_camera_frames();
    camera_failure_unwinds_the_control_writer();
    unmanaged_startup_still_waits_for_camera_validation();
    std::cout << "PASS: service replies before camera readiness, strict SID/order, failure teardown\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
