#include "orbvi_usb/control_protocol.hpp"
#include "orbvi_usb/image_group_queue.hpp"
#include "orbvi_usb/libusb_control.hpp"
#include "orbvi_usb/protocol.hpp"
#include "orbvi_usb/raw_stream_capture.hpp"
#include "orbvi_usb/receiver_summary.hpp"
#include "orbvi_usb/stream_parser.hpp"

#include <libusb.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
using orbvi::usb::ImageDescriptor;
using orbvi::usb::ImuSample;
using orbvi::usb::Message;
using orbvi::usb::MessageType;

volatile std::sig_atomic_t g_interrupted = 0;
void interrupt_handler(int) { g_interrupted = 1; }

struct Options {
  std::uint16_t vid = 0x3652;
  std::vector<std::uint16_t> pids{0x1056, 0x1055};
  unsigned transfers = 8;
  unsigned transfer_size = 1024U * 1024U;
  // Keep IN requests pending until data, disconnect, or explicit cancellation.
  // Periodic cancellation would add avoidable endpoint churn when no producer exists.
  unsigned transfer_timeout_ms = 0;
  unsigned stats_interval_ms = 1000;
  unsigned duration_seconds = 0;
  unsigned reconnect_ms = 1000;
  std::size_t image_groups = 2;
  std::size_t image_queue_bytes = 32U * 1024U * 1024U;
  std::size_t telemetry_queue = 4096;
  orbvi::usb::ProtocolMode protocol_mode = orbvi::usb::ProtocolMode::v2;
  std::string capture_stream_path;
  std::uint64_t capture_maximum_bytes = 0;
  bool capture_until_stop = false;
  bool discard_images = false;
  bool reconnect = true;
  bool manage_stream = true;
  unsigned control_timeout_ms = 1000;
  unsigned lease_timeout_ms = 5000;
  unsigned keepalive_ms = 1000;
  std::uint64_t maximum_skew_ns = 1000000;
};

unsigned long parse_unsigned(const char* text, unsigned long minimum,
                             unsigned long maximum, const char* name) {
  if (!text || !*text || *text == '-' || *text == '+') {
    throw std::runtime_error(std::string("invalid ") + name);
  }
  char* end = nullptr;
  errno = 0;
  const unsigned long value = std::strtoul(text, &end, 0);
  if (errno || !end || *end || value < minimum || value > maximum) {
    throw std::runtime_error(std::string("invalid ") + name + ": " + text);
  }
  return value;
}

std::uint64_t parse_u64(const char* text, std::uint64_t minimum,
                        std::uint64_t maximum, const char* name) {
  if (!text || !*text || *text == '-' || *text == '+') {
    throw std::runtime_error(std::string("invalid ") + name);
  }
  char* end = nullptr;
  errno = 0;
  const unsigned long long value = std::strtoull(text, &end, 0);
  if (errno || !end || *end || value < minimum || value > maximum) {
    throw std::runtime_error(std::string("invalid ") + name + ": " + text);
  }
  return static_cast<std::uint64_t>(value);
}

void usage(const char* program) {
  std::cout
      << "Receive ORBVI X5US messages and control streaming over ffs.x5-data.\n"
      << "Usage: " << program << " [options]\n"
      << "  --vid N                  USB VID (default 0x3652)\n"
      << "  --pid N                  one PID; default tries 0x1056 then 0x1055\n"
      << "  --duration SEC           stop after SEC; 0 means until signal\n"
      << "  --transfers N            asynchronous IN transfers (default 8)\n"
      << "  --transfer-size BYTES    bytes per transfer (default 1048576)\n"
      << "  --stats-ms MS            statistics interval (default 1000)\n"
      << "  --protocol v2|v1         framing protocol (default v2; v1 is legacy)\n"
      << "  --image-groups N         complete image groups queued (default 2)\n"
      << "  --image-queue-bytes N    image queue byte limit (default 33554432)\n"
      << "  --discard-images         validate then consume/discard complete groups\n"
      << "  --capture-stream PATH    save exact Bulk-IN bytes on COBS boundaries\n"
      << "  --capture-max-bytes N    required capture threshold (1024..64 GiB)\n"
      << "  --capture-until-stop PATH save complete records until duration/signal\n"
      << "  --no-reconnect           exit after device loss/open failure\n"
      << "  --lease-ms MS            board stream lease (default 5000)\n"
      << "  --keepalive-ms MS        lease refresh period (default 1000)\n"
      << "  --no-usb-control         legacy mode; do not send START/STOP\n"
      << "  --help                   show this text\n\n"
      << "Safety: normal mode sends only fixed, CRC-protected START/KEEPALIVE/STOP\n"
      << "requests on Bulk OUT. It never changes Gadget, UDC, ADB, or UVC.\n"
      << "Discard mode still checks image CRC and sequence/group continuity;\n"
      << "consumer discards are counted separately from queue/protocol drops.\n"
      << "Normal exit prints one machine-readable orbvi_receiver_summary line.\n"
      << "Capture discards an initial partial record. Size-bounded capture extends\n"
      << "N through the next zero delimiter. Until-stop capture discards only an\n"
      << "unterminated tail; write/queue/USB errors still exit nonzero.\n";
}

Options parse_options(int argc, char** argv) {
  Options result;
  bool explicit_pid = false;
  bool capture_path_seen = false;
  bool capture_limit_seen = false;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--help" || argument == "-h") {
      usage(argv[0]);
      std::exit(0);
    }
    if (argument == "--no-reconnect") {
      result.reconnect = false;
      continue;
    }
    if (argument == "--discard-images") {
      result.discard_images = true;
      continue;
    }
    if (argument == "--no-usb-control") {
      result.manage_stream = false;
      continue;
    }
    if (++index >= argc) throw std::runtime_error("missing value for " + argument);
    const char* value = argv[index];
    if (argument == "--protocol") {
      const std::string protocol = value;
      if (protocol == "v2") {
        result.protocol_mode = orbvi::usb::ProtocolMode::v2;
      } else if (protocol == "v1") {
        result.protocol_mode = orbvi::usb::ProtocolMode::legacy_v1;
      } else {
        throw std::runtime_error("invalid protocol: " + protocol +
                                 " (expected v2 or v1)");
      }
    } else if (argument == "--vid") {
      result.vid = static_cast<std::uint16_t>(parse_unsigned(value, 1, 0xffff, "VID"));
    } else if (argument == "--pid") {
      const auto pid = static_cast<std::uint16_t>(parse_unsigned(value, 1, 0xffff, "PID"));
      if (!explicit_pid) {
        result.pids.clear();
        explicit_pid = true;
      }
      result.pids.push_back(pid);
    } else if (argument == "--duration") {
      result.duration_seconds =
          static_cast<unsigned>(parse_unsigned(value, 0, 7U * 24U * 3600U, "duration"));
    } else if (argument == "--transfers") {
      result.transfers = static_cast<unsigned>(parse_unsigned(value, 2, 64, "transfer count"));
    } else if (argument == "--transfer-size") {
      result.transfer_size =
          static_cast<unsigned>(parse_unsigned(value, 16384, 16U * 1024U * 1024U,
                                               "transfer size"));
    } else if (argument == "--stats-ms") {
      result.stats_interval_ms =
          static_cast<unsigned>(parse_unsigned(value, 100, 60000, "statistics interval"));
    } else if (argument == "--lease-ms") {
      result.lease_timeout_ms = static_cast<unsigned>(
          parse_unsigned(value, 2000, 30000, "lease"));
    } else if (argument == "--keepalive-ms") {
      result.keepalive_ms = static_cast<unsigned>(
          parse_unsigned(value, 100, 29999, "keepalive"));
    } else if (argument == "--image-groups") {
      result.image_groups = static_cast<std::size_t>(
          parse_unsigned(value, 1, 64, "image group count"));
    } else if (argument == "--image-queue-bytes") {
      result.image_queue_bytes = static_cast<std::size_t>(
          parse_unsigned(value, 1024U * 1024U, 1024U * 1024U * 1024U,
                         "image queue bytes"));
    } else if (argument == "--capture-stream") {
      if (capture_path_seen || !*value) {
        throw std::runtime_error("invalid or duplicate capture stream path");
      }
      capture_path_seen = true;
      result.capture_stream_path = value;
    } else if (argument == "--capture-until-stop") {
      if (capture_path_seen || !*value) {
        throw std::runtime_error("invalid or duplicate capture stream path");
      }
      capture_path_seen = true;
      result.capture_until_stop = true;
      result.capture_stream_path = value;
    } else if (argument == "--capture-max-bytes") {
      if (capture_limit_seen) {
        throw std::runtime_error("duplicate capture byte limit");
      }
      capture_limit_seen = true;
      result.capture_maximum_bytes = parse_u64(
          value, 1024, orbvi::usb::kMaximumRawStreamCaptureBytes,
          "capture byte limit");
    } else {
      throw std::runtime_error("unknown option: " + argument);
    }
  }
  if (result.capture_until_stop && capture_limit_seen) {
    throw std::runtime_error(
        "--capture-until-stop cannot be combined with --capture-max-bytes");
  }
  if (!result.capture_until_stop && capture_path_seen != capture_limit_seen) {
    throw std::runtime_error(
        "--capture-stream and --capture-max-bytes must be used together");
  }
  if (capture_path_seen &&
      result.protocol_mode != orbvi::usb::ProtocolMode::v2) {
    throw std::runtime_error("raw stream capture requires --protocol v2");
  }
  if (result.manage_stream &&
      result.protocol_mode != orbvi::usb::ProtocolMode::v2) {
    throw std::runtime_error("USB stream control requires --protocol v2");
  }
  if (result.manage_stream &&
      result.keepalive_ms >= result.lease_timeout_ms) {
    throw std::runtime_error("keepalive must be shorter than the lease");
  }
  return result;
}

struct CameraStats {
  std::uint64_t frames = 0;
  std::uint64_t frame_gaps = 0;
  std::uint64_t crc_errors = 0;
  std::uint64_t bytes = 0;
  std::uint32_t last_frame_id = 0;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  orbvi::usb::PixelFormat format = orbvi::usb::PixelFormat::unknown;
  bool have_frame = false;
};

struct Snapshot {
  std::uint64_t usb_bytes = 0;
  std::uint64_t usb_transfers = 0;
  double usb_active_seconds = 0.0;
  std::uint64_t usb_timeouts = 0;
  std::uint64_t usb_errors = 0;
  std::uint64_t usb_open_errors = 0;
  std::uint64_t usb_disconnects = 0;
  std::uint64_t messages = 0;
  std::uint64_t sequence_gaps = 0;
  std::uint64_t protocol_errors = 0;
  std::uint64_t queue_drops = 0;
  std::uint64_t image_queue_group_drops = 0;
  std::uint64_t session_flushed_groups = 0;
  std::uint64_t session_flushed_telemetry = 0;
  std::uint64_t stale_session_groups = 0;
  std::uint64_t bad_crc_groups = 0;
  std::uint64_t imu_samples = 0;
  std::uint64_t imu_gaps = 0;
  std::uint64_t vio_results = 0;
  std::uint64_t complete_image_groups = 0;
  std::uint64_t incomplete_image_groups = 0;
  std::uint64_t image_group_gaps = 0;
  std::uint64_t consumer_discarded_groups = 0;
  std::size_t image_queue_high_water_groups = 0;
  std::size_t image_queue_high_water_bytes = 0;
  std::size_t telemetry_queue_high_water = 0;
  std::array<CameraStats, 4> cameras{};
};

struct ParserTotals {
  std::uint64_t malformed_headers = 0;
  std::uint64_t discarded_bytes = 0;
  std::uint64_t checksum_errors = 0;
  std::uint64_t session_changes = 0;
  std::uint64_t inactive_session_records = 0;
  std::uint64_t sequence_errors = 0;
  std::uint64_t sequence_gaps = 0;
  std::size_t buffered_bytes = 0;

  void add(const orbvi::usb::StreamParser& parser) noexcept {
    malformed_headers += parser.malformed_headers();
    discarded_bytes += parser.discarded_bytes();
    checksum_errors += parser.checksum_errors();
    session_changes += parser.session_changes();
    inactive_session_records += parser.inactive_session_records();
    sequence_errors += parser.sequence_errors();
    sequence_gaps += parser.sequence_gaps();
    buffered_bytes += parser.buffered_bytes();
  }
};

class Statistics {
 public:
  void add_usb_bytes(std::size_t bytes) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = Clock::now();
    if (!first_usb_data_time_) first_usb_data_time_ = now;
    last_usb_data_time_ = now;
    usb_bytes_ += bytes;
    ++usb_transfers_;
  }
  void add_timeout() {
    std::lock_guard<std::mutex> lock(mutex_);
    ++usb_timeouts_;
  }
  void add_usb_error() {
    std::lock_guard<std::mutex> lock(mutex_);
    ++usb_errors_;
  }
  void add_usb_open_error() {
    std::lock_guard<std::mutex> lock(mutex_);
    ++usb_errors_;
    ++usb_open_errors_;
  }
  void add_usb_disconnect() {
    std::lock_guard<std::mutex> lock(mutex_);
    ++usb_errors_;
    ++usb_disconnects_;
  }
  void add_queue_drop(std::uint64_t messages = 1) {
    std::lock_guard<std::mutex> lock(mutex_);
    queue_drops_ += messages;
  }
  void add_protocol_error(std::uint64_t count = 1) {
    std::lock_guard<std::mutex> lock(mutex_);
    protocol_errors_ += count;
  }
  void add_message_sequence(std::uint64_t sequence, bool track_legacy_v1) {
    std::lock_guard<std::mutex> lock(mutex_);
    ++messages_;
    if (!track_legacy_v1) return;
    if (sequence > 0xffffffffULL) {
      ++protocol_errors_;
      return;
    }
    const auto sequence_v1 = static_cast<std::uint32_t>(sequence);
    if (have_sequence_) {
      const auto expected =
          static_cast<std::uint32_t>(last_sequence_ + 1U);
      const std::uint32_t delta = sequence_v1 - expected;
      if (delta != 0 && delta < 0x80000000U) {
        sequence_gaps_ += delta;
      } else if (delta != 0 && sequence_v1 != 0) {
        // A producer reconnect starts at zero. Other backwards jumps are invalid,
        // but must not underflow into a multi-billion-message gap.
        ++protocol_errors_;
      }
    }
    last_sequence_ = sequence_v1;
    have_sequence_ = true;
  }
  void add_imu(const ImuSample& sample) {
    std::lock_guard<std::mutex> lock(mutex_);
    ++imu_samples_;
    if (sample.payload_version == 2) {
      if (have_imu_sequence_) {
        const std::uint64_t expected = last_imu_sequence_ + 1U;
        const std::uint64_t delta = sample.sample_sequence - expected;
        if (delta != 0 && delta < (std::uint64_t{1} << 63U)) {
          imu_gaps_ += delta;
        } else if (delta != 0) {
          ++protocol_errors_;
        }
      }
      last_imu_sequence_ = sample.sample_sequence;
      have_imu_sequence_ = true;
    }
  }
  void add_vio() {
    std::lock_guard<std::mutex> lock(mutex_);
    ++vio_results_;
  }
  void add_image_group(const orbvi::usb::ImageGroup& group) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (have_last_image_group_id_) {
      const std::uint32_t expected = last_image_group_id_ + 1U;
      const std::uint32_t delta = group.group_id - expected;
      if (delta != 0 && delta < 0x80000000U) {
        image_group_gaps_ += delta;
      } else if (delta != 0) {
        ++protocol_errors_;
      }
    }
    last_image_group_id_ = group.group_id;
    have_last_image_group_id_ = true;
    ++complete_image_groups_;
    for (std::size_t camera_id = 0; camera_id < group.frames.size(); ++camera_id) {
      if ((group.camera_mask & (1U << camera_id)) == 0) continue;
      const auto& image = group.frames[camera_id].descriptor;
      auto& camera = cameras_.at(camera_id);
      if (camera.have_frame) {
        const std::uint32_t expected = camera.last_frame_id + 1U;
        const std::uint32_t delta = image.frame_id - expected;
        if (delta != 0 && delta < 0x80000000U) {
          camera.frame_gaps += delta;
        } else if (delta != 0) {
          ++protocol_errors_;
        }
      }
      camera.have_frame = true;
      camera.last_frame_id = image.frame_id;
      camera.width = image.width;
      camera.height = image.height;
      camera.format = image.pixel_format;
      camera.bytes += image.data_size;
      ++camera.frames;
    }
  }
  void add_image_group_crc_error(std::uint32_t camera_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (camera_id < cameras_.size()) ++cameras_.at(camera_id).crc_errors;
    ++bad_crc_groups_;
    ++protocol_errors_;
  }
  void add_incomplete_image_groups(std::uint64_t count) {
    std::lock_guard<std::mutex> lock(mutex_);
    incomplete_image_groups_ += count;
  }
  void add_image_queue_drop(std::uint64_t groups, std::uint64_t frames) {
    std::lock_guard<std::mutex> lock(mutex_);
    image_queue_group_drops_ += groups;
    queue_drops_ += frames;
  }
  void add_session_queue_flush(std::uint64_t groups, std::uint64_t frames) {
    std::lock_guard<std::mutex> lock(mutex_);
    session_flushed_groups_ += groups;
    queue_drops_ += frames;
  }
  void add_session_telemetry_flush(std::uint64_t messages) {
    std::lock_guard<std::mutex> lock(mutex_);
    session_flushed_telemetry_ += messages;
    queue_drops_ += messages;
  }
  void add_stale_session_group() {
    std::lock_guard<std::mutex> lock(mutex_);
    ++stale_session_groups_;
  }
  void add_consumer_discarded_group() {
    std::lock_guard<std::mutex> lock(mutex_);
    ++consumer_discarded_groups_;
  }
  void observe_image_queue(const orbvi::usb::ImageGroupQueueSnapshot& queue) {
    std::lock_guard<std::mutex> lock(mutex_);
    image_queue_high_water_groups_ =
        std::max(image_queue_high_water_groups_, queue.high_water_groups);
    image_queue_high_water_bytes_ =
        std::max(image_queue_high_water_bytes_, queue.high_water_bytes);
  }
  void observe_telemetry_queue(std::size_t depth) {
    std::lock_guard<std::mutex> lock(mutex_);
    telemetry_queue_high_water_ =
        std::max(telemetry_queue_high_water_, depth);
  }
  Snapshot snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    Snapshot result;
    result.usb_bytes = usb_bytes_;
    result.usb_transfers = usb_transfers_;
    if (first_usb_data_time_ && last_usb_data_time_) {
      result.usb_active_seconds = std::chrono::duration<double>(
          *last_usb_data_time_ - *first_usb_data_time_).count();
    }
    result.usb_timeouts = usb_timeouts_;
    result.usb_errors = usb_errors_;
    result.usb_open_errors = usb_open_errors_;
    result.usb_disconnects = usb_disconnects_;
    result.messages = messages_;
    result.sequence_gaps = sequence_gaps_;
    result.protocol_errors = protocol_errors_;
    result.queue_drops = queue_drops_;
    result.image_queue_group_drops = image_queue_group_drops_;
    result.session_flushed_groups = session_flushed_groups_;
    result.session_flushed_telemetry = session_flushed_telemetry_;
    result.stale_session_groups = stale_session_groups_;
    result.bad_crc_groups = bad_crc_groups_;
    result.imu_samples = imu_samples_;
    result.imu_gaps = imu_gaps_;
    result.vio_results = vio_results_;
    result.complete_image_groups = complete_image_groups_;
    result.incomplete_image_groups = incomplete_image_groups_;
    result.image_group_gaps = image_group_gaps_;
    result.consumer_discarded_groups = consumer_discarded_groups_;
    result.image_queue_high_water_groups = image_queue_high_water_groups_;
    result.image_queue_high_water_bytes = image_queue_high_water_bytes_;
    result.telemetry_queue_high_water = telemetry_queue_high_water_;
    result.cameras = cameras_;
    return result;
  }
  void reset_connection_state() {
    std::lock_guard<std::mutex> lock(mutex_);
    have_sequence_ = false;
    have_imu_sequence_ = false;
    have_last_image_group_id_ = false;
    for (auto& camera : cameras_) camera.have_frame = false;
  }
  void reset_producer_session_state() {
    std::lock_guard<std::mutex> lock(mutex_);
    have_imu_sequence_ = false;
    have_last_image_group_id_ = false;
    for (auto& camera : cameras_) camera.have_frame = false;
  }
  void end_connection() {
    std::lock_guard<std::mutex> lock(mutex_);
    have_sequence_ = false;
    have_imu_sequence_ = false;
    have_last_image_group_id_ = false;
    for (auto& camera : cameras_) camera.have_frame = false;
  }

 private:
  mutable std::mutex mutex_;
  std::uint64_t usb_bytes_ = 0;
  std::uint64_t usb_transfers_ = 0;
  std::optional<Clock::time_point> first_usb_data_time_;
  std::optional<Clock::time_point> last_usb_data_time_;
  std::uint64_t usb_timeouts_ = 0;
  std::uint64_t usb_errors_ = 0;
  std::uint64_t usb_open_errors_ = 0;
  std::uint64_t usb_disconnects_ = 0;
  std::uint64_t messages_ = 0;
  std::uint64_t sequence_gaps_ = 0;
  std::uint64_t protocol_errors_ = 0;
  std::uint64_t queue_drops_ = 0;
  std::uint64_t image_queue_group_drops_ = 0;
  std::uint64_t session_flushed_groups_ = 0;
  std::uint64_t session_flushed_telemetry_ = 0;
  std::uint64_t stale_session_groups_ = 0;
  std::uint64_t bad_crc_groups_ = 0;
  std::uint64_t imu_samples_ = 0;
  std::uint64_t imu_gaps_ = 0;
  std::uint64_t vio_results_ = 0;
  std::uint64_t complete_image_groups_ = 0;
  std::uint64_t incomplete_image_groups_ = 0;
  std::uint64_t image_group_gaps_ = 0;
  std::uint64_t consumer_discarded_groups_ = 0;
  std::size_t image_queue_high_water_groups_ = 0;
  std::size_t image_queue_high_water_bytes_ = 0;
  std::size_t telemetry_queue_high_water_ = 0;
  std::array<CameraStats, 4> cameras_{};
  std::uint64_t last_sequence_ = 0;
  std::uint64_t last_imu_sequence_ = 0;
  std::uint32_t last_image_group_id_ = 0;
  bool have_sequence_ = false;
  bool have_imu_sequence_ = false;
  bool have_last_image_group_id_ = false;
};

class WorkQueue {
 public:
  using Handler = std::function<void(Message&&)>;
  WorkQueue(std::size_t capacity, Handler handler, Statistics& statistics)
      : capacity_(capacity), handler_(std::move(handler)), statistics_(statistics),
        worker_(&WorkQueue::run, this) {}
  ~WorkQueue() { stop(); }

  WorkQueue(const WorkQueue&) = delete;
  WorkQueue& operator=(const WorkQueue&) = delete;

  void push(Message&& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stopping_) return;
    if (queue_.size() >= capacity_) {
      queue_.pop_front();
      statistics_.add_queue_drop();
    }
    queue_.push_back(std::move(message));
    statistics_.observe_telemetry_queue(queue_.size());
    condition_.notify_one();
  }

  void stop() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (stopping_) return;
      stopping_ = true;
      condition_.notify_all();
    }
    if (worker_.joinable()) worker_.join();
  }

  // A session marker is an application-level generation barrier. Remove
  // queued telemetry from the old session immediately; an item already popped
  // by the worker is still rejected by process_telemetry's session-ID check.
  std::uint64_t clear_for_new_session() {
    std::lock_guard<std::mutex> lock(mutex_);
    const std::uint64_t count = queue_.size();
    queue_.clear();
    return count;
  }

 private:
  void run() {
    for (;;) {
      Message message;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        condition_.wait(lock, [&] { return stopping_ || !queue_.empty(); });
        if (queue_.empty() && stopping_) return;
        message = std::move(queue_.front());
        queue_.pop_front();
      }
      try {
        handler_(std::move(message));
      } catch (...) {
        statistics_.add_protocol_error();
      }
    }
  }

  std::size_t capacity_;
  Handler handler_;
  Statistics& statistics_;
  std::mutex mutex_;
  std::condition_variable condition_;
  std::deque<Message> queue_;
  bool stopping_ = false;
  std::thread worker_;
};

class Dispatcher {
 public:
  Dispatcher(const Options& options, Statistics& statistics,
             std::function<void()> start_acknowledged = {})
      : statistics_(statistics),
        start_acknowledged_(std::move(start_acknowledged)),
        legacy_sequence_tracking_(
            options.protocol_mode == orbvi::usb::ProtocolMode::legacy_v1),
        discard_images_(options.discard_images),
        session_accepting_images_(legacy_sequence_tracking_),
        image_queue_(options.image_groups, options.image_queue_bytes),
        telemetry_queue_(options.telemetry_queue,
                         [this](Message&& message) { process_telemetry(std::move(message)); },
                         statistics),
        image_worker_(&Dispatcher::run_image_worker, this) {}

  ~Dispatcher() { stop(); }

  Dispatcher(const Dispatcher&) = delete;
  Dispatcher& operator=(const Dispatcher&) = delete;

  void dispatch(Message&& message) {
    statistics_.add_message_sequence(message.header.sequence,
                                     legacy_sequence_tracking_);
    switch (message.header.type) {
      case MessageType::image: {
        if (!session_accepting_images_) {
          statistics_.add_protocol_error();
          break;
        }
        const auto before = image_assembler_.metrics();
        std::optional<orbvi::usb::ImageGroup> complete_group;
        std::string error;
        const auto result = image_assembler_.accept_image(
            std::move(message), complete_group, error);
        const auto after = image_assembler_.metrics();
        statistics_.add_incomplete_image_groups(
            after.partial_groups_dropped - before.partial_groups_dropped);
        statistics_.add_protocol_error(
            (after.invalid_image_messages - before.invalid_image_messages) +
            (after.ordering_errors - before.ordering_errors));
        if (result != orbvi::usb::ImageGroupAcceptResult::complete) break;

        const auto frame_count =
            orbvi::usb::camera_count(complete_group->camera_mask);
        const auto push_result = image_queue_.push(std::move(*complete_group));
        statistics_.observe_image_queue(image_queue_.snapshot());
        if (push_result.evicted_groups != 0) {
          statistics_.add_image_queue_drop(push_result.evicted_groups,
                                           push_result.evicted_frames);
        }
        if (!push_result.accepted()) {
          statistics_.add_image_queue_drop(1, frame_count);
          if (push_result.status !=
              orbvi::usb::ImageGroupQueuePushStatus::rejected_stopped) {
            statistics_.add_protocol_error();
          }
        }
        break;
      }
      case MessageType::imu:
      case MessageType::vio:
        telemetry_queue_.push(std::move(message));
        break;
      default:
        if (message.header.type == MessageType::command) {
          orbvi::usb::ControlResponse response;
          std::string error;
          if (!orbvi::usb::decode_control_response_payload(
                  message.payload.data(), message.payload.size(), response,
                  error)) {
            statistics_.add_protocol_error();
          } else {
            std::cout << "USB control: command="
                      << orbvi::usb::to_string(response.opcode)
                      << " status=" << orbvi::usb::to_string(response.status)
                      << " state=" << orbvi::usb::to_string(response.state)
                      << " request=" << response.request_id << '\n';
            if (response.opcode == orbvi::usb::ControlOpcode::start &&
                (response.status == orbvi::usb::ControlStatus::accepted ||
                 response.status ==
                     orbvi::usb::ControlStatus::already_in_state) &&
                start_acknowledged_) {
              start_acknowledged_();
            }
          }
        } else {
          statistics_.add_protocol_error();
        }
        break;
    }
  }

  void on_session(const orbvi::usb::SessionEvent& event) {
    if (!event.changed) return;
    std::lock_guard<std::mutex> lock(image_session_mutex_);
    if (image_assembler_.has_partial_group()) {
      statistics_.add_incomplete_image_groups(1);
    }
    ++session_generation_;
    const auto flushed = image_queue_.clear_for_new_session();
    statistics_.add_session_queue_flush(flushed.groups, flushed.frames);
    statistics_.add_session_telemetry_flush(
        telemetry_queue_.clear_for_new_session());
    statistics_.reset_producer_session_state();
    active_session_id_ = event.session_id;
    try {
      const bool has_images =
          (event.info.capabilities & orbvi::usb::kSessionCapabilityImage) != 0;
      if (has_images) {
        image_assembler_.reset_session(session_generation_,
                                       event.info.camera_mask);
      } else {
        image_assembler_.reset_session(session_generation_);
      }
      session_accepting_images_ = has_images;
    } catch (const std::invalid_argument& exception) {
      image_assembler_.reset_session(session_generation_);
      session_accepting_images_ = false;
      statistics_.add_protocol_error();
      std::cerr << "invalid X5US session camera mask: " << exception.what()
                << '\n';
    }
  }

  void stop() {
    if (stopped_) return;
    stopped_ = true;
    if (image_assembler_.has_partial_group()) {
      statistics_.add_incomplete_image_groups(1);
      image_assembler_.reset_session(session_generation_);
    }
    image_queue_.stop();
    telemetry_queue_.stop();
    if (image_worker_.joinable()) image_worker_.join();
  }

 private:
  void run_image_worker() {
    orbvi::usb::ImageGroup group;
    while (image_queue_.wait_pop(group)) {
      std::uint32_t bad_camera_id = 4;
      const bool crc_valid =
          orbvi::usb::validate_image_group_data_crc(group, bad_camera_id);
      // CRC is deliberately outside this lock. The generation check after CRC
      // prevents a group popped before a session reset from being consumed.
      std::lock_guard<std::mutex> lock(image_session_mutex_);
      if (group.session_generation != session_generation_) {
        statistics_.add_stale_session_group();
        continue;
      }
      if (!crc_valid) {
        statistics_.add_image_group_crc_error(bad_camera_id);
        continue;
      }
      statistics_.add_image_group(group);
      if (discard_images_) statistics_.add_consumer_discarded_group();
    }
  }

  void process_telemetry(Message&& message) {
    if (message.header.type == MessageType::imu) {
      orbvi::usb::ImuSample sample;
      std::string error;
      const bool valid = orbvi::usb::decode_imu_payload(
          message.payload.data(), message.payload.size(), sample, error);
      std::lock_guard<std::mutex> lock(image_session_mutex_);
      if (!legacy_sequence_tracking_ &&
          message.header.session_id.bytes != active_session_id_.bytes) {
        return;
      }
      if (!valid) {
        statistics_.add_protocol_error();
        return;
      }
      statistics_.add_imu(sample);
    } else if (message.header.type == MessageType::vio) {
      const bool valid = message.payload.size() == 72 &&
                         orbvi::usb::load_le32(message.payload.data()) == 1;
      std::lock_guard<std::mutex> lock(image_session_mutex_);
      if (!legacy_sequence_tracking_ &&
          message.header.session_id.bytes != active_session_id_.bytes) {
        return;
      }
      if (!valid) {
        statistics_.add_protocol_error();
        return;
      }
      statistics_.add_vio();
    }
  }

  Statistics& statistics_;
  std::function<void()> start_acknowledged_;
  const bool legacy_sequence_tracking_;
  const bool discard_images_;
  bool session_accepting_images_ = false;
  orbvi::usb::ImageGroupAssembler image_assembler_;
  orbvi::usb::AtomicImageGroupQueue image_queue_;
  WorkQueue telemetry_queue_;
  std::mutex image_session_mutex_;
  std::uint64_t session_generation_ = 0;
  orbvi::usb::SessionId active_session_id_{};
  bool stopped_ = false;
  std::thread image_worker_;
};

struct InterfaceInfo {
  int number = -1;
  int alternate_setting = 0;
  std::uint8_t in_endpoint = 0;
  std::uint8_t out_endpoint = 0;
};

struct DeviceListDeleter {
  void operator()(libusb_device** devices) const noexcept {
    if (devices) libusb_free_device_list(devices, 1);
  }
};

bool find_x5_interface(libusb_device* device, InterfaceInfo& output,
                       std::string& error) {
  libusb_config_descriptor* raw = nullptr;
  const int result = libusb_get_active_config_descriptor(device, &raw);
  if (result != LIBUSB_SUCCESS) {
    error = std::string("cannot read active USB configuration: ") +
            libusb_error_name(result);
    return false;
  }
  std::unique_ptr<libusb_config_descriptor, decltype(&libusb_free_config_descriptor)>
      config(raw, &libusb_free_config_descriptor);
  for (std::uint8_t index = 0; index < config->bNumInterfaces; ++index) {
    const libusb_interface& interface = config->interface[index];
    for (int alt_index = 0; alt_index < interface.num_altsetting; ++alt_index) {
      const libusb_interface_descriptor& alt = interface.altsetting[alt_index];
      if (alt.bInterfaceClass != 0xff || alt.bInterfaceSubClass != 0x58 ||
          alt.bInterfaceProtocol != 0x35) {
        continue;
      }
      InterfaceInfo found;
      found.number = alt.bInterfaceNumber;
      found.alternate_setting = alt.bAlternateSetting;
      unsigned bulk_in_count = 0;
      unsigned bulk_out_count = 0;
      for (std::uint8_t endpoint_index = 0;
           endpoint_index < alt.bNumEndpoints; ++endpoint_index) {
        const libusb_endpoint_descriptor& endpoint = alt.endpoint[endpoint_index];
        if ((endpoint.bmAttributes & LIBUSB_TRANSFER_TYPE_MASK) !=
            LIBUSB_TRANSFER_TYPE_BULK) {
          continue;
        }
        if ((endpoint.bEndpointAddress & LIBUSB_ENDPOINT_DIR_MASK) ==
            LIBUSB_ENDPOINT_IN) {
          found.in_endpoint = endpoint.bEndpointAddress;
          ++bulk_in_count;
        } else {
          found.out_endpoint = endpoint.bEndpointAddress;
          ++bulk_out_count;
        }
      }
      if (bulk_in_count != 1 || bulk_out_count != 1) {
        error = "ff/58/35 must have exactly one Bulk IN and one Bulk OUT";
        return false;
      }
      if (found.alternate_setting != 0) {
        error = "ff/58/35 is not on alternate setting zero; refusing to change it";
        return false;
      }
      output = found;
      return true;
    }
  }
  error = "vendor interface ff/58/35 not found";
  return false;
}

const char* speed_name(int speed) {
  switch (speed) {
    case LIBUSB_SPEED_LOW: return "Low-Speed";
    case LIBUSB_SPEED_FULL: return "Full-Speed";
    case LIBUSB_SPEED_HIGH: return "High-Speed 480M";
    case LIBUSB_SPEED_SUPER: return "SuperSpeed 5000M";
    case LIBUSB_SPEED_SUPER_PLUS: return "SuperSpeedPlus";
    default: return "unknown";
  }
}

class UsbSession {
 public:
  UsbSession(libusb_context* context, const Options& options, Statistics& statistics,
             orbvi::usb::StreamParser& parser,
             orbvi::usb::RawStreamCapture* capture)
      : context_(context),
        options_(options),
        statistics_(statistics),
        parser_(parser),
        capture_(capture) {}
  ~UsbSession() { close(); }

  UsbSession(const UsbSession&) = delete;
  UsbSession& operator=(const UsbSession&) = delete;

  bool open(std::string& error) {
    libusb_device** devices = nullptr;
    const ssize_t count = libusb_get_device_list(context_, &devices);
    if (count < 0) {
      error = std::string("cannot enumerate USB devices: ") +
              libusb_error_name(static_cast<int>(count));
      return false;
    }
    std::unique_ptr<libusb_device*, DeviceListDeleter> list(devices);
    libusb_device* selected = nullptr;
    std::uint16_t selected_pid = 0;
    bool matched_vid_pid = false;
    std::string interface_error;
    for (const auto pid : options_.pids) {
      for (ssize_t index = 0; index < count && !selected; ++index) {
        libusb_device_descriptor descriptor{};
        if (libusb_get_device_descriptor(devices[index], &descriptor) !=
                LIBUSB_SUCCESS ||
            descriptor.idVendor != options_.vid || descriptor.idProduct != pid) {
          continue;
        }
        matched_vid_pid = true;
        InterfaceInfo candidate;
        std::string candidate_error;
        if (find_x5_interface(devices[index], candidate, candidate_error)) {
          selected = devices[index];
          selected_pid = pid;
          interface_ = candidate;
        } else {
          interface_error = candidate_error;
        }
      }
      if (selected) break;
    }
    if (!selected) {
      error = matched_vid_pid
                  ? "ORBVI VID:PID found but no usable ff/58/35 interface: " +
                        interface_error
                  : "ORBVI USB device not found";
      return false;
    }
    const int open_result = libusb_open(selected, &handle_);
    if (open_result != LIBUSB_SUCCESS) {
      error = std::string("cannot open ORBVI USB device: ") +
              libusb_error_name(open_result) +
              ". Check /dev/bus/usb permissions or run with sudo.";
      handle_ = nullptr;
      return false;
    }
    if (libusb_kernel_driver_active(handle_, interface_.number) == 1) {
      error = "ff/58/35 already has a kernel driver; refusing to detach it";
      close();
      return false;
    }
    const int claim_result = libusb_claim_interface(handle_, interface_.number);
    if (claim_result != LIBUSB_SUCCESS) {
      error = std::string("cannot claim ff/58/35 interface: ") +
              libusb_error_name(claim_result);
      close();
      return false;
    }
    claimed_ = true;
    speed_ = libusb_get_device_speed(selected);
    std::cout << "USB: " << speed_name(speed_) << " VID:PID=" << std::hex
              << std::setfill('0') << std::setw(4) << options_.vid << ':'
              << std::setw(4) << selected_pid << std::dec << std::setfill(' ')
              << " bus=" << static_cast<unsigned>(libusb_get_bus_number(selected))
              << " address=" << static_cast<unsigned>(libusb_get_device_address(selected))
              << " interface=" << interface_.number << " alt="
              << interface_.alternate_setting << " IN=0x" << std::hex
              << static_cast<unsigned>(interface_.in_endpoint) << " OUT=0x"
              << static_cast<unsigned>(interface_.out_endpoint) << std::dec
              << (options_.manage_stream ? " (X5UC enabled)\n"
                                         : " (OUT disabled)\n");
    if (speed_ != LIBUSB_SPEED_SUPER && speed_ != LIBUSB_SPEED_SUPER_PLUS) {
      error = std::string("device is not SuperSpeed: ") + speed_name(speed_);
      close();
      return false;
    }
    statistics_.reset_connection_state();
    parser_.reset();
    if (capture_) capture_->reset_input_alignment();
    if (!submit_transfers(error)) return false;
    if (options_.manage_stream) {
      control_request_id_ = orbvi::usb::next_control_request_id();
      if (!send_control(orbvi::usb::ControlOpcode::start, error)) {
        close();
        return false;
      }
      stream_requested_ = true;
      next_keepalive_ = Clock::now() +
                        std::chrono::milliseconds(options_.keepalive_ms);
    }
    return true;
  }

  bool run_until(Clock::time_point deadline) {
    disconnected_ = false;
    failed_ = false;
    stopping_ = false;
    auto next_statistics = Clock::now() +
                           std::chrono::milliseconds(options_.stats_interval_ms);
    Snapshot previous = statistics_.snapshot();
    auto previous_time = Clock::now();
    run_start_snapshot_ = previous;
    run_start_time_ = previous_time;
    ran_ = true;
    while (!g_interrupted && !disconnected_ && !failed_ &&
           !(capture_ && capture_->terminal()) && Clock::now() < deadline) {
      timeval timeout{0, 100000};
      const int result = libusb_handle_events_timeout_completed(context_, &timeout, nullptr);
      if (result != LIBUSB_SUCCESS && result != LIBUSB_ERROR_INTERRUPTED) {
        std::cerr << "libusb event error: " << libusb_error_name(result) << '\n';
        statistics_.add_usb_error();
        failed_ = true;
        break;
      }
      const auto now = Clock::now();
      if (stream_requested_ && now >= next_keepalive_) {
        std::string error;
        if (!send_control(orbvi::usb::ControlOpcode::keepalive, error)) {
          std::cerr << error << '\n';
          statistics_.add_usb_error();
          failed_ = true;
          break;
        }
        next_keepalive_ =
            now + std::chrono::milliseconds(options_.keepalive_ms);
      }
      if (now >= next_statistics) {
        const Snapshot current = statistics_.snapshot();
        print_statistics(current, previous, now - previous_time,
                         parser_.malformed_headers(), parser_.discarded_bytes(),
                         parser_.checksum_errors(), parser_.session_changes(),
                         parser_.inactive_session_records(),
                         parser_.sequence_errors(), parser_.sequence_gaps(),
                         parser_.mode(), parser_.buffered_bytes());
        previous = current;
        previous_time = now;
        next_statistics = now + std::chrono::milliseconds(options_.stats_interval_ms);
      }
    }
    return disconnected_ || failed_;
  }

  void print_final_statistics() const {
    if (!ran_) return;
    print_statistics(statistics_.snapshot(), run_start_snapshot_,
                     Clock::now() - run_start_time_, parser_.malformed_headers(),
                     parser_.discarded_bytes(), parser_.checksum_errors(),
                     parser_.session_changes(), parser_.inactive_session_records(),
                     parser_.sequence_errors(), parser_.sequence_gaps(),
                     parser_.mode(), parser_.buffered_bytes());
  }

  void close() {
    if (!handle_) return;
    if (stream_requested_ && !disconnected_) {
      std::string error;
      if (!send_control(orbvi::usb::ControlOpcode::stop, error)) {
        std::cerr << error << '\n';
        statistics_.add_usb_error();
      } else {
        const auto drain_deadline = Clock::now() + std::chrono::milliseconds(1500);
        while (Clock::now() < drain_deadline && active_transfers_ != 0) {
          timeval timeout{0, 50000};
          libusb_handle_events_timeout_completed(context_, &timeout, nullptr);
        }
      }
      stream_requested_ = false;
    }
    stopping_ = true;
    const auto cancel_all = [this](bool report_errors) {
      for (auto& slot : slots_) {
        if (!slot->submitted) continue;
        const int result = libusb_cancel_transfer(slot->transfer);
        if (result != LIBUSB_SUCCESS && result != LIBUSB_ERROR_NOT_FOUND &&
            report_errors) {
          std::cerr << "cannot cancel Bulk IN transfer safely: "
                    << libusb_error_name(result) << '\n';
          statistics_.add_usb_error();
        }
      }
    };
    cancel_all(true);
    // A submitted libusb transfer and its user_data must stay alive until its
    // callback reports cancellation/completion. Never free it on an event-loop
    // error; retrying is safer than a use-after-free.
    const auto drain_deadline = Clock::now() + std::chrono::seconds(5);
    auto next_cancel_retry = Clock::now() + std::chrono::milliseconds(500);
    bool reported_event_error = false;
    while (active_transfers_ > 0 && Clock::now() < drain_deadline) {
      timeval timeout{0, 100000};
      const int result = libusb_handle_events_timeout_completed(context_, &timeout, nullptr);
      if (result != LIBUSB_SUCCESS && result != LIBUSB_ERROR_INTERRUPTED) {
        if (!reported_event_error) {
          std::cerr << "libusb event error while draining cancelled transfers: "
                    << libusb_error_name(result) << '\n';
          statistics_.add_usb_error();
          reported_event_error = true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      if (Clock::now() >= next_cancel_retry) {
        cancel_all(false);
        next_cancel_retry = Clock::now() + std::chrono::milliseconds(500);
      }
    }
    if (active_transfers_ > 0) {
      std::cerr << "fatal: libusb did not retire cancelled transfers; exiting "
                   "without freeing in-flight user_data\n"
                << std::flush;
      std::_Exit(3);
    }
    for (auto& slot : slots_) {
      if (slot->transfer) libusb_free_transfer(slot->transfer);
    }
    slots_.clear();
    if (claimed_) libusb_release_interface(handle_, interface_.number);
    libusb_close(handle_);
    handle_ = nullptr;
    claimed_ = false;
    active_transfers_ = 0;
  }

 private:
  struct TransferSlot {
    UsbSession* owner = nullptr;
    libusb_transfer* transfer = nullptr;
    std::vector<unsigned char> buffer;
    bool submitted = false;
  };

  static void LIBUSB_CALL transfer_callback(libusb_transfer* transfer) {
    auto* slot = static_cast<TransferSlot*>(transfer->user_data);
    slot->owner->on_transfer(*slot);
  }

  bool send_control(orbvi::usb::ControlOpcode opcode, std::string& error) {
    orbvi::usb::ControlRequest request;
    request.opcode = opcode;
    request.request_id = control_request_id_;
    if (opcode == orbvi::usb::ControlOpcode::start) {
      request.camera_mask = 0x0f;
      request.flags = orbvi::usb::kControlProductionFlags;
      request.maximum_skew_ns = options_.maximum_skew_ns;
      request.lease_timeout_ms = options_.lease_timeout_ms;
    }
    return orbvi::usb::send_libusb_control_request(
        handle_, interface_.out_endpoint, request,
        options_.control_timeout_ms, error);
  }

  bool submit_transfers(std::string& error) {
    try {
      slots_.reserve(options_.transfers);
      for (unsigned index = 0; index < options_.transfers; ++index) {
        auto slot = std::make_unique<TransferSlot>();
        slot->owner = this;
        slot->buffer.resize(options_.transfer_size);
        slot->transfer = libusb_alloc_transfer(0);
        if (!slot->transfer) throw std::bad_alloc();
        libusb_fill_bulk_transfer(slot->transfer, handle_, interface_.in_endpoint,
                                  slot->buffer.data(),
                                  static_cast<int>(slot->buffer.size()),
                                  &UsbSession::transfer_callback, slot.get(),
                                  options_.transfer_timeout_ms);
        // Store ownership before submission. After libusb_submit_transfer()
        // succeeds no throwing container operation may invalidate user_data.
        slots_.push_back(std::move(slot));
        auto& submitted_slot = *slots_.back();
        const int result = libusb_submit_transfer(submitted_slot.transfer);
        if (result != LIBUSB_SUCCESS) {
          error = std::string("cannot submit Bulk IN transfer: ") +
                  libusb_error_name(result);
          close();
          return false;
        }
        submitted_slot.submitted = true;
        ++active_transfers_;
      }
    } catch (const std::exception& exception) {
      error = std::string("cannot allocate USB transfers: ") + exception.what();
      close();
      return false;
    }
    return true;
  }

  void on_transfer(TransferSlot& slot) {
    if (!slot.submitted) return;
    if ((slot.transfer->status == LIBUSB_TRANSFER_COMPLETED ||
         slot.transfer->status == LIBUSB_TRANSFER_TIMED_OUT) &&
        slot.transfer->actual_length > 0) {
      const auto actual_length =
          static_cast<std::size_t>(slot.transfer->actual_length);
      statistics_.add_usb_bytes(actual_length);
      if (capture_) capture_->feed(slot.buffer.data(), actual_length);
      try {
        parser_.feed(slot.buffer.data(), actual_length);
      } catch (const std::exception& exception) {
        std::cerr << "stream parser error: " << exception.what() << '\n';
        statistics_.add_protocol_error();
      }
    }
    switch (slot.transfer->status) {
      case LIBUSB_TRANSFER_COMPLETED:
        break;
      case LIBUSB_TRANSFER_TIMED_OUT:
        statistics_.add_timeout();
        break;
      case LIBUSB_TRANSFER_CANCELLED:
        break;
      case LIBUSB_TRANSFER_NO_DEVICE:
        if (!disconnected_) statistics_.add_usb_disconnect();
        disconnected_ = true;
        break;
      default:
        statistics_.add_usb_error();
        failed_ = true;
        break;
    }

    if (!stopping_ && !disconnected_ &&
        (slot.transfer->status == LIBUSB_TRANSFER_COMPLETED ||
         slot.transfer->status == LIBUSB_TRANSFER_TIMED_OUT)) {
      const int result = libusb_submit_transfer(slot.transfer);
      if (result == LIBUSB_SUCCESS) return;
      statistics_.add_usb_error();
      if (result == LIBUSB_ERROR_NO_DEVICE) disconnected_ = true;
      else failed_ = true;
    }
    slot.submitted = false;
    if (active_transfers_ > 0) --active_transfers_;
  }

  static void print_statistics(const Snapshot& current, const Snapshot& previous,
                               Clock::duration interval,
                               std::uint64_t malformed_headers,
                               std::uint64_t discarded_bytes,
                               std::uint64_t checksum_errors,
                               std::uint64_t session_changes,
                               std::uint64_t inactive_session_records,
                               std::uint64_t parser_sequence_errors,
                               std::uint64_t parser_sequence_gaps,
                               orbvi::usb::ProtocolMode protocol_mode,
                               std::size_t buffered_bytes) {
    const double seconds = std::chrono::duration<double>(interval).count();
    const double mbps = seconds > 0
                            ? static_cast<double>(current.usb_bytes - previous.usb_bytes) /
                                  seconds / 1000000.0
                            : 0.0;
    const std::uint64_t reported_sequence_gaps =
        protocol_mode == orbvi::usb::ProtocolMode::v2
            ? parser_sequence_gaps
            : current.sequence_gaps;
    std::cout << std::fixed << std::setprecision(1)
              << "Throughput: " << mbps << " MB/s"
              << " messages=" << current.messages
              << " seq_gaps=" << reported_sequence_gaps
              << " seq_errors=" << parser_sequence_errors
              << " IMU=" << current.imu_samples
              << " IMU_Hz="
              << (seconds > 0
                      ? static_cast<double>(current.imu_samples - previous.imu_samples) /
                            seconds
                      : 0.0)
              << " imu_gaps=" << current.imu_gaps
              << " VIO=" << current.vio_results
              << " groups=" << current.complete_image_groups
              << " group_gaps=" << current.image_group_gaps
              << " incomplete_groups=" << current.incomplete_image_groups
              << " protocol_errors=" << current.protocol_errors
              << " queue_drops=" << current.queue_drops
              << " image_queue_group_drops=" << current.image_queue_group_drops
              << " session_flushed_groups=" << current.session_flushed_groups
              << " session_flushed_telemetry="
              << current.session_flushed_telemetry
              << " stale_session_groups=" << current.stale_session_groups
              << " bad_crc_groups=" << current.bad_crc_groups
              << " usb_errors=" << current.usb_errors
              << " timeouts=" << current.usb_timeouts
              << " malformed_headers=" << malformed_headers
              << " checksum_errors=" << checksum_errors
              << " session_changes=" << session_changes
              << " inactive_session_records=" << inactive_session_records
              << " discarded_bytes=" << discarded_bytes
              << " parser_buffer=" << buffered_bytes << '\n';
    for (std::size_t camera_id = 0; camera_id < current.cameras.size(); ++camera_id) {
      const auto& camera = current.cameras[camera_id];
      if (!camera.have_frame) continue;
      std::cout << "Camera" << camera_id << ": " << camera.width << 'x'
                << camera.height << ' ' << orbvi::usb::to_string(camera.format)
                << " fps="
                << (seconds > 0
                        ? static_cast<double>(camera.frames -
                                              previous.cameras[camera_id].frames) /
                              seconds
                        : 0.0)
                << " frames=" << camera.frames << " gaps=" << camera.frame_gaps
                << " crc_errors=" << camera.crc_errors << '\n';
    }
  }

  libusb_context* context_ = nullptr;
  const Options& options_;
  Statistics& statistics_;
  orbvi::usb::StreamParser& parser_;
  orbvi::usb::RawStreamCapture* capture_ = nullptr;
  libusb_device_handle* handle_ = nullptr;
  InterfaceInfo interface_;
  std::vector<std::unique_ptr<TransferSlot>> slots_;
  std::size_t active_transfers_ = 0;
  int speed_ = LIBUSB_SPEED_UNKNOWN;
  bool claimed_ = false;
  bool stopping_ = false;
  bool disconnected_ = false;
  bool failed_ = false;
  bool ran_ = false;
  bool stream_requested_ = false;
  std::uint64_t control_request_id_ = 0;
  Clock::time_point next_keepalive_{};
  Snapshot run_start_snapshot_{};
  Clock::time_point run_start_time_{};
};

orbvi::usb::ReceiverSummary make_receiver_summary(
    const Snapshot& current, const ParserTotals& parser, const Options& options,
    Clock::duration wall_duration, int exit_status, bool interrupted) {
  orbvi::usb::ReceiverSummary result;
  result.usb_bytes = current.usb_bytes;
  result.usb_transfers = current.usb_transfers;
  result.active_seconds = current.usb_active_seconds;
  result.wall_seconds = std::chrono::duration<double>(wall_duration).count();
  result.messages = current.messages;
  result.complete_image_groups = current.complete_image_groups;
  for (std::size_t camera_id = 0; camera_id < current.cameras.size();
       ++camera_id) {
    result.cameras[camera_id].frames = current.cameras[camera_id].frames;
    result.cameras[camera_id].frame_gaps =
        current.cameras[camera_id].frame_gaps;
    result.cameras[camera_id].crc_errors =
        current.cameras[camera_id].crc_errors;
  }
  result.imu_samples = current.imu_samples;
  result.imu_gaps = current.imu_gaps;
  result.vio_results = current.vio_results;
  result.malformed_headers = parser.malformed_headers;
  result.parser_discarded_bytes = parser.discarded_bytes;
  result.checksum_errors = parser.checksum_errors;
  result.session_changes = parser.session_changes;
  result.inactive_session_records = parser.inactive_session_records;
  result.parser_sequence_errors = parser.sequence_errors;
  result.parser_sequence_gaps = parser.sequence_gaps;
  result.parser_buffered_bytes = parser.buffered_bytes;
  result.receiver_sequence_gaps = current.sequence_gaps;
  result.protocol_errors = current.protocol_errors;
  result.bad_crc_groups = current.bad_crc_groups;
  result.incomplete_image_groups = current.incomplete_image_groups;
  result.image_group_gaps = current.image_group_gaps;
  result.usb_errors = current.usb_errors;
  result.usb_open_errors = current.usb_open_errors;
  result.usb_disconnects = current.usb_disconnects;
  result.usb_timeouts = current.usb_timeouts;
  result.consumer_discarded_groups = current.consumer_discarded_groups;
  result.queue_drops = current.queue_drops;
  result.image_queue_group_drops = current.image_queue_group_drops;
  result.session_flushed_groups = current.session_flushed_groups;
  result.session_flushed_telemetry = current.session_flushed_telemetry;
  result.stale_session_groups = current.stale_session_groups;
  result.image_queue_high_water_groups =
      current.image_queue_high_water_groups;
  result.image_queue_high_water_bytes = current.image_queue_high_water_bytes;
  result.telemetry_queue_high_water = current.telemetry_queue_high_water;
  result.discard_images = options.discard_images;
  result.interrupted = interrupted;
  result.exit_status = exit_status;
  return result;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const Options options = parse_options(argc, argv);
    struct sigaction action {};
    action.sa_handler = interrupt_handler;
    sigemptyset(&action.sa_mask);
    sigaction(SIGINT, &action, nullptr);
    sigaction(SIGTERM, &action, nullptr);

    libusb_context* raw_context = nullptr;
    const int init_result = libusb_init(&raw_context);
    if (init_result != LIBUSB_SUCCESS) {
      throw std::runtime_error(std::string("libusb_init failed: ") +
                               libusb_error_name(init_result));
    }
    std::unique_ptr<libusb_context, decltype(&libusb_exit)>
        context(raw_context, &libusb_exit);

    std::unique_ptr<orbvi::usb::RawStreamCapture> capture;
    if (!options.capture_stream_path.empty()) {
      orbvi::usb::RawStreamCaptureOptions capture_options;
      capture_options.path = options.capture_stream_path;
      capture_options.maximum_bytes = options.capture_maximum_bytes;
      capture_options.complete_on_finish = options.capture_until_stop;
      try {
        capture =
            std::make_unique<orbvi::usb::RawStreamCapture>(capture_options);
      } catch (const std::exception& exception) {
        throw std::runtime_error(std::string("capture FAIL: ") +
                                 exception.what());
      }
      std::cout << "Raw capture: path=" << options.capture_stream_path
                << " mode="
                << (options.capture_until_stop ? "until-stop" : "byte-limit")
                << " threshold_bytes=" << options.capture_maximum_bytes
                << " queue_capacity_bytes="
                << capture_options.queue_capacity_bytes << '\n';
    }

    Statistics statistics;
    ParserTotals parser_totals;
    const auto start = Clock::now();
    const auto deadline = options.duration_seconds == 0
                              ? Clock::time_point::max()
                              : start + std::chrono::seconds(options.duration_seconds);
    bool opened_once = false;
    int final_status = 0;
    std::cout << "Protocol: "
              << (options.protocol_mode == orbvi::usb::ProtocolMode::v2
                      ? "X5US v2 (COBS/session framing)"
                      : "X5US v1 legacy")
              << '\n';
    std::cout << "Image consumer: "
              << (options.discard_images
                      ? "discard after CRC/continuity validation"
                      : "validation sink")
              << '\n';
    while (!g_interrupted && Clock::now() < deadline &&
           !(capture && capture->terminal())) {
      // Per-connection dispatcher/parser lifetime prevents queued messages from
      // an old producer generation being mixed into a reconnected session.
      orbvi::usb::StreamParser* parser_pointer = nullptr;
      Dispatcher dispatcher(options, statistics, [&parser_pointer] {
        if (parser_pointer) parser_pointer->clear_statistics();
      });
      orbvi::usb::StreamParser parser(
          [&](Message&& message) { dispatcher.dispatch(std::move(message)); },
          options.protocol_mode,
          [&](const orbvi::usb::SessionEvent& event) {
            dispatcher.on_session(event);
          },
          true);
      parser_pointer = &parser;
      UsbSession session(context.get(), options, statistics, parser,
                         capture.get());
      std::string error;
      if (!session.open(error)) {
        std::cerr << error << '\n';
        statistics.add_usb_open_error();
        final_status = 1;
        dispatcher.stop();
        statistics.end_connection();
        if (!options.reconnect) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(options.reconnect_ms));
        continue;
      }
      opened_once = true;
      final_status = 0;
      const bool needs_reconnect = session.run_until(deadline);
      session.close();
      dispatcher.stop();
      parser_totals.add(parser);
      statistics.end_connection();
      session.print_final_statistics();
      if (capture && capture->terminal()) {
        const auto capture_state = capture->snapshot();
        final_status = capture_state.failed ? 1 : 0;
        break;
      }
      if (needs_reconnect) final_status = 1;
      if (!needs_reconnect || !options.reconnect) break;
      std::cerr << "ORBVI session ended; waiting for the same VID:PID to return\n";
      std::this_thread::sleep_for(std::chrono::milliseconds(options.reconnect_ms));
    }
    if (!opened_once && final_status == 0) final_status = 1;
    if (capture) {
      const bool capture_ok = capture->finish();
      const auto state = capture->snapshot();
      std::cout << "Capture: path=" << options.capture_stream_path
                << " bytes=" << state.written_bytes
                << " accepted_bytes=" << state.accepted_bytes
                << " requested_bytes=" << state.maximum_bytes
                << " queue_high_water_bytes="
                << state.queue_high_water_bytes
                << " start_boundary="
                << (state.start_boundary_seen ? "yes" : "no")
                << " target_boundary="
                << (state.target_boundary_reached ? "yes" : "no")
                << " completed_on_finish="
                << (state.completed_on_finish ? "yes" : "no")
                << " discarded_partial_bytes="
                << state.discarded_partial_bytes
                << " complete=" << (state.complete ? "yes" : "no")
                << " status=" << (capture_ok ? "PASS" : "FAIL");
      if (!state.error.empty()) std::cout << " error=" << state.error;
      std::cout << '\n';
      if (!capture_ok) final_status = 1;
    }
    int exit_status = g_interrupted ? 130 : final_status;
    auto summary = make_receiver_summary(
        statistics.snapshot(), parser_totals, options, Clock::now() - start,
        exit_status, g_interrupted != 0);
    if (exit_status == 0 &&
        orbvi::usb::receiver_summary_has_integrity_errors(summary)) {
      exit_status = 1;
      summary.exit_status = exit_status;
    }
    std::cout << orbvi::usb::format_receiver_summary(summary) << '\n';
    return exit_status;
  } catch (const std::exception& exception) {
    std::cerr << "orbvi_usb_receive: " << exception.what() << '\n';
    return 2;
  }
}
