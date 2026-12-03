#pragma once

#include "orbvi_usb/board/async_publisher.hpp"
#include "orbvi_usb/board/thread_runtime.hpp"
#include "orbvi_usb/board/types.hpp"
#include "orbvi_usb/raw8_uvc.hpp"

#include <chrono>
#include <array>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace orbvi::usb::board {

struct Raw8UvcPublisherOptions {
  std::string socket_path = "/run/x5-usb-gadget/raw8.sock";
  std::size_t queue_groups = 4;
  std::size_t queue_bytes = 64U * 1024U * 1024U;
  std::chrono::milliseconds reconnect_interval{250};
  std::chrono::milliseconds send_timeout{1000};
  std::uint64_t boot_id = 0;
  std::array<std::uint8_t, 16> session_id{};
  std::uint16_t hardware_version = 0;
  std::uint16_t firmware_version = 0;
  Raw8UvcTimeDomain time_domain = Raw8UvcTimeDomain::board_monotonic_raw;
  bool hardware_synchronized = true;
  ThreadAffinityProfile thread_affinity_profile =
      ThreadAffinityProfile::none;
};

struct Raw8UvcPublisherMetrics {
  std::uint64_t groups_accepted = 0;
  std::uint64_t groups_encoded = 0;
  std::uint64_t groups_sent = 0;
  std::uint64_t groups_evicted = 0;
  std::uint64_t groups_shutdown_dropped = 0;
  std::uint64_t encoding_errors = 0;
  std::uint64_t transport_errors = 0;
  std::uint64_t connections = 0;
  std::uint64_t reconnects = 0;
  std::uint64_t bytes_sent = 0;
  std::uint64_t queue_groups_high_water = 0;
  std::uint64_t queue_bytes_high_water = 0;
  std::uint64_t encode_wall_nanoseconds = 0;
  std::uint64_t encode_max_nanoseconds = 0;
  std::uint64_t send_wall_nanoseconds = 0;
  std::uint64_t send_max_nanoseconds = 0;
  bool first_sent_group_valid = false;
  std::uint32_t first_sent_group = 0;
  std::uint32_t last_sent_group = 0;
  bool first_evicted_group_valid = false;
  std::uint32_t first_evicted_group = 0;
  std::uint32_t last_evicted_group = 0;
};

// Asynchronous whole-group publisher for the scheme-book UVC path. Camera
// capture only moves owned groups into this bounded queue. A persistent worker
// pool performs RAW10->RAW8/rotation/interleave, and one ordered writer sends
// complete framed payloads to the separate UVC userspace daemon.
class Raw8UvcPublisher {
 public:
  explicit Raw8UvcPublisher(Raw8UvcPublisherOptions options,
                            ByteStreamFactory stream_factory = {});
  ~Raw8UvcPublisher();
  Raw8UvcPublisher(const Raw8UvcPublisher&) = delete;
  Raw8UvcPublisher& operator=(const Raw8UvcPublisher&) = delete;

  void start();
  void stop();
  bool enqueue(RawFrameGroup&& group);
  [[nodiscard]] bool drain_for(std::chrono::milliseconds timeout);
  [[nodiscard]] Raw8UvcPublisherMetrics metrics() const;
  [[nodiscard]] std::string last_error() const;

 private:
  void run() noexcept;

  Raw8UvcPublisherOptions options_;
  ByteStreamFactory stream_factory_;
  mutable std::mutex mutex_;
  std::condition_variable changed_;
  std::condition_variable drained_;
  std::deque<RawFrameGroup> queue_;
  std::size_t queue_bytes_ = 0;
  Raw8UvcPublisherMetrics metrics_;
  std::string last_error_;
  bool started_ = false;
  bool stopping_ = false;
  bool fatal_ = false;
  bool in_flight_ = false;
  std::thread worker_;
};

}  // namespace orbvi::usb::board
