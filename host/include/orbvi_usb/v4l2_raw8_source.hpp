#pragma once

#include "orbvi_usb/raw8_uvc.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace orbvi::usb {

struct V4l2Raw8Frame {
  Raw8UvcMetadata metadata;
  std::array<std::vector<std::uint8_t>, 4> planes;
  std::uint64_t host_receive_steady_ns = 0;
};

struct V4l2Raw8SourceOptions {
  std::string device = "/dev/video0";
  unsigned buffers = 6;
  std::chrono::milliseconds poll_timeout{250};
  std::chrono::milliseconds reconnect_interval{1000};
};

struct V4l2Raw8SourceMetrics {
  std::uint64_t connection_attempts = 0;
  std::uint64_t connections = 0;
  std::uint64_t reconnects = 0;
  std::uint64_t frames_dequeued = 0;
  std::uint64_t frames_delivered = 0;
  std::uint64_t empty_frames = 0;
  // Some UVC gadget/host-controller combinations complete a few full-size,
  // zero-filled buffers after STREAMON but before the Producer has queued its
  // first real frame.  These are explicit pre-roll discards, not data frames.
  std::uint64_t startup_discarded_frames = 0;
  std::uint64_t malformed_frames = 0;
  std::uint64_t callback_rejections = 0;
  std::uint64_t sequence_gaps = 0;
  std::uint64_t sequence_regressions = 0;
  std::uint64_t bytes = 0;
  bool connected = false;
  bool last_sequence_valid = false;
  std::uint64_t last_sequence = 0;
  bool last_boot_id_valid = false;
  std::uint64_t last_boot_id = 0;
  std::string last_error;
};

using V4l2Raw8FrameCallback = std::function<bool(V4l2Raw8Frame&&)>;
using V4l2Raw8ConnectionCallback =
    std::function<void(bool connected, const std::string& detail)>;

// Reconnecting V4L2 capture source for the ORBVI RAW8 UVC profile. It requires
// the exact YUYV-declared 2560x1089 format, validates metadata CRC32C and
// deinterleaves only complete frames. It never interprets the byte container
// as YUV color.
class V4l2Raw8Source {
 public:
  V4l2Raw8Source(V4l2Raw8SourceOptions options,
                 V4l2Raw8FrameCallback frame_callback,
                 V4l2Raw8ConnectionCallback connection_callback = {});
  ~V4l2Raw8Source();
  V4l2Raw8Source(const V4l2Raw8Source&) = delete;
  V4l2Raw8Source& operator=(const V4l2Raw8Source&) = delete;

  void start();
  void stop();
  // Starts a new Producer session without erasing lifetime error counters.
  // The Linux boot_id can remain constant across Producer restarts, while the
  // group sequence legitimately restarts from zero.
  void reset_sequence_tracking() noexcept;
  [[nodiscard]] V4l2Raw8SourceMetrics metrics() const;

 private:
  void run() noexcept;

  V4l2Raw8SourceOptions options_;
  V4l2Raw8FrameCallback frame_callback_;
  V4l2Raw8ConnectionCallback connection_callback_;
  mutable std::mutex mutex_;
  V4l2Raw8SourceMetrics metrics_;
  std::atomic<bool> stopping_{false};
  bool started_ = false;
  std::thread worker_;
};

}  // namespace orbvi::usb
