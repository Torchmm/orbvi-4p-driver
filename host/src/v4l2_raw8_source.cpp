#include "orbvi_usb/v4l2_raw8_source.hpp"

#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <stdexcept>
#include <utility>

namespace orbvi::usb {
namespace {

std::uint64_t steady_ns() noexcept {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

int xioctl(int fd, unsigned long request, void* argument) noexcept {
  int status = 0;
  do {
    status = ::ioctl(fd, request, argument);
  } while (status < 0 && errno == EINTR);
  return status;
}

std::string system_error(const char* operation) {
  return std::string(operation) + ": " + std::strerror(errno);
}

struct Mapping {
  void* address = MAP_FAILED;
  std::size_t length = 0;
};

class CaptureSession {
 public:
  CaptureSession(const V4l2Raw8SourceOptions& options,
                 const std::atomic<bool>& stopping)
      : options_(options), stopping_(stopping) {}

  ~CaptureSession() { close(); }

  void open() {
    fd_ = ::open(options_.device.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) throw std::runtime_error(system_error("open V4L2"));

    v4l2_capability capability{};
    if (xioctl(fd_, VIDIOC_QUERYCAP, &capability) < 0) {
      throw std::runtime_error(system_error("VIDIOC_QUERYCAP"));
    }
    const std::uint32_t caps = capability.device_caps != 0
                                   ? capability.device_caps
                                   : capability.capabilities;
    if ((caps & V4L2_CAP_VIDEO_CAPTURE) == 0 ||
        (caps & V4L2_CAP_STREAMING) == 0) {
      throw std::runtime_error(
          "V4L2 node lacks VIDEO_CAPTURE or STREAMING capability");
    }

    v4l2_format format{};
    format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    format.fmt.pix.width = kRaw8UvcWidth;
    format.fmt.pix.height = kRaw8UvcHeight;
    format.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
    format.fmt.pix.field = V4L2_FIELD_NONE;
    format.fmt.pix.bytesperline = kRaw8UvcRowBytes;
    format.fmt.pix.sizeimage = kRaw8UvcFrameBytes;
    if (xioctl(fd_, VIDIOC_S_FMT, &format) < 0) {
      throw std::runtime_error(system_error("VIDIOC_S_FMT"));
    }
    if (format.fmt.pix.width != kRaw8UvcWidth ||
        format.fmt.pix.height != kRaw8UvcHeight ||
        format.fmt.pix.pixelformat != V4L2_PIX_FMT_YUYV ||
        format.fmt.pix.sizeimage < kRaw8UvcFrameBytes) {
      throw std::runtime_error(
          "V4L2 driver did not accept ORBVI 2560x1089 YUYV container");
    }

    v4l2_streamparm parameters{};
    parameters.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    parameters.parm.capture.timeperframe.numerator = 1;
    parameters.parm.capture.timeperframe.denominator = 30;
    if (xioctl(fd_, VIDIOC_S_PARM, &parameters) < 0) {
      throw std::runtime_error(system_error("VIDIOC_S_PARM"));
    }

    v4l2_requestbuffers request{};
    request.count = options_.buffers;
    request.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    request.memory = V4L2_MEMORY_MMAP;
    if (xioctl(fd_, VIDIOC_REQBUFS, &request) < 0 || request.count < 2) {
      throw std::runtime_error(system_error("VIDIOC_REQBUFS"));
    }
    mappings_.resize(request.count);
    for (unsigned index = 0; index < request.count; ++index) {
      v4l2_buffer buffer{};
      buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      buffer.memory = V4L2_MEMORY_MMAP;
      buffer.index = index;
      if (xioctl(fd_, VIDIOC_QUERYBUF, &buffer) < 0) {
        throw std::runtime_error(system_error("VIDIOC_QUERYBUF"));
      }
      void* address = ::mmap(nullptr, buffer.length, PROT_READ | PROT_WRITE,
                             MAP_SHARED, fd_, buffer.m.offset);
      if (address == MAP_FAILED) {
        throw std::runtime_error(system_error("mmap V4L2"));
      }
      mappings_[index] = {address, buffer.length};
      if (xioctl(fd_, VIDIOC_QBUF, &buffer) < 0) {
        throw std::runtime_error(system_error("VIDIOC_QBUF"));
      }
    }
    v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (xioctl(fd_, VIDIOC_STREAMON, &type) < 0) {
      throw std::runtime_error(system_error("VIDIOC_STREAMON"));
    }
    streaming_ = true;
  }

  bool next(const std::function<bool(const std::uint8_t*, std::size_t)>& fn) {
    pollfd descriptor{fd_, POLLIN | POLLERR | POLLHUP, 0};
    const int status = ::poll(&descriptor, 1,
                              static_cast<int>(options_.poll_timeout.count()));
    if (status < 0) {
      if (errno == EINTR) return true;
      throw std::runtime_error(system_error("poll V4L2"));
    }
    if (status == 0) return true;
    if ((descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
      throw std::runtime_error("V4L2 device disconnected");
    }
    v4l2_buffer buffer{};
    buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buffer.memory = V4L2_MEMORY_MMAP;
    if (xioctl(fd_, VIDIOC_DQBUF, &buffer) < 0) {
      if (errno == EAGAIN) return true;
      throw std::runtime_error(system_error("VIDIOC_DQBUF"));
    }
    if (buffer.index >= mappings_.size() ||
        buffer.bytesused > mappings_[buffer.index].length) {
      throw std::runtime_error("invalid V4L2 buffer index or byte count");
    }
    const bool keep_running = fn(
        static_cast<const std::uint8_t*>(mappings_[buffer.index].address),
        buffer.bytesused);
    if (xioctl(fd_, VIDIOC_QBUF, &buffer) < 0) {
      throw std::runtime_error(system_error("VIDIOC_QBUF"));
    }
    return keep_running;
  }

 private:
  void close() noexcept {
    if (fd_ >= 0 && streaming_) {
      v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      (void)xioctl(fd_, VIDIOC_STREAMOFF, &type);
      streaming_ = false;
    }
    for (auto& mapping : mappings_) {
      if (mapping.address != MAP_FAILED) {
        ::munmap(mapping.address, mapping.length);
        mapping.address = MAP_FAILED;
      }
    }
    mappings_.clear();
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  const V4l2Raw8SourceOptions& options_;
  const std::atomic<bool>& stopping_;
  int fd_ = -1;
  bool streaming_ = false;
  std::vector<Mapping> mappings_;
};

}  // namespace

V4l2Raw8Source::V4l2Raw8Source(
    V4l2Raw8SourceOptions options, V4l2Raw8FrameCallback frame_callback,
    V4l2Raw8ConnectionCallback connection_callback)
    : options_(std::move(options)),
      frame_callback_(std::move(frame_callback)),
      connection_callback_(std::move(connection_callback)) {
  if (options_.device.empty() || options_.buffers < 2 ||
      options_.buffers > 64 || options_.poll_timeout.count() <= 0 ||
      options_.reconnect_interval.count() <= 0 || !frame_callback_) {
    throw std::invalid_argument("invalid V4L2 RAW8 source options");
  }
}

V4l2Raw8Source::~V4l2Raw8Source() { stop(); }

void V4l2Raw8Source::start() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (started_) return;
  started_ = true;
  stopping_.store(false);
  worker_ = std::thread([this] { run(); });
}

void V4l2Raw8Source::stop() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!started_) return;
    stopping_.store(true);
  }
  if (worker_.joinable()) worker_.join();
  std::lock_guard<std::mutex> lock(mutex_);
  started_ = false;
  metrics_.connected = false;
}

void V4l2Raw8Source::reset_sequence_tracking() noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  metrics_.last_sequence_valid = false;
  metrics_.last_sequence = 0;
  metrics_.last_boot_id_valid = false;
  metrics_.last_boot_id = 0;
}

V4l2Raw8SourceMetrics V4l2Raw8Source::metrics() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return metrics_;
}

void V4l2Raw8Source::run() noexcept {
  while (!stopping_.load()) {
    try {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        ++metrics_.connection_attempts;
      }
      CaptureSession session(options_, stopping_);
      session.open();
      {
        std::lock_guard<std::mutex> lock(mutex_);
        metrics_.connected = true;
        ++metrics_.connections;
        metrics_.last_error.clear();
      }
      if (connection_callback_) {
        connection_callback_(true, options_.device);
      }
      while (!stopping_.load() && session.next([this](const std::uint8_t* data,
                                                       std::size_t size) {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          ++metrics_.frames_dequeued;
          metrics_.bytes += size;
          if (size == 0) {
            ++metrics_.empty_frames;
            return !stopping_.load();
          }
        }
        V4l2Raw8Frame frame;
        frame.host_receive_steady_ns = steady_ns();
        std::string error;
        if (size != kRaw8UvcFrameBytes ||
            !decode_raw8_uvc_metadata(data + kRaw8UvcImageBytes,
                                      kRaw8UvcRowBytes, frame.metadata,
                                      error) ||
            !deinterleave_raw8_uvc_frame(data, size, frame.planes, error)) {
          std::lock_guard<std::mutex> lock(mutex_);
          // UVC starts before the USB START request has launched Producer.
          // The X5 gadget can therefore complete full-size zero/stale buffers
          // during pre-roll.  Discard them transparently only until the first
          // validated metadata row of this session.  Once real data has begun,
          // the same condition remains a strict integrity error.
          if (!metrics_.last_sequence_valid) {
            ++metrics_.startup_discarded_frames;
          } else {
            ++metrics_.malformed_frames;
            metrics_.last_error = std::move(error);
          }
          return !stopping_.load();
        }
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (!metrics_.last_boot_id_valid ||
              metrics_.last_boot_id != frame.metadata.boot_id) {
            metrics_.last_boot_id_valid = true;
            metrics_.last_boot_id = frame.metadata.boot_id;
            metrics_.last_sequence_valid = false;
          }
          if (metrics_.last_sequence_valid) {
            if (frame.metadata.group_sequence > metrics_.last_sequence + 1U) {
              metrics_.sequence_gaps +=
                  frame.metadata.group_sequence - metrics_.last_sequence - 1U;
            } else if (frame.metadata.group_sequence <=
                       metrics_.last_sequence) {
              ++metrics_.sequence_regressions;
            }
          }
          metrics_.last_sequence_valid = true;
          metrics_.last_sequence = frame.metadata.group_sequence;
        }
        const bool accepted = frame_callback_(std::move(frame));
        std::lock_guard<std::mutex> lock(mutex_);
        if (accepted) {
          ++metrics_.frames_delivered;
        } else {
          ++metrics_.callback_rejections;
        }
        return accepted && !stopping_.load();
      })) {
      }
    } catch (const std::exception& exception) {
      std::lock_guard<std::mutex> lock(mutex_);
      metrics_.last_error = exception.what();
    } catch (...) {
      std::lock_guard<std::mutex> lock(mutex_);
      metrics_.last_error = "unknown V4L2 RAW8 source error";
    }
    bool notify = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      notify = metrics_.connected;
      metrics_.connected = false;
      if (!stopping_.load()) ++metrics_.reconnects;
    }
    if (notify && connection_callback_) {
      connection_callback_(false, metrics().last_error);
    }
    const auto deadline =
        std::chrono::steady_clock::now() + options_.reconnect_interval;
    while (!stopping_.load() && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
}

}  // namespace orbvi::usb
