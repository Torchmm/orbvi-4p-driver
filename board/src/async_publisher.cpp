#include "orbvi_usb/board/async_publisher.hpp"

#include "orbvi_usb/board/parallel_image_processor.hpp"
#include "orbvi_usb/board/wire_encoder.hpp"
#include "orbvi_usb/protocol.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <exception>
#include <fcntl.h>
#include <limits>
#include <memory>
#include <poll.h>
#include <stdexcept>
#include <sys/random.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/uio.h>
#include <unistd.h>
#include <utility>
#include <vector>

namespace orbvi::usb::board {
namespace {

class FunctionFsInStream final : public ByteStream {
 public:
  explicit FunctionFsInStream(std::string endpoint_path)
      : endpoint_path_(std::move(endpoint_path)) {}
  ~FunctionFsInStream() override { close(); }

  bool connect(const std::string&, std::string& error) override {
    close();
    if (endpoint_path_.empty()) {
      error = "FunctionFS IN endpoint path is empty";
      return false;
    }
    fd_ = ::open(endpoint_path_.c_str(), O_WRONLY | O_CLOEXEC);
    if (fd_ < 0) {
      error = "open(" + endpoint_path_ + "): " + std::strerror(errno);
      return false;
    }
    error.clear();
    return true;
  }

  bool write_all(const std::uint8_t* data, std::size_t size,
                 std::string& error) override {
    if (fd_ < 0 || (size != 0 && !data)) {
      error = "invalid FunctionFS IN write";
      return false;
    }
    constexpr std::size_t kMaximumRequestBytes = 1024U * 1024U;
    std::size_t offset = 0;
    while (offset < size) {
      const std::size_t requested =
          std::min(kMaximumRequestBytes, size - offset);
      ++write_metrics_.send_syscalls;
      const ssize_t count = ::write(fd_, data + offset, requested);
      if (count > 0) {
        const auto accepted = static_cast<std::size_t>(count);
        write_metrics_.bytes += accepted;
        if (accepted < requested) ++write_metrics_.partial_writes;
        offset += accepted;
        continue;
      }
      if (count < 0 && errno == EINTR) continue;
      if (count == 0) errno = EIO;
      error = "write(" + endpoint_path_ + "): " + std::strerror(errno);
      return false;
    }
    error.clear();
    return true;
  }

  ByteStreamWriteMetrics take_write_metrics() noexcept override {
    const auto result = write_metrics_;
    write_metrics_ = {};
    return result;
  }

  void close() noexcept override {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
  }

 private:
  std::string endpoint_path_;
  int fd_ = -1;
  ByteStreamWriteMetrics write_metrics_;
};

class UnixByteStream final : public ByteStream {
 public:
  UnixByteStream(std::chrono::milliseconds timeout, SocketIoMode io_mode,
                 int inherited_fd = -1)
      : inherited_fd_(inherited_fd), timeout_(timeout), io_mode_(io_mode) {
    const long configured = ::sysconf(_SC_IOV_MAX);
    maximum_vectors_ = configured > 0 ? static_cast<std::size_t>(configured)
                                      : 1024U;
  }
  ~UnixByteStream() override { close(); }

  bool connect(const std::string& path, std::string& error) override {
    close();
    if (inherited_fd_ >= 0) {
      fd_ = ::fcntl(inherited_fd_, F_DUPFD_CLOEXEC, 3);
      if (fd_ < 0) {
        error = std::string("dup(inherited bulk.sock): ") +
                std::strerror(errno);
        return false;
      }
      int type = 0;
      socklen_t type_size = sizeof(type);
      sockaddr_storage peer{};
      socklen_t peer_size = sizeof(peer);
      if (::getsockopt(fd_, SOL_SOCKET, SO_TYPE, &type, &type_size) < 0 ||
          type != SOCK_STREAM ||
          ::getpeername(fd_, reinterpret_cast<sockaddr*>(&peer), &peer_size) <
              0 ||
          peer.ss_family != AF_UNIX) {
        error = "inherited descriptor is not a connected AF_UNIX stream";
        close();
        return false;
      }
      return finish_connect(error);
    }
    if (path.empty() || path.size() >= sizeof(sockaddr_un::sun_path)) {
      error = "Unix socket path is empty or too long";
      return false;
    }
    fd_ = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (fd_ < 0) {
      error = std::string("socket(AF_UNIX): ") + std::strerror(errno);
      return false;
    }
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    std::memcpy(address.sun_path, path.c_str(), path.size() + 1);
    int result = ::connect(fd_, reinterpret_cast<sockaddr*>(&address),
                           sizeof(address));
    if (result < 0 && errno == EINPROGRESS) {
      pollfd descriptor{fd_, POLLOUT, 0};
      do {
        result = ::poll(&descriptor, 1, static_cast<int>(timeout_.count()));
      } while (result < 0 && errno == EINTR);
      if (result > 0) {
        int socket_error = 0;
        socklen_t length = sizeof(socket_error);
        if (::getsockopt(fd_, SOL_SOCKET, SO_ERROR, &socket_error, &length) < 0) {
          socket_error = errno;
        }
        if (socket_error == 0) {
          return finish_connect(error);
        }
        errno = socket_error;
      } else if (result == 0) {
        errno = ETIMEDOUT;
      }
    } else if (result == 0) {
      return finish_connect(error);
    }
    error = std::string("connect(") + path + "): " + std::strerror(errno);
    close();
    return false;
  }

  bool write_all(const std::uint8_t* data, std::size_t size,
                 std::string& error) override {
    const ByteSlice slice{data, size};
    std::size_t completed_slices = 0;
    return write_many(&slice, 1, completed_slices, error);
  }

  bool write_many(const ByteSlice* slices, std::size_t count,
                  std::size_t& completed_slices,
                  std::string& error) override {
    completed_slices = 0;
    if (fd_ < 0 || (count != 0 && !slices)) {
      error = "invalid Unix stream write";
      return false;
    }
    vectors_.clear();
    vectors_.reserve(count);
    std::size_t total_bytes = 0;
    for (std::size_t index = 0; index < count; ++index) {
      if (slices[index].size != 0 && !slices[index].data) {
        error = "invalid Unix stream write slice";
        return false;
      }
      if (slices[index].size >
          std::numeric_limits<std::size_t>::max() - total_bytes) {
        error = "sendmsg(bulk.sock): gather byte count overflow";
        return false;
      }
      total_bytes += slices[index].size;
      if (slices[index].size == 0) continue;
      iovec vector{};
      vector.iov_base = const_cast<std::uint8_t*>(slices[index].data);
      vector.iov_len = slices[index].size;
      vectors_.push_back(vector);
    }
    if (vectors_.empty()) {
      completed_slices = count;
      error.clear();
      return true;
    }

    using Clock = std::chrono::steady_clock;
    const auto deadline = Clock::now() + timeout_;
    std::size_t vector_index = 0;
    std::size_t accepted_bytes = 0;
    std::size_t completed_bytes = 0;
    while (completed_slices < count &&
           slices[completed_slices].size == 0) {
      ++completed_slices;
    }
    while (vector_index < vectors_.size()) {
      if (Clock::now() >= deadline) {
        error =
            "sendmsg(bulk.sock): " + std::string(std::strerror(ETIMEDOUT));
        return false;
      }

      const std::size_t submitted_vectors =
          std::min(maximum_vectors_, vectors_.size() - vector_index);
      std::size_t submitted_bytes = 0;
      for (std::size_t index = 0; index < submitted_vectors; ++index) {
        const std::size_t length = vectors_[vector_index + index].iov_len;
        if (length > std::numeric_limits<std::size_t>::max() -
                         submitted_bytes) {
          error = "sendmsg(bulk.sock): gather byte count overflow";
          return false;
        }
        submitted_bytes += length;
      }
      if (io_mode_ == SocketIoMode::blocking &&
          !set_blocking_send_timeout(deadline, error)) {
        return false;
      }
      msghdr message{};
      message.msg_iov = vectors_.data() + vector_index;
      message.msg_iovlen = submitted_vectors;
      ++write_metrics_.send_syscalls;
      const int send_flags =
          io_mode_ == SocketIoMode::nonblocking
              ? MSG_NOSIGNAL | MSG_DONTWAIT
              : MSG_NOSIGNAL;
      const ssize_t sent = ::sendmsg(fd_, &message, send_flags);
      if (sent > 0) {
        const auto accepted = static_cast<std::size_t>(sent);
        write_metrics_.bytes += accepted;
        if (accepted < submitted_bytes) ++write_metrics_.partial_writes;
        accepted_bytes += accepted;
        while (completed_slices < count) {
          const auto slice_size = slices[completed_slices].size;
          if (slice_size > accepted_bytes - completed_bytes) break;
          completed_bytes += slice_size;
          ++completed_slices;
        }

        std::size_t remaining = accepted;
        while (remaining != 0 && vector_index < vectors_.size()) {
          if (remaining >= vectors_[vector_index].iov_len) {
            remaining -= vectors_[vector_index].iov_len;
            ++vector_index;
          } else {
            auto* base = static_cast<std::uint8_t*>(
                vectors_[vector_index].iov_base);
            vectors_[vector_index].iov_base = base + remaining;
            vectors_[vector_index].iov_len -= remaining;
            remaining = 0;
          }
        }
        if (remaining != 0) {
          error = "sendmsg(bulk.sock): invalid byte count";
          return false;
        }
        continue;
      }
      if (sent == 0) {
        errno = EPIPE;
      } else if (errno == EINTR) {
        continue;
      } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
        ++write_metrics_.eagain_events;
        if (io_mode_ == SocketIoMode::blocking) {
          // SO_SNDTIMEO may expire just before the steady-clock deadline due
          // to kernel timer granularity. Retry only with the strictly smaller
          // remaining timeout; the loop's deadline check prevents renewal.
          continue;
        }
        pollfd descriptor{fd_, POLLOUT, 0};
        int ready = 0;
        for (;;) {
          const auto now = Clock::now();
          if (now >= deadline) {
            errno = ETIMEDOUT;
            break;
          }
          auto remaining =
              std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now)
                  .count();
          if (remaining <= 0) remaining = 1;
          const auto maximum =
              static_cast<decltype(remaining)>(std::numeric_limits<int>::max());
          const int wait_ms =
              static_cast<int>(std::min(remaining, maximum));
          descriptor.revents = 0;
          ++write_metrics_.poll_waits;
          ready = ::poll(&descriptor, 1, wait_ms);
          if (ready < 0 && errno == EINTR) continue;
          if (ready == 0) continue;  // Recheck the single total deadline.
          break;
        }
        if (ready > 0 && (descriptor.revents & POLLOUT) != 0) continue;
        if (ready > 0) errno = EPIPE;
      }
      error = std::string("sendmsg(bulk.sock): ") + std::strerror(errno);
      return false;
    }
    if (accepted_bytes != total_bytes || completed_slices != count) {
      error = "sendmsg(bulk.sock): incomplete gather accounting";
      return false;
    }
    error.clear();
    return true;
  }

  ByteStreamWriteMetrics take_write_metrics() noexcept override {
    const auto result = write_metrics_;
    write_metrics_ = {};
    return result;
  }

  void close() noexcept override {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
  }

 private:
  using Clock = std::chrono::steady_clock;

  bool finish_connect(std::string& error) {
    const int flags = ::fcntl(fd_, F_GETFL, 0);
    const int desired =
        io_mode_ == SocketIoMode::blocking ? flags & ~O_NONBLOCK
                                           : flags | O_NONBLOCK;
    if (flags < 0 || ::fcntl(fd_, F_SETFL, desired) < 0) {
      error = std::string("fcntl(bulk.sock, I/O mode): ") +
              std::strerror(errno);
      close();
      return false;
    }
    error.clear();
    return true;
  }

  bool set_blocking_send_timeout(Clock::time_point deadline,
                                 std::string& error) {
    const auto now = Clock::now();
    if (now >= deadline) {
      error =
          "sendmsg(bulk.sock): " + std::string(std::strerror(ETIMEDOUT));
      return false;
    }
    // Round upward: timeval{0,0} disables SO_SNDTIMEO and would turn a
    // sub-microsecond remainder into an unbounded blocking send.
    const auto remaining =
        std::chrono::ceil<std::chrono::microseconds>(deadline - now);
    const auto total_microseconds = std::max<std::int64_t>(
        1, static_cast<std::int64_t>(remaining.count()));
    timeval socket_timeout{};
    socket_timeout.tv_sec = static_cast<time_t>(total_microseconds / 1000000);
    socket_timeout.tv_usec =
        static_cast<suseconds_t>(total_microseconds % 1000000);
    if (::setsockopt(fd_, SOL_SOCKET, SO_SNDTIMEO, &socket_timeout,
                     sizeof(socket_timeout)) < 0) {
      error = std::string("setsockopt(bulk.sock, SO_SNDTIMEO): ") +
              std::strerror(errno);
      return false;
    }
    return true;
  }

  const int inherited_fd_ = -1;
  int fd_ = -1;
  std::chrono::milliseconds timeout_;
  SocketIoMode io_mode_ = SocketIoMode::nonblocking;
  std::size_t maximum_vectors_ = 1024;
  std::vector<iovec> vectors_;
  ByteStreamWriteMetrics write_metrics_;
};

std::array<std::uint8_t, 16> random_session_id() {
  std::array<std::uint8_t, 16> result{};
  std::size_t offset = 0;
  while (offset < result.size()) {
    const ssize_t count =
        ::getrandom(result.data() + offset, result.size() - offset, 0);
    if (count > 0) {
      offset += static_cast<std::size_t>(count);
      continue;
    }
    if (count < 0 && errno == EINTR) continue;
    throw std::runtime_error(std::string("getrandom(session ID): ") +
                             std::strerror(errno));
  }
  if (std::all_of(result.begin(), result.end(),
                  [](std::uint8_t byte) { return byte == 0; })) {
    result[0] = 1;
  }
  return result;
}

unsigned selected_frames(std::uint32_t camera_mask) noexcept {
  unsigned count = 0;
  for (unsigned camera = 0; camera < 4; ++camera) {
    if ((camera_mask & (1U << camera)) != 0) ++count;
  }
  return count;
}

void observe_group_id(bool& valid, std::uint32_t& first, std::uint32_t& last,
                      std::uint32_t group_id) noexcept {
  if (!valid) {
    valid = true;
    first = group_id;
  }
  last = group_id;
}

bool valid_group(const RawFrameGroup& group, const PublisherOptions& options) {
  if (group.camera_mask != options.session.camera_mask) return false;
  for (unsigned camera = 0; camera < 4; ++camera) {
    if ((group.camera_mask & (1U << camera)) == 0) continue;
    if (group.frames[camera].camera_id != camera ||
        group.frames[camera].pixels.empty()) {
      return false;
    }
  }
  return true;
}

std::uint64_t elapsed_nanoseconds(
    std::chrono::steady_clock::time_point start,
    std::chrono::steady_clock::time_point finish) noexcept {
  const auto value =
      std::chrono::duration_cast<std::chrono::nanoseconds>(finish - start)
          .count();
  return value > 0 ? static_cast<std::uint64_t>(value) : 0;
}

// A persistent coordinator lets the single ordered publisher overlap one
// group's CPU-heavy RAW10 pack/CRC/COBS work with the preceding group's socket
// writes. ParallelImageGroupProcessor still owns the fixed per-camera CPU pool;
// this thread only submits those jobs and waits for their completion.
//
// Depth is deliberately one. It bounds the additional memory to one raw group
// plus one prepared group and, more importantly, keeps global X5US sequence
// reservation strictly serial.
struct ImagePreparationWork {
  ImagePreparationWork(WireEncoder encoder_value, RawFrameGroup&& group_value,
                       std::uint64_t epoch_value)
      : encoder(std::move(encoder_value)),
        group(std::move(group_value)),
        epoch(epoch_value) {}

  WireEncoder encoder;
  RawFrameGroup group;
  PreparedImageGroup prepared;
  std::string error;
  std::exception_ptr exception;
  std::uint64_t epoch = 0;
  bool success = false;
};

class ImagePreparationPipeline {
 public:
  ImagePreparationPipeline(ParallelImageGroupProcessor& processor,
                           bool pack_raw10,
                           ThreadAffinityProfile affinity_profile)
      : processor_(processor),
        pack_raw10_(pack_raw10),
        affinity_profile_(affinity_profile),
        worker_(&ImagePreparationPipeline::worker_loop, this) {
    std::unique_lock<std::mutex> lock(mutex_);
    changed_.wait(lock, [this] { return initialization_done_; });
    if (!initialization_error_.empty()) {
      const std::string error = initialization_error_;
      stopping_ = true;
      lock.unlock();
      changed_.notify_all();
      if (worker_.joinable()) worker_.join();
      throw std::runtime_error(error);
    }
  }

  ~ImagePreparationPipeline() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    changed_.notify_all();
    if (worker_.joinable()) worker_.join();
  }

  ImagePreparationPipeline(const ImagePreparationPipeline&) = delete;
  ImagePreparationPipeline& operator=(const ImagePreparationPipeline&) =
      delete;

  void submit(std::unique_ptr<ImagePreparationWork> work) {
    if (!work) throw std::invalid_argument("null image preparation work");
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (stopping_ || pending_ || completed_) {
        throw std::logic_error("image preparation pipeline is busy");
      }
      pending_ = std::move(work);
    }
    changed_.notify_all();
  }

  std::unique_ptr<ImagePreparationWork> take() {
    std::unique_lock<std::mutex> lock(mutex_);
    changed_.wait(lock, [this] { return completed_ || stopping_; });
    if (!completed_) {
      throw std::logic_error("image preparation pipeline stopped");
    }
    auto result = std::move(completed_);
    lock.unlock();
    changed_.notify_all();
    return result;
  }

 private:
  void worker_loop() noexcept {
    std::string initialization_error;
    const bool initialized = configure_current_thread(
        affinity_profile_, ProducerThreadRole::image_coordinator, 0,
        "x5us-prep", initialization_error);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      initialization_done_ = true;
      if (!initialized) initialization_error_ = std::move(initialization_error);
    }
    changed_.notify_all();
    if (!initialized) return;

    for (;;) {
      std::unique_ptr<ImagePreparationWork> work;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        changed_.wait(lock, [this] { return stopping_ || pending_; });
        if (stopping_ && !pending_) return;
        work = std::move(pending_);
      }
      try {
        work->success = processor_.prepare(
            work->encoder, work->group, work->encoder.next_sequence(),
            pack_raw10_, work->prepared, work->error);
      } catch (...) {
        work->exception = std::current_exception();
      }
      {
        std::unique_lock<std::mutex> lock(mutex_);
        changed_.wait(lock, [this] { return stopping_ || !completed_; });
        // The sole submitter always consumes the previous result before
        // another submit, so this only becomes false during destruction.
        if (stopping_ && completed_) return;
        completed_ = std::move(work);
      }
      changed_.notify_all();
    }
  }

  ParallelImageGroupProcessor& processor_;
  const bool pack_raw10_;
  const ThreadAffinityProfile affinity_profile_;
  std::mutex mutex_;
  std::condition_variable changed_;
  std::unique_ptr<ImagePreparationWork> pending_;
  std::unique_ptr<ImagePreparationWork> completed_;
  bool stopping_ = false;
  bool initialization_done_ = false;
  std::string initialization_error_;
  std::thread worker_;
};

}  // namespace

bool ByteStream::write_many(const ByteSlice* slices, std::size_t count,
                            std::size_t& completed_slices,
                            std::string& error) {
  completed_slices = 0;
  if (count != 0 && !slices) {
    error = "invalid stream gather write";
    return false;
  }
  for (std::size_t index = 0; index < count; ++index) {
    if (slices[index].size != 0 && !slices[index].data) {
      error = "invalid stream gather write slice";
      return false;
    }
  }
  for (std::size_t index = 0; index < count; ++index) {
    if (slices[index].size != 0 &&
        !write_all(slices[index].data, slices[index].size, error)) {
      return false;
    }
    ++completed_slices;
  }
  error.clear();
  return true;
}

ByteStreamWriteMetrics ByteStream::take_write_metrics() noexcept { return {}; }

std::unique_ptr<ByteStream> make_unix_byte_stream(
    std::chrono::milliseconds send_timeout, SocketIoMode io_mode) {
  return std::make_unique<UnixByteStream>(send_timeout, io_mode);
}

std::unique_ptr<ByteStream> make_inherited_unix_byte_stream(
    int connected_fd, std::chrono::milliseconds send_timeout,
    SocketIoMode io_mode) {
  if (connected_fd < 0) {
    throw std::invalid_argument("invalid inherited bulk socket descriptor");
  }
  return std::make_unique<UnixByteStream>(send_timeout, io_mode, connected_fd);
}

std::unique_ptr<ByteStream> make_functionfs_in_stream(
    std::string endpoint_path) {
  if (endpoint_path.empty()) {
    throw std::invalid_argument("empty FunctionFS IN endpoint path");
  }
  return std::make_unique<FunctionFsInStream>(std::move(endpoint_path));
}

AsyncPublisher::AsyncPublisher(PublisherOptions options,
                               ByteStreamFactory stream_factory)
    : options_(std::move(options)), stream_factory_(std::move(stream_factory)) {
  const bool valid_write_mode =
      options_.socket_write_mode == SocketWriteMode::gather ||
      options_.socket_write_mode == SocketWriteMode::record;
  const bool valid_io_mode =
      options_.socket_io_mode == SocketIoMode::nonblocking ||
      options_.socket_io_mode == SocketIoMode::blocking;
  const bool valid_affinity_profile =
      options_.thread_affinity_profile == ThreadAffinityProfile::none ||
      options_.thread_affinity_profile == ThreadAffinityProfile::split8_tx1 ||
      options_.thread_affinity_profile ==
          ThreadAffinityProfile::split8_bridge01;
  const bool image_session =
      (options_.session.capabilities & kCapabilityImage) != 0;
  if (options_.image_queue_groups == 0 || options_.image_queue_bytes == 0 ||
      options_.image_workers == 0 || options_.image_workers > 4 ||
      options_.imu_queue_samples == 0 || options_.imu_burst_after_group == 0 ||
      options_.reconnect_interval.count() <= 0 ||
      options_.send_timeout.count() <= 0 ||
      options_.session_interval.count() <= 0 ||
      (image_session && options_.session.camera_mask == 0) ||
      (options_.session.camera_mask & ~0x0fU) != 0 || !valid_write_mode ||
      !valid_io_mode || !valid_affinity_profile) {
    throw std::invalid_argument("invalid asynchronous publisher options");
  }
  image_processor_ =
      std::make_unique<ParallelImageGroupProcessor>(
          options_.image_workers, options_.thread_affinity_profile);
  if (!stream_factory_) {
    const auto timeout = options_.send_timeout;
    const auto io_mode = options_.socket_io_mode;
    stream_factory_ =
        [timeout, io_mode] { return make_unix_byte_stream(timeout, io_mode); };
  }
}

AsyncPublisher::~AsyncPublisher() { stop(); }

void AsyncPublisher::start() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (started_) throw std::logic_error("publisher already started");
  started_ = true;
  stopping_ = false;
  fatal_ = false;
  post_send_hold_requested_ = false;
  post_send_hold_active_ = false;
  post_send_hold_transport_errors_ = 0;
  try {
    worker_ = std::thread(&AsyncPublisher::run, this);
  } catch (...) {
    started_ = false;
    throw;
  }
}

void AsyncPublisher::stop() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!started_) return;
    stopping_ = true;
    condition_.notify_all();
    drained_condition_.notify_all();
  }
  if (worker_.joinable()) worker_.join();
  std::lock_guard<std::mutex> lock(mutex_);
  started_ = false;
  post_send_hold_requested_ = false;
  post_send_hold_active_ = false;
  for (const auto& group : image_queue_) {
    ++metrics_.image_groups_shutdown_dropped;
    metrics_.image_frames_shutdown_dropped += selected_frames(group.camera_mask);
    metrics_.image_bytes_shutdown_dropped += group.byte_size();
  }
  metrics_.imu_samples_shutdown_dropped += imu_queue_.size();
  image_queue_.clear();
  imu_queue_.clear();
  image_queue_bytes_ = 0;
}

bool AsyncPublisher::enqueue_image_group(RawFrameGroup&& group) {
  if (!valid_group(group, options_)) return false;
  const std::size_t bytes = group.byte_size();
  if (bytes == 0 || bytes > options_.image_queue_bytes) return false;
  std::lock_guard<std::mutex> lock(mutex_);
  if (!started_ || stopping_ || fatal_ || post_send_hold_requested_) {
    return false;
  }
  while (!image_queue_.empty() &&
         (image_queue_.size() >= options_.image_queue_groups ||
          image_queue_bytes_ + bytes > options_.image_queue_bytes)) {
    const std::uint32_t evicted_group_id = image_queue_.front().group_id;
    const auto evicted_bytes = image_queue_.front().byte_size();
    image_queue_bytes_ -= evicted_bytes;
    image_queue_.pop_front();
    ++metrics_.image_groups_evicted;
    observe_group_id(metrics_.image_evicted_group_id_valid,
                     metrics_.image_first_evicted_group_id,
                     metrics_.image_last_evicted_group_id, evicted_group_id);
    metrics_.image_frames_evicted += selected_frames(options_.session.camera_mask);
    metrics_.image_bytes_evicted += evicted_bytes;
  }
  if (image_queue_.size() >= options_.image_queue_groups ||
      image_queue_bytes_ + bytes > options_.image_queue_bytes) {
    return false;
  }
  image_queue_bytes_ += bytes;
  image_queue_.push_back(std::move(group));
  ++metrics_.image_groups_accepted;
  metrics_.image_queue_groups_high_water = std::max<std::uint64_t>(
      metrics_.image_queue_groups_high_water, image_queue_.size());
  metrics_.image_queue_bytes_high_water = std::max<std::uint64_t>(
      metrics_.image_queue_bytes_high_water, image_queue_bytes_);
  condition_.notify_one();
  drained_condition_.notify_all();
  return true;
}

bool AsyncPublisher::enqueue_imu(ImuSample sample) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!started_ || stopping_ || fatal_ || post_send_hold_requested_) {
    return false;
  }
  if (imu_queue_.size() >= options_.imu_queue_samples) {
    imu_queue_.pop_front();
    ++metrics_.imu_samples_evicted;
  }
  imu_queue_.push_back(sample);
  ++metrics_.imu_samples_accepted;
  metrics_.imu_queue_samples_high_water = std::max<std::uint64_t>(
      metrics_.imu_queue_samples_high_water, imu_queue_.size());
  condition_.notify_one();
  drained_condition_.notify_all();
  return true;
}

bool AsyncPublisher::drain_for(std::chrono::milliseconds timeout,
                               DrainCancelPredicate cancel_requested) {
  using Clock = std::chrono::steady_clock;
  constexpr auto kCancelPollInterval = std::chrono::milliseconds{25};
  const auto drained = [this] {
    return metrics_.image_groups_accepted ==
               metrics_.image_groups_sent + metrics_.image_groups_evicted +
                   metrics_.image_groups_encoding_dropped &&
           metrics_.imu_samples_accepted ==
               metrics_.imu_samples_sent + metrics_.imu_samples_evicted +
                   metrics_.imu_samples_encoding_dropped;
  };
  const auto deadline = Clock::now() + timeout;
  for (;;) {
    // Do not invoke caller code while holding mutex_: a diagnostic predicate
    // may itself inspect publisher state. Signals cannot notify a condition
    // variable safely, so a short bounded poll is intentional here.
    if (cancel_requested && cancel_requested()) return false;

    std::unique_lock<std::mutex> lock(mutex_);
    if (!started_ || stopping_ || fatal_) return false;
    if (drained()) return true;
    const auto now = Clock::now();
    if (now >= deadline) return false;
    const auto wake = std::min(deadline, now + kCancelPollInterval);
    drained_condition_.wait_until(lock, wake, [this, &drained] {
      return stopping_ || fatal_ || drained();
    });
  }
}

bool AsyncPublisher::post_send_hold_for(
    std::chrono::milliseconds hold_duration,
    std::chrono::milliseconds timeout) {
  using Clock = std::chrono::steady_clock;
  if (hold_duration.count() <= 0 || timeout.count() <= 0) return false;
  const auto deadline = Clock::now() + timeout;
  const auto drained = [this] {
    return metrics_.image_groups_accepted ==
               metrics_.image_groups_sent + metrics_.image_groups_evicted +
                   metrics_.image_groups_encoding_dropped &&
           metrics_.imu_samples_accepted ==
               metrics_.imu_samples_sent + metrics_.imu_samples_evicted +
                   metrics_.imu_samples_encoding_dropped;
  };

  std::unique_lock<std::mutex> lock(mutex_);
  if (!started_ || stopping_ || fatal_ || post_send_hold_requested_ ||
      !drained()) {
    return false;
  }
  post_send_hold_requested_ = true;
  post_send_hold_transport_errors_ = metrics_.transport_errors;
  ++metrics_.post_send_hold_attempts;
  condition_.notify_all();

  const auto failed = [this] {
    return stopping_ || fatal_ ||
           metrics_.transport_errors != post_send_hold_transport_errors_;
  };
  if (!drained_condition_.wait_until(
          lock, deadline,
          [this, &failed] { return post_send_hold_active_ || failed(); }) ||
      !post_send_hold_active_ || failed()) {
    post_send_hold_requested_ = false;
    ++metrics_.post_send_hold_failures;
    condition_.notify_all();
    drained_condition_.notify_all();
    return false;
  }

  const auto hold_started = Clock::now();
  const auto hold_deadline = hold_started + hold_duration;
  if (hold_deadline > deadline) {
    post_send_hold_requested_ = false;
    ++metrics_.post_send_hold_failures;
    condition_.notify_all();
    drained_condition_.notify_all();
    return false;
  }
  const bool interrupted = drained_condition_.wait_until(
      lock, hold_deadline,
      [this, &failed] { return !post_send_hold_active_ || failed(); });
  if (interrupted) {
    post_send_hold_requested_ = false;
    ++metrics_.post_send_hold_failures;
    condition_.notify_all();
    drained_condition_.notify_all();
    return false;
  }

  ++metrics_.post_send_holds_completed;
  metrics_.post_send_hold_nanoseconds +=
      elapsed_nanoseconds(hold_started, Clock::now());
  // Keep post_send_hold_requested_ asserted. The worker remains parked with
  // its stream open until stop() sets stopping_ and joins it.
  return true;
}

PublisherMetrics AsyncPublisher::metrics() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return metrics_;
}

std::string AsyncPublisher::last_error() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return last_error_;
}

void AsyncPublisher::run() noexcept {
  using Clock = std::chrono::steady_clock;
  std::unique_ptr<ByteStream> stream;
  std::unique_ptr<WireEncoder> encoder;
  std::unique_ptr<ImagePreparationPipeline> preparation_pipeline;
  auto next_connect = Clock::now();
  auto next_session = Clock::time_point::max();
  std::uint64_t connection_generation = options_.session.generation;
  std::uint64_t connection_epoch = 0;

  // A group is retained in raw form until every one of its records has been
  // written. That is what makes a mid-record disconnect restart-safe: encoded
  // bytes from the old session are never reused in the new one.
  std::unique_ptr<ImagePreparationWork> current_group;
  std::unique_ptr<RawFrameGroup> retry_group;
  std::unique_ptr<RawFrameGroup> deferred_group;
  std::deque<ImuSample> pending_imus;
  std::vector<std::vector<std::uint8_t>> imu_record_buffers;
  std::vector<ByteSlice> imu_slices;
  bool lookahead_active = false;

  const auto stopped = [this] {
    std::lock_guard<std::mutex> lock(mutex_);
    return stopping_ || fatal_;
  };
  const auto set_error = [this](std::string error, bool encoding) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      last_error_ = std::move(error);
      if (encoding) ++metrics_.encoding_errors;
      else ++metrics_.transport_errors;
    }
    condition_.notify_all();
    drained_condition_.notify_all();
  };
  const auto mark_fatal = [this](std::string error, bool encoding) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      // Keep the first fatal cause: it is the actionable reason the worker
      // stopped, while later shutdown activity is only a consequence.
      if (!fatal_) {
        last_error_ = std::move(error);
        ++metrics_.fatal_errors;
        if (encoding) ++metrics_.encoding_errors;
        else ++metrics_.transport_errors;
        fatal_ = true;
      }
    }
    condition_.notify_all();
    drained_condition_.notify_all();
  };
  std::string thread_error;
  if (!configure_current_thread(options_.thread_affinity_profile,
                                ProducerThreadRole::usb_sender, 0,
                                "x5us-tx", thread_error)) {
    mark_fatal("publisher thread runtime: " + thread_error, true);
    return;
  }
  try {
    preparation_pipeline = std::make_unique<ImagePreparationPipeline>(
        *image_processor_, options_.pack_raw10,
        options_.thread_affinity_profile);
    imu_record_buffers.resize(options_.imu_burst_after_group);
    imu_slices.resize(options_.imu_burst_after_group);
    constexpr std::size_t kImuRecordCapacity =
        orbvi::usb::cobs_max_encoded_size(kV2HeaderSize + kImuV2PayloadSize) +
        1U;
    for (auto& record : imu_record_buffers) {
      record.reserve(kImuRecordCapacity);
    }
  } catch (const std::exception& exception) {
    mark_fatal(exception.what(), true);
    return;
  } catch (...) {
    mark_fatal("failed to initialize asynchronous publisher worker", true);
    return;
  }
  const auto mark_shutdown_group = [this](const RawFrameGroup& group) {
    std::lock_guard<std::mutex> lock(mutex_);
    ++metrics_.image_groups_shutdown_dropped;
    metrics_.image_frames_shutdown_dropped += selected_frames(group.camera_mask);
    metrics_.image_bytes_shutdown_dropped += group.byte_size();
  };
  const auto mark_shutdown_imu = [this] {
    std::lock_guard<std::mutex> lock(mutex_);
    ++metrics_.imu_samples_shutdown_dropped;
  };
  const auto collect_write_metrics = [this](ByteStream& source) {
    const auto delta = source.take_write_metrics();
    std::lock_guard<std::mutex> lock(mutex_);
    metrics_.socket_send_syscalls += delta.send_syscalls;
    metrics_.socket_poll_waits += delta.poll_waits;
    metrics_.socket_eagain_events += delta.eagain_events;
    metrics_.socket_partial_writes += delta.partial_writes;
    metrics_.socket_bytes_sent += delta.bytes;
  };
  const auto observe_imu_encode = [this](std::size_t samples,
                                         Clock::time_point start) {
    const auto elapsed = elapsed_nanoseconds(start, Clock::now());
    std::lock_guard<std::mutex> lock(mutex_);
    ++metrics_.imu_encode_batch_attempts;
    metrics_.imu_encode_sample_attempts += samples;
    metrics_.imu_encode_wall_nanoseconds += elapsed;
    metrics_.imu_encode_max_nanoseconds =
        std::max(metrics_.imu_encode_max_nanoseconds, elapsed);
  };
  const auto observe_imu_send = [this](std::size_t samples,
                                       Clock::time_point start) {
    const auto elapsed = elapsed_nanoseconds(start, Clock::now());
    std::lock_guard<std::mutex> lock(mutex_);
    ++metrics_.imu_send_batch_attempts;
    metrics_.imu_send_sample_attempts += samples;
    metrics_.imu_send_wall_nanoseconds += elapsed;
    metrics_.imu_send_max_nanoseconds =
        std::max(metrics_.imu_send_max_nanoseconds, elapsed);
  };
  const auto observe_periodic_encode = [this](Clock::time_point start) {
    const auto elapsed = elapsed_nanoseconds(start, Clock::now());
    std::lock_guard<std::mutex> lock(mutex_);
    ++metrics_.periodic_session_encode_attempts;
    metrics_.periodic_session_encode_wall_nanoseconds += elapsed;
    metrics_.periodic_session_encode_max_nanoseconds = std::max(
        metrics_.periodic_session_encode_max_nanoseconds, elapsed);
  };
  const auto observe_periodic_send = [this](Clock::time_point start) {
    const auto elapsed = elapsed_nanoseconds(start, Clock::now());
    std::lock_guard<std::mutex> lock(mutex_);
    ++metrics_.periodic_session_send_attempts;
    metrics_.periodic_session_send_wall_nanoseconds += elapsed;
    metrics_.periodic_session_send_max_nanoseconds =
        std::max(metrics_.periodic_session_send_max_nanoseconds, elapsed);
  };
  const auto disconnect = [&] {
    if (stream) {
      collect_write_metrics(*stream);
      stream->close();
    }
    stream.reset();
    encoder.reset();
    next_session = Clock::time_point::max();
    next_connect = Clock::now() + options_.reconnect_interval;
    std::lock_guard<std::mutex> lock(mutex_);
    ++metrics_.reconnects;
  };
  const auto ensure_connected = [&]() -> bool {
    while (!stopped()) {
      if (stream && encoder) return true;
      const auto now = Clock::now();
      if (now < next_connect) {
        std::unique_lock<std::mutex> lock(mutex_);
        condition_.wait_until(lock, next_connect,
                              [this] { return stopping_ || fatal_; });
        continue;
      }
      try {
        auto candidate = stream_factory_();
        if (!candidate) throw std::runtime_error("stream factory returned null");
        std::string error;
        if (!candidate->connect(options_.socket_path, error)) {
          set_error(error.empty() ? "bulk socket connect failed" : error, false);
          next_connect = Clock::now() + options_.reconnect_interval;
          continue;
        }
        SessionMetadata metadata = options_.session;
        metadata.generation = options_.next_generation
                                  ? options_.next_generation()
                                  : connection_generation++;
        auto candidate_encoder =
            std::make_unique<WireEncoder>(random_session_id(), metadata);
        const std::uint8_t flush = 0;
        auto initial = candidate_encoder->initial_session();
        bool initial_written = candidate->write_all(&flush, 1, error);
        if (initial_written) {
          initial_written =
              candidate->write_all(initial.data(), initial.size(), error);
        }
        collect_write_metrics(*candidate);
        if (!initial_written) {
          candidate->close();
          set_error(error.empty() ? "initial session write failed" : error,
                    false);
          next_connect = Clock::now() + options_.reconnect_interval;
          continue;
        }
        stream = std::move(candidate);
        encoder = std::move(candidate_encoder);
        if (connection_epoch == std::numeric_limits<std::uint64_t>::max()) {
          throw std::length_error("publisher connection epoch exhausted");
        }
        ++connection_epoch;
        next_session = Clock::now() + options_.session_interval;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          ++metrics_.connections;
          ++metrics_.sessions_sent;
          last_error_.clear();
        }
        return true;
      } catch (const std::exception& exception) {
        // Factory/allocation/session construction exceptions are deterministic
        // for the current process/configuration. Retrying here would create an
        // unbounded reconnect/allocation loop. A normal connect or initial
        // write refusal is reported by return value above and remains retryable.
        mark_fatal(exception.what(), true);
        return false;
      } catch (...) {
        mark_fatal("unknown fatal connection/session setup failure", true);
        return false;
      }
    }
    return false;
  };
  const auto service_post_send_hold = [&]() -> bool {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!post_send_hold_requested_) return true;
    if (metrics_.transport_errors != post_send_hold_transport_errors_) {
      post_send_hold_requested_ = false;
      drained_condition_.notify_all();
      return true;
    }
    post_send_hold_active_ = true;
    drained_condition_.notify_all();
    condition_.wait(lock, [this] {
      return stopping_ || fatal_ || !post_send_hold_requested_;
    });
    post_send_hold_active_ = false;
    drained_condition_.notify_all();
    return !stopping_ && !fatal_;
  };
  const auto write_encoded = [&](const std::vector<std::uint8_t>& bytes) {
    std::string error;
    const bool written =
        stream && stream->write_all(bytes.data(), bytes.size(), error);
    if (stream) collect_write_metrics(*stream);
    if (written) return true;
    set_error(error.empty() ? "bulk socket write failed" : error, false);
    disconnect();
    return false;
  };
  const auto write_encoded_many = [&](const ByteSlice* slices,
                                      std::size_t count,
                                      std::size_t& completed_slices) {
    std::string error;
    completed_slices = 0;
    bool written = stream != nullptr;
    if (written && count != 0 && !slices) {
      error = "invalid bulk socket record set";
      written = false;
    }
    if (written) {
      for (std::size_t index = 0; index < count; ++index) {
        if (slices[index].size != 0 && !slices[index].data) {
          error = "invalid bulk socket record";
          written = false;
          break;
        }
      }
    }
    if (written && options_.socket_write_mode == SocketWriteMode::gather) {
      written = stream->write_many(slices, count, completed_slices, error);
    } else if (written) {
      for (; completed_slices < count; ++completed_slices) {
        const auto& slice = slices[completed_slices];
        if (slice.size != 0 &&
            !stream->write_all(slice.data, slice.size, error)) {
          written = false;
          break;
        }
      }
    }
    if (stream) collect_write_metrics(*stream);
    if (written && completed_slices == count) return true;
    if (written) error = "bulk socket record-set write accounting mismatch";
    set_error(error.empty() ? "bulk socket record-set write failed" : error,
              false);
    disconnect();
    return false;
  };
  const auto encode_periodic_session = [&]() {
    const auto started = Clock::now();
    try {
      auto record = encoder->periodic_session();
      observe_periodic_encode(started);
      return record;
    } catch (...) {
      observe_periodic_encode(started);
      throw;
    }
  };
  const auto send_periodic_session = [&]() {
    try {
      if (!ensure_connected()) return false;
      auto record = encode_periodic_session();
      const auto send_started = Clock::now();
      const bool written = write_encoded(record);
      observe_periodic_send(send_started);
      if (!written) return false;
      next_session = Clock::now() + options_.session_interval;
      std::lock_guard<std::mutex> lock(mutex_);
      ++metrics_.sessions_sent;
      return true;
    } catch (const std::exception& exception) {
      mark_fatal(exception.what(), true);
      return false;
    } catch (...) {
      mark_fatal("unknown periodic session encoding failure", true);
      return false;
    }
  };
  const auto send_imu = [&](const ImuSample& sample) {
    while (!stopped()) {
      if (!ensure_connected()) return false;
      auto& record = imu_record_buffers.front();
      const auto encode_started = Clock::now();
      try {
        // IMU v3 repeats the transport session in its time snapshot. Fill it
        // after reconnect so a queued sample cannot retain the old session.
        ImuSample session_sample = sample;
        if (options_.session.imu_payload_version >= 3) {
          session_sample.time_sync.session_id = encoder->session_id();
        }
        encoder->imu(session_sample, record);
      } catch (const std::logic_error& exception) {
        observe_imu_encode(1, encode_started);
        set_error(exception.what(), true);
        {
          std::lock_guard<std::mutex> lock(mutex_);
          ++metrics_.imu_samples_encoding_dropped;
        }
        drained_condition_.notify_all();
        return true;
      } catch (...) {
        observe_imu_encode(1, encode_started);
        throw;
      }
      observe_imu_encode(1, encode_started);
      const auto send_started = Clock::now();
      const bool written = write_encoded(record);
      observe_imu_send(1, send_started);
      if (!written) continue;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        ++metrics_.imu_samples_sent;
      }
      drained_condition_.notify_all();
      return true;
    }
    return false;
  };

  enum class PreparationDisposition { ready, dropped, stale, fatal };
  const auto launch_preparation = [&](RawFrameGroup&& group,
                                      bool overlapped) {
    if (!encoder || !stream) {
      throw std::logic_error("image preparation without an active session");
    }
    auto work = std::make_unique<ImagePreparationWork>(
        *encoder, std::move(group), connection_epoch);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ++metrics_.image_prepare_attempts;
      if (overlapped) ++metrics_.image_pipeline_jobs;
    }
    preparation_pipeline->submit(std::move(work));
    lookahead_active = true;
  };
  const auto take_preparation = [&](bool overlapped) {
    const auto wait_start = Clock::now();
    auto work = preparation_pipeline->take();
    lookahead_active = false;
    if (overlapped) {
      const auto waited = elapsed_nanoseconds(wait_start, Clock::now());
      std::lock_guard<std::mutex> lock(mutex_);
      metrics_.image_pipeline_wait_nanoseconds += waited;
      metrics_.image_pipeline_wait_max_nanoseconds = std::max(
          metrics_.image_pipeline_wait_max_nanoseconds, waited);
    }
    return work;
  };
  const auto finish_preparation = [&](ImagePreparationWork& work,
                                      bool allow_commit) {
    const auto record_carrier_metrics = [this, &work] {
      std::lock_guard<std::mutex> lock(mutex_);
      metrics_.x5_frame_id_carriers_verified +=
          work.prepared.x5_frame_id_carriers_verified;
      metrics_.x5_frame_id_carriers_normalized +=
          work.prepared.x5_frame_id_carriers_normalized;
      metrics_.x5_frame_id_carrier_mismatches +=
          work.prepared.x5_frame_id_carrier_mismatches;
    };
    const auto record_preparation_failure =
        [this, &work](const std::string& error) {
          std::lock_guard<std::mutex> lock(mutex_);
          observe_group_id(metrics_.image_failed_group_id_valid,
                           metrics_.image_first_failed_group_id,
                           metrics_.image_last_failed_group_id,
                           work.group.group_id);
          if (!metrics_.image_preparation_error_valid) {
            metrics_.image_preparation_error_valid = true;
            metrics_.image_first_preparation_error = error;
          }
          metrics_.image_last_preparation_error = error;
        };
    if (work.exception) {
      std::string error;
      try {
        std::rethrow_exception(work.exception);
      } catch (const std::exception& exception) {
        error = exception.what();
      } catch (...) {
        error = "unknown image preparation failure";
      }
      record_preparation_failure(error);
      mark_fatal(error, true);
      mark_shutdown_group(work.group);
      return PreparationDisposition::fatal;
    }
    record_carrier_metrics();
    if (!work.success) {
      const std::string error = work.error.empty()
                                    ? "image group preparation failed"
                                    : work.error;
      record_preparation_failure(error);
      set_error(error, true);
      {
        std::lock_guard<std::mutex> lock(mutex_);
        ++metrics_.image_groups_encoding_dropped;
      }
      drained_condition_.notify_all();
      return PreparationDisposition::dropped;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ++metrics_.image_groups_prepared;
      metrics_.image_frames_prepared += work.prepared.frame_count;
      metrics_.image_input_bytes_prepared += work.prepared.input_bytes;
      metrics_.image_packed_bytes_prepared += work.prepared.packed_bytes;
      metrics_.image_wire_bytes_prepared += work.prepared.wire_bytes;
      metrics_.image_prepare_wall_nanoseconds += work.prepared.wall_nanoseconds;
      metrics_.image_prepare_max_nanoseconds = std::max(
          metrics_.image_prepare_max_nanoseconds,
          work.prepared.wall_nanoseconds);
      metrics_.image_worker_nanoseconds += work.prepared.worker_nanoseconds;
    }
    const bool active_session =
        allow_commit && stream && encoder && work.epoch == connection_epoch &&
        work.encoder.session_id() == encoder->session_id();
    if (!active_session) {
      std::lock_guard<std::mutex> lock(mutex_);
      ++metrics_.image_pipeline_stale_preparations;
      return PreparationDisposition::stale;
    }
    try {
      encoder->commit_image_sequences(work.prepared.first_sequence,
                                      work.prepared.frame_count);
    } catch (const std::exception& exception) {
      mark_fatal(exception.what(), true);
      mark_shutdown_group(work.group);
      return PreparationDisposition::fatal;
    }
    return PreparationDisposition::ready;
  };
  const auto take_queued_group = [&](RawFrameGroup& group) {
    if (retry_group) {
      group = std::move(*retry_group);
      retry_group.reset();
      return true;
    }
    if (deferred_group) {
      group = std::move(*deferred_group);
      deferred_group.reset();
      return true;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (image_queue_.empty()) return false;
    group = std::move(image_queue_.front());
    image_queue_bytes_ -= group.byte_size();
    image_queue_.pop_front();
    return true;
  };
  const auto stage_imus = [&] {
    std::lock_guard<std::mutex> lock(mutex_);
    while (pending_imus.size() < options_.imu_burst_after_group &&
           !imu_queue_.empty()) {
      pending_imus.push_back(imu_queue_.front());
      imu_queue_.pop_front();
    }
  };
  const auto encode_pending_imus = [&] {
    const std::size_t sample_attempts = pending_imus.size();
    if (sample_attempts == 0) return std::size_t{0};
    const auto started = Clock::now();
    std::size_t index = 0;
    std::size_t record_count = 0;
    try {
      while (index < pending_imus.size()) {
        try {
          auto& record = imu_record_buffers[record_count];
          // Match standalone IMU encoding: the mapper carries the boot ID,
          // while each emitted v3 snapshot must carry this transport session.
          ImuSample session_sample = pending_imus[index];
          if (options_.session.imu_payload_version >= 3) {
            session_sample.time_sync.session_id = encoder->session_id();
          }
          encoder->imu(session_sample, record);
          imu_slices[record_count] = ByteSlice{record.data(), record.size()};
          ++record_count;
          ++index;
        } catch (const std::logic_error& exception) {
          set_error(exception.what(), true);
          pending_imus.erase(pending_imus.begin() +
                             static_cast<std::ptrdiff_t>(index));
          {
            std::lock_guard<std::mutex> lock(mutex_);
            ++metrics_.imu_samples_encoding_dropped;
          }
          drained_condition_.notify_all();
        }
      }
    } catch (...) {
      observe_imu_encode(sample_attempts, started);
      throw;
    }
    observe_imu_encode(sample_attempts, started);
    return record_count;
  };

  try {
    while (!stopped()) {
      if (!ensure_connected()) break;
      // This point is reached only after any already-reserved image, IMU, or
      // periodic SESSION write from the preceding iteration has completed.
      // Parking here therefore keeps bulk.sock open without adding a new tail.
      if (!service_post_send_hold()) break;
      // These samples were already ordered after a group whose transport
      // completed before a later disconnect. Finish them before admitting the
      // deferred look-ahead group into the fresh session.
      if (!current_group && !retry_group && !pending_imus.empty()) {
        const ImuSample sample = pending_imus.front();
        if (!send_imu(sample)) break;
        pending_imus.pop_front();
        continue;
      }

      if (!current_group) {
        bool reply_failed = false;
        if (options_.next_control_reply) {
          for (unsigned i = 0; i < 4; ++i) {
            auto payload = options_.next_control_reply();
            if (payload.empty()) break;
            const auto now = static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                Clock::now().time_since_epoch()).count());
            if (!write_encoded(encoder->command(payload, now))) { reply_failed = true; break; }
          }
        }
        if (reply_failed) continue;
        if (Clock::now() >= next_session && !send_periodic_session()) continue;
        RawFrameGroup group;
        if (take_queued_group(group)) {
          launch_preparation(std::move(group), false);
          auto work = take_preparation(false);
          const auto disposition = finish_preparation(*work, !stopped());
          if (disposition == PreparationDisposition::ready) {
            current_group = std::move(work);
          } else if (disposition == PreparationDisposition::stale) {
            deferred_group =
                std::make_unique<RawFrameGroup>(std::move(work->group));
          } else if (disposition == PreparationDisposition::fatal) {
            break;
          }
          continue;
        }

        ImuSample sample;
        bool have_imu = false;
        {
          std::unique_lock<std::mutex> lock(mutex_);
          if (!imu_queue_.empty()) {
            sample = imu_queue_.front();
            imu_queue_.pop_front();
            have_imu = true;
          } else {
            const auto wake = options_.next_control_reply
                ? std::min(next_session, Clock::now() + std::chrono::milliseconds(20)) : next_session;
            condition_.wait_until(lock, wake, [this] {
              return stopping_ || fatal_ || !image_queue_.empty() ||
                     !imu_queue_.empty() || post_send_hold_requested_;
            });
          }
        }
        if (have_imu && !send_imu(sample)) {
          mark_shutdown_imu();
          break;
        }
        continue;
      }

      // Reserve records in their exact wire order before launching the next
      // image preparation: current group, bounded IMU burst, optional periodic
      // SESSION, then the look-ahead group. The live encoder is never touched
      // by the preparation thread.
      std::vector<std::vector<std::uint8_t>> control_records;
      if (options_.next_control_reply) {
        for (unsigned i = 0; i < 4; ++i) {
          auto payload = options_.next_control_reply();
          if (payload.empty()) break;
          const auto now = static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
              Clock::now().time_since_epoch()).count());
          control_records.push_back(encoder->command(payload, now));
        }
      }
      stage_imus();
      const std::size_t imu_record_count = encode_pending_imus();
      std::vector<std::uint8_t> periodic_record;
      bool have_periodic = false;
      if (Clock::now() >= next_session) {
        periodic_record = encode_periodic_session();
        have_periodic = true;
      }

      RawFrameGroup next_group;
      if (take_queued_group(next_group)) {
        launch_preparation(std::move(next_group), true);
      }

      bool transfer_failed = false;
      const auto send_start = Clock::now();
      {
        std::lock_guard<std::mutex> lock(mutex_);
        ++metrics_.image_send_attempts;
      }
      std::array<ByteSlice, 4> image_slices{};
      std::size_t image_slice_count = 0;
      for (unsigned camera = 0; camera < 4; ++camera) {
        if ((current_group->group.camera_mask & (1U << camera)) == 0) continue;
        const auto& record = current_group->prepared.records[camera];
        image_slices[image_slice_count++] =
            ByteSlice{record.data(), record.size()};
      }
      std::size_t completed_image_slices = 0;
      if (stopped() ||
          !write_encoded_many(image_slices.data(), image_slice_count,
                              completed_image_slices)) {
        transfer_failed = true;
      }
      const auto send_wall = elapsed_nanoseconds(send_start, Clock::now());
      {
        std::lock_guard<std::mutex> lock(mutex_);
        metrics_.image_send_wall_nanoseconds += send_wall;
        metrics_.image_send_max_nanoseconds =
            std::max(metrics_.image_send_max_nanoseconds, send_wall);
      }
      if (!transfer_failed) {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          ++metrics_.image_groups_sent;
          observe_group_id(metrics_.image_sent_group_id_valid,
                           metrics_.image_first_sent_group_id,
                           metrics_.image_last_sent_group_id,
                           current_group->group.group_id);
        }
        drained_condition_.notify_all();
        current_group.reset();
      } else {
        retry_group = std::make_unique<RawFrameGroup>(
            std::move(current_group->group));
        current_group.reset();
      }

      if (!transfer_failed && !stopped()) {
        for (const auto& record : control_records) {
          if (!write_encoded(record)) { transfer_failed = true; break; }
        }
      }
      if (!transfer_failed && !stopped()) {
        std::size_t completed_imu_slices = 0;
        bool imus_written = true;
        if (imu_record_count != 0) {
          const auto imu_send_started = Clock::now();
          imus_written = write_encoded_many(
              imu_slices.data(), imu_record_count, completed_imu_slices);
          observe_imu_send(imu_record_count, imu_send_started);
        }
        for (std::size_t index = 0; index < completed_imu_slices; ++index) {
          pending_imus.pop_front();
        }
        if (completed_imu_slices != 0) {
          std::lock_guard<std::mutex> lock(mutex_);
          metrics_.imu_samples_sent += completed_imu_slices;
        }
        if (completed_imu_slices != 0) drained_condition_.notify_all();
        if (!imus_written) transfer_failed = true;
      }
      if (!transfer_failed && !stopped() && have_periodic) {
        const auto periodic_send_started = Clock::now();
        const bool periodic_written = write_encoded(periodic_record);
        observe_periodic_send(periodic_send_started);
        if (!periodic_written) {
          transfer_failed = true;
        } else {
          next_session = Clock::now() + options_.session_interval;
          std::lock_guard<std::mutex> lock(mutex_);
          ++metrics_.sessions_sent;
        }
      }

      if (lookahead_active) {
        auto work = take_preparation(true);
        const auto disposition = finish_preparation(
            *work, !transfer_failed && !stopped());
        if (disposition == PreparationDisposition::ready) {
          current_group = std::move(work);
        } else if (disposition == PreparationDisposition::stale) {
          deferred_group =
              std::make_unique<RawFrameGroup>(std::move(work->group));
        } else if (disposition == PreparationDisposition::fatal) {
          break;
        }
      }
    }
  } catch (const std::exception& exception) {
    mark_fatal(exception.what(), true);
  } catch (...) {
    mark_fatal("unknown asynchronous publisher failure", true);
  }

  // No accepted item may disappear merely because stop/fatal raced the one
  // bounded look-ahead slot. Join it, account deterministic failures, and mark
  // any still-live raw ownership as a whole-group shutdown drop.
  if (lookahead_active) {
    try {
      auto work = take_preparation(true);
      const auto disposition = finish_preparation(*work, false);
      if (disposition == PreparationDisposition::stale) {
        mark_shutdown_group(work->group);
      }
    } catch (...) {
      mark_fatal("failed to join image preparation pipeline", true);
    }
  }
  if (current_group) mark_shutdown_group(current_group->group);
  if (retry_group) mark_shutdown_group(*retry_group);
  if (deferred_group) mark_shutdown_group(*deferred_group);
  while (!pending_imus.empty()) {
    mark_shutdown_imu();
    pending_imus.pop_front();
  }
  if (stream) {
    collect_write_metrics(*stream);
    stream->close();
  }
  drained_condition_.notify_all();
}

}  // namespace orbvi::usb::board
