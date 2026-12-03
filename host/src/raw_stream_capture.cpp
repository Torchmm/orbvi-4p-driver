#include "orbvi_usb/raw_stream_capture.hpp"

#include <algorithm>
#include <cerrno>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

namespace orbvi::usb {
namespace {

struct FileState {
  int descriptor = -1;
  std::uint64_t committed_bytes = 0;
  std::string path;

  ~FileState() {
    if (descriptor >= 0) (void)::close(descriptor);
  }
};

std::string errno_message(const char* operation, int number) {
  return std::string(operation) + ": " + std::strerror(number);
}

void validate_options(const RawStreamCaptureOptions& options) {
  if ((!options.complete_on_finish && options.maximum_bytes == 0) ||
      options.maximum_bytes > kMaximumRawStreamCaptureBytes) {
    throw std::invalid_argument("invalid raw capture byte limit");
  }
  if (options.queue_capacity_bytes == 0 ||
      options.maximum_record_bytes < 2) {
    throw std::invalid_argument("invalid raw capture memory limits");
  }
}

bool rollback_record(FileState& file, std::uint64_t offset,
                     std::string& error, const std::string& cause) noexcept {
  if (offset <= static_cast<std::uint64_t>(
                    std::numeric_limits<off_t>::max()) &&
      ::ftruncate(file.descriptor, static_cast<off_t>(offset)) == 0) {
    error = cause + "; partial record rolled back";
    return false;
  }

  const int truncate_error = errno;
  (void)::close(file.descriptor);
  file.descriptor = -1;
  const bool removed = ::unlink(file.path.c_str()) == 0 || errno == ENOENT;
  error = cause + "; rollback failed: " + std::strerror(truncate_error) +
          (removed ? "; capture file removed to avoid a partial record"
                   : "; capture file removal also failed");
  return false;
}

RawStreamCaptureIo file_io(const std::string& path) {
  if (path.empty()) throw std::invalid_argument("capture path is empty");
  const int descriptor =
      ::open(path.c_str(),
             O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC | O_NOFOLLOW |
                 O_NONBLOCK,
             0644);
  if (descriptor < 0) {
    throw std::runtime_error(errno_message("cannot open capture file", errno));
  }
  struct stat metadata {};
  if (::fstat(descriptor, &metadata) != 0) {
    const int saved = errno;
    (void)::close(descriptor);
    throw std::runtime_error(errno_message("cannot inspect capture file", saved));
  }
  if (!S_ISREG(metadata.st_mode)) {
    (void)::close(descriptor);
    throw std::runtime_error("capture destination is not a regular file");
  }

  auto file = std::make_shared<FileState>();
  file->descriptor = descriptor;
  file->path = path;
  RawStreamCaptureIo io;
  io.commit_chunk =
      [file](const std::uint8_t* data, std::size_t size,
             std::string& error) noexcept {
        if (file->descriptor < 0 || !data || size == 0 || data[size - 1U] != 0) {
          error = "invalid delimiter-terminated capture chunk";
          return false;
        }
        if (file->committed_bytes >
            static_cast<std::uint64_t>(std::numeric_limits<off_t>::max()) -
                size) {
          error = "capture file offset exceeds off_t";
          return false;
        }
        const std::uint64_t record_start = file->committed_bytes;
        std::size_t written = 0;
        while (written < size) {
          const auto offset = static_cast<off_t>(record_start + written);
          const ssize_t result =
              ::pwrite(file->descriptor, data + written, size - written, offset);
          if (result > 0) {
            written += static_cast<std::size_t>(result);
            continue;
          }
          if (result < 0 && errno == EINTR) continue;
          const int saved = result == 0 ? EIO : errno;
          return rollback_record(*file, record_start, error,
                                 errno_message("capture write failed", saved));
        }
        file->committed_bytes += size;
        error.clear();
        return true;
      };
  io.finish = [file](std::string& error) noexcept {
    if (file->descriptor < 0) {
      error = "capture file is unavailable";
      return false;
    }
    bool success = true;
    if (file->committed_bytes >
            static_cast<std::uint64_t>(std::numeric_limits<off_t>::max()) ||
        ::ftruncate(file->descriptor,
                    static_cast<off_t>(file->committed_bytes)) != 0) {
      error = errno_message("cannot finalize capture length", errno);
      success = false;
    } else if (::fsync(file->descriptor) != 0) {
      error = errno_message("cannot flush capture file", errno);
      success = false;
    }
    if (::close(file->descriptor) != 0 && success) {
      error = errno_message("cannot close capture file", errno);
      success = false;
    }
    file->descriptor = -1;
    if (success) error.clear();
    return success;
  };
  return io;
}

RawStreamCaptureIo checked_file_io(const RawStreamCaptureOptions& options) {
  validate_options(options);
  return file_io(options.path);
}

}  // namespace

class RawStreamCapture::Impl {
 public:
  Impl(RawStreamCaptureOptions options, RawStreamCaptureIo io)
      : options_(std::move(options)), io_(std::move(io)) {
    validate_options(options_);
    if (!io_.commit_chunk || !io_.finish) {
      throw std::invalid_argument("raw capture I/O callbacks are incomplete");
    }
    worker_ = std::thread(&Impl::run, this);
  }

  ~Impl() { (void)finish(); }

  void feed(const std::uint8_t* data, std::size_t size) noexcept {
    if (size == 0) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (failed_ || input_complete_ || stopping_) return;
    if (!data) {
      fail_locked("capture received a null input buffer");
      return;
    }
    try {
      const std::uint8_t* cursor = data;
      const std::uint8_t* const end = data + size;
      if (!aligned_) {
        const auto* delimiter =
            std::find(cursor, end, static_cast<std::uint8_t>(0));
        discarded_prefix_bytes_ +=
            static_cast<std::uint64_t>(delimiter - cursor);
        if (delimiter == end) return;
        aligned_ = true;
        ever_aligned_ = true;
        if (!enqueue_locked(std::vector<std::uint8_t>{0})) return;
        cursor = delimiter + 1;
        if (!options_.complete_on_finish &&
            accepted_bytes_ >= options_.maximum_bytes) {
          reach_target_locked();
          return;
        }
      }

      while (cursor != end && !failed_ && !input_complete_) {
        const auto* delimiter =
            std::find(cursor, end, static_cast<std::uint8_t>(0));
        const std::size_t segment =
            static_cast<std::size_t>(delimiter - cursor);
        const std::size_t delimiter_bytes = delimiter == end ? 0U : 1U;
        if (pending_record_.size() > options_.maximum_record_bytes - 1U ||
            segment > options_.maximum_record_bytes - 1U -
                          pending_record_.size() ||
            (delimiter_bytes != 0 &&
             pending_record_.size() + segment + 1U >
                 options_.maximum_record_bytes)) {
          fail_locked("COBS record exceeds capture record limit");
          return;
        }
        pending_record_.insert(pending_record_.end(), cursor, delimiter);
        if (delimiter == end) return;
        pending_record_.push_back(0);
        if (!enqueue_locked(std::move(pending_record_))) return;
        pending_record_.clear();
        cursor = delimiter + 1;
        if (!options_.complete_on_finish &&
            accepted_bytes_ >= options_.maximum_bytes) {
          reach_target_locked();
          return;
        }
      }
    } catch (const std::exception& exception) {
      fail_locked(std::string("capture buffering failed: ") + exception.what());
    } catch (...) {
      fail_locked("capture buffering failed");
    }
  }

  void reset_input_alignment() noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    if (failed_ || input_complete_ || stopping_) return;
    discarded_partial_bytes_ += pending_record_.size();
    pending_record_.clear();
    aligned_ = false;
  }

  bool finish() noexcept {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (finished_) return complete_;
      if (!input_complete_ && !failed_) {
        discarded_partial_bytes_ += pending_record_.size();
        pending_record_.clear();
        if (options_.complete_on_finish && ever_aligned_ &&
            accepted_bytes_ > 1U) {
          input_complete_ = true;
          completed_on_finish_ = true;
        } else if (options_.complete_on_finish) {
          fail_locked("capture ended without a complete COBS record");
        } else {
          fail_locked(
              "capture ended before the requested byte limit and closing delimiter");
        }
      }
      stopping_ = true;
      condition_.notify_all();
    }
    if (worker_.joinable()) worker_.join();

    std::string final_error;
    bool finalized = false;
    try {
      finalized = io_.finish(final_error);
    } catch (const std::exception& exception) {
      final_error = std::string("capture finalizer threw: ") + exception.what();
    } catch (...) {
      final_error = "capture finalizer threw";
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (!finalized) {
      fail_locked(final_error.empty() ? "capture finalization failed"
                                     : final_error);
    }
    finished_ = true;
    complete_ = input_complete_ && !failed_ &&
                written_bytes_ == accepted_bytes_ && finalized;
    return complete_;
  }

  bool terminal() const noexcept {
    std::lock_guard<std::mutex> lock(mutex_);
    return input_complete_ || failed_;
  }

  RawStreamCaptureSnapshot snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    RawStreamCaptureSnapshot result;
    result.maximum_bytes = options_.maximum_bytes;
    result.accepted_bytes = accepted_bytes_;
    result.written_bytes = written_bytes_;
    result.discarded_prefix_bytes = discarded_prefix_bytes_;
    result.discarded_partial_bytes = discarded_partial_bytes_;
    result.committed_chunks = committed_chunks_;
    result.queued_bytes = queued_bytes_;
    result.queue_high_water_bytes = queue_high_water_bytes_;
    result.start_boundary_seen = ever_aligned_;
    result.target_boundary_reached =
        input_complete_ && !options_.complete_on_finish;
    result.completed_on_finish = completed_on_finish_;
    result.finished = finished_;
    result.complete = complete_;
    result.failed = failed_;
    result.error = error_;
    return result;
  }

 private:
  bool enqueue_locked(std::vector<std::uint8_t>&& chunk) {
    if (chunk.empty() || chunk.back() != 0) {
      fail_locked("capture attempted to queue a non-delimited chunk");
      return false;
    }
    if (chunk.size() > options_.queue_capacity_bytes ||
        queued_bytes_ > options_.queue_capacity_bytes - chunk.size()) {
      fail_locked("capture writer queue overflow");
      return false;
    }
    if (accepted_bytes_ >
        std::numeric_limits<std::uint64_t>::max() - chunk.size()) {
      fail_locked("capture byte counter overflow");
      return false;
    }
    accepted_bytes_ += chunk.size();
    queued_bytes_ += chunk.size();
    queue_high_water_bytes_ =
        std::max(queue_high_water_bytes_, queued_bytes_);
    queue_.push_back(std::move(chunk));
    condition_.notify_one();
    return true;
  }

  void reach_target_locked() noexcept {
    input_complete_ = true;
    stopping_ = true;
    condition_.notify_all();
  }

  void fail_locked(std::string error) noexcept {
    if (!failed_) error_ = std::move(error);
    failed_ = true;
    stopping_ = true;
    pending_record_.clear();
    condition_.notify_all();
  }

  void run() noexcept {
    for (;;) {
      std::vector<std::uint8_t> chunk;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        condition_.wait(lock, [this] { return stopping_ || !queue_.empty(); });
        if (queue_.empty()) return;
        chunk = std::move(queue_.front());
        queue_.pop_front();
        queued_bytes_ -= chunk.size();
      }

      std::string write_error;
      bool committed = false;
      try {
        committed = io_.commit_chunk(chunk.data(), chunk.size(), write_error);
      } catch (const std::exception& exception) {
        write_error = std::string("capture writer threw: ") + exception.what();
      } catch (...) {
        write_error = "capture writer threw";
      }
      std::lock_guard<std::mutex> lock(mutex_);
      if (!committed) {
        queued_bytes_ = 0;
        queue_.clear();
        fail_locked(write_error.empty() ? "capture write failed" : write_error);
        return;
      }
      written_bytes_ += chunk.size();
      ++committed_chunks_;
    }
  }

  RawStreamCaptureOptions options_;
  RawStreamCaptureIo io_;
  mutable std::mutex mutex_;
  std::condition_variable condition_;
  std::deque<std::vector<std::uint8_t>> queue_;
  std::vector<std::uint8_t> pending_record_;
  std::size_t queued_bytes_ = 0;
  std::size_t queue_high_water_bytes_ = 0;
  std::uint64_t accepted_bytes_ = 0;
  std::uint64_t written_bytes_ = 0;
  std::uint64_t discarded_prefix_bytes_ = 0;
  std::uint64_t discarded_partial_bytes_ = 0;
  std::uint64_t committed_chunks_ = 0;
  bool aligned_ = false;
  bool ever_aligned_ = false;
  bool input_complete_ = false;
  bool completed_on_finish_ = false;
  bool stopping_ = false;
  bool failed_ = false;
  bool finished_ = false;
  bool complete_ = false;
  std::string error_;
  std::thread worker_;
};

RawStreamCapture::RawStreamCapture(RawStreamCaptureOptions options)
    : RawStreamCapture(options, checked_file_io(options)) {}

RawStreamCapture::RawStreamCapture(RawStreamCaptureOptions options,
                                   RawStreamCaptureIo io)
    : impl_(std::make_unique<Impl>(std::move(options), std::move(io))) {}

RawStreamCapture::~RawStreamCapture() = default;

void RawStreamCapture::feed(const std::uint8_t* data,
                            std::size_t size) noexcept {
  impl_->feed(data, size);
}

void RawStreamCapture::reset_input_alignment() noexcept {
  impl_->reset_input_alignment();
}

bool RawStreamCapture::finish() noexcept { return impl_->finish(); }

bool RawStreamCapture::terminal() const noexcept { return impl_->terminal(); }

RawStreamCaptureSnapshot RawStreamCapture::snapshot() const {
  return impl_->snapshot();
}

}  // namespace orbvi::usb
