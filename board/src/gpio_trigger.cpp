#include "orbvi_usb/board/gpio_trigger.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <stdexcept>
#include <sys/stat.h>
#include <system_error>
#include <thread>
#include <time.h>
#include <unistd.h>
#include <utility>

namespace orbvi::usb::board {
namespace {

constexpr std::uint64_t kNanosecondsPerSecond = 1000000000ULL;

[[noreturn]] void throw_errno(const std::string& operation,
                              int error = errno) {
  throw std::system_error(error, std::generic_category(), operation);
}

void close_fd(int fd) noexcept {
  if (fd < 0) return;
  // On Linux an EINTR close has already released the descriptor; retrying can
  // accidentally close a descriptor reused by another thread.
  static_cast<void>(::close(fd));
}

void write_all(int fd, const char* data, std::size_t size,
               const std::string& operation) {
  std::size_t offset = 0;
  while (offset < size) {
    const ssize_t count = ::write(fd, data + offset, size - offset);
    if (count > 0) {
      offset += static_cast<std::size_t>(count);
      continue;
    }
    if (count < 0 && errno == EINTR) continue;
    if (count == 0) throw std::runtime_error(operation + ": zero-byte write");
    throw_errno(operation);
  }
}

void write_control_file(const std::string& path, const std::string& value) {
  const int fd = ::open(path.c_str(), O_WRONLY | O_CLOEXEC);
  if (fd < 0) throw_errno("open(" + path + ")");
  try {
    write_all(fd, value.data(), value.size(), "write(" + path + ")");
  } catch (...) {
    close_fd(fd);
    throw;
  }
  close_fd(fd);
}

class LinuxGpioSysfsBackend final : public GpioSysfsBackend {
 public:
  explicit LinuxGpioSysfsBackend(std::string root) : root_(std::move(root)) {}
  ~LinuxGpioSysfsBackend() override { close_value(); }

  bool gpio_path_exists(unsigned gpio) override {
    const std::string path = gpio_path(gpio);
    struct stat status {};
    if (::lstat(path.c_str(), &status) == 0) return true;
    if (errno == ENOENT) return false;
    throw_errno("lstat(" + path + ")");
  }

  void export_gpio(unsigned gpio) override {
    write_control_file(root_ + "/export", std::to_string(gpio));
  }

  void wait_until_ready(unsigned gpio, std::chrono::milliseconds timeout,
                        std::chrono::milliseconds poll_interval) override {
    const std::string base = gpio_path(gpio);
    const std::string direction = base + "/direction";
    const std::string value = base + "/value";
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (true) {
      if (::access(direction.c_str(), F_OK) == 0 &&
          ::access(value.c_str(), F_OK) == 0) {
        return;
      }
      if (std::chrono::steady_clock::now() >= deadline) {
        throw std::runtime_error("timed out waiting for " + base);
      }
      std::this_thread::sleep_for(poll_interval);
    }
  }

  void set_direction_low(unsigned gpio) override {
    write_control_file(gpio_path(gpio) + "/direction", "low");
  }

  void open_value(unsigned gpio) override {
    if (value_fd_ >= 0) {
      throw std::logic_error("GPIO value fd is already open");
    }
    const std::string path = gpio_path(gpio) + "/value";
    value_fd_ = ::open(path.c_str(), O_WRONLY | O_CLOEXEC);
    if (value_fd_ < 0) throw_errno("open(" + path + ")");
    value_path_ = path;
  }

  void write_value(bool high) override {
    if (value_fd_ < 0) throw std::logic_error("GPIO value fd is not open");
    if (::lseek(value_fd_, 0, SEEK_SET) < 0 && errno != ESPIPE) {
      throw_errno("lseek(" + value_path_ + ")");
    }
    const char value = high ? '1' : '0';
    write_all(value_fd_, &value, 1, "write(" + value_path_ + ")");
  }

  void close_value() noexcept override {
    close_fd(value_fd_);
    value_fd_ = -1;
    value_path_.clear();
  }

  void unexport_gpio(unsigned gpio) override {
    write_control_file(root_ + "/unexport", std::to_string(gpio));
  }

 private:
  std::string gpio_path(unsigned gpio) const {
    return root_ + "/gpio" + std::to_string(gpio);
  }

  std::string root_;
  std::string value_path_;
  int value_fd_ = -1;
};

std::uint64_t monotonic_now_ns() {
  timespec value{};
  if (::clock_gettime(CLOCK_MONOTONIC, &value) != 0) {
    throw_errno("clock_gettime(CLOCK_MONOTONIC)");
  }
  return static_cast<std::uint64_t>(value.tv_sec) * kNanosecondsPerSecond +
         static_cast<std::uint64_t>(value.tv_nsec);
}

timespec to_timespec(std::uint64_t nanoseconds) noexcept {
  timespec result{};
  result.tv_sec = static_cast<time_t>(nanoseconds / kNanosecondsPerSecond);
  result.tv_nsec =
      static_cast<long>(nanoseconds % kNanosecondsPerSecond);
  return result;
}

bool sleep_until(std::uint64_t deadline_ns,
                 const std::atomic<bool>& stop_requested) {
  if (stop_requested.load(std::memory_order_acquire)) return false;
  const timespec deadline = to_timespec(deadline_ns);
  while (true) {
    const int result =
        ::clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, nullptr);
    if (result == 0) break;
    if (result == EINTR) {
      if (stop_requested.load(std::memory_order_acquire)) return false;
      continue;
    }
    throw std::system_error(result, std::generic_category(),
                            "clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME)");
  }
  return !stop_requested.load(std::memory_order_acquire);
}

struct PeriodicDeadline {
  explicit PeriodicDeadline(unsigned configured_frequency_hz)
      : frequency_hz(configured_frequency_hz),
        period_base_ns(kNanosecondsPerSecond / configured_frequency_hz),
        period_remainder_ns(kNanosecondsPerSecond % configured_frequency_hz) {}

  const unsigned frequency_hz;
  const std::uint64_t period_base_ns;
  const std::uint64_t period_remainder_ns;
  std::uint64_t nanoseconds = 0;
  std::uint64_t remainder = 0;

  void reanchor(std::uint64_t now_ns) noexcept {
    nanoseconds = now_ns;
    remainder = 0;
    advance();
  }

  void advance() noexcept {
    nanoseconds += period_base_ns;
    remainder += period_remainder_ns;
    if (remainder >= frequency_hz) {
      ++nanoseconds;
      remainder -= frequency_hz;
    }
  }
};

}  // namespace

std::unique_ptr<GpioSysfsBackend> make_linux_gpio_sysfs_backend(
    const std::string& sysfs_root) {
  if (sysfs_root.empty()) {
    throw std::invalid_argument("GPIO sysfs root is empty");
  }
  return std::make_unique<LinuxGpioSysfsBackend>(sysfs_root);
}

GpioSoftwareTrigger::GpioSoftwareTrigger(
    GpioSoftwareTriggerOptions options,
    std::unique_ptr<GpioSysfsBackend> backend)
    : options_(std::move(options)), backend_(std::move(backend)) {
  if (options_.sysfs_root.empty() ||
      options_.sysfs_ready_timeout.count() <= 0 ||
      options_.sysfs_poll_interval.count() <= 0 ||
      options_.frequency_hz == 0 ||
      options_.frequency_hz > kMaximumSoftwareTriggerFrequencyHz) {
    throw std::invalid_argument("invalid GPIO software-trigger sysfs options");
  }
  if (options_.realtime != RealtimeScheduling::disabled) {
    const int minimum = ::sched_get_priority_min(SCHED_FIFO);
    const int maximum = ::sched_get_priority_max(SCHED_FIFO);
    if (minimum < 0 || maximum < 0) {
      throw_errno("sched_get_priority_(min|max)(SCHED_FIFO)");
    }
    if (options_.fifo_priority < minimum ||
        options_.fifo_priority > maximum) {
      throw std::invalid_argument("SCHED_FIFO priority is outside host range");
    }
  }
  if (!backend_) {
    backend_ = make_linux_gpio_sysfs_backend(options_.sysfs_root);
  }
}

GpioSoftwareTrigger::~GpioSoftwareTrigger() {
  request_stop();
  join();
  // Handles destruction after a synchronous start() failure as well as an
  // object which was initialized but whose worker could not be constructed.
  cleanup_gpio();
}

void GpioSoftwareTrigger::start() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (start_attempted_) {
      throw std::logic_error("GPIO software trigger can only be started once");
    }
    start_attempted_ = true;
  }
  stop_requested_.store(false, std::memory_order_release);
  try {
    if (backend_->gpio_path_exists(kSoftwareTriggerGpio)) {
      throw std::runtime_error(
          "gpio417 already exists; refusing to use or unexport another owner");
    }
    backend_->export_gpio(kSoftwareTriggerGpio);
    owns_gpio_ = true;
    backend_->wait_until_ready(kSoftwareTriggerGpio,
                               options_.sysfs_ready_timeout,
                               options_.sysfs_poll_interval);
    backend_->set_direction_low(kSoftwareTriggerGpio);
    backend_->open_value(kSoftwareTriggerGpio);
    value_open_ = true;
    backend_->write_value(false);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      running_ = true;
    }
    worker_ = std::thread(&GpioSoftwareTrigger::worker_main, this);
  } catch (const std::exception& exception) {
    remember_error(exception.what());
    cleanup_gpio();
    mark_stopped();
    throw;
  }
}

void GpioSoftwareTrigger::request_stop() noexcept {
  stop_requested_.store(true, std::memory_order_release);
  condition_.notify_all();
}

void GpioSoftwareTrigger::join() noexcept {
  if (!worker_.joinable() || worker_.get_id() == std::this_thread::get_id()) {
    return;
  }
  try {
    worker_.join();
  } catch (const std::exception& exception) {
    remember_error(std::string("join GPIO trigger: ") + exception.what());
  }
}

bool GpioSoftwareTrigger::wait_for_first_pulse(
    std::chrono::milliseconds timeout) {
  std::unique_lock<std::mutex> lock(mutex_);
  condition_.wait_for(lock, timeout, [this] {
    return first_pulse_emitted_ || !running_ || !last_error_.empty();
  });
  return first_pulse_emitted_;
}

void GpioSoftwareTrigger::request_pause() noexcept {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pause_requested_ = true;
  }
  condition_.notify_all();
}

bool GpioSoftwareTrigger::wait_until_paused(
    std::chrono::milliseconds timeout) {
  std::unique_lock<std::mutex> lock(mutex_);
  condition_.wait_for(lock, timeout, [this] {
    return paused_low_ || !running_ || !last_error_.empty();
  });
  return paused_low_;
}

void GpioSoftwareTrigger::resume_after_warmup() noexcept {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pause_requested_ = false;
  }
  condition_.notify_all();
}

bool GpioSoftwareTrigger::running() const noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  return running_;
}

std::string GpioSoftwareTrigger::last_error() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return last_error_;
}

std::string GpioSoftwareTrigger::scheduling_warning() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return scheduling_warning_;
}

GpioSoftwareTriggerMetrics GpioSoftwareTrigger::metrics() const noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  return metrics_;
}

void GpioSoftwareTrigger::worker_main() noexcept {
  try {
    std::string thread_error;
    if (!configure_current_thread(
            options_.thread_affinity_profile,
            ProducerThreadRole::main_auxiliary, 0, "x5us-trigger",
            thread_error)) {
      throw std::runtime_error("trigger thread runtime: " + thread_error);
    }
    configure_realtime();
    run_pulses();
  } catch (const std::exception& exception) {
    remember_error(exception.what());
    stop_requested_.store(true, std::memory_order_release);
  } catch (...) {
    remember_error("unknown GPIO software-trigger worker failure");
    stop_requested_.store(true, std::memory_order_release);
  }
  cleanup_gpio();
  mark_stopped();
}

void GpioSoftwareTrigger::configure_realtime() {
  if (options_.realtime == RealtimeScheduling::disabled) return;
  sched_param parameters{};
  parameters.sched_priority = options_.fifo_priority;
  const int result =
      ::pthread_setschedparam(::pthread_self(), SCHED_FIFO, &parameters);
  if (result == 0) {
    std::lock_guard<std::mutex> lock(mutex_);
    metrics_.fifo_active = true;
    return;
  }

  const std::string message =
      std::string("pthread_setschedparam(SCHED_FIFO): ") +
      std::strerror(result);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++metrics_.fifo_failures;
    scheduling_warning_ = message;
  }
  if (options_.realtime == RealtimeScheduling::require_fifo) {
    throw std::system_error(result, std::generic_category(),
                            "pthread_setschedparam(SCHED_FIFO)");
  }
}

void GpioSoftwareTrigger::run_pulses() {
  PeriodicDeadline deadline(options_.frequency_hz);
  deadline.reanchor(monotonic_now_ns());
  std::uint64_t previous_rise_ns = 0;

  enum class PauseResult { not_requested, resumed, stopped };
  const auto pause_if_requested = [&]() {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!pause_requested_) return PauseResult::not_requested;
    paused_low_ = true;
    condition_.notify_all();
    condition_.wait(lock, [this] {
      return stop_requested_.load(std::memory_order_acquire) ||
             !pause_requested_;
    });
    paused_low_ = false;
    condition_.notify_all();
    if (stop_requested_.load(std::memory_order_acquire)) {
      return PauseResult::stopped;
    }
    lock.unlock();

    // The intentional pause is not jitter and must not result in a catch-up
    // burst. Start a fresh interval and exclude the pause from edge metrics.
    previous_rise_ns = 0;
    deadline.reanchor(monotonic_now_ns());
    return PauseResult::resumed;
  };

  while (!stop_requested_.load(std::memory_order_acquire)) {
    auto pause_result = pause_if_requested();
    if (pause_result == PauseResult::stopped) break;
    if (pause_result == PauseResult::resumed) continue;
    if (!sleep_until(deadline.nanoseconds, stop_requested_)) break;
    if (stop_requested_.load(std::memory_order_acquire)) break;
    // request_pause() may arrive while clock_nanosleep is in progress. Check
    // again before raising the line so the next edge is suppressed.
    pause_result = pause_if_requested();
    if (pause_result == PauseResult::stopped) break;
    if (pause_result == PauseResult::resumed) continue;

    backend_->write_value(true);
    const std::uint64_t rise_ns = monotonic_now_ns();
    const std::uint64_t lateness_ns =
        rise_ns > deadline.nanoseconds ? rise_ns - deadline.nanoseconds : 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      metrics_.max_lateness_ns =
          std::max(metrics_.max_lateness_ns, lateness_ns);
      if (lateness_ns > kSoftwareTriggerLatenessLimitNs) {
        ++metrics_.lateness_violations;
      }
      if (previous_rise_ns != 0) {
        const std::uint64_t interval_ns = rise_ns - previous_rise_ns;
        if (metrics_.min_interval_ns == 0 ||
            interval_ns < metrics_.min_interval_ns) {
          metrics_.min_interval_ns = interval_ns;
        }
        metrics_.max_interval_ns =
            std::max(metrics_.max_interval_ns, interval_ns);
      }
    }

    // Even when stop is requested during the high interval, always attempt
    // the low write before leaving the loop.
    static_cast<void>(sleep_until(rise_ns + kSoftwareTriggerPulseWidthNs,
                                  stop_requested_));
    backend_->write_value(false);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ++metrics_.pulses;
      if (!first_pulse_emitted_) {
        first_pulse_emitted_ = true;
        condition_.notify_all();
      }
    }
    previous_rise_ns = rise_ns;

    if (options_.pause_after_first_pulse && metrics().pulses == 1) {
      request_pause();
      pause_result = pause_if_requested();
      if (pause_result == PauseResult::stopped) break;
      continue;
    }

    deadline.advance();
    const std::uint64_t now_ns = monotonic_now_ns();
    if (deadline.nanoseconds <= now_ns) {
      // Count nominal periods which elapsed, but re-anchor instead of emitting
      // missed pulses back-to-back. This is the explicit no-catch-up policy.
      const std::uint64_t behind_ns = now_ns - deadline.nanoseconds;
      const std::uint64_t skipped = behind_ns / deadline.period_base_ns + 1U;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        metrics_.skipped_deadlines += skipped;
      }
      deadline.reanchor(now_ns);
    }
  }
}

void GpioSoftwareTrigger::cleanup_gpio() noexcept {
  if (value_open_) {
    try {
      backend_->write_value(false);
    } catch (const std::exception& exception) {
      remember_error(std::string("drive gpio417 low during cleanup: ") +
                     exception.what());
    } catch (...) {
      remember_error("drive gpio417 low during cleanup: unknown failure");
    }
    backend_->close_value();
    value_open_ = false;
  }
  if (owns_gpio_) {
    try {
      backend_->unexport_gpio(kSoftwareTriggerGpio);
      owns_gpio_ = false;
    } catch (const std::exception& exception) {
      remember_error(std::string("unexport gpio417 during cleanup: ") +
                     exception.what());
    } catch (...) {
      remember_error("unexport gpio417 during cleanup: unknown failure");
    }
  }
}

void GpioSoftwareTrigger::remember_error(const std::string& error) noexcept {
  try {
    std::lock_guard<std::mutex> lock(mutex_);
    if (last_error_.empty()) {
      last_error_ = error;
    } else if (!error.empty() && last_error_.find(error) == std::string::npos) {
      last_error_ += "; " + error;
    }
  } catch (...) {
  }
}

void GpioSoftwareTrigger::mark_stopped() noexcept {
  try {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      running_ = false;
    }
    condition_.notify_all();
  } catch (...) {
  }
}

}  // namespace orbvi::usb::board
