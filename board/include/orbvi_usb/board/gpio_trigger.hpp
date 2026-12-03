#pragma once

#include "orbvi_usb/board/thread_runtime.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace orbvi::usb::board {

constexpr unsigned kSoftwareTriggerGpio = 417;
constexpr unsigned kSoftwareTriggerFrequencyHz = 10;
constexpr unsigned kMaximumSoftwareTriggerFrequencyHz = 30;
constexpr std::uint64_t kSoftwareTriggerPulseWidthNs = 1000000ULL;
constexpr std::uint64_t kSoftwareTriggerLatenessLimitNs = 2000000ULL;

enum class RealtimeScheduling {
  disabled,
  try_fifo,
  require_fifo,
};

struct GpioSoftwareTriggerOptions {
  std::string sysfs_root = "/sys/class/gpio";
  std::chrono::milliseconds sysfs_ready_timeout{1000};
  std::chrono::milliseconds sysfs_poll_interval{5};
  // When enabled, exactly one pulse is emitted and the schedule is paused.
  // The owner waits for that pulse, performs RAW alignment / starts IIO, then
  // calls resume_after_warmup(). The configured phase is re-anchored on resume.
  bool pause_after_first_pulse = false;
  RealtimeScheduling realtime = RealtimeScheduling::try_fifo;
  int fifo_priority = 50;
  // The SC132GS external-slave mode is rated for at most 30 Hz. A lower
  // frequency is useful when the complete USB path has a lower sustained
  // throughput than its short-burst rate.
  unsigned frequency_hz = kSoftwareTriggerFrequencyHz;
  ThreadAffinityProfile thread_affinity_profile =
      ThreadAffinityProfile::none;
};

struct GpioSoftwareTriggerMetrics {
  std::uint64_t pulses = 0;
  std::uint64_t lateness_violations = 0;
  std::uint64_t skipped_deadlines = 0;
  std::uint64_t max_lateness_ns = 0;
  // Rising-edge intervals. Zero means fewer than two comparable pulses. The
  // intentional warmup pause is excluded by resetting the interval baseline.
  std::uint64_t min_interval_ns = 0;
  std::uint64_t max_interval_ns = 0;
  std::uint64_t fifo_failures = 0;
  bool fifo_active = false;
};

// Injectable boundary around legacy GPIO sysfs. The Linux implementation owns
// one value fd at a time. Tests use a fake backend to deterministically inject
// partial initialization and write failures without touching host GPIOs.
class GpioSysfsBackend {
 public:
  virtual ~GpioSysfsBackend() = default;
  virtual bool gpio_path_exists(unsigned gpio) = 0;
  virtual void export_gpio(unsigned gpio) = 0;
  virtual void wait_until_ready(unsigned gpio,
                                std::chrono::milliseconds timeout,
                                std::chrono::milliseconds poll_interval) = 0;
  virtual void set_direction_low(unsigned gpio) = 0;
  virtual void open_value(unsigned gpio) = 0;
  virtual void write_value(bool high) = 0;
  virtual void close_value() noexcept = 0;
  virtual void unexport_gpio(unsigned gpio) = 0;
};

std::unique_ptr<GpioSysfsBackend> make_linux_gpio_sysfs_backend(
    const std::string& sysfs_root);

class GpioSoftwareTrigger {
 public:
  explicit GpioSoftwareTrigger(
      GpioSoftwareTriggerOptions options = {},
      std::unique_ptr<GpioSysfsBackend> backend = {});
  ~GpioSoftwareTrigger();

  GpioSoftwareTrigger(const GpioSoftwareTrigger&) = delete;
  GpioSoftwareTrigger& operator=(const GpioSoftwareTrigger&) = delete;

  // Performs ownership checks and sysfs initialization synchronously, then
  // starts the pulse thread. A pre-existing gpio417 path is always refused.
  void start();
  void request_stop() noexcept;
  void join() noexcept;

  bool wait_for_first_pulse(std::chrono::milliseconds timeout);
  // Request a quiescent low interval without terminating GPIO ownership. The
  // worker completes an in-flight 1 ms high pulse, drives the line low, then
  // acknowledges the pause. A pause requested between pulses suppresses the
  // next rising edge. resume_after_warmup() re-anchors the 30 Hz schedule so
  // an intentional pause can never cause catch-up pulses.
  void request_pause() noexcept;
  bool wait_until_paused(std::chrono::milliseconds timeout);
  void resume_after_warmup() noexcept;

  [[nodiscard]] bool running() const noexcept;
  [[nodiscard]] std::string last_error() const;
  [[nodiscard]] std::string scheduling_warning() const;
  [[nodiscard]] GpioSoftwareTriggerMetrics metrics() const noexcept;

 private:
  void worker_main() noexcept;
  void run_pulses();
  void configure_realtime();
  void cleanup_gpio() noexcept;
  void remember_error(const std::string& error) noexcept;
  void mark_stopped() noexcept;

  GpioSoftwareTriggerOptions options_;
  std::unique_ptr<GpioSysfsBackend> backend_;
  mutable std::mutex mutex_;
  std::condition_variable condition_;
  std::thread worker_;
  std::atomic<bool> stop_requested_{false};
  bool start_attempted_ = false;
  bool running_ = false;
  bool owns_gpio_ = false;
  bool value_open_ = false;
  bool first_pulse_emitted_ = false;
  bool pause_requested_ = false;
  bool paused_low_ = false;
  std::string last_error_;
  std::string scheduling_warning_;
  GpioSoftwareTriggerMetrics metrics_;
};

}  // namespace orbvi::usb::board
