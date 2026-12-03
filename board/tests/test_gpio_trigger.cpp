#include "orbvi_usb/board/gpio_trigger.hpp"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace board = orbvi::usb::board;
using namespace std::chrono_literals;

namespace {

void check(bool value, const char* expression, int line) {
  if (!value) {
    throw std::runtime_error("check failed at line " + std::to_string(line) +
                             ": " + expression);
  }
}

#define CHECK(expression) check(static_cast<bool>(expression), #expression, __LINE__)

template <typename Callable>
void expect_failure(Callable&& callable) {
  try {
    callable();
  } catch (const std::exception&) {
    return;
  }
  throw std::runtime_error("expected operation to fail");
}

class FakeGpioSysfs final : public board::GpioSysfsBackend {
 public:
  struct Snapshot {
    std::size_t exports = 0;
    std::size_t waits = 0;
    std::size_t direction_lows = 0;
    std::size_t opens = 0;
    std::size_t writes = 0;
    std::size_t closes = 0;
    std::size_t unexports = 0;
    bool level_high = false;
    std::vector<bool> levels;
    std::vector<std::uint64_t> level_change_ns;
  };

  bool gpio_path_exists(unsigned gpio) override {
    check_gpio(gpio);
    std::lock_guard<std::mutex> lock(mutex_);
    return existing_owner_;
  }

  void export_gpio(unsigned gpio) override {
    check_gpio(gpio);
    std::lock_guard<std::mutex> lock(mutex_);
    ++state_.exports;
    if (fail_export_) throw std::runtime_error("injected export failure");
    exported_ = true;
  }

  void wait_until_ready(unsigned gpio, std::chrono::milliseconds,
                        std::chrono::milliseconds) override {
    check_gpio(gpio);
    std::lock_guard<std::mutex> lock(mutex_);
    ++state_.waits;
    if (fail_wait_) throw std::runtime_error("injected ready failure");
  }

  void set_direction_low(unsigned gpio) override {
    check_gpio(gpio);
    std::lock_guard<std::mutex> lock(mutex_);
    ++state_.direction_lows;
    state_.level_high = false;
    if (fail_direction_) {
      throw std::runtime_error("injected direction failure");
    }
  }

  void open_value(unsigned gpio) override {
    check_gpio(gpio);
    std::lock_guard<std::mutex> lock(mutex_);
    ++state_.opens;
    if (fail_open_) throw std::runtime_error("injected open failure");
    value_open_ = true;
  }

  void write_value(bool high) override {
    std::chrono::milliseconds delay{0};
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!value_open_) throw std::runtime_error("fake value is not open");
      ++state_.writes;
      const std::size_t call = state_.writes;
      if (fail_write_call_ != 0 && call == fail_write_call_) {
        condition_.notify_all();
        throw std::runtime_error("injected value write failure");
      }
      state_.level_high = high;
      state_.levels.push_back(high);
      state_.level_change_ns.push_back(static_cast<std::uint64_t>(
          std::chrono::duration_cast<std::chrono::nanoseconds>(
              std::chrono::steady_clock::now().time_since_epoch())
              .count()));
      if (delay_write_call_ != 0 && call == delay_write_call_) {
        delay = write_delay_;
      }
      condition_.notify_all();
    }
    if (delay.count() != 0) std::this_thread::sleep_for(delay);
  }

  void close_value() noexcept override {
    std::lock_guard<std::mutex> lock(mutex_);
    if (value_open_) ++state_.closes;
    value_open_ = false;
    condition_.notify_all();
  }

  void unexport_gpio(unsigned gpio) override {
    check_gpio(gpio);
    std::lock_guard<std::mutex> lock(mutex_);
    ++state_.unexports;
    exported_ = false;
    condition_.notify_all();
    if (fail_unexport_) {
      throw std::runtime_error("injected unexport failure");
    }
  }

  void set_existing_owner(bool value) {
    std::lock_guard<std::mutex> lock(mutex_);
    existing_owner_ = value;
  }
  void set_fail_open(bool value) {
    std::lock_guard<std::mutex> lock(mutex_);
    fail_open_ = value;
  }
  void set_fail_write_call(std::size_t call) {
    std::lock_guard<std::mutex> lock(mutex_);
    fail_write_call_ = call;
  }
  void set_write_delay(std::size_t call, std::chrono::milliseconds delay) {
    std::lock_guard<std::mutex> lock(mutex_);
    delay_write_call_ = call;
    write_delay_ = delay;
  }

  bool wait_for_writes(std::size_t writes, std::chrono::milliseconds timeout) {
    std::unique_lock<std::mutex> lock(mutex_);
    return condition_.wait_for(lock, timeout,
                               [&] { return state_.writes >= writes; });
  }

  bool wait_for_unexport(std::chrono::milliseconds timeout) {
    std::unique_lock<std::mutex> lock(mutex_);
    return condition_.wait_for(lock, timeout,
                               [&] { return state_.unexports != 0; });
  }

  Snapshot snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_;
  }

 private:
  static void check_gpio(unsigned gpio) {
    if (gpio != board::kSoftwareTriggerGpio) {
      throw std::runtime_error("unexpected fake GPIO number");
    }
  }

  mutable std::mutex mutex_;
  std::condition_variable condition_;
  Snapshot state_;
  bool existing_owner_ = false;
  bool exported_ = false;
  bool value_open_ = false;
  bool fail_export_ = false;
  bool fail_wait_ = false;
  bool fail_direction_ = false;
  bool fail_open_ = false;
  bool fail_unexport_ = false;
  std::size_t fail_write_call_ = 0;
  std::size_t delay_write_call_ = 0;
  std::chrono::milliseconds write_delay_{0};
};

board::GpioSoftwareTriggerOptions test_options() {
  board::GpioSoftwareTriggerOptions result;
  result.sysfs_root = "/unused/fake-gpio";
  result.sysfs_ready_timeout = 50ms;
  result.sysfs_poll_interval = 1ms;
  result.realtime = board::RealtimeScheduling::disabled;
  // These scheduler stress cases deliberately exercise the maximum rate.
  result.frequency_hz = 30;
  return result;
}

class TemporaryDirectory {
 public:
  TemporaryDirectory() {
    std::string pattern = "/tmp/orbvi-gpio-test-XXXXXX";
    path_buffer_.assign(pattern.begin(), pattern.end());
    path_buffer_.push_back('\0');
    char* created = ::mkdtemp(path_buffer_.data());
    if (!created) throw std::runtime_error("mkdtemp failed");
    path_ = created;
  }

  ~TemporaryDirectory() {
    std::error_code error;
    std::filesystem::remove_all(path_, error);
  }

  const std::filesystem::path& path() const noexcept { return path_; }

 private:
  std::vector<char> path_buffer_;
  std::filesystem::path path_;
};

void write_file(const std::filesystem::path& path, const std::string& value) {
  std::ofstream output(path, std::ios::binary | std::ios::trunc);
  if (!output || !(output << value)) {
    throw std::runtime_error("failed to create fake sysfs file");
  }
}

std::string read_file(const std::filesystem::path& path) {
  std::ifstream input(path, std::ios::binary);
  if (!input) throw std::runtime_error("failed to read fake sysfs file");
  return std::string(std::istreambuf_iterator<char>(input),
                     std::istreambuf_iterator<char>());
}

void test_linux_backend_against_fake_sysfs_tree() {
  TemporaryDirectory temporary;
  const auto root = temporary.path();
  write_file(root / "export", "");
  write_file(root / "unexport", "");
  auto backend = board::make_linux_gpio_sysfs_backend(root.string());
  CHECK(!backend->gpio_path_exists(board::kSoftwareTriggerGpio));
  backend->export_gpio(board::kSoftwareTriggerGpio);
  CHECK(read_file(root / "export") == "417");

  const auto gpio = root / "gpio417";
  std::filesystem::create_directory(gpio);
  write_file(gpio / "direction", "in");
  write_file(gpio / "value", "0");
  CHECK(backend->gpio_path_exists(board::kSoftwareTriggerGpio));
  backend->wait_until_ready(board::kSoftwareTriggerGpio, 20ms, 1ms);
  backend->set_direction_low(board::kSoftwareTriggerGpio);
  CHECK(read_file(gpio / "direction") == "low");
  backend->open_value(board::kSoftwareTriggerGpio);
  backend->write_value(true);
  CHECK(read_file(gpio / "value") == "1");
  backend->write_value(false);
  CHECK(read_file(gpio / "value") == "0");
  backend->close_value();
  backend->unexport_gpio(board::kSoftwareTriggerGpio);
  CHECK(read_file(root / "unexport") == "417");
}

void test_existing_owner_is_refused() {
  auto fake = std::make_unique<FakeGpioSysfs>();
  auto* state = fake.get();
  state->set_existing_owner(true);
  board::GpioSoftwareTrigger trigger(test_options(), std::move(fake));
  expect_failure([&] { trigger.start(); });
  const auto snapshot = state->snapshot();
  CHECK(snapshot.exports == 0);
  CHECK(snapshot.unexports == 0);
  CHECK(snapshot.opens == 0);
  CHECK(!trigger.last_error().empty());
}

void test_partial_initialization_unexports_only_owned_gpio() {
  auto fake = std::make_unique<FakeGpioSysfs>();
  auto* state = fake.get();
  state->set_fail_open(true);
  board::GpioSoftwareTrigger trigger(test_options(), std::move(fake));
  expect_failure([&] { trigger.start(); });
  const auto snapshot = state->snapshot();
  CHECK(snapshot.exports == 1);
  CHECK(snapshot.waits == 1);
  CHECK(snapshot.direction_lows == 1);
  CHECK(snapshot.opens == 1);
  CHECK(snapshot.closes == 0);
  CHECK(snapshot.unexports == 1);
  CHECK(!snapshot.level_high);
}

void test_stop_drives_low_closes_and_unexports() {
  auto fake = std::make_unique<FakeGpioSysfs>();
  auto* state = fake.get();
  board::GpioSoftwareTrigger trigger(test_options(), std::move(fake));
  trigger.start();
  CHECK(state->wait_for_writes(7, 1000ms));
  trigger.request_stop();
  trigger.join();

  const auto snapshot = state->snapshot();
  const auto metrics = trigger.metrics();
  CHECK(!trigger.running());
  CHECK(trigger.last_error().empty());
  CHECK(metrics.pulses >= 3);
  CHECK(metrics.min_interval_ns != 0);
  CHECK(metrics.min_interval_ns > 20000000ULL);
  CHECK(metrics.max_interval_ns >= metrics.min_interval_ns);
  CHECK(snapshot.closes == 1);
  CHECK(snapshot.unexports == 1);
  CHECK(!snapshot.level_high);
  CHECK(!snapshot.levels.empty() && !snapshot.levels.back());
  const auto first_high =
      std::find(snapshot.levels.begin(), snapshot.levels.end(), true);
  CHECK(first_high != snapshot.levels.end());
  const std::size_t first_high_index = static_cast<std::size_t>(
      std::distance(snapshot.levels.begin(), first_high));
  CHECK(first_high_index + 1U < snapshot.levels.size());
  CHECK(!snapshot.levels[first_high_index + 1U]);
  CHECK(snapshot.level_change_ns[first_high_index + 1U] -
            snapshot.level_change_ns[first_high_index] >=
        900000ULL);
}

void test_first_pulse_pause_lateness_and_no_catch_up() {
  auto fake = std::make_unique<FakeGpioSysfs>();
  auto* state = fake.get();
  // Call 1 is the initialization low; call 2 is the first rising edge. Make
  // that edge more than 2 ms late as observed after the write returns.
  state->set_write_delay(2, 5ms);
  auto options = test_options();
  options.pause_after_first_pulse = true;
  board::GpioSoftwareTrigger trigger(options, std::move(fake));
  trigger.start();
  CHECK(trigger.wait_for_first_pulse(1000ms));
  CHECK(trigger.metrics().pulses == 1);
  CHECK(trigger.metrics().lateness_violations >= 1);
  std::this_thread::sleep_for(80ms);
  CHECK(trigger.metrics().pulses == 1);

  trigger.resume_after_warmup();
  CHECK(state->wait_for_writes(8, 1000ms));
  trigger.request_stop();
  trigger.join();
  const auto metrics = trigger.metrics();
  CHECK(metrics.pulses >= 4);
  // The warmup interval is excluded and no missed period is emitted as a
  // back-to-back catch-up burst.
  CHECK(metrics.min_interval_ns > 5000000ULL);
  CHECK(!state->snapshot().level_high);
}

void test_runtime_pause_is_low_and_resume_reanchors() {
  auto fake = std::make_unique<FakeGpioSysfs>();
  auto* state = fake.get();
  board::GpioSoftwareTrigger trigger(test_options(), std::move(fake));
  trigger.start();
  CHECK(state->wait_for_writes(7, 1000ms));

  trigger.request_pause();
  CHECK(trigger.wait_until_paused(1000ms));
  const auto paused_metrics = trigger.metrics();
  CHECK(paused_metrics.pulses >= 3);
  CHECK(!state->snapshot().level_high);
  std::this_thread::sleep_for(80ms);
  CHECK(trigger.metrics().pulses == paused_metrics.pulses);

  trigger.resume_after_warmup();
  CHECK(state->wait_for_writes(state->snapshot().writes + 4U, 1000ms));
  trigger.request_stop();
  trigger.join();
  const auto metrics = trigger.metrics();
  CHECK(metrics.pulses >= paused_metrics.pulses + 2U);
  CHECK(metrics.min_interval_ns > 5000000ULL);
  // Re-anchoring after either pause-check site must still schedule the first
  // edge one period later. A fall-through edge followed by the already
  // advanced deadline would create a characteristic ~66 ms interval.
  CHECK(metrics.max_interval_ns < 50000000ULL);
  CHECK(!state->snapshot().level_high);
}

void test_delayed_edge_skips_periods_without_catch_up_burst() {
  auto fake = std::make_unique<FakeGpioSysfs>();
  auto* state = fake.get();
  // Delay the first rising-edge write by more than two 30 Hz periods. The
  // scheduler must count missed deadlines and re-anchor, never burst them.
  state->set_write_delay(2, 75ms);
  board::GpioSoftwareTrigger trigger(test_options(), std::move(fake));
  trigger.start();
  CHECK(state->wait_for_writes(7, 1500ms));
  trigger.request_stop();
  trigger.join();
  const auto metrics = trigger.metrics();
  CHECK(metrics.lateness_violations >= 1);
  CHECK(metrics.skipped_deadlines >= 2);
  CHECK(metrics.pulses >= 3);
  CHECK(metrics.min_interval_ns > 20000000ULL);
  CHECK(!state->snapshot().level_high);
}

void test_configurable_28_hz_period() {
  auto fake = std::make_unique<FakeGpioSysfs>();
  auto* state = fake.get();
  auto options = test_options();
  options.frequency_hz = 28;
  board::GpioSoftwareTrigger trigger(options, std::move(fake));
  trigger.start();
  CHECK(state->wait_for_writes(7, 1000ms));
  trigger.request_stop();
  trigger.join();
  const auto metrics = trigger.metrics();
  CHECK(metrics.pulses >= 3);
  CHECK(metrics.min_interval_ns > 34000000ULL);
  CHECK(metrics.max_interval_ns < 50000000ULL);
}

void test_default_10_hz_period() {
  auto fake = std::make_unique<FakeGpioSysfs>();
  auto* state = fake.get();
  auto options = test_options();
  options.frequency_hz = board::GpioSoftwareTriggerOptions{}.frequency_hz;
  CHECK(options.frequency_hz == 10);
  board::GpioSoftwareTrigger trigger(options, std::move(fake));
  trigger.start();
  CHECK(state->wait_for_writes(7, 1500ms));
  trigger.request_stop(); trigger.join();
  const auto metrics = trigger.metrics();
  CHECK(metrics.pulses >= 3);
  CHECK(metrics.min_interval_ns > 90000000ULL);
  CHECK(metrics.max_interval_ns < 130000000ULL);
}

void test_invalid_frequency_is_rejected() {
  auto zero = test_options();
  zero.frequency_hz = 0;
  expect_failure([&] { board::GpioSoftwareTrigger trigger(zero); });

  auto too_fast = test_options();
  too_fast.frequency_hz = 31;
  expect_failure([&] { board::GpioSoftwareTrigger trigger(too_fast); });
}

void test_worker_write_failure_is_queryable_and_cleans_up() {
  auto fake = std::make_unique<FakeGpioSysfs>();
  auto* state = fake.get();
  // init-low=1, first high=2, first low=3 (injected failure while the fake
  // line remains high), cleanup-low=4. This proves the exception path makes a
  // second low attempt before closing and unexporting.
  state->set_fail_write_call(3);
  board::GpioSoftwareTrigger trigger(test_options(), std::move(fake));
  trigger.start();
  CHECK(state->wait_for_unexport(1000ms));
  trigger.join();

  const auto snapshot = state->snapshot();
  CHECK(!trigger.running());
  CHECK(trigger.last_error().find("injected value write failure") !=
        std::string::npos);
  CHECK(trigger.metrics().pulses == 0);
  CHECK(snapshot.closes == 1);
  CHECK(snapshot.unexports == 1);
  CHECK(!snapshot.level_high);
  CHECK(!snapshot.levels.empty() && !snapshot.levels.back());
}

}  // namespace

int main() {
  test_linux_backend_against_fake_sysfs_tree();
  test_existing_owner_is_refused();
  test_partial_initialization_unexports_only_owned_gpio();
  test_stop_drives_low_closes_and_unexports();
  test_first_pulse_pause_lateness_and_no_catch_up();
  test_runtime_pause_is_low_and_resume_reanchors();
  test_delayed_edge_skips_periods_without_catch_up_burst();
  test_configurable_28_hz_period();
  test_default_10_hz_period();
  test_invalid_frequency_is_rejected();
  test_worker_write_failure_is_queryable_and_cleans_up();
  std::cout << "GPIO417 software-trigger fake-sysfs tests passed\n";
  return 0;
}
