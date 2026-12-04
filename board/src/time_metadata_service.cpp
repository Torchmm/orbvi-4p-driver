#include "orbvi_usb/board/time_metadata_service.hpp"

#include "orbvi_timesync/ntpd_observer.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <unistd.h>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <sys/wait.h>
#include <time.h>

namespace orbvi::usb::board {
namespace {

std::int64_t clock_ns(clockid_t id) {
  timespec value{};
  if (::clock_gettime(id, &value) != 0 || value.tv_sec < 0 ||
      value.tv_nsec < 0 || value.tv_nsec >= 1000000000L ||
      value.tv_sec > std::numeric_limits<std::int64_t>::max() / 1000000000LL) {
    throw std::runtime_error(std::string("clock_gettime: ") +
                             std::strerror(errno));
  }
  return static_cast<std::int64_t>(value.tv_sec) * 1000000000LL +
         value.tv_nsec;
}

struct CrossRead {
  std::int64_t source_ns = 0;
  std::int64_t target_ns = 0;
  std::int64_t uncertainty_ns = 0;
};

CrossRead cross_read(clockid_t source, clockid_t target) {
  CrossRead best;
  best.uncertainty_ns = std::numeric_limits<std::int64_t>::max();
  for (unsigned attempt = 0; attempt < 8; ++attempt) {
    const auto before = clock_ns(source);
    const auto target_value = clock_ns(target);
    const auto after = clock_ns(source);
    if (after < before) throw std::runtime_error("clock regressed");
    const auto uncertainty = (after - before + 1) / 2;
    if (uncertainty >= best.uncertainty_ns) continue;
    best.source_ns = before + (after - before) / 2;
    best.target_ns = target_value;
    best.uncertainty_ns = uncertainty;
  }
  return best;
}

std::string ntpq_output(const std::atomic<bool>& stopping) {
  // Spawn directly: no shell interpolation and no indefinitely blocking popen.
  int fds[2];
  if (::pipe2(fds, O_CLOEXEC) != 0) throw std::runtime_error("ntpq pipe failed");
  const pid_t child = ::fork();
  if (child < 0) {
    ::close(fds[0]); ::close(fds[1]);
    throw std::runtime_error("ntpq fork failed");
  }
  if (child == 0) {
    ::dup2(fds[1], STDOUT_FILENO);
    const int null_fd = ::open("/dev/null", O_WRONLY);
    if (null_fd >= 0) ::dup2(null_fd, STDERR_FILENO);
    ::close(fds[0]); ::close(fds[1]);
    ::execl("/usr/bin/ntpq", "ntpq", "-n", "-c", "peers", "-c", "rv",
            "-c", "cv", static_cast<char*>(nullptr));
    _exit(127);
  }
  ::close(fds[1]);
  if (::fcntl(fds[0], F_SETFL, O_NONBLOCK) < 0) {
    // A blocking read here would defeat the query deadline and shutdown bound.
    ::close(fds[0]);
    (void)::kill(child, SIGKILL);
    int failed_status = 0;
    while (::waitpid(child, &failed_status, 0) < 0 && errno == EINTR) {}
    throw std::runtime_error("cannot make ntpq pipe nonblocking");
  }
  std::string output;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
  int status = 0;
  bool exited = false;
  bool complete = false;
  while (!stopping.load() && std::chrono::steady_clock::now() < deadline) {
    pollfd descriptor{fds[0], POLLIN, 0};
    (void)::poll(&descriptor, 1, 20);
    char buffer[1024];
    ssize_t count;
    while ((count = ::read(fds[0], buffer, sizeof(buffer))) > 0) {
      output.append(buffer, static_cast<std::size_t>(count));
      if (output.size() > 65536U) break;
    }
    if (output.size() > 65536U) break;
    if (!exited) exited = ::waitpid(child, &status, WNOHANG) == child;
    if (exited && count == 0) { complete = true; break; }
  }
  ::close(fds[0]);
  if (!exited) {
    (void)::kill(child, SIGKILL); // Only this query's child, never a daemon.
    while (::waitpid(child, &status, 0) < 0 && errno == EINTR) {}
  }
  if (!complete || !WIFEXITED(status) || WEXITSTATUS(status) != 0)
    throw std::runtime_error("ntpq query failed, oversized, stopped or timed out");
  return output;
}

orbvi::timesync::PpsAssertRecord read_pps(const std::string& path) {
  std::ifstream input(path);
  std::string text;
  if (!input || !std::getline(input, text) || text.size() > 128U) return {};
  return orbvi::timesync::parse_pps_assert(text);
}

std::uint64_t session_from_boot(
    const std::array<std::uint8_t, 16>& boot_id) noexcept {
  std::uint64_t value = 0;
  for (unsigned index = 0; index < 8; ++index) {
    value |= static_cast<std::uint64_t>(boot_id[index]) << (index * 8U);
  }
  return value == 0 ? 1 : value;
}

BoardTimeMetadataConfig mapper_config(
    const BoardTimeMetadataServiceOptions& options) {
  BoardTimeMetadataConfig config;
  config.authority = options.authority;
  config.source_capture_uncertainty_ns =
      options.source_capture_uncertainty_ns;
  config.clock_sync.raw_to_monotonic.window_size = 512;
  config.clock_sync.raw_to_monotonic.minimum_lock_samples = 32;
  config.clock_sync.raw_to_monotonic.lock_p95_residual_ns = 50000;
  config.clock_sync.raw_to_monotonic.outlier_residual_ns = 1000000;
  config.clock_sync.monotonic_to_realtime =
      config.clock_sync.raw_to_monotonic;
  config.clock_sync.maximum_cross_read_uncertainty_ns = 100000;
  config.clock_sync.realtime_source_is_absolute =
      options.authority == BoardTimeAuthority::trusted_gnss ||
      options.authority == BoardTimeAuthority::external_pps_uart;
  return config;
}

}  // namespace

BoardTimeMetadataService::BoardTimeMetadataService(
    BoardTimeMetadataServiceOptions options,
    std::array<std::uint8_t, 16> boot_id)
    : options_(options) {
  if (options_.observation_interval_ms < 5 ||
      options_.observation_interval_ms > 1000) {
    throw std::invalid_argument("invalid board clock observation interval");
  }
  const auto start = clock_ns(CLOCK_MONOTONIC);
  model_session_id_ = session_from_boot(boot_id);
  mapper_ = std::make_unique<BoardTimeMetadataMapper>(
      mapper_config(options_), boot_id, model_session_id_, start);
}

BoardTimeMetadataService::~BoardTimeMetadataService() { stop(); }

void BoardTimeMetadataService::start() {
  if (worker_.joinable()) return;
  stopping_.store(false);
  worker_ = std::thread(&BoardTimeMetadataService::run, this);
}

void BoardTimeMetadataService::stop() noexcept {
  stopping_.store(true);
  if (worker_.joinable()) worker_.join();
}

TimeSyncMetadata BoardTimeMetadataService::camera(
    std::uint64_t raw_timestamp_ns, bool common_trigger_valid) const noexcept {
  return mapper_->camera(raw_timestamp_ns, common_trigger_valid);
}

TimeSyncMetadata BoardTimeMetadataService::camera_group(
    const std::array<std::uint64_t, 4>& raw_timestamp_ns,
    bool common_trigger_valid,
    std::array<std::uint64_t, 4>& synchronized_timestamp_ns) const noexcept {
  return mapper_->camera_group(raw_timestamp_ns, common_trigger_valid,
                               synchronized_timestamp_ns);
}

TimeSyncMetadata BoardTimeMetadataService::imu(
    std::uint64_t monotonic_timestamp_ns, bool fsync_valid) const noexcept {
  return mapper_->imu(monotonic_timestamp_ns, fsync_valid);
}

void BoardTimeMetadataService::poll_status() noexcept {
  try {
    const bool enabled = options_.authority != BoardTimeAuthority::disabled;
    const auto now = std::chrono::steady_clock::now();
    if (enabled && now >= next_ntpq_) {
      try {
        latest_ntpq_ = ntpq_output(stopping_);
        latest_ntp_status_ = orbvi::timesync::parse_ntpq_status(
            latest_ntpq_, latest_ntpq_, options_.ntpd_refid);
      } catch (...) { latest_ntpq_.clear(); latest_ntp_status_ = {}; }
      next_ntpq_ = now + std::chrono::seconds(1);
    }
    const auto observed = status_tracker_.observe(enabled, read_pps(options_.pps_assert_path),
        latest_ntpq_, latest_ntp_status_, clock_ns(CLOCK_MONOTONIC), clock_ns(CLOCK_REALTIME),
        options_.authority == BoardTimeAuthority::simulated_mcu);
    std::lock_guard<std::mutex> lock(status_mutex_);
    status_ = observed;
  } catch (...) {
    std::lock_guard<std::mutex> lock(status_mutex_);
    status_.flags = 0;
  }
}

TimeStatus BoardTimeMetadataService::status() const noexcept {
  std::lock_guard<std::mutex> lock(status_mutex_);
  auto result = status_;
  try {
    const auto now = static_cast<std::uint64_t>(clock_ns(CLOCK_MONOTONIC));
    if (now < result.sampled_monotonic_ns || now - result.sampled_monotonic_ns > 2500000000ULL)
      result.flags &= kTimeStatusEnabled | kTimeStatusPpsSeen | kTimeStatusSimulated;
  } catch (...) { result.flags = 0; }
  return result;
}

void BoardTimeMetadataService::run() noexcept {
  std::uint64_t sequence = 0;
  while (!stopping_.load()) {
    try {
      const auto raw_mono = cross_read(CLOCK_MONOTONIC_RAW, CLOCK_MONOTONIC);
      const auto mono_real = cross_read(CLOCK_MONOTONIC, CLOCK_REALTIME);
      orbvi::timesync::BoardClockObservation observation;
      observation.monotonic_raw_ns = raw_mono.source_ns;
      observation.monotonic_at_raw_ns = raw_mono.target_ns;
      observation.monotonic_at_realtime_ns = mono_real.source_ns;
      observation.realtime_ns = mono_real.target_ns;
      observation.raw_monotonic_uncertainty_ns = raw_mono.uncertainty_ns;
      observation.monotonic_realtime_uncertainty_ns =
          mono_real.uncertainty_ns;
      observation.receive_monotonic_ns = clock_ns(CLOCK_MONOTONIC);
      observation.sequence = ++sequence;
      observation.session_id = model_session_id_;
      std::string error;
      (void)mapper_->observe_clock(observation, error);
      mapper_->tick(observation.receive_monotonic_ns);

      poll_status();
      constexpr auto live_evidence = kTimeStatusPpsFresh | kTimeStatusRmcFresh | kTimeStatusNtpLocked;
      mapper_->update_ntpd_lock((status().flags & live_evidence) == live_evidence,
                                clock_ns(CLOCK_MONOTONIC));
    } catch (...) {
      try {
        mapper_->update_ntpd_lock(false, clock_ns(CLOCK_MONOTONIC));
      } catch (...) {
      }
    }
    std::this_thread::sleep_for(
        std::chrono::milliseconds(options_.observation_interval_ms));
  }
}

}  // namespace orbvi::usb::board
