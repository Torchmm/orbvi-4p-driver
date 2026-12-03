#include "orbvi_timesync/ntpd_observer.hpp"
#include "orbvi_timesync/session_identity.hpp"
#include "process_pid_file.hpp"

#include <atomic>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <sys/wait.h>
#include <thread>
#include <time.h>
#include <unistd.h>

namespace {

using orbvi::timesync::NtpdClockObserver;
using orbvi::timesync::NtpdObserverConfig;
using orbvi::timesync::NtpdObserverUpdate;
using orbvi::timesync::SyncState;
using orbvi::timesync::derive_process_session_id;

std::atomic<bool> stop_requested{false};

void signal_handler(int) { stop_requested.store(true); }

struct Options {
  std::string pps_assert_path = "/sys/class/pps/pps1/assert";
  std::int64_t capture_uncertainty_ns = 0;
  bool have_capture_uncertainty = false;
  std::int64_t maximum_cross_clock_step_ns = 10000000;
  std::uint64_t session_id = 0;
  std::uint64_t maximum_observations = 0;
  unsigned duration_seconds = 0;
  unsigned poll_milliseconds = 50;
  bool trusted_source = false;
  std::string pid_file_path;
};

void usage(std::ostream& output) {
  output
      << "Usage: orbvi_ntpd_observer [options]\n\n"
         "Read-only observer for the vendor-managed ntpd service. It reads\n"
         "PPS assert sysfs, executes fixed read-only ntpq queries, and samples\n"
         "CLOCK_MONOTONIC/CLOCK_REALTIME. It never opens UART/PPS character\n"
         "devices and never calls clock_settime, settimeofday or adjtimex.\n\n"
         "Options:\n"
         "  --pps-assert PATH                 default /sys/class/pps/pps1/assert\n"
         "  --capture-uncertainty-ns N       required with --trusted-source\n"
         "  --max-cross-clock-step-ns N      default 10000000\n"
         "  --trusted-source                 assert traceable GNSS/PPS validation\n"
         "  --session-id N                   nonzero board boot/session identity\n"
         "  --max-observations N             stop after N emitted OBS records\n"
         "  --duration-seconds N             0 means unlimited\n"
         "  --poll-milliseconds N            10..1000, default 50\n"
         "  --pid-file ABS_PATH              exclusive supervisor PID file\n"
         "  --help\n\n"
         "Absolute observations require all of: selected 127.127.20.0/.GPS.\n"
         "peer, nonzero reach, leap_none, non-unspecified sync, stratum 1..15,\n"
         "advancing PPS sequence, and explicit --trusted-source.\n";
}

template <typename Integer>
Integer integer(std::string_view text, const char* name) {
  Integer value{};
  const auto parsed =
      std::from_chars(text.data(), text.data() + text.size(), value);
  if (text.empty() || parsed.ec != std::errc{} ||
      parsed.ptr != text.data() + text.size()) {
    throw std::runtime_error(std::string("invalid ") + name);
  }
  return value;
}

bool safe_absolute_path(std::string_view path) noexcept {
  if (path.empty() || path.front() != '/') return false;
  for (const char value : path) {
    if (!((value >= 'a' && value <= 'z') ||
          (value >= 'A' && value <= 'Z') ||
          (value >= '0' && value <= '9') || value == '/' || value == '.' ||
          value == '_' || value == '-')) {
      return false;
    }
  }
  return path.find("/../") == std::string_view::npos &&
         !(path.size() >= 3U && path.substr(path.size() - 3U) == "/..");
}

Options parse_options(int argc, char** argv) {
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--help") {
      usage(std::cout);
      std::exit(0);
    }
    if (argument == "--trusted-source") {
      options.trusted_source = true;
      continue;
    }
    if (index + 1 >= argc) {
      throw std::runtime_error("missing value for " + argument);
    }
    const std::string value = argv[++index];
    if (argument == "--pps-assert") {
      options.pps_assert_path = value;
    } else if (argument == "--capture-uncertainty-ns") {
      options.capture_uncertainty_ns =
          integer<std::int64_t>(value, "capture uncertainty");
      options.have_capture_uncertainty = true;
    } else if (argument == "--max-cross-clock-step-ns") {
      options.maximum_cross_clock_step_ns =
          integer<std::int64_t>(value, "maximum cross-clock step");
    } else if (argument == "--session-id") {
      options.session_id = integer<std::uint64_t>(value, "session ID");
    } else if (argument == "--max-observations") {
      options.maximum_observations =
          integer<std::uint64_t>(value, "maximum observations");
    } else if (argument == "--duration-seconds") {
      options.duration_seconds = integer<unsigned>(value, "duration");
    } else if (argument == "--poll-milliseconds") {
      options.poll_milliseconds = integer<unsigned>(value, "poll period");
    } else if (argument == "--pid-file") {
      options.pid_file_path = value;
    } else {
      throw std::runtime_error("unknown option: " + argument);
    }
  }
  if (!safe_absolute_path(options.pps_assert_path)) {
    throw std::runtime_error("--pps-assert must be a safe absolute path");
  }
  if (!options.pid_file_path.empty() &&
      !safe_absolute_path(options.pid_file_path)) {
    throw std::runtime_error("--pid-file must be a safe absolute path");
  }
  if (options.capture_uncertainty_ns < 0 ||
      options.maximum_cross_clock_step_ns <= 0 ||
      options.poll_milliseconds < 10 || options.poll_milliseconds > 1000) {
    throw std::runtime_error("invalid uncertainty, clock-step or poll limit");
  }
  if (options.trusted_source &&
      (!options.have_capture_uncertainty ||
       options.capture_uncertainty_ns == 0)) {
    throw std::runtime_error(
        "--trusted-source requires nonzero --capture-uncertainty-ns");
  }
  return options;
}

std::int64_t timespec_ns(const timespec& value) {
  if (value.tv_sec < 0 || value.tv_nsec < 0 || value.tv_nsec >= 1000000000L ||
      value.tv_sec > std::numeric_limits<std::int64_t>::max() / 1000000000LL) {
    throw std::runtime_error("clock_gettime returned an invalid timespec");
  }
  return static_cast<std::int64_t>(value.tv_sec) * 1000000000LL +
         value.tv_nsec;
}

std::int64_t clock_ns(clockid_t clock) {
  timespec value{};
  if (clock_gettime(clock, &value) != 0) {
    throw std::runtime_error(std::string("clock_gettime: ") +
                             std::strerror(errno));
  }
  return timespec_ns(value);
}

struct CrossClockSample {
  std::int64_t realtime_minus_monotonic_ns = 0;
  std::int64_t uncertainty_ns = 0;
};

CrossClockSample cross_clock_sample() {
  CrossClockSample best;
  best.uncertainty_ns = std::numeric_limits<std::int64_t>::max();
  for (unsigned attempt = 0; attempt < 8; ++attempt) {
    const auto before = clock_ns(CLOCK_MONOTONIC);
    const auto realtime = clock_ns(CLOCK_REALTIME);
    const auto after = clock_ns(CLOCK_MONOTONIC);
    if (after < before) throw std::runtime_error("CLOCK_MONOTONIC regressed");
    const auto uncertainty = (after - before + 1) / 2;
    if (uncertainty >= best.uncertainty_ns) continue;
    const auto midpoint = before + (after - before) / 2;
    best.realtime_minus_monotonic_ns = realtime - midpoint;
    best.uncertainty_ns = uncertainty;
  }
  if (best.uncertainty_ns == std::numeric_limits<std::int64_t>::max()) {
    throw std::runtime_error("cannot obtain a cross-clock sample");
  }
  return best;
}

std::uint64_t process_session_id() {
  std::ifstream input("/proc/sys/kernel/random/boot_id");
  std::string value;
  if (!input || !std::getline(input, value) || value.empty()) {
    throw std::runtime_error("cannot read boot_id; use --session-id");
  }
  return derive_process_session_id(
      value, static_cast<std::uint64_t>(getpid()),
      clock_ns(CLOCK_MONOTONIC));
}

std::string read_text(const std::string& path) {
  std::ifstream input(path);
  std::string value;
  if (!input || !std::getline(input, value)) {
    throw std::runtime_error("cannot read " + path);
  }
  return value;
}

std::string command_output(const char* command) {
  FILE* pipe = popen(command, "r");
  if (!pipe) throw std::runtime_error("cannot execute read-only ntpq query");
  std::string output;
  char buffer[1024];
  while (fgets(buffer, sizeof(buffer), pipe) != nullptr) {
    output.append(buffer);
    if (output.size() > 65536U) {
      pclose(pipe);
      throw std::runtime_error("ntpq output exceeds 64 KiB");
    }
  }
  const int status = pclose(pipe);
  if (status == -1 || !WIFEXITED(status) || WEXITSTATUS(status) != 0) {
    throw std::runtime_error("read-only ntpq query failed");
  }
  return output;
}

class ObservationPrinter {
 public:
  explicit ObservationPrinter(std::uint64_t limit) : limit_(limit) {}

  void update(const NtpdObserverUpdate& update) {
    if (!update.error.empty()) {
      std::cerr << "event_rejected=" << update.error << '\n';
    }
    if (!update.observation) return;
    const auto& value = *update.observation;
    const bool reset = previous_session_ != value.session_id;
    previous_session_ = value.session_id;
    ++observations_;
    std::cout << "OBS,orbvi,4,8," << value.session_id << ','
              << value.sequence << ',' << value.sensor_time_ns << ','
              << value.global_time_ns << ',' << value.receive_monotonic_ns
              << ',' << value.uncertainty_ns << ','
              << (value.global_time_is_absolute ? 1 : 0) << ','
              << (reset ? 1 : 0) << '\n';
    std::cout.flush();
  }

  bool reached_limit() const noexcept {
    return limit_ != 0 && observations_ >= limit_;
  }
  std::uint64_t observations() const noexcept { return observations_; }

 private:
  std::uint64_t limit_ = 0;
  std::uint64_t observations_ = 0;
  std::uint64_t previous_session_ = 0;
};

void print_final(const NtpdClockObserver& observer,
                 const ObservationPrinter& printer) {
  const auto status = observer.snapshot();
  std::cout << std::fixed << std::setprecision(12)
            << "state=" << orbvi::timesync::to_string(status.state) << '\n'
            << "ntp_locked=" << (status.ntp.locked ? 1 : 0) << '\n'
            << "gps_peer_selected="
            << (status.ntp.gps_peer_selected ? 1 : 0) << '\n'
            << "peer_reach=" << status.ntp.peer_reach << '\n'
            << "session_id=" << status.model.session_id << '\n'
            << "scale=" << status.model.scale << '\n'
            << "offset_ns=" << status.model.offset_ns << '\n'
            << "drift_ppm=" << status.model.drift_ppm << '\n'
            << "absolute_time_valid="
            << (status.model.absolute_time_valid ? 1 : 0) << '\n'
            << "residual_mean_ns=" << status.model.residuals.mean_ns << '\n'
            << "residual_stddev_ns="
            << status.model.residuals.standard_deviation_ns << '\n'
            << "residual_p95_abs_ns="
            << status.model.residuals.p95_absolute_ns << '\n'
            << "residual_p99_abs_ns="
            << status.model.residuals.p99_absolute_ns << '\n'
            << "residual_max_abs_ns="
            << status.model.residuals.maximum_absolute_ns << '\n'
            << "pps_samples=" << status.pps_samples << '\n'
            << "observations=" << printer.observations() << '\n'
            << "rejected_samples=" << status.rejected_samples << '\n'
            << "sequence_gaps=" << status.sequence_gaps << '\n'
            << "cross_clock_steps=" << status.cross_clock_steps << '\n'
            << "status=" << status.status << '\n';
  const bool pass = status.state == SyncState::locked ||
                    status.state == SyncState::holdover;
  std::cout << "result=" << (pass ? "PASS" : "INCOMPLETE") << '\n';
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const auto options = parse_options(argc, argv);
    orbvi::timesync::detail::ProcessPidFile pid_file(options.pid_file_path);
    NtpdObserverConfig config;
    config.capture_uncertainty_ns = options.capture_uncertainty_ns;
    config.maximum_cross_clock_step_ns =
        options.maximum_cross_clock_step_ns;
    config.base_session_id =
        options.session_id == 0 ? process_session_id() : options.session_id;
    config.trusted_utc_source = options.trusted_source;
    NtpdClockObserver observer(config);
    ObservationPrinter printer(options.maximum_observations);

    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);
    std::cout << "evidence=LIVE_READ_ONLY_VENDOR_NTPD_AND_PPS_SYSFS\n";
    std::cout << "observer_process_session_id=" << config.base_session_id
              << '\n';
    const auto started = std::chrono::steady_clock::now();
    const auto deadline =
        options.duration_seconds == 0
            ? std::chrono::steady_clock::time_point::max()
            : started + std::chrono::seconds(options.duration_seconds);
    auto next_ntp_query = std::chrono::steady_clock::time_point::min();
    std::uint64_t previous_sequence = 0;
    std::string previous_status;
    while (!stop_requested.load() && !printer.reached_limit() &&
           std::chrono::steady_clock::now() < deadline) {
      const auto now = clock_ns(CLOCK_MONOTONIC);
      if (std::chrono::steady_clock::now() >= next_ntp_query) {
        const auto ntpq =
            command_output("/usr/bin/ntpq -n -c peers -c rv");
        const auto ntp =
            orbvi::timesync::parse_ntpq_status(ntpq, ntpq);
        observer.update_ntp_status(ntp, now);
        if (ntp.status != previous_status) {
          std::cerr << "ntpd_status=" << ntp.status << '\n';
          previous_status = ntp.status;
        }
        next_ntp_query =
            std::chrono::steady_clock::now() + std::chrono::seconds(5);
      }

      const auto pps = orbvi::timesync::parse_pps_assert(
          read_text(options.pps_assert_path));
      if (pps.valid && pps.sequence != previous_sequence) {
        previous_sequence = pps.sequence;
        const auto cross = cross_clock_sample();
        printer.update(observer.on_pps(
            pps, clock_ns(CLOCK_MONOTONIC),
            cross.realtime_minus_monotonic_ns, cross.uncertainty_ns));
      }
      observer.tick(now);
      std::this_thread::sleep_for(
          std::chrono::milliseconds(options.poll_milliseconds));
    }
    print_final(observer, printer);
    const auto state = observer.snapshot().state;
    return state == SyncState::locked || state == SyncState::holdover ? 0 : 1;
  } catch (const std::exception& error) {
    std::cerr << "orbvi_ntpd_observer: " << error.what() << '\n';
    return 2;
  }
}
