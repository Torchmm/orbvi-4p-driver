#include "orbvi_timesync/board_clock_sync.hpp"
#include "orbvi_timesync/session_identity.hpp"

#include <atomic>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>

namespace {

using orbvi::timesync::BoardClockObservation;
using orbvi::timesync::BoardClockSync;
using orbvi::timesync::BoardClockSyncConfig;

std::atomic_bool stopped{false};

void signal_handler(int) { stopped.store(true); }

struct Options {
  unsigned duration_seconds = 60;
  unsigned interval_ms = 20;
  unsigned cross_read_attempts = 8;
  std::string output = "/tmp/orbvi-clock-domains.csv";
  std::uint64_t session_id = 0;
  bool realtime_source_is_absolute = false;
};

template <typename Integer>
Integer integer(const std::string& text, const char* name) {
  Integer result{};
  const auto converted =
      std::from_chars(text.data(), text.data() + text.size(), result);
  if (text.empty() || converted.ec != std::errc{} ||
      converted.ptr != text.data() + text.size()) {
    throw std::runtime_error(std::string("invalid ") + name + ": " + text);
  }
  return result;
}

void usage(std::ostream& output) {
  output << "Usage: orbvi_clock_domains_probe [options]\n"
            "  --duration-seconds N      default 60\n"
            "  --interval-ms N           default 20\n"
            "  --cross-read-attempts N   default 8\n"
            "  --output FILE             default /tmp/orbvi-clock-domains.csv\n"
            "  --session-id N            optional nonzero test session\n"
            "  --realtime-is-absolute    only for a traceable trusted UTC source\n"
            "  --help\n\n"
            "Read-only: calls clock_gettime only; never sets a clock or opens PPS,\n"
            "UART, USB, camera, IMU, Gadget, or ROS devices.\n";
}

Options parse_options(int argc, char** argv) {
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--help") {
      usage(std::cout);
      std::exit(0);
    }
    if (argument == "--realtime-is-absolute") {
      options.realtime_source_is_absolute = true;
      continue;
    }
    if (index + 1 >= argc) {
      throw std::runtime_error("missing value for " + argument);
    }
    const std::string value = argv[++index];
    if (argument == "--duration-seconds") {
      options.duration_seconds = integer<unsigned>(value, "duration");
    } else if (argument == "--interval-ms") {
      options.interval_ms = integer<unsigned>(value, "interval");
    } else if (argument == "--cross-read-attempts") {
      options.cross_read_attempts = integer<unsigned>(value, "attempts");
    } else if (argument == "--output") {
      options.output = value;
    } else if (argument == "--session-id") {
      options.session_id = integer<std::uint64_t>(value, "session ID");
    } else {
      throw std::runtime_error("unknown option: " + argument);
    }
  }
  if (options.duration_seconds == 0 || options.interval_ms == 0 ||
      options.cross_read_attempts == 0 || options.cross_read_attempts > 64 ||
      options.output.empty()) {
    throw std::runtime_error("duration, interval, attempts, and output must be valid");
  }
  return options;
}

std::int64_t timespec_ns(const timespec& value) {
  if (value.tv_sec < 0 || value.tv_nsec < 0 || value.tv_nsec >= 1000000000L ||
      value.tv_sec > std::numeric_limits<std::int64_t>::max() / 1000000000LL) {
    throw std::runtime_error("clock_gettime returned an invalid timespec");
  }
  return static_cast<std::int64_t>(value.tv_sec) * 1000000000LL + value.tv_nsec;
}

std::int64_t clock_ns(clockid_t clock) {
  timespec value{};
  if (::clock_gettime(clock, &value) != 0) {
    throw std::runtime_error(std::string("clock_gettime: ") +
                             std::strerror(errno));
  }
  return timespec_ns(value);
}

struct CrossRead {
  std::int64_t source_midpoint_ns = 0;
  std::int64_t target_ns = 0;
  std::int64_t uncertainty_ns = 0;
};

CrossRead best_cross_read(clockid_t source, clockid_t target,
                          unsigned attempts) {
  CrossRead best;
  best.uncertainty_ns = std::numeric_limits<std::int64_t>::max();
  for (unsigned attempt = 0; attempt < attempts; ++attempt) {
    const auto before = clock_ns(source);
    const auto target_value = clock_ns(target);
    const auto after = clock_ns(source);
    if (after < before) throw std::runtime_error("source clock regressed");
    const auto uncertainty = (after - before + 1) / 2;
    if (uncertainty >= best.uncertainty_ns) continue;
    best.source_midpoint_ns = before + (after - before) / 2;
    best.target_ns = target_value;
    best.uncertainty_ns = uncertainty;
  }
  return best;
}

std::uint64_t session_id() {
  std::ifstream input("/proc/sys/kernel/random/boot_id");
  std::string boot_id;
  if (!input || !std::getline(input, boot_id) || boot_id.empty()) {
    throw std::runtime_error("cannot read board boot ID");
  }
  return orbvi::timesync::derive_process_session_id(
      boot_id, static_cast<std::uint64_t>(::getpid()),
      clock_ns(CLOCK_MONOTONIC));
}

void print_model(const char* name,
                 const orbvi::timesync::ClockModel& model) {
  std::cout << std::fixed << std::setprecision(12)
            << name << ".state=" << orbvi::timesync::to_string(model.state)
            << '\n'
            << name << ".scale=" << model.scale << '\n'
            << name << ".offset_ns=" << model.offset_ns << '\n'
            << name << ".drift_ppm=" << model.drift_ppm << '\n'
            << name << ".residual_mean_ns=" << model.residuals.mean_ns << '\n'
            << name << ".residual_stddev_ns="
            << model.residuals.standard_deviation_ns << '\n'
            << name << ".residual_p95_ns="
            << model.residuals.p95_absolute_ns << '\n'
            << name << ".residual_p99_ns="
            << model.residuals.p99_absolute_ns << '\n'
            << name << ".residual_max_ns="
            << model.residuals.maximum_absolute_ns << '\n';
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const auto options = parse_options(argc, argv);
    BoardClockSyncConfig config;
    config.raw_to_monotonic.window_size = 512;
    config.raw_to_monotonic.minimum_lock_samples = 32;
    config.raw_to_monotonic.lock_p95_residual_ns = 50000;
    config.raw_to_monotonic.outlier_residual_ns = 1000000;
    config.monotonic_to_realtime = config.raw_to_monotonic;
    config.maximum_cross_read_uncertainty_ns = 100000;
    config.realtime_source_is_absolute = options.realtime_source_is_absolute;
    BoardClockSync sync(config);
    const auto active_session =
        options.session_id == 0 ? session_id() : options.session_id;
    sync.reset(active_session, clock_ns(CLOCK_MONOTONIC));

    std::ofstream output(options.output, std::ios::trunc);
    if (!output) throw std::runtime_error("cannot create " + options.output);
    output << "sequence,monotonic_raw_ns,monotonic_at_raw_ns,"
              "monotonic_at_realtime_ns,realtime_ns,raw_mono_uncertainty_ns,"
              "mono_real_uncertainty_ns,receive_monotonic_ns,accepted\n";

    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::seconds(options.duration_seconds);
    std::uint64_t sequence = 0;
    std::string error;
    while (!stopped.load() && std::chrono::steady_clock::now() < deadline) {
      const auto raw_mono =
          best_cross_read(CLOCK_MONOTONIC_RAW, CLOCK_MONOTONIC,
                          options.cross_read_attempts);
      const auto mono_real =
          best_cross_read(CLOCK_MONOTONIC, CLOCK_REALTIME,
                          options.cross_read_attempts);
      BoardClockObservation observation;
      observation.monotonic_raw_ns = raw_mono.source_midpoint_ns;
      observation.monotonic_at_raw_ns = raw_mono.target_ns;
      observation.monotonic_at_realtime_ns = mono_real.source_midpoint_ns;
      observation.realtime_ns = mono_real.target_ns;
      observation.raw_monotonic_uncertainty_ns = raw_mono.uncertainty_ns;
      observation.monotonic_realtime_uncertainty_ns = mono_real.uncertainty_ns;
      observation.receive_monotonic_ns = clock_ns(CLOCK_MONOTONIC);
      observation.sequence = ++sequence;
      observation.session_id = active_session;
      const bool accepted = sync.observe(observation, error);
      output << sequence << ',' << observation.monotonic_raw_ns << ','
             << observation.monotonic_at_raw_ns << ','
             << observation.monotonic_at_realtime_ns << ','
             << observation.realtime_ns << ','
             << observation.raw_monotonic_uncertainty_ns << ','
             << observation.monotonic_realtime_uncertainty_ns << ','
             << observation.receive_monotonic_ns << ',' << (accepted ? 1 : 0)
             << '\n';
      std::this_thread::sleep_for(
          std::chrono::milliseconds(options.interval_ms));
    }
    output.flush();
    if (!output) throw std::runtime_error("failed writing " + options.output);

    const auto status = sync.snapshot();
    std::cout << "evidence=LIVE_READ_ONLY_CLOCK_GETTIME\n"
              << "session_id=" << active_session << '\n'
              << "samples=" << sequence << '\n'
              << "accepted=" << status.accepted_observations << '\n'
              << "rejected=" << status.rejected_observations << '\n'
              << "state=" << orbvi::timesync::to_string(status.state) << '\n'
              << "camera_mapping_valid=" << status.camera_mapping_valid << '\n'
              << "imu_mapping_valid=" << status.imu_mapping_valid << '\n'
              << "absolute_time_valid=" << status.absolute_time_valid << '\n';
    print_model("raw_to_monotonic", status.raw_to_monotonic);
    print_model("monotonic_to_realtime", status.monotonic_to_realtime);
    std::cout << "output=" << options.output << '\n'
              << "result="
              << (status.camera_mapping_valid && status.imu_mapping_valid
                      ? "PASS_SOFTWARE_MAPPING_ONLY"
                      : "FAIL")
              << '\n';
    return status.camera_mapping_valid && status.imu_mapping_valid ? 0 : 1;
  } catch (const std::exception& error) {
    std::cerr << "orbvi_clock_domains_probe: " << error.what() << '\n';
    return 2;
  }
}
