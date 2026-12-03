#include "orbvi_timesync/gnss_observer.hpp"
#include "orbvi_timesync/session_identity.hpp"
#include "process_pid_file.hpp"

#include <linux/pps.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <deque>
#include <dirent.h>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <mutex>
#include <optional>
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <utility>
#include <vector>

namespace {

using orbvi::timesync::GnssClockObserver;
using orbvi::timesync::GnssObserverConfig;
using orbvi::timesync::GnssObserverUpdate;
using orbvi::timesync::PpsKernelSample;
using orbvi::timesync::SyncState;
using orbvi::timesync::derive_process_session_id;

std::atomic<bool> stop_requested{false};

void signal_handler(int) { stop_requested.store(true); }

struct Options {
  std::string events_path;
  std::string pps_path;
  std::string uart_path;
  unsigned baud = 9600;
  int rmc_second_offset = 0;
  bool have_rmc_second_offset = false;
  std::int64_t pps_capture_uncertainty_ns = 0;
  bool have_pps_capture_uncertainty = false;
  std::int64_t maximum_cross_clock_step_ns = 10000000;
  std::uint64_t session_id = 0;
  bool trusted_source = false;
  std::uint64_t maximum_observations = 0;
  unsigned duration_seconds = 0;
  std::string pid_file_path;
};

void usage(std::ostream& output) {
  output
      << "Usage:\n"
         "  orbvi_gnss_observer --events FILE --rmc-utc-second-offset -1|0|1 [options]\n"
         "  orbvi_gnss_observer --pps DEV --uart DEV --rmc-utc-second-offset -1|0|1 [options]\n"
         "\n"
         "Read-only GNSS/PPS observer. It has no --apply mode and never calls\n"
         "clock_settime/adjtimex, USB, FunctionFS, Gadget or camera APIs. Live\n"
         "mode refuses to configure a UART if another process owns it.\n"
         "\n"
         "Required commissioning option:\n"
         "  --rmc-utc-second-offset N       RMC second minus associated PPS (-1..1)\n"
         "\n"
         "Live mode:\n"
         "  --pps DEV                       LinuxPPS device, e.g. /dev/pps1\n"
         "  --uart DEV                      unowned GNSS UART, e.g. /dev/ttyS1\n"
         "  --baud RATE                     4800, 9600, 19200, 38400, 57600, 115200\n"
         "\n"
         "Offline mode (tab-separated rows):\n"
         "  P<TAB>sequence<TAB>assert_realtime_ns<TAB>fetch_monotonic_ns<TAB>realtime_minus_monotonic_ns<TAB>cross_uncertainty_ns\n"
         "  R<TAB>receive_monotonic_ns<TAB>$GNRMC,...*checksum\n"
         "  T<TAB>monotonic_now_ns\n"
         "\n"
         "Trust and limits:\n"
         "  --trusted-source                explicitly acknowledge traceable UTC\n"
         "  --pps-capture-uncertainty-ns N  required with --trusted-source\n"
         "  --max-cross-clock-step-ns N     invalidate on realtime/monotonic jump\n"
         "  --session-id N                  nonzero boot/session identity\n"
         "  --max-observations N            stop after N emitted observations\n"
         "  --duration-seconds N            live-mode wall duration (0 unlimited)\n"
         "  --pid-file ABS_PATH             exclusive supervisor PID file\n"
         "  --help                          show this text\n"
         "\n"
         "OBS output is CSV:\n"
         "  OBS,source_id,source_domain,target_domain,session,sequence,source_ns,target_ns,receive_monotonic_ns,uncertainty_ns,absolute,reset\n";
}

template <typename Integer>
Integer integer(std::string_view text, const char* name) {
  Integer result{};
  const auto parsed = std::from_chars(text.data(), text.data() + text.size(),
                                      result);
  if (text.empty() || parsed.ec != std::errc{} ||
      parsed.ptr != text.data() + text.size()) {
    throw std::runtime_error(std::string("invalid ") + name + ": " +
                             std::string(text));
  }
  return result;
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
    if (argument == "--events") {
      options.events_path = value;
    } else if (argument == "--pps") {
      options.pps_path = value;
    } else if (argument == "--uart") {
      options.uart_path = value;
    } else if (argument == "--baud") {
      options.baud = integer<unsigned>(value, "baud");
    } else if (argument == "--rmc-utc-second-offset") {
      options.rmc_second_offset = integer<int>(value, "RMC second offset");
      options.have_rmc_second_offset = true;
    } else if (argument == "--pps-capture-uncertainty-ns") {
      options.pps_capture_uncertainty_ns =
          integer<std::int64_t>(value, "PPS capture uncertainty");
      options.have_pps_capture_uncertainty = true;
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
    } else if (argument == "--pid-file") {
      options.pid_file_path = value;
    } else {
      throw std::runtime_error("unknown option: " + argument);
    }
  }
  const bool offline = !options.events_path.empty();
  const bool live = !options.pps_path.empty() || !options.uart_path.empty();
  if (offline == live) {
    throw std::runtime_error(
        "select exactly one mode: --events, or both --pps and --uart");
  }
  if (live && (options.pps_path.empty() || options.uart_path.empty())) {
    throw std::runtime_error("live mode requires both --pps and --uart");
  }
  if (!options.have_rmc_second_offset || options.rmc_second_offset < -1 ||
      options.rmc_second_offset > 1) {
    throw std::runtime_error(
        "--rmc-utc-second-offset -1|0|1 is required");
  }
  if (options.pps_capture_uncertainty_ns < 0 ||
      options.maximum_cross_clock_step_ns <= 0) {
    throw std::runtime_error("uncertainty/clock-step limits are invalid");
  }
  if (options.trusted_source && !options.have_pps_capture_uncertainty) {
    throw std::runtime_error(
        "--trusted-source requires an explicit --pps-capture-uncertainty-ns");
  }
  if (offline && options.duration_seconds != 0) {
    throw std::runtime_error("--duration-seconds is live-mode only");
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
    throw std::runtime_error("cannot obtain a realtime/monotonic cross sample");
  }
  return best;
}

std::uint64_t process_session_id() {
  std::ifstream input("/proc/sys/kernel/random/boot_id");
  std::string value;
  if (!input || !std::getline(input, value) || value.empty()) {
    throw std::runtime_error("cannot read board boot_id; use --session-id");
  }
  return derive_process_session_id(
      value, static_cast<std::uint64_t>(getpid()),
      clock_ns(CLOCK_MONOTONIC));
}

bool numeric_name(const char* value) noexcept {
  if (!value || *value == '\0') return false;
  for (; *value != '\0'; ++value) {
    if (*value < '0' || *value > '9') return false;
  }
  return true;
}

std::vector<pid_t> device_owners(const std::string& device,
                                 bool& complete) {
  struct stat device_stat {};
  if (stat(device.c_str(), &device_stat) != 0 ||
      !S_ISCHR(device_stat.st_mode)) {
    throw std::runtime_error("UART path is not a character device: " + device);
  }
  complete = true;
  std::vector<pid_t> owners;
  DIR* proc = opendir("/proc");
  if (!proc) throw std::runtime_error("cannot inspect /proc for UART owners");
  while (auto* process = readdir(proc)) {
    if (!numeric_name(process->d_name)) continue;
    const auto pid = static_cast<pid_t>(std::strtol(process->d_name, nullptr, 10));
    if (pid <= 0 || pid == getpid()) continue;
    const std::string fd_directory =
        std::string("/proc/") + process->d_name + "/fd";
    DIR* fds = opendir(fd_directory.c_str());
    if (!fds) {
      if (errno == EACCES || errno == EPERM) complete = false;
      continue;
    }
    bool found = false;
    while (auto* fd = readdir(fds)) {
      if (!numeric_name(fd->d_name)) continue;
      const std::string path = fd_directory + "/" + fd->d_name;
      struct stat descriptor_stat {};
      if (stat(path.c_str(), &descriptor_stat) == 0 &&
          S_ISCHR(descriptor_stat.st_mode) &&
          descriptor_stat.st_rdev == device_stat.st_rdev) {
        found = true;
        break;
      }
    }
    closedir(fds);
    if (found) owners.push_back(pid);
  }
  closedir(proc);
  std::sort(owners.begin(), owners.end());
  owners.erase(std::unique(owners.begin(), owners.end()), owners.end());
  return owners;
}

speed_t baud_flag(unsigned baud) {
  switch (baud) {
    case 4800: return B4800;
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    default: throw std::runtime_error("unsupported UART baud rate");
  }
}

class SerialPort {
 public:
  SerialPort(const std::string& path, unsigned baud) {
    bool complete = false;
    const auto owners = device_owners(path, complete);
    if (!complete) {
      throw std::runtime_error(
          "cannot prove UART ownership from /proc; run with sufficient read permission");
    }
    if (!owners.empty()) {
      std::ostringstream message;
      message << "UART is already owned by PID" << (owners.size() > 1 ? "s " : " ");
      for (std::size_t index = 0; index < owners.size(); ++index) {
        if (index != 0) message << ',';
        message << owners[index];
      }
      throw std::runtime_error(message.str());
    }
    fd_ = open(path.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
      throw std::runtime_error("cannot open UART " + path + ": " +
                               std::strerror(errno));
    }
    if (ioctl(fd_, TIOCEXCL) != 0) {
      const std::string error = std::strerror(errno);
      close(fd_);
      fd_ = -1;
      throw std::runtime_error("cannot take exclusive UART access: " + error);
    }
    const auto after_open = device_owners(path, complete);
    if (!complete || !after_open.empty()) {
      ioctl(fd_, TIOCNXCL);
      close(fd_);
      fd_ = -1;
      throw std::runtime_error("UART ownership changed during exclusive open");
    }
    if (tcgetattr(fd_, &original_) != 0) {
      const std::string error = std::strerror(errno);
      ioctl(fd_, TIOCNXCL);
      close(fd_);
      fd_ = -1;
      throw std::runtime_error("cannot read UART termios: " + error);
    }
    have_original_ = true;
    auto configured = original_;
    cfmakeraw(&configured);
    configured.c_cflag |= CLOCAL | CREAD;
    configured.c_cflag &= ~(CSTOPB | PARENB | CRTSCTS | CSIZE);
    configured.c_cflag |= CS8;
    const auto speed = baud_flag(baud);
    if (cfsetispeed(&configured, speed) != 0 ||
        cfsetospeed(&configured, speed) != 0 ||
        tcsetattr(fd_, TCSANOW, &configured) != 0) {
      const std::string error = std::strerror(errno);
      restore();
      throw std::runtime_error("cannot configure UART: " + error);
    }
  }

  ~SerialPort() { restore(); }
  SerialPort(const SerialPort&) = delete;
  SerialPort& operator=(const SerialPort&) = delete;

  int fd() const noexcept { return fd_; }

 private:
  void restore() noexcept {
    if (fd_ < 0) return;
    if (have_original_) tcsetattr(fd_, TCSANOW, &original_);
    ioctl(fd_, TIOCNXCL);
    close(fd_);
    fd_ = -1;
  }

  int fd_ = -1;
  termios original_{};
  bool have_original_ = false;
};

class PpsReader {
 public:
  explicit PpsReader(const std::string& path) {
    fd_ = open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd_ < 0) {
      throw std::runtime_error("cannot open PPS device " + path + ": " +
                               std::strerror(errno));
    }
    int capabilities = 0;
    pps_kparams parameters{};
    if (ioctl(fd_, PPS_GETCAP, &capabilities) != 0 ||
        ioctl(fd_, PPS_GETPARAMS, &parameters) != 0) {
      const std::string error = std::strerror(errno);
      close(fd_);
      fd_ = -1;
      throw std::runtime_error("cannot inspect PPS capabilities: " + error);
    }
    if ((capabilities & PPS_CAPTUREASSERT) == 0 ||
        (capabilities & PPS_CANWAIT) == 0 ||
        (parameters.mode & PPS_CAPTUREASSERT) == 0) {
      close(fd_);
      fd_ = -1;
      throw std::runtime_error(
          "PPS source does not already provide waitable assert capture");
    }
    worker_ = std::thread([this] { run(); });
  }

  ~PpsReader() {
    stop_.store(true);
    if (worker_.joinable()) worker_.join();
    if (fd_ >= 0) close(fd_);
  }
  PpsReader(const PpsReader&) = delete;
  PpsReader& operator=(const PpsReader&) = delete;

  std::vector<PpsKernelSample> drain() {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<PpsKernelSample> output;
    while (!samples_.empty()) {
      output.push_back(samples_.front());
      samples_.pop_front();
    }
    return output;
  }

  std::string error() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return error_;
  }

 private:
  void set_error(std::string error) {
    std::lock_guard<std::mutex> lock(mutex_);
    error_ = std::move(error);
  }

  void run() noexcept {
    std::uint32_t previous_sequence = 0;
    while (!stop_.load() && !stop_requested.load()) {
      pps_fdata data{};
      data.timeout.sec = 1;
      data.timeout.nsec = 0;
      data.timeout.flags = 0;
      if (ioctl(fd_, PPS_FETCH, &data) != 0) {
        if (errno == EINTR || errno == EAGAIN || errno == ETIMEDOUT) continue;
        set_error(std::string("PPS_FETCH failed: ") + std::strerror(errno));
        return;
      }
      if (data.info.assert_sequence == 0 ||
          data.info.assert_sequence == previous_sequence) {
        continue;
      }
      previous_sequence = data.info.assert_sequence;
      try {
        if ((data.info.assert_tu.flags & PPS_TIME_INVALID) != 0 ||
            data.info.assert_tu.sec <= 0 || data.info.assert_tu.nsec < 0 ||
            data.info.assert_tu.nsec >= 1000000000) {
          throw std::runtime_error("PPS assert timestamp is invalid");
        }
        const auto fetch = clock_ns(CLOCK_MONOTONIC);
        const auto cross = cross_clock_sample();
        if (data.info.assert_tu.sec >
            std::numeric_limits<std::int64_t>::max() / 1000000000LL) {
          throw std::runtime_error("PPS assert timestamp overflows int64");
        }
        PpsKernelSample sample;
        sample.sequence = data.info.assert_sequence;
        sample.assert_realtime_ns =
            data.info.assert_tu.sec * 1000000000LL + data.info.assert_tu.nsec;
        sample.fetch_monotonic_ns = fetch;
        sample.realtime_minus_monotonic_ns =
            cross.realtime_minus_monotonic_ns;
        sample.cross_timestamp_uncertainty_ns = cross.uncertainty_ns;
        std::lock_guard<std::mutex> lock(mutex_);
        samples_.push_back(sample);
        if (samples_.size() > 16U) samples_.pop_front();
      } catch (const std::exception& error) {
        set_error(error.what());
        return;
      }
    }
  }

  int fd_ = -1;
  std::atomic<bool> stop_{false};
  std::thread worker_;
  mutable std::mutex mutex_;
  std::deque<PpsKernelSample> samples_;
  std::string error_;
};

class ObservationPrinter {
 public:
  explicit ObservationPrinter(std::uint64_t limit) : limit_(limit) {}

  void update(const GnssObserverUpdate& update) {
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

std::vector<std::string_view> tabs(std::string_view line) {
  std::vector<std::string_view> result;
  std::size_t begin = 0;
  while (begin <= line.size()) {
    const auto end = line.find('\t', begin);
    if (end == std::string_view::npos) {
      result.push_back(line.substr(begin));
      break;
    }
    result.push_back(line.substr(begin, end - begin));
    begin = end + 1U;
  }
  return result;
}

void print_final(const GnssClockObserver& observer,
                 const ObservationPrinter& printer) {
  const auto status = observer.snapshot();
  std::cout << std::fixed << std::setprecision(12)
            << "pairing_state="
            << orbvi::timesync::to_string(status.pairing_state) << '\n'
            << "model_state="
            << orbvi::timesync::to_string(status.model.state) << '\n'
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
            << "rmc_sentences=" << status.rmc_sentences << '\n'
            << "observations=" << printer.observations() << '\n'
            << "rejected_events=" << status.rejected_events << '\n'
            << "cross_clock_steps=" << status.cross_clock_steps << '\n'
            << "status=" << status.status << '\n';
  const bool pass = status.model.state == SyncState::locked ||
                    status.model.state == SyncState::holdover;
  std::cout << "result=" << (pass ? "PASS" : "INCOMPLETE") << '\n';
}

int run_offline(const Options& options, GnssClockObserver& observer,
                ObservationPrinter& printer) {
  std::ifstream input(options.events_path);
  if (!input) {
    throw std::runtime_error("cannot open event file: " + options.events_path);
  }
  std::cout << "evidence=OFFLINE_EVENTS_NOT_LIVE_GNSS_OR_PPS\n";
  std::string line;
  std::size_t line_number = 0;
  while (std::getline(input, line)) {
    ++line_number;
    if (line.empty() || line.front() == '#') continue;
    const auto fields = tabs(line);
    GnssObserverUpdate update;
    if (fields[0] == "P") {
      if (fields.size() != 6U) {
        throw std::runtime_error("P row needs 6 fields at line " +
                                 std::to_string(line_number));
      }
      PpsKernelSample sample;
      sample.sequence = integer<std::uint64_t>(fields[1], "PPS sequence");
      sample.assert_realtime_ns =
          integer<std::int64_t>(fields[2], "PPS realtime");
      sample.fetch_monotonic_ns =
          integer<std::int64_t>(fields[3], "PPS fetch monotonic");
      sample.realtime_minus_monotonic_ns =
          integer<std::int64_t>(fields[4], "cross-clock offset");
      sample.cross_timestamp_uncertainty_ns =
          integer<std::int64_t>(fields[5], "cross-clock uncertainty");
      update = observer.on_pps(sample);
    } else if (fields[0] == "R") {
      if (fields.size() != 3U) {
        throw std::runtime_error("R row needs 3 fields at line " +
                                 std::to_string(line_number));
      }
      update = observer.on_rmc(
          fields[2], integer<std::int64_t>(fields[1], "RMC receive time"));
    } else if (fields[0] == "T") {
      if (fields.size() != 2U) {
        throw std::runtime_error("T row needs 2 fields at line " +
                                 std::to_string(line_number));
      }
      observer.tick(integer<std::int64_t>(fields[1], "tick time"));
      continue;
    } else {
      throw std::runtime_error("unknown event row at line " +
                               std::to_string(line_number));
    }
    printer.update(update);
    if (printer.reached_limit()) break;
  }
  if (!input.eof() && !printer.reached_limit()) {
    throw std::runtime_error("failed while reading offline event file");
  }
  print_final(observer, printer);
  const auto model = observer.snapshot().model;
  return (model.state == SyncState::locked ||
          model.state == SyncState::holdover)
             ? 0
             : 1;
}

void process_serial_bytes(std::string& buffer, const char* bytes,
                          std::size_t count, GnssClockObserver& observer,
                          ObservationPrinter& printer) {
  for (std::size_t index = 0; index < count; ++index) {
    const char value = bytes[index];
    if (value == '\r' || value == '\n') {
      if (!buffer.empty()) {
        printer.update(observer.on_rmc(buffer, clock_ns(CLOCK_MONOTONIC)));
        buffer.clear();
      }
      continue;
    }
    if (buffer.size() >= 1024U) {
      buffer.clear();
      std::cerr << "event_rejected=UART line exceeds 1024 bytes\n";
      continue;
    }
    buffer.push_back(value);
  }
}

int run_live(const Options& options, GnssClockObserver& observer,
             ObservationPrinter& printer) {
  bool ownership_complete = false;
  const auto owners = device_owners(options.uart_path, ownership_complete);
  if (!ownership_complete || !owners.empty()) {
    throw std::runtime_error(
        "UART is not proven free; live observer did not open it");
  }
  SerialPort uart(options.uart_path, options.baud);
  PpsReader pps(options.pps_path);
  std::cout << "evidence=LIVE_PPS_UART_REQUIRES_HARDWARE_REVIEW\n";
  const auto start = std::chrono::steady_clock::now();
  const auto deadline = options.duration_seconds == 0
                            ? std::chrono::steady_clock::time_point::max()
                            : start + std::chrono::seconds(options.duration_seconds);
  std::string uart_line;
  while (!stop_requested.load() && !printer.reached_limit() &&
         std::chrono::steady_clock::now() < deadline) {
    for (const auto& sample : pps.drain()) {
      printer.update(observer.on_pps(sample));
    }
    const auto pps_error = pps.error();
    if (!pps_error.empty()) throw std::runtime_error(pps_error);
    pollfd descriptor{uart.fd(), POLLIN, 0};
    const int ready = poll(&descriptor, 1, 100);
    if (ready < 0) {
      if (errno == EINTR) continue;
      throw std::runtime_error(std::string("UART poll failed: ") +
                               std::strerror(errno));
    }
    if (ready > 0 && (descriptor.revents & POLLIN) != 0) {
      char bytes[512];
      const auto count = read(uart.fd(), bytes, sizeof(bytes));
      if (count > 0) {
        process_serial_bytes(uart_line, bytes, static_cast<std::size_t>(count),
                             observer, printer);
      } else if (count < 0 && errno != EAGAIN && errno != EINTR) {
        throw std::runtime_error(std::string("UART read failed: ") +
                                 std::strerror(errno));
      }
    }
    if ((descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
      throw std::runtime_error("UART reported hangup/error");
    }
    observer.tick(clock_ns(CLOCK_MONOTONIC));
  }
  for (const auto& sample : pps.drain()) {
    printer.update(observer.on_pps(sample));
  }
  print_final(observer, printer);
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const auto options = parse_options(argc, argv);
    orbvi::timesync::detail::ProcessPidFile pid_file(options.pid_file_path);
    GnssObserverConfig config;
    config.rmc_utc_second_offset = options.rmc_second_offset;
    config.pps_capture_uncertainty_ns = options.pps_capture_uncertainty_ns;
    config.maximum_cross_clock_step_ns = options.maximum_cross_clock_step_ns;
    config.base_session_id = options.session_id != 0
                                 ? options.session_id
                                 : (options.events_path.empty()
                                        ? process_session_id()
                                        : 1);
    config.trusted_utc_source = options.trusted_source;
    GnssClockObserver observer(config);
    ObservationPrinter printer(options.maximum_observations);
    if (!options.events_path.empty()) {
      return run_offline(options, observer, printer);
    }
    std::cout << "observer_process_session_id=" << config.base_session_id
              << '\n';
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);
    return run_live(options, observer, printer);
  } catch (const std::exception& error) {
    std::cerr << "orbvi_gnss_observer: " << error.what() << '\n';
    return 2;
  }
}
