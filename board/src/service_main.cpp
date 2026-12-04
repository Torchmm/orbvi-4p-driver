#include "orbvi_usb/control_protocol.hpp"
#include "orbvi_usb/board/device_control_manager.hpp"
#include "orbvi_usb/board/time_metadata_service.hpp"
#include "orbvi_usb/protocol.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <sys/file.h>
#include <sys/random.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

namespace usb = orbvi::usb;
namespace board = orbvi::usb::board;
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

namespace {

volatile sig_atomic_t interrupted_signal = 0;

extern "C" void on_signal(int signal_number) {
  interrupted_signal = signal_number;
}

struct Options {
  std::string parameters_file = "/userdata/orbvi-usb/device-parameters.bin";
  std::string socket_path = "/run/x5-usb-gadget/bulk.sock";
  std::string producer_path;
  std::string state_dir = "/userdata/orbvi-usb/service-state";
  std::string log_dir = "/userdata/orbvi-usb/logs";
  std::string generation_file =
      "/userdata/orbvi-usb/service-state/producer.generation";
  // The resident four-camera path is throughput-bound.  Keep the generic
  // Producer CLI conservative, but use the measured production tuning here:
  // a blocking client avoids poll/EAGAIN churn and split8-tx1 keeps RAW
  // preparation off the sole USB sender CPU.
  std::string producer_socket_io_mode = "blocking";
  std::string producer_thread_affinity_profile = "split8-tx1";
  std::string producer_data_endpoint;
  std::string producer_image_transport = "x5us-bulk";
  std::string producer_raw8_uvc_socket =
      "/run/x5-usb-gadget/raw8.sock";
  bool producer_read_exposure = false;
  std::string producer_time_authority = "external-pps-uart";
  std::uint64_t producer_time_capture_uncertainty_ns = 1000000;
  bool producer_time_uncertainty_was_set = false;
  std::string producer_time_pps_assert = "/sys/class/pps/pps1/assert";
  std::string producer_time_refid = ".GPS.";
  std::uint32_t producer_trigger_frequency_hz = 10;
  std::uint32_t default_lease_ms = 5000;
  std::uint32_t minimum_lease_ms = 2000;
  std::uint32_t maximum_lease_ms = 30000;
  std::uint32_t restart_delay_ms = 1000;
  unsigned maximum_restarts = 5;
  std::uint32_t restart_window_ms = 60000;
  bool help = false;
};

std::uint64_t monotonic_ns() noexcept {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          Clock::now().time_since_epoch())
          .count());
}

std::string error_text(const char* operation) {
  return std::string(operation) + ": " + std::strerror(errno);
}

template <typename Integer>
Integer parse_unsigned(const char* text, const char* option) {
  if (!text || *text == '\0' || *text == '-') {
    throw std::invalid_argument(std::string(option) +
                                " requires an unsigned integer");
  }
  std::uint64_t value = 0;
  for (const char* cursor = text; *cursor; ++cursor) {
    if (*cursor < '0' || *cursor > '9') {
      throw std::invalid_argument(std::string("invalid value for ") + option);
    }
    const unsigned digit = static_cast<unsigned>(*cursor - '0');
    if (value > (std::numeric_limits<std::uint64_t>::max() - digit) / 10U) {
      throw std::invalid_argument(std::string("value too large for ") + option);
    }
    value = value * 10U + digit;
  }
  if (value > static_cast<std::uint64_t>(
                  std::numeric_limits<Integer>::max())) {
    throw std::invalid_argument(std::string("value too large for ") + option);
  }
  return static_cast<Integer>(value);
}

const char* value(int argc, char** argv, int& index) {
  if (++index >= argc) {
    throw std::invalid_argument(std::string(argv[index - 1]) +
                                " requires a value");
  }
  return argv[index];
}

Options parse_options(int argc, char** argv) {
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument(argv[index]);
    if (argument == "--parameters-file") {
      options.parameters_file = value(argc, argv, index);
    } else if (argument == "--socket") {
      options.socket_path = value(argc, argv, index);
    } else if (argument == "--producer") {
      options.producer_path = value(argc, argv, index);
    } else if (argument == "--state-dir") {
      options.state_dir = value(argc, argv, index);
    } else if (argument == "--log-dir") {
      options.log_dir = value(argc, argv, index);
    } else if (argument == "--generation-file") {
      options.generation_file = value(argc, argv, index);
    } else if (argument == "--producer-socket-io-mode") {
      options.producer_socket_io_mode = value(argc, argv, index);
    } else if (argument == "--producer-thread-affinity-profile") {
      options.producer_thread_affinity_profile = value(argc, argv, index);
    } else if (argument == "--producer-data-endpoint") {
      options.producer_data_endpoint = value(argc, argv, index);
    } else if (argument == "--producer-image-transport") {
      options.producer_image_transport = value(argc, argv, index);
    } else if (argument == "--producer-raw8-uvc-socket") {
      options.producer_raw8_uvc_socket = value(argc, argv, index);
    } else if (argument == "--producer-read-exposure") {
      options.producer_read_exposure = true;
    } else if (argument == "--producer-trigger-frequency-hz") {
      options.producer_trigger_frequency_hz = parse_unsigned<std::uint32_t>(
          value(argc, argv, index), "--producer-trigger-frequency-hz");
    } else if (argument == "--producer-time-authority") {
      options.producer_time_authority = value(argc, argv, index);
    } else if (argument == "--producer-time-pps-assert") {
      options.producer_time_pps_assert = value(argc, argv, index);
    } else if (argument == "--producer-time-refid") {
      options.producer_time_refid = value(argc, argv, index);
    } else if (argument == "--producer-time-capture-uncertainty-ns") {
      options.producer_time_uncertainty_was_set = true;
      options.producer_time_capture_uncertainty_ns =
          parse_unsigned<std::uint64_t>(
              value(argc, argv, index),
              "--producer-time-capture-uncertainty-ns");
    } else if (argument == "--default-lease-ms") {
      options.default_lease_ms = parse_unsigned<std::uint32_t>(
          value(argc, argv, index), "--default-lease-ms");
    } else if (argument == "--minimum-lease-ms") {
      options.minimum_lease_ms = parse_unsigned<std::uint32_t>(
          value(argc, argv, index), "--minimum-lease-ms");
    } else if (argument == "--maximum-lease-ms") {
      options.maximum_lease_ms = parse_unsigned<std::uint32_t>(
          value(argc, argv, index), "--maximum-lease-ms");
    } else if (argument == "--restart-delay-ms") {
      options.restart_delay_ms = parse_unsigned<std::uint32_t>(
          value(argc, argv, index), "--restart-delay-ms");
    } else if (argument == "--maximum-restarts") {
      options.maximum_restarts = parse_unsigned<unsigned>(
          value(argc, argv, index), "--maximum-restarts");
    } else if (argument == "--restart-window-ms") {
      options.restart_window_ms = parse_unsigned<std::uint32_t>(
          value(argc, argv, index), "--restart-window-ms");
    } else if (argument == "--help" || argument == "-h") {
      options.help = true;
    } else {
      throw std::invalid_argument("unknown option: " + argument);
    }
  }
  if (options.help) return options;
  if (options.socket_path.empty() || options.producer_path.empty() ||
      options.state_dir.empty() || options.log_dir.empty() ||
      options.generation_file.empty() || options.parameters_file.empty()) {
    throw std::invalid_argument("socket, producer, state, log and generation paths are required");
  }
  if (options.minimum_lease_ms == 0 ||
      options.minimum_lease_ms > options.default_lease_ms ||
      options.default_lease_ms > options.maximum_lease_ms ||
      options.restart_delay_ms == 0 || options.maximum_restarts == 0 ||
      options.restart_window_ms < options.restart_delay_ms) {
    throw std::invalid_argument("invalid lease or restart policy");
  }
  if (options.producer_socket_io_mode != "nonblocking" &&
      options.producer_socket_io_mode != "blocking") {
    throw std::invalid_argument(
        "producer socket I/O mode must be nonblocking or blocking");
  }
  if (options.producer_thread_affinity_profile != "none" &&
      options.producer_thread_affinity_profile != "split8-tx1" &&
      options.producer_thread_affinity_profile != "split8-bridge01") {
    throw std::invalid_argument(
        "producer thread affinity profile must be none, split8-tx1, or "
        "split8-bridge01");
  }
  if (!options.producer_data_endpoint.empty() &&
      options.producer_data_endpoint != "/dev/usb-ffs/x5-data/ep1") {
    throw std::invalid_argument(
        "producer data endpoint must be /dev/usb-ffs/x5-data/ep1");
  }
  if (options.producer_image_transport != "x5us-bulk" &&
      options.producer_image_transport != "raw8-uvc" &&
      options.producer_image_transport != "nv12-bulk") {
    throw std::invalid_argument(
        "producer image transport must be x5us-bulk, raw8-uvc or nv12-bulk");
  }
  if (options.producer_raw8_uvc_socket.empty()) {
    throw std::invalid_argument("producer RAW8 UVC socket is empty");
  }
  if (options.producer_trigger_frequency_hz == 0 ||
      options.producer_trigger_frequency_hz > 30) {
    throw std::invalid_argument(
        "producer trigger frequency must be in the range 1..30");
  }
  if (options.producer_time_authority != "disabled" &&
      options.producer_time_authority != "simulated-mcu" &&
      options.producer_time_authority != "external-pps-uart" &&
      options.producer_time_authority != "trusted-gnss") {
    throw std::invalid_argument(
        "producer time authority must be disabled, simulated-mcu, external-pps-uart, or "
        "trusted-gnss");
  }
  if (options.producer_time_authority == "trusted-gnss" &&
      (!options.producer_time_uncertainty_was_set ||
       options.producer_time_capture_uncertainty_ns == 0)) {
    throw std::invalid_argument(
        "trusted-gnss requires a nonzero producer capture uncertainty");
  }
  return options;
}

void usage(std::ostream& output, const char* executable) {
  output
      << "Usage: " << executable << " --producer PATH [options]\n\n"
         "Resident ORBVI USB control service. It owns the sole x5-bulkd Unix\n"
         "connection, waits idle for USB START, and launches the Producer with\n"
         "an inherited write descriptor. It never changes Gadget/configfs.\n\n"
         "  --socket PATH              x5-bulkd socket\n"
         "  --parameters-file PATH     persistent device settings (outside releases)\n"
         "  --producer PATH            immutable orbvi-usb-producer binary\n"
         "  --state-dir DIR            lock/PID/current state directory\n"
         "  --log-dir DIR              retained per-attempt Producer logs\n"
         "  --generation-file PATH     X5US generation counter\n"
         "  --producer-socket-io-mode M blocking (default) or nonblocking\n"
         "  --producer-thread-affinity-profile P\n"
         "                             split8-tx1 (default), split8-bridge01,\n"
         "                             or none\n"
         "  --producer-data-endpoint PATH\n"
         "                             optional direct enabled FunctionFS ep1\n"
         "  --producer-image-transport MODE\n"
         "                             x5us-bulk (default), raw8-uvc, nv12-bulk\n"
         "  --producer-raw8-uvc-socket PATH\n"
         "                             RAW8 UVC daemon socket\n"
         "  --producer-read-exposure  enable SC132GS exposure snapshots\n"
         "  --producer-trigger-frequency-hz N\n"
         "                             external GPIO rate 1..30 (default 10)\n"
         "  --producer-time-authority MODE\n"
         "                             external-pps-uart (default), disabled, simulated-mcu, or\n"
         "                             trusted-gnss\n"
         "  --producer-time-pps-assert PATH\n"
         "                             PPS sysfs assert (default /sys/class/pps/pps1/assert)\n"
         "  --producer-time-refid REFID ntpd peer refid (default .GPS.)\n"
         "  --producer-time-capture-uncertainty-ns N\n"
         "                             source budget (default 1000000); explicit and\n"
         "                             nonzero for trusted-gnss\n"
         "  --default-lease-ms N       default host lease (5000)\n"
         "  --minimum-lease-ms N       minimum accepted lease (2000)\n"
         "  --maximum-lease-ms N       maximum accepted lease (30000)\n"
         "  --restart-delay-ms N       crash restart delay (1000)\n"
         "  --maximum-restarts N       crash-loop limit (5)\n"
         "  --restart-window-ms N      crash-loop window (60000)\n"
         "  --help                     show this text\n";
}

std::array<std::uint8_t, 16> random_id() {
  std::array<std::uint8_t, 16> output{};
  std::size_t offset = 0;
  while (offset < output.size()) {
    const ssize_t count =
        ::getrandom(output.data() + offset, output.size() - offset, 0);
    if (count > 0) {
      offset += static_cast<std::size_t>(count);
    } else if (count < 0 && errno == EINTR) {
      continue;
    } else {
      throw std::runtime_error(error_text("getrandom"));
    }
  }
  return output;
}

std::array<std::uint8_t, 16> read_boot_id() {
  std::ifstream input("/proc/sys/kernel/random/boot_id");
  std::string text;
  input >> text;
  std::array<std::uint8_t, 16> output{};
  if (!input || text.size() != 36) {
    throw std::runtime_error("cannot read Linux boot_id");
  }
  auto nibble = [](char character) -> int {
    if (character >= '0' && character <= '9') return character - '0';
    if (character >= 'a' && character <= 'f') return character - 'a' + 10;
    if (character >= 'A' && character <= 'F') return character - 'A' + 10;
    return -1;
  };
  std::size_t output_index = 0;
  for (std::size_t index = 0; index < text.size();) {
    if (text[index] == '-') {
      ++index;
      continue;
    }
    if (index + 1 >= text.size() || output_index >= output.size()) {
      throw std::runtime_error("invalid Linux boot_id");
    }
    const int high = nibble(text[index]);
    const int low = nibble(text[index + 1]);
    if (high < 0 || low < 0) {
      throw std::runtime_error("invalid Linux boot_id");
    }
    output[output_index++] =
        static_cast<std::uint8_t>((high << 4) | low);
    index += 2;
  }
  if (output_index != output.size()) {
    throw std::runtime_error("invalid Linux boot_id");
  }
  return output;
}

void write_text(const fs::path& path, const std::string& text) {
  const fs::path temporary = path.string() + ".tmp." +
                             std::to_string(static_cast<long long>(::getpid()));
  {
    std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
    if (!output) throw std::runtime_error("cannot write " + temporary.string());
    output << text << '\n';
    output.flush();
    if (!output) throw std::runtime_error("cannot write " + temporary.string());
  }
  fs::rename(temporary, path);
}

class Service {
 public:
  explicit Service(Options options)
      : options_(std::move(options)),
        boot_id_(read_boot_id()),
        parser_(&Service::on_request_static, this),
        service_started_ns_(monotonic_ns()) {
    usb::DeviceParameters defaults;
    defaults.trigger_hz = options_.producer_trigger_frequency_hz;
    parameters_ = std::make_unique<board::DeviceControlManager>(options_.parameters_file,
        defaults, options_.producer_image_transport == "nv12-bulk");
    if (!parameters_->load_error().empty())
      std::cerr << "orbvi-usb-service: invalid persisted parameters; using defaults: "
                << parameters_->load_error() << '\n';
    board::BoardTimeMetadataServiceOptions time;
    time.pps_assert_path = options_.producer_time_pps_assert;
    time.ntpd_refid = options_.producer_time_refid;
    time.source_capture_uncertainty_ns = options_.producer_time_capture_uncertainty_ns;
    if (options_.producer_time_authority == "disabled") time.authority = board::BoardTimeAuthority::disabled;
    else if (options_.producer_time_authority == "simulated-mcu") time.authority = board::BoardTimeAuthority::simulated_mcu;
    else if (options_.producer_time_authority == "trusted-gnss") time.authority = board::BoardTimeAuthority::trusted_gnss;
    time_status_ = std::make_unique<board::BoardTimeMetadataService>(time, boot_id_);
  }

  int run() {
    fs::create_directories(options_.state_dir);
    fs::create_directories(options_.log_dir);
    acquire_lock();
    write_text(fs::path(options_.state_dir) / "service.pid",
               std::to_string(static_cast<long long>(::getpid())));
    set_state("idle");
    install_signals();
    std::cerr << "orbvi-usb-service: ready, waiting for x5-bulkd at "
              << options_.socket_path
              << " producer_socket_io_mode="
              << options_.producer_socket_io_mode
              << " producer_thread_affinity_profile="
              << options_.producer_thread_affinity_profile
              << " producer_trigger_frequency_hz="
              << options_.producer_trigger_frequency_hz << '\n';

    while (interrupted_signal == 0) {
      reap_child();
      enforce_lease();
      maybe_restart_child();
      // Remain single-threaded before fork/exec. The observer never owns UART
      // or PPS and has a bounded ntpq query even with no Producer running.
      time_status_->poll_status();
      if (socket_fd_ < 0) {
        connect_socket();
        if (socket_fd_ < 0) {
          wait_interruptible(std::chrono::milliseconds(500));
          continue;
        }
      }

      pollfd descriptor{socket_fd_, POLLIN, 0};
      const int result = ::poll(&descriptor, 1, 250);
      if (result < 0) {
        if (errno == EINTR) continue;
        std::cerr << error_text("poll(bulk.sock)") << '\n';
        disconnect_socket();
        continue;
      }
      if (result == 0) continue;
      if ((descriptor.revents & POLLIN) != 0) {
        std::array<std::uint8_t, 4096> bytes{};
        const ssize_t count = ::recv(socket_fd_, bytes.data(), bytes.size(), 0);
        if (count > 0) {
          parser_.feed(bytes.data(), static_cast<std::size_t>(count));
        } else if (count == 0 ||
                   (errno != EINTR && errno != EAGAIN &&
                    errno != EWOULDBLOCK)) {
          disconnect_socket();
        }
      }
      if ((descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
        disconnect_socket();
      }
    }

    desired_streaming_ = false;
    stop_child(SIGINT, std::chrono::seconds(10));
    disconnect_socket();
    set_state("stopped");
    std::cerr << "orbvi-usb-service: stopped by signal "
              << interrupted_signal << '\n';
    return 128 + interrupted_signal;
  }

 private:
  static void on_request_static(const usb::ControlRequest& request,
                                void* context) {
    static_cast<Service*>(context)->on_request(request);
  }

  void acquire_lock() {
    const fs::path path = fs::path(options_.state_dir) / "service.lock";
    lock_fd_ = ::open(path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (lock_fd_ < 0) throw std::runtime_error(error_text("open service.lock"));
    if (::flock(lock_fd_, LOCK_EX | LOCK_NB) < 0) {
      throw std::runtime_error("another orbvi-usb-service already owns " +
                               path.string());
    }
  }

  void install_signals() {
    struct sigaction action {};
    action.sa_handler = on_signal;
    sigemptyset(&action.sa_mask);
    if (::sigaction(SIGINT, &action, nullptr) < 0 ||
        ::sigaction(SIGTERM, &action, nullptr) < 0) {
      throw std::runtime_error(error_text("sigaction"));
    }
    struct sigaction child_action {};
    child_action.sa_handler = SIG_DFL;
    child_action.sa_flags = SA_NOCLDSTOP;
    sigemptyset(&child_action.sa_mask);
    if (::sigaction(SIGCHLD, &child_action, nullptr) < 0) {
      throw std::runtime_error(error_text("sigaction(SIGCHLD)"));
    }
  }

  void set_state(const std::string& state) {
    if (state == "streaming") control_state_ = usb::ControlState::streaming;
    else if (state == "starting" || state == "restarting") control_state_ = usb::ControlState::starting;
    else if (state == "stopping") control_state_ = usb::ControlState::stopping;
    else if (state == "fault") control_state_ = usb::ControlState::fault;
    else control_state_ = usb::ControlState::idle;
    write_text(fs::path(options_.state_dir) / "state", state);
  }

  void connect_socket() {
    const int fd =
        ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (fd < 0) {
      std::cerr << error_text("socket(AF_UNIX)") << '\n';
      return;
    }
    if (options_.socket_path.size() >= sizeof(sockaddr_un::sun_path)) {
      ::close(fd);
      throw std::runtime_error("bulk socket path is too long");
    }
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    std::memcpy(address.sun_path, options_.socket_path.c_str(),
                options_.socket_path.size() + 1U);
    int result = ::connect(fd, reinterpret_cast<sockaddr*>(&address),
                           sizeof(address));
    if (result < 0 && errno == EINPROGRESS) {
      pollfd descriptor{fd, POLLOUT, 0};
      do {
        result = ::poll(&descriptor, 1, 1000);
      } while (result < 0 && errno == EINTR && interrupted_signal == 0);
      if (result > 0) {
        int socket_error = 0;
        socklen_t length = sizeof(socket_error);
        if (::getsockopt(fd, SOL_SOCKET, SO_ERROR, &socket_error, &length) < 0) {
          socket_error = errno;
        }
        if (socket_error == 0) result = 0;
        else errno = socket_error;
      } else if (result == 0) {
        errno = ETIMEDOUT;
        result = -1;
      }
    }
    if (result < 0) {
      ::close(fd);
      return;
    }
    socket_fd_ = fd;
    parser_.reset();
    std::cerr << "orbvi-usb-service: owns x5-bulkd client connection\n";
    if (desired_streaming_ && child_pid_ <= 0 && Clock::now() < lease_deadline_) {
      restart_due_ = Clock::now();
    }
  }

  void disconnect_socket() {
    if (socket_fd_ >= 0) ::close(socket_fd_);
    socket_fd_ = -1;
    parser_.reset();
    if (child_pid_ > 0) {
      std::cerr << "orbvi-usb-service: control socket lost; stopping Producer\n";
      stop_child(SIGINT, std::chrono::seconds(5));
    }
  }

  bool send_all(const std::uint8_t* data, std::size_t size) {
    std::size_t offset = 0;
    const auto deadline = Clock::now() + std::chrono::seconds(1);
    while (offset < size) {
      const ssize_t count = ::send(socket_fd_, data + offset, size - offset,
                                   MSG_NOSIGNAL | MSG_DONTWAIT);
      if (count > 0) {
        offset += static_cast<std::size_t>(count);
        continue;
      }
      if (count < 0 && errno == EINTR) continue;
      if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK) &&
          Clock::now() < deadline) {
        pollfd descriptor{socket_fd_, POLLOUT, 0};
        const int result = ::poll(&descriptor, 1, 100);
        if (result >= 0 || errno == EINTR) continue;
      }
      return false;
    }
    return true;
  }

  bool send_response(const usb::ControlResponse& response,
                     const std::vector<std::uint8_t>* body = nullptr) {
    std::vector<std::uint8_t> payload;
    if (body) payload = usb::encode_device_reply(response, *body);
    else {
      const auto legacy = usb::encode_control_response_payload(response);
      payload.assign(legacy.begin(), legacy.end());
    }
    if (socket_fd_ < 0) return false;
    if (child_pid_ > 0) {
      // Only the Producer's encoder may reserve sequences or write Bulk IN.
      // A private packet preserves payload boundaries without copying images.
      const auto count = ::send(reply_fd_, payload.data(), payload.size(), MSG_NOSIGNAL | MSG_DONTWAIT);
      if (count != static_cast<ssize_t>(payload.size())) {
        std::cerr << "orbvi-usb-service: control reply relay unavailable/full\n";
        return false;
      }
      return true;
    }
    const auto session_id = random_id();
    std::vector<std::uint8_t> session_payload(usb::kSessionPayloadV1Size, 0);
    usb::store_le32(session_payload.data() + 0, 1);
    usb::store_le32(session_payload.data() + 4, 0);
    usb::store_le64(session_payload.data() + 8, ++service_generation_);
    std::copy(boot_id_.begin(), boot_id_.end(),
              session_payload.begin() + 16);
    usb::store_le64(session_payload.data() + 32, service_started_ns_);
    usb::store_le32(session_payload.data() + 52,
                    usb::kMaxCommandPayloadSize);
    const auto session = usb::encode_v2_record(
        usb::MessageType::session, usb::kV2FlagSessionInitial, 0,
        monotonic_ns(), usb::SessionId{session_id}, session_payload, true);
    const auto command = usb::encode_v2_record(
        usb::MessageType::command, 0, 1, monotonic_ns(),
        usb::SessionId{session_id}, payload);
    const std::uint8_t flush = 0;
    return send_all(&flush, 1) && send_all(session.data(), session.size()) &&
           send_all(command.data(), command.size());
  }

  bool valid_start(const usb::ControlRequest& request) const noexcept {
    return request.camera_mask == 0x0fU &&
           request.flags == usb::kControlProductionFlags &&
           request.maximum_skew_ns != 0 &&
           request.lease_timeout_ms >= options_.minimum_lease_ms &&
           request.lease_timeout_ms <= options_.maximum_lease_ms;
  }

  void refresh_lease(const usb::ControlRequest& request) {
    const std::uint32_t lease = request.lease_timeout_ms == 0
                                    ? options_.default_lease_ms
                                    : request.lease_timeout_ms;
    lease_deadline_ = Clock::now() + std::chrono::milliseconds(lease);
  }

  void on_request(const usb::ControlRequest& request) {
    // KEEPALIVE arrives once per second during normal streaming.  Do not turn
    // that healthy control traffic into an unbounded service log; START, STOP
    // and STATUS remain visible for diagnosis.
    if (request.opcode != usb::ControlOpcode::keepalive) {
      std::cerr << "orbvi-usb-service: command="
                << usb::to_string(request.opcode)
                << " request_id=" << request.request_id << '\n';
    }
    switch (request.opcode) {
      case usb::ControlOpcode::start: {
        if (!valid_start(request)) {
          usb::ControlResponse response;
          response.opcode = request.opcode;
          response.request_id = request.request_id;
          response.status = usb::ControlStatus::invalid_request;
          response.state = control_state_;
          send_response(response);
          return;
        }
        if (desired_streaming_ && request.request_id == active_request_id_) {
          refresh_lease(request);
          return;
        }
        if (child_pid_ > 0 || desired_streaming_) {
          // Never emit a response concurrently with Producer X5US writes.
          return;
        }
        std::string configuration_error;
        if (!parameters_->prepare_startup(fs::path(options_.state_dir) / "producer.parameters.bin", configuration_error)) {
          usb::ControlResponse failed;
          failed.opcode = request.opcode; failed.request_id = request.request_id;
          failed.status = usb::ControlStatus::storage_error;
          std::cerr << "orbvi-usb-service: " << configuration_error << '\n';
          send_response(failed);
          return;
        }
        active_request_id_ = request.request_id;
        active_request_ = request;
        desired_streaming_ = true;
        refresh_lease(request);
        usb::ControlResponse response;
        response.opcode = request.opcode;
        response.request_id = request.request_id;
        response.status = usb::ControlStatus::accepted;
        response.state = usb::ControlState::starting;
        response.restart_count = restart_count_;
        if (!send_response(response)) {
          desired_streaming_ = false;
          return;
        }
        start_child();
        return;
      }
      case usb::ControlOpcode::keepalive:
        if (desired_streaming_ && request.request_id == active_request_id_) {
          refresh_lease(active_request_);
        }
        return;
      case usb::ControlOpcode::stop: {
        const bool was_streaming = desired_streaming_ || child_pid_ > 0;
        desired_streaming_ = false;
        stop_child(SIGINT, std::chrono::seconds(10));
        usb::ControlResponse response;
        response.opcode = request.opcode;
        response.request_id = request.request_id;
        response.status = child_pid_ > 0 ? usb::ControlStatus::busy : was_streaming ? usb::ControlStatus::accepted
                                        : usb::ControlStatus::already_in_state;
        response.state = child_pid_ > 0 ? usb::ControlState::fault : usb::ControlState::idle;
        response.restart_count = restart_count_;
        send_response(response);
        active_request_id_ = 0;
        set_state(child_pid_ > 0 ? "fault" : "idle");
        return;
      }
      case usb::ControlOpcode::status:
        {
          usb::ControlResponse response;
          response.opcode = request.opcode;
          response.request_id = request.request_id;
          response.status = usb::ControlStatus::accepted;
          response.state = control_state_;
          response.producer_pid = child_pid_ > 0 ? static_cast<std::uint32_t>(child_pid_) : 0;
          response.restart_count = restart_count_;
          send_response(response);
        }
        return;
      case usb::ControlOpcode::get_parameters:
      case usb::ControlOpcode::set_parameter:
      case usb::ControlOpcode::save_parameters:
      case usb::ControlOpcode::get_time_status: {
        usb::ControlResponse response;
        response.opcode = request.opcode; response.request_id = request.request_id;
        response.state = control_state_;
        response.producer_pid = child_pid_ > 0 ? static_cast<std::uint32_t>(child_pid_) : 0;
        response.restart_count = restart_count_;
        response.status = usb::ControlStatus::accepted;
        std::vector<std::uint8_t> body;
        if (request.opcode == usb::ControlOpcode::get_time_status) {
          if (request.camera_mask || request.flags || request.maximum_skew_ns || request.lease_timeout_ms)
            response.status = usb::ControlStatus::invalid_request;
          else body = usb::encode_time_status(time_status_->status());
        } else {
          const auto result = parameters_->handle(request);
          response.status = result.status; body = result.body;
          if (!result.error.empty()) std::cerr << "orbvi-usb-service: " << result.error << '\n';
        }
        send_response(response, &body);
        return;
      }
    }
  }

  std::string next_log_path() {
    const auto now = std::chrono::system_clock::now();
    const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(
                             now.time_since_epoch())
                             .count();
    return (fs::path(options_.log_dir) /
            ("producer-" + std::to_string(seconds) + "-" +
             std::to_string(++attempt_) + ".log"))
        .string();
  }

  void start_child() {
    if (!desired_streaming_ || child_pid_ > 0 || socket_fd_ < 0) return;
    const std::string log_path = next_log_path();
    const int log_fd =
        ::open(log_path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0644);
    if (log_fd < 0) {
      std::cerr << error_text("open Producer log") << '\n';
      desired_streaming_ = false;
      set_state("fault");
      return;
    }
    int reply_fds[2];
    if (::socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC | SOCK_NONBLOCK, 0, reply_fds) != 0) {
      ::close(log_fd);
      std::cerr << error_text("socketpair control replies") << '\n';
      desired_streaming_ = false; set_state("fault"); return;
    }
    const pid_t child = ::fork();
    if (child < 0) {
      ::close(reply_fds[0]); ::close(reply_fds[1]);
      ::close(log_fd);
      std::cerr << error_text("fork Producer") << '\n';
      desired_streaming_ = false;
      set_state("fault");
      return;
    }
    if (child == 0) {
      ::close(reply_fds[0]);
      const int reply_flags = ::fcntl(reply_fds[1], F_GETFD, 0);
      if (reply_flags < 0 || ::fcntl(reply_fds[1], F_SETFD, reply_flags & ~FD_CLOEXEC) < 0) _exit(126);
      ::setpgid(0, 0);
      const int null_fd = ::open("/dev/null", O_RDONLY);
      if (null_fd >= 0) {
        ::dup2(null_fd, STDIN_FILENO);
        if (null_fd != STDIN_FILENO) ::close(null_fd);
      }
      ::dup2(log_fd, STDOUT_FILENO);
      ::dup2(log_fd, STDERR_FILENO);
      if (log_fd != STDOUT_FILENO && log_fd != STDERR_FILENO) ::close(log_fd);
      const int descriptor_flags = ::fcntl(socket_fd_, F_GETFD, 0);
      if (descriptor_flags < 0 ||
          ::fcntl(socket_fd_, F_SETFD, descriptor_flags & ~FD_CLOEXEC) < 0) {
        _exit(126);
      }
      const std::string socket_fd = std::to_string(socket_fd_);
      const std::string maximum_skew =
          std::to_string(active_request_.maximum_skew_ns);
      const std::string trigger_frequency =
          std::to_string(parameters_->snapshot().startup.trigger_hz);
      const std::string time_capture_uncertainty =
          std::to_string(options_.producer_time_capture_uncertainty_ns);
      std::vector<std::string> arguments{
          options_.producer_path,
          "--camera-mask", "0xf",
          "--external-trigger",
          "--software-trigger",
          "--trigger-frequency-hz", trigger_frequency,
          "--max-skew-ns", maximum_skew,
          "--groups", "0",
          "--imu-samples", "0",
          "--drain-timeout-ms", "30000",
          "--post-send-hold-ms", "0",
          "--probe-pixels", "262144",
          "--socket-fd", socket_fd,
          "--control-response-fd", std::to_string(reply_fds[1]),
          "--parameters-file", (fs::path(options_.state_dir) / "producer.parameters.bin").string(),
          "--socket-write-mode", "gather",
          "--socket-io-mode", options_.producer_socket_io_mode,
          "--thread-affinity-profile",
          options_.producer_thread_affinity_profile,
          "--image-transport", options_.producer_image_transport,
          "--raw8-uvc-socket", options_.producer_raw8_uvc_socket,
          "--time-authority", options_.producer_time_authority,
          "--time-pps-assert", options_.producer_time_pps_assert,
          "--time-refid", options_.producer_time_refid,
          "--time-capture-uncertainty-ns", time_capture_uncertainty,
          "--generation-file", options_.generation_file,
          "--image-queue-groups", "16",
          "--image-queue-bytes", "268435456",
          "--image-workers", "4",
          "--raw10-wire-format", "packed",
          "--imu-queue-samples", "8192"};
      if (!options_.producer_data_endpoint.empty()) {
        arguments.push_back("--data-endpoint");
        arguments.push_back(options_.producer_data_endpoint);
      }
      if (options_.producer_read_exposure) {
        arguments.push_back("--read-exposure");
      }
      std::vector<char*> argv;
      argv.reserve(arguments.size() + 1U);
      for (auto& argument : arguments) argv.push_back(argument.data());
      argv.push_back(nullptr);
      ::execv(options_.producer_path.c_str(), argv.data());
      _exit(127);
    }
    ::close(reply_fds[1]);
    if (reply_fd_ >= 0) ::close(reply_fd_);
    reply_fd_ = reply_fds[0];
    ::close(log_fd);
    ::setpgid(child, child);
    child_pid_ = child;
    restart_due_ = Clock::time_point::max();
    write_text(fs::path(options_.state_dir) / "producer.pid",
               std::to_string(static_cast<long long>(child)));
    write_text(fs::path(options_.state_dir) / "current.log", log_path);
    set_state("streaming");
    std::cerr << "orbvi-usb-service: Producer pid=" << child
              << " log=" << log_path << '\n';
  }

  void reap_child() {
    if (child_pid_ <= 0) return;
    int status = 0;
    const pid_t result = ::waitpid(child_pid_, &status, WNOHANG);
    if (result == 0) return;
    if (result < 0 && errno == EINTR) return;
    if (result < 0) {
      std::cerr << error_text("waitpid Producer") << '\n';
      return;
    }
    const pid_t exited = child_pid_;
    child_pid_ = -1;
    if (reply_fd_ >= 0) ::close(reply_fd_);
    reply_fd_ = -1;
    write_text(fs::path(options_.state_dir) / "producer.pid", "0");
    const int exit_code = WIFEXITED(status) ? WEXITSTATUS(status)
                                           : 128 + WTERMSIG(status);
    write_text(fs::path(options_.state_dir) / "last-exit.status",
               std::to_string(exit_code));
    std::cerr << "orbvi-usb-service: Producer pid=" << exited
              << " exited status=" << exit_code << '\n';
    if (desired_streaming_ && Clock::now() < lease_deadline_) {
      const auto now = Clock::now();
      restart_times_.erase(
          std::remove_if(restart_times_.begin(), restart_times_.end(),
                         [&](Clock::time_point value) {
                           return now - value > std::chrono::milliseconds(
                                                    options_.restart_window_ms);
                         }),
          restart_times_.end());
      if (restart_times_.size() >= options_.maximum_restarts) {
        std::cerr << "orbvi-usb-service: crash-loop limit reached; idle\n";
        desired_streaming_ = false;
        set_state("fault");
      } else {
        restart_times_.push_back(now);
        ++restart_count_;
        restart_due_ = now + std::chrono::milliseconds(options_.restart_delay_ms);
        set_state("restarting");
      }
    } else {
      set_state("idle");
    }
  }

  void stop_child(int signal_number, std::chrono::seconds grace) {
    if (child_pid_ <= 0) return;
    const pid_t target = child_pid_;
    ::kill(-target, signal_number);
    const auto deadline = Clock::now() + grace;
    while (child_pid_ > 0 && Clock::now() < deadline) {
      reap_child();
      if (child_pid_ <= 0) return;
      wait_interruptible(std::chrono::milliseconds(50));
    }
    if (child_pid_ > 0) {
      std::cerr << "orbvi-usb-service: Producer graceful stop timed out; SIGTERM\n";
      ::kill(-target, SIGTERM);
      const auto term_deadline = Clock::now() + std::chrono::seconds(5);
      while (child_pid_ > 0 && Clock::now() < term_deadline) {
        reap_child();
        if (child_pid_ <= 0) return;
        wait_interruptible(std::chrono::milliseconds(50));
      }
    }
    if (child_pid_ > 0) {
      std::cerr << "orbvi-usb-service: Producer did not exit; SIGKILL is disabled\n";
      set_state("fault");
    }
  }

  void enforce_lease() {
    if (!desired_streaming_ || Clock::now() < lease_deadline_) return;
    std::cerr << "orbvi-usb-service: host lease expired; stopping stream\n";
    desired_streaming_ = false;
    stop_child(SIGINT, std::chrono::seconds(10));
    active_request_id_ = 0;
    set_state(child_pid_ > 0 ? "fault" : "idle");
  }

  void maybe_restart_child() {
    if (desired_streaming_ && child_pid_ <= 0 && socket_fd_ >= 0 &&
        Clock::now() >= restart_due_ && Clock::now() < lease_deadline_) {
      start_child();
    }
  }

  static void wait_interruptible(std::chrono::milliseconds duration) {
    pollfd descriptor{-1, 0, 0};
    ::poll(&descriptor, 0, static_cast<int>(duration.count()));
  }

  Options options_;
  std::unique_ptr<board::DeviceControlManager> parameters_;
  std::unique_ptr<board::BoardTimeMetadataService> time_status_;
  usb::ControlState control_state_ = usb::ControlState::idle;
  std::array<std::uint8_t, 16> boot_id_{};
  usb::ControlRequestParser parser_;
  usb::ControlRequest active_request_{};
  std::uint64_t active_request_id_ = 0;
  std::uint64_t service_started_ns_ = 0;
  std::uint64_t service_generation_ = 0;
  int lock_fd_ = -1;
  int socket_fd_ = -1;
  int reply_fd_ = -1;
  pid_t child_pid_ = -1;
  bool desired_streaming_ = false;
  Clock::time_point lease_deadline_{};
  Clock::time_point restart_due_ = Clock::time_point::max();
  std::vector<Clock::time_point> restart_times_;
  std::uint32_t restart_count_ = 0;
  std::uint64_t attempt_ = 0;
};

}  // namespace

int main(int argc, char** argv) {
  try {
    const auto options = parse_options(argc, argv);
    if (options.help) {
      usage(std::cout, argv[0]);
      return 0;
    }
    return Service(options).run();
  } catch (const std::exception& exception) {
    std::cerr << "orbvi-usb-service: " << exception.what() << '\n';
    return 1;
  }
}
