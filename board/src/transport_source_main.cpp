#include "orbvi_usb/transport_benchmark.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <thread>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/un.h>
#include <unistd.h>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

volatile std::sig_atomic_t g_interrupted = 0;
void interrupt_handler(int) { g_interrupted = 1; }

struct Options {
  std::string socket_path = "/run/x5-usb-gadget/bulk.sock";
  std::size_t block_size = 1024U * 1024U;
  unsigned duration_seconds = 10;
  std::uint64_t maximum_blocks = 0;
  unsigned connect_timeout_ms = 5000;
  unsigned send_timeout_ms = 5000;
  unsigned stats_interval_ms = 1000;
  unsigned post_send_hold_ms = 0;
  unsigned expected_peer_pid = 0;
  double minimum_mbps = 0.0;
};

unsigned long parse_unsigned(const char* text, unsigned long minimum,
                             unsigned long maximum, const char* name) {
  if (!text || !*text || *text == '-' || *text == '+') {
    throw std::runtime_error(std::string("invalid ") + name);
  }
  char* end = nullptr;
  errno = 0;
  const unsigned long value = std::strtoul(text, &end, 0);
  if (errno || !end || *end || value < minimum || value > maximum) {
    throw std::runtime_error(std::string("invalid ") + name + ": " + text);
  }
  return value;
}

std::uint64_t parse_u64(const char* text, std::uint64_t minimum,
                        std::uint64_t maximum, const char* name) {
  if (!text || !*text || *text == '-' || *text == '+') {
    throw std::runtime_error(std::string("invalid ") + name);
  }
  char* end = nullptr;
  errno = 0;
  const unsigned long long value = std::strtoull(text, &end, 0);
  if (errno || !end || *end || value < minimum || value > maximum) {
    throw std::runtime_error(std::string("invalid ") + name + ": " + text);
  }
  return value;
}

double parse_double(const char* text, double minimum, double maximum,
                    const char* name) {
  if (!text || !*text) throw std::runtime_error(std::string("invalid ") + name);
  char* end = nullptr;
  errno = 0;
  const double value = std::strtod(text, &end);
  if (errno || !end || *end || !std::isfinite(value) || value < minimum ||
      value > maximum) {
    throw std::runtime_error(std::string("invalid ") + name + ": " + text);
  }
  return value;
}

void usage(const char* program) {
  std::cout
      << "Feed deterministic bytes to the existing x5-bulkd Unix socket.\n"
      << "Usage: " << program << " [options]\n"
      << "  --socket PATH             existing x5-bulkd socket\n"
      << "  --duration SEC            run interval, 1..3600 (default 10)\n"
      << "  --blocks N                also stop after N complete blocks\n"
      << "  --block-size BYTES        4096..16777216 (default 1048576)\n"
      << "  --connect-timeout-ms MS   100..60000 (default 5000)\n"
      << "  --send-timeout-ms MS      per-block total limit (default 5000)\n"
      << "  --stats-ms MS             progress interval (default 1000)\n"
      << "  --post-send-hold-ms MS    keep socket open after send, 0..10000\n"
      << "  --expected-peer-pid PID   require this x5-bulkd peer PID\n"
      << "  --minimum-mbps MBPS       fail below board socket rate\n"
      << "  --help                    show this text\n\n"
      << "Safety: this process is only a client of the existing Unix socket. It\n"
      << "does not open FunctionFS, change configfs/UDC, stop x5-bulkd, or touch\n"
      << "ADB/UVC. The socket is single-client: run only after proving no camera\n"
      << "Producer owns it, and start the host receive-only sink first. Runtime\n"
      << "is bounded by the interval, one send timeout and the final hold.\n";
}

Options parse_options(int argc, char** argv) {
  Options result;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--help" || argument == "-h") {
      usage(argv[0]);
      std::exit(0);
    }
    if (++index >= argc) throw std::runtime_error("missing value for " + argument);
    const char* value = argv[index];
    if (argument == "--socket") {
      if (!*value || std::strlen(value) >= sizeof(sockaddr_un::sun_path)) {
        throw std::runtime_error("invalid Unix socket path");
      }
      result.socket_path = value;
    } else if (argument == "--duration") {
      result.duration_seconds = static_cast<unsigned>(
          parse_unsigned(value, 1, 3600, "duration"));
    } else if (argument == "--blocks") {
      result.maximum_blocks =
          parse_u64(value, 1, 1000000000ULL, "block count");
    } else if (argument == "--block-size") {
      result.block_size = static_cast<std::size_t>(parse_unsigned(
          value, orbvi::usb::transport_benchmark::kMinimumBlockSize,
          orbvi::usb::transport_benchmark::kMaximumBlockSize, "block size"));
    } else if (argument == "--connect-timeout-ms") {
      result.connect_timeout_ms = static_cast<unsigned>(
          parse_unsigned(value, 100, 60000, "connect timeout"));
    } else if (argument == "--send-timeout-ms") {
      result.send_timeout_ms = static_cast<unsigned>(
          parse_unsigned(value, 100, 60000, "send timeout"));
    } else if (argument == "--stats-ms") {
      result.stats_interval_ms = static_cast<unsigned>(
          parse_unsigned(value, 100, 60000, "statistics interval"));
    } else if (argument == "--post-send-hold-ms") {
      result.post_send_hold_ms = static_cast<unsigned>(
          parse_unsigned(value, 0, 10000, "post-send hold"));
    } else if (argument == "--expected-peer-pid") {
      result.expected_peer_pid = static_cast<unsigned>(
          parse_unsigned(value, 1, std::numeric_limits<int>::max(),
                         "expected peer PID"));
    } else if (argument == "--minimum-mbps") {
      result.minimum_mbps =
          parse_double(value, 0.0, 10000.0, "minimum MB/s");
    } else {
      throw std::runtime_error("unknown option: " + argument);
    }
  }
  return result;
}

class UnixStream {
 public:
  struct PeerCredentials {
    pid_t pid = -1;
    uid_t uid = 0;
    gid_t gid = 0;
  };

  ~UnixStream() {
    if (fd_ >= 0) ::close(fd_);
  }

  bool connect_to(const std::string& path, unsigned timeout_ms,
                  std::string& error) {
    struct stat status {};
    if (::lstat(path.c_str(), &status) < 0) {
      error = std::string("lstat(") + path + "): " + std::strerror(errno);
      return false;
    }
    if (!S_ISSOCK(status.st_mode)) {
      error = std::string("refusing non-socket or symlink path: ") + path;
      return false;
    }
    fd_ = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (fd_ < 0) {
      error = std::string("socket(AF_UNIX): ") + std::strerror(errno);
      return false;
    }
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    std::memcpy(address.sun_path, path.c_str(), path.size() + 1U);
    int result = ::connect(fd_, reinterpret_cast<sockaddr*>(&address),
                           sizeof(address));
    if (result == 0) return true;
    if (errno != EINPROGRESS) {
      error = std::string("connect(") + path + "): " + std::strerror(errno);
      return false;
    }
    pollfd descriptor{fd_, POLLOUT, 0};
    do {
      result = ::poll(&descriptor, 1, static_cast<int>(timeout_ms));
    } while (result < 0 && errno == EINTR && !g_interrupted);
    if (result == 0) errno = ETIMEDOUT;
    if (result > 0) {
      int socket_error = 0;
      socklen_t length = sizeof(socket_error);
      if (::getsockopt(fd_, SOL_SOCKET, SO_ERROR, &socket_error, &length) < 0) {
        socket_error = errno;
      }
      if (socket_error == 0) return true;
      errno = socket_error;
    }
    error = std::string("connect(") + path + "): " + std::strerror(errno);
    return false;
  }

  bool peer_credentials(PeerCredentials& output, std::string& error) const {
    struct Credentials {
      pid_t pid;
      uid_t uid;
      gid_t gid;
    } credentials{};
    socklen_t length = sizeof(credentials);
    if (::getsockopt(fd_, SOL_SOCKET, SO_PEERCRED, &credentials, &length) < 0) {
      error = std::string("getsockopt(SO_PEERCRED): ") + std::strerror(errno);
      return false;
    }
    if (length != sizeof(credentials) || credentials.pid <= 0) {
      error = "getsockopt(SO_PEERCRED) returned invalid credentials";
      return false;
    }
    output.pid = credentials.pid;
    output.uid = credentials.uid;
    output.gid = credentials.gid;
    error.clear();
    return true;
  }

  bool write_all(const std::uint8_t* data, std::size_t size,
                 unsigned timeout_ms, std::size_t& bytes_sent,
                 std::string& error) {
    bytes_sent = 0;
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
    while (bytes_sent < size && !g_interrupted) {
      const ssize_t count = ::send(fd_, data + bytes_sent, size - bytes_sent,
                                   MSG_NOSIGNAL | MSG_DONTWAIT);
      if (count > 0) {
        bytes_sent += static_cast<std::size_t>(count);
        continue;
      }
      if (count < 0 && errno == EINTR) continue;
      if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        const auto now = Clock::now();
        if (now >= deadline) {
          errno = ETIMEDOUT;
          break;
        }
        auto remaining =
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now)
                .count();
        if (remaining <= 0) remaining = 1;
        const auto capped = std::min<decltype(remaining)>(
            remaining, std::numeric_limits<int>::max());
        pollfd descriptor{fd_, POLLOUT, 0};
        int ready = 0;
        do {
          ready = ::poll(&descriptor, 1, static_cast<int>(capped));
        } while (ready < 0 && errno == EINTR && !g_interrupted);
        if (ready > 0 && (descriptor.revents & POLLOUT) != 0) continue;
        if (ready == 0) errno = ETIMEDOUT;
        if (ready > 0) errno = EPIPE;
      }
      if (g_interrupted) break;
      error = std::string("send(bulk.sock): ") + std::strerror(errno);
      return false;
    }
    if (bytes_sent != size) {
      error = g_interrupted ? "interrupted during socket write"
                            : "incomplete socket write";
      return false;
    }
    error.clear();
    return true;
  }

 private:
  int fd_ = -1;
};

}  // namespace

int main(int argc, char** argv) {
  try {
    const Options options = parse_options(argc, argv);
    struct sigaction action {};
    action.sa_handler = interrupt_handler;
    sigemptyset(&action.sa_mask);
    sigaction(SIGINT, &action, nullptr);
    sigaction(SIGTERM, &action, nullptr);

    std::vector<std::uint8_t> block =
        orbvi::usb::transport_benchmark::make_block(options.block_size, 0);
    UnixStream stream;
    std::string error;
    if (!stream.connect_to(options.socket_path, options.connect_timeout_ms,
                           error)) {
      throw std::runtime_error(error);
    }
    UnixStream::PeerCredentials peer;
    if (!stream.peer_credentials(peer, error)) throw std::runtime_error(error);
    if (options.expected_peer_pid != 0 &&
        static_cast<unsigned>(peer.pid) != options.expected_peer_pid) {
      throw std::runtime_error(
          "bulk.sock peer PID does not match --expected-peer-pid");
    }
    std::cout << "transport_source=connected socket=" << options.socket_path
              << " peer_pid=" << peer.pid << " peer_uid=" << peer.uid
              << " peer_gid=" << peer.gid
              << " block_bytes=" << options.block_size
              << " duration_seconds=" << options.duration_seconds << '\n';

    const auto start = Clock::now();
    const auto deadline = start + std::chrono::seconds(options.duration_seconds);
    auto next_stats = start + std::chrono::milliseconds(options.stats_interval_ms);
    auto previous_time = start;
    std::uint64_t previous_bytes = 0;
    std::uint64_t bytes_sent = 0;
    std::uint64_t blocks_sent = 0;
    bool write_failed = false;

    while (!g_interrupted && Clock::now() < deadline &&
           (options.maximum_blocks == 0 ||
            blocks_sent < options.maximum_blocks)) {
      if (!orbvi::usb::transport_benchmark::set_block_sequence(
              block, blocks_sent, error)) {
        throw std::runtime_error(error);
      }
      std::size_t partial = 0;
      if (!stream.write_all(block.data(), block.size(), options.send_timeout_ms,
                            partial, error)) {
        bytes_sent += partial;
        write_failed = !g_interrupted;
        if (write_failed) std::cerr << "transport write failed: " << error << '\n';
        break;
      }
      bytes_sent += partial;
      ++blocks_sent;

      const auto now = Clock::now();
      if (now >= next_stats) {
        const double seconds =
            std::chrono::duration<double>(now - previous_time).count();
        const double rate = seconds > 0.0
                                ? static_cast<double>(bytes_sent - previous_bytes) /
                                      seconds / 1000000.0
                                : 0.0;
        std::cout << std::fixed << std::setprecision(3)
                  << "socket_rate_mbps=" << rate
                  << " total_wire_bytes=" << bytes_sent
                  << " complete_blocks=" << blocks_sent << '\n';
        previous_time = now;
        previous_bytes = bytes_sent;
        next_stats = now + std::chrono::milliseconds(options.stats_interval_ms);
      }
    }

    const auto send_finish = Clock::now();
    const bool send_clean =
        blocks_sent != 0 && !write_failed && !g_interrupted;
    const bool block_goal_met =
        options.maximum_blocks == 0 || blocks_sent == options.maximum_blocks;
    const auto hold_start = Clock::now();
    const auto hold_deadline =
        hold_start + std::chrono::milliseconds(options.post_send_hold_ms);
    while (send_clean && !g_interrupted && Clock::now() < hold_deadline) {
      auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
          hold_deadline - Clock::now());
      if (remaining < std::chrono::milliseconds(1)) {
        remaining = std::chrono::milliseconds(1);
      }
      std::this_thread::sleep_for(
          std::min(remaining, std::chrono::milliseconds(50)));
    }
    const auto finish = Clock::now();
    const double send_seconds =
        std::chrono::duration<double>(send_finish - start).count();
    const double hold_seconds =
        std::chrono::duration<double>(finish - hold_start).count();
    const double elapsed_seconds =
        std::chrono::duration<double>(finish - start).count();
    const double rate = send_seconds > 0.0
                            ? static_cast<double>(bytes_sent) / send_seconds /
                                  1000000.0
                            : 0.0;
    const bool threshold_pass = rate >= options.minimum_mbps;
    const bool complete = send_clean && block_goal_met && !g_interrupted;
    std::cout << std::fixed << std::setprecision(6)
              << "transport_source_summary peer_pid=" << peer.pid
              << " wire_bytes=" << bytes_sent
              << " complete_blocks=" << blocks_sent
              << " requested_blocks=" << options.maximum_blocks
              << " block_goal_met=" << (block_goal_met ? 1 : 0)
              << " send_seconds=" << send_seconds
              << " hold_seconds=" << hold_seconds
              << " elapsed_seconds=" << elapsed_seconds
              << " post_send_hold_ms=" << options.post_send_hold_ms
              << " socket_mbps=" << rate
              << " minimum_mbps=" << options.minimum_mbps
              << " interrupted=" << (g_interrupted ? 1 : 0)
              << " write_failed=" << (write_failed ? 1 : 0)
              << " result=" << (complete && threshold_pass ? "PASS" : "FAIL")
              << '\n';
    return complete && threshold_pass ? 0 : 1;
  } catch (const std::exception& exception) {
    std::cerr << "fatal: " << exception.what() << '\n';
    return 2;
  }
}
