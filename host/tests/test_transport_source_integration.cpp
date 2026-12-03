#include "orbvi_usb/transport_benchmark.hpp"

#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <poll.h>
#include <string>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace {

class Fixture {
 public:
  ~Fixture() {
    if (client_ >= 0) ::close(client_);
    if (listener_ >= 0) ::close(listener_);
    if (!socket_path_.empty()) ::unlink(socket_path_.c_str());
    if (!directory_.empty()) ::rmdir(directory_.c_str());
    if (child_ > 0) {
      ::kill(child_, SIGTERM);
      int status = 0;
      while (::waitpid(child_, &status, 0) < 0 && errno == EINTR) {
      }
    }
  }

  bool start_listener(std::string& error) {
    char path_template[] = "/tmp/orbvi-transport-test.XXXXXX";
    const char* created = ::mkdtemp(path_template);
    if (!created) {
      error = std::string("mkdtemp: ") + std::strerror(errno);
      return false;
    }
    directory_ = created;
    socket_path_ = directory_ + "/bulk.sock";
    if (socket_path_.size() >= sizeof(sockaddr_un::sun_path)) {
      error = "temporary Unix socket path is too long";
      return false;
    }
    listener_ = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (listener_ < 0) {
      error = std::string("socket: ") + std::strerror(errno);
      return false;
    }
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    std::memcpy(address.sun_path, socket_path_.c_str(),
                socket_path_.size() + 1U);
    if (::bind(listener_, reinterpret_cast<sockaddr*>(&address),
               sizeof(address)) < 0 ||
        ::listen(listener_, 1) < 0) {
      error = std::string("bind/listen: ") + std::strerror(errno);
      return false;
    }
    return true;
  }

  bool start_source(const char* executable, bool correct_peer,
                    std::string& error, std::uint64_t blocks = 8,
                    unsigned duration_seconds = 5,
                    unsigned post_send_hold_ms = 100) {
    const pid_t parent_pid = ::getpid();
    const pid_t expected_pid =
        correct_peer ? parent_pid : (parent_pid == 1 ? 2 : 1);
    const std::string peer_pid = std::to_string(expected_pid);
    const std::string block_count = std::to_string(blocks);
    const std::string duration = std::to_string(duration_seconds);
    const std::string hold = std::to_string(post_send_hold_ms);
    child_ = ::fork();
    if (child_ < 0) {
      error = std::string("fork: ") + std::strerror(errno);
      return false;
    }
    if (child_ == 0) {
      ::execl(executable, executable, "--socket", socket_path_.c_str(),
              "--blocks", block_count.c_str(), "--duration", duration.c_str(),
              "--block-size", "4096", "--connect-timeout-ms", "1000",
              "--send-timeout-ms", "5000", "--post-send-hold-ms",
              hold.c_str(),
              "--expected-peer-pid", peer_pid.c_str(),
              static_cast<char*>(nullptr));
      ::_exit(127);
    }
    return true;
  }

  bool accept_source(std::string& error) {
    pollfd descriptor{listener_, POLLIN, 0};
    int result = 0;
    do {
      result = ::poll(&descriptor, 1, 5000);
    } while (result < 0 && errno == EINTR);
    if (result <= 0 || (descriptor.revents & POLLIN) == 0) {
      error = result == 0 ? "timed out waiting for source connection"
                          : std::string("poll: ") + std::strerror(errno);
      return false;
    }
    client_ = ::accept4(listener_, nullptr, nullptr, SOCK_CLOEXEC);
    if (client_ < 0) {
      error = std::string("accept4: ") + std::strerror(errno);
      return false;
    }
    accepted_at_ = std::chrono::steady_clock::now();
    timeval receive_timeout{5, 0};
    if (::setsockopt(client_, SOL_SOCKET, SO_RCVTIMEO, &receive_timeout,
                     sizeof(receive_timeout)) < 0) {
      error = std::string("setsockopt(SO_RCVTIMEO): ") +
              std::strerror(errno);
      return false;
    }
    return true;
  }

  bool receive_and_verify(std::string& error) {
    constexpr std::size_t block_size = 4096;
    orbvi::usb::transport_benchmark::StreamVerifier verifier(block_size);
    std::vector<std::uint8_t> buffer(997);
    for (;;) {
      const ssize_t count = ::recv(client_, buffer.data(), buffer.size(), 0);
      if (count > 0) {
        verifier.feed(buffer.data(), static_cast<std::size_t>(count));
        continue;
      }
      if (count == 0) break;
      if (errno == EINTR) continue;
      error = std::string("recv: ") + std::strerror(errno);
      return false;
    }

    int status = 0;
    pid_t waited = -1;
    do {
      waited = ::waitpid(child_, &status, 0);
    } while (waited < 0 && errno == EINTR);
    if (waited != child_) {
      error = std::string("waitpid: ") + std::strerror(errno);
      return false;
    }
    child_ = -1;
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
      error = "transport source process did not exit successfully";
      return false;
    }

    const auto metrics = verifier.metrics();
    const std::uint64_t expected_bytes = 8U * block_size;
    if (metrics.input_bytes != expected_bytes || metrics.valid_blocks != 8U ||
        metrics.valid_wire_bytes != expected_bytes ||
        metrics.valid_payload_bytes !=
            8U * (block_size -
                  orbvi::usb::transport_benchmark::kHeaderSize) ||
        metrics.discarded_prefix_bytes != 0 || metrics.header_errors != 0 ||
        metrics.payload_errors != 0 || metrics.sequence_gaps != 0 ||
        metrics.sequence_reorders != 0 || metrics.buffered_bytes != 0) {
      error = "transport source stream did not validate";
      return false;
    }
    const double connected_seconds = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - accepted_at_).count();
    if (connected_seconds < 0.05) {
      error = "post-send socket hold was not observed";
      return false;
    }
    return true;
  }

  bool verify_peer_rejection(std::string& error) {
    std::uint8_t byte = 0;
    ssize_t count = -1;
    do {
      count = ::recv(client_, &byte, sizeof(byte), 0);
    } while (count < 0 && errno == EINTR);
    if (count != 0) {
      error = count > 0 ? "peer mismatch source sent data before rejection"
                        : std::string("recv: ") + std::strerror(errno);
      return false;
    }
    int status = 0;
    pid_t waited = -1;
    do {
      waited = ::waitpid(child_, &status, 0);
    } while (waited < 0 && errno == EINTR);
    if (waited != child_) {
      error = std::string("waitpid: ") + std::strerror(errno);
      return false;
    }
    child_ = -1;
    if (!WIFEXITED(status) || WEXITSTATUS(status) == 0) {
      error = "peer mismatch source was not rejected";
      return false;
    }
    return true;
  }

  bool verify_unmet_block_goal_fails(std::string& error) {
    // Let the sender fill the bounded Unix socket buffer. Once the one-second
    // duration has elapsed, drain it so the in-progress block completes
    // cleanly. The source must still fail because its exact block goal was not
    // reached; a clean EOF alone is not success in --blocks mode.
    std::this_thread::sleep_for(std::chrono::milliseconds(1100));
    constexpr std::size_t block_size = 4096;
    orbvi::usb::transport_benchmark::StreamVerifier verifier(block_size);
    std::vector<std::uint8_t> buffer(997);
    for (;;) {
      const ssize_t count = ::recv(client_, buffer.data(), buffer.size(), 0);
      if (count > 0) {
        verifier.feed(buffer.data(), static_cast<std::size_t>(count));
        continue;
      }
      if (count == 0) break;
      if (errno == EINTR) continue;
      error = std::string("recv: ") + std::strerror(errno);
      return false;
    }

    int status = 0;
    pid_t waited = -1;
    do {
      waited = ::waitpid(child_, &status, 0);
    } while (waited < 0 && errno == EINTR);
    if (waited != child_) {
      error = std::string("waitpid: ") + std::strerror(errno);
      return false;
    }
    child_ = -1;
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 1) {
      error = "source did not fail an unmet exact block goal";
      return false;
    }

    const auto metrics = verifier.metrics();
    if (metrics.valid_blocks == 0 ||
        metrics.valid_blocks >= 1000000000ULL ||
        metrics.discarded_prefix_bytes != 0 || metrics.header_errors != 0 ||
        metrics.payload_errors != 0 || metrics.sequence_gaps != 0 ||
        metrics.sequence_reorders != 0 || metrics.buffered_bytes != 0) {
      error = "unmet-goal stream was not a clean sequence of whole blocks";
      return false;
    }
    return true;
  }

 private:
  std::string directory_;
  std::string socket_path_;
  int listener_ = -1;
  int client_ = -1;
  pid_t child_ = -1;
  std::chrono::steady_clock::time_point accepted_at_{};
};

}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "usage: test_transport_source_integration SOURCE_EXECUTABLE\n";
    return 2;
  }
  std::string error;
  {
    Fixture fixture;
    if (!fixture.start_listener(error) ||
        !fixture.start_source(argv[1], true, error) ||
        !fixture.accept_source(error) ||
        !fixture.receive_and_verify(error)) {
      std::cerr << "transport source integration failed: " << error << '\n';
      return 1;
    }
  }
  {
    Fixture fixture;
    if (!fixture.start_listener(error) ||
        !fixture.start_source(argv[1], false, error) ||
        !fixture.accept_source(error) ||
        !fixture.verify_peer_rejection(error)) {
      std::cerr << "transport source peer-guard test failed: " << error << '\n';
      return 1;
    }
  }
  {
    Fixture fixture;
    if (!fixture.start_listener(error) ||
        !fixture.start_source(argv[1], true, error, 1000000000ULL, 1, 0) ||
        !fixture.accept_source(error) ||
        !fixture.verify_unmet_block_goal_fails(error)) {
      std::cerr << "transport source exact-goal test failed: " << error << '\n';
      return 1;
    }
  }
  return 0;
}
