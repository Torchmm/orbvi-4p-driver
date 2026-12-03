#include "orbvi_usb/board/async_publisher.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <stdexcept>
#include <string>
#include <sys/socket.h>
#include <sys/un.h>
#include <thread>
#include <unistd.h>
#include <utility>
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

class Listener {
 public:
  Listener() {
    char path_template[] = "/tmp/orbvi-gather-test.XXXXXX";
    const char* created = ::mkdtemp(path_template);
    if (!created) {
      throw std::runtime_error(std::string("mkdtemp: ") +
                               std::strerror(errno));
    }
    directory_ = created;
    path_ = directory_ + "/bulk.sock";
    if (path_.size() >= sizeof(sockaddr_un::sun_path)) {
      throw std::runtime_error("temporary Unix socket path is too long");
    }
    fd_ = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd_ < 0) {
      throw std::runtime_error(std::string("socket: ") +
                               std::strerror(errno));
    }
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    std::memcpy(address.sun_path, path_.c_str(), path_.size() + 1U);
    if (::bind(fd_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) <
            0 ||
        ::listen(fd_, 1) < 0) {
      throw std::runtime_error(std::string("bind/listen: ") +
                               std::strerror(errno));
    }
  }

  ~Listener() {
    if (fd_ >= 0) ::close(fd_);
    if (!path_.empty()) ::unlink(path_.c_str());
    if (!directory_.empty()) ::rmdir(directory_.c_str());
  }

  Listener(const Listener&) = delete;
  Listener& operator=(const Listener&) = delete;

  int accept_one() const {
    int result = -1;
    do {
      result = ::accept(fd_, nullptr, nullptr);
    } while (result < 0 && errno == EINTR);
    return result;
  }

  const std::string& path() const noexcept { return path_; }

 private:
  int fd_ = -1;
  std::string directory_;
  std::string path_;
};

void test_large_gather_is_exact_and_exercises_iov_limit(
    board::SocketIoMode io_mode) {
  Listener listener;
  const long configured_iov_max = ::sysconf(_SC_IOV_MAX);
  CHECK(configured_iov_max > 0);
  CHECK(configured_iov_max < 8192);
  const std::size_t slice_count =
      static_cast<std::size_t>(configured_iov_max) + 17U;

  std::vector<std::vector<std::uint8_t>> storage(slice_count);
  std::vector<board::ByteSlice> slices;
  std::vector<std::uint8_t> expected;
  slices.reserve(slice_count);
  expected.reserve(slice_count * 4096U);
  for (std::size_t index = 0; index < slice_count; ++index) {
    auto& bytes = storage[index];
    bytes.resize(4096);
    for (std::size_t offset = 0; offset < bytes.size(); ++offset) {
      bytes[offset] = static_cast<std::uint8_t>(
          (index * 29U + offset * 17U + 3U) & 0xffU);
    }
    expected.insert(expected.end(), bytes.begin(), bytes.end());
    slices.push_back(board::ByteSlice{bytes.data(), bytes.size()});
  }
  const std::array<std::uint8_t, 1> tail_first{{0xde}};
  const std::array<std::uint8_t, 3> tail_second{{0xad, 0xbe, 0xef}};
  const std::array<board::ByteSlice, 5> tail_slices{{
      board::ByteSlice{nullptr, 0},
      board::ByteSlice{tail_first.data(), tail_first.size()},
      board::ByteSlice{nullptr, 0},
      board::ByteSlice{tail_second.data(), tail_second.size()},
      board::ByteSlice{nullptr, 0},
  }};
  expected.insert(expected.end(), tail_first.begin(), tail_first.end());
  expected.insert(expected.end(), tail_second.begin(), tail_second.end());

  std::vector<std::uint8_t> received;
  std::string server_error;
  std::thread server([&] {
    const int client = listener.accept_one();
    if (client < 0) {
      server_error = std::string("accept: ") + std::strerror(errno);
      return;
    }
    const int receive_buffer = 8192;
    if (::setsockopt(client, SOL_SOCKET, SO_RCVBUF, &receive_buffer,
                     sizeof(receive_buffer)) < 0) {
      server_error = std::string("setsockopt: ") + std::strerror(errno);
      ::close(client);
      return;
    }
    // Delay and then drain in deliberately small reads: the nonblocking mode
    // exercises EAGAIN/poll while blocking mode waits inside sendmsg.
    std::this_thread::sleep_for(100ms);
    std::vector<std::uint8_t> buffer(997);
    received.reserve(expected.size());
    while (received.size() < expected.size()) {
      const ssize_t count = ::recv(client, buffer.data(), buffer.size(), 0);
      if (count > 0) {
        received.insert(received.end(), buffer.begin(),
                        buffer.begin() + count);
        continue;
      }
      if (count < 0 && errno == EINTR) continue;
      server_error = count == 0
                         ? "unexpected EOF"
                         : std::string("recv: ") + std::strerror(errno);
      break;
    }
    ::close(client);
  });

  auto stream = board::make_unix_byte_stream(5s, io_mode);
  std::string error;
  CHECK(stream->connect(listener.path(), error));
  std::size_t completed = 99;
  CHECK(stream->write_many(nullptr, 0, completed, error));
  CHECK(completed == 0);
  CHECK(stream->write_many(slices.data(), slices.size(), completed, error));
  CHECK(completed == slices.size());
  CHECK(stream->write_many(tail_slices.data(), tail_slices.size(), completed,
                           error));
  CHECK(completed == tail_slices.size());
  const auto metrics = stream->take_write_metrics();
  CHECK(metrics.bytes == expected.size());
  CHECK(metrics.send_syscalls > 2);
  if (io_mode == board::SocketIoMode::nonblocking) {
    CHECK(metrics.partial_writes > 0);
    CHECK(metrics.eagain_events > 0);
    CHECK(metrics.poll_waits > 0);
  } else {
    // A healthy blocking send waits in the kernel and never takes the
    // established userspace poll path. Short sends are still accepted and
    // covered deterministically by the stalled-peer deadline test below.
    CHECK(metrics.poll_waits == 0);
  }
  const auto cleared = stream->take_write_metrics();
  CHECK(cleared.send_syscalls == 0);
  CHECK(cleared.bytes == 0);
  stream->close();
  server.join();
  CHECK(server_error.empty());
  CHECK(received == expected);
}

void test_one_deadline_reports_partial_slice_without_false_completion(
    board::SocketIoMode io_mode) {
  Listener listener;
  std::string server_error;
  std::thread server([&] {
    const int client = listener.accept_one();
    if (client < 0) {
      server_error = std::string("accept: ") + std::strerror(errno);
      return;
    }
    const int receive_buffer = 8192;
    if (::setsockopt(client, SOL_SOCKET, SO_RCVBUF, &receive_buffer,
                     sizeof(receive_buffer)) < 0) {
      server_error = std::string("setsockopt: ") + std::strerror(errno);
      ::close(client);
      return;
    }
    std::this_thread::sleep_for(250ms);
    ::close(client);
  });

  std::vector<std::uint8_t> prefix(4096U, 0x3cU);
  std::vector<std::uint8_t> bytes(4U * 1024U * 1024U, 0xa5U);
  const std::array<board::ByteSlice, 2> slices{{
      board::ByteSlice{prefix.data(), prefix.size()},
      board::ByteSlice{bytes.data(), bytes.size()},
  }};
  auto stream = board::make_unix_byte_stream(50ms, io_mode);
  std::string error;
  CHECK(stream->connect(listener.path(), error));
  const auto started = std::chrono::steady_clock::now();
  std::size_t completed = 99;
  CHECK(!stream->write_many(slices.data(), slices.size(), completed, error));
  const auto elapsed = std::chrono::steady_clock::now() - started;
  CHECK(completed == 1);
  CHECK(elapsed >= 40ms);
  CHECK(elapsed < 500ms);
  CHECK(error.find("timed out") != std::string::npos);
  const auto metrics = stream->take_write_metrics();
  CHECK(metrics.bytes > prefix.size());
  CHECK(metrics.bytes < prefix.size() + bytes.size());
  CHECK(metrics.send_syscalls >= 1);
  CHECK(metrics.partial_writes > 0);
  if (io_mode == board::SocketIoMode::nonblocking) {
    CHECK(metrics.eagain_events > 0);
    CHECK(metrics.poll_waits > 0);
  } else {
    CHECK(metrics.poll_waits == 0);
  }
  stream->close();
  server.join();
  CHECK(server_error.empty());
}

void test_peer_close_is_reported_without_sigpipe(board::SocketIoMode io_mode) {
  Listener listener;
  std::string server_error;
  std::thread server([&] {
    const int client = listener.accept_one();
    if (client < 0) {
      server_error = std::string("accept: ") + std::strerror(errno);
      return;
    }
    ::close(client);
  });

  auto stream = board::make_unix_byte_stream(100ms, io_mode);
  std::string error;
  CHECK(stream->connect(listener.path(), error));
  server.join();
  CHECK(server_error.empty());
  std::vector<std::uint8_t> bytes(1024U * 1024U, 0x5aU);
  const std::array<board::ByteSlice, 1> slices{{
      board::ByteSlice{bytes.data(), bytes.size()},
  }};
  std::size_t completed = 99;
  const auto started = std::chrono::steady_clock::now();
  CHECK(!stream->write_many(slices.data(), slices.size(), completed, error));
  CHECK(completed == 0);
  CHECK(std::chrono::steady_clock::now() - started < 500ms);
  CHECK(!error.empty());
}

void test_connection_failure_is_bounded(board::SocketIoMode io_mode) {
  Listener listener;
  auto stream = board::make_unix_byte_stream(100ms, io_mode);
  std::string error;
  const auto started = std::chrono::steady_clock::now();
  CHECK(!stream->connect(listener.path() + ".missing", error));
  CHECK(std::chrono::steady_clock::now() - started < 500ms);
  CHECK(error.find("connect(") != std::string::npos);
}

void test_inherited_stream_duplicates_one_connection(
    board::SocketIoMode io_mode) {
  int sockets[2]{-1, -1};
  CHECK(::socketpair(AF_UNIX, SOCK_STREAM, 0, sockets) == 0);
  const std::array<std::uint8_t, 5> first{{1, 2, 3, 4, 5}};
  const std::array<std::uint8_t, 3> second{{6, 7, 8}};
  std::string error;

  {
    auto stream = board::make_inherited_unix_byte_stream(
        sockets[0], 100ms, io_mode);
    CHECK(stream->connect("ignored-for-inherited-fd", error));
    CHECK(stream->write_all(first.data(), first.size(), error));
  }
  {
    auto stream = board::make_inherited_unix_byte_stream(
        sockets[0], 100ms, io_mode);
    CHECK(stream->connect("ignored-for-inherited-fd", error));
    CHECK(stream->write_all(second.data(), second.size(), error));
  }

  std::array<std::uint8_t, 8> received{};
  std::size_t offset = 0;
  while (offset < received.size()) {
    const ssize_t count =
        ::recv(sockets[1], received.data() + offset, received.size() - offset,
               0);
    CHECK(count > 0);
    offset += static_cast<std::size_t>(count);
  }
  CHECK(std::equal(first.begin(), first.end(), received.begin()));
  CHECK(std::equal(second.begin(), second.end(),
                   received.begin() + static_cast<std::ptrdiff_t>(first.size())));
  ::close(sockets[0]);
  ::close(sockets[1]);
}

void test_functionfs_stream_chunks_exact_bytes() {
  char path[] = "/tmp/orbvi-functionfs-stream.XXXXXX";
  const int created = ::mkstemp(path);
  CHECK(created >= 0);
  ::close(created);

  std::vector<std::uint8_t> expected(2U * 1024U * 1024U + 37U);
  for (std::size_t index = 0; index < expected.size(); ++index) {
    expected[index] = static_cast<std::uint8_t>((index * 41U + 7U) & 0xffU);
  }
  auto stream = board::make_functionfs_in_stream(path);
  std::string error;
  CHECK(stream->connect("ignored-control-socket", error));
  CHECK(stream->write_all(expected.data(), expected.size(), error));
  const auto metrics = stream->take_write_metrics();
  CHECK(metrics.bytes == expected.size());
  CHECK(metrics.send_syscalls == 3);
  CHECK(metrics.partial_writes == 0);
  stream->close();

  const int input = ::open(path, O_RDONLY | O_CLOEXEC);
  CHECK(input >= 0);
  std::vector<std::uint8_t> actual(expected.size());
  std::size_t offset = 0;
  while (offset < actual.size()) {
    const ssize_t count =
        ::read(input, actual.data() + offset, actual.size() - offset);
    CHECK(count > 0);
    offset += static_cast<std::size_t>(count);
  }
  ::close(input);
  ::unlink(path);
  CHECK(actual == expected);
}

void test_functionfs_stream_rejects_invalid_path() {
  bool empty_rejected = false;
  try {
    static_cast<void>(board::make_functionfs_in_stream(""));
  } catch (const std::invalid_argument&) {
    empty_rejected = true;
  }
  CHECK(empty_rejected);

  auto stream = board::make_functionfs_in_stream(
      "/tmp/orbvi-functionfs-stream-does-not-exist");
  std::string error;
  CHECK(!stream->connect("ignored-control-socket", error));
  CHECK(error.find("open(") != std::string::npos);
}

}  // namespace

int main() {
  for (const auto mode : {board::SocketIoMode::nonblocking,
                          board::SocketIoMode::blocking}) {
    test_large_gather_is_exact_and_exercises_iov_limit(mode);
    test_one_deadline_reports_partial_slice_without_false_completion(mode);
    test_peer_close_is_reported_without_sigpipe(mode);
    test_connection_failure_is_bounded(mode);
    test_inherited_stream_duplicates_one_connection(mode);
  }
  test_functionfs_stream_chunks_exact_bytes();
  test_functionfs_stream_rejects_invalid_path();
  return 0;
}
