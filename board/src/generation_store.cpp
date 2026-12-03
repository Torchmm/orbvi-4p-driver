#include "orbvi_usb/board/generation_store.hpp"

#include <cerrno>
#include <charconv>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <limits>
#include <stdexcept>
#include <string>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

namespace orbvi::usb::board {
namespace {

class FileDescriptor {
 public:
  explicit FileDescriptor(int value) : value_(value) {}
  ~FileDescriptor() {
    if (value_ >= 0) ::close(value_);
  }
  FileDescriptor(const FileDescriptor&) = delete;
  FileDescriptor& operator=(const FileDescriptor&) = delete;
  int get() const noexcept { return value_; }

 private:
  int value_ = -1;
};

void lock_exclusive(int fd, const std::string& path) {
  while (::flock(fd, LOCK_EX) != 0) {
    if (errno == EINTR) continue;
    throw std::runtime_error("flock(" + path + "): " +
                             std::strerror(errno));
  }
}

void pwrite_all(int fd, const char* data, std::size_t size,
                const std::string& path) {
  std::size_t offset = 0;
  while (offset < size) {
    const ssize_t count = ::pwrite(fd, data + offset, size - offset,
                                   static_cast<off_t>(offset));
    if (count > 0) {
      offset += static_cast<std::size_t>(count);
      continue;
    }
    if (count < 0 && errno == EINTR) continue;
    throw std::runtime_error("pwrite(" + path + "): " +
                             std::strerror(count < 0 ? errno : EIO));
  }
}

int open_counter(const std::string& path, bool& created) {
  created = false;
  int fd;
  do {
    fd = ::open(path.c_str(),
                O_RDWR | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0644);
  } while (fd < 0 && errno == EINTR);
  if (fd >= 0) {
    created = true;
    return fd;
  }
  if (errno != EEXIST) return -1;
  do {
    fd = ::open(path.c_str(), O_RDWR | O_CLOEXEC | O_NOFOLLOW);
  } while (fd < 0 && errno == EINTR);
  return fd;
}

}  // namespace

std::uint64_t allocate_boot_generation(const std::string& path) {
  if (path.empty()) throw std::invalid_argument("empty generation file path");
  bool created = false;
  const int opened = open_counter(path, created);
  if (opened < 0) {
    throw std::runtime_error("open(" + path + "): " + std::strerror(errno));
  }
  FileDescriptor file(opened);
  struct stat status {};
  if (::fstat(file.get(), &status) != 0) {
    throw std::runtime_error("fstat(" + path + "): " +
                             std::strerror(errno));
  }
  if (!S_ISREG(status.st_mode)) {
    throw std::runtime_error("generation path is not a regular file: " + path);
  }
  lock_exclusive(file.get(), path);

  char stored[64]{};
  ssize_t count;
  do {
    count = ::pread(file.get(), stored, sizeof(stored), 0);
  } while (count < 0 && errno == EINTR);
  if (count < 0) {
    throw std::runtime_error("read(" + path + "): " + std::strerror(errno));
  }
  if (count == static_cast<ssize_t>(sizeof(stored))) {
    throw std::runtime_error("generation file is oversized: " + path);
  }

  std::uint64_t current = 0;
  if (count == 0 && !created) {
    throw std::runtime_error(
        "pre-existing generation file is empty; refusing possible reuse: " +
        path);
  }
  if (count != 0) {
    const char* first = stored;
    const char* last = stored + count;
    while (last > first &&
           (last[-1] == '\n' || last[-1] == '\r' || last[-1] == ' ' ||
            last[-1] == '\t')) {
      --last;
    }
    const auto parsed = std::from_chars(first, last, current, 10);
    if (parsed.ec != std::errc{} || parsed.ptr != last) {
      throw std::runtime_error("invalid generation file: " + path);
    }
  }
  if (current == std::numeric_limits<std::uint64_t>::max()) {
    throw std::overflow_error("producer generation exhausted");
  }
  const std::uint64_t next = current + 1U;
  const std::string encoded = std::to_string(next) + "\n";
  // Decimal generations never shrink. Write the complete successor before
  // trimming, so a crash cannot expose the deliberately empty window caused
  // by truncate-then-write.
  pwrite_all(file.get(), encoded.data(), encoded.size(), path);
  if (::ftruncate(file.get(), static_cast<off_t>(encoded.size())) != 0) {
    throw std::runtime_error("ftruncate(" + path + "): " +
                             std::strerror(errno));
  }
  if (::fsync(file.get()) != 0) {
    throw std::runtime_error("fsync(" + path + "): " +
                             std::strerror(errno));
  }
  return next;
}

}  // namespace orbvi::usb::board
