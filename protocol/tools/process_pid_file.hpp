#pragma once

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <unistd.h>

namespace orbvi::timesync::detail {

inline bool safe_absolute_path(std::string_view path) noexcept {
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

// A supervisor can use this file to identify exactly the process it launched.
// O_EXCL prevents following or replacing an existing path. The observer removes
// the file on every normal or signal-controlled exit; a SIGKILL leaves evidence
// that the supervisor can validate against /proc/PID/exe before cleanup.
class ProcessPidFile {
 public:
  explicit ProcessPidFile(std::string path) : path_(std::move(path)) {
    if (path_.empty()) return;
    if (!safe_absolute_path(path_)) {
      throw std::runtime_error("--pid-file must be a safe absolute path");
    }
    const int descriptor =
        open(path_.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
    if (descriptor < 0) {
      throw std::runtime_error("cannot create PID file " + path_ + ": " +
                               std::strerror(errno));
    }
    const std::string contents = std::to_string(getpid()) + "\n";
    std::size_t offset = 0;
    while (offset < contents.size()) {
      const ssize_t count =
          write(descriptor, contents.data() + offset, contents.size() - offset);
      if (count > 0) {
        offset += static_cast<std::size_t>(count);
        continue;
      }
      if (count < 0 && errno == EINTR) continue;
      const int saved_errno = errno;
      close(descriptor);
      unlink(path_.c_str());
      throw std::runtime_error("cannot write PID file " + path_ + ": " +
                               std::strerror(saved_errno));
    }
    if (close(descriptor) != 0) {
      const int saved_errno = errno;
      unlink(path_.c_str());
      throw std::runtime_error("cannot close PID file " + path_ + ": " +
                               std::strerror(saved_errno));
    }
    created_ = true;
  }

  ProcessPidFile(const ProcessPidFile&) = delete;
  ProcessPidFile& operator=(const ProcessPidFile&) = delete;

  ~ProcessPidFile() {
    if (created_) unlink(path_.c_str());
  }

 private:
  std::string path_;
  bool created_ = false;
};

}  // namespace orbvi::timesync::detail
