#include "raw8_socket_source.hpp"

extern "C" {
#include "video-buffers.h"
#include "video-source.h"
}

#include "orbvi_usb/raw8_uvc.hpp"

#include <linux/videodev2.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <mutex>
#include <new>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

struct Raw8SocketSource {
  video_source source{};
  std::string path;
  unsigned queue_frames = 0;
  int listener = -1;
  int client = -1;
  std::thread reader;
  std::mutex mutex;
  std::condition_variable changed;
  std::deque<std::vector<std::uint8_t>> queue;
  bool stopping = false;
  bool streaming = false;
  std::uint64_t accepted = 0;
  std::uint64_t delivered = 0;
  std::uint64_t evicted = 0;
  std::uint64_t malformed = 0;
  std::uint64_t connections = 0;
};

Raw8SocketSource* self(video_source* source) noexcept {
  return reinterpret_cast<Raw8SocketSource*>(source);
}

bool read_exact(int fd, std::uint8_t* data, std::size_t size) noexcept {
  std::size_t offset = 0;
  while (offset < size) {
    const ssize_t count = ::read(fd, data + offset, size - offset);
    if (count > 0) {
      offset += static_cast<std::size_t>(count);
      continue;
    }
    if (count < 0 && errno == EINTR) continue;
    return false;
  }
  return true;
}

void close_fd(int& fd) noexcept {
  if (fd >= 0) {
    ::shutdown(fd, SHUT_RDWR);
    ::close(fd);
    fd = -1;
  }
}

bool create_listener(Raw8SocketSource& source) {
  if (source.path.empty() || source.path.size() >= sizeof(sockaddr_un::sun_path)) {
    std::fprintf(stderr, "raw8-uvc: invalid socket path\n");
    return false;
  }
  const int fd = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
  if (fd < 0) {
    std::fprintf(stderr, "raw8-uvc: socket failed: %s\n",
                 std::strerror(errno));
    return false;
  }
  ::unlink(source.path.c_str());
  sockaddr_un address{};
  address.sun_family = AF_UNIX;
  std::memcpy(address.sun_path, source.path.c_str(), source.path.size() + 1U);
  if (::bind(fd, reinterpret_cast<const sockaddr*>(&address),
             sizeof(address)) < 0 ||
      ::chmod(source.path.c_str(), 0660) < 0 || ::listen(fd, 1) < 0) {
    std::fprintf(stderr, "raw8-uvc: bind/listen failed: %s\n",
                 std::strerror(errno));
    ::close(fd);
    ::unlink(source.path.c_str());
    return false;
  }
  source.listener = fd;
  return true;
}

bool receive_one(Raw8SocketSource& source, int fd) {
  std::array<std::uint8_t, orbvi::usb::kRaw8UvcSocketHeaderBytes> bytes{};
  if (!read_exact(fd, bytes.data(), bytes.size())) return false;
  orbvi::usb::Raw8UvcSocketHeader header;
  std::string error;
  if (!orbvi::usb::decode_raw8_uvc_socket_header(
          bytes.data(), bytes.size(), header, error)) {
    std::fprintf(stderr, "raw8-uvc: %s\n", error.c_str());
    std::lock_guard<std::mutex> lock(source.mutex);
    ++source.malformed;
    return false;
  }
  std::vector<std::uint8_t> frame(header.payload_bytes);
  if (!read_exact(fd, frame.data(), frame.size())) return false;
  orbvi::usb::Raw8UvcMetadata metadata;
  if (!orbvi::usb::decode_raw8_uvc_metadata(
          frame.data() + orbvi::usb::kRaw8UvcImageBytes,
          orbvi::usb::kRaw8UvcRowBytes, metadata, error) ||
      metadata.group_sequence != header.group_sequence ||
      metadata.boot_id != header.boot_id) {
    if (error.empty()) error = "socket/payload identity mismatch";
    std::fprintf(stderr, "raw8-uvc: %s\n", error.c_str());
    std::lock_guard<std::mutex> lock(source.mutex);
    ++source.malformed;
    return false;
  }
  {
    std::lock_guard<std::mutex> lock(source.mutex);
    while (source.queue.size() >= source.queue_frames) {
      source.queue.pop_front();
      ++source.evicted;
    }
    source.queue.push_back(std::move(frame));
    ++source.accepted;
  }
  source.changed.notify_one();
  return true;
}

void reader_loop(Raw8SocketSource* source) noexcept {
  while (true) {
    {
      std::lock_guard<std::mutex> lock(source->mutex);
      if (source->stopping) return;
    }
    const int client = ::accept4(source->listener, nullptr, nullptr,
                                 SOCK_CLOEXEC);
    if (client < 0) {
      if (errno == EINTR) continue;
      std::lock_guard<std::mutex> lock(source->mutex);
      if (source->stopping) return;
      std::fprintf(stderr, "raw8-uvc: accept failed: %s\n",
                   std::strerror(errno));
      continue;
    }
    {
      std::lock_guard<std::mutex> lock(source->mutex);
      source->client = client;
      ++source->connections;
    }
    while (receive_one(*source, client)) {
    }
    {
      std::lock_guard<std::mutex> lock(source->mutex);
      if (source->client == client) source->client = -1;
    }
    ::close(client);
  }
}

void destroy(video_source* base) {
  auto* source = self(base);
  {
    std::lock_guard<std::mutex> lock(source->mutex);
    source->stopping = true;
    close_fd(source->client);
    close_fd(source->listener);
  }
  source->changed.notify_all();
  if (source->reader.joinable()) source->reader.join();
  ::unlink(source->path.c_str());
  std::fprintf(stderr,
               "raw8-uvc: accepted=%llu delivered=%llu evicted=%llu "
               "malformed=%llu connections=%llu\n",
               static_cast<unsigned long long>(source->accepted),
               static_cast<unsigned long long>(source->delivered),
               static_cast<unsigned long long>(source->evicted),
               static_cast<unsigned long long>(source->malformed),
               static_cast<unsigned long long>(source->connections));
  delete source;
}

int set_format(video_source*, v4l2_pix_format* format) {
  if (!format || format->pixelformat != V4L2_PIX_FMT_YUYV ||
      format->width != orbvi::usb::kRaw8UvcWidth ||
      format->height != orbvi::usb::kRaw8UvcHeight) {
    return -EINVAL;
  }
  format->bytesperline = orbvi::usb::kRaw8UvcRowBytes;
  format->sizeimage = orbvi::usb::kRaw8UvcFrameBytes;
  return 0;
}

int set_frame_rate(video_source*, unsigned fps) {
  return fps == 30 ? 0 : -EINVAL;
}

int free_buffers(video_source*) { return 0; }

int stream_on(video_source* base) {
  std::lock_guard<std::mutex> lock(self(base)->mutex);
  self(base)->streaming = true;
  return 0;
}

int stream_off(video_source* base) {
  std::lock_guard<std::mutex> lock(self(base)->mutex);
  self(base)->streaming = false;
  self(base)->queue.clear();
  return 0;
}

void fill_buffer(video_source* base, video_buffer* buffer) {
  auto* source = self(base);
  if (!buffer || !buffer->mem ||
      buffer->size < orbvi::usb::kRaw8UvcFrameBytes) {
    if (buffer) buffer->bytesused = 0;
    return;
  }
  std::vector<std::uint8_t> frame;
  {
    std::unique_lock<std::mutex> lock(source->mutex);
    source->changed.wait_for(lock, std::chrono::milliseconds(250), [source] {
      return source->stopping || !source->queue.empty();
    });
    if (source->stopping || source->queue.empty()) {
      buffer->bytesused = 0;
      return;
    }
    frame = std::move(source->queue.front());
    source->queue.pop_front();
    ++source->delivered;
  }
  std::memcpy(buffer->mem, frame.data(), frame.size());
  buffer->bytesused = static_cast<unsigned>(frame.size());
}

const video_source_ops kOperations = {
    destroy,
    set_format,
    set_frame_rate,
    nullptr,
    nullptr,
    nullptr,
    free_buffers,
    stream_on,
    stream_off,
    nullptr,
    fill_buffer,
};

}  // namespace

video_source* raw8_socket_video_source_create(const char* socket_path,
                                              unsigned queue_frames) {
  if (!socket_path || queue_frames == 0 || queue_frames > 32) return nullptr;
  auto* source = new (std::nothrow) Raw8SocketSource;
  if (!source) return nullptr;
  source->path = socket_path;
  source->queue_frames = queue_frames;
  source->source.ops = &kOperations;
  source->source.type = VIDEO_SOURCE_STATIC;
  if (!create_listener(*source)) {
    delete source;
    return nullptr;
  }
  try {
    source->reader = std::thread(reader_loop, source);
  } catch (...) {
    close_fd(source->listener);
    ::unlink(source->path.c_str());
    delete source;
    return nullptr;
  }
  return &source->source;
}
