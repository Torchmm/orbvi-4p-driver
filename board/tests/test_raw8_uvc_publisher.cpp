#include "orbvi_usb/board/raw8_uvc_publisher.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace board = orbvi::usb::board;
namespace usb = orbvi::usb;

namespace {

void check(bool value, const char* expression, int line) {
  if (!value) {
    throw std::runtime_error("check failed at line " +
                             std::to_string(line) + ": " + expression);
  }
}
#define CHECK(expression) check(static_cast<bool>(expression), #expression, __LINE__)

struct Capture {
  std::mutex mutex;
  std::vector<std::uint8_t> bytes;
};

class CaptureStream final : public board::ByteStream {
 public:
  explicit CaptureStream(std::shared_ptr<Capture> capture)
      : capture_(std::move(capture)) {}
  bool connect(const std::string&, std::string& error) override {
    error.clear();
    return true;
  }
  bool write_all(const std::uint8_t* data, std::size_t size,
                 std::string& error) override {
    std::lock_guard<std::mutex> lock(capture_->mutex);
    capture_->bytes.insert(capture_->bytes.end(), data, data + size);
    error.clear();
    return true;
  }
  bool write_many(const board::ByteSlice* slices, std::size_t count,
                  std::size_t& completed, std::string& error) override {
    completed = 0;
    for (; completed < count; ++completed) {
      if (!write_all(slices[completed].data, slices[completed].size, error)) {
        return false;
      }
    }
    return true;
  }
  void close() noexcept override {}

 private:
  std::shared_ptr<Capture> capture_;
};

void store_le16(std::uint8_t* data, std::uint16_t value) {
  data[0] = static_cast<std::uint8_t>(value);
  data[1] = static_cast<std::uint8_t>(value >> 8U);
}

board::RawFrameGroup group() {
  board::RawFrameGroup result;
  result.group_id = 77;
  result.camera_mask = 0x0f;
  for (unsigned camera = 0; camera < 4; ++camera) {
    auto& frame = result.frames[camera];
    frame.camera_id = camera;
    frame.frame_id = 100 + camera;
    frame.width = usb::kRaw8NativeWidth;
    frame.height = usb::kRaw8NativeHeight;
    frame.stride = frame.width * 2U;
    frame.pixel_format = board::RawPixelFormat::raw10_le16_lsb;
    frame.color_filter = board::RawColorFilter::rggb;
    frame.sensor_timestamp_ns = 1000000 + camera;
    frame.system_timestamp_ns = 2000000 + camera;
    frame.pixels.assign(static_cast<std::size_t>(frame.stride) * frame.height,
                        0);
    store_le16(frame.pixels.data(),
               static_cast<std::uint16_t>(frame.frame_id));
  }
  return result;
}

}  // namespace

int main() {
  auto capture = std::make_shared<Capture>();
  board::Raw8UvcPublisherOptions options;
  options.socket_path = "/private/test.sock";
  options.boot_id = 0x1234;
  options.thread_affinity_profile = board::ThreadAffinityProfile::none;
  board::Raw8UvcPublisher publisher(
      options, [capture] { return std::make_unique<CaptureStream>(capture); });
  publisher.start();
  CHECK(publisher.enqueue(group()));
  CHECK(publisher.drain_for(std::chrono::seconds(5)));
  publisher.stop();

  const auto metrics = publisher.metrics();
  CHECK(metrics.groups_accepted == 1);
  CHECK(metrics.groups_encoded == 1);
  CHECK(metrics.groups_sent == 1);
  CHECK(metrics.groups_evicted == 0);
  CHECK(metrics.encoding_errors == 0);
  CHECK(metrics.transport_errors == 0);
  CHECK(metrics.last_sent_group == 77);

  std::lock_guard<std::mutex> lock(capture->mutex);
  CHECK(capture->bytes.size() ==
        usb::kRaw8UvcSocketHeaderBytes + usb::kRaw8UvcFrameBytes);
  usb::Raw8UvcSocketHeader header;
  std::string error;
  CHECK(usb::decode_raw8_uvc_socket_header(
      capture->bytes.data(), usb::kRaw8UvcSocketHeaderBytes, header, error));
  CHECK(header.group_sequence == 77);
  usb::Raw8UvcMetadata metadata;
  const auto* frame =
      capture->bytes.data() + usb::kRaw8UvcSocketHeaderBytes;
  CHECK(usb::decode_raw8_uvc_metadata(
      frame + usb::kRaw8UvcImageBytes, usb::kRaw8UvcRowBytes, metadata,
      error));
  CHECK(metadata.group_sequence == 77);
  return 0;
}
