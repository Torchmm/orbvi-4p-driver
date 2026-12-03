#include "orbvi_usb/board/raw8_uvc_publisher.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <exception>
#include <stdexcept>
#include <utility>

namespace orbvi::usb::board {
namespace {

using Clock = std::chrono::steady_clock;

std::uint64_t elapsed_ns(Clock::time_point begin) noexcept {
  const auto value =
      std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - begin)
          .count();
  return value > 0 ? static_cast<std::uint64_t>(value) : 0;
}

std::uint64_t monotonic_ns() noexcept {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          Clock::now().time_since_epoch())
          .count());
}

Raw8UvcAlignment alignment(RawPixelFormat format) {
  switch (format) {
    case RawPixelFormat::raw10_le16_lsb:
      return Raw8UvcAlignment::low_10_bits;
    case RawPixelFormat::raw10_le16_msb:
      return Raw8UvcAlignment::high_10_bits;
    default:
      throw std::invalid_argument(
          "RAW8 UVC input must be a measured RAW10 container");
  }
}

Raw8UvcColorFilter color_filter(RawColorFilter filter) {
  return static_cast<Raw8UvcColorFilter>(
      static_cast<std::uint16_t>(filter));
}

std::array<Raw8UvcSourceFrameView, 4> views(const RawFrameGroup& group) {
  if (group.camera_mask != 0x0fU) {
    throw std::invalid_argument("RAW8 UVC requires one complete four-camera group");
  }
  std::array<Raw8UvcSourceFrameView, 4> result;
  for (unsigned camera = 0; camera < result.size(); ++camera) {
    const auto& frame = group.frames[camera];
    result[camera] = Raw8UvcSourceFrameView{
        frame.pixels.data(),
        frame.pixels.size(),
        frame.width,
        frame.height,
        frame.stride,
        alignment(frame.pixel_format),
        color_filter(frame.color_filter),
        static_cast<std::uint16_t>(frame.camera_id),
        frame.frame_id,
        frame.sensor_timestamp_ns,
        frame.system_timestamp_ns,
        frame.exposure_duration_us,
        0,
        0,
        false,
        false,
        frame.exposure_duration_valid};
  }
  return result;
}

}  // namespace

Raw8UvcPublisher::Raw8UvcPublisher(Raw8UvcPublisherOptions options,
                                   ByteStreamFactory stream_factory)
    : options_(std::move(options)),
      stream_factory_(std::move(stream_factory)) {
  if (options_.socket_path.empty() || options_.queue_groups == 0 ||
      options_.queue_bytes < 4U * kRaw8NativeWidth * kRaw8NativeHeight * 2U ||
      options_.reconnect_interval.count() <= 0 ||
      options_.send_timeout.count() <= 0 || options_.boot_id == 0 ||
      options_.time_domain == Raw8UvcTimeDomain::unknown) {
    throw std::invalid_argument("invalid RAW8 UVC publisher options");
  }
  if (!stream_factory_) {
    const auto timeout = options_.send_timeout;
    stream_factory_ = [timeout] {
      return make_unix_byte_stream(timeout, SocketIoMode::nonblocking);
    };
  }
}

Raw8UvcPublisher::~Raw8UvcPublisher() { stop(); }

void Raw8UvcPublisher::start() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (started_) return;
  if (stopping_) throw std::logic_error("RAW8 UVC publisher cannot restart");
  started_ = true;
  worker_ = std::thread([this] { run(); });
}

void Raw8UvcPublisher::stop() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!started_ || stopping_) return;
    stopping_ = true;
  }
  changed_.notify_all();
  drained_.notify_all();
  if (worker_.joinable()) worker_.join();
  std::lock_guard<std::mutex> lock(mutex_);
  while (!queue_.empty()) {
    ++metrics_.groups_shutdown_dropped;
    queue_.pop_front();
  }
  queue_bytes_ = 0;
  in_flight_ = false;
  drained_.notify_all();
}

bool Raw8UvcPublisher::enqueue(RawFrameGroup&& group) {
  if (group.camera_mask != 0x0fU) {
    std::lock_guard<std::mutex> lock(mutex_);
    last_error_ = "RAW8 UVC rejected an incomplete camera group";
    return false;
  }
  const std::size_t bytes = group.byte_size();
  if (bytes == 0 || bytes > options_.queue_bytes) {
    std::lock_guard<std::mutex> lock(mutex_);
    last_error_ = "RAW8 UVC group exceeds the bounded queue";
    return false;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!started_ || stopping_ || fatal_) return false;
    while (!queue_.empty() &&
           (queue_.size() >= options_.queue_groups ||
            queue_bytes_ + bytes > options_.queue_bytes)) {
      const auto evicted_id = queue_.front().group_id;
      queue_bytes_ -= queue_.front().byte_size();
      queue_.pop_front();
      ++metrics_.groups_evicted;
      if (!metrics_.first_evicted_group_valid) {
        metrics_.first_evicted_group_valid = true;
        metrics_.first_evicted_group = evicted_id;
      }
      metrics_.last_evicted_group = evicted_id;
    }
    queue_bytes_ += bytes;
    queue_.push_back(std::move(group));
    ++metrics_.groups_accepted;
    metrics_.queue_groups_high_water =
        std::max<std::uint64_t>(metrics_.queue_groups_high_water,
                                queue_.size());
    metrics_.queue_bytes_high_water =
        std::max<std::uint64_t>(metrics_.queue_bytes_high_water, queue_bytes_);
  }
  changed_.notify_one();
  return true;
}

bool Raw8UvcPublisher::drain_for(std::chrono::milliseconds timeout) {
  std::unique_lock<std::mutex> lock(mutex_);
  return drained_.wait_for(lock, timeout, [this] {
    return fatal_ || stopping_ || (queue_.empty() && !in_flight_);
  }) && !fatal_ && queue_.empty() && !in_flight_;
}

Raw8UvcPublisherMetrics Raw8UvcPublisher::metrics() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return metrics_;
}

std::string Raw8UvcPublisher::last_error() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return last_error_;
}

void Raw8UvcPublisher::run() noexcept {
  std::string runtime_error;
  if (!configure_current_thread(options_.thread_affinity_profile,
                                ProducerThreadRole::usb_sender, 0,
                                "raw8-uvc-tx", runtime_error)) {
    std::lock_guard<std::mutex> lock(mutex_);
    fatal_ = true;
    last_error_ = "RAW8 UVC thread runtime: " + runtime_error;
    drained_.notify_all();
    return;
  }

  try {
    const auto affinity_profile = options_.thread_affinity_profile;
    Raw8UvcEncoder encoder(
        [affinity_profile](unsigned worker_index, std::string& error) {
          const std::string name =
              "raw8-img" + std::to_string(worker_index);
          return configure_current_thread(
              affinity_profile, ProducerThreadRole::image_worker,
              worker_index, name.c_str(), error);
        });
    std::unique_ptr<ByteStream> stream;
    std::unique_ptr<RawFrameGroup> current;
    std::vector<std::uint8_t> frame;
    std::array<std::uint8_t, kRaw8UvcSocketHeaderBytes> header{};
    auto next_connect = Clock::now();

    for (;;) {
      {
        std::unique_lock<std::mutex> lock(mutex_);
        changed_.wait(lock, [this, &current] {
          return stopping_ || current || !queue_.empty();
        });
        if (stopping_) break;
        if (!current && !queue_.empty()) {
          const std::size_t bytes = queue_.front().byte_size();
          current = std::make_unique<RawFrameGroup>(std::move(queue_.front()));
          queue_bytes_ -= bytes;
          queue_.pop_front();
          in_flight_ = true;
        }
      }
      if (!current) continue;

      if (frame.empty()) {
        const auto begin = Clock::now();
        std::string error;
        const auto source = views(*current);
        Raw8UvcEncodeOptions encode_options;
        encode_options.group_sequence = current->group_id;
        encode_options.image_time_ns = source[0].sensor_timestamp_ns;
        encode_options.device_send_time_ns = monotonic_ns();
        encode_options.boot_id = options_.boot_id;
        encode_options.hardware_version = options_.hardware_version;
        encode_options.firmware_version = options_.firmware_version;
        encode_options.time_domain = options_.time_domain;
        encode_options.hardware_synchronized =
            options_.hardware_synchronized;
        encode_options.time_sync = current->time_sync;
        encode_options.camera_synchronized_timestamp_ns =
            current->camera_synchronized_timestamp_ns;
        if (!encoder.encode(source, encode_options, frame, error)) {
          std::lock_guard<std::mutex> lock(mutex_);
          ++metrics_.encoding_errors;
          fatal_ = true;
          last_error_ = error;
          in_flight_ = false;
          current.reset();
          drained_.notify_all();
          break;
        }
        const auto elapsed = elapsed_ns(begin);
        {
          std::lock_guard<std::mutex> lock(mutex_);
          ++metrics_.groups_encoded;
          metrics_.encode_wall_nanoseconds += elapsed;
          metrics_.encode_max_nanoseconds =
              std::max(metrics_.encode_max_nanoseconds, elapsed);
        }
        header = encode_raw8_uvc_socket_header(current->group_id,
                                                options_.boot_id);
      }

      if (!stream) {
        if (Clock::now() < next_connect) {
          std::unique_lock<std::mutex> lock(mutex_);
          changed_.wait_until(lock, next_connect,
                              [this] { return stopping_; });
          continue;
        }
        stream = stream_factory_();
        std::string error;
        if (!stream || !stream->connect(options_.socket_path, error)) {
          std::lock_guard<std::mutex> lock(mutex_);
          ++metrics_.transport_errors;
          last_error_ = error.empty() ? "RAW8 UVC socket connect failed"
                                      : std::move(error);
          stream.reset();
          next_connect = Clock::now() + options_.reconnect_interval;
          continue;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        ++metrics_.connections;
      }

      const ByteSlice slices[] = {
          {header.data(), header.size()}, {frame.data(), frame.size()}};
      std::size_t completed = 0;
      std::string error;
      const auto send_begin = Clock::now();
      if (!stream->write_many(slices, 2, completed, error)) {
        stream->close();
        stream.reset();
        next_connect = Clock::now() + options_.reconnect_interval;
        std::lock_guard<std::mutex> lock(mutex_);
        ++metrics_.transport_errors;
        ++metrics_.reconnects;
        last_error_ = error.empty() ? "RAW8 UVC socket write failed"
                                    : std::move(error);
        continue;
      }
      const auto send_elapsed = elapsed_ns(send_begin);
      {
        std::lock_guard<std::mutex> lock(mutex_);
        ++metrics_.groups_sent;
        metrics_.bytes_sent += header.size() + frame.size();
        metrics_.send_wall_nanoseconds += send_elapsed;
        metrics_.send_max_nanoseconds =
            std::max(metrics_.send_max_nanoseconds, send_elapsed);
        if (!metrics_.first_sent_group_valid) {
          metrics_.first_sent_group_valid = true;
          metrics_.first_sent_group = current->group_id;
        }
        metrics_.last_sent_group = current->group_id;
        in_flight_ = false;
      }
      current.reset();
      frame.clear();
      drained_.notify_all();
    }
    if (stream) stream->close();
    if (current) {
      std::lock_guard<std::mutex> lock(mutex_);
      ++metrics_.groups_shutdown_dropped;
      in_flight_ = false;
    }
  } catch (const std::exception& exception) {
    std::lock_guard<std::mutex> lock(mutex_);
    fatal_ = true;
    in_flight_ = false;
    last_error_ = exception.what();
  } catch (...) {
    std::lock_guard<std::mutex> lock(mutex_);
    fatal_ = true;
    in_flight_ = false;
    last_error_ = "unknown RAW8 UVC publisher failure";
  }
  drained_.notify_all();
}

}  // namespace orbvi::usb::board
