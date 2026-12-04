#include "orbvi_usb/board/async_publisher.hpp"

#include "orbvi_usb/image_group_queue.hpp"
#include "orbvi_usb/stream_parser.hpp"
#include "orbvi_usb/device_control.hpp"

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <atomic>
#include <array>
#include <memory>
#include <mutex>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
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

struct FakeState {
  std::mutex mutex;
  std::condition_variable changed;
  std::vector<std::vector<std::uint8_t>> connections;
  bool allow_connect = true;
  bool fail_first_image = false;
  bool failure_injected = false;
  bool block_first_image = false;
  bool image_write_entered = false;
  bool release_image_write = false;
  std::uint64_t close_calls = 0;
};

class FakeStream final : public board::ByteStream {
 public:
  explicit FakeStream(std::shared_ptr<FakeState> state)
      : state_(std::move(state)) {}

  bool connect(const std::string&, std::string& error) override {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (!state_->allow_connect) {
      error = "synthetic connect refusal";
      return false;
    }
    connection_ = state_->connections.size();
    state_->connections.emplace_back();
    writes_ = 0;
    open_ = true;
    error.clear();
    return true;
  }

  bool write_all(const std::uint8_t* data, std::size_t size,
                 std::string& error) override {
    std::unique_lock<std::mutex> lock(state_->mutex);
    if (!open_ || connection_ >= state_->connections.size()) {
      error = "synthetic closed stream";
      return false;
    }
    auto& output = state_->connections[connection_];
    // write 0 is the restart delimiter, write 1 is SESSION_INITIAL, and write
    // 2 is the first image. Leave that image half-written exactly once.
    if (state_->block_first_image && writes_ == 2) {
      state_->image_write_entered = true;
      state_->changed.notify_all();
      state_->changed.wait(lock, [&] { return state_->release_image_write; });
    }
    if (state_->fail_first_image && !state_->failure_injected && writes_ == 2) {
      output.insert(output.end(), data, data + size / 2U);
      state_->failure_injected = true;
      open_ = false;
      error = "synthetic mid-record disconnect";
      return false;
    }
    output.insert(output.end(), data, data + size);
    ++writes_;
    error.clear();
    return true;
  }

  void close() noexcept override {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (open_) ++state_->close_calls;
    open_ = false;
  }

 private:
  std::shared_ptr<FakeState> state_;
  std::size_t connection_ = 0;
  std::size_t writes_ = 0;
  bool open_ = false;
};

class FallbackStream final : public board::ByteStream {
 public:
  bool connect(const std::string&, std::string& error) override {
    error.clear();
    return true;
  }

  bool write_all(const std::uint8_t* data, std::size_t size,
                 std::string& error) override {
    if (size != 0 && !data) {
      error = "null fallback input";
      return false;
    }
    if (size != 0) bytes.insert(bytes.end(), data, data + size);
    error.clear();
    return true;
  }

  void close() noexcept override {}

  std::vector<std::uint8_t> bytes;
};

struct GatherState {
  std::mutex mutex;
  std::vector<std::vector<std::uint8_t>> connections;
  std::vector<std::vector<std::size_t>> gather_slice_sizes;
  std::vector<std::size_t> record_write_sizes;
  bool allow_connect = false;
  std::size_t fail_gather_call = 0;
  std::size_t fail_after_complete_slices = 0;
  std::size_t fail_partial_bytes = 0;
  std::size_t fail_record_call = 0;
  std::size_t fail_record_partial_bytes = 0;
  bool failure_injected = false;
};

class GatherStream final : public board::ByteStream {
 public:
  explicit GatherStream(std::shared_ptr<GatherState> state)
      : state_(std::move(state)) {}

  bool connect(const std::string&, std::string& error) override {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (!state_->allow_connect) {
      error = "synthetic gather connect refusal";
      return false;
    }
    connection_ = state_->connections.size();
    state_->connections.emplace_back();
    open_ = true;
    error.clear();
    return true;
  }

  bool write_all(const std::uint8_t* data, std::size_t size,
                 std::string& error) override {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (!valid_write(data, size, error)) return false;
    state_->record_write_sizes.push_back(size);
    const std::size_t record_call = state_->record_write_sizes.size();
    auto& output = state_->connections[connection_];
    ++write_metrics_.send_syscalls;
    if (!state_->failure_injected &&
        state_->fail_record_call == record_call) {
      const std::size_t partial =
          std::min(state_->fail_record_partial_bytes, size);
      if (partial != 0) output.insert(output.end(), data, data + partial);
      write_metrics_.bytes += partial;
      if (partial != 0 && partial < size) ++write_metrics_.partial_writes;
      state_->failure_injected = true;
      open_ = false;
      error = "synthetic record disconnect";
      return false;
    }
    if (size != 0) output.insert(output.end(), data, data + size);
    write_metrics_.bytes += size;
    error.clear();
    return true;
  }

  bool write_many(const board::ByteSlice* slices, std::size_t count,
                  std::size_t& completed_slices,
                  std::string& error) override {
    std::lock_guard<std::mutex> lock(state_->mutex);
    completed_slices = 0;
    if (!open_ || connection_ >= state_->connections.size() ||
        (count != 0 && !slices)) {
      error = "synthetic closed gather stream";
      return false;
    }
    std::vector<std::size_t> sizes;
    sizes.reserve(count);
    for (std::size_t index = 0; index < count; ++index) {
      if (slices[index].size != 0 && !slices[index].data) {
        error = "synthetic invalid gather slice";
        return false;
      }
      sizes.push_back(slices[index].size);
    }
    state_->gather_slice_sizes.push_back(std::move(sizes));
    const std::size_t gather_call = state_->gather_slice_sizes.size();
    auto& output = state_->connections[connection_];
    ++write_metrics_.send_syscalls;

    if (!state_->failure_injected && state_->fail_gather_call == gather_call) {
      const std::size_t complete =
          std::min(state_->fail_after_complete_slices, count);
      for (; completed_slices < complete; ++completed_slices) {
        append(output, slices[completed_slices].data,
               slices[completed_slices].size);
        write_metrics_.bytes += slices[completed_slices].size;
      }
      if (completed_slices < count) {
        const std::size_t partial = std::min(
            state_->fail_partial_bytes, slices[completed_slices].size);
        append(output, slices[completed_slices].data, partial);
        write_metrics_.bytes += partial;
      }
      ++write_metrics_.partial_writes;
      state_->failure_injected = true;
      open_ = false;
      error = "synthetic gather disconnect";
      return false;
    }

    for (; completed_slices < count; ++completed_slices) {
      append(output, slices[completed_slices].data,
             slices[completed_slices].size);
      write_metrics_.bytes += slices[completed_slices].size;
    }
    error.clear();
    return true;
  }

  board::ByteStreamWriteMetrics take_write_metrics() noexcept override {
    const auto result = write_metrics_;
    write_metrics_ = {};
    return result;
  }

  void close() noexcept override {
    std::lock_guard<std::mutex> lock(state_->mutex);
    open_ = false;
  }

 private:
  bool valid_write(const std::uint8_t* data, std::size_t size,
                   std::string& error) const {
    if (!open_ || connection_ >= state_->connections.size() ||
        (size != 0 && !data)) {
      error = "synthetic closed gather stream";
      return false;
    }
    return true;
  }

  static void append(std::vector<std::uint8_t>& output,
                     const std::uint8_t* data, std::size_t size) {
    if (size != 0) output.insert(output.end(), data, data + size);
  }

  std::shared_ptr<GatherState> state_;
  std::size_t connection_ = 0;
  bool open_ = false;
  board::ByteStreamWriteMetrics write_metrics_;
};

board::PublisherOptions options() {
  board::PublisherOptions result;
  result.image_queue_groups = 2;
  result.image_queue_bytes = 4096;
  result.imu_queue_samples = 16;
  result.imu_burst_after_group = 16;
  result.reconnect_interval = 2ms;
  result.send_timeout = 50ms;
  result.session_interval = 10s;
  result.session.capabilities =
      board::kCapabilityImage | board::kCapabilityImu |
      board::kCapabilityFourCameraFsync |
      board::kCapabilityPeriodicSession;
  result.session.generation = 7;
  for (std::size_t index = 0; index < result.session.boot_id.size(); ++index) {
    result.session.boot_id[index] = static_cast<std::uint8_t>(0x20 + index);
  }
  result.session.producer_start_monotonic_ns = 1234567;
  result.session.group_tolerance_ns = 250000;
  result.session.camera_mask = 0x0f;
  return result;
}

board::RawFrameGroup group(std::uint32_t group_id) {
  board::RawFrameGroup result;
  result.group_id = group_id;
  result.camera_mask = 0x0f;
  result.max_skew_ns = 30;
  for (std::uint32_t camera = 0; camera < 4; ++camera) {
    auto& frame = result.frames[camera];
    frame.camera_id = camera;
    frame.frame_id = group_id * 4U + camera;
    frame.width = 4;
    frame.height = 2;
    frame.stride = 8;
    frame.pixel_format = board::RawPixelFormat::raw10_le16_lsb;
    frame.color_filter = board::RawColorFilter::rggb;
    frame.sensor_timestamp_ns = 1000000ULL * group_id + camera * 10U;
    frame.system_timestamp_ns = frame.sensor_timestamp_ns + 100;
    frame.pixels.resize(16);
    for (std::size_t pixel = 0; pixel < 8; ++pixel) {
      const std::uint16_t sample = static_cast<std::uint16_t>(
          (group_id * 11U + camera * 37U + pixel) & 0x03ffU);
      frame.pixels[pixel * 2U] = static_cast<std::uint8_t>(sample);
      frame.pixels[pixel * 2U + 1U] =
          static_cast<std::uint8_t>(sample >> 8U);
    }
    const std::uint16_t carrier = static_cast<std::uint16_t>(frame.frame_id);
    frame.pixels[0] = static_cast<std::uint8_t>(carrier);
    frame.pixels[1] = static_cast<std::uint8_t>(carrier >> 8U);
  }
  return result;
}

board::ImuSample imu(std::uint64_t sequence) {
  board::ImuSample result;
  result.sample_sequence = sequence;
  result.accel_mps2 = {1.0F, 2.0F, 3.0F};
  result.gyro_radps = {4.0F, 5.0F, 6.0F};
  result.temperature_c = 25.0F;
  result.accel_timestamp_ns = 2000000 + static_cast<std::int64_t>(sequence);
  result.gyro_timestamp_ns = result.accel_timestamp_ns + 1;
  return result;
}

std::vector<std::uint8_t> flatten(const std::shared_ptr<FakeState>& state) {
  std::lock_guard<std::mutex> lock(state->mutex);
  std::vector<std::uint8_t> result;
  for (const auto& connection : state->connections) {
    result.insert(result.end(), connection.begin(), connection.end());
  }
  return result;
}

std::vector<std::uint8_t> flatten(const std::shared_ptr<GatherState>& state) {
  std::lock_guard<std::mutex> lock(state->mutex);
  std::vector<std::uint8_t> result;
  for (const auto& connection : state->connections) {
    result.insert(result.end(), connection.begin(), connection.end());
  }
  return result;
}

void check_imu_stage_metrics(const board::PublisherMetrics& metrics) {
  CHECK(metrics.imu_encode_sample_attempts >=
        metrics.imu_encode_batch_attempts);
  CHECK(metrics.imu_encode_max_nanoseconds <=
        metrics.imu_encode_wall_nanoseconds);
  CHECK(metrics.imu_send_sample_attempts >=
        metrics.imu_send_batch_attempts);
  CHECK(metrics.imu_send_max_nanoseconds <=
        metrics.imu_send_wall_nanoseconds);
  if (metrics.imu_encode_batch_attempts == 0) {
    CHECK(metrics.imu_encode_sample_attempts == 0);
    CHECK(metrics.imu_encode_wall_nanoseconds == 0);
    CHECK(metrics.imu_encode_max_nanoseconds == 0);
  }
  if (metrics.imu_send_batch_attempts == 0) {
    CHECK(metrics.imu_send_sample_attempts == 0);
    CHECK(metrics.imu_send_wall_nanoseconds == 0);
    CHECK(metrics.imu_send_max_nanoseconds == 0);
  }
}

void test_write_many_default_fallback_is_byte_exact_and_prevalidates() {
  FallbackStream stream;
  const std::array<std::uint8_t, 3> first{{1, 2, 3}};
  const std::array<std::uint8_t, 2> second{{4, 5}};
  const std::array<board::ByteSlice, 3> slices{{
      board::ByteSlice{first.data(), first.size()},
      board::ByteSlice{nullptr, 0},
      board::ByteSlice{second.data(), second.size()},
  }};
  std::size_t completed = 99;
  std::string error;
  CHECK(stream.write_many(slices.data(), slices.size(), completed, error));
  CHECK(completed == slices.size());
  CHECK((stream.bytes == std::vector<std::uint8_t>{1, 2, 3, 4, 5}));

  const std::array<board::ByteSlice, 2> invalid{{
      board::ByteSlice{first.data(), first.size()},
      board::ByteSlice{nullptr, 1},
  }};
  completed = 99;
  CHECK(!stream.write_many(invalid.data(), invalid.size(), completed, error));
  CHECK(completed == 0);
  CHECK((stream.bytes == std::vector<std::uint8_t>{1, 2, 3, 4, 5}));
}

void test_image_and_imu_records_use_ordered_gather_writes() {
  CHECK(options().socket_write_mode == board::SocketWriteMode::gather);
  auto state = std::make_shared<GatherState>();
  board::AsyncPublisher publisher(
      options(), [state] { return std::make_unique<GatherStream>(state); });
  publisher.start();
  CHECK(publisher.enqueue_image_group(group(74)));
  CHECK(publisher.enqueue_imu(imu(210)));
  CHECK(publisher.enqueue_imu(imu(211)));
  CHECK(publisher.enqueue_imu(imu(212)));
  CHECK(publisher.enqueue_image_group(group(75)));
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->allow_connect = true;
  }
  CHECK(publisher.drain_for(3s));
  publisher.stop();

  const auto metrics = publisher.metrics();
  CHECK(metrics.image_groups_sent == 2);
  CHECK(metrics.imu_samples_sent == 3);
  CHECK(metrics.socket_send_syscalls == 5);
  CHECK(metrics.socket_poll_waits == 0);
  CHECK(metrics.socket_eagain_events == 0);
  CHECK(metrics.socket_partial_writes == 0);
  CHECK(metrics.imu_encode_batch_attempts == 1);
  CHECK(metrics.imu_encode_sample_attempts == 3);
  CHECK(metrics.imu_send_batch_attempts == 1);
  CHECK(metrics.imu_send_sample_attempts == 3);
  check_imu_stage_metrics(metrics);
  const auto wire = flatten(state);
  CHECK(metrics.socket_bytes_sent == wire.size());
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    CHECK(state->gather_slice_sizes.size() == 3);
    CHECK(state->gather_slice_sizes[0].size() == 4);
    CHECK(state->gather_slice_sizes[1].size() == 3);
    CHECK(state->gather_slice_sizes[2].size() == 4);
    CHECK(state->record_write_sizes.size() == 2);
  }

  std::vector<orbvi::usb::Message> messages;
  orbvi::usb::StreamParser parser(
      [&](orbvi::usb::Message&& message) {
        messages.push_back(std::move(message));
      },
      orbvi::usb::ProtocolMode::v2);
  parser.feed(wire.data(), wire.size());
  CHECK(messages.size() == 11);
  for (std::size_t index = 0; index < messages.size(); ++index) {
    CHECK(messages[index].header.sequence == index + 1U);
  }
  for (std::size_t camera = 0; camera < 4; ++camera) {
    orbvi::usb::ImageDescriptor descriptor;
    std::string error;
    CHECK(orbvi::usb::decode_image_descriptor(
        messages[camera].payload.data(), messages[camera].payload.size(),
        descriptor, error));
    CHECK(descriptor.sync_group_id == 74);
    CHECK(descriptor.camera_id == camera);
    CHECK(orbvi::usb::decode_image_descriptor(
        messages[camera + 7].payload.data(),
        messages[camera + 7].payload.size(), descriptor, error));
    CHECK(descriptor.sync_group_id == 75);
    CHECK(descriptor.camera_id == camera);
  }
  for (std::size_t index = 0; index < 3; ++index) {
    CHECK(messages[index + 4].header.type == orbvi::usb::MessageType::imu);
    orbvi::usb::ImuSample sample;
    std::string error;
    CHECK(orbvi::usb::decode_imu_payload(
        messages[index + 4].payload.data(),
        messages[index + 4].payload.size(), sample, error));
    CHECK(sample.sample_sequence == 210 + index);
  }
}

void test_imu_only_session_accepts_an_empty_camera_mask() {
  auto state = std::make_shared<GatherState>();
  state->allow_connect = true;
  auto configured = options();
  configured.session.capabilities =
      board::kCapabilityImu | board::kCapabilityPeriodicSession;
  configured.session.camera_mask = 0;
  configured.session.group_tolerance_ns = 0;
  configured.session.image_payload_version = 0;

  board::AsyncPublisher publisher(
      configured, [state] { return std::make_unique<GatherStream>(state); });
  publisher.start();
  CHECK(publisher.enqueue_imu(imu(400)));
  CHECK(publisher.drain_for(3s));
  publisher.stop();

  const auto metrics = publisher.metrics();
  CHECK(metrics.imu_samples_sent == 1);
  CHECK(metrics.image_groups_sent == 0);
  const auto wire = flatten(state);
  std::vector<orbvi::usb::Message> messages;
  std::vector<orbvi::usb::SessionEvent> sessions;
  orbvi::usb::StreamParser parser(
      [&](orbvi::usb::Message&& message) {
        messages.push_back(std::move(message));
      },
      orbvi::usb::ProtocolMode::v2,
      [&](const orbvi::usb::SessionEvent& event) { sessions.push_back(event); });
  parser.feed(wire.data(), wire.size());
  CHECK(sessions.size() == 1);
  CHECK(sessions.front().info.camera_mask == 0);
  CHECK(sessions.front().info.image_payload_version == 0);
  CHECK((sessions.front().info.capabilities & board::kCapabilityImage) == 0);
  CHECK((sessions.front().info.capabilities & board::kCapabilityImu) != 0);
  CHECK(messages.size() == 1);
  CHECK(messages.front().header.type == orbvi::usb::MessageType::imu);
}

void test_reused_imu_burst_buffers_cover_boundary_sizes() {
  constexpr std::array<std::size_t, 4> kCounts{{0, 1, 33, 64}};
  for (const std::size_t count : kCounts) {
    auto state = std::make_shared<GatherState>();
    auto configured = options();
    configured.imu_queue_samples = 128;
    configured.imu_burst_after_group = 64;
    board::AsyncPublisher publisher(
        configured, [state] { return std::make_unique<GatherStream>(state); });
    publisher.start();
    CHECK(publisher.enqueue_image_group(group(80)));
    for (std::size_t index = 0; index < count; ++index) {
      CHECK(publisher.enqueue_imu(imu(500 + index)));
    }
    CHECK(publisher.enqueue_image_group(group(81)));
    {
      std::lock_guard<std::mutex> lock(state->mutex);
      state->allow_connect = true;
    }
    CHECK(publisher.drain_for(3s));
    publisher.stop();

    const auto metrics = publisher.metrics();
    CHECK(metrics.imu_samples_accepted == count);
    CHECK(metrics.imu_samples_sent == count);
    CHECK(metrics.imu_samples_encoding_dropped == 0);
    CHECK(metrics.imu_encode_batch_attempts == (count == 0 ? 0U : 1U));
    CHECK(metrics.imu_encode_sample_attempts == count);
    CHECK(metrics.imu_send_batch_attempts == (count == 0 ? 0U : 1U));
    CHECK(metrics.imu_send_sample_attempts == count);
    {
      std::lock_guard<std::mutex> lock(state->mutex);
      const std::size_t expected_gathers = count == 0 ? 2U : 3U;
      CHECK(state->gather_slice_sizes.size() == expected_gathers);
      CHECK(state->gather_slice_sizes.front().size() == 4);
      CHECK(state->gather_slice_sizes.back().size() == 4);
      if (count != 0) CHECK(state->gather_slice_sizes[1].size() == count);
    }

    std::vector<std::uint64_t> imu_sequences;
    std::size_t image_messages = 0;
    const auto wire = flatten(state);
    orbvi::usb::StreamParser parser(
        [&](orbvi::usb::Message&& message) {
          if (message.header.type == orbvi::usb::MessageType::image) {
            ++image_messages;
            return;
          }
          CHECK(message.header.type == orbvi::usb::MessageType::imu);
          orbvi::usb::ImuSample sample;
          std::string error;
          CHECK(orbvi::usb::decode_imu_payload(
              message.payload.data(), message.payload.size(), sample, error));
          imu_sequences.push_back(sample.sample_sequence);
        },
        orbvi::usb::ProtocolMode::v2);
    parser.feed(wire.data(), wire.size());
    CHECK(parser.sequence_errors() == 0);
    CHECK(image_messages == 8);
    CHECK(imu_sequences.size() == count);
    for (std::size_t index = 0; index < count; ++index) {
      CHECK(imu_sequences[index] == 500 + index);
    }
  }
}

void test_invalid_middle_imu_compacts_reused_batch_without_sequence_gap() {
  auto state = std::make_shared<GatherState>();
  auto configured = options();
  configured.imu_queue_samples = 64;
  configured.imu_burst_after_group = 64;
  board::AsyncPublisher publisher(
      configured, [state] { return std::make_unique<GatherStream>(state); });
  publisher.start();
  CHECK(publisher.enqueue_image_group(group(82)));
  CHECK(publisher.enqueue_imu(imu(600)));
  auto invalid = imu(601);
  invalid.accel_timestamp_ns = 0;
  CHECK(publisher.enqueue_imu(invalid));
  CHECK(publisher.enqueue_imu(imu(602)));
  CHECK(publisher.enqueue_image_group(group(83)));
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->allow_connect = true;
  }
  CHECK(publisher.drain_for(3s));
  publisher.stop();

  const auto metrics = publisher.metrics();
  CHECK(metrics.connections == 1);
  CHECK(metrics.reconnects == 0);
  CHECK(metrics.imu_samples_accepted == 3);
  CHECK(metrics.imu_samples_sent == 2);
  CHECK(metrics.imu_samples_encoding_dropped == 1);
  CHECK(metrics.imu_encode_batch_attempts == 1);
  CHECK(metrics.imu_encode_sample_attempts == 3);
  CHECK(metrics.imu_send_batch_attempts == 1);
  CHECK(metrics.imu_send_sample_attempts == 2);
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    CHECK(state->gather_slice_sizes.size() == 3);
    CHECK(state->gather_slice_sizes[0].size() == 4);
    CHECK(state->gather_slice_sizes[1].size() == 2);
    CHECK(state->gather_slice_sizes[2].size() == 4);
  }

  std::vector<std::uint64_t> imu_sequences;
  const auto wire = flatten(state);
  orbvi::usb::StreamParser parser(
      [&](orbvi::usb::Message&& message) {
        if (message.header.type != orbvi::usb::MessageType::imu) return;
        orbvi::usb::ImuSample sample;
        std::string error;
        CHECK(orbvi::usb::decode_imu_payload(
            message.payload.data(), message.payload.size(), sample, error));
        imu_sequences.push_back(sample.sample_sequence);
      },
      orbvi::usb::ProtocolMode::v2);
  parser.feed(wire.data(), wire.size());
  CHECK(parser.sequence_errors() == 0);
  CHECK((imu_sequences == std::vector<std::uint64_t>{600, 602}));
}

void test_reused_imu_slices_do_not_leak_a_large_batch_tail() {
  auto state = std::make_shared<GatherState>();
  auto configured = options();
  configured.image_queue_groups = 4;
  configured.image_queue_bytes = 8192;
  configured.imu_queue_samples = 128;
  configured.imu_burst_after_group = 64;
  board::AsyncPublisher publisher(
      configured, [state] { return std::make_unique<GatherStream>(state); });
  publisher.start();
  CHECK(publisher.enqueue_image_group(group(90)));
  for (std::size_t index = 0; index < 65; ++index) {
    CHECK(publisher.enqueue_imu(imu(800 + index)));
  }
  CHECK(publisher.enqueue_image_group(group(91)));
  CHECK(publisher.enqueue_image_group(group(92)));
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->allow_connect = true;
  }
  CHECK(publisher.drain_for(3s));
  publisher.stop();

  const auto metrics = publisher.metrics();
  CHECK(metrics.image_groups_sent == 3);
  CHECK(metrics.imu_samples_sent == 65);
  CHECK(metrics.imu_encode_batch_attempts == 2);
  CHECK(metrics.imu_encode_sample_attempts == 65);
  CHECK(metrics.imu_send_batch_attempts == 2);
  CHECK(metrics.imu_send_sample_attempts == 65);
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    CHECK(state->gather_slice_sizes.size() == 5);
    CHECK(state->gather_slice_sizes[0].size() == 4);
    CHECK(state->gather_slice_sizes[1].size() == 64);
    CHECK(state->gather_slice_sizes[2].size() == 4);
    CHECK(state->gather_slice_sizes[3].size() == 1);
    CHECK(state->gather_slice_sizes[4].size() == 4);
  }

  std::vector<std::uint64_t> imu_sequences;
  const auto wire = flatten(state);
  orbvi::usb::StreamParser parser(
      [&](orbvi::usb::Message&& message) {
        if (message.header.type != orbvi::usb::MessageType::imu) return;
        orbvi::usb::ImuSample sample;
        std::string error;
        CHECK(orbvi::usb::decode_imu_payload(
            message.payload.data(), message.payload.size(), sample, error));
        imu_sequences.push_back(sample.sample_sequence);
      },
      orbvi::usb::ProtocolMode::v2);
  parser.feed(wire.data(), wire.size());
  CHECK(parser.sequence_errors() == 0);
  CHECK(imu_sequences.size() == 65);
  for (std::size_t index = 0; index < imu_sequences.size(); ++index) {
    CHECK(imu_sequences[index] == 800 + index);
  }
}

void test_invalid_middle_then_partial_disconnect_reencodes_only_suffix() {
  auto state = std::make_shared<GatherState>();
  state->fail_gather_call = 2;
  state->fail_after_complete_slices = 1;
  state->fail_partial_bytes = 7;
  auto configured = options();
  configured.imu_queue_samples = 64;
  configured.imu_burst_after_group = 64;
  board::AsyncPublisher publisher(
      configured, [state] { return std::make_unique<GatherStream>(state); });
  publisher.start();
  CHECK(publisher.enqueue_image_group(group(84)));
  CHECK(publisher.enqueue_imu(imu(700)));
  auto invalid = imu(701);
  invalid.gyro_timestamp_ns = 0;
  CHECK(publisher.enqueue_imu(invalid));
  CHECK(publisher.enqueue_imu(imu(702)));
  CHECK(publisher.enqueue_imu(imu(703)));
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->allow_connect = true;
  }
  CHECK(publisher.drain_for(3s));
  publisher.stop();

  const auto metrics = publisher.metrics();
  CHECK(metrics.connections == 2);
  CHECK(metrics.reconnects >= 1);
  CHECK(metrics.transport_errors >= 1);
  CHECK(metrics.imu_samples_accepted == 4);
  CHECK(metrics.imu_samples_sent == 3);
  CHECK(metrics.imu_samples_encoding_dropped == 1);
  CHECK(metrics.socket_partial_writes == 1);
  CHECK(metrics.imu_encode_batch_attempts >= 3);
  CHECK(metrics.imu_encode_sample_attempts >= 6);
  CHECK(metrics.imu_send_batch_attempts >= 3);
  CHECK(metrics.imu_send_sample_attempts >= 5);

  std::vector<std::uint64_t> imu_sequences;
  std::vector<orbvi::usb::SessionEvent> sessions;
  const auto wire = flatten(state);
  orbvi::usb::StreamParser parser(
      [&](orbvi::usb::Message&& message) {
        if (message.header.type != orbvi::usb::MessageType::imu) return;
        orbvi::usb::ImuSample sample;
        std::string error;
        CHECK(orbvi::usb::decode_imu_payload(
            message.payload.data(), message.payload.size(), sample, error));
        imu_sequences.push_back(sample.sample_sequence);
      },
      orbvi::usb::ProtocolMode::v2,
      [&](const orbvi::usb::SessionEvent& event) {
        sessions.push_back(event);
      });
  parser.feed(wire.data(), wire.size());
  CHECK(sessions.size() == 2);
  CHECK(parser.sequence_errors() == 0);
  CHECK((imu_sequences == std::vector<std::uint64_t>{700, 702, 703}));
}

void test_record_mode_writes_each_complete_record_in_order() {
  auto state = std::make_shared<GatherState>();
  auto configured = options();
  configured.socket_write_mode = board::SocketWriteMode::record;
  board::AsyncPublisher publisher(
      configured, [state] { return std::make_unique<GatherStream>(state); });
  publisher.start();
  CHECK(publisher.enqueue_image_group(group(74)));
  CHECK(publisher.enqueue_imu(imu(210)));
  CHECK(publisher.enqueue_imu(imu(211)));
  CHECK(publisher.enqueue_imu(imu(212)));
  CHECK(publisher.enqueue_image_group(group(75)));
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->allow_connect = true;
  }
  CHECK(publisher.drain_for(3s));
  publisher.stop();

  const auto metrics = publisher.metrics();
  CHECK(metrics.image_groups_sent == 2);
  CHECK(metrics.imu_samples_sent == 3);
  // Restart delimiter + initial SESSION + 8 images + 3 IMU records.
  CHECK(metrics.socket_send_syscalls == 13);
  CHECK(metrics.socket_partial_writes == 0);
  CHECK(metrics.imu_encode_batch_attempts == 1);
  CHECK(metrics.imu_encode_sample_attempts == 3);
  CHECK(metrics.imu_send_batch_attempts == 1);
  CHECK(metrics.imu_send_sample_attempts == 3);
  check_imu_stage_metrics(metrics);
  const auto wire = flatten(state);
  CHECK(metrics.socket_bytes_sent == wire.size());
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    CHECK(state->gather_slice_sizes.empty());
    CHECK(state->record_write_sizes.size() == 13);
    CHECK(state->record_write_sizes.front() == 1);
    for (std::size_t index = 2; index < state->record_write_sizes.size();
         ++index) {
      CHECK(state->record_write_sizes[index] != 0);
    }
  }

  std::vector<orbvi::usb::Message> messages;
  std::size_t sessions = 0;
  orbvi::usb::StreamParser parser(
      [&](orbvi::usb::Message&& message) {
        messages.push_back(std::move(message));
      },
      orbvi::usb::ProtocolMode::v2,
      [&](const orbvi::usb::SessionEvent&) { ++sessions; });
  parser.feed(wire.data(), wire.size());
  CHECK(sessions == 1);
  CHECK(parser.sequence_errors() == 0);
  CHECK(messages.size() == 11);
  for (std::size_t index = 0; index < messages.size(); ++index) {
    CHECK(messages[index].header.sequence == index + 1U);
  }
  for (std::size_t index = 0; index < 4; ++index) {
    CHECK(messages[index].header.type == orbvi::usb::MessageType::image);
    CHECK(messages[index + 7].header.type == orbvi::usb::MessageType::image);
  }
  for (std::size_t index = 0; index < 3; ++index) {
    CHECK(messages[index + 4].header.type == orbvi::usb::MessageType::imu);
  }
}

void test_record_mode_imu_disconnect_commits_complete_prefix() {
  auto state = std::make_shared<GatherState>();
  // Writes 1/2 establish the delimiter/SESSION, 3..6 are the image group,
  // write 7 is the first IMU, and write 8 fails inside the second IMU.
  state->fail_record_call = 8;
  state->fail_record_partial_bytes = 7;
  auto configured = options();
  configured.socket_write_mode = board::SocketWriteMode::record;
  board::AsyncPublisher publisher(
      configured, [state] { return std::make_unique<GatherStream>(state); });
  publisher.start();
  CHECK(publisher.enqueue_image_group(group(78)));
  CHECK(publisher.enqueue_imu(imu(400)));
  CHECK(publisher.enqueue_imu(imu(401)));
  CHECK(publisher.enqueue_imu(imu(402)));
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->allow_connect = true;
  }
  CHECK(publisher.drain_for(3s));
  publisher.stop();

  const auto metrics = publisher.metrics();
  CHECK(metrics.connections == 2);
  CHECK(metrics.reconnects >= 1);
  CHECK(metrics.transport_errors >= 1);
  CHECK(metrics.image_groups_sent == 1);
  CHECK(metrics.imu_samples_accepted == 3);
  CHECK(metrics.imu_samples_sent == 3);
  CHECK(metrics.imu_samples_evicted == 0);
  CHECK(metrics.imu_samples_encoding_dropped == 0);
  CHECK(metrics.socket_partial_writes == 1);
  CHECK(metrics.imu_encode_batch_attempts >= 3);
  CHECK(metrics.imu_encode_sample_attempts >= 5);
  CHECK(metrics.imu_send_batch_attempts >= 3);
  CHECK(metrics.imu_send_sample_attempts >= 5);
  check_imu_stage_metrics(metrics);
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    CHECK(state->gather_slice_sizes.empty());
  }

  const auto wire = flatten(state);
  std::vector<std::uint64_t> imu_sequences;
  std::vector<orbvi::usb::SessionEvent> sessions;
  orbvi::usb::StreamParser parser(
      [&](orbvi::usb::Message&& message) {
        if (message.header.type != orbvi::usb::MessageType::imu) return;
        orbvi::usb::ImuSample sample;
        std::string error;
        CHECK(orbvi::usb::decode_imu_payload(
            message.payload.data(), message.payload.size(), sample, error));
        imu_sequences.push_back(sample.sample_sequence);
      },
      orbvi::usb::ProtocolMode::v2,
      [&](const orbvi::usb::SessionEvent& event) {
        sessions.push_back(event);
      });
  parser.feed(wire.data(), wire.size());
  CHECK(sessions.size() == 2);
  CHECK(parser.sequence_errors() == 0);
  CHECK((imu_sequences == std::vector<std::uint64_t>{400, 401, 402}));
}

void test_invalid_socket_write_mode_is_rejected() {
  auto configured = options();
  configured.socket_write_mode =
      static_cast<board::SocketWriteMode>(0xff);
  bool rejected = false;
  try {
    board::AsyncPublisher publisher(configured);
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  CHECK(rejected);
}

void test_invalid_socket_io_mode_is_rejected() {
  auto configured = options();
  configured.socket_io_mode = static_cast<board::SocketIoMode>(0xff);
  bool rejected = false;
  try {
    board::AsyncPublisher publisher(configured);
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  CHECK(rejected);
}

void test_image_gather_partial_disconnect_retries_whole_group() {
  auto state = std::make_shared<GatherState>();
  state->fail_gather_call = 1;
  state->fail_after_complete_slices = 1;
  state->fail_partial_bytes = 7;
  state->allow_connect = true;
  board::AsyncPublisher publisher(
      options(), [state] { return std::make_unique<GatherStream>(state); });
  publisher.start();
  CHECK(publisher.enqueue_image_group(group(76)));
  CHECK(publisher.drain_for(3s));
  publisher.stop();

  const auto metrics = publisher.metrics();
  CHECK(metrics.connections == 2);
  CHECK(metrics.reconnects >= 1);
  CHECK(metrics.transport_errors >= 1);
  CHECK(metrics.image_groups_sent == 1);
  CHECK(metrics.socket_partial_writes == 1);
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    CHECK(state->gather_slice_sizes.size() == 2);
    CHECK(state->gather_slice_sizes[0].size() == 4);
    CHECK(state->gather_slice_sizes[1].size() == 4);
  }

  const auto wire = flatten(state);
  orbvi::usb::ImageGroupAssembler assembler;
  std::optional<orbvi::usb::ImageGroup> completed_group;
  std::size_t image_messages = 0;
  std::size_t complete_groups = 0;
  std::vector<orbvi::usb::SessionEvent> sessions;
  orbvi::usb::StreamParser parser(
      [&](orbvi::usb::Message&& message) {
        if (message.header.type != orbvi::usb::MessageType::image) return;
        ++image_messages;
        std::string error;
        const auto result = assembler.accept_image(
            std::move(message), completed_group, error);
        if (result == orbvi::usb::ImageGroupAcceptResult::complete) {
          ++complete_groups;
        }
      },
      orbvi::usb::ProtocolMode::v2,
      [&](const orbvi::usb::SessionEvent& event) {
        sessions.push_back(event);
        assembler.reset_session(sessions.size(), 0x0f);
      });
  parser.feed(wire.data(), wire.size());
  CHECK(sessions.size() == 2);
  CHECK(image_messages == 5);
  CHECK(complete_groups == 1);
  CHECK(completed_group.has_value());
  CHECK(completed_group->group_id == 76);
  CHECK(completed_group->complete());
  CHECK(assembler.metrics().complete_groups == 1);
  CHECK(assembler.metrics().partial_groups_dropped == 1);
}

void test_imu_gather_disconnect_commits_only_complete_prefix() {
  auto state = std::make_shared<GatherState>();
  state->fail_gather_call = 2;
  state->fail_after_complete_slices = 1;
  state->fail_partial_bytes = 7;
  board::AsyncPublisher publisher(
      options(), [state] { return std::make_unique<GatherStream>(state); });
  publisher.start();
  CHECK(publisher.enqueue_image_group(group(77)));
  CHECK(publisher.enqueue_imu(imu(300)));
  CHECK(publisher.enqueue_imu(imu(301)));
  CHECK(publisher.enqueue_imu(imu(302)));
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->allow_connect = true;
  }
  CHECK(publisher.drain_for(3s));
  publisher.stop();

  const auto metrics = publisher.metrics();
  CHECK(metrics.connections == 2);
  CHECK(metrics.transport_errors >= 1);
  CHECK(metrics.image_groups_sent == 1);
  CHECK(metrics.imu_samples_accepted == 3);
  CHECK(metrics.imu_samples_sent == 3);
  CHECK(metrics.imu_samples_evicted == 0);
  CHECK(metrics.imu_samples_encoding_dropped == 0);
  CHECK(metrics.socket_partial_writes == 1);
  CHECK(metrics.imu_encode_batch_attempts >= 3);
  CHECK(metrics.imu_encode_sample_attempts >= 5);
  CHECK(metrics.imu_send_batch_attempts >= 3);
  CHECK(metrics.imu_send_sample_attempts >= 5);
  check_imu_stage_metrics(metrics);
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    CHECK(state->gather_slice_sizes.size() == 2);
    CHECK(state->gather_slice_sizes[0].size() == 4);
    CHECK(state->gather_slice_sizes[1].size() == 3);
  }

  const auto wire = flatten(state);
  std::vector<std::uint64_t> imu_sequences;
  std::vector<orbvi::usb::SessionEvent> sessions;
  orbvi::usb::StreamParser parser(
      [&](orbvi::usb::Message&& message) {
        if (message.header.type != orbvi::usb::MessageType::imu) return;
        orbvi::usb::ImuSample sample;
        std::string error;
        CHECK(orbvi::usb::decode_imu_payload(
            message.payload.data(), message.payload.size(), sample, error));
        imu_sequences.push_back(sample.sample_sequence);
      },
      orbvi::usb::ProtocolMode::v2,
      [&](const orbvi::usb::SessionEvent& event) { sessions.push_back(event); });
  parser.feed(wire.data(), wire.size());
  CHECK(sessions.size() == 2);
  CHECK(parser.sequence_errors() == 0);
  CHECK((imu_sequences == std::vector<std::uint64_t>{300, 301, 302}));
}

void test_record_mode_mid_record_restart_and_end_to_end_decode() {
  auto state = std::make_shared<FakeState>();
  state->fail_first_image = true;
  auto configured = options();
  configured.socket_write_mode = board::SocketWriteMode::record;
  board::AsyncPublisher publisher(
      configured, [state] { return std::make_unique<FakeStream>(state); });
  publisher.start();
  CHECK(publisher.enqueue_image_group(group(9)));
  CHECK(publisher.enqueue_imu(imu(77)));
  CHECK(publisher.drain_for(3s));
  publisher.stop();
  const auto metrics = publisher.metrics();
  CHECK(metrics.connections == 2);
  CHECK(metrics.reconnects >= 1);
  CHECK(metrics.transport_errors >= 1);
  CHECK(metrics.image_prepare_attempts >= 2);
  CHECK(metrics.image_groups_prepared >= 2);
  CHECK(metrics.image_frames_prepared >= 8);
  CHECK(metrics.image_input_bytes_prepared >= 128);
  CHECK(metrics.image_packed_bytes_prepared >= 80);
  CHECK(metrics.image_prepare_wall_nanoseconds > 0);
  CHECK(metrics.image_worker_nanoseconds > 0);
  CHECK(metrics.x5_frame_id_carriers_verified >= 8);
  CHECK(metrics.x5_frame_id_carriers_normalized == 0);
  CHECK(metrics.x5_frame_id_carrier_mismatches == 0);

  const auto wire = flatten(state);
  std::vector<orbvi::usb::Message> messages;
  std::vector<orbvi::usb::SessionEvent> sessions;
  orbvi::usb::StreamParser parser(
      [&](orbvi::usb::Message&& message) {
        messages.push_back(std::move(message));
      },
      orbvi::usb::ProtocolMode::v2,
      [&](const orbvi::usb::SessionEvent& event) { sessions.push_back(event); });
  // Exercise arbitrary USB transfer boundaries rather than feeding one blob.
  std::size_t offset = 0;
  std::size_t chunk = 1;
  while (offset < wire.size()) {
    const std::size_t count = std::min(chunk, wire.size() - offset);
    parser.feed(wire.data() + offset, count);
    offset += count;
    chunk = chunk == 37 ? 1 : chunk + 1;
  }
  CHECK(sessions.size() == 2);
  CHECK(sessions[0].changed && sessions[1].changed);
  CHECK(messages.size() == 5);
  for (std::size_t camera = 0; camera < 4; ++camera) {
    CHECK(messages[camera].header.type == orbvi::usb::MessageType::image);
    orbvi::usb::ImageDescriptor descriptor;
    std::string error;
    CHECK(orbvi::usb::decode_image_descriptor(
        messages[camera].payload.data(), messages[camera].payload.size(),
        descriptor, error));
    CHECK(descriptor.camera_id == camera);
    CHECK(descriptor.sync_group_id == 9);
    CHECK(descriptor.pixel_format ==
          orbvi::usb::PixelFormat::raw10_mipi_packed);
    CHECK(descriptor.stride == 5);
    CHECK(descriptor.data_size == 10);
  }
  CHECK(messages.back().header.type == orbvi::usb::MessageType::imu);
  orbvi::usb::ImuSample decoded_imu;
  std::string error;
  CHECK(orbvi::usb::decode_imu_payload(messages.back().payload.data(),
                                       messages.back().payload.size(),
                                       decoded_imu, error));
  CHECK(decoded_imu.sample_sequence == 77);
  CHECK(parser.malformed_headers() >= 1);  // the deliberately cut old image
}

void test_disconnect_discards_old_session_lookahead() {
  auto state = std::make_shared<FakeState>();
  state->fail_first_image = true;
  board::AsyncPublisher publisher(
      options(), [state] { return std::make_unique<FakeStream>(state); });
  publisher.start();
  CHECK(publisher.enqueue_image_group(group(72)));
  CHECK(publisher.enqueue_imu(imu(201)));
  CHECK(publisher.enqueue_image_group(group(73)));
  CHECK(publisher.drain_for(3s));
  publisher.stop();

  const auto metrics = publisher.metrics();
  CHECK(metrics.connections == 2);
  CHECK(metrics.image_groups_sent == 2);
  CHECK(metrics.imu_samples_sent == 1);
  CHECK(metrics.image_pipeline_jobs >= 2);
  CHECK(metrics.image_pipeline_stale_preparations >= 1);
  CHECK(metrics.image_prepare_attempts >= 4);

  const auto wire = flatten(state);
  std::vector<orbvi::usb::Message> messages;
  std::vector<orbvi::usb::SessionEvent> sessions;
  orbvi::usb::StreamParser parser(
      [&](orbvi::usb::Message&& message) {
        messages.push_back(std::move(message));
      },
      orbvi::usb::ProtocolMode::v2,
      [&](const orbvi::usb::SessionEvent& event) { sessions.push_back(event); });
  parser.feed(wire.data(), wire.size());
  CHECK(sessions.size() == 2);
  CHECK(messages.size() == 9);
  CHECK(parser.sequence_errors() == 0);
  for (std::size_t index = 0; index < messages.size(); ++index) {
    CHECK(messages[index].header.sequence == index + 1U);
  }
  for (std::size_t index = 0; index < 4; ++index) {
    orbvi::usb::ImageDescriptor descriptor;
    std::string error;
    CHECK(orbvi::usb::decode_image_descriptor(
        messages[index].payload.data(), messages[index].payload.size(),
        descriptor, error));
    CHECK(descriptor.sync_group_id == 72);
    CHECK(descriptor.camera_id == index);
    CHECK(orbvi::usb::decode_image_descriptor(
        messages[index + 5].payload.data(),
        messages[index + 5].payload.size(), descriptor, error));
    CHECK(descriptor.sync_group_id == 73);
    CHECK(descriptor.camera_id == index);
  }
  CHECK(messages[4].header.type == orbvi::usb::MessageType::imu);
}

void test_whole_group_queue_eviction() {
  auto state = std::make_shared<FakeState>();
  state->allow_connect = false;
  auto configured = options();
  board::AsyncPublisher publisher(
      configured, [state] { return std::make_unique<FakeStream>(state); });
  publisher.start();
  CHECK(publisher.enqueue_image_group(group(1)));
  CHECK(publisher.enqueue_image_group(group(2)));
  CHECK(publisher.enqueue_image_group(group(3)));
  CHECK(publisher.enqueue_image_group(group(4)));
  auto metrics = publisher.metrics();
  CHECK(metrics.image_groups_accepted == 4);
  CHECK(metrics.image_groups_evicted == 2);
  CHECK(metrics.image_frames_evicted == 8);
  CHECK(metrics.image_evicted_group_id_valid);
  CHECK(metrics.image_first_evicted_group_id == 1);
  CHECK(metrics.image_last_evicted_group_id == 2);
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->allow_connect = true;
  }
  CHECK(publisher.drain_for(3s));
  metrics = publisher.metrics();
  CHECK(metrics.image_groups_accepted ==
        metrics.image_groups_sent + metrics.image_groups_evicted +
            metrics.image_groups_encoding_dropped);
  publisher.stop();
}

void test_group_order_and_imu_between_complete_groups() {
  auto state = std::make_shared<FakeState>();
  state->allow_connect = false;
  board::AsyncPublisher publisher(
      options(), [state] { return std::make_unique<FakeStream>(state); });
  publisher.start();
  CHECK(publisher.enqueue_image_group(group(70)));
  CHECK(publisher.enqueue_imu(imu(200)));
  CHECK(publisher.enqueue_image_group(group(71)));
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->allow_connect = true;
  }
  CHECK(publisher.drain_for(3s));
  const auto pipeline_metrics = publisher.metrics();
  CHECK(pipeline_metrics.image_pipeline_jobs >= 1);
  CHECK(pipeline_metrics.image_send_attempts >= 2);
  CHECK(pipeline_metrics.image_sent_group_id_valid);
  CHECK(pipeline_metrics.image_first_sent_group_id == 70);
  CHECK(pipeline_metrics.image_last_sent_group_id == 71);
  CHECK(!pipeline_metrics.image_evicted_group_id_valid);
  CHECK(!pipeline_metrics.image_failed_group_id_valid);
  CHECK(!pipeline_metrics.image_preparation_error_valid);
  publisher.stop();

  const auto wire = flatten(state);
  std::vector<orbvi::usb::Message> messages;
  orbvi::usb::StreamParser parser(
      [&](orbvi::usb::Message&& message) {
        messages.push_back(std::move(message));
      },
      orbvi::usb::ProtocolMode::v2);
  parser.feed(wire.data(), wire.size());
  CHECK(messages.size() == 9);
  for (std::size_t index = 0; index < messages.size(); ++index) {
    CHECK(messages[index].header.sequence == index + 1U);
  }
  for (std::size_t camera = 0; camera < 4; ++camera) {
    orbvi::usb::ImageDescriptor descriptor;
    std::string error;
    CHECK(orbvi::usb::decode_image_descriptor(
        messages[camera].payload.data(), messages[camera].payload.size(),
        descriptor, error));
    CHECK(descriptor.camera_id == camera);
    CHECK(descriptor.sync_group_id == 70);
  }
  CHECK(messages[4].header.type == orbvi::usb::MessageType::imu);
  orbvi::usb::ImuSample sample;
  std::string error;
  CHECK(orbvi::usb::decode_imu_payload(
      messages[4].payload.data(), messages[4].payload.size(), sample, error));
  CHECK(sample.sample_sequence == 200);
  for (std::size_t camera = 0; camera < 4; ++camera) {
    orbvi::usb::ImageDescriptor descriptor;
    CHECK(orbvi::usb::decode_image_descriptor(
        messages[5 + camera].payload.data(),
        messages[5 + camera].payload.size(), descriptor, error));
    CHECK(descriptor.camera_id == camera);
    CHECK(descriptor.sync_group_id == 71);
  }
}

void test_encoding_drop_is_terminal_and_does_not_reconnect() {
  auto state = std::make_shared<FakeState>();
  auto configured = options();
  configured.image_queue_groups = 4;
  configured.image_queue_bytes = 8192;
  board::AsyncPublisher publisher(
      configured, [state] { return std::make_unique<FakeStream>(state); });
  publisher.start();

  auto invalid_group = group(20);
  // This passes the ownership/identity enqueue checks but fails deterministic
  // WireEncoder validation. Camera 0 and 1 are intentionally valid to prove
  // that pre-encoding is transactional and publishes no partial group.
  invalid_group.frames[2].pixel_format = board::RawPixelFormat::unknown;
  CHECK(publisher.enqueue_image_group(std::move(invalid_group)));
  CHECK(publisher.enqueue_image_group(group(21)));
  auto noncanonical_group = group(22);
  noncanonical_group.frames[3].pixels[3] |= 0x04U;
  CHECK(publisher.enqueue_image_group(std::move(noncanonical_group)));
  auto carrier_mismatch_group = group(23);
  carrier_mismatch_group.frames[3].pixels[0] ^= 1U;
  CHECK(publisher.enqueue_image_group(std::move(carrier_mismatch_group)));

  auto invalid_imu = imu(80);
  invalid_imu.accel_timestamp_ns = 0;
  CHECK(publisher.enqueue_imu(invalid_imu));
  CHECK(publisher.enqueue_imu(imu(81)));

  CHECK(publisher.drain_for(3s));
  const auto metrics = publisher.metrics();
  CHECK(metrics.connections == 1);
  CHECK(metrics.reconnects == 0);
  CHECK(metrics.encoding_errors == 4);
  CHECK(metrics.image_groups_accepted == 4);
  CHECK(metrics.image_groups_sent == 1);
  CHECK(metrics.image_groups_encoding_dropped == 3);
  CHECK(metrics.image_prepare_attempts == 4);
  CHECK(metrics.image_groups_prepared == 1);
  CHECK(metrics.image_frames_prepared == 4);
  CHECK(metrics.image_input_bytes_prepared == 64);
  CHECK(metrics.image_packed_bytes_prepared == 40);
  CHECK(metrics.image_wire_bytes_prepared > 40);
  CHECK(metrics.image_queue_groups_high_water >= 1);
  CHECK(metrics.image_sent_group_id_valid);
  CHECK(metrics.image_first_sent_group_id == 21);
  CHECK(metrics.image_last_sent_group_id == 21);
  CHECK(!metrics.image_evicted_group_id_valid);
  CHECK(metrics.image_failed_group_id_valid);
  CHECK(metrics.image_first_failed_group_id == 20);
  CHECK(metrics.image_last_failed_group_id == 23);
  CHECK(metrics.image_preparation_error_valid);
  CHECK(metrics.image_first_preparation_error ==
        "camera2: X5 frame-ID carrier packing requires RAW10_LE16_LSB input");
  CHECK(metrics.image_last_preparation_error ==
        "camera3: X5 frame-ID carrier mismatch at row=0 column=0: word=94 "
        "expected_uint16_frame_id=95 frame_id=95");
  CHECK(metrics.x5_frame_id_carriers_verified == 14);
  CHECK(metrics.x5_frame_id_carriers_normalized == 0);
  CHECK(metrics.x5_frame_id_carrier_mismatches == 1);
  CHECK(metrics.imu_samples_accepted == 2);
  CHECK(metrics.imu_samples_sent == 1);
  CHECK(metrics.imu_samples_encoding_dropped == 1);
  CHECK(metrics.imu_queue_samples_high_water >= 1);
  CHECK(metrics.imu_encode_batch_attempts >= 1);
  CHECK(metrics.imu_encode_sample_attempts >= 2);
  CHECK(metrics.imu_send_batch_attempts >= 1);
  CHECK(metrics.imu_send_sample_attempts >= 1);
  check_imu_stage_metrics(metrics);
  CHECK(metrics.image_groups_accepted ==
        metrics.image_groups_sent + metrics.image_groups_evicted +
            metrics.image_groups_encoding_dropped);
  CHECK(metrics.imu_samples_accepted ==
        metrics.imu_samples_sent + metrics.imu_samples_evicted +
            metrics.imu_samples_encoding_dropped);

  const auto wire = flatten(state);
  std::vector<orbvi::usb::Message> messages;
  orbvi::usb::StreamParser parser(
      [&](orbvi::usb::Message&& message) {
        messages.push_back(std::move(message));
      },
      orbvi::usb::ProtocolMode::v2);
  parser.feed(wire.data(), wire.size());
  CHECK(messages.size() == 5);  // one IMU plus one complete four-camera group
  for (std::size_t index = 0; index < messages.size(); ++index) {
    CHECK(messages[index].header.sequence == index + 1U);
    if (messages[index].header.type == orbvi::usb::MessageType::image) {
      orbvi::usb::ImageDescriptor descriptor;
      std::string error;
      CHECK(orbvi::usb::decode_image_descriptor(
          messages[index].payload.data(), messages[index].payload.size(),
          descriptor, error));
      CHECK(descriptor.sync_group_id == 21);
      CHECK(descriptor.pixel_format ==
            orbvi::usb::PixelFormat::raw10_mipi_packed);
    }
  }
  publisher.stop();
}

void test_drain_timeout_then_completion() {
  auto state = std::make_shared<FakeState>();
  state->allow_connect = false;
  board::AsyncPublisher publisher(
      options(), [state] { return std::make_unique<FakeStream>(state); });
  publisher.start();
  CHECK(publisher.enqueue_image_group(group(30)));
  CHECK(!publisher.drain_for(10ms));
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->allow_connect = true;
  }
  CHECK(publisher.drain_for(3s));
  publisher.stop();
}

void test_drain_cancellation_is_prompt_and_normal_drain_still_completes() {
  auto state = std::make_shared<FakeState>();
  state->allow_connect = false;
  board::AsyncPublisher publisher(
      options(), [state] { return std::make_unique<FakeStream>(state); });
  publisher.start();
  CHECK(publisher.enqueue_image_group(group(31)));

  std::atomic<bool> cancel_requested{false};
  std::thread canceler([&cancel_requested] {
    std::this_thread::sleep_for(40ms);
    cancel_requested.store(true);
  });
  const auto started = std::chrono::steady_clock::now();
  CHECK(!publisher.drain_for(
      3s, [&cancel_requested] { return cancel_requested.load(); }));
  const auto elapsed = std::chrono::steady_clock::now() - started;
  canceler.join();
  CHECK(elapsed < 500ms);

  {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->allow_connect = true;
  }
  CHECK(publisher.drain_for(3s));
  const auto metrics = publisher.metrics();
  CHECK(metrics.image_groups_sent == 1);
  CHECK(metrics.image_sent_group_id_valid);
  CHECK(metrics.image_first_sent_group_id == 31);
  CHECK(metrics.image_last_sent_group_id == 31);
  publisher.stop();
}

void test_post_send_hold_keeps_stream_open_and_writer_quiescent() {
  auto state = std::make_shared<FakeState>();
  auto configured = options();
  configured.session_interval = 2ms;
  board::AsyncPublisher publisher(
      configured, [state] { return std::make_unique<FakeStream>(state); });
  publisher.start();
  CHECK(publisher.enqueue_image_group(group(35)));
  CHECK(publisher.drain_for(3s));

  CHECK(publisher.post_send_hold_for(30ms, 500ms));
  const auto held_wire = flatten(state);
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    CHECK(state->close_calls == 0);
  }
  CHECK(!publisher.enqueue_image_group(group(36)));
  CHECK(!publisher.enqueue_imu(imu(92)));
  std::this_thread::sleep_for(20ms);
  CHECK(flatten(state) == held_wire);

  auto metrics = publisher.metrics();
  CHECK(metrics.post_send_hold_attempts == 1);
  CHECK(metrics.post_send_holds_completed == 1);
  CHECK(metrics.post_send_hold_failures == 0);
  CHECK(metrics.post_send_hold_nanoseconds > 0);
  publisher.stop();
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    CHECK(state->close_calls == 1);
  }
}

void test_periodic_session_stage_metrics_are_consistent() {
  auto state = std::make_shared<FakeState>();
  auto configured = options();
  configured.session_interval = 2ms;
  board::AsyncPublisher publisher(
      configured, [state] { return std::make_unique<FakeStream>(state); });
  publisher.start();

  const auto deadline = std::chrono::steady_clock::now() + 500ms;
  while (publisher.metrics().sessions_sent < 2 &&
         std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(1ms);
  }
  CHECK(publisher.metrics().sessions_sent >= 2);
  CHECK(publisher.post_send_hold_for(10ms, 500ms));
  const auto metrics = publisher.metrics();
  CHECK(metrics.periodic_session_encode_attempts >= 1);
  CHECK(metrics.periodic_session_send_attempts ==
        metrics.periodic_session_encode_attempts);
  CHECK(metrics.sessions_sent ==
        metrics.periodic_session_send_attempts + 1U);
  CHECK(metrics.periodic_session_encode_max_nanoseconds <=
        metrics.periodic_session_encode_wall_nanoseconds);
  CHECK(metrics.periodic_session_send_max_nanoseconds <=
        metrics.periodic_session_send_wall_nanoseconds);
  publisher.stop();
}

void test_post_send_hold_aborts_on_transport_failure() {
  auto state = std::make_shared<FakeState>();
  state->allow_connect = false;
  board::AsyncPublisher publisher(
      options(), [state] { return std::make_unique<FakeStream>(state); });
  publisher.start();
  CHECK(publisher.drain_for(10ms));
  CHECK(!publisher.post_send_hold_for(30ms, 500ms));
  const auto metrics = publisher.metrics();
  CHECK(metrics.post_send_hold_attempts == 1);
  CHECK(metrics.post_send_holds_completed == 0);
  CHECK(metrics.post_send_hold_failures == 1);
  CHECK(metrics.transport_errors >= 1);
  publisher.stop();
}

void test_stop_accounts_for_whole_queued_groups() {
  auto state = std::make_shared<FakeState>();
  state->allow_connect = false;
  board::AsyncPublisher publisher(
      options(), [state] { return std::make_unique<FakeStream>(state); });
  publisher.start();
  CHECK(publisher.enqueue_image_group(group(40)));
  CHECK(publisher.enqueue_image_group(group(41)));
  CHECK(publisher.enqueue_imu(imu(90)));
  CHECK(publisher.enqueue_imu(imu(91)));
  publisher.stop();

  const auto metrics = publisher.metrics();
  CHECK(metrics.image_groups_accepted == 2);
  CHECK(metrics.image_groups_sent == 0);
  CHECK(metrics.image_groups_shutdown_dropped == 2);
  CHECK(metrics.image_frames_shutdown_dropped == 8);
  CHECK(metrics.image_bytes_shutdown_dropped == 128);
  CHECK(metrics.imu_samples_accepted == 2);
  CHECK(metrics.imu_samples_sent == 0);
  CHECK(metrics.imu_samples_shutdown_dropped == 2);
}

void test_stop_accounts_for_inflight_partial_group() {
  auto state = std::make_shared<FakeState>();
  state->block_first_image = true;
  board::AsyncPublisher publisher(
      options(), [state] { return std::make_unique<FakeStream>(state); });
  publisher.start();
  CHECK(publisher.enqueue_image_group(group(50)));
  CHECK(publisher.enqueue_image_group(group(51)));
  {
    std::unique_lock<std::mutex> lock(state->mutex);
    CHECK(state->changed.wait_for(lock, 3s,
                                  [&] { return state->image_write_entered; }));
  }
  CHECK(publisher.metrics().image_pipeline_jobs >= 1);

  std::thread release_writer([state] {
    std::this_thread::sleep_for(20ms);
    {
      std::lock_guard<std::mutex> lock(state->mutex);
      state->release_image_write = true;
    }
    state->changed.notify_all();
  });
  publisher.stop();
  release_writer.join();

  const auto metrics = publisher.metrics();
  CHECK(metrics.image_groups_accepted == 2);
  // A gather already in progress is not canceled in the middle of a record
  // set.  It completed the full first group after stop was requested; the
  // prepared look-ahead group remains a whole-group shutdown drop.
  CHECK(metrics.image_groups_sent == 1);
  CHECK(metrics.image_groups_shutdown_dropped == 1);
  CHECK(metrics.image_frames_shutdown_dropped == 4);
  CHECK(metrics.image_bytes_shutdown_dropped == 64);
}

void test_generation_exception_is_fatal_without_retry() {
  auto state = std::make_shared<FakeState>();
  std::atomic<unsigned> factory_calls{0};
  std::atomic<unsigned> generation_calls{0};
  auto configured = options();
  configured.next_generation = [&generation_calls]() -> std::uint64_t {
    ++generation_calls;
    throw std::runtime_error("synthetic generation allocation failure");
  };
  board::AsyncPublisher publisher(
      configured, [&factory_calls, state] {
        ++factory_calls;
        return std::make_unique<FakeStream>(state);
      });
  publisher.start();

  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (publisher.metrics().fatal_errors == 0 &&
         std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(1ms);
  }
  auto metrics = publisher.metrics();
  CHECK(metrics.fatal_errors == 1);
  CHECK(metrics.encoding_errors == 1);
  CHECK(metrics.transport_errors == 0);
  CHECK(factory_calls.load() == 1);
  CHECK(generation_calls.load() == 1);
  CHECK(publisher.last_error().find("synthetic generation allocation failure") !=
        std::string::npos);
  CHECK(!publisher.enqueue_image_group(group(60)));
  CHECK(!publisher.enqueue_imu(imu(100)));
  CHECK(!publisher.drain_for(10ms));

  // A fatal setup error must leave no reconnect timer or worker loop behind.
  std::this_thread::sleep_for(20ms);
  CHECK(factory_calls.load() == 1);
  CHECK(generation_calls.load() == 1);
  const auto stop_started = std::chrono::steady_clock::now();
  publisher.stop();
  CHECK(std::chrono::steady_clock::now() - stop_started < 1s);
  metrics = publisher.metrics();
  CHECK(metrics.fatal_errors == 1);
  CHECK(metrics.reconnects == 0);
  CHECK(metrics.image_groups_accepted == 0);
  CHECK(metrics.imu_samples_accepted == 0);
  CHECK(!metrics.image_sent_group_id_valid);
  CHECK(!metrics.image_evicted_group_id_valid);
  CHECK(!metrics.image_failed_group_id_valid);
  CHECK(!metrics.image_preparation_error_valid);
}

}  // namespace

void test_management_reply_during_image_lookahead() {
  using namespace orbvi::usb;
  auto state = std::make_shared<FakeState>();
  state->block_first_image = true;
  std::atomic<bool> ready{false};
  auto config = options();
  config.next_control_reply = [&] {
    if (!ready.exchange(false)) return std::vector<std::uint8_t>{};
    ControlResponse response;
    response.opcode = ControlOpcode::get_parameters;
    response.request_id = 123; response.status = ControlStatus::accepted;
    return encode_device_reply(response, encode_parameter_snapshot({}));
  };
  board::AsyncPublisher publisher(config, [state] { return std::make_unique<FakeStream>(state); });
  publisher.start();
  CHECK(publisher.enqueue_image_group(group(1)));
  {
    std::unique_lock<std::mutex> lock(state->mutex);
    CHECK(state->changed.wait_for(lock, 3s, [&] { return state->image_write_entered; }));
  }
  CHECK(publisher.enqueue_image_group(group(2)));
  CHECK(publisher.enqueue_image_group(group(3)));
  CHECK(publisher.enqueue_imu(imu(1)));
  ready.store(true);
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->release_image_write = true;
  }
  state->changed.notify_all();
  CHECK(publisher.drain_for(3s));
  publisher.stop();
  CHECK(publisher.metrics().fatal_errors == 0);
  unsigned commands = 0, images = 0;
  StreamParser parser([&](Message&& m) {
    if (m.header.type == MessageType::image) ++images;
    if (m.header.type == MessageType::command) {
      ++commands;
      ControlResponse response; std::vector<std::uint8_t> body; std::string error;
      CHECK(decode_device_reply(m.payload.data(), m.payload.size(), response, body, error));
      CHECK(response.request_id == 123);
    }
  }, ProtocolMode::v2);
  const auto wire = flatten(state);
  parser.feed(wire.data(), wire.size());
  CHECK(images == 12 && commands == 1);
  CHECK(parser.sequence_errors() == 0 && parser.sequence_gaps() == 0);
  CHECK(parser.checksum_errors() == 0 && parser.malformed_headers() == 0);
}

void test_imu_v3_burst_rebinds_boot_metadata_to_transport_session() {
  using namespace orbvi::usb;
  auto state = std::make_shared<GatherState>();
  auto config = options();
  config.session.capabilities |= board::kCapabilityTimeMetadata;
  config.session.imu_payload_version = 3;
  board::AsyncPublisher publisher(config, [state] { return std::make_unique<GatherStream>(state); });
  publisher.start();
  // Hold the connection until the image and IMU queues are populated. The
  // first group is then prepared before the pending IMU burst is encoded;
  // none of these samples can slip through the standalone send_imu path.
  CHECK(publisher.enqueue_image_group(group(74)));
  for (std::uint64_t sequence = 210; sequence != 213; ++sequence) {
    auto sample = imu(sequence);
    sample.time_sync = make_unsynchronized_time_metadata(
        TimestampClockDomain::board_monotonic,
        static_cast<std::uint64_t>(sample.accel_timestamp_ns), config.session.boot_id);
    // The mapper supplies the boot ID, not the random transport SID. Keep a
    // complete valid board-clock mapping, as in the physical-board samples.
    sample.time_sync.state = TimeSyncState::board_clock;
    sample.time_sync.source = TimeSource::system_clock;
    sample.time_sync.flags = kTimeSensorMappingValid;
    sample.time_sync.synchronized_timestamp_ns = 1700000000000000000ULL +
        static_cast<std::uint64_t>(sample.accel_timestamp_ns);
    sample.time_sync.sync_generation = 3;
    CHECK(valid_time_sync_metadata(sample.time_sync));
    CHECK(publisher.enqueue_imu(std::move(sample)));
  }
  CHECK(publisher.enqueue_image_group(group(75)));
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->allow_connect = true;
  }
  const bool drained = publisher.drain_for(3s);
  publisher.stop();
  const auto metrics = publisher.metrics();
  if (metrics.imu_samples_encoding_dropped)
    std::cerr << "IMU v3 burst dropped=" << metrics.imu_samples_encoding_dropped
              << " reason=" << publisher.last_error() << '\n';
  CHECK(metrics.imu_samples_encoding_dropped == 0);
  CHECK(drained);
  CHECK(metrics.encoding_errors == 0 && metrics.transport_errors == 0);
  CHECK(metrics.image_groups_sent == 2 && metrics.imu_samples_sent == 3);
  CHECK(metrics.imu_encode_batch_attempts == 1 && metrics.imu_encode_sample_attempts == 3);
  CHECK(metrics.imu_send_batch_attempts == 1 && metrics.imu_send_sample_attempts == 3);
  unsigned images = 0, samples = 0;
  std::vector<MessageType> order;
  StreamParser parser([&](Message&& message) {
    order.push_back(message.header.type);
    if (message.header.type == MessageType::image) { ++images; return; }
    CHECK(message.header.type == MessageType::imu);
    ImuSample sample;
    std::string error;
    CHECK(decode_imu_payload(message.payload.data(), message.payload.size(), sample, error));
    CHECK(sample.sample_sequence == 210 + samples);
    CHECK(sample.crc_valid);
    CHECK(sample.time_sync.session_id == message.header.session_id.bytes);
    CHECK(sample.time_sync.session_id != config.session.boot_id);
    CHECK(sample.time_sync.raw_timestamp_ns == message.header.timestamp_ns);
    CHECK(sample.time_sync.synchronized_timestamp_ns ==
          1700000000000000000ULL + message.header.timestamp_ns);
    CHECK(sample.time_sync.sync_generation == 3);
    CHECK(sample.time_sync.state == TimeSyncState::board_clock);
    CHECK(sample.time_sync.flags == kTimeSensorMappingValid);
    ++samples;
  }, ProtocolMode::v2);
  const auto wire = flatten(state);
  parser.feed(wire.data(), wire.size());
  CHECK(images == 8 && samples == 3);
  CHECK((order == std::vector<MessageType>{MessageType::image, MessageType::image,
      MessageType::image, MessageType::image, MessageType::imu, MessageType::imu,
      MessageType::imu, MessageType::image, MessageType::image, MessageType::image, MessageType::image}));
  CHECK(parser.sequence_errors() == 0 && parser.sequence_gaps() == 0);
  CHECK(parser.checksum_errors() == 0 && parser.malformed_headers() == 0 &&
        parser.inactive_session_records() == 0);
  std::cout << "PASS: IMU v3 image-following burst binds boot metadata to active session; zero encoding drops\n";
}

int main() {
  test_imu_v3_burst_rebinds_boot_metadata_to_transport_session();
  test_management_reply_during_image_lookahead();
  test_write_many_default_fallback_is_byte_exact_and_prevalidates();
  test_image_and_imu_records_use_ordered_gather_writes();
  test_imu_only_session_accepts_an_empty_camera_mask();
  test_reused_imu_burst_buffers_cover_boundary_sizes();
  test_invalid_middle_imu_compacts_reused_batch_without_sequence_gap();
  test_reused_imu_slices_do_not_leak_a_large_batch_tail();
  test_invalid_middle_then_partial_disconnect_reencodes_only_suffix();
  test_record_mode_writes_each_complete_record_in_order();
  test_record_mode_imu_disconnect_commits_complete_prefix();
  test_invalid_socket_write_mode_is_rejected();
  test_invalid_socket_io_mode_is_rejected();
  test_image_gather_partial_disconnect_retries_whole_group();
  test_imu_gather_disconnect_commits_only_complete_prefix();
  test_record_mode_mid_record_restart_and_end_to_end_decode();
  test_whole_group_queue_eviction();
  test_group_order_and_imu_between_complete_groups();
  test_disconnect_discards_old_session_lookahead();
  test_encoding_drop_is_terminal_and_does_not_reconnect();
  test_drain_timeout_then_completion();
  test_drain_cancellation_is_prompt_and_normal_drain_still_completes();
  test_post_send_hold_keeps_stream_open_and_writer_quiescent();
  test_periodic_session_stage_metrics_are_consistent();
  test_post_send_hold_aborts_on_transport_failure();
  test_stop_accounts_for_whole_queued_groups();
  test_stop_accounts_for_inflight_partial_group();
  test_generation_exception_is_fatal_without_retry();
  return 0;
}
