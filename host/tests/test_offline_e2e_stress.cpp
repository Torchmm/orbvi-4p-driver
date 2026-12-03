#include "orbvi_usb/board/types.hpp"
#include "orbvi_usb/board/wire_encoder.hpp"
#include "orbvi_usb/image_group_queue.hpp"
#include "orbvi_usb/stream_parser.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace board = orbvi::usb::board;

namespace {

constexpr std::uint32_t kWidth = 1088;
constexpr std::uint32_t kHeight = 1280;
constexpr std::uint32_t kStride = 2176;
constexpr std::size_t kFrameBytes =
    static_cast<std::size_t>(kStride) * kHeight;
constexpr std::size_t kCameras = 4;
constexpr std::size_t kImuPerGroup = 8;
constexpr std::size_t kDefaultPostRestartGroups = 3;
constexpr std::size_t kMaximumPostRestartGroups = 12;
constexpr std::size_t kDecodedGroupBytes =
    kCameras * (orbvi::usb::kWireHeaderV2Size +
                orbvi::usb::kImageDescriptorV1Size + kFrameBytes);

static_assert(kFrameBytes == 2785280U, "unexpected 1088x1280 RAW10 size");

void check(bool value, const char* expression, int line) {
  if (!value) {
    throw std::runtime_error("check failed at line " + std::to_string(line) +
                             ": " + expression);
  }
}

#define CHECK(expression) check(static_cast<bool>(expression), #expression, __LINE__)

std::size_t configured_group_count() {
  const char* text = std::getenv("ORBVI_E2E_GROUPS");
  if (!text || !*text) return kDefaultPostRestartGroups;
  char* end = nullptr;
  const unsigned long value = std::strtoul(text, &end, 10);
  if (!end || *end || value == 0 || value > kMaximumPostRestartGroups) {
    throw std::runtime_error(
        "ORBVI_E2E_GROUPS must be in the range 1..12");
  }
  return static_cast<std::size_t>(value);
}

std::array<std::uint8_t, 16> make_id(std::uint8_t base) {
  std::array<std::uint8_t, 16> result{};
  for (std::size_t index = 0; index < result.size(); ++index) {
    result[index] = static_cast<std::uint8_t>(base + index);
  }
  return result;
}

board::SessionMetadata session_metadata(std::uint64_t generation,
                                        std::uint8_t boot_base) {
  board::SessionMetadata result;
  result.capabilities =
      board::kCapabilityImage | board::kCapabilityImu |
      board::kCapabilityFourCameraFsync |
      board::kCapabilityPeriodicSession;
  result.generation = generation;
  result.boot_id = make_id(boot_base);
  result.producer_start_monotonic_ns = 1000000000ULL + generation * 1000000ULL;
  result.group_tolerance_ns = 100000;
  result.camera_mask = 0x0f;
  result.maximum_payload_size = orbvi::usb::kMaxPayloadSize;
  result.image_payload_version = 1;
  result.imu_payload_version = 2;
  return result;
}

std::uint16_t expected_pixel(std::uint32_t group_id, std::uint32_t camera_id,
                             std::uint32_t x, std::uint32_t y) {
  return static_cast<std::uint16_t>(
      (group_id * 97U + camera_id * 211U + x * 3U + y * 5U) & 0x3ffU);
}

std::uint64_t expected_sensor_timestamp(std::uint32_t group_id,
                                        std::uint32_t camera_id) {
  return 5000000000ULL +
         static_cast<std::uint64_t>(group_id) * 33333333ULL +
         static_cast<std::uint64_t>(camera_id) * 20000ULL;
}

std::uint64_t expected_system_timestamp(std::uint32_t group_id,
                                        std::uint32_t camera_id) {
  return 8000000000ULL +
         static_cast<std::uint64_t>(group_id) * 33333333ULL +
         static_cast<std::uint64_t>(camera_id) * 25000ULL;
}

board::OwnedRawFrame make_frame(std::uint32_t group_id,
                                std::uint32_t camera_id) {
  board::OwnedRawFrame result;
  result.camera_id = camera_id;
  result.frame_id = group_id * 100U + camera_id;
  result.width = kWidth;
  result.height = kHeight;
  result.stride = kStride;
  result.pixel_format = board::RawPixelFormat::raw10_le16_lsb;
  result.color_filter = board::RawColorFilter::mono;
  result.sensor_timestamp_ns = expected_sensor_timestamp(group_id, camera_id);
  result.system_timestamp_ns = expected_system_timestamp(group_id, camera_id);
  result.pixels.resize(kFrameBytes);
  for (std::uint32_t y = 0; y < kHeight; ++y) {
    for (std::uint32_t x = 0; x < kWidth; ++x) {
      const std::uint16_t value = expected_pixel(group_id, camera_id, x, y);
      const std::size_t offset =
          static_cast<std::size_t>(y) * kStride +
          static_cast<std::size_t>(x) * 2U;
      result.pixels[offset] = static_cast<std::uint8_t>(value);
      result.pixels[offset + 1U] = static_cast<std::uint8_t>(value >> 8U);
    }
  }
  return result;
}

board::ImuSample make_imu(std::uint64_t sequence, std::uint32_t group_id) {
  board::ImuSample result;
  result.sample_sequence = sequence;
  const float base = static_cast<float>(sequence % 1000U) * 0.001F;
  result.accel_mps2 = {base + 1.0F, base + 2.0F, base + 3.0F};
  result.gyro_radps = {base + 4.0F, base + 5.0F, base + 6.0F};
  result.temperature_c = 24.0F + static_cast<float>(sequence % 10U) * 0.1F;
  result.accel_timestamp_ns =
      12000000000LL + static_cast<std::int64_t>(sequence) * 1000000LL;
  result.gyro_timestamp_ns = result.accel_timestamp_ns + 250;
  result.fsync_valid = true;
  result.fsync_timestamp_ns = result.accel_timestamp_ns - 500;
  result.sensor_timestamp_ticks = sequence * 32U;
  result.fsync_sequence = group_id;
  result.fsync_generation = 9;
  result.fsync_delta_ticks = 7;
  result.fsync_event = 1;
  return result;
}

struct ExpectedFrame {
  std::uint32_t frame_id = 0;
  std::uint64_t sensor_timestamp_ns = 0;
  std::uint64_t system_timestamp_ns = 0;
};

using ExpectedGroup = std::array<ExpectedFrame, kCameras>;

ExpectedGroup expected_group(std::uint32_t group_id) {
  ExpectedGroup result{};
  for (std::uint32_t camera = 0; camera < kCameras; ++camera) {
    result[camera] = ExpectedFrame{
        group_id * 100U + camera,
        expected_sensor_timestamp(group_id, camera),
        expected_system_timestamp(group_id, camera)};
  }
  return result;
}

std::uint16_t load_le16(const std::uint8_t* data) {
  return static_cast<std::uint16_t>(data[0]) |
         static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[1]) << 8U);
}

class Harness {
 public:
  Harness()
      : queue_(2, kDecodedGroupBytes * 2U),
        parser_(
            [this](orbvi::usb::Message&& message) {
              on_message(std::move(message));
            },
            orbvi::usb::ProtocolMode::v2,
            [this](const orbvi::usb::SessionEvent& event) {
              on_session(event);
            }) {}

  orbvi::usb::StreamParser& parser() noexcept { return parser_; }

  void expect_group(std::uint32_t group_id) {
    expected_groups_.emplace(group_id, expected_group(group_id));
  }

  void expect_imu(board::ImuSample sample) {
    expected_imus_.emplace(sample.sample_sequence, std::move(sample));
  }

  void verify_final(std::size_t post_restart_groups) {
    CHECK(session_events_ == 2);
    CHECK(parser_.session_changes() == 2);
    CHECK(parser_.checksum_errors() == 0);
    CHECK(parser_.inactive_session_records() == 0);
    CHECK(parser_.sequence_errors() == 0);
    CHECK(parser_.sequence_gaps() == 0);
    CHECK(parser_.malformed_headers() >= 1);
    CHECK(assembler_.metrics().partial_groups_dropped >= 1);
    CHECK(assembler_.metrics().complete_groups == post_restart_groups + 1U);
    CHECK(groups_validated_ == post_restart_groups + 1U);
    CHECK(groups_popped_ == post_restart_groups);
    CHECK(cleared_groups_ == 1);
    CHECK(cleared_frames_ == 4);
    CHECK(queue_.size() == 0);
    CHECK(queue_.bytes() == 0);
    CHECK(images_validated_ == (post_restart_groups + 1U) * kCameras);
    CHECK(imus_validated_ == (post_restart_groups + 1U) * kImuPerGroup);
    CHECK(expected_groups_.empty());
    CHECK(expected_imus_.empty());
  }

  [[nodiscard]] std::size_t groups_validated() const noexcept {
    return groups_validated_;
  }
  [[nodiscard]] std::size_t images_validated() const noexcept {
    return images_validated_;
  }
  [[nodiscard]] std::size_t imus_validated() const noexcept {
    return imus_validated_;
  }

 private:
  void on_session(const orbvi::usb::SessionEvent& event) {
    ++session_events_;
    CHECK(event.changed);
    CHECK(event.info.camera_mask == 0x0fU);
    CHECK(event.info.image_payload_version == 1);
    CHECK(event.info.imu_payload_version == 2);
    if (local_session_generation_ != 0) {
      const auto cleared = queue_.clear_for_new_session();
      cleared_groups_ += cleared.groups;
      cleared_frames_ += cleared.frames;
    }
    ++local_session_generation_;
    active_session_id_ = event.session_id;
    assembler_.reset_session(local_session_generation_, event.info.camera_mask);
  }

  void on_message(orbvi::usb::Message&& message) {
    CHECK(message.header.version == orbvi::usb::kProtocolVersionV2);
    CHECK(message.header.session_id == active_session_id_);
    CHECK(message.header.payload_crc32 == orbvi::usb::crc32_iso_hdlc(
                                              message.payload.data(),
                                              message.payload.size()));
    if (message.header.type == orbvi::usb::MessageType::image) {
      std::optional<orbvi::usb::ImageGroup> complete;
      std::string error;
      const auto result =
          assembler_.accept_image(std::move(message), complete, error);
      CHECK(result != orbvi::usb::ImageGroupAcceptResult::rejected);
      if (!complete) return;
      if (hold_first_group_) {
        validate_group(*complete);
        const auto pushed = queue_.push(std::move(*complete));
        CHECK(pushed.accepted());
        hold_first_group_ = false;
        return;
      }
      const auto pushed = queue_.push(std::move(*complete));
      CHECK(pushed.accepted());
      orbvi::usb::ImageGroup popped;
      CHECK(queue_.try_pop(popped));
      validate_group(popped);
      ++groups_popped_;
      return;
    }
    CHECK(message.header.type == orbvi::usb::MessageType::imu);
    validate_imu(message);
  }

  void validate_group(const orbvi::usb::ImageGroup& group) {
    CHECK(group.complete());
    CHECK(group.session_id == active_session_id_);
    CHECK(group.session_generation == local_session_generation_);
    CHECK(group.wire_bytes == kDecodedGroupBytes);
    const auto expected_it = expected_groups_.find(group.group_id);
    CHECK(expected_it != expected_groups_.end());
    std::uint32_t bad_camera = 4;
    CHECK(orbvi::usb::validate_image_group_data_crc(group, bad_camera));
    CHECK(bad_camera == 4);
    for (std::size_t camera = 0; camera < kCameras; ++camera) {
      const auto& frame = group.frames[camera];
      const auto& descriptor = frame.descriptor;
      const auto& message = frame.message;
      const auto& expected = expected_it->second[camera];
      CHECK(descriptor.camera_id == camera);
      CHECK(descriptor.frame_id == expected.frame_id);
      CHECK(descriptor.sync_group_id == group.group_id);
      CHECK(descriptor.width == kWidth);
      CHECK(descriptor.height == kHeight);
      CHECK(descriptor.stride == kStride);
      CHECK(descriptor.pixel_format == orbvi::usb::PixelFormat::raw10_le16);
      CHECK(descriptor.data_size == kFrameBytes);
      CHECK(descriptor.system_timestamp_ns == expected.system_timestamp_ns);
      CHECK(message.header.timestamp_ns == expected.sensor_timestamp_ns);
      CHECK(message.header.payload_crc32 == orbvi::usb::crc32_iso_hdlc(
                                                message.payload.data(),
                                                message.payload.size()));
      std::array<std::uint8_t, orbvi::usb::kImageDescriptorV1Size>
          descriptor_copy{};
      std::copy_n(message.payload.data(), descriptor_copy.size(),
                  descriptor_copy.begin());
      std::fill(descriptor_copy.begin() + 52, descriptor_copy.begin() + 56, 0);
      CHECK(descriptor.descriptor_crc32 == orbvi::usb::crc32_iso_hdlc(
                                                   descriptor_copy.data(),
                                                   descriptor_copy.size()));
      const auto* pixels =
          message.payload.data() + orbvi::usb::kImageDescriptorV1Size;
      CHECK(descriptor.data_crc32 == orbvi::usb::crc32_iso_hdlc(
                                             pixels, descriptor.data_size));
      constexpr std::array<std::array<std::uint32_t, 2>, 4> probes{{
          {{0, 0}}, {{kWidth - 1U, 0}}, {{0, kHeight - 1U}},
          {{kWidth / 2U, kHeight / 2U}},
      }};
      for (const auto& probe : probes) {
        const std::uint32_t x = probe[0];
        const std::uint32_t y = probe[1];
        const std::size_t offset =
            static_cast<std::size_t>(y) * kStride +
            static_cast<std::size_t>(x) * 2U;
        CHECK(load_le16(pixels + offset) ==
              expected_pixel(group.group_id, static_cast<std::uint32_t>(camera),
                             x, y));
      }
    }
    expected_groups_.erase(expected_it);
    ++groups_validated_;
    images_validated_ += kCameras;
  }

  void validate_imu(const orbvi::usb::Message& message) {
    orbvi::usb::ImuSample decoded;
    std::string error;
    CHECK(orbvi::usb::decode_imu_payload(message.payload.data(),
                                         message.payload.size(), decoded,
                                         error));
    const auto expected_it = expected_imus_.find(decoded.sample_sequence);
    CHECK(expected_it != expected_imus_.end());
    const auto& expected = expected_it->second;
    CHECK(decoded.payload_version == 2);
    CHECK(decoded.crc_valid);
    CHECK(decoded.accel_mps2 == expected.accel_mps2);
    CHECK(decoded.gyro_radps == expected.gyro_radps);
    CHECK(decoded.temperature_c == expected.temperature_c);
    CHECK(decoded.accel_timestamp_ns == expected.accel_timestamp_ns);
    CHECK(decoded.gyro_timestamp_ns == expected.gyro_timestamp_ns);
    CHECK(decoded.fsync_timestamp_ns == expected.fsync_timestamp_ns);
    CHECK(decoded.sensor_timestamp_ticks == expected.sensor_timestamp_ticks);
    CHECK(decoded.fsync_sequence == expected.fsync_sequence);
    CHECK(decoded.fsync_generation == expected.fsync_generation);
    CHECK(decoded.fsync_delta_ticks == expected.fsync_delta_ticks);
    CHECK(decoded.fsync_event == expected.fsync_event);
    CHECK(message.header.timestamp_ns ==
          static_cast<std::uint64_t>(std::min(expected.accel_timestamp_ns,
                                              expected.gyro_timestamp_ns)));
    expected_imus_.erase(expected_it);
    ++imus_validated_;
  }

  orbvi::usb::ImageGroupAssembler assembler_;
  orbvi::usb::AtomicImageGroupQueue queue_;
  orbvi::usb::StreamParser parser_;
  orbvi::usb::SessionId active_session_id_{};
  std::uint64_t local_session_generation_ = 0;
  std::map<std::uint32_t, ExpectedGroup> expected_groups_;
  std::map<std::uint64_t, board::ImuSample> expected_imus_;
  std::size_t session_events_ = 0;
  std::size_t groups_validated_ = 0;
  std::size_t groups_popped_ = 0;
  std::size_t images_validated_ = 0;
  std::size_t imus_validated_ = 0;
  std::uint64_t cleared_groups_ = 0;
  std::uint64_t cleared_frames_ = 0;
  bool hold_first_group_ = true;
};

class ChunkFeeder {
 public:
  explicit ChunkFeeder(orbvi::usb::StreamParser& parser) : parser_(parser) {}

  void feed(const std::vector<std::uint8_t>& bytes) {
    feed(bytes.data(), bytes.size());
  }

  void feed(const std::uint8_t* data, std::size_t size) {
    pending_.insert(pending_.end(), data, data + size);
    generated_bytes_ += size;
    drain(false);
  }

  void flush() { drain(true); }

  void delimiter() {
    const std::uint8_t zero = 0;
    feed(&zero, 1);
  }

  [[nodiscard]] std::uint64_t wire_bytes() const noexcept {
    return wire_bytes_;
  }
  [[nodiscard]] std::uint64_t chunks() const noexcept { return chunks_; }

 private:
  void drain(bool flush_tail) {
    std::size_t offset = 0;
    while (offset < pending_.size()) {
      if (next_chunk_size_ == 0) {
        state_ = state_ * 1664525U + 1013904223U;
        next_chunk_size_ = 1U + (state_ % 131071U);
        if ((chunks_ % 31U) == 0) next_chunk_size_ = 1;
      }
      const std::size_t available = pending_.size() - offset;
      if (!flush_tail && available < next_chunk_size_) break;
      const std::size_t count = std::min(next_chunk_size_, available);
      parser_.feed(pending_.data() + offset, count);
      offset += count;
      wire_bytes_ += count;
      ++chunks_;
      next_chunk_size_ = 0;
    }
    if (offset != 0) {
      pending_.erase(pending_.begin(), pending_.begin() +
                                           static_cast<std::ptrdiff_t>(offset));
    }
    if (flush_tail) {
      CHECK(pending_.empty());
      CHECK(wire_bytes_ == generated_bytes_);
    }
  }

  orbvi::usb::StreamParser& parser_;
  std::vector<std::uint8_t> pending_;
  std::size_t next_chunk_size_ = 0;
  std::uint32_t state_ = 0x5eed1234U;
  std::uint64_t generated_bytes_ = 0;
  std::uint64_t wire_bytes_ = 0;
  std::uint64_t chunks_ = 0;
};

void send_imu_batch(board::WireEncoder& encoder, Harness& harness,
                    ChunkFeeder& feeder, std::uint32_t group_id,
                    std::uint64_t& next_imu_sequence) {
  for (std::size_t index = 0; index < kImuPerGroup; ++index) {
    auto sample = make_imu(next_imu_sequence++, group_id);
    harness.expect_imu(sample);
    feeder.feed(encoder.imu(sample));
  }
}

void send_group(board::WireEncoder& encoder, Harness& harness,
                ChunkFeeder& feeder, std::uint32_t group_id,
                std::uint64_t& next_imu_sequence) {
  harness.expect_group(group_id);
  for (std::uint32_t camera = 0; camera < kCameras; ++camera) {
    const auto frame = make_frame(group_id, camera);
    feeder.feed(encoder.image(frame, group_id));
    if (camera == 1U) {
      send_imu_batch(encoder, harness, feeder, group_id, next_imu_sequence);
    }
  }
}

void run_offline_e2e() {
  const std::size_t post_restart_groups = configured_group_count();
  Harness harness;
  ChunkFeeder feeder(harness.parser());
  std::uint64_t next_imu_sequence = 1000;
  const auto start = std::chrono::steady_clock::now();

  const auto old_id = make_id(0x10);
  board::WireEncoder old_encoder(old_id, session_metadata(1, 0x30));
  feeder.delimiter();
  feeder.feed(old_encoder.initial_session());
  send_group(old_encoder, harness, feeder, 1, next_imu_sequence);

  // Leave one complete camera in the host group assembler, then cut the next
  // COBS image before its delimiter. The new producer's required leading zero
  // must discard only that partial record and reset the incomplete old group.
  const std::uint32_t interrupted_group_id = 2;
  const auto camera0 = make_frame(interrupted_group_id, 0);
  feeder.feed(old_encoder.image(camera0, interrupted_group_id));
  const auto camera1 = make_frame(interrupted_group_id, 1);
  const auto interrupted = old_encoder.image(camera1, interrupted_group_id);
  CHECK(interrupted.size() > 2 && interrupted.back() == 0);
  feeder.feed(interrupted.data(), interrupted.size() / 2U);

  const auto new_id = make_id(0x80);
  board::WireEncoder new_encoder(new_id, session_metadata(2, 0x30));
  feeder.delimiter();
  feeder.feed(new_encoder.initial_session());
  for (std::size_t index = 0; index < post_restart_groups; ++index) {
    send_group(new_encoder, harness, feeder,
               static_cast<std::uint32_t>(100U + index), next_imu_sequence);
  }

  feeder.flush();
  harness.verify_final(post_restart_groups);
  const auto elapsed = std::chrono::steady_clock::now() - start;
  const double seconds = std::chrono::duration<double>(elapsed).count();
  const double megabytes_per_second =
      seconds > 0.0
          ? static_cast<double>(feeder.wire_bytes()) / seconds / 1000000.0
          : 0.0;
  std::cout << std::fixed << std::setprecision(2)
            << "offline synthetic E2E only: complete_groups="
            << harness.groups_validated()
            << " images=" << harness.images_validated()
            << " imu=" << harness.imus_validated()
            << " wire_bytes=" << feeder.wire_bytes()
            << " chunks=" << feeder.chunks()
            << " elapsed_s=" << seconds
            << " in_memory_MBps=" << megabytes_per_second
            << " (not USB or hardware throughput)\n";
}

}  // namespace

int main() {
  run_offline_e2e();
  return 0;
}
