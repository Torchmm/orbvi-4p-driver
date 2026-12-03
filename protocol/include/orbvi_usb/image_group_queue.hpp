#pragma once

#include "orbvi_usb/protocol.hpp"

#include <algorithm>
#include <array>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace orbvi::usb {

constexpr std::uint8_t kAllCameraMask = 0x0fU;

constexpr std::uint8_t camera_count(std::uint8_t camera_mask) noexcept {
  std::uint8_t result = 0;
  for (unsigned camera_id = 0; camera_id < 4; ++camera_id) {
    result = static_cast<std::uint8_t>(
        result + ((camera_mask >> camera_id) & 1U));
  }
  return result;
}

struct ImageFrame {
  ImageDescriptor descriptor;
  Message message;
};

struct ImageGroup {
  std::uint32_t group_id = 0;
  std::uint8_t camera_mask = kAllCameraMask;
  SessionId session_id{};
  // A host-local generation. Consumers can reject a group which was already
  // popped when a producer/USB session changed and the queue was cleared.
  std::uint64_t session_generation = 0;
  std::array<ImageFrame, 4> frames;
  std::size_t wire_bytes = 0;

  [[nodiscard]] bool complete() const noexcept {
    if (wire_bytes == 0 || camera_mask == 0 ||
        (camera_mask & static_cast<std::uint8_t>(~kAllCameraMask)) != 0) {
      return false;
    }
    std::size_t expected_wire_bytes = 0;
    for (std::size_t camera_id = 0; camera_id < frames.size(); ++camera_id) {
      if ((camera_mask & (1U << camera_id)) == 0) continue;
      const auto& frame = frames[camera_id];
      const std::size_t header_size =
          wire_header_size(frame.message.header.version);
      if (frame.message.header.type != MessageType::image ||
          header_size == 0 ||
          image_descriptor_size(frame.descriptor.payload_version) == 0 ||
          frame.message.header.session_id.bytes != session_id.bytes ||
          frame.descriptor.camera_id != camera_id ||
          frame.descriptor.sync_group_id != group_id ||
          frame.message.payload.size() < image_descriptor_size(frame.descriptor.payload_version) ||
          frame.descriptor.data_size !=
              frame.message.payload.size() - image_descriptor_size(frame.descriptor.payload_version) ||
          frame.message.header.payload_size != frame.message.payload.size()) {
        return false;
      }
      if (expected_wire_bytes >
              std::numeric_limits<std::size_t>::max() - header_size ||
          frame.message.payload.size() >
              std::numeric_limits<std::size_t>::max() - header_size -
                  expected_wire_bytes) {
        return false;
      }
      expected_wire_bytes += header_size + frame.message.payload.size();
    }
    return expected_wire_bytes == wire_bytes;
  }
};

struct ImageGroupAssemblyMetrics {
  std::uint64_t complete_groups = 0;
  std::uint64_t partial_groups_dropped = 0;
  std::uint64_t invalid_image_messages = 0;
  std::uint64_t ordering_errors = 0;
  std::uint64_t session_mismatch_errors = 0;
};

enum class ImageGroupAcceptResult {
  pending,
  complete,
  rejected,
};

// Single-threaded strict four-camera assembler. Call accept_image() only for
// image messages. IMU and VIO may be dispatched between image messages and do
// not affect a partial image group.
class ImageGroupAssembler {
 public:
  explicit ImageGroupAssembler(
      std::uint64_t session_generation = 0,
      std::uint32_t expected_camera_mask = kAllCameraMask)
      : session_generation_(session_generation),
        expected_camera_mask_(validate_camera_mask(expected_camera_mask)) {}

  ImageGroupAssembler(const ImageGroupAssembler&) = delete;
  ImageGroupAssembler& operator=(const ImageGroupAssembler&) = delete;

  ImageGroupAcceptResult accept_image(Message&& message,
                                      std::optional<ImageGroup>& completed,
                                      std::string& error) {
    completed.reset();
    if (message.header.type != MessageType::image) {
      ++metrics_.invalid_image_messages;
      drop_partial_group();
      error = "non-image message passed to image assembler";
      return ImageGroupAcceptResult::rejected;
    }
    if (message.header.version != kProtocolVersionV1 &&
        message.header.version != kProtocolVersionV2) {
      ++metrics_.invalid_image_messages;
      drop_partial_group();
      error = "unsupported image message protocol version";
      return ImageGroupAcceptResult::rejected;
    }
    ImageDescriptor descriptor;
    if (!decode_image_descriptor(message.payload.data(), message.payload.size(),
                                 descriptor, error)) {
      ++metrics_.invalid_image_messages;
      drop_partial_group();
      return ImageGroupAcceptResult::rejected;
    }

    if (descriptor.payload_version == 2 &&
        (descriptor.time_sync.session_id != message.header.session_id.bytes ||
         descriptor.time_sync.raw_timestamp_ns != message.header.timestamp_ns)) {
      ++metrics_.invalid_image_messages;
      drop_partial_group();
      error = "image time metadata does not match record identity";
      return ImageGroupAcceptResult::rejected;
    }

    const std::uint8_t first_camera_id = next_expected_camera_id(0);
    const std::uint8_t expected_camera_id =
        next_expected_camera_id(pending_camera_mask_);
    // Images must be in ascending camera-ID order over expected_camera_mask_.
    // The first selected camera can start a clean resynchronization after an
    // incomplete group; no frame is ever accepted into another group.
    if (!pending_group_) {
      if (descriptor.camera_id != first_camera_id) {
        ++metrics_.ordering_errors;
        error = "image group does not start with first selected camera";
        return ImageGroupAcceptResult::rejected;
      }
      begin_group(descriptor.sync_group_id, message.header.session_id);
    } else if (descriptor.sync_group_id != pending_group_->group_id ||
               message.header.session_id.bytes != pending_group_->session_id.bytes ||
               descriptor.camera_id != expected_camera_id) {
      ++metrics_.ordering_errors;
      if (message.header.session_id.bytes != pending_group_->session_id.bytes) {
        ++metrics_.session_mismatch_errors;
      }
      drop_partial_group();
      if (descriptor.camera_id != first_camera_id) {
        error = "next image group interleaved before current group completed";
        return ImageGroupAcceptResult::rejected;
      }
      begin_group(descriptor.sync_group_id, message.header.session_id);
    }

    auto& frame = pending_group_->frames.at(descriptor.camera_id);
    frame.descriptor = descriptor;
    frame.message = std::move(message);
    const std::size_t header_size =
        wire_header_size(frame.message.header.version);
    pending_group_->wire_bytes += header_size + frame.message.payload.size();
    pending_camera_mask_ = static_cast<std::uint8_t>(
        pending_camera_mask_ | (1U << descriptor.camera_id));
    if (pending_camera_mask_ != expected_camera_mask_) {
      error.clear();
      return ImageGroupAcceptResult::pending;
    }

    completed.emplace(std::move(*pending_group_));
    pending_group_.reset();
    pending_camera_mask_ = 0;
    ++metrics_.complete_groups;
    error.clear();
    return ImageGroupAcceptResult::complete;
  }

  // Drops only an incomplete group. A new session must also clear the complete
  // group queue, and consumers must compare ImageGroup::session_generation.
  void reset_session(std::uint64_t session_generation) noexcept {
    drop_partial_group();
    session_generation_ = session_generation;
  }

  // Use the camera mask advertised by the new SESSION record. A mask change is
  // a session boundary and always discards an incomplete old-mask group.
  void reset_session(std::uint64_t session_generation,
                     std::uint32_t expected_camera_mask) {
    const std::uint8_t validated = validate_camera_mask(expected_camera_mask);
    drop_partial_group();
    session_generation_ = session_generation;
    expected_camera_mask_ = validated;
  }

  [[nodiscard]] bool has_partial_group() const noexcept {
    return pending_group_.has_value();
  }

  [[nodiscard]] std::uint64_t session_generation() const noexcept {
    return session_generation_;
  }

  [[nodiscard]] std::uint8_t expected_camera_mask() const noexcept {
    return expected_camera_mask_;
  }

  [[nodiscard]] const ImageGroupAssemblyMetrics& metrics() const noexcept {
    return metrics_;
  }

 private:
  static std::uint8_t validate_camera_mask(std::uint32_t camera_mask) {
    if (camera_mask == 0 || (camera_mask & ~std::uint32_t{kAllCameraMask}) != 0) {
      throw std::invalid_argument("camera mask must select camera IDs 0..3");
    }
    return static_cast<std::uint8_t>(camera_mask);
  }

  [[nodiscard]] std::uint8_t next_expected_camera_id(
      std::uint8_t accepted_mask) const noexcept {
    const std::uint8_t remaining = static_cast<std::uint8_t>(
        expected_camera_mask_ & static_cast<std::uint8_t>(~accepted_mask));
    for (std::uint8_t camera_id = 0; camera_id < 4; ++camera_id) {
      if ((remaining & (1U << camera_id)) != 0) return camera_id;
    }
    return 4;
  }

  void begin_group(std::uint32_t group_id, const SessionId& session_id) {
    pending_group_.emplace();
    pending_group_->group_id = group_id;
    pending_group_->camera_mask = expected_camera_mask_;
    pending_group_->session_id = session_id;
    pending_group_->session_generation = session_generation_;
    pending_camera_mask_ = 0;
  }

  void drop_partial_group() noexcept {
    if (pending_group_) ++metrics_.partial_groups_dropped;
    pending_group_.reset();
    pending_camera_mask_ = 0;
  }

  std::optional<ImageGroup> pending_group_;
  std::uint8_t pending_camera_mask_ = 0;
  std::uint64_t session_generation_ = 0;
  std::uint8_t expected_camera_mask_ = kAllCameraMask;
  ImageGroupAssemblyMetrics metrics_;
};

enum class ImageGroupQueuePushStatus {
  accepted,
  rejected_invalid_group,
  rejected_too_large,
  rejected_stopped,
};

struct ImageGroupQueuePushResult {
  ImageGroupQueuePushStatus status =
      ImageGroupQueuePushStatus::rejected_stopped;
  std::uint64_t evicted_groups = 0;
  std::uint64_t evicted_frames = 0;
  std::uint64_t evicted_bytes = 0;

  [[nodiscard]] bool accepted() const noexcept {
    return status == ImageGroupQueuePushStatus::accepted;
  }
};

struct ImageGroupQueueClearResult {
  std::uint64_t groups = 0;
  std::uint64_t frames = 0;
  std::uint64_t bytes = 0;
};

struct ImageGroupQueueSnapshot {
  std::size_t groups = 0;
  std::size_t bytes = 0;
  std::size_t high_water_groups = 0;
  std::size_t high_water_bytes = 0;
};

// A bounded multiple-producer/single-consumer queue whose item and eviction
// unit is one complete selected-camera group. Capacity is bounded by both group
// count and bytes to keep valid large image geometries from exhausting memory.
class AtomicImageGroupQueue {
 public:
  AtomicImageGroupQueue(std::size_t max_groups, std::size_t max_bytes)
      : max_groups_(max_groups), max_bytes_(max_bytes) {
    if (max_groups_ == 0 || max_bytes_ == 0) {
      throw std::invalid_argument("image group queue capacity must be nonzero");
    }
  }

  AtomicImageGroupQueue(const AtomicImageGroupQueue&) = delete;
  AtomicImageGroupQueue& operator=(const AtomicImageGroupQueue&) = delete;

  ImageGroupQueuePushResult push(ImageGroup&& group) {
    std::lock_guard<std::mutex> lock(mutex_);
    ImageGroupQueuePushResult result;
    if (stopping_) {
      result.status = ImageGroupQueuePushStatus::rejected_stopped;
      return result;
    }
    if (!group.complete()) {
      result.status = ImageGroupQueuePushStatus::rejected_invalid_group;
      return result;
    }
    if (group.wire_bytes > max_bytes_) {
      result.status = ImageGroupQueuePushStatus::rejected_too_large;
      return result;
    }

    while (!queue_.empty() &&
           (queue_.size() >= max_groups_ ||
            group.wire_bytes > max_bytes_ - bytes_)) {
      result.evicted_bytes += queue_.front().wire_bytes;
      ++result.evicted_groups;
      result.evicted_frames += camera_count(queue_.front().camera_mask);
      bytes_ -= queue_.front().wire_bytes;
      queue_.pop_front();
    }

    bytes_ += group.wire_bytes;
    queue_.push_back(std::move(group));
    high_water_groups_ = std::max(high_water_groups_, queue_.size());
    high_water_bytes_ = std::max(high_water_bytes_, bytes_);
    result.status = ImageGroupQueuePushStatus::accepted;
    condition_.notify_one();
    return result;
  }

  bool try_pop(ImageGroup& output) {
    std::lock_guard<std::mutex> lock(mutex_);
    return pop_locked(output);
  }

  // Returns false only when stop() was called and every accepted group drained.
  bool wait_pop(ImageGroup& output) {
    std::unique_lock<std::mutex> lock(mutex_);
    condition_.wait(lock, [&] { return stopping_ || !queue_.empty(); });
    if (queue_.empty()) return false;
    return pop_locked(output);
  }

  // Prevents new pushes but permits the consumer to drain complete groups.
  void stop() {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
    condition_.notify_all();
  }

  // Clear complete old-session groups atomically. A consumer which already
  // popped a group must reject it using session_generation.
  ImageGroupQueueClearResult clear_for_new_session() {
    std::lock_guard<std::mutex> lock(mutex_);
    ImageGroupQueueClearResult result;
    result.groups = queue_.size();
    result.bytes = bytes_;
    for (const auto& group : queue_) {
      result.frames += camera_count(group.camera_mask);
    }
    queue_.clear();
    bytes_ = 0;
    return result;
  }

  [[nodiscard]] std::size_t size() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return queue_.size();
  }

  [[nodiscard]] std::size_t bytes() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return bytes_;
  }

  [[nodiscard]] ImageGroupQueueSnapshot snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    ImageGroupQueueSnapshot result;
    result.groups = queue_.size();
    result.bytes = bytes_;
    result.high_water_groups = high_water_groups_;
    result.high_water_bytes = high_water_bytes_;
    return result;
  }

 private:
  bool pop_locked(ImageGroup& output) {
    if (queue_.empty()) return false;
    bytes_ -= queue_.front().wire_bytes;
    output = std::move(queue_.front());
    queue_.pop_front();
    return true;
  }

  const std::size_t max_groups_;
  const std::size_t max_bytes_;
  mutable std::mutex mutex_;
  std::condition_variable condition_;
  std::deque<ImageGroup> queue_;
  std::size_t bytes_ = 0;
  std::size_t high_water_groups_ = 0;
  std::size_t high_water_bytes_ = 0;
  bool stopping_ = false;
};

// Validate as one transaction: callers must drop the entire group if false.
inline bool validate_image_group_data_crc(const ImageGroup& group,
                                          std::uint32_t& bad_camera_id) noexcept {
  if (!group.complete()) {
    bad_camera_id = 4;
    return false;
  }
  for (std::size_t camera_id = 0; camera_id < group.frames.size(); ++camera_id) {
    if ((group.camera_mask & (1U << camera_id)) == 0) continue;
    const auto& frame = group.frames[camera_id];
    const auto& payload = frame.message.payload;
    if (payload.size() < image_descriptor_size(frame.descriptor.payload_version) ||
        frame.descriptor.data_size != payload.size() - image_descriptor_size(frame.descriptor.payload_version)) {
      bad_camera_id = frame.descriptor.camera_id;
      return false;
    }
    const auto* pixels = payload.data() + image_descriptor_size(frame.descriptor.payload_version);
    if (frame.descriptor.data_crc32 !=
        crc32_iso_hdlc(pixels, frame.descriptor.data_size)) {
      bad_camera_id = frame.descriptor.camera_id;
      return false;
    }
  }
  return true;
}

}  // namespace orbvi::usb
