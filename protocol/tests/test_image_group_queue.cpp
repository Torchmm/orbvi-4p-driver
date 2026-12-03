#include "orbvi_usb/image_group_queue.hpp"

#include <atomic>
#include <cstdint>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

using orbvi::usb::AtomicImageGroupQueue;
using orbvi::usb::ImageGroup;
using orbvi::usb::ImageGroupAcceptResult;
using orbvi::usb::ImageGroupAssembler;
using orbvi::usb::ImageGroupQueuePushStatus;
using orbvi::usb::Message;
using orbvi::usb::MessageType;

void check(bool condition, const char* expression, int line) {
  if (!condition) {
    throw std::runtime_error("CHECK failed at line " + std::to_string(line) +
                             ": " + expression);
  }
}

#define CHECK(expression) check(static_cast<bool>(expression), #expression, __LINE__)

Message make_image(std::uint32_t group_id, std::uint32_t camera_id,
                   std::uint8_t pixel = 0x5a,
                   std::uint8_t protocol_version =
                       orbvi::usb::kProtocolVersionV2) {
  using namespace orbvi::usb;
  Message result;
  result.header.version = protocol_version;
  result.header.type = MessageType::image;
  result.header.sequence = (std::uint64_t{1} << 40U) +
                           static_cast<std::uint64_t>(group_id) * 4U + camera_id;
  result.payload.resize(kImageDescriptorV1Size + 8);
  auto* data = result.payload.data();
  store_le32(data + 0, 1);
  store_le32(data + 4, camera_id);
  store_le32(data + 8, group_id * 4U + camera_id);
  store_le32(data + 12, group_id);
  store_le32(data + 16, 4);
  store_le32(data + 20, 1);
  store_le32(data + 24, 8);
  store_le32(data + 28, static_cast<std::uint32_t>(PixelFormat::raw10_le16));
  store_le32(data + 32, 8);
  store_le32(data + 36, kImageRequiredFlags);
  store_le64(data + 40, static_cast<std::uint64_t>(group_id) * 1000U + camera_id);
  for (std::size_t index = kImageDescriptorV1Size;
       index < result.payload.size(); ++index) {
    data[index] = pixel;
  }
  store_le32(data + 48,
             crc32_iso_hdlc(data + kImageDescriptorV1Size, 8));
  store_le32(data + 52, 0);
  store_le32(data + 56, static_cast<std::uint32_t>(ColorFilter::mono));
  store_le32(data + 60, static_cast<std::uint32_t>(ImageOrientation::native));
  store_le32(data + 52, crc32_iso_hdlc(data, kImageDescriptorV1Size));
  result.header.payload_size = static_cast<std::uint32_t>(result.payload.size());
  return result;
}

ImageGroup assemble(ImageGroupAssembler& assembler, std::uint32_t group_id) {
  std::optional<ImageGroup> completed;
  std::string error;
  for (std::uint32_t camera_id = 0; camera_id < 4; ++camera_id) {
    if ((assembler.expected_camera_mask() & (1U << camera_id)) == 0) continue;
    const auto result = assembler.accept_image(
        make_image(group_id, camera_id), completed, error);
    const std::uint8_t accepted_through_camera = static_cast<std::uint8_t>(
        assembler.expected_camera_mask() & ((1U << (camera_id + 1U)) - 1U));
    CHECK(result ==
          (accepted_through_camera == assembler.expected_camera_mask()
               ? ImageGroupAcceptResult::complete
               : ImageGroupAcceptResult::pending));
  }
  CHECK(completed.has_value());
  return std::move(*completed);
}

void test_complete_group_with_telemetry_between_images() {
  ImageGroupAssembler assembler(17);
  std::optional<ImageGroup> completed;
  std::string error;
  CHECK(assembler.accept_image(make_image(10, 0), completed, error) ==
        ImageGroupAcceptResult::pending);

  // A real dispatcher routes these to the telemetry queue and does not pass
  // them to accept_image(). Their presence on the wire must not reset state.
  Message imu;
  imu.header.type = MessageType::imu;
  Message vio;
  vio.header.type = MessageType::vio;
  CHECK(imu.header.type == MessageType::imu);
  CHECK(vio.header.type == MessageType::vio);
  CHECK(assembler.has_partial_group());

  CHECK(assembler.accept_image(make_image(10, 1), completed, error) ==
        ImageGroupAcceptResult::pending);
  CHECK(assembler.accept_image(make_image(10, 2), completed, error) ==
        ImageGroupAcceptResult::pending);
  CHECK(assembler.accept_image(make_image(10, 3), completed, error) ==
        ImageGroupAcceptResult::complete);
  CHECK(completed.has_value());
  CHECK(completed->group_id == 10);
  CHECK(completed->session_generation == 17);
  CHECK(completed->wire_bytes ==
        4U * (orbvi::usb::kWireHeaderV2Size +
              orbvi::usb::kImageDescriptorV1Size + 8U));
  for (std::uint32_t camera_id = 0; camera_id < 4; ++camera_id) {
    CHECK(completed->frames[camera_id].descriptor.camera_id == camera_id);
    CHECK(completed->frames[camera_id].message.header.sequence > 0xffffffffULL);
  }
  CHECK(assembler.metrics().complete_groups == 1);
  CHECK(assembler.metrics().partial_groups_dropped == 0);
}

void test_next_group_cannot_interleave() {
  ImageGroupAssembler assembler;
  std::optional<ImageGroup> completed;
  std::string error;
  assembler.accept_image(make_image(1, 0), completed, error);
  assembler.accept_image(make_image(1, 1), completed, error);

  // A clean camera-0 starts resynchronization, but group 1 is accounted as a
  // partial drop and no frame is mixed into group 2.
  CHECK(assembler.accept_image(make_image(2, 0), completed, error) ==
        ImageGroupAcceptResult::pending);
  CHECK(assembler.metrics().ordering_errors == 1);
  CHECK(assembler.metrics().partial_groups_dropped == 1);
  for (std::uint32_t camera_id = 1; camera_id < 4; ++camera_id) {
    assembler.accept_image(make_image(2, camera_id), completed, error);
  }
  CHECK(completed && completed->group_id == 2);

  // A non-camera-0 interleave cannot become a new partial group.
  assembler.accept_image(make_image(3, 0), completed, error);
  CHECK(assembler.accept_image(make_image(4, 2), completed, error) ==
        ImageGroupAcceptResult::rejected);
  CHECK(!assembler.has_partial_group());
}

void test_invalid_image_and_session_reset() {
  ImageGroupAssembler assembler(1);
  std::optional<ImageGroup> completed;
  std::string error;
  assembler.accept_image(make_image(1, 0), completed, error);
  auto invalid = make_image(1, 1);
  invalid.payload[0] = 99;
  CHECK(assembler.accept_image(std::move(invalid), completed, error) ==
        ImageGroupAcceptResult::rejected);
  CHECK(!assembler.has_partial_group());
  CHECK(assembler.metrics().invalid_image_messages == 1);
  CHECK(assembler.metrics().partial_groups_dropped == 1);

  assembler.accept_image(make_image(2, 0), completed, error);
  assembler.reset_session(2);
  CHECK(!assembler.has_partial_group());
  CHECK(assembler.session_generation() == 2);
  CHECK(assembler.metrics().partial_groups_dropped == 2);
  const auto group = assemble(assembler, 0);
  CHECK(group.session_generation == 2);
}

void test_session_mismatch_drops_partial_group() {
  ImageGroupAssembler assembler;
  std::optional<ImageGroup> completed;
  std::string error;
  auto camera0 = make_image(1, 0);
  camera0.header.session_id.bytes[0] = 1;
  CHECK(assembler.accept_image(std::move(camera0), completed, error) ==
        ImageGroupAcceptResult::pending);
  auto camera1 = make_image(1, 1);
  camera1.header.session_id.bytes[0] = 2;
  CHECK(assembler.accept_image(std::move(camera1), completed, error) ==
        ImageGroupAcceptResult::rejected);
  CHECK(!assembler.has_partial_group());
  CHECK(assembler.metrics().session_mismatch_errors == 1);
  CHECK(assembler.metrics().partial_groups_dropped == 1);
}

void test_v1_wire_size_remains_supported() {
  ImageGroupAssembler assembler;
  std::optional<ImageGroup> completed;
  std::string error;
  for (std::uint32_t camera_id = 0; camera_id < 4; ++camera_id) {
    assembler.accept_image(
        make_image(1, camera_id, 0x5a, orbvi::usb::kProtocolVersionV1),
        completed, error);
  }
  CHECK(completed.has_value());
  CHECK(completed->wire_bytes ==
        4U * (orbvi::usb::kWireHeaderV1Size +
              orbvi::usb::kImageDescriptorV1Size + 8U));
}

void test_session_camera_masks() {
  ImageGroupAssembler one_camera(3, 0x1);
  auto one = assemble(one_camera, 1);
  CHECK(one.camera_mask == 0x1);
  CHECK(one.complete());
  CHECK(one.wire_bytes == orbvi::usb::kWireHeaderV2Size +
                              orbvi::usb::kImageDescriptorV1Size + 8U);
  std::uint32_t bad_camera_id = 99;
  CHECK(orbvi::usb::validate_image_group_data_crc(one, bad_camera_id));

  ImageGroupAssembler cameras_zero_and_two(4, 0x5);
  std::optional<ImageGroup> completed;
  std::string error;
  CHECK(cameras_zero_and_two.accept_image(make_image(7, 0), completed, error) ==
        ImageGroupAcceptResult::pending);
  // IMU/VIO would be routed separately here and leave the partial group intact.
  CHECK(cameras_zero_and_two.has_partial_group());
  CHECK(cameras_zero_and_two.accept_image(make_image(7, 2), completed, error) ==
        ImageGroupAcceptResult::complete);
  CHECK(completed && completed->camera_mask == 0x5);
  CHECK(completed->complete());
  CHECK(orbvi::usb::validate_image_group_data_crc(*completed, bad_camera_id));

  AtomicImageGroupQueue queue(1, completed->wire_bytes * 2);
  CHECK(queue.push(std::move(one)).accepted());
  const auto replacement = queue.push(std::move(*completed));
  CHECK(replacement.accepted());
  CHECK(replacement.evicted_groups == 1);
  CHECK(replacement.evicted_frames == 1);
  const auto cleared = queue.clear_for_new_session();
  CHECK(cleared.groups == 1);
  CHECK(cleared.frames == 2);

  cameras_zero_and_two.reset_session(5, 0x1);
  CHECK(cameras_zero_and_two.expected_camera_mask() == 0x1);
  CHECK(assemble(cameras_zero_and_two, 0).camera_mask == 0x1);

  bool threw = false;
  try {
    ImageGroupAssembler invalid(0, 0x101);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  CHECK(threw);
}

void test_crc_is_transactional() {
  ImageGroupAssembler assembler;
  auto group = assemble(assembler, 7);
  std::uint32_t bad_camera_id = 99;
  CHECK(orbvi::usb::validate_image_group_data_crc(group, bad_camera_id));
  group.frames[2].message.payload.back() ^= 1U;
  CHECK(!orbvi::usb::validate_image_group_data_crc(group, bad_camera_id));
  CHECK(bad_camera_id == 2);
}

void test_whole_group_capacity_and_eviction() {
  ImageGroupAssembler assembler;
  auto first = assemble(assembler, 1);
  const std::size_t group_bytes = first.wire_bytes;
  AtomicImageGroupQueue queue(2, group_bytes * 2);
  CHECK(queue.push(std::move(first)).accepted());
  CHECK(queue.push(assemble(assembler, 2)).accepted());
  const auto result = queue.push(assemble(assembler, 3));
  CHECK(result.accepted());
  CHECK(result.evicted_groups == 1);
  CHECK(result.evicted_frames == 4);
  CHECK(result.evicted_bytes == group_bytes);
  CHECK(queue.size() == 2);
  CHECK(queue.bytes() == group_bytes * 2);
  auto queue_snapshot = queue.snapshot();
  CHECK(queue_snapshot.groups == 2);
  CHECK(queue_snapshot.bytes == group_bytes * 2);
  CHECK(queue_snapshot.high_water_groups == 2);
  CHECK(queue_snapshot.high_water_bytes == group_bytes * 2);

  ImageGroup output;
  CHECK(queue.try_pop(output));
  CHECK(output.group_id == 2);
  CHECK(queue.try_pop(output));
  CHECK(output.group_id == 3);
  CHECK(!queue.try_pop(output));
  queue_snapshot = queue.snapshot();
  CHECK(queue_snapshot.groups == 0);
  CHECK(queue_snapshot.bytes == 0);
  CHECK(queue_snapshot.high_water_groups == 2);
  CHECK(queue_snapshot.high_water_bytes == group_bytes * 2);
}

void test_byte_limit_and_session_clear() {
  ImageGroupAssembler assembler(1);
  auto first = assemble(assembler, 1);
  const std::size_t group_bytes = first.wire_bytes;
  AtomicImageGroupQueue too_small(2, group_bytes - 1);
  const auto rejected = too_small.push(std::move(first));
  CHECK(rejected.status == ImageGroupQueuePushStatus::rejected_too_large);
  CHECK(too_small.size() == 0);

  AtomicImageGroupQueue queue(4, group_bytes * 4);
  CHECK(queue.push(assemble(assembler, 2)).accepted());
  CHECK(queue.push(assemble(assembler, 3)).accepted());
  const auto cleared = queue.clear_for_new_session();
  CHECK(cleared.groups == 2);
  CHECK(cleared.frames == 8);
  CHECK(cleared.bytes == group_bytes * 2);
  CHECK(queue.size() == 0);
  CHECK(queue.bytes() == 0);

  ImageGroup empty;
  CHECK(queue.push(std::move(empty)).status ==
        ImageGroupQueuePushStatus::rejected_invalid_group);
}

void test_stop_drains_complete_groups() {
  ImageGroupAssembler assembler;
  auto first = assemble(assembler, 1);
  const std::size_t group_bytes = first.wire_bytes;
  AtomicImageGroupQueue queue(4, group_bytes * 4);
  queue.push(std::move(first));
  queue.push(assemble(assembler, 2));

  std::atomic<unsigned> popped{0};
  std::thread consumer([&] {
    ImageGroup group;
    while (queue.wait_pop(group)) ++popped;
  });
  queue.stop();
  consumer.join();
  CHECK(popped.load() == 2);
  CHECK(queue.size() == 0);
  CHECK(queue.push(assemble(assembler, 3)).status ==
        ImageGroupQueuePushStatus::rejected_stopped);
}

}  // namespace

int main() {
  test_complete_group_with_telemetry_between_images();
  test_next_group_cannot_interleave();
  test_invalid_image_and_session_reset();
  test_session_mismatch_drops_partial_group();
  test_v1_wire_size_remains_supported();
  test_session_camera_masks();
  test_crc_is_transactional();
  test_whole_group_capacity_and_eviction();
  test_byte_limit_and_session_clear();
  test_stop_drains_complete_groups();
  std::cout << "image group queue tests passed\n";
  return 0;
}
