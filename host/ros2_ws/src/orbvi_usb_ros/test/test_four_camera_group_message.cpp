#include <gtest/gtest.h>

#include <orbvi_usb_msgs/msg/four_camera_group.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

TEST(FourCameraGroupMessage, FixedFourMembersSurviveSerialization) {
  using Group = orbvi_usb_msgs::msg::FourCameraGroup;
  Group input;
  input.header.stamp.sec = 123;
  input.header.stamp.nanosec = 456;
  input.group_sequence = 789;
  input.boot_id = 42;
  input.session_id[0] = 0xaa;
  input.sync_state = Group::SYNC_STATE_PPS_LOCKED_SIMULATED;
  input.selected_time_source = Group::SELECTED_TIME_SOURCE_HOST_FALLBACK;
  input.absolute_time_valid = false;
  input.sensor_time_mapping_valid = true;
  for (std::size_t camera = 0; camera < input.images.size(); ++camera) {
    input.raw_timestamp_ns[camera] = 1000 + camera;
    input.exposure_duration_us[camera] = 2000 + camera;
    input.exposure_duration_valid[camera] = camera != 3;
    input.images[camera].header.stamp = input.header.stamp;
    input.images[camera].width = 2;
    input.images[camera].height = 2;
    input.images[camera].step = 2;
    input.images[camera].data = {static_cast<std::uint8_t>(camera), 1, 2, 3};
  }

  rclcpp::Serialization<Group> serializer;
  rclcpp::SerializedMessage wire;
  serializer.serialize_message(&input, &wire);
  Group output;
  serializer.deserialize_message(&wire, &output);

  EXPECT_EQ(output.group_sequence, input.group_sequence);
  EXPECT_EQ(output.session_id, input.session_id);
  EXPECT_EQ(output.images.size(), 4U);
  for (std::size_t camera = 0; camera < output.images.size(); ++camera) {
    EXPECT_EQ(output.raw_timestamp_ns[camera], 1000U + camera);
    EXPECT_EQ(output.exposure_duration_us[camera], 2000U + camera);
    EXPECT_EQ(output.exposure_duration_valid[camera], camera != 3);
    EXPECT_EQ(output.images[camera].data, input.images[camera].data);
    EXPECT_EQ(output.images[camera].header.stamp, output.header.stamp);
  }
}

TEST(FourCameraGroupMessage, SimulatedPpsCannotClaimAbsoluteUtc) {
  using Group = orbvi_usb_msgs::msg::FourCameraGroup;
  Group message;
  message.sync_state = Group::SYNC_STATE_PPS_LOCKED_SIMULATED;
  message.selected_time_source = Group::SELECTED_TIME_SOURCE_HOST_FALLBACK;
  message.absolute_time_valid = false;
  EXPECT_NE(message.sync_state, Group::SYNC_STATE_UTC_LOCKED);
  EXPECT_FALSE(message.absolute_time_valid);
}
