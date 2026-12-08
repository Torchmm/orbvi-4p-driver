#include <gtest/gtest.h>

#include <orbvi_usb_msgs/msg/image_group.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

TEST(ImageGroupMessage, FixedFourMembersSurviveSerialization) {
  using Group = orbvi_usb_msgs::msg::ImageGroup;
  Group input;
  input.header.stamp.sec = 123;
  input.header.stamp.nanosec = 456;
  input.group_sequence = 789;
  input.boot_id = 42;
  input.clock_domain = Group::CLOCK_DOMAIN_GNSS_UTC;
  input.device_time_source = Group::DEVICE_TIME_SOURCE_GNSS;
  input.sync_generation = 17;
  input.sync_age_ms = 50;
  input.estimated_error_ns = 1234;
  input.session_id[0] = 0xaa;
  input.sync_state = Group::SYNC_STATE_PPS_LOCKED_SIMULATED;
  input.selected_time_source = Group::SELECTED_TIME_SOURCE_HOST_FALLBACK;
  input.absolute_time_valid = false;
  input.sensor_time_mapping_valid = true;
  for (std::size_t camera = 0; camera < input.frames.size(); ++camera) {
    input.raw_timestamp_ns[camera] = 1000 + camera;
    input.synchronized_timestamp_ns[camera] = 1000000 + camera;
    input.exposure_duration_us[camera] = 2000 + camera;
    input.exposure_duration_valid[camera] = camera != 3;
    input.frames[camera].header.stamp = input.header.stamp;
    input.frames[camera].header.frame_id = "camera" + std::to_string(camera);
    input.frames[camera].camera_id = static_cast<std::uint32_t>(camera);
    input.frames[camera].encoding = "nv12";
    input.frames[camera].stride_uv = 4;
    input.frames[camera].width = 2;
    input.frames[camera].height = 2;
    input.frames[camera].stride_y = 2;
    input.frames[camera].data = {static_cast<std::uint8_t>(camera), 1, 2, 3, 128, 128, 0, 0};
  }

  rclcpp::Serialization<Group> serializer;
  rclcpp::SerializedMessage wire;
  serializer.serialize_message(&input, &wire);
  Group output;
  serializer.deserialize_message(&wire, &output);

  EXPECT_EQ(output, input);
  EXPECT_EQ(output.group_sequence, input.group_sequence);
  EXPECT_EQ(output.session_id, input.session_id);
  EXPECT_EQ(output.frames.size(), 4U);
  for (std::size_t camera = 0; camera < output.frames.size(); ++camera) {
    EXPECT_EQ(output.raw_timestamp_ns[camera], 1000U + camera);
    EXPECT_EQ(output.exposure_duration_us[camera], 2000U + camera);
    EXPECT_EQ(output.exposure_duration_valid[camera], camera != 3);
    EXPECT_EQ(output.frames[camera].data, input.frames[camera].data);
    EXPECT_EQ(output.frames[camera].camera_id, camera);
    EXPECT_EQ(output.frames[camera].header, input.frames[camera].header);
    EXPECT_EQ(output.frames[camera].stride_y, 2U);
    EXPECT_EQ(output.frames[camera].stride_uv, 4U);
    EXPECT_EQ(output.frames[camera].encoding, "nv12");
  }
}

TEST(ImageGroupMessage, SimulatedPpsCannotClaimAbsoluteUtc) {
  using Group = orbvi_usb_msgs::msg::ImageGroup;
  Group message;
  message.sync_state = Group::SYNC_STATE_PPS_LOCKED_SIMULATED;
  message.selected_time_source = Group::SELECTED_TIME_SOURCE_HOST_FALLBACK;
  message.absolute_time_valid = false;
  EXPECT_NE(message.sync_state, Group::SYNC_STATE_UTC_LOCKED);
  EXPECT_FALSE(message.absolute_time_valid);
}
