#include "orbvi_time_sync/node_factory.hpp"

#include <gtest/gtest.h>
#include <orbvi_time_sync_msgs/msg/clock_observation.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <thread>

namespace {

using namespace std::chrono_literals;

TEST(TimeSyncTopics, MapsAbsoluteCameraTimestampWithoutChangingPayload) {
  int argc = 0;
  rclcpp::init(argc, nullptr);
  auto options = rclcpp::NodeOptions()
                     .append_parameter_override("orbvi.input_stamp_mode",
                                                "source_header")
                     .append_parameter_override(
                         "mapping.minimum_lock_samples", 4)
                     .append_parameter_override("diagnostics.period_ms", 10000);
  auto adapter = orbvi::time_sync::ros2::make_time_sync_node(options);
  auto harness = std::make_shared<rclcpp::Node>("time_sync_test_harness");

  auto observations = harness->create_publisher<
      orbvi_time_sync_msgs::msg::ClockObservation>(
      "/orbvi/clock_sync/observation", rclcpp::QoS(100).reliable());
  auto images = harness->create_publisher<sensor_msgs::msg::Image>(
      "/orbvi/cam0/image_raw", rclcpp::SensorDataQoS());
  std::atomic<bool> received{false};
  sensor_msgs::msg::Image output;
  auto subscription = harness->create_subscription<sensor_msgs::msg::Image>(
      "/orbvi/time_sync/cam0/image_raw", rclcpp::SensorDataQoS(),
      [&](sensor_msgs::msg::Image::SharedPtr message) {
        output = *message;
        received = true;
      });
  (void)subscription;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(adapter);
  executor.add_node(harness);
  const auto discovery_deadline = std::chrono::steady_clock::now() + 3s;
  while ((observations->get_subscription_count() == 0 ||
          images->get_subscription_count() == 0) &&
         std::chrono::steady_clock::now() < discovery_deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_GT(observations->get_subscription_count(), 0U);
  ASSERT_GT(images->get_subscription_count(), 0U);

  const auto receive_base = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                std::chrono::steady_clock::now().time_since_epoch())
                                .count();
  constexpr std::int64_t offset = 1700000000000000000LL;
  for (std::uint64_t index = 1; index <= 8; ++index) {
    orbvi_time_sync_msgs::msg::ClockObservation observation;
    observation.source_id = "orbvi";
    observation.source_domain = observation.DOMAIN_BOARD_MONOTONIC;
    observation.target_domain = observation.DOMAIN_GNSS_UTC;
    observation.session_id = 77;
    observation.sequence = index;
    observation.source_time_ns =
        static_cast<std::int64_t>(index * 1000000000ULL);
    observation.target_time_ns = observation.source_time_ns + offset;
    observation.receive_monotonic_ns =
        receive_base + static_cast<std::int64_t>(index * 1000000ULL);
    observation.uncertainty_ns = 1000;
    observation.target_is_absolute = true;
    observation.reset = index == 1;
    observations->publish(observation);
    executor.spin_some();
    std::this_thread::sleep_for(5ms);
  }

  sensor_msgs::msg::Image image;
  image.header.stamp.sec = 9;
  image.header.stamp.nanosec = 0;
  image.header.frame_id = "orbvi_camera0_optical_frame";
  image.width = 1;
  image.height = 1;
  image.step = 2;
  image.encoding = "mono16";
  image.data = {0x34, 0x12};
  images->publish(image);

  const auto receive_deadline = std::chrono::steady_clock::now() + 3s;
  while (!received && std::chrono::steady_clock::now() < receive_deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_TRUE(received.load());
  EXPECT_EQ(output.header.stamp.sec, 1700000009);
  EXPECT_EQ(output.header.stamp.nanosec, 0U);
  EXPECT_EQ(output.header.frame_id, image.header.frame_id);
  EXPECT_EQ(output.data, image.data);

  executor.remove_node(harness);
  executor.remove_node(adapter);
  rclcpp::shutdown();
}

}  // namespace
