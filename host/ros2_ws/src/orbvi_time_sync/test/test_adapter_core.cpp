#include "orbvi_time_sync/adapter_core.hpp"

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <gtest/gtest.h>

#include <cstdint>
#include <string>

namespace {

diagnostic_msgs::msg::KeyValue value(std::string key, std::string text) {
  diagnostic_msgs::msg::KeyValue result;
  result.key = std::move(key);
  result.value = std::move(text);
  return result;
}

TEST(AdapterCore, InvertsR2MappingAndRejectsAnotherSession) {
  diagnostic_msgs::msg::DiagnosticArray array;
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "orbvi_usb_ros/time/imu";
  status.values = {
      value("valid", "1"), value("ready", "1"),
      value("producer_start_monotonic_ns", "1000000000"),
      value("board_to_host_steady_offset_ns", "5000000"),
      value("ros_to_host_steady_offset_ns", "1700000000000000000")};
  array.status.push_back(status);

  orbvi::time_sync::ros2::OrbviHeaderRecoverer recoverer;
  std::string error;
  ASSERT_TRUE(recoverer.update(array, error)) << error;
  const auto recovered = recoverer.recover(1700000002005000000LL, error);
  ASSERT_TRUE(recovered) << error;
  EXPECT_EQ(*recovered, 2000000000LL);
  EXPECT_FALSE(recoverer.recover(1700000000505000000LL, error));
}

TEST(AdapterCore, InvalidDiagnosticDisablesRecovery) {
  diagnostic_msgs::msg::DiagnosticArray array;
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "orbvi_usb_ros/time/imu";
  status.values = {value("valid", "0"), value("ready", "0"),
                   value("producer_start_monotonic_ns", "1"),
                   value("board_to_host_steady_offset_ns", "2"),
                   value("ros_to_host_steady_offset_ns", "3")};
  array.status.push_back(status);
  orbvi::time_sync::ros2::OrbviHeaderRecoverer recoverer;
  std::string error;
  EXPECT_FALSE(recoverer.update(array, error));
  EXPECT_FALSE(recoverer.recover(10, error));
}

TEST(AdapterCore, EnforcesPerStreamMonotonicityAcrossModelSessions) {
  orbvi::time_sync::ros2::MonotonicStampGate gate;
  EXPECT_TRUE(gate.accept("cam0", 100));
  EXPECT_FALSE(gate.accept("cam0", 100));
  EXPECT_FALSE(gate.accept("cam0", 99));
  EXPECT_TRUE(gate.accept("cam1", 99));
  // A new clock-model session must not clear the process-lifetime high-water
  // mark. There is deliberately no reset API for a source-session transition.
  EXPECT_FALSE(gate.accept("cam0", 1));
  EXPECT_TRUE(gate.accept("cam0", 101));
}

TEST(AdapterCore, ConvertsRosStampExactly) {
  std::int64_t nanoseconds = 0;
  ASSERT_TRUE(orbvi::time_sync::ros2::stamp_to_nanoseconds(
      1700000000, 123456789, nanoseconds));
  EXPECT_EQ(nanoseconds, 1700000000123456789LL);
  std::int32_t seconds = 0;
  std::uint32_t remainder = 0;
  ASSERT_TRUE(orbvi::time_sync::ros2::nanoseconds_to_stamp(
      nanoseconds, seconds, remainder));
  EXPECT_EQ(seconds, 1700000000);
  EXPECT_EQ(remainder, 123456789U);
}

}  // namespace
