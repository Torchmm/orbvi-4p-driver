#pragma once

#include <diagnostic_msgs/msg/diagnostic_array.hpp>

#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>

namespace orbvi::time_sync::ros2 {

struct RecovererStatus {
  bool valid = false;
  bool ready = false;
  std::uint64_t version = 0;
  std::uint64_t producer_start_monotonic_ns = 0;
  std::int64_t board_to_host_steady_offset_ns = 0;
  std::int64_t ros_to_host_steady_offset_ns = 0;
  std::string error;
};

// Inverts the already-published r2 ROS stamp using the r2 mapper diagnostics:
// ROS = board_monotonic + board_to_host_steady + ROS_minus_host_steady.
// This permits a sidecar to recover the original clock coordinate without
// modifying the frozen USB receiver. It is invalidated whenever the diagnostic
// source is not ready or its producer session changes.
class OrbviHeaderRecoverer {
 public:
  bool update(const diagnostic_msgs::msg::DiagnosticArray& diagnostics,
              std::string& error) noexcept;
  [[nodiscard]] std::optional<std::int64_t> recover(
      std::int64_t ros_stamp_ns, std::string& error) const noexcept;
  [[nodiscard]] RecovererStatus snapshot() const { return status_; }

 private:
  RecovererStatus status_;
};

class MonotonicStampGate {
 public:
  bool accept(const std::string& stream, std::int64_t stamp_ns) noexcept;

 private:
  // High-water marks intentionally survive clock-model session changes for
  // the life of the sidecar process. A reacquired model that maps backwards
  // must not make a ROS topic regress.
  std::unordered_map<std::string, std::int64_t> last_;
};

bool stamp_to_nanoseconds(std::int32_t seconds, std::uint32_t nanoseconds,
                          std::int64_t& output) noexcept;
bool nanoseconds_to_stamp(std::int64_t input, std::int32_t& seconds,
                          std::uint32_t& nanoseconds) noexcept;

}  // namespace orbvi::time_sync::ros2
