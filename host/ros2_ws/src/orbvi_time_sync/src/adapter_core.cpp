#include "orbvi_time_sync/adapter_core.hpp"

#include <charconv>
#include <limits>
#include <string_view>

namespace orbvi::time_sync::ros2 {
namespace {

const diagnostic_msgs::msg::DiagnosticStatus* mapper_status(
    const diagnostic_msgs::msg::DiagnosticArray& diagnostics) noexcept {
  for (const auto& status : diagnostics.status) {
    if (status.name == "orbvi_usb_ros/time/imu") return &status;
  }
  return nullptr;
}

const std::string* value(
    const diagnostic_msgs::msg::DiagnosticStatus& status,
    std::string_view name) noexcept {
  for (const auto& item : status.values) {
    if (item.key == name) return &item.value;
  }
  return nullptr;
}

template <typename Integer>
bool parse_integer(const std::string* text, Integer& output) noexcept {
  if (!text || text->empty()) return false;
  const auto parsed =
      std::from_chars(text->data(), text->data() + text->size(), output);
  return parsed.ec == std::errc{} &&
         parsed.ptr == text->data() + text->size();
}

bool parse_bool(const std::string* text, bool& output) noexcept {
  if (!text) return false;
  if (*text == "1" || *text == "true" || *text == "True") {
    output = true;
    return true;
  }
  if (*text == "0" || *text == "false" || *text == "False") {
    output = false;
    return true;
  }
  return false;
}

bool subtract_checked(std::int64_t left, std::int64_t right,
                      std::int64_t& output) noexcept {
  if ((right > 0 && left < std::numeric_limits<std::int64_t>::min() + right) ||
      (right < 0 && left > std::numeric_limits<std::int64_t>::max() + right)) {
    return false;
  }
  output = left - right;
  return true;
}

}  // namespace

bool OrbviHeaderRecoverer::update(
    const diagnostic_msgs::msg::DiagnosticArray& diagnostics,
    std::string& error) noexcept {
  const auto* mapper = mapper_status(diagnostics);
  if (!mapper) {
    status_.valid = false;
    status_.ready = false;
    status_.error = "r2 time-mapper diagnostic is absent";
    error = status_.error;
    return false;
  }
  RecovererStatus candidate;
  if (!parse_bool(value(*mapper, "valid"), candidate.valid) ||
      !parse_bool(value(*mapper, "ready"), candidate.ready) ||
      !parse_integer(value(*mapper, "producer_start_monotonic_ns"),
                     candidate.producer_start_monotonic_ns) ||
      !parse_integer(value(*mapper, "board_to_host_steady_offset_ns"),
                     candidate.board_to_host_steady_offset_ns) ||
      !parse_integer(value(*mapper, "ros_to_host_steady_offset_ns"),
                     candidate.ros_to_host_steady_offset_ns)) {
    status_.valid = false;
    status_.ready = false;
    status_.error = "r2 time-mapper diagnostic has missing/invalid fields";
    error = status_.error;
    return false;
  }
  if (!candidate.valid || !candidate.ready ||
      candidate.producer_start_monotonic_ns == 0 ||
      candidate.producer_start_monotonic_ns >
          static_cast<std::uint64_t>(
              std::numeric_limits<std::int64_t>::max())) {
    candidate.error = "r2 time mapper is not ready for inversion";
    candidate.valid = false;
    candidate.ready = false;
    candidate.version = status_.version + 1U;
    status_ = candidate;
    error = status_.error;
    return false;
  }
  candidate.version = status_.version + 1U;
  status_ = candidate;
  error.clear();
  return true;
}

std::optional<std::int64_t> OrbviHeaderRecoverer::recover(
    std::int64_t ros_stamp_ns, std::string& error) const noexcept {
  if (!status_.valid || !status_.ready || ros_stamp_ns <= 0) {
    error = status_.error.empty() ? "r2 time mapper inversion is unavailable"
                                  : status_.error;
    return std::nullopt;
  }
  std::int64_t host_steady = 0;
  std::int64_t board_monotonic = 0;
  if (!subtract_checked(ros_stamp_ns, status_.ros_to_host_steady_offset_ns,
                        host_steady) ||
      !subtract_checked(host_steady,
                        status_.board_to_host_steady_offset_ns,
                        board_monotonic) ||
      board_monotonic <= 0 ||
      static_cast<std::uint64_t>(board_monotonic) <
          status_.producer_start_monotonic_ns) {
    error = "ROS stamp cannot be inverted into the active Producer session";
    return std::nullopt;
  }
  error.clear();
  return board_monotonic;
}

bool MonotonicStampGate::accept(const std::string& stream,
                                std::int64_t stamp_ns) noexcept {
  if (stream.empty() || stamp_ns <= 0) return false;
  const auto found = last_.find(stream);
  if (found != last_.end() && stamp_ns <= found->second) return false;
  last_[stream] = stamp_ns;
  return true;
}

bool stamp_to_nanoseconds(std::int32_t seconds, std::uint32_t nanoseconds,
                          std::int64_t& output) noexcept {
  if (seconds < 0 || nanoseconds >= 1000000000U) return false;
  constexpr std::int64_t billion = 1000000000LL;
  if (seconds > std::numeric_limits<std::int64_t>::max() / billion) {
    return false;
  }
  output = static_cast<std::int64_t>(seconds) * billion + nanoseconds;
  return output > 0;
}

bool nanoseconds_to_stamp(std::int64_t input, std::int32_t& seconds,
                          std::uint32_t& nanoseconds) noexcept {
  if (input <= 0) return false;
  constexpr std::int64_t billion = 1000000000LL;
  const auto sec = input / billion;
  if (sec > std::numeric_limits<std::int32_t>::max()) return false;
  seconds = static_cast<std::int32_t>(sec);
  nanoseconds = static_cast<std::uint32_t>(input % billion);
  return true;
}

}  // namespace orbvi::time_sync::ros2
