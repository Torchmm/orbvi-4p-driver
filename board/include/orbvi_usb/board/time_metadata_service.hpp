#pragma once

#include "orbvi_usb/board/time_metadata_mapper.hpp"

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>

namespace orbvi::usb::board {

struct BoardTimeMetadataServiceOptions {
  BoardTimeAuthority authority = BoardTimeAuthority::external_pps_uart;
  std::uint64_t source_capture_uncertainty_ns = 1000000;
  std::string pps_assert_path = "/sys/class/pps/pps1/assert";
  std::string ntpd_refid = ".GPS.";
  unsigned observation_interval_ms = 20;
};

// Read-only background service. It samples the three board clocks and checks
// the already-running ntpd using fixed ntpq queries. It never opens UART/PPS,
// changes system time, or touches camera/IMU/USB configuration.
class BoardTimeMetadataService {
 public:
  BoardTimeMetadataService(BoardTimeMetadataServiceOptions options,
                           std::array<std::uint8_t, 16> boot_id);
  ~BoardTimeMetadataService();

  BoardTimeMetadataService(const BoardTimeMetadataService&) = delete;
  BoardTimeMetadataService& operator=(const BoardTimeMetadataService&) = delete;

  void start();
  void stop() noexcept;

  [[nodiscard]] TimeSyncMetadata camera(std::uint64_t raw_timestamp_ns,
                                        bool common_trigger_valid) const noexcept;
  [[nodiscard]] TimeSyncMetadata camera_group(
      const std::array<std::uint64_t, 4>& raw_timestamp_ns,
      bool common_trigger_valid,
      std::array<std::uint64_t, 4>& synchronized_timestamp_ns) const noexcept;
  [[nodiscard]] TimeSyncMetadata imu(std::uint64_t monotonic_timestamp_ns,
                                     bool fsync_valid) const noexcept;

 private:
  void run() noexcept;

  BoardTimeMetadataServiceOptions options_;
  std::uint64_t model_session_id_ = 0;
  std::unique_ptr<BoardTimeMetadataMapper> mapper_;
  std::atomic<bool> stopping_{false};
  std::thread worker_;
};

}  // namespace orbvi::usb::board
