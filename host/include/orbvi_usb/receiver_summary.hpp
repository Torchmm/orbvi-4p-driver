#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace orbvi::usb {

struct ReceiverCameraSummary {
  std::uint64_t frames = 0;
  std::uint64_t frame_gaps = 0;
  std::uint64_t crc_errors = 0;
};

// Stable, one-line receiver result. Keep fields numeric or single-token so
// soak-test tooling can parse it without depending on human progress output.
struct ReceiverSummary {
  std::uint64_t usb_bytes = 0;
  std::uint64_t usb_transfers = 0;
  double active_seconds = 0.0;
  double wall_seconds = 0.0;
  std::uint64_t messages = 0;
  std::uint64_t complete_image_groups = 0;
  std::array<ReceiverCameraSummary, 4> cameras{};
  std::uint64_t imu_samples = 0;
  std::uint64_t vio_results = 0;

  std::uint64_t malformed_headers = 0;
  std::uint64_t parser_discarded_bytes = 0;
  std::uint64_t checksum_errors = 0;
  std::uint64_t inactive_session_records = 0;
  std::uint64_t parser_sequence_errors = 0;
  std::uint64_t parser_sequence_gaps = 0;
  std::uint64_t receiver_sequence_gaps = 0;
  std::uint64_t protocol_errors = 0;
  std::uint64_t bad_crc_groups = 0;
  std::uint64_t incomplete_image_groups = 0;
  std::uint64_t image_group_gaps = 0;
  std::uint64_t imu_gaps = 0;
  std::uint64_t usb_errors = 0;
  std::uint64_t usb_open_errors = 0;
  std::uint64_t usb_disconnects = 0;
  std::uint64_t usb_timeouts = 0;

  std::uint64_t consumer_discarded_groups = 0;
  std::uint64_t queue_drops = 0;
  std::uint64_t image_queue_group_drops = 0;
  std::uint64_t session_flushed_groups = 0;
  std::uint64_t session_flushed_telemetry = 0;
  std::uint64_t stale_session_groups = 0;
  std::size_t image_queue_high_water_groups = 0;
  std::size_t image_queue_high_water_bytes = 0;
  std::size_t telemetry_queue_high_water = 0;

  std::uint64_t session_changes = 0;
  std::size_t parser_buffered_bytes = 0;
  bool discard_images = false;
  bool interrupted = false;
  int exit_status = 0;
};

[[nodiscard]] bool receiver_summary_has_integrity_errors(
    const ReceiverSummary& summary) noexcept;

[[nodiscard]] std::string format_receiver_summary(
    const ReceiverSummary& summary);

}  // namespace orbvi::usb
