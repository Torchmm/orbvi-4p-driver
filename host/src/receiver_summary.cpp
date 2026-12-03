#include "orbvi_usb/receiver_summary.hpp"

#include <iomanip>
#include <sstream>

namespace orbvi::usb {

bool receiver_summary_has_integrity_errors(
    const ReceiverSummary& summary) noexcept {
  if (summary.malformed_headers != 0 ||
      summary.parser_discarded_bytes != 0 || summary.checksum_errors != 0 ||
      summary.inactive_session_records != 0 ||
      summary.parser_sequence_errors != 0 ||
      summary.parser_sequence_gaps != 0 ||
      summary.receiver_sequence_gaps != 0 || summary.protocol_errors != 0 ||
      summary.bad_crc_groups != 0 || summary.incomplete_image_groups != 0 ||
      summary.image_group_gaps != 0 || summary.imu_gaps != 0 ||
      summary.usb_errors != 0 || summary.queue_drops != 0 ||
      summary.image_queue_group_drops != 0 ||
      summary.session_flushed_groups != 0 ||
      summary.session_flushed_telemetry != 0 ||
      summary.stale_session_groups != 0) {
    return true;
  }
  for (const auto& camera : summary.cameras) {
    if (camera.frame_gaps != 0 || camera.crc_errors != 0) return true;
  }
  return false;
}

std::string format_receiver_summary(const ReceiverSummary& summary) {
  const double average_mbps =
      summary.active_seconds > 0.0
          ? static_cast<double>(summary.usb_bytes) / summary.active_seconds /
                1000000.0
          : 0.0;
  const bool pass = summary.exit_status == 0 && !summary.interrupted &&
                    !receiver_summary_has_integrity_errors(summary);
  std::ostringstream output;
  output << std::fixed << std::setprecision(6)
         << "orbvi_receiver_summary"
         << " usb_bytes=" << summary.usb_bytes
         << " usb_transfers=" << summary.usb_transfers
         << " active_seconds=" << summary.active_seconds
         << " wall_seconds=" << summary.wall_seconds
         << " average_mbps=" << average_mbps
         << " messages=" << summary.messages
         << " complete_groups=" << summary.complete_image_groups;
  for (std::size_t camera_id = 0; camera_id < summary.cameras.size();
       ++camera_id) {
    const auto& camera = summary.cameras[camera_id];
    output << " cam" << camera_id << "_frames=" << camera.frames
           << " cam" << camera_id << "_frame_gaps=" << camera.frame_gaps
           << " cam" << camera_id << "_crc_errors=" << camera.crc_errors;
  }
  output << " imu_samples=" << summary.imu_samples
         << " imu_gaps=" << summary.imu_gaps
         << " vio_results=" << summary.vio_results
         << " malformed_headers=" << summary.malformed_headers
         << " parser_discarded_bytes=" << summary.parser_discarded_bytes
         << " checksum_errors=" << summary.checksum_errors
         << " inactive_session_records=" << summary.inactive_session_records
         << " parser_sequence_errors=" << summary.parser_sequence_errors
         << " parser_sequence_gaps=" << summary.parser_sequence_gaps
         << " receiver_sequence_gaps=" << summary.receiver_sequence_gaps
         << " protocol_errors=" << summary.protocol_errors
         << " bad_crc_groups=" << summary.bad_crc_groups
         << " incomplete_groups=" << summary.incomplete_image_groups
         << " group_gaps=" << summary.image_group_gaps
         << " usb_errors=" << summary.usb_errors
         << " usb_open_errors=" << summary.usb_open_errors
         << " usb_disconnects=" << summary.usb_disconnects
         << " usb_timeouts=" << summary.usb_timeouts
         << " image_consumer="
         << (summary.discard_images ? "discard" : "validate")
         << " consumer_discarded_groups="
         << summary.consumer_discarded_groups
         << " queue_drops=" << summary.queue_drops
         << " image_queue_group_drops="
         << summary.image_queue_group_drops
         << " session_flushed_groups=" << summary.session_flushed_groups
         << " session_flushed_telemetry="
         << summary.session_flushed_telemetry
         << " stale_session_groups=" << summary.stale_session_groups
         << " image_queue_hwm_groups="
         << summary.image_queue_high_water_groups
         << " image_queue_hwm_bytes=" << summary.image_queue_high_water_bytes
         << " telemetry_queue_hwm=" << summary.telemetry_queue_high_water
         << " session_changes=" << summary.session_changes
         << " parser_buffered_bytes=" << summary.parser_buffered_bytes
         << " interrupted=" << (summary.interrupted ? 1 : 0)
         << " exit_status=" << summary.exit_status
         << " result=" << (pass ? "PASS" : "FAIL");
  return output.str();
}

}  // namespace orbvi::usb
