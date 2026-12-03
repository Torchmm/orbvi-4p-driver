#include "orbvi_usb/receiver_summary.hpp"

#include <cstdlib>
#include <string>

namespace {

void check(bool condition) {
  if (!condition) std::abort();
}

bool contains(const std::string& text, const std::string& value) {
  return text.find(value) != std::string::npos;
}

}  // namespace

int main() {
  orbvi::usb::ReceiverSummary summary;
  summary.usb_bytes = 50000000;
  summary.usb_transfers = 100;
  summary.active_seconds = 2.0;
  summary.wall_seconds = 2.5;
  summary.messages = 50;
  summary.complete_image_groups = 8;
  summary.cameras[0].frames = 8;
  summary.cameras[1].frames = 8;
  summary.cameras[2].frames = 8;
  summary.cameras[3].frames = 8;
  summary.imu_samples = 2000;
  summary.discard_images = true;
  summary.consumer_discarded_groups = 8;
  summary.image_queue_high_water_groups = 2;
  summary.image_queue_high_water_bytes = 123456;
  summary.telemetry_queue_high_water = 7;

  check(!orbvi::usb::receiver_summary_has_integrity_errors(summary));
  const std::string clean = orbvi::usb::format_receiver_summary(summary);
  check(contains(clean, "orbvi_receiver_summary usb_bytes=50000000"));
  check(contains(clean, "active_seconds=2.000000"));
  check(contains(clean, "wall_seconds=2.500000"));
  check(contains(clean, "average_mbps=25.000000"));
  check(contains(clean, "complete_groups=8"));
  check(contains(clean, "cam3_frames=8"));
  check(contains(clean, "imu_samples=2000"));
  check(contains(clean, "image_consumer=discard"));
  check(contains(clean, "consumer_discarded_groups=8"));
  check(contains(clean, "image_queue_hwm_groups=2"));
  check(contains(clean, "image_queue_hwm_bytes=123456"));
  check(contains(clean, "telemetry_queue_hwm=7"));
  check(contains(clean, "usb_open_errors=0"));
  check(contains(clean, "usb_disconnects=0"));
  check(contains(clean, "result=PASS"));

  // Test consumption is not an integrity drop. A parser/CRC/sequence error
  // remains visible and fails the summary even when every valid group was
  // explicitly consumed and discarded.
  summary.checksum_errors = 1;
  check(orbvi::usb::receiver_summary_has_integrity_errors(summary));
  const std::string damaged = orbvi::usb::format_receiver_summary(summary);
  check(contains(damaged, "checksum_errors=1"));
  check(contains(damaged, "consumer_discarded_groups=8"));
  check(contains(damaged, "result=FAIL"));

  summary.checksum_errors = 0;
  summary.cameras[2].frame_gaps = 1;
  check(orbvi::usb::receiver_summary_has_integrity_errors(summary));
  check(contains(orbvi::usb::format_receiver_summary(summary),
                 "cam2_frame_gaps=1"));
  check(contains(orbvi::usb::format_receiver_summary(summary),
                 "result=FAIL"));
  return 0;
}
