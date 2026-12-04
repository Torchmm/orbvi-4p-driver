#pragma once
#include "orbvi_usb/device_control.hpp"
#include "orbvi_timesync/ntpd_observer.hpp"

namespace orbvi::usb::board {
// Deterministic, read-only status construction. No UART/PPS device ownership.
class DeviceTimeStatusTracker {
 public:
  TimeStatus observe(bool enabled, const orbvi::timesync::PpsAssertRecord&,
      const std::string& ntpq_output, const orbvi::timesync::NtpqStatus&,
      std::int64_t monotonic_ns, std::int64_t realtime_ns, bool simulated = false);
 private:
  orbvi::timesync::FreshPpsEvidence pps_fresh_;
  orbvi::timesync::FreshNmeaEvidence rmc_fresh_;
  std::uint64_t pps_sequence_ = 0;
  std::int64_t rmc_seconds_ = 0;
  std::int64_t pps_advanced_ns_ = 0, rmc_advanced_ns_ = 0;
};
}
