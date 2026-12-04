#include "orbvi_usb/board/device_time_status.hpp"
#include <algorithm>

namespace orbvi::usb::board {
TimeStatus DeviceTimeStatusTracker::observe(bool enabled,
    const orbvi::timesync::PpsAssertRecord& pps, const std::string& query,
    const orbvi::timesync::NtpqStatus& ntp, std::int64_t mono, std::int64_t real, bool simulated) {
  TimeStatus t;
  t.sampled_monotonic_ns = static_cast<std::uint64_t>(std::max<std::int64_t>(mono, 0));
  t.board_realtime_ns = static_cast<std::uint64_t>(std::max<std::int64_t>(real, 0));
  if (enabled) t.flags |= kTimeStatusEnabled;
  if (simulated) t.flags |= kTimeStatusSimulated;
  if (pps.valid) {
    t.flags |= kTimeStatusPpsSeen;
    t.pps_sequence = pps.sequence;
    t.pps_realtime_ns = static_cast<std::uint64_t>(pps.realtime_ns);
    if (pps.sequence != pps_sequence_) {
      pps_sequence_ = pps.sequence; pps_advanced_ns_ = mono;
    }
  }
  const auto rmc = orbvi::timesync::parse_ntpq_rmc(query);
  if (rmc.syntax_valid && rmc.fix_valid && rmc.utc_seconds > 0) {
    t.rmc_utc_ns = static_cast<std::uint64_t>(rmc.utc_seconds * 1000000000LL + rmc.fractional_nanoseconds);
    if (rmc.utc_seconds != rmc_seconds_) { rmc_seconds_ = rmc.utc_seconds; rmc_advanced_ns_ = mono; }
  }
  const auto age = [mono](std::int64_t advanced) {
    return advanced <= 0 || mono < advanced ? kUnknownTimeAge :
        static_cast<std::uint32_t>(std::min<std::int64_t>((mono - advanced) / 1000000, kUnknownTimeAge - 1));
  };
  t.pps_age_ms = age(pps_advanced_ns_); t.rmc_age_ms = age(rmc_advanced_ns_);
  const bool pps_live = pps_fresh_.observe(pps, mono, real);
  const bool rmc_live = rmc_fresh_.observe(query, mono, real);
  if (enabled && pps_live) t.flags |= kTimeStatusPpsFresh;
  if (enabled && rmc_live) t.flags |= kTimeStatusRmcFresh;
  if (enabled && ntp.query_valid) t.flags |= kTimeStatusNtpQueryValid;
  if (enabled && ntp.locked) t.flags |= kTimeStatusNtpLocked;
  if (enabled && !simulated && pps_live && rmc_live && ntp.locked) t.flags |= kTimeStatusExternalLocked;
  return t;
}
}
