#include "orbvi_usb/board/device_time_status.hpp"
#include <iomanip>
#include <sstream>
#include <stdexcept>
#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while (false)
static std::string rmc(const std::string& time) {
  const auto body = "GPRMC," + time + ",A,,,,,,,041226,,,A";
  unsigned sum = 0; for (auto c : body) sum ^= static_cast<unsigned char>(c);
  std::ostringstream out; out << "timecode=\"$" << body << '*' << std::uppercase
                             << std::hex << std::setw(2) << std::setfill('0') << sum << '"';
  return out.str();
}
int main() {
  using namespace orbvi::usb;
  namespace ts = orbvi::timesync;
  const auto utc = ts::parse_ntpq_rmc(rmc("120000")).utc_seconds;
  CHECK(utc > 0);
  board::DeviceTimeStatusTracker tracker;
  ts::NtpqStatus ntp;
  ntp.query_valid = ntp.locked = true;
  const auto base = utc * 1000000000LL;
  ts::PpsAssertRecord pps;
  pps.valid = true; pps.sequence = 1; pps.realtime_ns = base;
  auto t = tracker.observe(true, pps, rmc("120000"), ntp, 1000000000LL, base);
  CHECK(!(t.flags & kTimeStatusExternalLocked)); // a static file is not fresh input
  ++pps.sequence; pps.realtime_ns += 1000000000LL;
  t = tracker.observe(true, pps, rmc("120001"), ntp, 2000000000LL, base + 1000000000LL);
  CHECK(t.flags & kTimeStatusPpsFresh);
  CHECK(t.flags & kTimeStatusRmcFresh);
  CHECK(t.flags & kTimeStatusExternalLocked);
  CHECK(t.pps_age_ms == 0 && t.rmc_age_ms == 0);
  CHECK(t.rmc_utc_ns == static_cast<std::uint64_t>(base + 1000000000LL));
  const auto simulated = tracker.observe(true, pps, rmc("120001"), ntp,
      2100000000LL, base + 1100000000LL, true);
  CHECK(simulated.flags & kTimeStatusSimulated);
  CHECK(simulated.flags & kTimeStatusPpsFresh);
  CHECK(!(simulated.flags & kTimeStatusExternalLocked));
  t = tracker.observe(true, pps, rmc("120001"), ntp, 5000000000LL, base + 4000000000LL);
  CHECK(!(t.flags & kTimeStatusExternalLocked));
  CHECK(t.pps_age_ms == 3000 && t.rmc_age_ms == 3000);
  t = tracker.observe(true, {}, "", {}, 5100000000LL, base + 4100000000LL);
  CHECK(!(t.flags & kTimeStatusNtpLocked));
  CHECK(!(t.flags & kTimeStatusRmcFresh));
  t = tracker.observe(false, pps, rmc("120001"), ntp, 5200000000LL, base + 4200000000LL);
  CHECK(!(t.flags & kTimeStatusEnabled));
  CHECK(!(t.flags & kTimeStatusExternalLocked));
}
