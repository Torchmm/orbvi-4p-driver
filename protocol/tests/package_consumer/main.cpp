#include "orbvi_usb/protocol.hpp"
#include "orbvi_usb/raw10.hpp"
#include "orbvi_usb/raw8_uvc.hpp"
#include "orbvi_usb/transport_benchmark.hpp"
#include "orbvi_timesync/board_clock_sync.hpp"
#include "orbvi_timesync/gnss_observer.hpp"
#include "orbvi_timesync/ntpd_observer.hpp"
#include "orbvi_timesync/sensor_event_sync.hpp"
#include <string>

int main() {
  orbvi::timesync::FreshNmeaEvidence calendar;
  if (calendar.observe("", 1, 1)) return 3;
  orbvi::usb::SessionId first{}, second{};
  if (!(first == second)) return 1;
  return std::string(orbvi::timesync::to_string(
             orbvi::timesync::ClockDomain::board_monotonic)).empty() ? 2 : 0;
}
