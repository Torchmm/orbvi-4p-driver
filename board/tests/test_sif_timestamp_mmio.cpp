#include "orbvi_usb/board/sif_timestamp_mmio.hpp"

#include <cassert>
#include <cstdint>
#include <iostream>

namespace board = orbvi::usb::board;

int main() {
  {
    const auto value = board::sif_ticks_to_timeval(0);
    assert(value.seconds == 0);
    assert(value.microseconds == 0);
  }
  {
    const auto value = board::sif_ticks_to_timeval(24000000ULL);
    assert(value.seconds == 1);
    assert(value.microseconds == 0);
  }
  {
    // The BSP timeval conversion intentionally truncates the sub-us ticks.
    const auto value = board::sif_ticks_to_timeval(
        12ULL * 24000000ULL + 3400ULL * 24ULL + 23ULL);
    assert(value.seconds == 12);
    assert(value.microseconds == 3400);
  }
  std::cout << "sif timestamp conversion tests passed\n";
}
