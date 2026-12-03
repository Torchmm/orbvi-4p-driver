#include "benchmark_gate.hpp"

#include <cassert>

int main() {
  using orbvi::usb::board::benchmark::exit_code;

  assert(exit_code(true, true, true) == 0);
  assert(exit_code(false, true, true) == 1);
  assert(exit_code(true, false, true) == 1);
  assert(exit_code(true, true, false) == 1);
  assert(exit_code(false, false, true) == 1);
  assert(exit_code(false, true, false) == 1);
  assert(exit_code(true, false, false) == 1);
  assert(exit_code(false, false, false) == 1);
  return 0;
}
