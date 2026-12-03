#pragma once

namespace orbvi::usb::board::benchmark {

constexpr int exit_code(bool pack_meets, bool wire_meets,
                        bool pipeline_meets) noexcept {
  return pack_meets && wire_meets && pipeline_meets ? 0 : 1;
}

}  // namespace orbvi::usb::board::benchmark
