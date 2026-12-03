#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace orbvi::usb::board {

struct SifTimestampTimeval {
  std::uint64_t seconds = 0;
  std::uint64_t microseconds = 0;
};

// The X5 SIF timestamp counter runs from the 24 MHz AON RTC. The BSP exposes
// only timeval precision; this helper preserves the original counter value.
SifTimestampTimeval sif_ticks_to_timeval(std::uint64_t ticks) noexcept;

class SifTimestampMmio {
 public:
  static constexpr std::uint64_t kTimestampClockHz = 24000000ULL;
  static constexpr unsigned kCameraCount = 4;
  // hbn's cim_attr.ipi_channel is the number of enabled channels (one here),
  // while the hardware instance index is derived from VC=0. The active latch
  // is therefore IPI instance 0, not register bank 1.
  static constexpr unsigned kDiagnosticIpiChannel = 0;

  explicit SifTimestampMmio(const std::string& device = "/dev/mem");
  ~SifTimestampMmio();

  SifTimestampMmio(const SifTimestampMmio&) = delete;
  SifTimestampMmio& operator=(const SifTimestampMmio&) = delete;

  // Read the per-SIF IPI VSYNC latch coherently. Reading these registers does
  // not clear them; the camera driver reads the same latch in its frame IRQ.
  std::uint64_t read_vsync_ticks(unsigned camera_id,
                                 unsigned ipi_channel =
                                     kDiagnosticIpiChannel) const;

 private:
  static constexpr std::size_t kRegionSize = 0x10000;
  int fd_ = -1;
  std::array<void*, kCameraCount> regions_{};
};

}  // namespace orbvi::usb::board
