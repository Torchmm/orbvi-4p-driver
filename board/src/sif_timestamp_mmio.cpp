#include "orbvi_usb/board/sif_timestamp_mmio.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <stdexcept>
#include <sys/mman.h>
#include <unistd.h>

namespace orbvi::usb::board {
namespace {

constexpr std::array<off_t, SifTimestampMmio::kCameraCount> kSifBases{
    0x3d020000, 0x3d030000, 0x3d040000, 0x3d050000};
constexpr std::size_t kVsyncLowBase = 0x208;
constexpr std::size_t kVsyncHighBase = 0x20c;
constexpr std::size_t kIpiStride = 0x10;

std::runtime_error system_error(const std::string& operation) {
  return std::runtime_error(operation + ": " + std::strerror(errno));
}

}  // namespace

SifTimestampTimeval sif_ticks_to_timeval(std::uint64_t ticks) noexcept {
  SifTimestampTimeval result;
  result.seconds = ticks / SifTimestampMmio::kTimestampClockHz;
  const auto remainder = ticks % SifTimestampMmio::kTimestampClockHz;
  result.microseconds = remainder / 24ULL;
  return result;
}

SifTimestampMmio::SifTimestampMmio(const std::string& device) {
  regions_.fill(MAP_FAILED);
  fd_ = open(device.c_str(), O_RDONLY | O_SYNC | O_CLOEXEC);
  if (fd_ < 0) throw system_error("open " + device);
  for (unsigned camera = 0; camera < kCameraCount; ++camera) {
    regions_[camera] = mmap(nullptr, kRegionSize, PROT_READ, MAP_SHARED, fd_,
                            kSifBases[camera]);
    if (regions_[camera] == MAP_FAILED) {
      const auto error = system_error("mmap SIF" + std::to_string(camera));
      for (unsigned prior = 0; prior < camera; ++prior) {
        munmap(regions_[prior], kRegionSize);
        regions_[prior] = MAP_FAILED;
      }
      close(fd_);
      fd_ = -1;
      throw error;
    }
  }
}

SifTimestampMmio::~SifTimestampMmio() {
  for (auto& region : regions_) {
    if (region != MAP_FAILED) munmap(region, kRegionSize);
    region = MAP_FAILED;
  }
  if (fd_ >= 0) close(fd_);
}

std::uint64_t SifTimestampMmio::read_vsync_ticks(
    unsigned camera_id, unsigned ipi_channel) const {
  if (camera_id >= kCameraCount || ipi_channel > 3) {
    throw std::out_of_range("invalid SIF camera/IPI channel");
  }
  const auto* bytes = static_cast<const std::uint8_t*>(regions_[camera_id]);
  const auto offset = static_cast<std::size_t>(ipi_channel) * kIpiStride;
  const auto* low = reinterpret_cast<const volatile std::uint32_t*>(
      bytes + kVsyncLowBase + offset);
  const auto* high = reinterpret_cast<const volatile std::uint32_t*>(
      bytes + kVsyncHighBase + offset);

  // The latch is stable until the next VSYNC, but use the standard high-low-
  // high pattern so a read exactly across a 32-bit rollover is coherent.
  for (unsigned attempt = 0; attempt < 4; ++attempt) {
    const std::uint32_t high_before = *high;
    const std::uint32_t low_value = *low;
    const std::uint32_t high_after = *high;
    if (high_before == high_after) {
      return (static_cast<std::uint64_t>(high_after) << 32U) | low_value;
    }
  }
  throw std::runtime_error("SIF VSYNC timestamp changed during MMIO read");
}

}  // namespace orbvi::usb::board
