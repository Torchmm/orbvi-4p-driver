#pragma once

#include "orbvi_usb/board/thread_runtime.hpp"
#include "orbvi_usb/board/types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace orbvi::usb::board {

class WireEncoder;

struct PreparedImageGroup {
  std::uint32_t group_id = 0;
  std::uint32_t camera_mask = 0;
  std::uint64_t first_sequence = 0;
  std::size_t frame_count = 0;
  std::array<std::vector<std::uint8_t>, 4> records;
  std::uint64_t input_bytes = 0;
  std::uint64_t packed_bytes = 0;
  std::uint64_t wire_bytes = 0;
  std::uint64_t wall_nanoseconds = 0;
  std::uint64_t worker_nanoseconds = 0;
  // X5 VIN frame-ID carrier observations made by this preparation attempt.
  // These fields are populated even when preparation fails; records and
  // sequence metadata remain transactional.
  std::uint64_t x5_frame_id_carriers_verified = 0;
  std::uint64_t x5_frame_id_carriers_normalized = 0;
  std::uint64_t x5_frame_id_carrier_mismatches = 0;
};

// Fixed-size CPU worker pool for one synchronized image group at a time.
// Each selected camera is independently converted to tight MIPI packed RAW10
// (when enabled), CRC'd and COBS-encoded. prepare() assigns records and group
// metadata only after every selected frame succeeds, but always reports any
// X5 carrier observations in the three diagnostic counters above. It never
// mutates WireEncoder sequence state. The caller remains the single ordered
// writer and commits the returned range.
class ParallelImageGroupProcessor {
 public:
  explicit ParallelImageGroupProcessor(
      std::size_t worker_count,
      ThreadAffinityProfile affinity_profile = ThreadAffinityProfile::none);
  ~ParallelImageGroupProcessor();

  ParallelImageGroupProcessor(const ParallelImageGroupProcessor&) = delete;
  ParallelImageGroupProcessor& operator=(
      const ParallelImageGroupProcessor&) = delete;

  [[nodiscard]] std::size_t worker_count() const noexcept;

  bool prepare(const WireEncoder& encoder, const RawFrameGroup& group,
               std::uint64_t first_sequence, bool pack_raw10,
               PreparedImageGroup& output, std::string& error);

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace orbvi::usb::board
