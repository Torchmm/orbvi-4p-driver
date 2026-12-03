#pragma once

#include "orbvi_usb/protocol.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace orbvi::usb {

constexpr std::uint64_t kMaximumRawStreamCaptureBytes =
    64ULL * 1024ULL * 1024ULL * 1024ULL;
constexpr std::size_t kDefaultRawStreamCaptureQueueBytes =
    128U * 1024U * 1024U;

struct RawStreamCaptureOptions {
  std::string path;
  std::uint64_t maximum_bytes = 0;
  // When true, finish() closes the capture at the last complete COBS record
  // instead of requiring maximum_bytes to be reached.  Any unterminated tail
  // is discarded and reported.  This is intended for a duration-bounded live
  // receiver whose producer has already stopped cleanly.
  bool complete_on_finish = false;
  std::size_t queue_capacity_bytes = kDefaultRawStreamCaptureQueueBytes;
  std::size_t maximum_record_bytes = kMaxV2EncodedRecordSize + 1U;
};

struct RawStreamCaptureSnapshot {
  std::uint64_t maximum_bytes = 0;
  std::uint64_t accepted_bytes = 0;
  std::uint64_t written_bytes = 0;
  std::uint64_t discarded_prefix_bytes = 0;
  std::uint64_t discarded_partial_bytes = 0;
  std::uint64_t committed_chunks = 0;
  std::size_t queued_bytes = 0;
  std::size_t queue_high_water_bytes = 0;
  bool start_boundary_seen = false;
  bool target_boundary_reached = false;
  bool completed_on_finish = false;
  bool finished = false;
  bool complete = false;
  bool failed = false;
  std::string error;
};

// The callback must commit the whole delimiter-terminated chunk or leave its
// destination at the preceding delimiter when it returns false. This overload
// exists for deterministic offline failure injection; production code should
// use the path-backed constructor.
struct RawStreamCaptureIo {
  std::function<bool(const std::uint8_t*, std::size_t, std::string&)>
      commit_chunk;
  std::function<bool(std::string&)> finish;
};

// Captures exact received bytes without parsing or re-encoding them. Input
// before the first COBS zero delimiter is discarded. The delimiter itself is
// the first output byte, and every later queue item ends in a zero delimiter.
// Once maximum_bytes is reached, capture extends through that record's next
// delimiter. The producer-facing feed() path never performs file I/O.
class RawStreamCapture {
 public:
  explicit RawStreamCapture(RawStreamCaptureOptions options);
  RawStreamCapture(RawStreamCaptureOptions options, RawStreamCaptureIo io);
  ~RawStreamCapture();

  RawStreamCapture(const RawStreamCapture&) = delete;
  RawStreamCapture& operator=(const RawStreamCapture&) = delete;

  void feed(const std::uint8_t* data, std::size_t size) noexcept;

  // Discard only an unterminated record after a USB disconnect and wait for a
  // delimiter before accepting bytes from the next connection.
  void reset_input_alignment() noexcept;

  // Drains complete queued records and finalizes the sink. Returns true only
  // when the requested byte threshold and its closing delimiter were written.
  bool finish() noexcept;

  [[nodiscard]] bool terminal() const noexcept;
  [[nodiscard]] RawStreamCaptureSnapshot snapshot() const;

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace orbvi::usb
