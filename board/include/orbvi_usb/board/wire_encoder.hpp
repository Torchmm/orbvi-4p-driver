#pragma once

#include "orbvi_usb/board/types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace orbvi::usb::board {

constexpr std::size_t kV2HeaderSize = 56;
constexpr std::size_t kSessionPayloadSize = 64;
constexpr std::size_t kImagePayloadDescriptorSize = 64;
constexpr std::size_t kImuV2PayloadSize = 96;
constexpr std::size_t kImuV3PayloadSize = 168;

// Independent board-side implementation of X5US v2 encoding.  Host tests feed
// the resulting bytes through the host parser, preventing two copies of the
// wire format from drifting silently.
class WireEncoder {
 public:
  WireEncoder(std::array<std::uint8_t, 16> session_id,
              const SessionMetadata& metadata);

  [[nodiscard]] const std::array<std::uint8_t, 16>& session_id() const noexcept {
    return session_id_;
  }
  [[nodiscard]] std::uint64_t next_sequence() const noexcept {
    return next_sequence_;
  }

  // Encoded records contain COBS(record) followed by one zero delimiter.  The
  // caller must additionally send a single zero before initial_session() on a
  // newly connected Unix stream to terminate a predecessor's partial record.
  std::vector<std::uint8_t> initial_session();
  std::vector<std::uint8_t> periodic_session();
  std::vector<std::uint8_t> image(const OwnedRawFrame& frame,
                                  std::uint32_t group_id);
  // Build one image record for an explicitly reserved sequence without
  // mutating encoder state. This is safe to call concurrently on the same
  // encoder after initial_session() and lets a group coordinator encode all
  // selected cameras in parallel. The sequence range must be committed only
  // after every camera succeeded.
  std::vector<std::uint8_t> image_at_sequence(
      const OwnedRawFrame& frame, std::uint32_t group_id,
      std::uint64_t sequence,
      const TimeSyncMetadata* time_sync_override = nullptr) const;
  // Atomically advance the live sequence cursor for a fully prepared group.
  // A stale first_sequence is rejected, preventing overlapping preparations
  // from silently corrupting the global X5US order.
  void commit_image_sequences(std::uint64_t first_sequence,
                              std::size_t count);
  std::vector<std::uint8_t> imu(const ImuSample& sample);
  // Encode into caller-owned storage. Repeated calls reuse output.capacity()
  // while preserving the exact bytes and sequence semantics of imu(sample).
  void imu(const ImuSample& sample, std::vector<std::uint8_t>& output);
  std::vector<std::uint8_t> command(const std::vector<std::uint8_t>& payload,
                                    std::uint64_t monotonic_timestamp_ns);

 private:
  std::vector<std::uint8_t> session(bool initial);
  std::vector<std::uint8_t> record(std::uint8_t type, std::uint8_t flags,
                                   std::uint64_t sequence,
                                   std::uint64_t timestamp_ns,
                                   const std::uint8_t* payload,
                                   std::size_t payload_size) const;
  void record(std::uint8_t type, std::uint8_t flags,
              std::uint64_t sequence, std::uint64_t timestamp_ns,
              const std::uint8_t* payload, std::size_t payload_size,
              std::vector<std::uint8_t>& output) const;

  std::array<std::uint8_t, 16> session_id_{};
  SessionMetadata metadata_;
  std::uint64_t next_sequence_ = 0;
  bool initial_emitted_ = false;
};

std::vector<std::uint8_t> cobs_encode(const std::uint8_t* data,
                                      std::size_t size);

// Returns CRC-32/ISO-HDLC(prefix || suffix) from the finalized CRC values of
// prefix and suffix without reading either buffer. suffix_size is measured in
// bytes. This has the same combine semantics as zlib's crc32_combine().
std::uint32_t crc32_combine_iso_hdlc(std::uint32_t prefix_crc,
                                     std::uint32_t suffix_crc,
                                     std::size_t suffix_size) noexcept;

bool parse_linux_boot_id(const std::string& text,
                         std::array<std::uint8_t, 16>& output) noexcept;

}  // namespace orbvi::usb::board
