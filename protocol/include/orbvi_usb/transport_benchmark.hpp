#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace orbvi::usb::transport_benchmark {

constexpr std::array<std::uint8_t, 8> kMagic{
    {'X', '5', 'T', 'P', 'E', 'R', 'F', '1'}};
constexpr std::uint32_t kVersion = 1;
constexpr std::size_t kHeaderSize = 48;
constexpr std::size_t kMinimumBlockSize = 4096;
constexpr std::size_t kMaximumBlockSize = 16U * 1024U * 1024U;

struct Header {
  std::uint32_t block_size = 0;
  std::uint32_t payload_size = 0;
  std::uint64_t sequence = 0;
  std::uint32_t payload_crc32 = 0;
};

// The payload is intentionally identical in every block. The board builds it
// once, so this benchmark measures Unix-socket/x5-bulkd/FunctionFS/USB rather
// than camera capture, RAW10 packing, or per-block payload generation.
void fill_payload(std::uint8_t* data, std::size_t size) noexcept;

std::vector<std::uint8_t> make_block(std::size_t block_size,
                                     std::uint64_t sequence);

// Update only the sequence-dependent header fields of a block previously
// returned by make_block(). Payload bytes and their CRC remain unchanged.
bool set_block_sequence(std::vector<std::uint8_t>& block,
                        std::uint64_t sequence,
                        std::string& error) noexcept;

bool decode_header(const std::uint8_t* data, std::size_t size, Header& output,
                   std::string& error) noexcept;

enum class VerifyMode {
  headers,
  full,
};

struct VerifierMetrics {
  std::uint64_t input_bytes = 0;
  std::uint64_t valid_blocks = 0;
  std::uint64_t valid_wire_bytes = 0;
  std::uint64_t valid_payload_bytes = 0;
  std::uint64_t discarded_prefix_bytes = 0;
  std::uint64_t header_errors = 0;
  std::uint64_t payload_errors = 0;
  std::uint64_t sequence_gaps = 0;
  std::uint64_t sequence_reorders = 0;
  std::size_t buffered_bytes = 0;
};

// Incremental verifier for an arbitrary libusb transfer split. It scans to the
// first benchmark magic, validates a fixed-size header and consumes exactly one
// complete block at a time. Memory is bounded to roughly two blocks plus the
// largest feed() call when expected_block_size is within the public limit.
class StreamVerifier {
 public:
  explicit StreamVerifier(std::size_t expected_block_size,
                          VerifyMode mode = VerifyMode::full);

  void feed(const std::uint8_t* data, std::size_t size);
  [[nodiscard]] VerifierMetrics metrics() const noexcept;

 private:
  void process();
  void compact();

  std::size_t expected_block_size_ = 0;
  VerifyMode mode_ = VerifyMode::full;
  std::vector<std::uint8_t> expected_payload_;
  std::vector<std::uint8_t> buffer_;
  std::size_t offset_ = 0;
  VerifierMetrics metrics_;
  bool have_sequence_ = false;
  std::uint64_t last_sequence_ = 0;
};

}  // namespace orbvi::usb::transport_benchmark
