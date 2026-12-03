#include "orbvi_usb/transport_benchmark.hpp"

#include "orbvi_usb/protocol.hpp"

#include <algorithm>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace orbvi::usb::transport_benchmark {
namespace {

constexpr std::size_t kVersionOffset = 8;
constexpr std::size_t kHeaderSizeOffset = 12;
constexpr std::size_t kBlockSizeOffset = 16;
constexpr std::size_t kPayloadSizeOffset = 20;
constexpr std::size_t kSequenceOffset = 24;
constexpr std::size_t kSequenceComplementOffset = 32;
constexpr std::size_t kPayloadCrcOffset = 40;
constexpr std::size_t kHeaderCrcOffset = 44;

std::uint32_t header_crc(const std::uint8_t* header) noexcept {
  return crc32_iso_hdlc(header, kHeaderCrcOffset);
}

bool valid_block_size(std::size_t block_size) noexcept {
  return block_size >= kMinimumBlockSize && block_size <= kMaximumBlockSize &&
         block_size <= std::numeric_limits<std::uint32_t>::max();
}

}  // namespace

void fill_payload(std::uint8_t* data, std::size_t size) noexcept {
  if (!data) return;
  // This has no hidden all-zero region, yet is cheap to construct once. The
  // verifier precomputes the same bytes and uses memcmp in its timed path.
  for (std::size_t index = 0; index < size; ++index) {
    const std::uint64_t value =
        (static_cast<std::uint64_t>(index) * 131U + 17U) ^ (index >> 8U) ^
        (index >> 16U);
    data[index] = static_cast<std::uint8_t>(value & 0xffU);
  }
}

std::vector<std::uint8_t> make_block(std::size_t block_size,
                                     std::uint64_t sequence) {
  if (!valid_block_size(block_size)) {
    throw std::invalid_argument("transport benchmark block size is out of range");
  }
  std::vector<std::uint8_t> result(block_size, 0);
  std::copy(kMagic.begin(), kMagic.end(), result.begin());
  store_le32(result.data() + kVersionOffset, kVersion);
  store_le32(result.data() + kHeaderSizeOffset,
             static_cast<std::uint32_t>(kHeaderSize));
  store_le32(result.data() + kBlockSizeOffset,
             static_cast<std::uint32_t>(block_size));
  store_le32(result.data() + kPayloadSizeOffset,
             static_cast<std::uint32_t>(block_size - kHeaderSize));
  fill_payload(result.data() + kHeaderSize, block_size - kHeaderSize);
  store_le32(result.data() + kPayloadCrcOffset,
             crc32_iso_hdlc(result.data() + kHeaderSize,
                            block_size - kHeaderSize));
  std::string error;
  if (!set_block_sequence(result, sequence, error)) {
    throw std::logic_error(error);
  }
  return result;
}

bool set_block_sequence(std::vector<std::uint8_t>& block,
                        std::uint64_t sequence,
                        std::string& error) noexcept {
  if (!valid_block_size(block.size()) || block.size() < kHeaderSize ||
      !std::equal(kMagic.begin(), kMagic.end(), block.begin()) ||
      load_le32(block.data() + kVersionOffset) != kVersion ||
      load_le32(block.data() + kHeaderSizeOffset) != kHeaderSize ||
      load_le32(block.data() + kBlockSizeOffset) != block.size() ||
      load_le32(block.data() + kPayloadSizeOffset) !=
          block.size() - kHeaderSize) {
    error = "invalid transport benchmark block template";
    return false;
  }
  store_le64(block.data() + kSequenceOffset, sequence);
  store_le64(block.data() + kSequenceComplementOffset, ~sequence);
  store_le32(block.data() + kHeaderCrcOffset, header_crc(block.data()));
  error.clear();
  return true;
}

bool decode_header(const std::uint8_t* data, std::size_t size, Header& output,
                   std::string& error) noexcept {
  if (!data || size < kHeaderSize) {
    error = "truncated transport benchmark header";
    return false;
  }
  if (!std::equal(kMagic.begin(), kMagic.end(), data)) {
    error = "transport benchmark magic mismatch";
    return false;
  }
  if (load_le32(data + kVersionOffset) != kVersion) {
    error = "unsupported transport benchmark version";
    return false;
  }
  if (load_le32(data + kHeaderSizeOffset) != kHeaderSize) {
    error = "transport benchmark header size mismatch";
    return false;
  }
  const std::uint32_t block_size = load_le32(data + kBlockSizeOffset);
  const std::uint32_t payload_size = load_le32(data + kPayloadSizeOffset);
  if (!valid_block_size(block_size) ||
      payload_size != block_size - kHeaderSize) {
    error = "invalid transport benchmark payload or block size";
    return false;
  }
  const std::uint64_t sequence = load_le64(data + kSequenceOffset);
  if (load_le64(data + kSequenceComplementOffset) != ~sequence) {
    error = "transport benchmark sequence complement mismatch";
    return false;
  }
  if (load_le32(data + kHeaderCrcOffset) != header_crc(data)) {
    error = "transport benchmark header CRC mismatch";
    return false;
  }
  output.block_size = block_size;
  output.payload_size = payload_size;
  output.sequence = sequence;
  output.payload_crc32 = load_le32(data + kPayloadCrcOffset);
  error.clear();
  return true;
}

StreamVerifier::StreamVerifier(std::size_t expected_block_size, VerifyMode mode)
    : expected_block_size_(expected_block_size), mode_(mode) {
  if (!valid_block_size(expected_block_size_)) {
    throw std::invalid_argument("transport benchmark block size is out of range");
  }
  if (mode_ == VerifyMode::full) {
    expected_payload_.resize(expected_block_size_ - kHeaderSize);
    fill_payload(expected_payload_.data(), expected_payload_.size());
  }
  buffer_.reserve(expected_block_size_ * 2U);
}

void StreamVerifier::feed(const std::uint8_t* data, std::size_t size) {
  if (size != 0 && !data) {
    throw std::invalid_argument("null transport benchmark input");
  }
  if (size > std::numeric_limits<std::uint64_t>::max() - metrics_.input_bytes) {
    throw std::overflow_error("transport benchmark input counter overflow");
  }
  metrics_.input_bytes += size;
  if (size != 0) buffer_.insert(buffer_.end(), data, data + size);
  process();
  compact();
  metrics_.buffered_bytes = buffer_.size() - offset_;
}

VerifierMetrics StreamVerifier::metrics() const noexcept {
  VerifierMetrics result = metrics_;
  result.buffered_bytes = buffer_.size() - offset_;
  return result;
}

void StreamVerifier::process() {
  for (;;) {
    const std::size_t available = buffer_.size() - offset_;
    if (available < kMagic.size()) return;
    const auto begin = buffer_.begin() + static_cast<std::ptrdiff_t>(offset_);
    const auto found = std::search(begin, buffer_.end(), kMagic.begin(),
                                   kMagic.end());
    if (found == buffer_.end()) {
      const std::size_t keep = kMagic.size() - 1U;
      const std::size_t discard = available > keep ? available - keep : 0U;
      offset_ += discard;
      metrics_.discarded_prefix_bytes += discard;
      return;
    }
    const auto skipped = static_cast<std::size_t>(found - begin);
    offset_ += skipped;
    metrics_.discarded_prefix_bytes += skipped;
    if (buffer_.size() - offset_ < kHeaderSize) return;

    Header header;
    std::string error;
    if (!decode_header(buffer_.data() + offset_, kHeaderSize, header, error) ||
        header.block_size != expected_block_size_) {
      ++metrics_.header_errors;
      ++metrics_.discarded_prefix_bytes;
      ++offset_;
      continue;
    }
    if (buffer_.size() - offset_ < header.block_size) return;

    const std::uint8_t* payload = buffer_.data() + offset_ + kHeaderSize;
    bool payload_valid = true;
    if (mode_ == VerifyMode::full) {
      payload_valid =
          std::memcmp(payload, expected_payload_.data(), header.payload_size) == 0 &&
          crc32_iso_hdlc(payload, header.payload_size) == header.payload_crc32;
    }
    if (!payload_valid) {
      ++metrics_.payload_errors;
    } else {
      if (have_sequence_) {
        const std::uint64_t expected = last_sequence_ + 1U;
        if (header.sequence != expected) {
          const std::uint64_t delta = header.sequence - expected;
          if (delta < (std::uint64_t{1} << 63U)) {
            metrics_.sequence_gaps += delta;
          } else {
            ++metrics_.sequence_reorders;
          }
        }
      }
      last_sequence_ = header.sequence;
      have_sequence_ = true;
      ++metrics_.valid_blocks;
      metrics_.valid_wire_bytes += header.block_size;
      metrics_.valid_payload_bytes += header.payload_size;
    }
    offset_ += header.block_size;
  }
}

void StreamVerifier::compact() {
  if (offset_ == 0) return;
  if (offset_ == buffer_.size()) {
    buffer_.clear();
    offset_ = 0;
    return;
  }
  if (offset_ >= expected_block_size_ || offset_ >= buffer_.size() / 2U) {
    buffer_.erase(buffer_.begin(),
                  buffer_.begin() + static_cast<std::ptrdiff_t>(offset_));
    offset_ = 0;
  }
}

}  // namespace orbvi::usb::transport_benchmark
