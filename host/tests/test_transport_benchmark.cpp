#include "orbvi_usb/transport_benchmark.hpp"

#include <algorithm>
#include <cstdlib>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

void check(bool condition) {
  if (!condition) std::abort();
}

}  // namespace

int main() {
  namespace benchmark = orbvi::usb::transport_benchmark;

  constexpr std::size_t block_size = 4096;
  auto block0 = benchmark::make_block(block_size, 0);
  auto block1 = benchmark::make_block(block_size, 1);
  auto block3 = benchmark::make_block(block_size, 3);

  benchmark::Header header;
  std::string error;
  check(benchmark::decode_header(block0.data(), block0.size(), header, error));
  check(header.block_size == block_size);
  check(header.payload_size == block_size - benchmark::kHeaderSize);
  check(header.sequence == 0);
  check(header.payload_crc32 != 0);

  check(benchmark::set_block_sequence(block0, 42, error));
  check(benchmark::decode_header(block0.data(), block0.size(), header, error));
  check(header.sequence == 42);
  check(benchmark::set_block_sequence(block0, 0, error));

  benchmark::StreamVerifier split_verifier(block_size);
  std::vector<std::uint8_t> stream;
  stream.insert(stream.end(), block0.begin(), block0.end());
  stream.insert(stream.end(), block1.begin(), block1.end());
  for (std::size_t offset = 0; offset < stream.size();) {
    const std::size_t count = std::min<std::size_t>(37, stream.size() - offset);
    split_verifier.feed(stream.data() + offset, count);
    offset += count;
  }
  auto metrics = split_verifier.metrics();
  check(metrics.input_bytes == stream.size());
  check(metrics.valid_blocks == 2);
  check(metrics.valid_wire_bytes == stream.size());
  check(metrics.valid_payload_bytes ==
         2 * (block_size - benchmark::kHeaderSize));
  check(metrics.buffered_bytes == 0);
  check(metrics.discarded_prefix_bytes == 0);
  check(metrics.header_errors == 0);
  check(metrics.payload_errors == 0);
  check(metrics.sequence_gaps == 0);
  check(metrics.sequence_reorders == 0);

  benchmark::StreamVerifier prefix_verifier(block_size);
  const std::vector<std::uint8_t> prefix{0xde, 0xad, 0xbe, 0xef, 'X', '5'};
  prefix_verifier.feed(prefix.data(), prefix.size());
  prefix_verifier.feed(block0.data(), block0.size());
  metrics = prefix_verifier.metrics();
  check(metrics.valid_blocks == 1);
  check(metrics.discarded_prefix_bytes == prefix.size());

  benchmark::StreamVerifier gap_verifier(block_size);
  gap_verifier.feed(block0.data(), block0.size());
  gap_verifier.feed(block3.data(), block3.size());
  metrics = gap_verifier.metrics();
  check(metrics.valid_blocks == 2);
  check(metrics.sequence_gaps == 2);

  auto corrupt_payload = block1;
  corrupt_payload.back() ^= 0x80U;
  benchmark::StreamVerifier payload_verifier(block_size);
  payload_verifier.feed(corrupt_payload.data(), corrupt_payload.size());
  metrics = payload_verifier.metrics();
  check(metrics.valid_blocks == 0);
  check(metrics.payload_errors == 1);
  check(metrics.buffered_bytes == 0);

  auto corrupt_payload_crc = block1;
  corrupt_payload_crc[40] ^= 0x01U;
  check(benchmark::set_block_sequence(corrupt_payload_crc, 1, error));
  benchmark::StreamVerifier crc_verifier(block_size);
  crc_verifier.feed(corrupt_payload_crc.data(), corrupt_payload_crc.size());
  metrics = crc_verifier.metrics();
  check(metrics.valid_blocks == 0);
  check(metrics.payload_errors == 1);

  benchmark::StreamVerifier headers_only(block_size,
                                         benchmark::VerifyMode::headers);
  headers_only.feed(corrupt_payload.data(), corrupt_payload.size());
  metrics = headers_only.metrics();
  check(metrics.valid_blocks == 1);
  check(metrics.payload_errors == 0);

  benchmark::StreamVerifier reorder_verifier(block_size);
  reorder_verifier.feed(block1.data(), block1.size());
  reorder_verifier.feed(block0.data(), block0.size());
  metrics = reorder_verifier.metrics();
  check(metrics.valid_blocks == 2);
  check(metrics.sequence_reorders == 1);

  auto corrupt_header = block0;
  corrupt_header[24] ^= 0x01U;
  benchmark::StreamVerifier resync_verifier(block_size);
  resync_verifier.feed(corrupt_header.data(), corrupt_header.size());
  resync_verifier.feed(block0.data(), block0.size());
  metrics = resync_verifier.metrics();
  check(metrics.header_errors == 1);
  check(metrics.valid_blocks == 1);
  check(metrics.discarded_prefix_bytes == block_size);

  bool threw = false;
  try {
    benchmark::StreamVerifier invalid(benchmark::kMinimumBlockSize - 1U);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  check(threw);
  return 0;
}
