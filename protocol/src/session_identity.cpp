#include "orbvi_timesync/session_identity.hpp"

#include <stdexcept>

namespace orbvi::timesync {
namespace {

constexpr std::uint64_t kFnvOffset = 1469598103934665603ULL;
constexpr std::uint64_t kFnvPrime = 1099511628211ULL;

void hash_byte(std::uint64_t& hash, std::uint8_t value) noexcept {
  hash ^= value;
  hash *= kFnvPrime;
}

void hash_uint64(std::uint64_t& hash, std::uint64_t value) noexcept {
  // Fixed byte order makes the identity deterministic across host/board
  // architectures and avoids ambiguous text concatenation.
  for (unsigned shift = 0; shift < 64; shift += 8) {
    hash_byte(hash, static_cast<std::uint8_t>((value >> shift) & 0xffU));
  }
}

}  // namespace

std::uint64_t derive_process_session_id(std::string_view boot_id,
                                        std::uint64_t process_id,
                                        std::int64_t start_monotonic_ns) {
  if (boot_id.empty() || process_id == 0 || start_monotonic_ns <= 0) {
    throw std::invalid_argument(
        "session identity requires boot ID, PID and positive monotonic time");
  }
  std::uint64_t hash = kFnvOffset;
  for (const unsigned char value : boot_id) hash_byte(hash, value);
  hash_byte(hash, 0);
  hash_uint64(hash, process_id);
  hash_uint64(hash, static_cast<std::uint64_t>(start_monotonic_ns));
  return hash == 0 ? 1 : hash;
}

}  // namespace orbvi::timesync
