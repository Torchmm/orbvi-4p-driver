#pragma once

#include <cstdint>
#include <string>

namespace orbvi::usb::board {

// Atomically allocate the next boot-scoped producer generation. The caller
// should place the file on /run so it naturally resets across Linux boots; the
// separately transmitted boot_id disambiguates those resets. Advisory flock
// serializes multiple producer processes and reconnecting publisher threads.
// A file created by this call starts at one. A pre-existing empty, malformed,
// symlink, or non-regular file fails closed rather than risking generation
// reuse; remove an empty file only after proving no producer is active.
std::uint64_t allocate_boot_generation(const std::string& path);

}  // namespace orbvi::usb::board
