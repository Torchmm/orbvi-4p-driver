#pragma once

#include <cstdint>
#include <string_view>

namespace orbvi::timesync {

// Produce a nonzero identity for one observer process lifetime. The board
// boot ID alone is insufficient because an ADB reconnect can restart the
// observer without rebooting the board.
std::uint64_t derive_process_session_id(std::string_view boot_id,
                                        std::uint64_t process_id,
                                        std::int64_t start_monotonic_ns);

}  // namespace orbvi::timesync
