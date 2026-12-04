#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace orbvi::usb {

// Host-to-board control requests use their own small fixed-size framing on
// Bulk OUT.  Bulk IN remains X5US v2 (SESSION/COMMAND acknowledgements plus
// image/IMU records).  A fixed frame makes the board parser independently
// resynchronizable after unplug, a truncated transfer, or an old client.
constexpr std::array<std::uint8_t, 4> kControlMagic{{'X', '5', 'U', 'C'}};
constexpr std::uint8_t kControlVersion = 1;
constexpr std::size_t kControlRequestSize = 40;
constexpr std::size_t kControlResponsePayloadSize = 40;

enum class ControlOpcode : std::uint8_t {
  start = 1,
  stop = 2,
  keepalive = 3,
  status = 4,
  get_parameters = 5,
  set_parameter = 6,
  save_parameters = 7,
  get_time_status = 8,
};

constexpr std::uint32_t kControlFlagExternalTrigger = 1U << 0U;
constexpr std::uint32_t kControlFlagSoftwareTrigger = 1U << 1U;
constexpr std::uint32_t kControlFlagPackedRaw10 = 1U << 2U;
constexpr std::uint32_t kControlProductionFlags =
    kControlFlagExternalTrigger | kControlFlagSoftwareTrigger |
    kControlFlagPackedRaw10;

struct ControlRequest {
  ControlOpcode opcode = ControlOpcode::status;
  std::uint64_t request_id = 0;
  std::uint32_t camera_mask = 0;
  std::uint32_t flags = 0;
  std::uint64_t maximum_skew_ns = 0;
  std::uint32_t lease_timeout_ms = 0;
};

enum class ControlStatus : std::uint32_t {
  accepted = 0,
  already_in_state = 1,
  invalid_request = 2,
  busy = 3,
  internal_error = 4,
  unsupported = 5,
  out_of_range = 6,
  revision_conflict = 7,
  storage_error = 8,
};

enum class ControlState : std::uint32_t {
  idle = 0,
  starting = 1,
  streaming = 2,
  stopping = 3,
  fault = 4,
};

struct ControlResponse {
  ControlOpcode opcode = ControlOpcode::status;
  ControlStatus status = ControlStatus::internal_error;
  ControlState state = ControlState::fault;
  std::uint64_t request_id = 0;
  std::uint32_t producer_pid = 0;
  std::uint32_t restart_count = 0;
  std::uint32_t detail_code = 0;
};

std::array<std::uint8_t, kControlRequestSize> encode_control_request(
    const ControlRequest& request);
bool decode_control_request(const std::uint8_t* data, std::size_t size,
                            ControlRequest& output,
                            std::string& error) noexcept;

std::array<std::uint8_t, kControlResponsePayloadSize>
encode_control_response_payload(const ControlResponse& response);
bool decode_control_response_payload(const std::uint8_t* data,
                                     std::size_t size,
                                     ControlResponse& output,
                                     std::string& error) noexcept;

// Incremental byte-stream parser with magic resynchronization.  It never
// treats a bad CRC or unknown opcode as a command.
class ControlRequestParser {
 public:
  using Handler = void (*)(const ControlRequest&, void*);

  ControlRequestParser(Handler handler, void* context);
  void feed(const std::uint8_t* data, std::size_t size);
  void reset();

  [[nodiscard]] std::uint64_t accepted() const noexcept { return accepted_; }
  [[nodiscard]] std::uint64_t rejected() const noexcept { return rejected_; }
  [[nodiscard]] std::uint64_t discarded_bytes() const noexcept {
    return discarded_bytes_;
  }

 private:
  void parse();

  Handler handler_ = nullptr;
  void* context_ = nullptr;
  std::vector<std::uint8_t> buffer_;
  std::uint64_t accepted_ = 0;
  std::uint64_t rejected_ = 0;
  std::uint64_t discarded_bytes_ = 0;
};

const char* to_string(ControlOpcode opcode) noexcept;
const char* to_string(ControlStatus status) noexcept;
const char* to_string(ControlState state) noexcept;

}  // namespace orbvi::usb
