#pragma once

#include "orbvi_usb/protocol.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace orbvi::usb {

enum class ProtocolMode {
  legacy_v1,
  v2,
};

struct SessionEvent {
  SessionId session_id{};
  SessionInfo info{};
  std::uint64_t sequence = 0;
  bool initial = false;
  bool changed = false;
  bool late_attach = false;
};

class StreamParser {
 public:
  using Handler = std::function<void(Message&&)>;
  using SessionHandler = std::function<void(const SessionEvent&)>;

  explicit StreamParser(Handler handler,
                        ProtocolMode mode = ProtocolMode::legacy_v1,
                        SessionHandler session_handler = {},
                        bool defer_image_payload_crc = false);
  void feed(const std::uint8_t* data, std::size_t size);
  void reset();
  // Preserve framing/session state while beginning a fresh integrity window.
  // A controlled START acknowledgement is such a boundary: bytes queued by a
  // previous host process may have been discarded before that acknowledgement.
  void clear_statistics() noexcept;

  [[nodiscard]] std::uint64_t malformed_headers() const noexcept {
    return malformed_headers_;
  }
  [[nodiscard]] std::uint64_t discarded_bytes() const noexcept {
    return discarded_bytes_;
  }
  [[nodiscard]] std::uint64_t checksum_errors() const noexcept {
    return checksum_errors_;
  }
  [[nodiscard]] std::uint64_t session_changes() const noexcept {
    return session_changes_;
  }
  [[nodiscard]] std::uint64_t inactive_session_records() const noexcept {
    return inactive_session_records_;
  }
  [[nodiscard]] std::uint64_t sequence_errors() const noexcept {
    return sequence_errors_;
  }
  [[nodiscard]] std::uint64_t sequence_gaps() const noexcept {
    return sequence_gaps_;
  }
  [[nodiscard]] std::size_t buffered_bytes() const noexcept;
  [[nodiscard]] ProtocolMode mode() const noexcept { return mode_; }
  [[nodiscard]] bool has_active_session() const noexcept {
    return session_active_;
  }
  [[nodiscard]] const SessionId& active_session_id() const noexcept {
    return active_session_id_;
  }
  [[nodiscard]] const SessionInfo& active_session_info() const noexcept {
    return active_session_info_;
  }

 private:
  void parse_v1();
  void compact();
  void feed_v2(const std::uint8_t* data, std::size_t size);
  void process_v2_frame();
  bool accept_v2_sequence(std::uint64_t sequence, bool new_session);

  Handler handler_;
  SessionHandler session_handler_;
  ProtocolMode mode_ = ProtocolMode::legacy_v1;
  std::vector<std::uint8_t> buffer_;
  std::size_t offset_ = 0;
  std::vector<std::uint8_t> encoded_frame_;
  bool discard_until_delimiter_ = false;
  bool defer_image_payload_crc_ = false;
  bool session_active_ = false;
  SessionId active_session_id_{};
  SessionInfo active_session_info_{};
  bool have_expected_sequence_ = false;
  std::uint64_t expected_sequence_ = 0;
  std::uint64_t malformed_headers_ = 0;
  std::uint64_t discarded_bytes_ = 0;
  std::uint64_t checksum_errors_ = 0;
  std::uint64_t session_changes_ = 0;
  std::uint64_t inactive_session_records_ = 0;
  std::uint64_t sequence_errors_ = 0;
  std::uint64_t sequence_gaps_ = 0;
};

}  // namespace orbvi::usb
