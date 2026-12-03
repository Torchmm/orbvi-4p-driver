#include "orbvi_usb/stream_parser.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>

namespace orbvi::usb {

namespace {

std::uint64_t steady_now_ns() {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

// Decode one COBS record directly into the final Message payload.  The old
// path first materialized a second full decoded record and then copied the
// payload a third time into Message.  Four RAW10 records are about 7 MiB per
// sync group, so that extra copy ran in the libusb event thread and could
// throttle completed-transfer resubmission.
bool decode_v2_record_direct(const std::uint8_t* encoded,
                             std::size_t encoded_size,
                             MessageHeader& header,
                             std::vector<std::uint8_t>& payload,
                             std::string& error) {
  payload.clear();
  if (!encoded || encoded_size == 0) {
    error = "empty or null COBS frame";
    return false;
  }

  std::array<std::uint8_t, kWireHeaderV2Size> header_bytes{};
  std::size_t decoded_size = 0;
  bool header_ready = false;

  const auto append_decoded = [&](const std::uint8_t* bytes,
                                  std::size_t size) -> bool {
    if (size == 0) return true;

    if (!header_ready) {
      const std::size_t header_remaining = kWireHeaderV2Size - decoded_size;
      const std::size_t header_copy = std::min(size, header_remaining);
      std::memcpy(header_bytes.data() + decoded_size, bytes, header_copy);
      decoded_size += header_copy;
      bytes += header_copy;
      size -= header_copy;
      if (decoded_size == kWireHeaderV2Size) {
        if (!decode_header_v2(header_bytes.data(), header_bytes.size(), header,
                              error)) {
          return false;
        }
        payload.reserve(header.payload_size);
        header_ready = true;
      }
    }

    if (size != 0) {
      if (size > static_cast<std::size_t>(header.payload_size) -
                     std::min(payload.size(),
                              static_cast<std::size_t>(header.payload_size))) {
        error = "COBS decoded record exceeds declared payload size";
        return false;
      }
      payload.insert(payload.end(), bytes, bytes + size);
      decoded_size += size;
    }
    return true;
  };

  std::size_t index = 0;
  while (index < encoded_size) {
    const std::uint8_t code = encoded[index++];
    if (code == 0) {
      error = "zero byte inside COBS frame";
      return false;
    }
    const std::size_t copy_size = static_cast<std::size_t>(code) - 1U;
    if (copy_size > encoded_size - index) {
      error = "truncated COBS block";
      return false;
    }
    if (!append_decoded(encoded + index, copy_size)) return false;
    index += copy_size;
    if (code != 0xffU && index < encoded_size) {
      constexpr std::uint8_t zero = 0;
      if (!append_decoded(&zero, 1U)) return false;
    }
  }

  if (!header_ready) {
    error = "COBS decoded record is shorter than the v2 header";
    return false;
  }
  if (payload.size() != header.payload_size) {
    error = "COBS decoded record has an unexpected payload size";
    return false;
  }
  error.clear();
  return true;
}

}  // namespace

StreamParser::StreamParser(Handler handler, ProtocolMode mode,
                           SessionHandler session_handler,
                           bool defer_image_payload_crc)
    : handler_(std::move(handler)),
      session_handler_(std::move(session_handler)),
      mode_(mode),
      defer_image_payload_crc_(defer_image_payload_crc) {
  if (!handler_) throw std::invalid_argument("StreamParser handler is empty");
  buffer_.reserve(1024U * 1024U);
  encoded_frame_.reserve(1024U * 1024U);
}

void StreamParser::feed(const std::uint8_t* data, std::size_t size) {
  if (size == 0) return;
  if (!data) throw std::invalid_argument("StreamParser received null data");
  if (mode_ == ProtocolMode::v2) {
    feed_v2(data, size);
    return;
  }
  if (offset_ > 0 && offset_ + size > buffer_.capacity()) compact();
  buffer_.insert(buffer_.end(), data, data + size);
  parse_v1();
}

void StreamParser::reset() {
  buffer_.clear();
  offset_ = 0;
  encoded_frame_.clear();
  discard_until_delimiter_ = false;
  session_active_ = false;
  active_session_id_ = SessionId{};
  active_session_info_ = SessionInfo{};
  have_expected_sequence_ = false;
  expected_sequence_ = 0;
}

void StreamParser::clear_statistics() noexcept {
  malformed_headers_ = 0;
  discarded_bytes_ = 0;
  checksum_errors_ = 0;
  session_changes_ = 0;
  inactive_session_records_ = 0;
  sequence_errors_ = 0;
  sequence_gaps_ = 0;
}

std::size_t StreamParser::buffered_bytes() const noexcept {
  if (mode_ == ProtocolMode::v2) return encoded_frame_.size();
  return buffer_.size() - offset_;
}

void StreamParser::parse_v1() {
  for (;;) {
    const std::size_t available = buffer_.size() - offset_;
    if (available < kWireHeaderV1Size) break;

    const auto begin = buffer_.begin() + static_cast<std::ptrdiff_t>(offset_);
    const auto magic =
        std::search(begin, buffer_.end(), kMagic.begin(), kMagic.end());
    if (magic == buffer_.end()) {
      // Retain a possible split magic prefix at the end of this USB chunk.
      const std::size_t keep = std::min<std::size_t>(kMagic.size() - 1, available);
      discarded_bytes_ += available - keep;
      offset_ = buffer_.size() - keep;
      break;
    }
    const std::size_t magic_offset =
        static_cast<std::size_t>(std::distance(buffer_.begin(), magic));
    if (magic_offset != offset_) {
      discarded_bytes_ += magic_offset - offset_;
      offset_ = magic_offset;
    }
    if (buffer_.size() - offset_ < kWireHeaderV1Size) break;

    MessageHeader header;
    std::string error;
    if (!decode_header(buffer_.data() + offset_, kWireHeaderV1Size, header,
                       error)) {
      ++malformed_headers_;
      ++discarded_bytes_;
      ++offset_;
      continue;
    }
    const std::size_t message_size = kWireHeaderV1Size + header.payload_size;
    if (buffer_.size() - offset_ < message_size) break;

    Message message;
    message.header = header;
    message.host_receive_steady_ns = steady_now_ns();
    const std::uint8_t* payload =
        buffer_.data() + offset_ + kWireHeaderV1Size;
    message.payload.assign(payload, payload + header.payload_size);
    offset_ += message_size;
    handler_(std::move(message));

    if (offset_ >= 4U * 1024U * 1024U || offset_ == buffer_.size()) compact();
  }
  if (offset_ >= 4U * 1024U * 1024U) compact();
}

void StreamParser::compact() {
  if (offset_ == 0) return;
  if (offset_ >= buffer_.size()) {
    buffer_.clear();
  } else {
    buffer_.erase(buffer_.begin(),
                  buffer_.begin() + static_cast<std::ptrdiff_t>(offset_));
  }
  offset_ = 0;
}

void StreamParser::feed_v2(const std::uint8_t* data, std::size_t size) {
  const std::uint8_t* cursor = data;
  const std::uint8_t* const end = data + size;
  while (cursor != end) {
    const std::uint8_t* delimiter = std::find(cursor, end, std::uint8_t{0});
    const std::size_t segment_size =
        static_cast<std::size_t>(delimiter - cursor);
    if (discard_until_delimiter_) {
      discarded_bytes_ += segment_size;
    } else if (segment_size >
               kMaxV2EncodedRecordSize -
                   std::min(encoded_frame_.size(), kMaxV2EncodedRecordSize)) {
      discarded_bytes_ += encoded_frame_.size() + segment_size;
      encoded_frame_.clear();
      discard_until_delimiter_ = true;
      ++malformed_headers_;
    } else {
      encoded_frame_.insert(encoded_frame_.end(), cursor, delimiter);
    }

    if (delimiter == end) return;
    if (discard_until_delimiter_) {
      discard_until_delimiter_ = false;
      encoded_frame_.clear();
    } else if (!encoded_frame_.empty()) {
      process_v2_frame();
      encoded_frame_.clear();
    }
    cursor = delimiter + 1;
  }
}

bool StreamParser::accept_v2_sequence(std::uint64_t sequence,
                                      bool new_session) {
  if (sequence == std::numeric_limits<std::uint64_t>::max()) {
    ++sequence_errors_;
    return false;
  }
  if (new_session || !have_expected_sequence_) {
    expected_sequence_ = sequence + 1U;
    have_expected_sequence_ = true;
    return true;
  }
  if (sequence < expected_sequence_) {
    ++sequence_errors_;
    return false;
  }
  if (sequence > expected_sequence_) {
    sequence_gaps_ += sequence - expected_sequence_;
  }
  expected_sequence_ = sequence + 1U;
  return true;
}

void StreamParser::process_v2_frame() {
  std::string error;
  Message message;
  if (!decode_v2_record_direct(encoded_frame_.data(), encoded_frame_.size(),
                               message.header, message.payload, error)) {
    ++malformed_headers_;
    if (error.find("CRC") != std::string::npos) ++checksum_errors_;
    discarded_bytes_ += encoded_frame_.size() + 1U;
    return;
  }
  const MessageHeader& header = message.header;
  const std::uint8_t* payload = message.payload.data();
  if (!(defer_image_payload_crc_ && header.type == MessageType::image) &&
      header.payload_crc32 !=
      crc32_iso_hdlc(payload, header.payload_size)) {
    ++checksum_errors_;
    discarded_bytes_ += encoded_frame_.size() + 1U;
    return;
  }

  if (header.type == MessageType::session) {
    SessionInfo info;
    if (!decode_session_payload(payload, header.payload_size, info, error)) {
      ++malformed_headers_;
      discarded_bytes_ += encoded_frame_.size() + 1U;
      return;
    }
    const bool initial = (header.flags & kV2FlagSessionInitial) != 0;
    if (!initial &&
        (info.capabilities & kSessionCapabilityPeriodicSession) == 0) {
      ++malformed_headers_;
      discarded_bytes_ += encoded_frame_.size() + 1U;
      return;
    }
    const bool changed =
        !session_active_ || header.session_id != active_session_id_;
    if (!changed) {
      if (initial || info != active_session_info_ ||
          !accept_v2_sequence(header.sequence, false)) {
        ++malformed_headers_;
        discarded_bytes_ += encoded_frame_.size() + 1U;
        return;
      }
    } else {
      if (!accept_v2_sequence(header.sequence, true)) {
        ++malformed_headers_;
        return;
      }
      session_active_ = true;
      active_session_id_ = header.session_id;
      active_session_info_ = info;
      ++session_changes_;
    }
    if (session_handler_) {
      SessionEvent event;
      event.session_id = header.session_id;
      event.info = info;
      event.sequence = header.sequence;
      event.initial = initial;
      event.changed = changed;
      event.late_attach = changed && !event.initial;
      session_handler_(event);
    }
    return;
  }

  if (!session_active_ || header.session_id != active_session_id_) {
    ++inactive_session_records_;
    discarded_bytes_ += encoded_frame_.size() + 1U;
    return;
  }
  if (!accept_v2_sequence(header.sequence, false)) {
    discarded_bytes_ += encoded_frame_.size() + 1U;
    return;
  }

  message.host_receive_steady_ns = steady_now_ns();
  handler_(std::move(message));
}

}  // namespace orbvi::usb
