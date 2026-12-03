#pragma once

#include "orbvi_usb/board/types.hpp"

#include <cstdint>
#include <string>

namespace orbvi::usb::board {

struct X5FrameIdCarrierResult {
  // Counts describe one producer packing attempt.  A verified carrier exactly
  // matched uint16_t(frame_id); normalized means its non-RAW10 upper bits were
  // removed before packing; mismatch means verification failed.
  bool verified = false;
  bool normalized = false;
  bool mismatch = false;
};

// Convert one owned producer frame without changing camera/frame/timestamp/CFA
// metadata. target_stride==0 selects the tight row size. RAW8 is rejected.
// Output is assigned only after the complete conversion succeeds.
bool convert_raw10_frame(const OwnedRawFrame& input,
                         RawPixelFormat target_format,
                         std::uint32_t target_stride,
                         OwnedRawFrame& output, std::string& error);

// Pack the X5 VIN producer's RAW10_LE16_LSB buffer after verifying its frame-ID
// carrier.  VIN replaces the native sensor sample at (row 0, column 0) with
// uint16_t(frame_id), so that original sensor pixel is not recoverable.  Only
// that word may contain bits above bit 9; every other active pixel remains
// strictly canonical.  The generic convert_raw10_frame() path above never
// grants this exception.  Output is assigned only after complete success.
bool pack_x5_raw10_frame(const OwnedRawFrame& input, OwnedRawFrame& output,
                         X5FrameIdCarrierResult& carrier,
                         std::string& error);

// Convenience path intended for the producer's bandwidth-efficient wire mode.
// Converts every selected frame to tight MIPI packed RAW10 as one transaction;
// the input and output groups never contain a mix of container/packed frames.
bool pack_raw10_group(const RawFrameGroup& input, RawFrameGroup& output,
                      std::string& error);

}  // namespace orbvi::usb::board
