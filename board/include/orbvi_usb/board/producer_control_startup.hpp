#pragma once

#include "orbvi_usb/board/async_publisher.hpp"

namespace orbvi::usb::board {

inline bool start_publisher_for_control_replies(
    AsyncPublisher& publisher, const PublisherOptions& options) {
  // The service relays ACK payloads as soon as the child exists. Its sole wire
  // writer must consume those payloads even while no camera group is ready.
  // Sensor enqueueing remains gated separately by the capture pipeline.
  if (!options.next_control_reply) return false;
  publisher.start();
  return true;
}

} // namespace orbvi::usb::board
