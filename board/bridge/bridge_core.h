/* SPDX-License-Identifier: MIT */
#ifndef ORBVI_X5_BULK_BRIDGE_CORE_H
#define ORBVI_X5_BULK_BRIDGE_CORE_H

#include <signal.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * These blobs are byte-for-byte compatible with the descriptors embedded in
 * the vendor x5-bulkd (SHA256 08323f7b...).  Keeping them in the data-plane
 * implementation makes descriptor drift visible to the offline tests.
 */
extern const uint8_t x5_bulk_descriptors[];
extern const size_t x5_bulk_descriptors_size;
extern const uint8_t x5_bulk_strings[];
extern const size_t x5_bulk_strings_size;

struct x5_bridge_pump_options {
  size_t chunk_bytes;
  int coalesce_ms;
  int poll_ms;
  volatile sig_atomic_t *stop;
};

struct x5_bridge_pump_metrics {
  uint64_t bytes;
  uint64_t source_calls;
  uint64_t sink_calls;
  uint64_t coalesced_chunks;
};

/*
 * Pump a Unix SOCK_STREAM into the FunctionFS IN endpoint.  The implementation
 * coalesces stream fragments into large endpoint writes without interpreting
 * or changing application framing.
 */
int x5_bridge_pump_socket_to_fd(
    int socket_fd, int sink_fd, const struct x5_bridge_pump_options *options,
    struct x5_bridge_pump_metrics *metrics);

/* Pump FunctionFS OUT bytes back to the same Unix SOCK_STREAM client. */
int x5_bridge_pump_fd_to_socket(
    int source_fd, int socket_fd, const struct x5_bridge_pump_options *options,
    struct x5_bridge_pump_metrics *metrics);

#ifdef __cplusplus
}
#endif

#endif
