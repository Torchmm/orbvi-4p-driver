/* SPDX-License-Identifier: MIT */
#define _GNU_SOURCE

#include "bridge_core.h"

#include <errno.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

enum { TEST_BYTES = 32 * 1024 * 1024 + 731 };

struct pump_state {
  int source;
  int sink;
  volatile sig_atomic_t stop;
  struct x5_bridge_pump_metrics metrics;
  int result;
  int saved_errno;
};

static uint8_t pattern(size_t offset) {
  uint64_t value = (uint64_t)offset * UINT64_C(0x9e3779b97f4a7c15);
  value ^= value >> 29U;
  value *= UINT64_C(0xbf58476d1ce4e5b9);
  return (uint8_t)(value >> 37U);
}

static void *run_socket_to_fd(void *opaque) {
  struct pump_state *state = (struct pump_state *)opaque;
  const struct x5_bridge_pump_options options = {
      .chunk_bytes = 1024U * 1024U,
      .coalesce_ms = 1,
      .poll_ms = 50,
      .stop = &state->stop,
  };
  state->result = x5_bridge_pump_socket_to_fd(
      state->source, state->sink, &options, &state->metrics);
  state->saved_errno = errno;
  return NULL;
}

static void *run_fd_to_socket(void *opaque) {
  struct pump_state *state = (struct pump_state *)opaque;
  const struct x5_bridge_pump_options options = {
      .chunk_bytes = 256U * 1024U,
      .coalesce_ms = 0,
      .poll_ms = 50,
      .stop = &state->stop,
  };
  state->result = x5_bridge_pump_fd_to_socket(
      state->source, state->sink, &options, &state->metrics);
  state->saved_errno = errno;
  return NULL;
}

static int send_fragmented(int fd, const uint8_t *data, size_t size) {
  size_t offset = 0;
  size_t fragment = 97;
  while (offset < size) {
    size_t count = fragment;
    if (count > size - offset) {
      count = size - offset;
    }
    const ssize_t written = write(fd, data + offset, count);
    if (written > 0) {
      offset += (size_t)written;
      fragment = (fragment * 17U + 23U) % 65521U + 1U;
      continue;
    }
    if (written < 0 && errno == EINTR) {
      continue;
    }
    return -1;
  }
  return 0;
}

static int test_descriptors(void) {
  if (x5_bulk_descriptors_size != 105U || x5_bulk_strings_size != 33U) {
    return -1;
  }
  if (x5_bulk_descriptors[0] != 3U || x5_bulk_descriptors[4] != 105U ||
      x5_bulk_descriptors[29] != 0xffU || x5_bulk_descriptors[30] != 0x58U ||
      x5_bulk_descriptors[31] != 0x35U ||
      memcmp(x5_bulk_strings + 18U, "X5 Custom Bulk", 15U) != 0) {
    return -1;
  }
  return 0;
}

static int test_stream_integrity(void) {
  int sockets[2];
  if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, sockets) != 0) {
    return -1;
  }
  char temporary[] = "/tmp/orbvi-x5-bridge-test-XXXXXX";
  const int sink = mkstemp(temporary);
  if (sink < 0) {
    close(sockets[0]);
    close(sockets[1]);
    return -1;
  }
  unlink(temporary);

  uint8_t *expected = malloc(TEST_BYTES);
  uint8_t *actual = malloc(TEST_BYTES);
  if (expected == NULL || actual == NULL) {
    free(expected);
    free(actual);
    close(sink);
    close(sockets[0]);
    close(sockets[1]);
    return -1;
  }
  for (size_t index = 0; index < TEST_BYTES; ++index) {
    expected[index] = pattern(index);
  }

  struct pump_state state = {.source = sockets[1], .sink = sink};
  pthread_t thread;
  if (pthread_create(&thread, NULL, run_socket_to_fd, &state) != 0) {
    free(expected);
    free(actual);
    close(sink);
    close(sockets[0]);
    close(sockets[1]);
    return -1;
  }
  int result = send_fragmented(sockets[0], expected, TEST_BYTES);
  close(sockets[0]);
  sockets[0] = -1;
  pthread_join(thread, NULL);
  if (result == 0 && state.result != 0) {
    errno = state.saved_errno;
    result = -1;
  }
  if (result == 0 && state.metrics.bytes != TEST_BYTES) {
    errno = EIO;
    result = -1;
  }
  if (result == 0 && lseek(sink, 0, SEEK_SET) < 0) {
    result = -1;
  }
  size_t offset = 0;
  while (result == 0 && offset < TEST_BYTES) {
    const ssize_t count = read(sink, actual + offset, TEST_BYTES - offset);
    if (count > 0) {
      offset += (size_t)count;
    } else if (count < 0 && errno == EINTR) {
      continue;
    } else {
      result = -1;
    }
  }
  if (result == 0 && memcmp(expected, actual, TEST_BYTES) != 0) {
    errno = EILSEQ;
    result = -1;
  }
  if (result == 0 && state.metrics.sink_calls >= state.metrics.source_calls) {
    fprintf(stderr,
            "expected coalescing, source_calls=%llu sink_calls=%llu\n",
            (unsigned long long)state.metrics.source_calls,
            (unsigned long long)state.metrics.sink_calls);
    errno = EIO;
    result = -1;
  }

  free(expected);
  free(actual);
  close(sink);
  if (sockets[0] >= 0) {
    close(sockets[0]);
  }
  close(sockets[1]);
  return result;
}

static int test_reverse_stream_integrity(void) {
  int sockets[2];
  if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, sockets) != 0) {
    return -1;
  }
  char temporary[] = "/tmp/orbvi-x5-bridge-reverse-XXXXXX";
  const int source = mkstemp(temporary);
  if (source < 0) {
    close(sockets[0]);
    close(sockets[1]);
    return -1;
  }
  unlink(temporary);
  uint8_t *expected = malloc(TEST_BYTES);
  uint8_t *actual = malloc(TEST_BYTES);
  if (expected == NULL || actual == NULL) {
    free(expected);
    free(actual);
    close(source);
    close(sockets[0]);
    close(sockets[1]);
    return -1;
  }
  for (size_t index = 0; index < TEST_BYTES; ++index) {
    expected[index] = pattern(index + 11U);
  }
  size_t written = 0;
  while (written < TEST_BYTES) {
    const ssize_t count = write(source, expected + written, TEST_BYTES - written);
    if (count > 0) {
      written += (size_t)count;
    } else if (count < 0 && errno == EINTR) {
      continue;
    } else {
      free(expected);
      free(actual);
      close(source);
      close(sockets[0]);
      close(sockets[1]);
      return -1;
    }
  }
  if (lseek(source, 0, SEEK_SET) < 0) {
    free(expected);
    free(actual);
    close(source);
    close(sockets[0]);
    close(sockets[1]);
    return -1;
  }

  struct pump_state state = {.source = source, .sink = sockets[1]};
  pthread_t thread;
  if (pthread_create(&thread, NULL, run_fd_to_socket, &state) != 0) {
    free(expected);
    free(actual);
    close(source);
    close(sockets[0]);
    close(sockets[1]);
    return -1;
  }
  int result = 0;
  size_t offset = 0;
  while (offset < TEST_BYTES) {
    const ssize_t count = read(sockets[0], actual + offset, TEST_BYTES - offset);
    if (count > 0) {
      offset += (size_t)count;
    } else if (count < 0 && errno == EINTR) {
      continue;
    } else {
      result = -1;
      break;
    }
  }
  state.stop = 1;
  pthread_join(thread, NULL);
  if (result == 0 && state.result != 0) {
    errno = state.saved_errno;
    result = -1;
  }
  if (result == 0 && state.metrics.bytes != TEST_BYTES) {
    errno = EIO;
    result = -1;
  }
  if (result == 0 && memcmp(expected, actual, TEST_BYTES) != 0) {
    errno = EILSEQ;
    result = -1;
  }
  free(expected);
  free(actual);
  close(source);
  close(sockets[0]);
  close(sockets[1]);
  return result;
}

int main(void) {
  signal(SIGPIPE, SIG_IGN);
  if (test_descriptors() != 0) {
    perror("test_descriptors");
    return 1;
  }
  if (test_stream_integrity() != 0) {
    perror("test_stream_integrity");
    return 1;
  }
  if (test_reverse_stream_integrity() != 0) {
    perror("test_reverse_stream_integrity");
    return 1;
  }
  puts("x5 bridge offline tests: PASS");
  return 0;
}
