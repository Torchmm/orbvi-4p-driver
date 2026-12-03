/* SPDX-License-Identifier: MIT */
#define _GNU_SOURCE

#include "bridge_core.h"

#include <errno.h>
#include <poll.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

/* FunctionFS v2: FS + HS + SS, three/three/five descriptors. */
const uint8_t x5_bulk_descriptors[] = {
    0x03, 0x00, 0x00, 0x00, /* FUNCTIONFS_DESCRIPTORS_MAGIC_V2 */
    0x69, 0x00, 0x00, 0x00, /* total length: 105 */
    0x07, 0x00, 0x00, 0x00, /* FS | HS | SS */
    0x03, 0x00, 0x00, 0x00, /* fs_count */
    0x03, 0x00, 0x00, 0x00, /* hs_count */
    0x05, 0x00, 0x00, 0x00, /* ss_count */

    /* Full speed: vendor ff/58/35, bulk IN 0x81 and OUT 0x02. */
    0x09, 0x04, 0x00, 0x00, 0x02, 0xff, 0x58, 0x35, 0x01,
    0x07, 0x05, 0x81, 0x02, 0x40, 0x00, 0x00,
    0x07, 0x05, 0x02, 0x02, 0x40, 0x00, 0x00,

    /* High speed. */
    0x09, 0x04, 0x00, 0x00, 0x02, 0xff, 0x58, 0x35, 0x01,
    0x07, 0x05, 0x81, 0x02, 0x00, 0x02, 0x00,
    0x07, 0x05, 0x02, 0x02, 0x00, 0x02, 0x00,

    /* SuperSpeed, 1024-byte packets and bMaxBurst=15 in both directions. */
    0x09, 0x04, 0x00, 0x00, 0x02, 0xff, 0x58, 0x35, 0x01,
    0x07, 0x05, 0x81, 0x02, 0x00, 0x04, 0x00,
    0x06, 0x30, 0x0f, 0x00, 0x00, 0x00,
    0x07, 0x05, 0x02, 0x02, 0x00, 0x04, 0x00,
    0x06, 0x30, 0x0f, 0x00, 0x00, 0x00,
};
const size_t x5_bulk_descriptors_size = sizeof(x5_bulk_descriptors);

const uint8_t x5_bulk_strings[] = {
    0x02, 0x00, 0x00, 0x00, /* FUNCTIONFS_STRINGS_MAGIC */
    0x21, 0x00, 0x00, 0x00, /* total length: 33 */
    0x01, 0x00, 0x00, 0x00, /* one string */
    0x01, 0x00, 0x00, 0x00, /* one language */
    0x09, 0x04,             /* en-US */
    'X',  '5',  ' ',  'C',  'u',  's', 't', 'o',
    'm',  ' ',  'B',  'u',  'l',  'k', 0x00,
};
const size_t x5_bulk_strings_size = sizeof(x5_bulk_strings);

static bool stopping(const struct x5_bridge_pump_options *options) {
  return options->stop != NULL && *options->stop != 0;
}

static int wait_fd(int fd, short events, int timeout_ms, short *revents) {
  struct pollfd descriptor = {.fd = fd, .events = events, .revents = 0};
  int result;
  do {
    result = poll(&descriptor, 1, timeout_ms);
  } while (result < 0 && errno == EINTR);
  if (revents != NULL) {
    *revents = result > 0 ? descriptor.revents : 0;
  }
  return result;
}

static int coalesce_remaining_ms(const struct timespec *deadline) {
  struct timespec now;
  if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
    return -1;
  }
  int64_t nanoseconds =
      ((int64_t)deadline->tv_sec - (int64_t)now.tv_sec) *
          INT64_C(1000000000) +
      (int64_t)deadline->tv_nsec - (int64_t)now.tv_nsec;
  if (nanoseconds <= 0) {
    return 0;
  }
  nanoseconds += INT64_C(999999); /* poll() timeout rounds up. */
  const int64_t milliseconds = nanoseconds / INT64_C(1000000);
  return milliseconds > INT32_MAX ? INT32_MAX : (int)milliseconds;
}

static int write_all(int fd, const uint8_t *data, size_t size,
                     struct x5_bridge_pump_metrics *metrics) {
  size_t offset = 0;
  while (offset < size) {
    const ssize_t count = write(fd, data + offset, size - offset);
    if (count > 0) {
      offset += (size_t)count;
      ++metrics->sink_calls;
      continue;
    }
    if (count < 0 && errno == EINTR) {
      continue;
    }
    if (count == 0) {
      errno = EIO;
    }
    return -1;
  }
  return 0;
}

static int send_all(int fd, const uint8_t *data, size_t size,
                    const struct x5_bridge_pump_options *options,
                    struct x5_bridge_pump_metrics *metrics) {
  size_t offset = 0;
  while (offset < size) {
    /* The daemon ignores SIGPIPE; write() also keeps host-only tests usable
     * in sandboxes that deny send/sendto despite allowing AF_UNIX I/O. */
    const ssize_t count = write(fd, data + offset, size - offset);
    if (count > 0) {
      offset += (size_t)count;
      ++metrics->sink_calls;
      continue;
    }
    if (count < 0 && errno == EINTR) {
      continue;
    }
    if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      short revents = 0;
      if (stopping(options)) {
        errno = ECANCELED;
        return -1;
      }
      const int ready = wait_fd(fd, POLLOUT, options->poll_ms, &revents);
      if (ready == 0) {
        continue;
      }
      if (ready > 0 && (revents & POLLOUT) != 0) {
        continue;
      }
      if (ready > 0) {
        errno = EPIPE;
      }
    }
    return -1;
  }
  return 0;
}

static __attribute__((noinline)) uint8_t *allocate_buffer(size_t size) {
  void *memory = NULL;
  const int result = posix_memalign(&memory, 4096U, size);
  if (result != 0) {
    errno = result;
    return NULL;
  }
  return (uint8_t *)memory;
}

int x5_bridge_pump_socket_to_fd(
    int socket_fd, int sink_fd, const struct x5_bridge_pump_options *options,
    struct x5_bridge_pump_metrics *metrics) {
  if (socket_fd < 0 || sink_fd < 0 || options == NULL || metrics == NULL ||
      options->chunk_bytes < 4096U || options->poll_ms <= 0 ||
      options->coalesce_ms < 0) {
    errno = EINVAL;
    return -1;
  }
  memset(metrics, 0, sizeof(*metrics));
  uint8_t *buffer = allocate_buffer(options->chunk_bytes);
  if (buffer == NULL) {
    return -1;
  }

  volatile int status = 0;
  volatile bool eof = false;
  /* A TERM-driven session shutdown may cancel a blocked FunctionFS write. */
  pthread_cleanup_push(free, buffer);
  while (!stopping(options) && !eof) {
    short revents = 0;
    const int ready = wait_fd(socket_fd, POLLIN, options->poll_ms, &revents);
    if (ready < 0) {
      status = -1;
      break;
    }
    if (ready == 0) {
      continue;
    }
    if ((revents & (POLLERR | POLLNVAL)) != 0) {
      errno = EPIPE;
      status = -1;
      break;
    }

    size_t used = 0;
    const uint64_t source_calls_before = metrics->source_calls;
    bool have_coalesce_deadline = false;
    struct timespec coalesce_deadline = {0, 0};
    while (used < options->chunk_bytes) {
      const ssize_t count = recv(socket_fd, buffer + used,
                                 options->chunk_bytes - used, MSG_DONTWAIT);
      if (count > 0) {
        used += (size_t)count;
        ++metrics->source_calls;
        continue;
      }
      if (count == 0) {
        eof = true;
        break;
      }
      if (errno == EINTR) {
        continue;
      }
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        if (used == 0) {
          break;
        }
        if (options->coalesce_ms > 0) {
          if (!have_coalesce_deadline) {
            if (clock_gettime(CLOCK_MONOTONIC, &coalesce_deadline) != 0) {
              status = -1;
              break;
            }
            coalesce_deadline.tv_sec += options->coalesce_ms / 1000;
            coalesce_deadline.tv_nsec +=
                (long)(options->coalesce_ms % 1000) * 1000000L;
            if (coalesce_deadline.tv_nsec >= 1000000000L) {
              ++coalesce_deadline.tv_sec;
              coalesce_deadline.tv_nsec -= 1000000000L;
            }
            have_coalesce_deadline = true;
          }
          const int remaining_ms =
              coalesce_remaining_ms(&coalesce_deadline);
          if (remaining_ms < 0) {
            status = -1;
            break;
          }
          if (remaining_ms == 0) {
            break;
          }
          short more_events = 0;
          const int more = wait_fd(socket_fd, POLLIN, remaining_ms,
                                   &more_events);
          if (more < 0) {
            status = -1;
            break;
          }
          if (more > 0 && (more_events & POLLIN) != 0) {
            continue;
          }
        }
        break;
      }
      status = -1;
      break;
    }
    if (status != 0) {
      break;
    }
    if (used == 0) {
      continue;
    }
    if (used == options->chunk_bytes ||
        metrics->source_calls - source_calls_before > 1U) {
      ++metrics->coalesced_chunks;
    }
    if (write_all(sink_fd, buffer, used, metrics) != 0) {
      status = -1;
      break;
    }
    metrics->bytes += used;
  }

  pthread_cleanup_pop(1);
  if (status == 0 && stopping(options)) {
    errno = ECANCELED;
  }
  return (int)status;
}

int x5_bridge_pump_fd_to_socket(
    int source_fd, int socket_fd, const struct x5_bridge_pump_options *options,
    struct x5_bridge_pump_metrics *metrics) {
  if (source_fd < 0 || socket_fd < 0 || options == NULL || metrics == NULL ||
      options->chunk_bytes < 4096U || options->poll_ms <= 0) {
    errno = EINVAL;
    return -1;
  }
  memset(metrics, 0, sizeof(*metrics));
  uint8_t *buffer = allocate_buffer(options->chunk_bytes);
  if (buffer == NULL) {
    return -1;
  }

  volatile int status = 0;
  /* The caller cancels this worker to break a blocking FunctionFS OUT read. */
  pthread_cleanup_push(free, buffer);
  while (!stopping(options)) {
    const ssize_t count = read(source_fd, buffer, options->chunk_bytes);
    if (count > 0) {
      ++metrics->source_calls;
      if (send_all(socket_fd, buffer, (size_t)count, options, metrics) != 0) {
        status = -1;
        break;
      }
      metrics->bytes += (size_t)count;
      continue;
    }
    if (count == 0) {
      continue; /* FunctionFS may report a zero-length USB OUT request. */
    }
    if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK ||
        errno == ESHUTDOWN) {
      if (errno == ESHUTDOWN && stopping(options)) {
        break;
      }
      continue;
    }
    status = -1;
    break;
  }

  pthread_cleanup_pop(1);
  if (status == 0 && stopping(options)) {
    errno = ECANCELED;
  }
  return (int)status;
}
