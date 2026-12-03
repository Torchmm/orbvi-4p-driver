/* SPDX-License-Identifier: MIT */
#define _GNU_SOURCE

#include "bridge_core.h"

#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <linux/usb/functionfs.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

enum {
  DEFAULT_CHUNK_BYTES = 1024 * 1024,
  DEFAULT_SOCKET_BUFFER_BYTES = 8 * 1024 * 1024,
  DEFAULT_COALESCE_MS = 1,
  DEFAULT_POLL_MS = 100,
};

struct options {
  const char *mount_path;
  const char *socket_path;
  const char *ready_path;
  size_t chunk_bytes;
  int socket_buffer_bytes;
  int coalesce_ms;
  bool self_test;
};

struct pump_thread {
  int source_fd;
  int sink_fd;
  bool source_is_socket;
  struct x5_bridge_pump_options options;
  struct x5_bridge_pump_metrics metrics;
  int completion_fd;
  uint8_t completion_tag;
  int result;
  int saved_errno;
};

struct ep0_thread {
  int fd;
  volatile sig_atomic_t *stop;
};

static volatile sig_atomic_t global_stop;

static void handle_signal(int signal_number) {
  (void)signal_number;
  global_stop = 1;
}

static void usage(FILE *stream, const char *program) {
  fprintf(stream,
          "Usage: %s --mount PATH --socket PATH --ready PATH "
          "[--chunk-bytes N] [--socket-buffer-bytes N] "
          "[--coalesce-ms N]\n"
          "       %s --self-test\n",
          program, program);
}

static int parse_size(const char *text, size_t minimum, size_t maximum,
                      size_t *result) {
  char *end = NULL;
  errno = 0;
  const unsigned long long value = strtoull(text, &end, 10);
  if (errno != 0 || text[0] == '\0' || end == NULL || *end != '\0' ||
      value < minimum || value > maximum) {
    errno = EINVAL;
    return -1;
  }
  *result = (size_t)value;
  return 0;
}

static int parse_options(int argc, char **argv, struct options *options) {
  static const struct option long_options[] = {
      {"mount", required_argument, NULL, 'm'},
      {"socket", required_argument, NULL, 's'},
      {"ready", required_argument, NULL, 'r'},
      {"chunk-bytes", required_argument, NULL, 'c'},
      {"socket-buffer-bytes", required_argument, NULL, 'b'},
      {"coalesce-ms", required_argument, NULL, 'l'},
      {"self-test", no_argument, NULL, 't'},
      {"help", no_argument, NULL, 'h'},
      {NULL, 0, NULL, 0},
  };
  memset(options, 0, sizeof(*options));
  options->chunk_bytes = DEFAULT_CHUNK_BYTES;
  options->socket_buffer_bytes = DEFAULT_SOCKET_BUFFER_BYTES;
  options->coalesce_ms = DEFAULT_COALESCE_MS;

  for (;;) {
    const int option = getopt_long(argc, argv, "m:s:r:c:b:l:th", long_options,
                                   NULL);
    if (option == -1) {
      break;
    }
    size_t parsed = 0;
    switch (option) {
      case 'm':
        options->mount_path = optarg;
        break;
      case 's':
        options->socket_path = optarg;
        break;
      case 'r':
        options->ready_path = optarg;
        break;
      case 'c':
        if (parse_size(optarg, 4096U, 16U * 1024U * 1024U, &parsed) != 0) {
          return -1;
        }
        options->chunk_bytes = parsed;
        break;
      case 'b':
        if (parse_size(optarg, 65536U, 64U * 1024U * 1024U, &parsed) != 0) {
          return -1;
        }
        options->socket_buffer_bytes = (int)parsed;
        break;
      case 'l':
        if (parse_size(optarg, 0U, 100U, &parsed) != 0) {
          return -1;
        }
        options->coalesce_ms = (int)parsed;
        break;
      case 't':
        options->self_test = true;
        break;
      case 'h':
        usage(stdout, argv[0]);
        exit(0);
      default:
        return -1;
    }
  }
  if (optind != argc) {
    return -1;
  }
  if (options->self_test) {
    return 0;
  }
  if (options->mount_path == NULL || options->socket_path == NULL ||
      options->ready_path == NULL) {
    return -1;
  }
  if (strlen(options->socket_path) >= sizeof(((struct sockaddr_un *)0)->sun_path)) {
    errno = ENAMETOOLONG;
    return -1;
  }
  return 0;
}

static int write_all(int fd, const void *data, size_t size) {
  const uint8_t *bytes = (const uint8_t *)data;
  size_t offset = 0;
  while (offset < size) {
    const ssize_t count = write(fd, bytes + offset, size - offset);
    if (count > 0) {
      offset += (size_t)count;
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

static int open_mount_file(const char *mount_path, const char *name, int flags) {
  char path[512];
  const int count = snprintf(path, sizeof(path), "%s/%s", mount_path, name);
  if (count < 0 || (size_t)count >= sizeof(path)) {
    errno = ENAMETOOLONG;
    return -1;
  }
  return open(path, flags | O_CLOEXEC);
}

static int initialize_functionfs(const char *mount_path) {
  const int ep0 = open_mount_file(mount_path, "ep0", O_RDWR);
  if (ep0 < 0) {
    return -1;
  }
  if (write_all(ep0, x5_bulk_descriptors, x5_bulk_descriptors_size) != 0 ||
      write_all(ep0, x5_bulk_strings, x5_bulk_strings_size) != 0) {
    const int saved_errno = errno;
    close(ep0);
    errno = saved_errno;
    return -1;
  }
  return ep0;
}

static int create_listener(const char *path) {
  const int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd < 0) {
    return -1;
  }
  struct sockaddr_un address;
  memset(&address, 0, sizeof(address));
  address.sun_family = AF_UNIX;
  strncpy(address.sun_path, path, sizeof(address.sun_path) - 1U);
  unlink(path);
  if (bind(fd, (const struct sockaddr *)&address, sizeof(address)) != 0 ||
      chmod(path, 0660) != 0 || listen(fd, 1) != 0) {
    const int saved_errno = errno;
    close(fd);
    unlink(path);
    errno = saved_errno;
    return -1;
  }
  return fd;
}

static int create_ready_file(const char *path) {
  const int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
  if (fd < 0) {
    return -1;
  }
  const int result = write_all(fd, "ready\n", 6U);
  const int saved_errno = errno;
  close(fd);
  errno = saved_errno;
  return result;
}

static void handle_setup(int ep0, const struct usb_ctrlrequest *setup) {
  ssize_t ignored;
  if ((setup->bRequestType & USB_DIR_IN) != 0U) {
    ignored = write(ep0, NULL, 0);
  } else {
    ignored = read(ep0, NULL, 0);
  }
  (void)ignored;
}

static void *run_ep0(void *opaque) {
  struct ep0_thread *thread = (struct ep0_thread *)opaque;
  while (*thread->stop == 0) {
    struct pollfd descriptor = {.fd = thread->fd, .events = POLLIN, .revents = 0};
    const int ready = poll(&descriptor, 1, DEFAULT_POLL_MS);
    if (ready < 0) {
      if (errno == EINTR) {
        continue;
      }
      break;
    }
    if (ready == 0 || (descriptor.revents & POLLIN) == 0) {
      continue;
    }
    struct usb_functionfs_event events[8];
    const ssize_t size = read(thread->fd, events, sizeof(events));
    if (size <= 0) {
      if (size < 0 && (errno == EINTR || errno == EAGAIN)) {
        continue;
      }
      break;
    }
    const size_t count = (size_t)size / sizeof(events[0]);
    for (size_t index = 0; index < count; ++index) {
      if (events[index].type == FUNCTIONFS_SETUP) {
        handle_setup(thread->fd, &events[index].u.setup);
      }
    }
  }
  return NULL;
}

static void *run_pump(void *opaque) {
  struct pump_thread *thread = (struct pump_thread *)opaque;
  if (thread->source_is_socket) {
    thread->result = x5_bridge_pump_socket_to_fd(
        thread->source_fd, thread->sink_fd, &thread->options, &thread->metrics);
  } else {
    thread->result = x5_bridge_pump_fd_to_socket(
        thread->source_fd, thread->sink_fd, &thread->options, &thread->metrics);
  }
  thread->saved_errno = errno;
  const ssize_t ignored = write(thread->completion_fd,
                                &thread->completion_tag,
                                sizeof(thread->completion_tag));
  (void)ignored;
  return NULL;
}

static void tune_socket(int client, int bytes) {
  (void)setsockopt(client, SOL_SOCKET, SO_RCVBUF, &bytes, sizeof(bytes));
  (void)setsockopt(client, SOL_SOCKET, SO_SNDBUF, &bytes, sizeof(bytes));
}

static int serve_client(int client, int ep_in, int ep_out,
                        const struct options *options) {
  int completion_pipe[2];
  if (pipe2(completion_pipe, O_CLOEXEC | O_NONBLOCK) != 0) {
    return -1;
  }
  tune_socket(client, options->socket_buffer_bytes);
  struct pump_thread inbound = {
      .source_fd = client,
      .sink_fd = ep_in,
      .source_is_socket = true,
      .options = {.chunk_bytes = options->chunk_bytes,
                  .coalesce_ms = options->coalesce_ms,
                  .poll_ms = DEFAULT_POLL_MS,
                  .stop = &global_stop},
      .completion_fd = completion_pipe[1],
      .completion_tag = 'I',
  };
  struct pump_thread outbound = {
      .source_fd = ep_out,
      .sink_fd = client,
      .source_is_socket = false,
      .options = {.chunk_bytes = options->chunk_bytes,
                  .coalesce_ms = 0,
                  .poll_ms = DEFAULT_POLL_MS,
                  .stop = &global_stop},
      .completion_fd = completion_pipe[1],
      .completion_tag = 'O',
  };
  pthread_t inbound_thread;
  pthread_t outbound_thread;
  int thread_error = pthread_create(&inbound_thread, NULL, run_pump, &inbound);
  if (thread_error != 0) {
    close(completion_pipe[0]);
    close(completion_pipe[1]);
    errno = thread_error;
    return -1;
  }
  thread_error = pthread_create(&outbound_thread, NULL, run_pump, &outbound);
  if (thread_error != 0) {
    shutdown(client, SHUT_RDWR);
    pthread_cancel(inbound_thread);
    pthread_join(inbound_thread, NULL);
    close(completion_pipe[0]);
    close(completion_pipe[1]);
    errno = thread_error;
    return -1;
  }

  uint8_t completed_tag = 0;
  while (global_stop == 0 && completed_tag == 0) {
    struct pollfd descriptor = {
        .fd = completion_pipe[0], .events = POLLIN, .revents = 0};
    const int ready = poll(&descriptor, 1, DEFAULT_POLL_MS);
    if (ready < 0 && errno != EINTR) {
      break;
    }
    if (ready > 0 && (descriptor.revents & POLLIN) != 0) {
      const ssize_t count = read(completion_pipe[0], &completed_tag,
                                 sizeof(completed_tag));
      if (count < 0 && errno != EINTR && errno != EAGAIN) {
        break;
      }
    }
  }
  shutdown(client, SHUT_RDWR);
  pthread_cancel(inbound_thread);
  pthread_cancel(outbound_thread);
  pthread_join(inbound_thread, NULL);
  pthread_join(outbound_thread, NULL);
  close(completion_pipe[0]);
  close(completion_pipe[1]);
  fprintf(stderr,
          "x5-bulkd-fast: session in_bytes=%llu in_reads=%llu "
          "ep_writes=%llu coalesced=%llu out_bytes=%llu\n",
          (unsigned long long)inbound.metrics.bytes,
          (unsigned long long)inbound.metrics.source_calls,
          (unsigned long long)inbound.metrics.sink_calls,
          (unsigned long long)inbound.metrics.coalesced_chunks,
          (unsigned long long)outbound.metrics.bytes);
  if (completed_tag == 'I') {
    errno = inbound.saved_errno;
    return inbound.result;
  }
  if (completed_tag == 'O') {
    errno = outbound.saved_errno;
    return outbound.result;
  }
  errno = ECANCELED;
  return global_stop != 0 ? 0 : -1;
}

static int run_self_test(void) {
  if (x5_bulk_descriptors_size != 105U || x5_bulk_strings_size != 33U ||
      x5_bulk_descriptors[0] != 3U || x5_bulk_descriptors[4] != 105U ||
      x5_bulk_descriptors[12] != 3U || x5_bulk_descriptors[16] != 3U ||
      x5_bulk_descriptors[20] != 5U || x5_bulk_descriptors[29] != 0xffU ||
      x5_bulk_descriptors[30] != 0x58U || x5_bulk_descriptors[31] != 0x35U ||
      x5_bulk_descriptors[88] != 0x0fU ||
      memcmp(x5_bulk_strings + 18U, "X5 Custom Bulk", 15U) != 0) {
    fprintf(stderr, "x5-bulkd-fast: descriptor self-test failed\n");
    return 1;
  }
  puts("x5-bulkd-fast: descriptor self-test PASS");
  return 0;
}

int main(int argc, char **argv) {
  struct options options;
  if (parse_options(argc, argv, &options) != 0) {
    usage(stderr, argv[0]);
    return 2;
  }
  if (options.self_test) {
    return run_self_test();
  }
  signal(SIGINT, handle_signal);
  signal(SIGTERM, handle_signal);
  signal(SIGPIPE, SIG_IGN);

  int status = 1;
  int ep0 = -1;
  int ep_in = -1;
  int ep_out = -1;
  int listener = -1;
  pthread_t event_thread;
  bool event_thread_started = false;
  unlink(options.ready_path);

  ep0 = initialize_functionfs(options.mount_path);
  if (ep0 < 0) {
    perror("x5-bulkd-fast: initialize FunctionFS ep0");
    goto cleanup;
  }
  ep_in = open_mount_file(options.mount_path, "ep1", O_RDWR);
  ep_out = open_mount_file(options.mount_path, "ep2", O_RDWR);
  if (ep_in < 0 || ep_out < 0) {
    perror("x5-bulkd-fast: open FunctionFS bulk endpoints");
    goto cleanup;
  }
  listener = create_listener(options.socket_path);
  if (listener < 0) {
    perror("x5-bulkd-fast: create bulk socket");
    goto cleanup;
  }
  struct ep0_thread event_state = {.fd = ep0, .stop = &global_stop};
  const int event_thread_error =
      pthread_create(&event_thread, NULL, run_ep0, &event_state);
  if (event_thread_error != 0) {
    errno = event_thread_error;
    perror("x5-bulkd-fast: create ep0 thread");
    goto cleanup;
  }
  event_thread_started = true;
  if (create_ready_file(options.ready_path) != 0) {
    perror("x5-bulkd-fast: create ready file");
    goto cleanup;
  }

  fprintf(stderr,
          "x5-bulkd-fast: ready socket=%s chunk=%zu socket_buffer=%d "
          "coalesce_ms=%d\n",
          options.socket_path, options.chunk_bytes, options.socket_buffer_bytes,
          options.coalesce_ms);
  status = 0;
  while (global_stop == 0) {
    struct pollfd descriptor = {.fd = listener, .events = POLLIN, .revents = 0};
    const int ready = poll(&descriptor, 1, DEFAULT_POLL_MS);
    if (ready < 0) {
      if (errno == EINTR) {
        continue;
      }
      perror("x5-bulkd-fast: poll listener");
      status = 1;
      break;
    }
    if (ready == 0 || (descriptor.revents & POLLIN) == 0) {
      continue;
    }
    const int client = accept4(listener, NULL, NULL, SOCK_CLOEXEC | SOCK_NONBLOCK);
    if (client < 0) {
      if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
        continue;
      }
      perror("x5-bulkd-fast: accept");
      status = 1;
      break;
    }
    const int result = serve_client(client, ep_in, ep_out, &options);
    const int session_errno = errno;
    close(client);
    if (result != 0 && global_stop == 0 && session_errno != EPIPE &&
        session_errno != ECONNRESET && session_errno != ENODEV &&
        session_errno != ESHUTDOWN) {
      errno = session_errno;
      perror("x5-bulkd-fast: client session");
    }
  }

cleanup:
  global_stop = 1;
  unlink(options.ready_path);
  if (listener >= 0) {
    close(listener);
  }
  unlink(options.socket_path);
  if (event_thread_started) {
    pthread_cancel(event_thread);
    pthread_join(event_thread, NULL);
  }
  if (ep_out >= 0) {
    close(ep_out);
  }
  if (ep_in >= 0) {
    close(ep_in);
  }
  if (ep0 >= 0) {
    close(ep0);
  }
  return status;
}
