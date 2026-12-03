#include "raw8_socket_source.hpp"

extern "C" {
#include "configfs.h"
#include "events.h"
#include "stream.h"
#include "video-source.h"
}

#include <getopt.h>
#include <signal.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

events* signal_events = nullptr;

extern "C" void stop_events(int) {
  if (signal_events) events_stop(signal_events);
}

void usage(const char* executable) {
  std::fprintf(stderr,
               "Usage: %s [--socket PATH] [--queue-frames N] "
               "[FUNCTION]\n"
               "Default FUNCTION: x5-vision/functions/uvc.fisheye\n",
               executable);
}

}  // namespace

int main(int argc, char** argv) {
  const char* socket_path = "/run/x5-usb-gadget/raw8.sock";
  const char* function = "x5-vision/functions/uvc.fisheye";
  unsigned queue_frames = 8;
  static const option options[] = {
      {"socket", required_argument, nullptr, 's'},
      {"queue-frames", required_argument, nullptr, 'q'},
      {"help", no_argument, nullptr, 'h'},
      {nullptr, 0, nullptr, 0},
  };
  for (;;) {
    const int value = getopt_long(argc, argv, "s:q:h", options, nullptr);
    if (value == -1) break;
    if (value == 's') {
      socket_path = optarg;
    } else if (value == 'q') {
      char* end = nullptr;
      const unsigned long parsed = std::strtoul(optarg, &end, 10);
      if (!end || *end != '\0' || parsed == 0 || parsed > 32) {
        usage(argv[0]);
        return 2;
      }
      queue_frames = static_cast<unsigned>(parsed);
    } else if (value == 'h') {
      usage(argv[0]);
      return 0;
    } else {
      usage(argv[0]);
      return 2;
    }
  }
  if (optind < argc) function = argv[optind++];
  if (optind != argc) {
    usage(argv[0]);
    return 2;
  }

  uvc_function_config* config = configfs_parse_uvc_function(function);
  if (!config) {
    std::fprintf(stderr, "raw8-uvc: cannot parse function %s\n", function);
    return 1;
  }
  events event_loop;
  events_init(&event_loop);
  signal_events = &event_loop;
  struct sigaction action {};
  action.sa_handler = stop_events;
  sigemptyset(&action.sa_mask);
  sigaction(SIGINT, &action, nullptr);
  sigaction(SIGTERM, &action, nullptr);

  video_source* source =
      raw8_socket_video_source_create(socket_path, queue_frames);
  uvc_stream* stream = nullptr;
  int result = 1;
  if (!source) {
    std::fprintf(stderr, "raw8-uvc: cannot create socket source\n");
    goto done;
  }
  stream = uvc_stream_new(config->video);
  if (!stream) {
    std::fprintf(stderr, "raw8-uvc: cannot open %s\n", config->video);
    goto done;
  }
  uvc_stream_set_event_handler(stream, &event_loop);
  uvc_stream_set_video_source(stream, source);
  uvc_stream_init_uvc(stream, config);
  result = events_loop(&event_loop) ? 1 : 0;

done:
  uvc_stream_delete(stream);
  video_source_destroy(source);
  signal_events = nullptr;
  events_cleanup(&event_loop);
  configfs_free_uvc_function(config);
  return result;
}
