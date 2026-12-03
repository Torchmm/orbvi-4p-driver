#pragma once

struct video_source;

// Creates a VIDEO_SOURCE_STATIC provider for uvc-gadget.  A background thread
// owns the AF_UNIX stream and validates complete ORBVI RAW8 UVC frames before
// they may enter the V4L2 output queue.
video_source* raw8_socket_video_source_create(const char* socket_path,
                                              unsigned queue_frames);
