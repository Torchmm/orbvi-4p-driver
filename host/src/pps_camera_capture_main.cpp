#include "orbvi_usb/control_protocol.hpp"
#include "orbvi_usb/stream_parser.hpp"
#include "orbvi_usb/v4l2_raw8_source.hpp"
#include "orbvi_4p_driver/usb_bulk_source.hpp"

#include <atomic>
#include <charconv>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

namespace {

struct Options {
  unsigned duration_seconds = 120;
  std::string device = "/dev/video0";
  std::string output = "/tmp/orbvi-camera-timestamps.csv";
};

unsigned parse_unsigned(const std::string& value, const char* name) {
  unsigned result = 0;
  const auto parsed =
      std::from_chars(value.data(), value.data() + value.size(), result);
  if (value.empty() || parsed.ec != std::errc{} ||
      parsed.ptr != value.data() + value.size() || result == 0) {
    throw std::runtime_error(std::string("invalid ") + name + ": " + value);
  }
  return result;
}

Options parse_options(int argc, char** argv) {
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--help") {
      std::cout << "Usage: orbvi_pps_camera_capture [--duration-seconds N] "
                   "[--device /dev/video0] [--output FILE]\n";
      std::exit(0);
    }
    if (index + 1 >= argc) throw std::runtime_error("missing option value");
    const std::string value = argv[++index];
    if (argument == "--duration-seconds") {
      options.duration_seconds = parse_unsigned(value, "duration");
    } else if (argument == "--device") {
      options.device = value;
    } else if (argument == "--output") {
      options.output = value;
    } else {
      throw std::runtime_error("unknown option: " + argument);
    }
  }
  return options;
}

}  // namespace

int main(int argc, char** argv) {
  using orbvi::usb::ControlResponse;
  using orbvi::usb::Message;
  using orbvi::usb::MessageType;
  using orbvi::usb::ProtocolMode;
  using orbvi::usb::StreamParser;
  using orbvi::usb::V4l2Raw8Frame;
  using orbvi::usb::V4l2Raw8Source;
  using orbvi::usb::V4l2Raw8SourceOptions;
  using orbvi::usb::ros2::UsbBulkSource;
  using orbvi::usb::ros2::UsbBulkSourceOptions;

  try {
    const auto options = parse_options(argc, argv);
    std::ofstream output(options.output, std::ios::trunc);
    if (!output) throw std::runtime_error("cannot create " + options.output);
    output << "host_receive_steady_ns,group_sequence,boot_id,metadata_version,"
              "time_domain,image_time_ns,device_send_time_ns,camera_slot,"
              "camera_id,frame_id_present,frame_id,sensor_timestamp_ns,"
              "exposure_us,gain_q16,capture_mid_ns,camera_status,group_status\n";

    std::atomic<std::uint64_t> groups{0};
    std::atomic<std::uint64_t> rows{0};
    std::mutex output_mutex;
    std::mutex first_frame_mutex;
    std::condition_variable first_frame_condition;
    std::mutex parser_mutex;
    std::unique_ptr<UsbBulkSource> usb_source;

    StreamParser parser(
        [&](Message&& message) {
          if (message.header.type != MessageType::command) return;
          ControlResponse response;
          std::string error;
          if (orbvi::usb::decode_control_response_payload(
                  message.payload.data(), message.payload.size(), response,
                  error) &&
              usb_source) {
            usb_source->note_control_response(response);
          }
        },
        ProtocolMode::v2);

    UsbBulkSourceOptions usb_options;
    usb_options.manage_stream = true;
    usb_options.require_superspeed = true;
    usb_options.camera_mask = 0x0f;
    usb_source = std::make_unique<UsbBulkSource>(
        usb_options,
        [&](const std::uint8_t* data, std::size_t size) {
          std::lock_guard<std::mutex> lock(parser_mutex);
          parser.feed(data, size);
        },
        [](const orbvi::usb::ros2::UsbConnectionEvent& event) {
          std::cerr << "usb_connected=" << event.connected
                    << " speed_mbps=" << event.speed_mbps
                    << " detail=" << event.detail << '\n';
        });

    V4l2Raw8SourceOptions video_options;
    video_options.device = options.device;
    V4l2Raw8Source video_source(
        video_options,
        [&](V4l2Raw8Frame&& frame) {
          std::lock_guard<std::mutex> lock(output_mutex);
          for (std::size_t slot = 0; slot < frame.metadata.camera.size();
               ++slot) {
            const auto& camera = frame.metadata.camera[slot];
            output << frame.host_receive_steady_ns << ','
                   << frame.metadata.group_sequence << ','
                   << frame.metadata.boot_id << ',' << frame.metadata.version
                   << ',' << static_cast<unsigned>(frame.metadata.time_domain)
                   << ',' << frame.metadata.image_time_ns << ','
                   << frame.metadata.device_send_time_ns << ',' << slot << ','
                   << camera.camera_id << ",0,," << camera.exposure_start_ns
                   << ',' << camera.exposure_us << ',' << camera.gain_q16 << ','
                   << camera.capture_mid_ns << ',' << camera.status << ','
                   << frame.metadata.status << '\n';
            ++rows;
          }
          ++groups;
          first_frame_condition.notify_all();
          return output.good();
        },
        [](bool connected, const std::string& detail) {
          std::cerr << "v4l2_connected=" << connected
                    << " detail=" << detail << '\n';
        });

    usb_source->start();
    video_source.start();
    {
      std::unique_lock<std::mutex> lock(first_frame_mutex);
      if (!first_frame_condition.wait_for(
              lock, std::chrono::seconds(15),
              [&] { return groups.load() != 0; })) {
        video_source.stop();
        usb_source->stop();
        throw std::runtime_error("no valid UVC metadata frame within 15 seconds");
      }
    }
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::seconds(options.duration_seconds);
    while (std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    video_source.stop();
    usb_source->stop();
    output.flush();

    const auto video = video_source.metrics();
    const auto usb = usb_source->snapshot();
    std::cout << "groups=" << groups.load() << '\n'
              << "rows=" << rows.load() << '\n'
              << "uvc_sequence_gaps=" << video.sequence_gaps << '\n'
              << "uvc_sequence_regressions=" << video.sequence_regressions
              << '\n'
              << "uvc_malformed_frames=" << video.malformed_frames << '\n'
              << "usb_speed_mbps=" << usb.speed_mbps << '\n'
              << "usb_errors=" << usb.errors << '\n'
              << "output=" << options.output << '\n';
    return groups.load() == 0 || rows.load() != groups.load() * 4U ? 1 : 0;
  } catch (const std::exception& error) {
    std::cerr << "orbvi_pps_camera_capture: " << error.what() << '\n';
    return 2;
  }
}
