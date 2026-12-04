#include "orbvi_usb/board/async_publisher.hpp"
#include "orbvi_usb/board/producer_control_startup.hpp"
#include "orbvi_usb/board/generation_store.hpp"
#include "orbvi_usb/board/gpio_trigger.hpp"
#include "orbvi_usb/board/iio_source.hpp"
#include "orbvi_usb/board/raw10_probe.hpp"
#include "orbvi_usb/board/raw8_uvc_publisher.hpp"
#include "orbvi_usb/board/time_metadata_service.hpp"
#include "orbvi_usb/board/wire_encoder.hpp"
#include "orbvi_usb/board/x5_camera_group.hpp"
#include "orbvi_usb/board/device_parameter_store.hpp"

#include "isp_feature/isp_pattern.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#ifndef _WIN32
#include <sys/socket.h>
#endif

namespace board = orbvi::usb::board;

namespace {

static_assert(HBN_ISP_RAW_RGGB == 0,
              "X5 BSP bayerPattern value 0 must mean RGGB");

volatile sig_atomic_t interrupted_signal = 0;

extern "C" void on_signal(int signal_number) {
  interrupted_signal = signal_number;
}

enum class ImageTransport {
  x5us_bulk,
  raw8_uvc,
  nv12_bulk,
};

struct Options {
  std::string parameters_file;
  int control_response_fd = -1;
  orbvi::usb::DeviceParameters device_parameters;
  std::uint32_t camera_mask = 0x0fU;
  bool external_trigger = true;
  bool software_trigger = false;
  bool software_trigger_option_seen = false;
  bool read_exposure = false;
  bool maximum_skew_was_set = false;
  std::uint64_t maximum_skew_ns = 0;
  std::uint64_t maximum_groups = 0;
  std::uint64_t maximum_imu_samples = 0;
  std::chrono::milliseconds drain_timeout{10000};
  std::chrono::milliseconds post_send_hold{1000};
  std::chrono::milliseconds trigger_first_pulse_timeout{2000};
  std::size_t probe_pixels = 262144;
  std::string tuning_path = "/usr/hobot/lib/sensor/sc132gs_tuning.json";
  std::string generation_path =
      "/run/x5-usb-gadget/orbvi-usb-producer.generation";
  int inherited_socket_fd = -1;
  std::string data_endpoint_path;
  ImageTransport image_transport = ImageTransport::x5us_bulk;
  board::Raw8UvcPublisherOptions raw8_uvc;
  board::PublisherOptions publisher;
  board::IioSourceOptions iio;
  board::GpioSoftwareTriggerOptions trigger;
  board::BoardTimeMetadataServiceOptions time_metadata;
  bool time_capture_uncertainty_was_set = false;
  bool help = false;
};

std::uint64_t monotonic_ns() {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

std::string read_text(const std::string& path) {
  std::ifstream input(path, std::ios::binary);
  if (!input) throw std::runtime_error("cannot read " + path);
  std::ostringstream contents;
  contents << input.rdbuf();
  if (!input && !input.eof()) throw std::runtime_error("cannot read " + path);
  return contents.str();
}

template <typename Integer>
Integer parse_integer(const std::string& text, const char* option) {
  static_assert(std::is_unsigned<Integer>::value);
  if (text.empty() || text.front() == '-') {
    throw std::invalid_argument(std::string(option) +
                                " requires an unsigned integer");
  }
  int base = 10;
  const char* first = text.data();
  if (text.size() > 2 && text[0] == '0' &&
      (text[1] == 'x' || text[1] == 'X')) {
    base = 16;
    first += 2;
  }
  std::uint64_t wide = 0;
  const auto result = std::from_chars(first, text.data() + text.size(), wide,
                                      base);
  if (result.ec != std::errc{} || result.ptr != text.data() + text.size() ||
      wide > static_cast<std::uint64_t>(
                 std::numeric_limits<Integer>::max())) {
    throw std::invalid_argument(std::string("invalid value for ") + option +
                                ": " + text);
  }
  return static_cast<Integer>(wide);
}

const char* require_value(int argc, char** argv, int& index) {
  if (++index >= argc) {
    throw std::invalid_argument(std::string(argv[index - 1]) +
                                " requires a value");
  }
  return argv[index];
}

void usage(std::ostream& output, const char* executable) {
  output
      << "Usage: " << executable
      << " --max-skew-ns NS [options]\n"
         "\n"
         "Capture native 1088x1280 RAW10 and paired IIO IMU data, then publish\n"
         "X5US v2 Bulk records or the explicit RAW8 UVC product profile. A\n"
         "four-camera run requires an explicit\n"
         "measured --max-skew-ns; a one-camera run may omit it.\n"
         "\n"
         "  --camera-mask 1|0xf       camera 0 or all four (default 0xf)\n"
         "  --max-skew-ns NS          accepted hardware timestamp spread\n"
         "  --external-trigger        SC132GS slave mode 6; rate follows trigger (default)\n"
         "  --software-trigger        drive fixed GPIO417, 1 ms pulse\n"
         "  --trigger-frequency-hz N  GPIO rate 1..30 Hz (default 10)\n"
         "  --trigger-first-pulse-timeout-ms N\n"
         "                             GPIO417 first-pulse deadline (default 2000)\n"
         "  --trigger-fifo MODE       disabled, try (default), or required\n"
         "  --trigger-fifo-priority N SCHED_FIFO priority (default 50)\n"
         "  --free-run                SC132GS mode 1 at 60 fps\n"
         "  --read-exposure           add register-derived exposure duration\n"
         "  --groups N                stop after N accepted groups; 0 unlimited\n"
         "  --imu-samples N            stop after N paired samples; 0 unlimited\n"
         "  --drain-timeout-ms N       clean drain+hold deadline (default 10000)\n"
         "  --post-send-hold-ms N      keep bulk.sock open/quiescent after drain\n"
         "                             (default 1000; 0 disables)\n"
         "  --probe-pixels N           first-group RAW10 words to inspect\n"
         "  --tuning PATH              tuning JSON (also passed to NV12 ISP)\n"
         "  --socket PATH              x5-bulkd Unix socket\n"
         "  --image-transport MODE     x5us-bulk (default), raw8-uvc, nv12-bulk\n"
         "  --raw8-uvc-socket PATH     Producer to UVC daemon socket\n"
         "  --socket-fd N              internal: inherited connected socket fd\n"
         "  --data-endpoint PATH       internal: direct enabled FunctionFS ep1\n"
         "  --socket-write-mode MODE   gather (default) or record\n"
         "  --socket-io-mode MODE      nonblocking (default) or blocking\n"
         "  --thread-affinity-profile P none (default), split8-tx1, or\n"
         "                              split8-bridge01\n"
         "  --generation-file PATH     boot-scoped locked counter under /run\n"
         "  --image-queue-groups N     bounded whole-group queue capacity\n"
         "  --image-queue-bytes N      bounded image queue bytes\n"
         "  --image-workers N          fixed RAW pack/encode workers (default 4)\n"
         "  --raw10-wire-format FORMAT packed (default) or container\n"
         "  --imu-queue-samples N      bounded IMU queue capacity\n"
         "  --iio-sysfs-root PATH      IIO discovery root\n"
         "  --iio-device-root PATH     IIO character-device root\n"
         "  --time-authority MODE      external-pps-uart (default), disabled, simulated-mcu, or\n"
         "                             trusted-gnss\n"
         "  --time-pps-assert PATH     PPS sysfs assert (default /sys/class/pps/pps1/assert)\n"
         "  --time-refid REFID         ntpd refid (default .GPS.)\n"
         "  --time-capture-uncertainty-ns N\n"
         "                             source budget (default 1000000); explicit for trusted GNSS\n"
         "  --help                     show this text\n";
}

Options parse_options(int argc, char** argv) {
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument(argv[index]);
    if (argument == "--help" || argument == "-h") {
      options.help = true;
    } else if (argument == "--camera-mask") {
      options.camera_mask = parse_integer<std::uint32_t>(
          require_value(argc, argv, index), "--camera-mask");
    } else if (argument == "--max-skew-ns") {
      options.maximum_skew_ns = parse_integer<std::uint64_t>(
          require_value(argc, argv, index), "--max-skew-ns");
      options.maximum_skew_was_set = true;
    } else if (argument == "--external-trigger") {
      options.external_trigger = true;
    } else if (argument == "--software-trigger") {
      options.software_trigger = true;
    } else if (argument == "--trigger-first-pulse-timeout-ms") {
      options.trigger_first_pulse_timeout = std::chrono::milliseconds(
          parse_integer<std::uint32_t>(
              require_value(argc, argv, index),
              "--trigger-first-pulse-timeout-ms"));
      options.software_trigger_option_seen = true;
    } else if (argument == "--trigger-frequency-hz") {
      options.trigger.frequency_hz = parse_integer<unsigned>(
          require_value(argc, argv, index), "--trigger-frequency-hz");
      options.software_trigger_option_seen = true;
    } else if (argument == "--trigger-fifo") {
      const std::string policy = require_value(argc, argv, index);
      if (policy == "disabled") {
        options.trigger.realtime = board::RealtimeScheduling::disabled;
      } else if (policy == "try") {
        options.trigger.realtime = board::RealtimeScheduling::try_fifo;
      } else if (policy == "required") {
        options.trigger.realtime = board::RealtimeScheduling::require_fifo;
      } else {
        throw std::invalid_argument(
            "--trigger-fifo must be disabled, try or required");
      }
      options.software_trigger_option_seen = true;
    } else if (argument == "--trigger-fifo-priority") {
      const auto priority = parse_integer<std::uint32_t>(
          require_value(argc, argv, index), "--trigger-fifo-priority");
      if (priority > static_cast<std::uint32_t>(
                         std::numeric_limits<int>::max())) {
        throw std::invalid_argument("--trigger-fifo-priority is too large");
      }
      options.trigger.fifo_priority = static_cast<int>(priority);
      options.software_trigger_option_seen = true;
    } else if (argument == "--free-run") {
      options.external_trigger = false;
    } else if (argument == "--read-exposure") {
      options.read_exposure = true;
    } else if (argument == "--groups") {
      options.maximum_groups = parse_integer<std::uint64_t>(
          require_value(argc, argv, index), "--groups");
    } else if (argument == "--imu-samples") {
      options.maximum_imu_samples = parse_integer<std::uint64_t>(
          require_value(argc, argv, index), "--imu-samples");
    } else if (argument == "--drain-timeout-ms") {
      options.drain_timeout = std::chrono::milliseconds(
          parse_integer<std::uint32_t>(
              require_value(argc, argv, index), "--drain-timeout-ms"));
    } else if (argument == "--post-send-hold-ms") {
      options.post_send_hold = std::chrono::milliseconds(
          parse_integer<std::uint32_t>(
              require_value(argc, argv, index), "--post-send-hold-ms"));
    } else if (argument == "--probe-pixels") {
      options.probe_pixels = parse_integer<std::size_t>(
          require_value(argc, argv, index), "--probe-pixels");
    } else if (argument == "--tuning") {
      options.tuning_path = require_value(argc, argv, index);
    } else if (argument == "--socket") {
      options.publisher.socket_path = require_value(argc, argv, index);
    } else if (argument == "--image-transport") {
      const std::string mode = require_value(argc, argv, index);
      if (mode == "x5us-bulk") {
        options.image_transport = ImageTransport::x5us_bulk;
      } else if (mode == "raw8-uvc") {
        options.image_transport = ImageTransport::raw8_uvc;
      } else if (mode == "nv12-bulk") {
        options.image_transport = ImageTransport::nv12_bulk;
      } else {
        throw std::invalid_argument(
            "--image-transport must be x5us-bulk, raw8-uvc or nv12-bulk");
      }
    } else if (argument == "--raw8-uvc-socket") {
      options.raw8_uvc.socket_path = require_value(argc, argv, index);
    } else if (argument == "--parameters-file") {
      options.parameters_file = require_value(argc, argv, index);
    } else if (argument == "--control-response-fd") {
      const auto fd = parse_integer<std::uint32_t>(require_value(argc, argv, index), "--control-response-fd");
      if (fd > static_cast<std::uint32_t>(std::numeric_limits<int>::max()))
        throw std::invalid_argument("--control-response-fd is too large");
      options.control_response_fd = static_cast<int>(fd);
    } else if (argument == "--socket-fd") {
      const auto fd = parse_integer<std::uint32_t>(
          require_value(argc, argv, index), "--socket-fd");
      if (fd > static_cast<std::uint32_t>(
                   std::numeric_limits<int>::max())) {
        throw std::invalid_argument("--socket-fd is too large");
      }
      options.inherited_socket_fd = static_cast<int>(fd);
    } else if (argument == "--data-endpoint") {
      options.data_endpoint_path = require_value(argc, argv, index);
    } else if (argument == "--socket-write-mode") {
      const std::string mode = require_value(argc, argv, index);
      if (mode == "gather") {
        options.publisher.socket_write_mode = board::SocketWriteMode::gather;
      } else if (mode == "record") {
        options.publisher.socket_write_mode = board::SocketWriteMode::record;
      } else {
        throw std::invalid_argument(
            "--socket-write-mode must be gather or record");
      }
    } else if (argument == "--socket-io-mode") {
      const std::string mode = require_value(argc, argv, index);
      if (mode == "nonblocking") {
        options.publisher.socket_io_mode =
            board::SocketIoMode::nonblocking;
      } else if (mode == "blocking") {
        options.publisher.socket_io_mode = board::SocketIoMode::blocking;
      } else {
        throw std::invalid_argument(
            "--socket-io-mode must be nonblocking or blocking");
      }
    } else if (argument == "--thread-affinity-profile") {
      const std::string profile = require_value(argc, argv, index);
      if (profile == "none") {
        options.publisher.thread_affinity_profile =
            board::ThreadAffinityProfile::none;
      } else if (profile == "split8-tx1") {
        options.publisher.thread_affinity_profile =
            board::ThreadAffinityProfile::split8_tx1;
      } else if (profile == "split8-bridge01") {
        options.publisher.thread_affinity_profile =
            board::ThreadAffinityProfile::split8_bridge01;
      } else {
        throw std::invalid_argument(
            "--thread-affinity-profile must be none, split8-tx1, or "
            "split8-bridge01");
      }
    } else if (argument == "--generation-file") {
      options.generation_path = require_value(argc, argv, index);
    } else if (argument == "--image-queue-groups") {
      options.publisher.image_queue_groups = parse_integer<std::size_t>(
          require_value(argc, argv, index), "--image-queue-groups");
    } else if (argument == "--image-queue-bytes") {
      options.publisher.image_queue_bytes = parse_integer<std::size_t>(
          require_value(argc, argv, index), "--image-queue-bytes");
    } else if (argument == "--image-workers") {
      options.publisher.image_workers = parse_integer<std::size_t>(
          require_value(argc, argv, index), "--image-workers");
    } else if (argument == "--raw10-wire-format") {
      const std::string format = require_value(argc, argv, index);
      if (format == "packed") {
        options.publisher.pack_raw10 = true;
      } else if (format == "container") {
        options.publisher.pack_raw10 = false;
      } else {
        throw std::invalid_argument(
            "--raw10-wire-format must be packed or container");
      }
    } else if (argument == "--imu-queue-samples") {
      options.publisher.imu_queue_samples = parse_integer<std::size_t>(
          require_value(argc, argv, index), "--imu-queue-samples");
    } else if (argument == "--iio-sysfs-root") {
      options.iio.sysfs_root = require_value(argc, argv, index);
    } else if (argument == "--iio-device-root") {
      options.iio.device_root = require_value(argc, argv, index);
    } else if (argument == "--time-authority") {
      const std::string authority = require_value(argc, argv, index);
      if (authority == "disabled") {
        options.time_metadata.authority = board::BoardTimeAuthority::disabled;
      } else if (authority == "simulated-mcu") {
        options.time_metadata.authority =
            board::BoardTimeAuthority::simulated_mcu;
      } else if (authority == "external-pps-uart") {
        options.time_metadata.authority = board::BoardTimeAuthority::external_pps_uart;
      } else if (authority == "trusted-gnss") {
        options.time_metadata.authority =
            board::BoardTimeAuthority::trusted_gnss;
      } else {
        throw std::invalid_argument(
            "--time-authority must be disabled, simulated-mcu, external-pps-uart, or "
            "trusted-gnss");
      }
    } else if (argument == "--time-pps-assert") {
      options.time_metadata.pps_assert_path = require_value(argc, argv, index);
    } else if (argument == "--time-refid") {
      options.time_metadata.ntpd_refid = require_value(argc, argv, index);
    } else if (argument == "--time-capture-uncertainty-ns") {
      options.time_capture_uncertainty_was_set = true;
      options.time_metadata.source_capture_uncertainty_ns =
          parse_integer<std::uint64_t>(require_value(argc, argv, index),
                                       "--time-capture-uncertainty-ns");
    } else {
      throw std::invalid_argument("unknown option: " + argument);
    }
  }

  if (options.help) return options;

  if (options.camera_mask != 0x01U && options.camera_mask != 0x0fU) {
    throw std::invalid_argument("--camera-mask must be 1 or 0xf");
  }
  if (options.camera_mask == 0x0fU &&
      (!options.maximum_skew_was_set || options.maximum_skew_ns == 0)) {
    throw std::invalid_argument(
        "four-camera capture requires a nonzero explicit --max-skew-ns");
  }
  if (options.camera_mask == 0x0fU && !options.external_trigger) {
    throw std::invalid_argument(
        "four-camera free-run is prohibited: native RAW10 at 60 fps is "
        "668.5 MB/s before framing, above USB 5 Gbit/s line rate");
  }
  if (options.image_transport == ImageTransport::raw8_uvc &&
      options.camera_mask != 0x0fU) {
    throw std::invalid_argument(
        "RAW8 UVC transport requires --camera-mask 0xf");
  }
  if (options.software_trigger && !options.external_trigger) {
    throw std::invalid_argument(
        "--software-trigger requires --external-trigger mode");
  }
  if (options.software_trigger_option_seen && !options.software_trigger) {
    throw std::invalid_argument(
        "--trigger-* options require explicit --software-trigger");
  }
  if (options.trigger_first_pulse_timeout.count() <= 0) {
    throw std::invalid_argument(
        "--trigger-first-pulse-timeout-ms must be nonzero");
  }
  if (options.trigger.frequency_hz == 0 ||
      options.trigger.frequency_hz >
          board::kMaximumSoftwareTriggerFrequencyHz) {
    throw std::invalid_argument(
        "--trigger-frequency-hz must be in the range 1..30");
  }
  if (options.image_transport == ImageTransport::nv12_bulk) {
    options.publisher.pack_raw10 = false;
    if (options.tuning_path == "disable" || options.tuning_path.size() >= 108) {
      throw std::invalid_argument("NV12 requires a valid ISP tuning path shorter than 108 bytes");
    }
  }
  if (options.probe_pixels == 0 || options.tuning_path.empty() ||
      options.publisher.socket_path.empty() ||
      options.raw8_uvc.socket_path.empty() ||
      options.generation_path.empty() || options.drain_timeout.count() <= 0) {
    throw std::invalid_argument("probe count and paths must be nonempty");
  }
  if (options.inherited_socket_fd >= 0 &&
      ::fcntl(options.inherited_socket_fd, F_GETFD) < 0) {
    throw std::invalid_argument("--socket-fd is not an open descriptor");
  }
  if (!options.data_endpoint_path.empty()) {
    if (options.data_endpoint_path != "/dev/usb-ffs/x5-data/ep1") {
      throw std::invalid_argument(
          "--data-endpoint must be /dev/usb-ffs/x5-data/ep1");
    }
    if (options.inherited_socket_fd < 0) {
      throw std::invalid_argument(
          "--data-endpoint requires the inherited x5-bulkd control socket");
    }
  }
  if (options.publisher.image_workers == 0 ||
      options.publisher.image_workers > 4) {
    throw std::invalid_argument("--image-workers must be in 1..4");
  }
  if (options.post_send_hold.count() >= options.drain_timeout.count() &&
      options.post_send_hold.count() != 0) {
    throw std::invalid_argument(
        "--post-send-hold-ms must be smaller than --drain-timeout-ms");
  }
  if (options.time_metadata.authority ==
          board::BoardTimeAuthority::trusted_gnss &&
      (!options.time_capture_uncertainty_was_set ||
       options.time_metadata.source_capture_uncertainty_ns == 0)) {
    throw std::invalid_argument(
        "trusted-gnss requires --time-capture-uncertainty-ns");
  }
  options.iio.maximum_samples = options.maximum_imu_samples;
  return options;
}

void require_audited_rggb_tuning(const std::string& path) {
  const std::string json = read_text(path);
  constexpr const char* key = "\"bayerPattern\"";
  std::optional<unsigned> observed;
  std::size_t position = 0;
  while ((position = json.find(key, position)) != std::string::npos) {
    position += std::char_traits<char>::length(key);
    position = json.find(':', position);
    if (position == std::string::npos) {
      throw std::runtime_error(path + " has malformed bayerPattern");
    }
    ++position;
    while (position < json.size() &&
           (json[position] == ' ' || json[position] == '\t' ||
            json[position] == '\r' || json[position] == '\n')) {
      ++position;
    }
    unsigned value = 0;
    const auto result = std::from_chars(json.data() + position,
                                        json.data() + json.size(), value, 10);
    if (result.ec != std::errc{} || result.ptr == json.data() + position) {
      throw std::runtime_error(path + " has nonnumeric bayerPattern");
    }
    if (observed && *observed != value) {
      throw std::runtime_error(path + " has conflicting bayerPattern values");
    }
    observed = value;
    position = static_cast<std::size_t>(result.ptr - json.data());
  }
  if (!observed) throw std::runtime_error(path + " has no bayerPattern");
  if (*observed != static_cast<unsigned>(HBN_ISP_RAW_RGGB)) {
    throw std::runtime_error(
        path + " bayerPattern is not BSP enum HBN_ISP_RAW_RGGB (0)");
  }
}

std::array<std::uint8_t, 16> linux_boot_id() {
  std::array<std::uint8_t, 16> result{};
  if (!board::parse_linux_boot_id(
          read_text("/proc/sys/kernel/random/boot_id"), result)) {
    throw std::runtime_error("invalid Linux boot_id");
  }
  return result;
}

std::uint64_t boot_id_u64(
    const std::array<std::uint8_t, 16>& boot_id) noexcept {
  std::uint64_t result = 0;
  for (unsigned index = 0; index < 8; ++index) {
    result |= static_cast<std::uint64_t>(boot_id[index]) << (index * 8U);
  }
  return result;
}

board::RawPixelFormat pixel_format(board::Raw10Alignment alignment) {
  if (alignment == board::Raw10Alignment::low_10_bits) {
    return board::RawPixelFormat::raw10_le16_lsb;
  }
  if (alignment == board::Raw10Alignment::high_10_bits) {
    return board::RawPixelFormat::raw10_le16_msb;
  }
  throw std::invalid_argument("RAW10 alignment is not publishable");
}

const char* scheduling_name(board::RealtimeScheduling scheduling) noexcept {
  switch (scheduling) {
    case board::RealtimeScheduling::disabled:
      return "disabled";
    case board::RealtimeScheduling::try_fifo:
      return "try";
    case board::RealtimeScheduling::require_fifo:
      return "required";
  }
  return "unknown";
}

const char* socket_write_mode_name(board::SocketWriteMode mode) noexcept {
  switch (mode) {
    case board::SocketWriteMode::gather:
      return "gather";
    case board::SocketWriteMode::record:
      return "record";
  }
  return "unknown";
}

const char* socket_io_mode_name(board::SocketIoMode mode) noexcept {
  switch (mode) {
    case board::SocketIoMode::nonblocking:
      return "nonblocking";
    case board::SocketIoMode::blocking:
      return "blocking";
  }
  return "unknown";
}

struct PipelineState {
  std::mutex mutex;
  std::condition_variable changed;
  bool camera_prepared = false;
  bool camera_ready = false;
  bool trigger_armed = false;
  bool alignment_ready = false;
  bool imu_ready = false;
  // The first RAW groups are used only to prove alignment and let every VIN
  // flow leave its MIPI startup wait.  They must not enter the public stream:
  // GPIO is intentionally paused afterwards while IIO buffers are enabled,
  // which would otherwise expose a multi-period gap between warmup frames and
  // the first production frame.
  bool streaming_ready = false;
  // X5CameraGroup enters its stopping callback before hbn_vflow_stop() or any
  // VIN/sensor close.  The camera thread waits there until the owner thread
  // has joined the GPIO and IIO workers and opens this barrier.
  bool camera_stopping = false;
  bool sources_quiesced = false;
  bool camera_done = false;
  bool imu_done = false;
  bool failed = false;
  int camera_result = 1;
  int imu_result = 1;
  std::string failure;
};

void fail(PipelineState& state, std::string message) {
  {
    std::lock_guard<std::mutex> lock(state.mutex);
    if (!state.failed) state.failure = std::move(message);
    state.failed = true;
  }
  state.changed.notify_all();
}

constexpr std::chrono::milliseconds kPipelineHealthPoll{50};

template <typename Predicate>
void wait_for_pipeline_state(PipelineState& state,
                             board::GpioSoftwareTrigger* trigger,
                             const Predicate& predicate) {
  for (;;) {
    if (trigger) {
      const std::string error = trigger->last_error();
      if (!error.empty()) {
        fail(state, "GPIO417 software trigger: " + error);
        return;
      }
    }
    std::unique_lock<std::mutex> lock(state.mutex);
    if (predicate(state) || state.failed || interrupted_signal != 0) return;
    // This is an interruptible condition-variable health poll, not a startup
    // delay. It lets signals and asynchronous GPIO worker errors terminate a
    // wait even though neither can safely notify PipelineState directly.
    state.changed.wait_for(lock, kPipelineHealthPoll);
  }
}

bool wait_for_first_trigger_pulse(
    board::GpioSoftwareTrigger& trigger,
    std::chrono::milliseconds timeout,
    PipelineState& state) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - std::chrono::steady_clock::now());
    const auto slice =
        std::max(std::chrono::milliseconds{1},
                 std::min(kPipelineHealthPoll, remaining));
    if (trigger.wait_for_first_pulse(slice)) return true;

    const std::string error = trigger.last_error();
    if (!error.empty()) {
      fail(state, "GPIO417 software trigger: " + error);
      return false;
    }
    if (!trigger.running()) {
      fail(state, "GPIO417 software trigger stopped before its first pulse");
      return false;
    }
    std::lock_guard<std::mutex> lock(state.mutex);
    if (state.failed || state.camera_stopping || state.camera_done ||
        interrupted_signal != 0) {
      return false;
    }
  }

  {
    std::lock_guard<std::mutex> lock(state.mutex);
    if (state.failed || state.camera_stopping || state.camera_done ||
        interrupted_signal != 0) {
      return false;
    }
  }
  fail(state, "GPIO417 first pulse timed out after " +
                  std::to_string(timeout.count()) + " ms");
  return false;
}

void install_signal_handlers() {
  struct sigaction action {};
  action.sa_handler = on_signal;
  sigemptyset(&action.sa_mask);
  action.sa_flags = 0;
  if (sigaction(SIGINT, &action, nullptr) != 0 ||
      sigaction(SIGTERM, &action, nullptr) != 0) {
    throw std::runtime_error("cannot install SIGINT/SIGTERM handlers");
  }
}

int run(const Options& options) {
  std::string main_thread_error;
  if (!board::configure_current_thread(
          options.publisher.thread_affinity_profile,
          board::ProducerThreadRole::main_auxiliary, 0, "x5us-main",
          main_thread_error)) {
    throw std::runtime_error("main thread runtime: " + main_thread_error);
  }
  require_audited_rggb_tuning(options.tuning_path);
  std::cerr << "Bayer evidence: " << options.tuning_path
            << " bayerPattern=0 and X5 BSP enum 0=RGGB\n";

  board::X5CameraGroupOptions camera_options;
  camera_options.camera_mask = options.camera_mask;
  camera_options.external_trigger = options.external_trigger;
  camera_options.read_exposure = options.read_exposure;
  camera_options.nv12 = options.image_transport == ImageTransport::nv12_bulk;
  camera_options.exposure_settings = options.device_parameters.cameras;
  camera_options.resolution_profile = options.device_parameters.resolution_profile;
  camera_options.isp_calibration_path = options.tuning_path;
  camera_options.maximum_groups = options.maximum_groups;
  camera_options.maximum_skew_ns = options.maximum_skew_ns;
  board::X5CameraGroup camera(camera_options);

  board::IioSource imu(options.iio);
  std::unique_ptr<board::GpioSoftwareTrigger> software_trigger;
  if (options.software_trigger) {
    auto trigger_options = options.trigger;
    trigger_options.thread_affinity_profile =
        options.publisher.thread_affinity_profile;
    // In external-slave mode hbn_vflow_start() itself waits for MIPI-HS
    // reception. GPIO must therefore run continuously across flow startup;
    // pausing after one pre-start pulse can recreate the startup deadlock.
    trigger_options.pause_after_first_pulse = false;
    software_trigger =
        std::make_unique<board::GpioSoftwareTrigger>(trigger_options);
  }
  const bool raw8_uvc_transport =
      options.image_transport == ImageTransport::raw8_uvc;
  const auto boot_id = linux_boot_id();
  std::unique_ptr<board::BoardTimeMetadataService> time_metadata_service;
  if (options.time_metadata.authority != board::BoardTimeAuthority::disabled) {
    time_metadata_service =
        std::make_unique<board::BoardTimeMetadataService>(
            options.time_metadata, boot_id);
    time_metadata_service->start();
  }
  auto publisher_options = options.publisher;
  publisher_options.session.capabilities =
      board::kCapabilityImu | board::kCapabilityPeriodicSession |
      board::kCapabilityTimeMetadata;
  publisher_options.session.imu_payload_version = 3;
  if (!raw8_uvc_transport) {
    publisher_options.session.capabilities |= board::kCapabilityImage;
  }
  if (!raw8_uvc_transport && options.external_trigger &&
      options.camera_mask == 0x0fU) {
    publisher_options.session.capabilities |=
        board::kCapabilityFourCameraFsync;
  }
  publisher_options.session.boot_id = boot_id;
  publisher_options.session.producer_start_monotonic_ns = monotonic_ns();
  // A nonzero tolerance is meaningful only with the advertised four-camera
  // external-FSYNC capability. In particular, a one-camera diagnostic must
  // not create an internally inconsistent SESSION merely because the caller
  // supplied --max-skew-ns.
  publisher_options.session.group_tolerance_ns =
      !raw8_uvc_transport && options.external_trigger &&
              options.camera_mask == 0x0fU
          ? options.maximum_skew_ns
          : 0;
  publisher_options.session.camera_mask =
      raw8_uvc_transport ? 0U : options.camera_mask;
  publisher_options.session.image_payload_version =
      raw8_uvc_transport ? 0U : 2U;
  publisher_options.next_generation = [path = options.generation_path] {
    return board::allocate_boot_generation(path);
  };
  board::ByteStreamFactory stream_factory;
  if (!options.data_endpoint_path.empty()) {
    const auto endpoint_path = options.data_endpoint_path;
    stream_factory = [endpoint_path] {
      return board::make_functionfs_in_stream(endpoint_path);
    };
  } else if (options.inherited_socket_fd >= 0) {
    const int fd = options.inherited_socket_fd;
    const auto timeout = publisher_options.send_timeout;
    const auto io_mode = publisher_options.socket_io_mode;
    stream_factory = [fd, timeout, io_mode] {
      return board::make_inherited_unix_byte_stream(fd, timeout, io_mode);
    };
  }
  board::AsyncPublisher publisher(publisher_options,
                                  std::move(stream_factory));
  std::unique_ptr<board::Raw8UvcPublisher> raw8_uvc_publisher;
  if (raw8_uvc_transport) {
    auto raw8_options = options.raw8_uvc;
    raw8_options.boot_id = boot_id_u64(boot_id);
    raw8_options.session_id = boot_id;
    raw8_options.hardware_synchronized = options.external_trigger;
    raw8_options.thread_affinity_profile =
        publisher_options.thread_affinity_profile;
    raw8_uvc_publisher =
        std::make_unique<board::Raw8UvcPublisher>(std::move(raw8_options));
  }

  PipelineState state;
  std::optional<board::Raw10Alignment> resolved_alignment;
  // The service already considers this child the sole Bulk IN writer. Start
  // its control/SESSION path before camera warmup can block or fail. This does
  // not make camera alignment or the sensor streaming boundary ready.
  bool publisher_started =
      board::start_publisher_for_control_replies(publisher, publisher_options);
  bool image_layout_ready = false;
  if (publisher_started)
    std::cerr << "control reply writer started before camera readiness\n";
  bool trigger_started = false;
  bool first_trigger_pulse = false;
  bool trigger_paused = false;
  bool trigger_resumed = false;
  std::uint64_t image_warmup_groups_discarded = 0;

  std::thread camera_thread([&] {
    std::string thread_error;
    if (!board::configure_current_thread(
            options.publisher.thread_affinity_profile,
            board::ProducerThreadRole::main_auxiliary, 0, "x5us-capture",
            thread_error)) {
      fail(state, "camera thread runtime: " + thread_error);
      {
        std::lock_guard<std::mutex> lock(state.mutex);
        state.camera_result = 1;
        state.camera_done = true;
      }
      state.changed.notify_all();
      return;
    }
    const int result = camera.run(
        [&](board::RawFrameGroup&& group) {
          try {
            if (!image_layout_ready) {
              if (!camera_options.nv12) {
              for (unsigned camera_id = 0; camera_id < group.frames.size();
                   ++camera_id) {
                if ((group.camera_mask & (1U << camera_id)) == 0) continue;
                const auto& frame = group.frames[camera_id];
                const auto probe = board::probe_raw10_alignment(
                    frame.pixels.data(), frame.width, frame.height,
                    frame.stride, options.probe_pixels);
                std::cerr << "RAW10 probe camera=" << camera_id << ' '
                          << board::describe(probe) << '\n';
                if (probe.alignment == board::Raw10Alignment::ambiguous ||
                    probe.alignment == board::Raw10Alignment::invalid) {
                  throw std::runtime_error(
                      "camera" + std::to_string(camera_id) +
                      " RAW10 alignment lacks decisive evidence");
                }
                if (resolved_alignment &&
                    *resolved_alignment != probe.alignment) {
                  throw std::runtime_error(
                      "selected cameras disagree on RAW10 alignment");
                }
                resolved_alignment = probe.alignment;
              }
              if (!resolved_alignment) {
                throw std::runtime_error("RAW group contains no selected frame");
              }
              }
              if (!publisher_started) {
                publisher.start();
                publisher_started = true;
              }
              if (raw8_uvc_publisher) raw8_uvc_publisher->start();
              image_layout_ready = true;
              {
                std::lock_guard<std::mutex> lock(state.mutex);
                state.alignment_ready = true;
              }
              state.changed.notify_all();
            }

            for (unsigned camera_id = 0; camera_id < group.frames.size();
                 ++camera_id) {
              if ((group.camera_mask & (1U << camera_id)) == 0) continue;
              if (camera_options.nv12) {
                if (group.frames[camera_id].pixel_format != board::RawPixelFormat::nv12)
                  throw std::runtime_error("ISP did not produce NV12");
                continue;
              }
              group.frames[camera_id].pixel_format =
                  pixel_format(*resolved_alignment);
              group.frames[camera_id].color_filter =
                  board::RawColorFilter::rggb;
            }
            bool publish_group = false;
            {
              std::lock_guard<std::mutex> lock(state.mutex);
              publish_group = state.streaming_ready && !state.failed &&
                              !state.camera_stopping;
            }
            if (!publish_group) {
              ++image_warmup_groups_discarded;
              return interrupted_signal == 0;
            }
            if (interrupted_signal != 0) return false;
            const auto group_raw_timestamp =
                group.frames[0].sensor_timestamp_ns;
            if (time_metadata_service) {
              std::array<std::uint64_t, 4> camera_raw_timestamps{};
              for (unsigned camera_id = 0; camera_id < group.frames.size();
                   ++camera_id) {
                if ((group.camera_mask & (1U << camera_id)) == 0) continue;
                camera_raw_timestamps[camera_id] =
                    group.frames[camera_id].sensor_timestamp_ns;
              }
              if (group.camera_mask == 0x0fU) {
                group.time_sync = time_metadata_service->camera_group(
                    camera_raw_timestamps, options.external_trigger,
                    group.camera_synchronized_timestamp_ns);
              } else {
                group.time_sync = time_metadata_service->camera(
                    group_raw_timestamp, options.external_trigger);
                if (group.time_sync.sensor_time_mapping_valid()) {
                  group.camera_synchronized_timestamp_ns[0] =
                      group.time_sync.synchronized_timestamp_ns;
                }
              }
            } else {
              group.time_sync = orbvi::usb::make_unsynchronized_time_metadata(
                  orbvi::usb::TimestampClockDomain::board_monotonic_raw,
                  group_raw_timestamp, boot_id);
              if (options.external_trigger) {
                group.time_sync.flags |=
                    orbvi::usb::kTimeCameraCommonTriggerValid;
              }
            }
            const bool accepted =
                raw8_uvc_publisher
                    ? raw8_uvc_publisher->enqueue(std::move(group))
                    : publisher.enqueue_image_group(std::move(group));
            if (!accepted) {
              std::string message =
                  "publisher rejected owned RAW frame group";
              const auto detail = raw8_uvc_publisher
                                      ? raw8_uvc_publisher->last_error()
                                      : publisher.last_error();
              if (!detail.empty()) message += ": " + detail;
              throw std::runtime_error(std::move(message));
            }
            return interrupted_signal == 0;
          } catch (const std::exception& error) {
            if (software_trigger) software_trigger->request_stop();
            fail(state, error.what());
            return false;
          } catch (...) {
            if (software_trigger) software_trigger->request_stop();
            fail(state, "unknown camera callback failure");
            return false;
          }
        },
        &interrupted_signal, [&] {
          {
            std::lock_guard<std::mutex> lock(state.mutex);
            state.camera_ready = true;
          }
          state.changed.notify_all();
        }, [&] {
          std::unique_lock<std::mutex> lock(state.mutex);
          state.camera_prepared = true;
          state.changed.notify_all();
          if (!software_trigger) return;

          // Keep the camera thread between prepare and hbn_vflow_start until
          // the GPIO worker owns the line. Once armed, the configured trigger source keeps
          // running throughout every selected flow's MIPI startup check.
          while (!state.trigger_armed && !state.failed &&
                 interrupted_signal == 0) {
            state.changed.wait_for(lock, kPipelineHealthPoll);
          }
          if (!state.trigger_armed) {
            throw std::runtime_error(
                "GPIO417 trigger was not armed after camera preparation");
          }
        }, [&] {
          // Acquisition has ended, but X5CameraGroup has not yet stopped or
          // destroyed a flow.  Hand shutdown to the owner thread and wait for
          // it to join both source workers.  Merely calling request_stop() here
          // is insufficient: GPIO could still be completing its 1 ms high
          // interval and the IIO buffers remain enabled until IioSource::run()
          // restores them.
          std::unique_lock<std::mutex> lock(state.mutex);
          state.camera_stopping = true;
          state.changed.notify_all();
          state.changed.wait(lock,
                             [&] { return state.sources_quiesced; });
        });
    {
      std::lock_guard<std::mutex> lock(state.mutex);
      state.camera_result = result;
      state.camera_done = true;
    }
    state.changed.notify_all();
  });

  if (software_trigger) {
    wait_for_pipeline_state(
        state, nullptr, [](const PipelineState& value) {
          return value.camera_prepared || value.camera_stopping ||
                 value.camera_done;
        });
    bool start_trigger = false;
    {
      std::lock_guard<std::mutex> lock(state.mutex);
      start_trigger = state.camera_prepared && !state.camera_stopping &&
                      !state.failed &&
                      interrupted_signal == 0;
    }
    bool camera_exited_before_ready = false;
    {
      std::lock_guard<std::mutex> lock(state.mutex);
      camera_exited_before_ready = !start_trigger && !state.failed &&
                                   interrupted_signal == 0;
    }
    if (camera_exited_before_ready) {
      fail(state, "camera exited before all sensors were prepared");
    } else {
      if (start_trigger) {
        try {
          software_trigger->start();
          trigger_started = true;
          {
            std::lock_guard<std::mutex> lock(state.mutex);
            state.trigger_armed = true;
          }
          state.changed.notify_all();
          first_trigger_pulse = wait_for_first_trigger_pulse(
              *software_trigger, options.trigger_first_pulse_timeout, state);
        } catch (const std::exception& error) {
          fail(state, std::string("cannot start GPIO417 software trigger: ") +
                          error.what());
        }
      }
    }
  }

  wait_for_pipeline_state(
      state, trigger_started ? software_trigger.get() : nullptr,
      [](const PipelineState& value) {
        return value.alignment_ready || value.camera_stopping ||
               value.camera_done;
      });
  bool alignment_available = false;
  bool camera_failed_before_alignment = false;
  {
    std::lock_guard<std::mutex> lock(state.mutex);
    alignment_available = state.alignment_ready && !state.camera_stopping &&
                          !state.failed &&
                          interrupted_signal == 0;
    camera_failed_before_alignment =
        (state.camera_stopping || state.camera_done) &&
        !state.alignment_ready && !state.failed &&
        interrupted_signal == 0;
  }
  if (camera_failed_before_alignment) {
    fail(state, "camera exited before a complete group and image-layout validation");
  }

  // Startup pulses are required for hbn_vflow_start and for obtaining a
  // decisive RAW group. Once that evidence exists, establish a low/quiescent
  // boundary before enabling IIO, then re-anchor the configured trigger phase.
  if (alignment_available && trigger_started && first_trigger_pulse) {
    software_trigger->request_pause();
    trigger_paused = software_trigger->wait_until_paused(
        options.trigger_first_pulse_timeout);
    if (!trigger_paused) {
      const auto detail = software_trigger->last_error();
      fail(state, detail.empty()
                      ? "GPIO417 did not reach a low paused state"
                      : "GPIO417 pause failed: " + detail);
    }
  }
  {
    std::lock_guard<std::mutex> lock(state.mutex);
    alignment_available = state.alignment_ready && !state.camera_stopping &&
                          !state.failed &&
                          interrupted_signal == 0;
  }

  std::thread imu_thread;
  const bool start_imu = alignment_available;
  if (start_imu) {
    try {
      imu_thread = std::thread([&] {
        std::string thread_error;
        if (!board::configure_current_thread(
                options.publisher.thread_affinity_profile,
                board::ProducerThreadRole::main_auxiliary, 0, "x5us-imu",
                thread_error)) {
          fail(state, "IMU thread runtime: " + thread_error);
          {
            std::lock_guard<std::mutex> lock(state.mutex);
            state.imu_result = 1;
            state.imu_done = true;
          }
          state.changed.notify_all();
          return;
        }
        const int result = imu.run(
            [&](board::IioSample&& sample) {
              auto transport_sample = board::to_transport_sample(sample);
              const auto raw_timestamp = static_cast<std::uint64_t>(
                  std::min(transport_sample.accel_timestamp_ns,
                           transport_sample.gyro_timestamp_ns));
              if (time_metadata_service) {
                transport_sample.time_sync = time_metadata_service->imu(
                    raw_timestamp, transport_sample.fsync_valid);
              } else {
                transport_sample.time_sync =
                    orbvi::usb::make_unsynchronized_time_metadata(
                        orbvi::usb::TimestampClockDomain::board_monotonic,
                        raw_timestamp, boot_id);
                if (transport_sample.fsync_valid) {
                  transport_sample.time_sync.flags |=
                      orbvi::usb::kTimeImuFsyncValid;
                }
              }
              if (!publisher.enqueue_imu(std::move(transport_sample))) {
                std::string message = "publisher rejected paired IMU sample";
                const auto detail = publisher.last_error();
                if (!detail.empty()) message += ": " + detail;
                if (software_trigger) software_trigger->request_stop();
                fail(state, std::move(message));
                return false;
              }
              return interrupted_signal == 0;
            },
            &interrupted_signal, [&] {
              {
                std::lock_guard<std::mutex> lock(state.mutex);
                state.imu_ready = true;
              }
              state.changed.notify_all();
            });
        {
          std::lock_guard<std::mutex> lock(state.mutex);
          state.imu_result = result;
          state.imu_done = true;
        }
        state.changed.notify_all();
      });
    } catch (const std::exception& error) {
      if (software_trigger) software_trigger->request_stop();
      fail(state, std::string("cannot start IIO thread: ") + error.what());
    }
  }

  if (start_imu) {
    wait_for_pipeline_state(
        state, trigger_started ? software_trigger.get() : nullptr,
        [](const PipelineState& value) {
          return value.imu_ready || value.imu_done || value.camera_stopping;
        });
    bool imu_exited_before_ready = false;
    {
      std::lock_guard<std::mutex> lock(state.mutex);
      imu_exited_before_ready = state.imu_done && !state.imu_ready &&
                                !state.failed && interrupted_signal == 0;
    }
    if (imu_exited_before_ready) {
      fail(state, "IIO source exited before both buffers became ready");
    }
  }

  if (trigger_started && trigger_paused) {
    bool resume_trigger = false;
    {
      std::lock_guard<std::mutex> lock(state.mutex);
      resume_trigger = state.alignment_ready && state.imu_ready &&
                       !state.camera_stopping && !state.camera_done &&
                       !state.failed &&
                       interrupted_signal == 0;
    }
    if (resume_trigger) {
      software_trigger->resume_after_warmup();
      trigger_resumed = true;
    }
  }

  {
    std::lock_guard<std::mutex> lock(state.mutex);
    state.streaming_ready = state.alignment_ready && state.imu_ready &&
                            !state.camera_stopping && !state.camera_done &&
                            !state.failed && interrupted_signal == 0 &&
                            (!trigger_started || trigger_resumed);
  }
  state.changed.notify_all();

  wait_for_pipeline_state(
      state, trigger_started ? software_trigger.get() : nullptr,
      [start_imu](const PipelineState& value) {
        return value.camera_stopping || value.camera_done ||
               (start_imu && value.imu_done);
      });

  // Stop and join both sources before releasing the camera stopping barrier.
  // join() guarantees GPIO417 is low/unexported.  Joining IIO guarantees both
  // buffers have been disabled and their saved settings restored.  The camera
  // callback cannot return into hbn_vflow_stop()/close until both are true.
  if (trigger_started) software_trigger->request_stop();
  imu.request_stop();
  camera.request_stop();
  if (trigger_started) software_trigger->join();
  if (imu_thread.joinable()) imu_thread.join();
  {
    std::lock_guard<std::mutex> lock(state.mutex);
    state.sources_quiesced = true;
  }
  state.changed.notify_all();
  if (camera_thread.joinable()) camera_thread.join();

  board::GpioSoftwareTriggerMetrics trigger_metrics;
  std::string trigger_error;
  std::string trigger_scheduling_warning;
  if (software_trigger) {
    trigger_metrics = software_trigger->metrics();
    trigger_error = software_trigger->last_error();
    trigger_scheduling_warning = software_trigger->scheduling_warning();
    if (!trigger_error.empty()) {
      fail(state, "GPIO417 software trigger: " + trigger_error);
    }
  }
  const bool trigger_timing_failed =
      options.software_trigger &&
      (trigger_metrics.skipped_deadlines != 0 ||
       trigger_metrics.lateness_violations != 0);

  // A bounded, otherwise-successful acquisition must not report success while
  // accepted tail records are still queued. Keep the serializer alive until
  // every accepted item has reached a terminal result, or fail after a bounded
  // deadline. Signal/error shutdown remains prompt and is accounted separately
  // by AsyncPublisher::stop().
  bool clean_before_drain = false;
  {
    std::lock_guard<std::mutex> lock(state.mutex);
    clean_before_drain = !state.failed && interrupted_signal == 0 &&
                         state.camera_result == 0 &&
                         (!start_imu || state.imu_result == 0);
  }
  bool publisher_drained = false;
  bool raw8_uvc_drained = !raw8_uvc_publisher;
  bool publisher_drain_interrupted = false;
  bool post_send_hold_completed = options.post_send_hold.count() == 0;
  if (publisher_started && clean_before_drain) {
    const auto shutdown_deadline =
        std::chrono::steady_clock::now() + options.drain_timeout;
    publisher_drained = publisher.drain_for(
        options.drain_timeout,
        [] { return interrupted_signal != 0; });
    publisher_drain_interrupted = interrupted_signal != 0;
    if (publisher_drained && raw8_uvc_publisher &&
        !publisher_drain_interrupted) {
      const auto now = std::chrono::steady_clock::now();
      const auto remaining =
          now < shutdown_deadline
              ? std::chrono::duration_cast<std::chrono::milliseconds>(
                    shutdown_deadline - now)
              : std::chrono::milliseconds{0};
      raw8_uvc_drained = raw8_uvc_publisher->drain_for(remaining);
    }
    if ((!publisher_drained || !raw8_uvc_drained) &&
        !publisher_drain_interrupted) {
      std::string message =
          "publisher did not drain accepted records within clean shutdown "
          "deadline of " +
          std::to_string(options.drain_timeout.count()) + " ms";
      const auto detail = publisher.last_error();
      if (!detail.empty()) message += ": " + detail;
      if (raw8_uvc_publisher) {
        const auto raw8_detail = raw8_uvc_publisher->last_error();
        if (!raw8_detail.empty()) message += "; raw8-uvc: " + raw8_detail;
      }
      fail(state, std::move(message));
    } else if (publisher_drained && raw8_uvc_drained &&
               !publisher_drain_interrupted &&
               options.post_send_hold.count() != 0) {
      const auto now = std::chrono::steady_clock::now();
      const auto remaining =
          now < shutdown_deadline
              ? std::chrono::duration_cast<std::chrono::milliseconds>(
                    shutdown_deadline - now)
              : std::chrono::milliseconds{0};
      post_send_hold_completed = publisher.post_send_hold_for(
          options.post_send_hold, remaining);
      if (!post_send_hold_completed) {
        std::string message =
            "publisher could not keep bulk.sock quiescent for " +
            std::to_string(options.post_send_hold.count()) +
            " ms within clean shutdown deadline";
        const auto detail = publisher.last_error();
        if (!detail.empty()) message += ": " + detail;
        fail(state, std::move(message));
      }
    }
  }
  if (raw8_uvc_publisher) raw8_uvc_publisher->stop();
  if (publisher_started) publisher.stop();

  if (clean_before_drain && trigger_timing_failed) {
    fail(state,
         "clean run had GPIO417 skipped deadlines or >2 ms lateness");
  }

  const auto camera_metrics = camera.metrics();
  const auto imu_metrics = imu.metrics();
  const auto publisher_metrics = publisher.metrics();
  const auto raw8_metrics = raw8_uvc_publisher
                                ? raw8_uvc_publisher->metrics()
                                : board::Raw8UvcPublisherMetrics{};
  const double image_prepare_seconds =
      static_cast<double>(publisher_metrics.image_prepare_wall_nanoseconds) /
      1.0e9;
  const double image_packed_MBps =
      image_prepare_seconds > 0.0
          ? static_cast<double>(
                publisher_metrics.image_packed_bytes_prepared) /
                image_prepare_seconds / 1.0e6
          : 0.0;
  const double image_wire_MBps =
      image_prepare_seconds > 0.0
          ? static_cast<double>(publisher_metrics.image_wire_bytes_prepared) /
                image_prepare_seconds / 1.0e6
          : 0.0;
  std::cerr << "camera groups=" << camera_metrics.accepted_groups
            << " warmup_discarded=" << image_warmup_groups_discarded
            << " skew_rejected="
            << camera_metrics.skew_rejected_opportunities
            << " max_observed_skew_ns="
            << camera_metrics.maximum_observed_skew_ns
            << " max_accepted_skew_ns="
            << camera_metrics.maximum_accepted_skew_ns
            << " acquired=" << camera_metrics.acquired_frames
            << " released=" << camera_metrics.released_frames << '\n'
            << "imu emitted=" << imu_metrics.emitted_samples
            << " pair_rejected="
            << imu_metrics.timestamp_pair_rejections
            << " fsync_rejected=" << imu_metrics.fsync_pair_rejections << '\n'
            << "trigger enabled=" << (options.software_trigger ? 1 : 0)
            << " gpio=" << board::kSoftwareTriggerGpio
            << " started=" << (trigger_started ? 1 : 0)
            << " first_pulse=" << (first_trigger_pulse ? 1 : 0)
            << " paused_for_iio=" << (trigger_paused ? 1 : 0)
            << " resumed=" << (trigger_resumed ? 1 : 0)
            << " frequency_hz=" << options.trigger.frequency_hz
            << " fifo_policy=" << scheduling_name(options.trigger.realtime)
            << " fifo_priority=" << options.trigger.fifo_priority
            << " pulses=" << trigger_metrics.pulses
            << " max_lateness_ns=" << trigger_metrics.max_lateness_ns
            << " lateness_violations="
            << trigger_metrics.lateness_violations
            << " skipped_deadlines=" << trigger_metrics.skipped_deadlines
            << " min_interval_ns=" << trigger_metrics.min_interval_ns
            << " max_interval_ns=" << trigger_metrics.max_interval_ns
            << " fifo_active=" << (trigger_metrics.fifo_active ? 1 : 0)
            << " fifo_failures=" << trigger_metrics.fifo_failures << '\n'
            << "publisher image_sent="
            << publisher_metrics.image_groups_sent
            << " image_accepted="
            << publisher_metrics.image_groups_accepted
            << " image_evicted=" << publisher_metrics.image_groups_evicted
            << " image_encoding_dropped="
            << publisher_metrics.image_groups_encoding_dropped
            << " image_shutdown_dropped="
            << publisher_metrics.image_groups_shutdown_dropped
            << " image_sent_group_id_valid="
            << (publisher_metrics.image_sent_group_id_valid ? 1 : 0)
            << " image_first_sent_group_id="
            << publisher_metrics.image_first_sent_group_id
            << " image_last_sent_group_id="
            << publisher_metrics.image_last_sent_group_id
            << " image_evicted_group_id_valid="
            << (publisher_metrics.image_evicted_group_id_valid ? 1 : 0)
            << " image_first_evicted_group_id="
            << publisher_metrics.image_first_evicted_group_id
            << " image_last_evicted_group_id="
            << publisher_metrics.image_last_evicted_group_id
            << " image_failed_group_id_valid="
            << (publisher_metrics.image_failed_group_id_valid ? 1 : 0)
            << " image_first_failed_group_id="
            << publisher_metrics.image_first_failed_group_id
            << " image_last_failed_group_id="
            << publisher_metrics.image_last_failed_group_id
            << " image_preparation_error_valid="
            << (publisher_metrics.image_preparation_error_valid ? 1 : 0)
            << " image_first_preparation_error="
            << std::quoted(publisher_metrics.image_first_preparation_error)
            << " image_last_preparation_error="
            << std::quoted(publisher_metrics.image_last_preparation_error)
            << " image_workers=" << publisher_options.image_workers
            << " packed_wire=" << (publisher_options.pack_raw10 ? 1 : 0)
            << " socket_write_mode="
            << socket_write_mode_name(publisher_options.socket_write_mode)
            << " socket_io_mode="
            << socket_io_mode_name(publisher_options.socket_io_mode)
            << " thread_affinity_profile="
            << board::thread_affinity_profile_name(
                   publisher_options.thread_affinity_profile)
            << " image_prepare_attempts="
            << publisher_metrics.image_prepare_attempts
            << " image_prepared="
            << publisher_metrics.image_groups_prepared
            << " image_frames_prepared="
            << publisher_metrics.image_frames_prepared
            << " image_input_bytes="
            << publisher_metrics.image_input_bytes_prepared
            << " image_packed_bytes="
            << publisher_metrics.image_packed_bytes_prepared
            << " image_wire_bytes="
            << publisher_metrics.image_wire_bytes_prepared
            << " image_prepare_wall_ns="
            << publisher_metrics.image_prepare_wall_nanoseconds
            << " image_prepare_max_ns="
            << publisher_metrics.image_prepare_max_nanoseconds
            << " image_worker_ns="
            << publisher_metrics.image_worker_nanoseconds
            << " x5_frame_id_carriers_verified="
            << publisher_metrics.x5_frame_id_carriers_verified
            << " x5_frame_id_carriers_normalized="
            << publisher_metrics.x5_frame_id_carriers_normalized
            << " x5_frame_id_carrier_mismatches="
            << publisher_metrics.x5_frame_id_carrier_mismatches
            << " image_packed_MBps=" << image_packed_MBps
            << " image_wire_MBps=" << image_wire_MBps
            << " image_send_attempts="
            << publisher_metrics.image_send_attempts
            << " image_send_wall_ns="
            << publisher_metrics.image_send_wall_nanoseconds
            << " image_send_max_ns="
            << publisher_metrics.image_send_max_nanoseconds
            << " image_pipeline_jobs="
            << publisher_metrics.image_pipeline_jobs
            << " image_pipeline_wait_ns="
            << publisher_metrics.image_pipeline_wait_nanoseconds
            << " image_pipeline_wait_max_ns="
            << publisher_metrics.image_pipeline_wait_max_nanoseconds
            << " image_pipeline_stale="
            << publisher_metrics.image_pipeline_stale_preparations
            << " image_queue_groups_hwm="
            << publisher_metrics.image_queue_groups_high_water
            << " image_queue_bytes_hwm="
            << publisher_metrics.image_queue_bytes_high_water
            << " imu_sent=" << publisher_metrics.imu_samples_sent
            << " imu_accepted=" << publisher_metrics.imu_samples_accepted
            << " imu_evicted=" << publisher_metrics.imu_samples_evicted
            << " imu_encoding_dropped="
            << publisher_metrics.imu_samples_encoding_dropped
            << " imu_shutdown_dropped="
            << publisher_metrics.imu_samples_shutdown_dropped
            << " imu_queue_hwm="
            << publisher_metrics.imu_queue_samples_high_water
            << " imu_encode_batch_attempts="
            << publisher_metrics.imu_encode_batch_attempts
            << " imu_encode_sample_attempts="
            << publisher_metrics.imu_encode_sample_attempts
            << " imu_encode_wall_ns="
            << publisher_metrics.imu_encode_wall_nanoseconds
            << " imu_encode_max_ns="
            << publisher_metrics.imu_encode_max_nanoseconds
            << " imu_send_batch_attempts="
            << publisher_metrics.imu_send_batch_attempts
            << " imu_send_sample_attempts="
            << publisher_metrics.imu_send_sample_attempts
            << " imu_send_wall_ns="
            << publisher_metrics.imu_send_wall_nanoseconds
            << " imu_send_max_ns="
            << publisher_metrics.imu_send_max_nanoseconds
            << " drained=" << (publisher_drained ? 1 : 0)
            << " drain_interrupted="
            << (publisher_drain_interrupted ? 1 : 0)
            << " post_send_hold_ms=" << options.post_send_hold.count()
            << " post_send_hold_completed="
            << (post_send_hold_completed ? 1 : 0)
            << " post_send_hold_attempts="
            << publisher_metrics.post_send_hold_attempts
            << " post_send_holds_completed="
            << publisher_metrics.post_send_holds_completed
            << " post_send_hold_failures="
            << publisher_metrics.post_send_hold_failures
            << " post_send_hold_ns="
            << publisher_metrics.post_send_hold_nanoseconds
            << " reconnects=" << publisher_metrics.reconnects
            << " periodic_session_encode_attempts="
            << publisher_metrics.periodic_session_encode_attempts
            << " periodic_session_encode_wall_ns="
            << publisher_metrics.periodic_session_encode_wall_nanoseconds
            << " periodic_session_encode_max_ns="
            << publisher_metrics.periodic_session_encode_max_nanoseconds
            << " periodic_session_send_attempts="
            << publisher_metrics.periodic_session_send_attempts
            << " periodic_session_send_wall_ns="
            << publisher_metrics.periodic_session_send_wall_nanoseconds
            << " periodic_session_send_max_ns="
            << publisher_metrics.periodic_session_send_max_nanoseconds
            << " socket_send_syscalls="
            << publisher_metrics.socket_send_syscalls
            << " socket_poll_waits="
            << publisher_metrics.socket_poll_waits
            << " socket_eagain_events="
            << publisher_metrics.socket_eagain_events
            << " socket_partial_writes="
            << publisher_metrics.socket_partial_writes
            << " socket_bytes_sent="
            << publisher_metrics.socket_bytes_sent
            << " transport_errors=" << publisher_metrics.transport_errors
            << " encoding_errors=" << publisher_metrics.encoding_errors
            << " fatal_errors=" << publisher_metrics.fatal_errors << '\n';
  if (raw8_uvc_publisher) {
    std::cerr << "raw8_uvc accepted=" << raw8_metrics.groups_accepted
              << " encoded=" << raw8_metrics.groups_encoded
              << " sent=" << raw8_metrics.groups_sent
              << " evicted=" << raw8_metrics.groups_evicted
              << " shutdown_dropped="
              << raw8_metrics.groups_shutdown_dropped
              << " queue_groups_hwm="
              << raw8_metrics.queue_groups_high_water
              << " queue_bytes_hwm=" << raw8_metrics.queue_bytes_high_water
              << " encode_wall_ns=" << raw8_metrics.encode_wall_nanoseconds
              << " encode_max_ns=" << raw8_metrics.encode_max_nanoseconds
              << " send_wall_ns=" << raw8_metrics.send_wall_nanoseconds
              << " send_max_ns=" << raw8_metrics.send_max_nanoseconds
              << " bytes_sent=" << raw8_metrics.bytes_sent
              << " connections=" << raw8_metrics.connections
              << " reconnects=" << raw8_metrics.reconnects
              << " transport_errors=" << raw8_metrics.transport_errors
              << " encoding_errors=" << raw8_metrics.encoding_errors
              << " drained=" << (raw8_uvc_drained ? 1 : 0) << '\n';
  }
  if (!trigger_scheduling_warning.empty()) {
    std::cerr << "trigger scheduling warning: "
              << trigger_scheduling_warning << '\n';
  }
  if (!trigger_error.empty()) {
    std::cerr << "trigger error: " << trigger_error << '\n';
  }

  if (clean_before_drain && interrupted_signal == 0 &&
      (publisher_metrics.image_groups_evicted != 0 ||
       publisher_metrics.image_groups_encoding_dropped != 0 ||
       publisher_metrics.image_groups_shutdown_dropped != 0 ||
       publisher_metrics.imu_samples_evicted != 0 ||
       publisher_metrics.imu_samples_encoding_dropped != 0 ||
       publisher_metrics.imu_samples_shutdown_dropped != 0 ||
       publisher_metrics.fatal_errors != 0 ||
       publisher_metrics.image_groups_sent !=
           publisher_metrics.image_groups_accepted ||
       publisher_metrics.imu_samples_sent !=
           publisher_metrics.imu_samples_accepted)) {
    fail(state,
         "clean validation run had publisher drops or incomplete sends");
  }
  if (clean_before_drain && interrupted_signal == 0 && raw8_uvc_publisher &&
      (raw8_metrics.groups_evicted != 0 ||
       raw8_metrics.groups_shutdown_dropped != 0 ||
       raw8_metrics.encoding_errors != 0 ||
       raw8_metrics.groups_sent != raw8_metrics.groups_accepted)) {
    fail(state,
         "clean validation run had RAW8 UVC drops or incomplete sends");
  }

  std::lock_guard<std::mutex> lock(state.mutex);
  if (state.failed) {
    std::cerr << "pipeline failure: " << state.failure << '\n';
    return 1;
  }
  if (interrupted_signal != 0) return 128 + interrupted_signal;
  if (state.camera_result != 0 || (start_imu && state.imu_result != 0)) {
    return 1;
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    Options options = parse_options(argc, argv);
    if (options.help) {
      usage(std::cout, argv[0]);
      return 0;
    }
    if (!options.parameters_file.empty()) {
      std::uint32_t revision = 0;
      std::string error;
      if (!board::load_device_parameters(options.parameters_file, options.device_parameters, revision, error))
        throw std::runtime_error("cannot load startup parameters: " + error);
      options.trigger.frequency_hz = options.device_parameters.trigger_hz;
      options.iio.sample_rate_hz = options.device_parameters.imu_hz;
      std::cerr << "device_parameters_revision=" << revision << " trigger_hz="
                << options.trigger.frequency_hz << " imu_hz=" << options.iio.sample_rate_hz
                << " resolution_profile=" << options.device_parameters.resolution_profile << '\n';
    }
    if (options.control_response_fd >= 0) {
      const int fd = options.control_response_fd;
      int type = 0; socklen_t size = sizeof(type);
      if (::getsockopt(fd, SOL_SOCKET, SO_TYPE, &type, &size) != 0 || type != SOCK_SEQPACKET)
        throw std::invalid_argument("control response descriptor is not SOCK_SEQPACKET");
      options.publisher.next_control_reply = [fd] {
        std::array<std::uint8_t, 557> bytes{};
        ssize_t count;
        do { count = ::recv(fd, bytes.data(), bytes.size(), MSG_DONTWAIT | MSG_TRUNC); }
        while (count < 0 && errno == EINTR);
        if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
          throw std::runtime_error("control reply receive failed");
        if (count > 556) throw std::runtime_error("oversized control reply");
        if (count <= 0) return std::vector<std::uint8_t>{};
        return std::vector<std::uint8_t>(bytes.begin(), bytes.begin() + count);
      };
    }
    install_signal_handlers();
    return run(options);
  } catch (const std::exception& error) {
    std::cerr << "orbvi-usb-producer: " << error.what() << '\n';
    usage(std::cerr, argv[0]);
    return 2;
  }
}
