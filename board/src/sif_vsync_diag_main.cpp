#include "orbvi_usb/board/gpio_trigger.hpp"
#include "orbvi_usb/board/sif_timestamp_mmio.hpp"
#include "orbvi_usb/board/x5_camera_group.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

namespace board = orbvi::usb::board;

namespace {

volatile sig_atomic_t interrupted = 0;

void on_signal(int signal) { interrupted = signal; }

std::uint64_t parse_u64(const char* value, const char* option) {
  if (!value || *value == '\0' || *value == '-') {
    throw std::invalid_argument(std::string(option) + " requires an integer");
  }
  errno = 0;
  char* end = nullptr;
  const auto parsed = std::strtoull(value, &end, 0);
  if (errno != 0 || !end || *end != '\0') {
    throw std::invalid_argument(std::string("invalid ") + option);
  }
  return static_cast<std::uint64_t>(parsed);
}

struct Options {
  std::string output;
  std::uint64_t groups = 3600;
  std::uint64_t maximum_software_skew_ns = 1000000;
  unsigned trigger_frequency_hz = board::kSoftwareTriggerFrequencyHz;
  bool sif_mmio_raw_ticks = false;
  bool help = false;
};

void usage(std::ostream& output, const char* executable) {
  output
      << "Usage: " << executable << " --output FILE [options]\n\n"
         "Independent four-camera X5 SIF IPI-VSYNC timestamp diagnostic.\n"
         "It enables TS_IPI_VSYNC, drives the existing GPIO417 30 Hz source,\n"
         "writes frame metadata only, and never opens USB or an IMU device.\n\n"
         "  --output FILE                 destination CSV (required)\n"
         "  --groups N                   complete groups (default 3600)\n"
         "  --max-software-skew-ns N     grouping gate (default 1000000)\n"
         "  --trigger-frequency-hz N     GPIO417 rate 1..30 (default 10)\n"
         "  --sif-mmio-raw-ticks         read-only /dev/mem 24 MHz latch\n"
         "  --help                        show this text\n";
}

Options parse_options(int argc, char** argv) {
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument(argv[index]);
    auto value = [&]() -> const char* {
      if (++index >= argc) {
        throw std::invalid_argument(argument + " requires a value");
      }
      return argv[index];
    };
    if (argument == "--help" || argument == "-h") {
      options.help = true;
    } else if (argument == "--output") {
      options.output = value();
    } else if (argument == "--groups") {
      options.groups = parse_u64(value(), "--groups");
    } else if (argument == "--max-software-skew-ns") {
      options.maximum_software_skew_ns =
          parse_u64(value(), "--max-software-skew-ns");
    } else if (argument == "--trigger-frequency-hz") {
      const auto parsed = parse_u64(value(), "--trigger-frequency-hz");
      if (parsed > std::numeric_limits<unsigned>::max()) {
        throw std::invalid_argument("--trigger-frequency-hz is too large");
      }
      options.trigger_frequency_hz = static_cast<unsigned>(parsed);
    } else if (argument == "--sif-mmio-raw-ticks") {
      options.sif_mmio_raw_ticks = true;
    } else {
      throw std::invalid_argument("unknown option: " + argument);
    }
  }
  if (options.help) return options;
  if (options.output.empty() || options.groups == 0 ||
      options.maximum_software_skew_ns == 0 ||
      options.trigger_frequency_hz == 0 ||
      options.trigger_frequency_hz > board::kMaximumSoftwareTriggerFrequencyHz) {
    throw std::invalid_argument(
        "output and positive groups/skew/rate (rate <= 30) are required");
  }
  return options;
}

void install_signal_handlers() {
  struct sigaction action {};
  action.sa_handler = on_signal;
  sigemptyset(&action.sa_mask);
  if (sigaction(SIGINT, &action, nullptr) != 0 ||
      sigaction(SIGTERM, &action, nullptr) != 0) {
    throw std::runtime_error("cannot install signal handlers");
  }
}

int run(const Options& options) {
  std::ofstream csv(options.output, std::ios::out | std::ios::trunc);
  if (!csv) throw std::runtime_error("cannot open output CSV");
  csv << "record_version,group_id,camera_id,vin_frame_id,"
         "vsync_valid,vsync_sec,vsync_usec,vsync_ns,"
         "software_raw_ns,software_realtime_ns,group_vsync_skew_ns,"
         "vsync_ticks_24m,mmio_valid,mmio_matches_bsp_timeval,"
         "group_tick_skew\n";

  std::unique_ptr<board::SifTimestampMmio> sif_mmio;
  if (options.sif_mmio_raw_ticks) {
    sif_mmio = std::make_unique<board::SifTimestampMmio>();
  }

  board::X5CameraGroupOptions camera_options;
  camera_options.camera_mask = 0x0f;
  camera_options.external_trigger = true;
  camera_options.enable_sif_vsync_timestamp = true;
  camera_options.copy_pixels = false;
  camera_options.maximum_groups = options.groups;
  camera_options.maximum_skew_ns = options.maximum_software_skew_ns;
  board::X5CameraGroup camera(camera_options);

  board::GpioSoftwareTriggerOptions trigger_options;
  trigger_options.frequency_hz = options.trigger_frequency_hz;
  board::GpioSoftwareTrigger trigger(trigger_options);

  std::uint64_t rows = 0;
  std::uint64_t invalid = 0;
  std::uint64_t mmio_mismatches = 0;
  std::uint64_t maximum_hardware_skew_ns = 0;
  const int result = camera.run(
      [&](board::RawFrameGroup&& group) {
        std::array<std::uint64_t, 4> raw_ticks{};
        std::array<bool, 4> mmio_matches{};
        std::uint64_t minimum_ticks = std::numeric_limits<std::uint64_t>::max();
        std::uint64_t maximum_ticks = 0;
        if (sif_mmio) {
          for (const auto& frame : group.frames) {
            const auto camera_id = static_cast<unsigned>(frame.camera_id);
            if (camera_id >= raw_ticks.size()) {
              throw std::runtime_error("camera id outside SIF MMIO map");
            }
            const auto ticks = sif_mmio->read_vsync_ticks(camera_id);
            raw_ticks[camera_id] = ticks;
            minimum_ticks = std::min(minimum_ticks, ticks);
            maximum_ticks = std::max(maximum_ticks, ticks);
            const auto converted = board::sif_ticks_to_timeval(ticks);
            mmio_matches[camera_id] = frame.sif_vsync_timestamp_valid &&
                converted.seconds ==
                    static_cast<std::uint64_t>(frame.sif_vsync_seconds) &&
                converted.microseconds ==
                    static_cast<std::uint64_t>(frame.sif_vsync_microseconds);
            if (!mmio_matches[camera_id]) ++mmio_mismatches;
          }
        }
        const std::uint64_t group_tick_skew =
            sif_mmio ? maximum_ticks - minimum_ticks : 0;
        std::uint64_t minimum = std::numeric_limits<std::uint64_t>::max();
        std::uint64_t maximum = 0;
        unsigned valid = 0;
        for (const auto& frame : group.frames) {
          if (!frame.sif_vsync_timestamp_valid) continue;
          minimum = std::min(minimum, frame.sif_vsync_timestamp_ns);
          maximum = std::max(maximum, frame.sif_vsync_timestamp_ns);
          ++valid;
        }
        const std::uint64_t skew = valid == 4 ? maximum - minimum : 0;
        maximum_hardware_skew_ns =
            std::max(maximum_hardware_skew_ns, skew);
        for (const auto& frame : group.frames) {
          if (!frame.sif_vsync_timestamp_valid) ++invalid;
          csv << "2," << group.group_id << ',' << frame.camera_id << ','
              << frame.frame_id << ','
              << (frame.sif_vsync_timestamp_valid ? 1 : 0) << ','
              << frame.sif_vsync_seconds << ','
              << frame.sif_vsync_microseconds << ','
              << frame.sif_vsync_timestamp_ns << ','
              << frame.sensor_timestamp_ns << ','
              << frame.system_timestamp_ns << ',' << skew << ','
              << raw_ticks[frame.camera_id] << ','
              << (sif_mmio ? 1 : 0) << ','
              << (mmio_matches[frame.camera_id] ? 1 : 0) << ','
              << group_tick_skew << '\n';
          ++rows;
        }
        if (!csv) throw std::runtime_error("write output CSV failed");
        return interrupted == 0;
      },
      &interrupted, {},
      [&] { trigger.start(); },
      [&] {
        trigger.request_stop();
        trigger.join();
      });
  trigger.request_stop();
  trigger.join();
  csv.flush();
  if (!csv) throw std::runtime_error("flush output CSV failed");

  const auto capture = camera.metrics();
  const auto pulses = trigger.metrics();
  std::cerr << "sif_vsync_diag groups=" << capture.accepted_groups
            << " rows=" << rows << " invalid_vsync=" << invalid
            << " mmio_mismatches=" << mmio_mismatches
            << " max_vsync_skew_ns=" << maximum_hardware_skew_ns
            << " gpio_pulses=" << pulses.pulses
            << " gpio_skipped_deadlines=" << pulses.skipped_deadlines
            << " copied_bytes=" << capture.copied_bytes << '\n';
  return result;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const auto options = parse_options(argc, argv);
    if (options.help) {
      usage(std::cout, argv[0]);
      return 0;
    }
    install_signal_handlers();
    return run(options);
  } catch (const std::exception& error) {
    std::cerr << "orbvi-sif-vsync-diag: " << error.what() << '\n';
    return 1;
  }
}
