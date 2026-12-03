#include "orbvi_usb/protocol.hpp"
#include "orbvi_usb/stream_parser.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

namespace usb = orbvi::usb;

struct Options {
  std::string stream_path;
  std::optional<std::uint32_t> expected_camera_mask;
  std::uint64_t skip_camera_frames = 0;
  double minimum_camera_fps = 0.0;
  double minimum_imu_hz = 0.0;
  std::optional<std::uint64_t> maximum_sync_skew_ns;
  bool help = false;
};

void usage(std::ostream& output, const char* program) {
  output
      << "Usage: " << program << " --stream FILE [checks]\n"
         "\n"
         "Strictly parse a saved X5US v2 stream and report camera, IMU and\n"
         "synchronization timing from original producer timestamps. This is\n"
         "an offline byte/timestamp audit; it is not a USB throughput test.\n"
         "\n"
         "  --expect-camera-mask N   require SESSION mask (for example 0xf)\n"
         "  --skip-camera-frames N   exclude first N frames/camera/session from\n"
         "                           steady-state camera timing (default 0)\n"
         "  --min-camera-fps N       require every selected steady camera rate\n"
         "  --min-imu-hz N           require IMU accel-timestamp rate\n"
         "  --max-sync-skew-ns N     require complete groups within N ns\n"
         "  --help                   show this text\n";
}

std::uint64_t parse_u64(const std::string& text, const char* option) {
  if (text.empty() || text.front() == '-') {
    throw std::invalid_argument(std::string(option) + " requires an unsigned integer");
  }
  errno = 0;
  char* end = nullptr;
  const auto value = std::strtoull(text.c_str(), &end, 0);
  if (errno != 0 || !end || *end != '\0') {
    throw std::invalid_argument(std::string("invalid value for ") + option + ": " + text);
  }
  return static_cast<std::uint64_t>(value);
}

double parse_nonnegative_double(const std::string& text, const char* option) {
  errno = 0;
  char* end = nullptr;
  const double value = std::strtod(text.c_str(), &end);
  if (errno != 0 || !end || *end != '\0' || !std::isfinite(value) || value < 0.0) {
    throw std::invalid_argument(std::string("invalid value for ") + option + ": " + text);
  }
  return value;
}

Options parse_options(int argc, char** argv) {
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument(argv[index]);
    const auto value = [&](const char* option) -> std::string {
      if (++index >= argc) throw std::invalid_argument(std::string(option) + " requires a value");
      return argv[index];
    };
    if (argument == "--help" || argument == "-h") {
      options.help = true;
    } else if (argument == "--stream") {
      options.stream_path = value("--stream");
    } else if (argument == "--expect-camera-mask") {
      const auto parsed = parse_u64(value("--expect-camera-mask"), "--expect-camera-mask");
      if (parsed == 0 || parsed > 0x0fU) {
        throw std::invalid_argument("--expect-camera-mask must be in 1..0xf");
      }
      options.expected_camera_mask = static_cast<std::uint32_t>(parsed);
    } else if (argument == "--skip-camera-frames") {
      options.skip_camera_frames =
          parse_u64(value("--skip-camera-frames"), "--skip-camera-frames");
    } else if (argument == "--min-camera-fps") {
      options.minimum_camera_fps =
          parse_nonnegative_double(value("--min-camera-fps"), "--min-camera-fps");
    } else if (argument == "--min-imu-hz") {
      options.minimum_imu_hz =
          parse_nonnegative_double(value("--min-imu-hz"), "--min-imu-hz");
    } else if (argument == "--max-sync-skew-ns") {
      options.maximum_sync_skew_ns =
          parse_u64(value("--max-sync-skew-ns"), "--max-sync-skew-ns");
    } else {
      throw std::invalid_argument("unknown option: " + argument);
    }
  }
  if (!options.help && options.stream_path.empty()) {
    throw std::invalid_argument("--stream is required");
  }
  return options;
}

struct IntervalStats {
  std::uint64_t samples = 0;
  std::uint64_t intervals = 0;
  std::uint64_t nonmonotonic = 0;
  std::uint64_t total_duration_ns = 0;
  std::uint64_t previous = 0;
  std::uint64_t minimum = std::numeric_limits<std::uint64_t>::max();
  std::uint64_t maximum = 0;
  std::uint64_t intervals_over_40_ms = 0;
  std::uint64_t intervals_over_50_ms = 0;
  long double mean = 0.0L;
  long double m2 = 0.0L;
  bool have_previous = false;

  void add(std::uint64_t timestamp) noexcept {
    ++samples;
    if (!have_previous) {
      previous = timestamp;
      have_previous = true;
      return;
    }
    if (timestamp <= previous) {
      ++nonmonotonic;
      previous = timestamp;
      return;
    }
    const std::uint64_t delta = timestamp - previous;
    previous = timestamp;
    total_duration_ns += delta;
    minimum = std::min(minimum, delta);
    maximum = std::max(maximum, delta);
    if (delta > 40'000'000U) ++intervals_over_40_ms;
    if (delta > 50'000'000U) ++intervals_over_50_ms;
    ++intervals;
    const long double difference = static_cast<long double>(delta) - mean;
    mean += difference / static_cast<long double>(intervals);
    m2 += difference * (static_cast<long double>(delta) - mean);
  }

  [[nodiscard]] double rate_hz() const noexcept {
    if (intervals == 0 || total_duration_ns == 0) return 0.0;
    return static_cast<double>(intervals) * 1.0e9 /
           static_cast<double>(total_duration_ns);
  }

  void break_series() noexcept { have_previous = false; }

  [[nodiscard]] double standard_deviation_ns() const noexcept {
    if (intervals < 2) return 0.0;
    return std::sqrt(static_cast<double>(m2 / static_cast<long double>(intervals - 1)));
  }
};

struct CameraStats {
  std::uint64_t frames = 0;
  std::uint64_t frames_seen_in_session = 0;
  std::uint64_t steady_frames = 0;
  std::uint64_t steady_skipped_frames = 0;
  std::uint64_t frame_id_gaps = 0;
  std::uint64_t frame_id_reorders = 0;
  std::uint64_t data_bytes = 0;
  bool have_frame_id = false;
  std::uint32_t last_frame_id = 0;
  bool have_layout = false;
  usb::ImageDescriptor layout{};
  std::uint64_t layout_changes = 0;
  IntervalStats sensor_time;
  IntervalStats steady_sensor_time;
  IntervalStats system_time;
  std::uint64_t timestamp_offset_samples = 0;
  std::int64_t minimum_system_minus_sensor_ns =
      std::numeric_limits<std::int64_t>::max();
  std::int64_t maximum_system_minus_sensor_ns =
      std::numeric_limits<std::int64_t>::min();
  long double mean_system_minus_sensor_ns = 0.0L;
};

struct GroupState {
  std::uint32_t mask = 0;
  std::uint64_t minimum_timestamp = std::numeric_limits<std::uint64_t>::max();
  std::uint64_t maximum_timestamp = 0;
  bool duplicate_camera = false;
};

class Analyzer {
 public:
  explicit Analyzer(const Options& options)
      : options_(options),
        parser_([this](usb::Message&& message) { on_message(std::move(message)); },
                usb::ProtocolMode::v2,
                [this](const usb::SessionEvent& event) { on_session(event); }) {}

  void feed(const std::uint8_t* data, std::size_t size) { parser_.feed(data, size); }

  int finish(std::uint64_t file_bytes) {
    finalize_groups();
    bool passed = decode_errors_ == 0 && parser_.buffered_bytes() == 0 &&
                  parser_.malformed_headers() == 0 && parser_.checksum_errors() == 0 &&
                  parser_.inactive_session_records() == 0 &&
                  parser_.sequence_errors() == 0 && parser_.sequence_gaps() == 0 &&
                  session_changes_ != 0 && timestamps_before_session_start_ == 0;
    if (options_.expected_camera_mask &&
        (session_mask_mismatches_ != 0 || latest_camera_mask_ != *options_.expected_camera_mask)) {
      passed = false;
    }
    for (std::size_t camera = 0; camera < cameras_.size(); ++camera) {
      const bool selected = (latest_camera_mask_ & (1U << camera)) != 0;
      if (selected && (cameras_[camera].frames == 0 ||
                       cameras_[camera].frame_id_gaps != 0 ||
                       cameras_[camera].frame_id_reorders != 0 ||
                       cameras_[camera].sensor_time.nonmonotonic != 0 ||
                       cameras_[camera].layout_changes != 0)) {
        passed = false;
      }
      if (selected && options_.minimum_camera_fps > 0.0 &&
          cameras_[camera].steady_sensor_time.rate_hz() < options_.minimum_camera_fps) {
        passed = false;
      }
    }
    if (imu_sequence_gaps_ != 0 || imu_sequence_reorders_ != 0 ||
        imu_accel_time_.nonmonotonic != 0 || imu_gyro_time_.nonmonotonic != 0 ||
        imu_header_timestamp_mismatches_ != 0) {
      passed = false;
    }
    if (options_.minimum_imu_hz > 0.0 && imu_accel_time_.rate_hz() < options_.minimum_imu_hz) {
      passed = false;
    }
    if (incomplete_groups_ != 0 || duplicate_group_cameras_ != 0) passed = false;
    if (options_.maximum_sync_skew_ns && maximum_group_skew_ns_ > *options_.maximum_sync_skew_ns) {
      passed = false;
    }

    std::cout << std::fixed << std::setprecision(3);
    std::cout << "evidence=offline_saved_stream_not_live_usb\n"
              << "file_bytes=" << file_bytes << '\n'
              << "camera_warmup_skip_per_session=" << options_.skip_camera_frames << '\n'
              << "camera_fps_basis=steady_after_warmup\n"
              << "session_changes=" << session_changes_ << '\n'
              << "periodic_sessions=" << periodic_sessions_ << '\n'
              << "latest_camera_mask=0x" << std::hex << latest_camera_mask_ << std::dec << '\n'
              << "latest_producer_start_monotonic_ns="
              << latest_producer_start_monotonic_ns_ << '\n'
              << "session_mask_mismatches=" << session_mask_mismatches_ << '\n'
              << "timestamps_before_session_start="
              << timestamps_before_session_start_ << '\n'
              << "messages=" << messages_ << '\n'
              << "decode_errors=" << decode_errors_ << '\n'
              << "parser_buffered_bytes=" << parser_.buffered_bytes() << '\n'
              << "parser_malformed_headers=" << parser_.malformed_headers() << '\n'
              << "parser_checksum_errors=" << parser_.checksum_errors() << '\n'
              << "parser_sequence_errors=" << parser_.sequence_errors() << '\n'
              << "parser_sequence_gaps=" << parser_.sequence_gaps() << '\n'
              << "parser_inactive_session_records=" << parser_.inactive_session_records() << '\n'
              << "groups_complete=" << complete_groups_ << '\n'
              << "groups_incomplete=" << incomplete_groups_ << '\n'
              << "groups_duplicate_camera=" << duplicate_group_cameras_ << '\n'
              << "groups_max_skew_ns=" << maximum_group_skew_ns_ << '\n';
    for (std::size_t camera = 0; camera < cameras_.size(); ++camera) {
      print_camera(camera, cameras_[camera]);
    }
    print_intervals("imu_accel", imu_accel_time_);
    print_intervals("imu_gyro", imu_gyro_time_);
    std::cout << "imu_samples=" << imu_samples_ << '\n'
              << "imu_sequence_gaps=" << imu_sequence_gaps_ << '\n'
              << "imu_sequence_reorders=" << imu_sequence_reorders_ << '\n'
              << "imu_header_timestamp_mismatches=" << imu_header_timestamp_mismatches_ << '\n'
              << "imu_pair_skew_max_ns=" << maximum_imu_pair_skew_ns_ << '\n'
              << "imu_fsync_valid=" << imu_fsync_valid_ << '\n'
              << "result=" << (passed ? "PASS" : "FAIL") << '\n';
    return passed ? 0 : 1;
  }

 private:
  void on_session(const usb::SessionEvent& event) {
    if (!event.changed) {
      ++periodic_sessions_;
      return;
    }
    finalize_groups();
    ++session_changes_;
    latest_camera_mask_ = event.info.camera_mask;
    latest_producer_start_monotonic_ns_ =
        event.info.producer_start_monotonic_ns;
    if (options_.expected_camera_mask && event.info.camera_mask != *options_.expected_camera_mask) {
      ++session_mask_mismatches_;
    }
    for (auto& camera : cameras_) {
      camera.have_frame_id = false;
      camera.frames_seen_in_session = 0;
      camera.sensor_time.break_series();
      camera.steady_sensor_time.break_series();
      camera.system_time.break_series();
    }
    have_imu_sequence_ = false;
    imu_accel_time_.break_series();
    imu_gyro_time_.break_series();
  }

  void on_message(usb::Message&& message) {
    ++messages_;
    if (latest_producer_start_monotonic_ns_ == 0 ||
        message.header.timestamp_ns < latest_producer_start_monotonic_ns_) {
      ++timestamps_before_session_start_;
    }
    if (message.header.type == usb::MessageType::image) {
      accept_image(message);
    } else if (message.header.type == usb::MessageType::imu) {
      accept_imu(message);
    } else {
      ++decode_errors_;
    }
  }

  void accept_image(const usb::Message& message) {
    usb::ImageDescriptor descriptor;
    std::string error;
    if (!usb::decode_image_descriptor(message.payload.data(), message.payload.size(), descriptor, error) ||
        descriptor.camera_id >= cameras_.size() ||
        message.payload.size() != usb::image_descriptor_size(descriptor.payload_version) + descriptor.data_size) {
      ++decode_errors_;
      return;
    }
    const auto* pixels = message.payload.data() + usb::image_descriptor_size(descriptor.payload_version);
    if (usb::crc32_iso_hdlc(pixels, descriptor.data_size) != descriptor.data_crc32) {
      ++decode_errors_;
      return;
    }
    auto& camera = cameras_[descriptor.camera_id];
    ++camera.frames;
    ++camera.frames_seen_in_session;
    camera.data_bytes += descriptor.data_size;
    if (camera.have_frame_id) {
      const std::uint32_t expected = camera.last_frame_id + 1U;
      if (descriptor.frame_id != expected) {
        const std::uint32_t forward = descriptor.frame_id - expected;
        if (forward < 0x80000000U) camera.frame_id_gaps += forward;
        else ++camera.frame_id_reorders;
      }
    }
    camera.have_frame_id = true;
    camera.last_frame_id = descriptor.frame_id;
    camera.sensor_time.add(message.header.timestamp_ns);
    if (camera.frames_seen_in_session <= options_.skip_camera_frames) {
      ++camera.steady_skipped_frames;
    } else {
      ++camera.steady_frames;
      camera.steady_sensor_time.add(message.header.timestamp_ns);
    }
    camera.system_time.add(descriptor.system_timestamp_ns);
    if (message.header.timestamp_ns <=
            static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max()) &&
        descriptor.system_timestamp_ns <=
            static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
      const auto offset =
          static_cast<std::int64_t>(descriptor.system_timestamp_ns) -
          static_cast<std::int64_t>(message.header.timestamp_ns);
      ++camera.timestamp_offset_samples;
      camera.minimum_system_minus_sensor_ns =
          std::min(camera.minimum_system_minus_sensor_ns, offset);
      camera.maximum_system_minus_sensor_ns =
          std::max(camera.maximum_system_minus_sensor_ns, offset);
      camera.mean_system_minus_sensor_ns +=
          (static_cast<long double>(offset) -
           camera.mean_system_minus_sensor_ns) /
          static_cast<long double>(camera.timestamp_offset_samples);
    } else {
      ++decode_errors_;
    }
    if (!camera.have_layout) {
      camera.layout = descriptor;
      camera.have_layout = true;
    } else if (camera.layout.width != descriptor.width ||
               camera.layout.height != descriptor.height ||
               camera.layout.stride != descriptor.stride ||
               camera.layout.pixel_format != descriptor.pixel_format ||
               camera.layout.color_filter != descriptor.color_filter ||
               camera.layout.orientation != descriptor.orientation) {
      ++camera.layout_changes;
    }
    auto& group = groups_[descriptor.sync_group_id];
    const std::uint32_t bit = 1U << descriptor.camera_id;
    if ((group.mask & bit) != 0) group.duplicate_camera = true;
    group.mask |= bit;
    group.minimum_timestamp = std::min(group.minimum_timestamp, message.header.timestamp_ns);
    group.maximum_timestamp = std::max(group.maximum_timestamp, message.header.timestamp_ns);
  }

  void accept_imu(const usb::Message& message) {
    usb::ImuSample sample;
    std::string error;
    if (!usb::decode_imu_payload(message.payload.data(), message.payload.size(), sample, error) ||
        !sample.crc_valid || sample.payload_version != 2 ||
        sample.accel_timestamp_ns <= 0 || sample.gyro_timestamp_ns <= 0) {
      ++decode_errors_;
      return;
    }
    ++imu_samples_;
    if (have_imu_sequence_) {
      const std::uint64_t expected = last_imu_sequence_ + 1U;
      if (sample.sample_sequence > expected) {
        imu_sequence_gaps_ += sample.sample_sequence - expected;
      } else if (sample.sample_sequence < expected) {
        ++imu_sequence_reorders_;
      }
    }
    have_imu_sequence_ = true;
    last_imu_sequence_ = sample.sample_sequence;
    imu_accel_time_.add(static_cast<std::uint64_t>(sample.accel_timestamp_ns));
    imu_gyro_time_.add(static_cast<std::uint64_t>(sample.gyro_timestamp_ns));
    const std::uint64_t pair_skew = sample.accel_timestamp_ns >= sample.gyro_timestamp_ns
                                        ? static_cast<std::uint64_t>(sample.accel_timestamp_ns - sample.gyro_timestamp_ns)
                                        : static_cast<std::uint64_t>(sample.gyro_timestamp_ns - sample.accel_timestamp_ns);
    maximum_imu_pair_skew_ns_ = std::max(maximum_imu_pair_skew_ns_, pair_skew);
    const auto expected_header = static_cast<std::uint64_t>(
        std::min(sample.accel_timestamp_ns, sample.gyro_timestamp_ns));
    if (message.header.timestamp_ns != expected_header) ++imu_header_timestamp_mismatches_;
    if ((sample.status & usb::kImuStatusFsyncValid) != 0) ++imu_fsync_valid_;
  }

  void finalize_groups() {
    for (const auto& item : groups_) {
      const auto& group = item.second;
      if (group.duplicate_camera) ++duplicate_group_cameras_;
      if (group.mask == latest_camera_mask_) {
        ++complete_groups_;
        if (group.maximum_timestamp >= group.minimum_timestamp) {
          maximum_group_skew_ns_ = std::max(
              maximum_group_skew_ns_, group.maximum_timestamp - group.minimum_timestamp);
        }
      } else {
        ++incomplete_groups_;
      }
    }
    groups_.clear();
  }

  static void print_intervals(const std::string& prefix, const IntervalStats& value) {
    std::cout << prefix << "_samples=" << value.samples << '\n'
              << prefix << "_rate_hz=" << value.rate_hz() << '\n'
              << prefix << "_nonmonotonic=" << value.nonmonotonic << '\n'
              << prefix << "_dt_min_ns=" << (value.intervals ? value.minimum : 0) << '\n'
              << prefix << "_dt_mean_ns=" << static_cast<double>(value.mean) << '\n'
              << prefix << "_dt_max_ns=" << value.maximum << '\n'
              << prefix << "_dt_stddev_ns=" << value.standard_deviation_ns() << '\n';
  }

  static void print_camera(std::size_t index, const CameraStats& camera) {
    const std::string prefix = "camera" + std::to_string(index);
    std::cout << prefix << "_frames=" << camera.frames << '\n'
              << prefix << "_frame_id_gaps=" << camera.frame_id_gaps << '\n'
              << prefix << "_frame_id_reorders=" << camera.frame_id_reorders << '\n'
              << prefix << "_data_bytes=" << camera.data_bytes << '\n'
              << prefix << "_layout_changes=" << camera.layout_changes << '\n';
    if (camera.have_layout) {
      std::cout << prefix << "_width=" << camera.layout.width << '\n'
                << prefix << "_height=" << camera.layout.height << '\n'
                << prefix << "_stride=" << camera.layout.stride << '\n'
                << prefix << "_format=" << usb::to_string(camera.layout.pixel_format) << '\n'
                << prefix << "_cfa=" << static_cast<std::uint32_t>(camera.layout.color_filter) << '\n';
    }
    print_intervals(prefix, camera.sensor_time);
    std::cout << prefix << "_steady_frames=" << camera.steady_frames << '\n'
              << prefix << "_steady_skipped_frames=" << camera.steady_skipped_frames << '\n';
    print_intervals(prefix + "_steady", camera.steady_sensor_time);
    std::cout << prefix << "_steady_dt_gt_40ms="
              << camera.steady_sensor_time.intervals_over_40_ms << '\n'
              << prefix << "_steady_dt_gt_50ms="
              << camera.steady_sensor_time.intervals_over_50_ms << '\n';
    print_intervals(prefix + "_system", camera.system_time);
    std::cout << prefix << "_system_minus_sensor_min_ns="
              << (camera.timestamp_offset_samples
                      ? camera.minimum_system_minus_sensor_ns
                      : 0)
              << '\n'
              << prefix << "_system_minus_sensor_mean_ns="
              << static_cast<double>(camera.mean_system_minus_sensor_ns)
              << '\n'
              << prefix << "_system_minus_sensor_max_ns="
              << (camera.timestamp_offset_samples
                      ? camera.maximum_system_minus_sensor_ns
                      : 0)
              << '\n'
              << prefix << "_system_minus_sensor_span_ns="
              << (camera.timestamp_offset_samples
                      ? camera.maximum_system_minus_sensor_ns -
                            camera.minimum_system_minus_sensor_ns
                      : 0)
              << '\n';
  }

  const Options& options_;
  usb::StreamParser parser_;
  std::array<CameraStats, 4> cameras_{};
  std::map<std::uint32_t, GroupState> groups_;
  std::uint32_t latest_camera_mask_ = 0;
  std::uint64_t latest_producer_start_monotonic_ns_ = 0;
  std::uint64_t session_changes_ = 0;
  std::uint64_t periodic_sessions_ = 0;
  std::uint64_t session_mask_mismatches_ = 0;
  std::uint64_t timestamps_before_session_start_ = 0;
  std::uint64_t messages_ = 0;
  std::uint64_t decode_errors_ = 0;
  std::uint64_t complete_groups_ = 0;
  std::uint64_t incomplete_groups_ = 0;
  std::uint64_t duplicate_group_cameras_ = 0;
  std::uint64_t maximum_group_skew_ns_ = 0;
  std::uint64_t imu_samples_ = 0;
  bool have_imu_sequence_ = false;
  std::uint64_t last_imu_sequence_ = 0;
  std::uint64_t imu_sequence_gaps_ = 0;
  std::uint64_t imu_sequence_reorders_ = 0;
  std::uint64_t imu_header_timestamp_mismatches_ = 0;
  std::uint64_t maximum_imu_pair_skew_ns_ = 0;
  std::uint64_t imu_fsync_valid_ = 0;
  IntervalStats imu_accel_time_;
  IntervalStats imu_gyro_time_;
};

}  // namespace

int main(int argc, char** argv) {
  try {
    const Options options = parse_options(argc, argv);
    if (options.help) {
      usage(std::cout, argv[0]);
      return 0;
    }
    std::ifstream input(options.stream_path, std::ios::binary);
    if (!input) throw std::runtime_error("cannot open " + options.stream_path);
    Analyzer analyzer(options);
    std::vector<std::uint8_t> buffer(1024U * 1024U);
    std::uint64_t bytes = 0;
    while (input) {
      input.read(reinterpret_cast<char*>(buffer.data()),
                 static_cast<std::streamsize>(buffer.size()));
      const auto count = input.gcount();
      if (count <= 0) break;
      analyzer.feed(buffer.data(), static_cast<std::size_t>(count));
      bytes += static_cast<std::uint64_t>(count);
    }
    if (!input.eof()) throw std::runtime_error("read failed for " + options.stream_path);
    return analyzer.finish(bytes);
  } catch (const std::exception& error) {
    std::cerr << "orbvi_x5us_analyze: " << error.what() << '\n';
    usage(std::cerr, argc > 0 ? argv[0] : "orbvi_x5us_analyze");
    return 2;
  }
}
