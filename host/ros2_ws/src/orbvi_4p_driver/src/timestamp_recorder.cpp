#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "orbvi_4p_driver/orbvi_usb_node_factory.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

using DiagnosticMap = std::map<std::string, std::map<std::string, std::string>>;

struct Options {
  double duration_seconds = 1800.0;
  double progress_seconds = 60.0;
  std::filesystem::path output_directory;
  bool intra_process = false;
};

std::string require_value(int argc, char **argv, int &index) {
  if (++index >= argc) throw std::invalid_argument("missing option value");
  return argv[index];
}

Options parse_options(int argc, char **argv) {
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--ros-args") {
      // Remaining arguments belong to rclcpp and are intentionally left in
      // argv for rclcpp::init().  Keep all recorder options before this token.
      break;
    } else if (argument == "--duration") {
      options.duration_seconds = std::stod(require_value(argc, argv, index));
    } else if (argument == "--progress-sec") {
      options.progress_seconds = std::stod(require_value(argc, argv, index));
    } else if (argument == "--output-dir") {
      options.output_directory = require_value(argc, argv, index);
    } else if (argument == "--intra-process") {
      options.intra_process = true;
    } else if (argument == "--help" || argument == "-h") {
      std::cout
          << "Usage: orbvi_ros_timestamp_recorder --output-dir DIR [options]\n"
          << "  --duration SEC       record duration (default 1800)\n"
          << "  --progress-sec SEC   progress period (default 60)\n"
          << "  --intra-process      own the USB bridge and bypass DDS for samples\n";
      std::exit(0);
    } else {
      throw std::invalid_argument("unknown option: " + argument);
    }
  }
  if (options.output_directory.empty()) {
    throw std::invalid_argument("--output-dir is required");
  }
  if (!std::isfinite(options.duration_seconds) ||
      options.duration_seconds <= 0.0 ||
      !std::isfinite(options.progress_seconds) ||
      options.progress_seconds <= 0.0) {
    throw std::invalid_argument("duration and progress period must be positive");
  }
  return options;
}

std::int64_t monotonic_nanoseconds() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

std::int64_t stamp_nanoseconds(const builtin_interfaces::msg::Time &stamp) {
  return static_cast<std::int64_t>(stamp.sec) * 1000000000LL +
         static_cast<std::int64_t>(stamp.nanosec);
}

std::string json_escape(const std::string &input) {
  std::ostringstream output;
  for (const unsigned char character : input) {
    switch (character) {
      case '"': output << "\\\""; break;
      case '\\': output << "\\\\"; break;
      case '\b': output << "\\b"; break;
      case '\f': output << "\\f"; break;
      case '\n': output << "\\n"; break;
      case '\r': output << "\\r"; break;
      case '\t': output << "\\t"; break;
      default:
        if (character < 0x20U) {
          output << "\\u" << std::hex << std::setw(4) << std::setfill('0')
                 << static_cast<unsigned>(character) << std::dec;
        } else {
          output << static_cast<char>(character);
        }
    }
  }
  return output.str();
}

std::string csv_escape(const std::string &input) {
  if (input.find_first_of(",\"\r\n") == std::string::npos) return input;
  std::string output = "\"";
  for (const char character : input) {
    if (character == '"') output.push_back('"');
    output.push_back(character);
  }
  output.push_back('"');
  return output;
}

std::optional<std::int64_t> integer_value(
    const DiagnosticMap &diagnostics, const std::string &status,
    const std::string &key) {
  const auto status_iterator = diagnostics.find(status);
  if (status_iterator == diagnostics.end()) return std::nullopt;
  const auto value_iterator = status_iterator->second.find(key);
  if (value_iterator == status_iterator->second.end()) return std::nullopt;
  try {
    std::size_t consumed = 0;
    const auto value = std::stoll(value_iterator->second, &consumed, 0);
    if (consumed != value_iterator->second.size()) return std::nullopt;
    return value;
  } catch (const std::exception &) {
    return std::nullopt;
  }
}

std::optional<std::int64_t> counter_delta(
    const DiagnosticMap &first, const DiagnosticMap &last,
    const std::string &status, const std::string &key) {
  const auto begin = integer_value(first, status, key);
  const auto end = integer_value(last, status, key);
  if (!begin || !end || *end < *begin) return std::nullopt;
  return *end - *begin;
}

struct StreamSummary {
  std::uint64_t samples = 0;
  std::uint64_t zero_stamps = 0;
  std::uint64_t repeated_stamps = 0;
  std::uint64_t regressed_stamps = 0;
  std::uint64_t large_intervals = 0;
  std::uint64_t inferred_missing = 0;
  std::int64_t first_stamp_ns = 0;
  std::int64_t last_stamp_ns = 0;
  std::int64_t first_receive_ns = 0;
  std::int64_t last_receive_ns = 0;
  std::int64_t minimum_interval_ns = 0;
  std::int64_t maximum_interval_ns = 0;
  long double interval_sum_ns = 0.0L;
  std::uint64_t interval_samples = 0;
};

class StreamRecorder {
 public:
  StreamRecorder(std::string alias, std::string topic, double expected_hz,
                 const std::filesystem::path &output_directory)
      : alias_(std::move(alias)),
        topic_(std::move(topic)),
        expected_hz_(expected_hz),
        output_(output_directory / (alias_ + "_timestamps.csv"),
                std::ios::out | std::ios::trunc) {
    if (!output_) throw std::runtime_error("cannot open timestamp CSV for " + alias_);
    output_.rdbuf()->pubsetbuf(buffer_.data(), buffer_.size());
    output_ << "index,header_stamp_ns,receive_monotonic_ns\n";
  }

  void observe(std::int64_t sensor_stamp_ns, std::int64_t receive_ns) {
    std::lock_guard<std::mutex> lock(mutex_);
    ++summary_.samples;
    output_ << summary_.samples << ',' << sensor_stamp_ns << ',' << receive_ns
            << '\n';
    if (sensor_stamp_ns == 0) ++summary_.zero_stamps;
    if (summary_.samples == 1) {
      summary_.first_stamp_ns = sensor_stamp_ns;
      summary_.first_receive_ns = receive_ns;
    } else {
      const auto delta = sensor_stamp_ns - summary_.last_stamp_ns;
      if (delta == 0) {
        ++summary_.repeated_stamps;
      } else if (delta < 0) {
        ++summary_.regressed_stamps;
      } else {
        ++summary_.interval_samples;
        summary_.interval_sum_ns += static_cast<long double>(delta);
        if (summary_.minimum_interval_ns == 0 ||
            delta < summary_.minimum_interval_ns) {
          summary_.minimum_interval_ns = delta;
        }
        summary_.maximum_interval_ns =
            std::max(summary_.maximum_interval_ns, delta);
        const long double expected_ns = 1000000000.0L / expected_hz_;
        if (static_cast<long double>(delta) > expected_ns * 1.5L) {
          ++summary_.large_intervals;
          const auto periods = static_cast<std::int64_t>(
              std::llround(static_cast<long double>(delta) / expected_ns));
          if (periods > 1) {
            summary_.inferred_missing += static_cast<std::uint64_t>(periods - 1);
          }
        }
      }
    }
    summary_.last_stamp_ns = sensor_stamp_ns;
    summary_.last_receive_ns = receive_ns;
  }

  StreamSummary summary() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return summary_;
  }

  const std::string &alias() const { return alias_; }
  const std::string &topic() const { return topic_; }
  double expected_hz() const { return expected_hz_; }

 private:
  std::string alias_;
  std::string topic_;
  double expected_hz_;
  mutable std::mutex mutex_;
  StreamSummary summary_;
  std::array<char, 1024 * 1024> buffer_{};
  std::ofstream output_;
};

class TimestampRecorderNode : public rclcpp::Node {
 public:
  TimestampRecorderNode(const std::filesystem::path &output_directory,
                        const rclcpp::NodeOptions &node_options)
      : Node("orbvi_ros_timestamp_recorder", node_options),
        diagnostic_output_(output_directory / "diagnostics.csv",
                           std::ios::out | std::ios::trunc) {
    if (!diagnostic_output_) {
      throw std::runtime_error("cannot open diagnostics.csv");
    }
    diagnostic_output_ << "receive_monotonic_ns,status,key,value\n";

    add_image("cam0", "/orbvi/cam0/image_raw", output_directory);
    add_image("cam1", "/orbvi/cam1/image_raw", output_directory);
    add_image("cam2", "/orbvi/cam2/image_raw", output_directory);
    add_image("cam3", "/orbvi/cam3/image_raw", output_directory);
    add_imu(output_directory);

    auto diagnostics_group = create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions options;
    options.callback_group = diagnostics_group;
    callback_groups_.push_back(diagnostics_group);
    diagnostics_subscription_ = create_subscription<
        diagnostic_msgs::msg::DiagnosticArray>(
        "/orbvi/diagnostics", rclcpp::QoS(10).reliable(),
        [this](const diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
          on_diagnostics(*message);
        },
        options);
  }

  std::map<std::string, StreamSummary> stream_summaries() const {
    std::map<std::string, StreamSummary> result;
    for (const auto &entry : recorders_) {
      result.emplace(entry.first, entry.second->summary());
    }
    return result;
  }

  DiagnosticMap first_diagnostics() const {
    std::lock_guard<std::mutex> lock(diagnostic_mutex_);
    return first_diagnostics_;
  }

  DiagnosticMap latest_diagnostics() const {
    std::lock_guard<std::mutex> lock(diagnostic_mutex_);
    return latest_diagnostics_;
  }

  std::uint64_t diagnostic_messages() const {
    return diagnostic_messages_.load(std::memory_order_relaxed);
  }

  const std::map<std::string, std::unique_ptr<StreamRecorder>> &recorders() const {
    return recorders_;
  }

 private:
  void add_image(const std::string &alias, const std::string &topic,
                 const std::filesystem::path &output_directory) {
    auto recorder = std::make_unique<StreamRecorder>(alias, topic, 30.0,
                                                     output_directory);
    auto *recorder_pointer = recorder.get();
    recorders_.emplace(alias, std::move(recorder));
    auto group = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions options;
    options.callback_group = group;
    callback_groups_.push_back(group);
    auto qos = rclcpp::SensorDataQoS().keep_last(8);
    image_subscriptions_.push_back(create_subscription<sensor_msgs::msg::Image>(
        topic, qos,
        [recorder_pointer](std::unique_ptr<sensor_msgs::msg::Image> message) {
          recorder_pointer->observe(stamp_nanoseconds(message->header.stamp),
                                    monotonic_nanoseconds());
        },
        options));
  }

  void add_imu(const std::filesystem::path &output_directory) {
    auto recorder = std::make_unique<StreamRecorder>("imu", "/orbvi/imu0", 1000.0,
                                                     output_directory);
    auto *recorder_pointer = recorder.get();
    recorders_.emplace("imu", std::move(recorder));
    auto group = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions options;
    options.callback_group = group;
    callback_groups_.push_back(group);
    auto qos = rclcpp::SensorDataQoS().keep_last(8192).reliable();
    imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
        "/orbvi/imu0", qos,
        [recorder_pointer](std::unique_ptr<sensor_msgs::msg::Imu> message) {
          recorder_pointer->observe(stamp_nanoseconds(message->header.stamp),
                                    monotonic_nanoseconds());
        },
        options);
  }

  void on_diagnostics(const diagnostic_msgs::msg::DiagnosticArray &message) {
    const auto receive_ns = monotonic_nanoseconds();
    DiagnosticMap selected;
    for (const auto &status : message.status) {
      if (status.name != "orbvi_4p_driver/usb" &&
          status.name != "orbvi_4p_driver/x5us") {
        continue;
      }
      auto &values = selected[status.name];
      values["__level"] = std::to_string(status.level);
      values["__message"] = status.message;
      for (const auto &entry : status.values) values[entry.key] = entry.value;
    }
    if (selected.empty()) return;
    {
      std::lock_guard<std::mutex> lock(diagnostic_mutex_);
      if (first_diagnostics_.empty()) first_diagnostics_ = selected;
      latest_diagnostics_ = selected;
      for (const auto &status : selected) {
        for (const auto &entry : status.second) {
          diagnostic_output_ << receive_ns << ',' << csv_escape(status.first)
                             << ',' << csv_escape(entry.first) << ','
                             << csv_escape(entry.second) << '\n';
        }
      }
    }
    diagnostic_messages_.fetch_add(1, std::memory_order_relaxed);
  }

  std::map<std::string, std::unique_ptr<StreamRecorder>> recorders_;
  std::vector<rclcpp::CallbackGroup::SharedPtr> callback_groups_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr>
      image_subscriptions_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
      diagnostics_subscription_;
  mutable std::mutex diagnostic_mutex_;
  DiagnosticMap first_diagnostics_;
  DiagnosticMap latest_diagnostics_;
  std::atomic<std::uint64_t> diagnostic_messages_{0};
  std::ofstream diagnostic_output_;
};

std::vector<std::string> evaluate(
    const std::map<std::string, StreamSummary> &streams,
    const DiagnosticMap &first_diagnostics,
    const DiagnosticMap &diagnostics) {
  std::vector<std::string> errors;
  for (const auto &entry : streams) {
    const auto &name = entry.first;
    const auto &stream = entry.second;
    if (stream.samples == 0) errors.push_back(name + ": no messages");
    if (stream.zero_stamps != 0) {
      errors.push_back(name + ": zero_stamps=" +
                       std::to_string(stream.zero_stamps));
    }
    if (stream.repeated_stamps != 0) {
      errors.push_back(name + ": repeated_stamps=" +
                       std::to_string(stream.repeated_stamps));
    }
    if (stream.regressed_stamps != 0) {
      errors.push_back(name + ": regressed_stamps=" +
                       std::to_string(stream.regressed_stamps));
    }
    if (stream.inferred_missing != 0) {
      errors.push_back(name + ": timestamp_inferred_missing=" +
                       std::to_string(stream.inferred_missing));
    }
  }

  for (const auto &key : {"errors", "disconnects", "control_errors"}) {
    const auto delta = counter_delta(first_diagnostics, diagnostics,
                                     "orbvi_4p_driver/usb", key);
    if (!delta) {
      errors.push_back(std::string("USB diagnostic delta missing ") + key);
    } else if (*delta != 0) {
      errors.push_back(std::string("USB ") + key + " delta=" +
                       std::to_string(*delta));
    }
  }
  const auto speed = integer_value(diagnostics, "orbvi_4p_driver/usb", "speed_mbps");
  if (!speed || *speed < 5000) {
    errors.push_back("USB speed_mbps is missing or below 5000");
  }

  const std::vector<std::string> zero_x5us_fields = {
      "parser_discarded_bytes",       "inactive_session_records",
      "parser_malformed_records",     "parser_checksum_errors",
      "parser_sequence_errors",       "parser_sequence_gaps",
      "image_group_id_gaps",          "image_group_id_reorders",
      "camera_frame_id_gaps",         "camera_frame_id_reorders",
      "image_groups_crc_dropped",     "image_groups_queue_dropped",
      "image_groups_stale_dropped",   "image_groups_mapping_dropped",
      "image_groups_transform_dropped", "imu_queue_dropped",
      "imu_stale_dropped",            "imu_mapping_dropped",
      "imu_decode_dropped",           "unsupported_messages"};
  for (const auto &key : zero_x5us_fields) {
    const auto delta = counter_delta(first_diagnostics, diagnostics,
                                     "orbvi_4p_driver/x5us", key);
    if (!delta) {
      errors.push_back("X5US diagnostic delta missing " + key);
    } else if (*delta != 0) {
      errors.push_back("X5US " + key + " delta=" + std::to_string(*delta));
    }
  }
  const auto image_received = counter_delta(
      first_diagnostics, diagnostics, "orbvi_4p_driver/x5us",
      "image_groups_received");
  const auto image_published = counter_delta(
      first_diagnostics, diagnostics, "orbvi_4p_driver/x5us",
      "image_groups_published");
  if (!image_received || !image_published ||
      *image_received < *image_published ||
      *image_received - *image_published > 1) {
    errors.push_back("image receive/publish counters are imbalanced");
  }
  const auto imu_received = counter_delta(
      first_diagnostics, diagnostics, "orbvi_4p_driver/x5us", "imu_received");
  const auto imu_published = counter_delta(
      first_diagnostics, diagnostics, "orbvi_4p_driver/x5us", "imu_published");
  if (!imu_received || !imu_published || *imu_received != *imu_published) {
    errors.push_back("IMU receive/publish counters are imbalanced");
  }
  return errors;
}

void write_optional_integer(std::ostream &output, std::int64_t value,
                            bool present) {
  if (present) {
    output << value;
  } else {
    output << "null";
  }
}

void write_summary(const std::filesystem::path &path, const Options &options,
                   double elapsed_seconds,
                   const TimestampRecorderNode &node) {
  const auto streams = node.stream_summaries();
  const auto diagnostics = node.latest_diagnostics();
  const auto first_diagnostics = node.first_diagnostics();
  const auto errors = evaluate(streams, first_diagnostics, diagnostics);
  const auto temporary = path.string() + ".tmp";
  std::ofstream output(temporary, std::ios::out | std::ios::trunc);
  if (!output) throw std::runtime_error("cannot open summary temporary file");
  output << std::setprecision(12);
  output << "{\n  \"result\": \"" << (errors.empty() ? "PASS" : "FAIL")
         << "\",\n"
         << "  \"meaning\": \"Transport loss is checked with X5US/USB "
            "diagnostics; timestamp_inferred_missing checks messages delivered "
            "to this C++ ROS subscriber.\",\n"
         << "  \"duration_requested_sec\": " << options.duration_seconds
         << ",\n  \"duration_elapsed_sec\": " << elapsed_seconds << ",\n"
         << "  \"diagnostic_messages\": " << node.diagnostic_messages()
         << ",\n  \"streams\": {\n";
  std::size_t stream_index = 0;
  for (const auto &entry : node.recorders()) {
    const auto summary = streams.at(entry.first);
    const auto &recorder = *entry.second;
    output << "    \"" << json_escape(entry.first) << "\": {\n"
           << "      \"topic\": \"" << json_escape(recorder.topic()) << "\",\n"
           << "      \"expected_hz\": " << recorder.expected_hz() << ",\n"
           << "      \"samples\": " << summary.samples << ",\n"
           << "      \"zero_stamps\": " << summary.zero_stamps << ",\n"
           << "      \"repeated_stamps\": " << summary.repeated_stamps << ",\n"
           << "      \"regressed_stamps\": " << summary.regressed_stamps << ",\n"
           << "      \"large_intervals_over_1_5_periods\": "
           << summary.large_intervals << ",\n"
           << "      \"timestamp_inferred_missing\": "
           << summary.inferred_missing << ",\n"
           << "      \"first_stamp_ns\": ";
    write_optional_integer(output, summary.first_stamp_ns, summary.samples != 0);
    output << ",\n      \"last_stamp_ns\": ";
    write_optional_integer(output, summary.last_stamp_ns, summary.samples != 0);
    output << ",\n      \"minimum_interval_ns\": ";
    write_optional_integer(output, summary.minimum_interval_ns,
                           summary.interval_samples != 0);
    output << ",\n      \"maximum_interval_ns\": ";
    write_optional_integer(output, summary.maximum_interval_ns,
                           summary.interval_samples != 0);
    output << ",\n      \"mean_interval_ns\": ";
    if (summary.interval_samples != 0) {
      output << static_cast<double>(summary.interval_sum_ns /
                                    summary.interval_samples);
    } else {
      output << "null";
    }
    output << ",\n      \"header_rate_hz\": ";
    if (summary.samples > 1 && summary.last_stamp_ns > summary.first_stamp_ns) {
      output << static_cast<double>(summary.samples - 1) * 1.0e9 /
                    static_cast<double>(summary.last_stamp_ns -
                                        summary.first_stamp_ns);
    } else {
      output << "null";
    }
    output << ",\n      \"receive_rate_hz\": ";
    if (summary.samples > 1 &&
        summary.last_receive_ns > summary.first_receive_ns) {
      output << static_cast<double>(summary.samples - 1) * 1.0e9 /
                    static_cast<double>(summary.last_receive_ns -
                                        summary.first_receive_ns);
    } else {
      output << "null";
    }
    output << "\n    }" << (++stream_index == streams.size() ? "\n" : ",\n");
  }
  output << "  },\n  \"diagnostic_delta\": {\n";
  std::size_t status_index = 0;
  for (const auto &status : diagnostics) {
    output << "    \"" << json_escape(status.first) << "\": {";
    const auto first_status = first_diagnostics.find(status.first);
    std::size_t delta_count = 0;
    for (const auto &entry : status.second) {
      if (first_status == first_diagnostics.end()) continue;
      const auto first_entry = first_status->second.find(entry.first);
      if (first_entry == first_status->second.end()) continue;
      try {
        std::size_t consumed_first = 0;
        std::size_t consumed_last = 0;
        const auto first = std::stoll(first_entry->second, &consumed_first, 0);
        const auto last = std::stoll(entry.second, &consumed_last, 0);
        if (consumed_first != first_entry->second.size() ||
            consumed_last != entry.second.size()) {
          continue;
        }
        output << (delta_count++ == 0 ? "\n" : ",\n") << "      \""
               << json_escape(entry.first) << "\": " << last - first;
      } catch (const std::exception &) {
      }
    }
    if (delta_count != 0) output << '\n';
    output << "    }" << (++status_index == diagnostics.size() ? "\n" : ",\n");
  }
  output << "  },\n  \"final_diagnostics\": {\n";
  status_index = 0;
  for (const auto &status : diagnostics) {
    output << "    \"" << json_escape(status.first) << "\": {\n";
    std::size_t value_index = 0;
    for (const auto &entry : status.second) {
      output << "      \"" << json_escape(entry.first) << "\": \""
             << json_escape(entry.second) << "\""
             << (++value_index == status.second.size() ? "\n" : ",\n");
    }
    output << "    }" << (++status_index == diagnostics.size() ? "\n" : ",\n");
  }
  output << "  },\n  \"errors\": [";
  for (std::size_t index = 0; index < errors.size(); ++index) {
    output << (index == 0 ? "\n" : ",\n") << "    \""
           << json_escape(errors[index]) << "\"";
  }
  if (!errors.empty()) output << '\n';
  output << "  ]\n}\n";
  output.close();
  if (!output) throw std::runtime_error("failed writing summary");
  std::filesystem::rename(temporary, path);
}

}  // namespace

int main(int argc, char **argv) {
  try {
    const auto options = parse_options(argc, argv);
    if (std::filesystem::exists(options.output_directory)) {
      throw std::runtime_error("output directory already exists");
    }
    if (!options.output_directory.parent_path().empty()) {
      std::filesystem::create_directories(options.output_directory.parent_path());
    }
    if (!std::filesystem::create_directory(options.output_directory)) {
      throw std::runtime_error("cannot create output directory");
    }

    rclcpp::init(argc, argv);
    auto node_options = rclcpp::NodeOptions{};
    node_options.use_intra_process_comms(options.intra_process);
    auto node = std::make_shared<TimestampRecorderNode>(
        options.output_directory, node_options);
    std::shared_ptr<rclcpp::Node> bridge;
    if (options.intra_process) {
      bridge = orbvi::usb::ros2::make_orbvi_usb_node(node_options);
    }
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 6);
    if (bridge) executor.add_node(bridge);
    executor.add_node(node);
    std::thread spin_thread([&executor] { executor.spin(); });

    const auto started = std::chrono::steady_clock::now();
    const auto deadline = started +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(options.duration_seconds));
    auto next_progress = started +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(options.progress_seconds));
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      const auto now = std::chrono::steady_clock::now();
      if (now >= next_progress) {
        const auto elapsed = std::chrono::duration<double>(now - started).count();
        std::cout << "elapsed_sec=" << std::fixed << std::setprecision(1)
                  << elapsed;
        for (const auto &entry : node->stream_summaries()) {
          std::cout << ' ' << entry.first << '=' << entry.second.samples;
        }
        std::cout << std::endl;
        next_progress = now +
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(options.progress_seconds));
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    const auto elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started)
            .count();
    executor.cancel();
    spin_thread.join();
    executor.remove_node(node);
    if (bridge) executor.remove_node(bridge);
    write_summary(options.output_directory / "summary.json", options, elapsed,
                  *node);
    const auto errors = evaluate(node->stream_summaries(),
                                 node->first_diagnostics(),
                                 node->latest_diagnostics());
    std::cout << "summary="
              << (options.output_directory / "summary.json").string()
              << " result=" << (errors.empty() ? "PASS" : "FAIL")
              << std::endl;
    node.reset();
    bridge.reset();
    rclcpp::shutdown();
    return errors.empty() ? 0 : 1;
  } catch (const std::exception &error) {
    std::cerr << "orbvi_ros_timestamp_recorder: " << error.what() << '\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 2;
  }
}
