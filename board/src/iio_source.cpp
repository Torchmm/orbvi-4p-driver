#include "orbvi_usb/board/iio_source.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <exception>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <poll.h>
#include <regex>
#include <set>
#include <stdexcept>
#include <string>
#include <system_error>
#include <unistd.h>
#include <utility>
#include <vector>

namespace orbvi::usb::board {

namespace fs = std::filesystem;

bool operator==(const IioFsyncTuple& left,
                const IioFsyncTuple& right) noexcept {
  return left.event == right.event &&
         left.delta_ticks == right.delta_ticks &&
         left.sequence == right.sequence &&
         left.generation == right.generation &&
         left.sensor_timestamp_ticks == right.sensor_timestamp_ticks &&
         left.timestamp_ns == right.timestamp_ns;
}

bool operator!=(const IioFsyncTuple& left,
                const IioFsyncTuple& right) noexcept {
  return !(left == right);
}

ImuSample to_transport_sample(const IioSample& sample) noexcept {
  ImuSample output;
  output.sample_sequence = sample.sample_sequence;
  output.accel_mps2 = sample.accel_mps2;
  output.gyro_radps = sample.gyro_radps;
  output.temperature_c = sample.temperature_c;
  output.accel_timestamp_ns = sample.accel_timestamp_ns;
  output.gyro_timestamp_ns = sample.gyro_timestamp_ns;
  output.fsync_valid = sample.fsync_valid;
  if (sample.fsync_valid) {
    output.fsync_timestamp_ns = sample.fsync.timestamp_ns;
    output.sensor_timestamp_ticks = sample.fsync.sensor_timestamp_ticks;
    output.fsync_sequence = sample.fsync.sequence;
    output.fsync_generation = sample.fsync.generation;
    output.fsync_delta_ticks = sample.fsync.delta_ticks;
    output.fsync_event = sample.fsync.event;
  }
  return output;
}

namespace {

constexpr std::size_t kMaximumQueuedRows = 8192;
constexpr const char* kAccelName = "icm42688-accel";
constexpr const char* kGyroName = "icm42688-gyro";
constexpr std::array<const char*, 6> kFsyncFields{{
    "in_count0_fsync_event",
    "in_count1_fsync_delta_ticks",
    "in_count2_fsync_sequence",
    "in_count3_fsync_generation",
    "in_count4_sensor_timestamp_ticks",
    "in_count5_fsync_timestamp_ns",
}};

std::uint64_t steady_now_ns() noexcept {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

std::string read_text(const fs::path& path) {
  std::ifstream input(path);
  if (!input) throw std::runtime_error("cannot read " + path.string());
  std::string value;
  std::getline(input, value);
  if (!input && !input.eof()) {
    throw std::runtime_error("cannot read " + path.string());
  }
  return value;
}

void write_text(const fs::path& path, const std::string& value) {
  std::ofstream output(path);
  if (!output) throw std::runtime_error("cannot write " + path.string());
  output << value;
  output.close();
  if (!output) throw std::runtime_error("cannot update " + path.string());
}

std::int64_t signed_bits(std::uint64_t value) noexcept {
  std::int64_t result = 0;
  static_assert(sizeof(result) == sizeof(value));
  std::memcpy(&result, &value, sizeof(result));
  return result;
}

struct ScanEntry {
  std::string name;
  std::string type;
  int index = -1;
};

struct Field {
  std::string name;
  std::size_t offset = 0;
  std::size_t width = 0;
  unsigned bits = 0;
  bool little_endian = true;
  bool signed_value = false;
};

struct Row {
  std::map<std::string, std::uint64_t> values;

  std::uint64_t unsigned_value(const std::string& name) const {
    const auto found = values.find(name);
    if (found == values.end()) {
      throw std::runtime_error("missing IIO field " + name);
    }
    return found->second;
  }

  std::int64_t signed_value(const std::string& name) const {
    return signed_bits(unsigned_value(name));
  }
};

struct Layout {
  std::size_t size = 0;
  std::vector<Field> fields;

  Row decode(const std::uint8_t* data) const {
    Row result;
    for (const auto& field : fields) {
      std::uint64_t value = 0;
      for (std::size_t byte = 0; byte < field.width; ++byte) {
        const std::size_t source =
            field.little_endian ? byte : field.width - 1U - byte;
        value |= static_cast<std::uint64_t>(data[field.offset + source])
                 << (byte * 8U);
      }
      if (field.bits < 64) {
        const std::uint64_t mask = (std::uint64_t{1} << field.bits) - 1U;
        value &= mask;
        if (field.signed_value &&
            (value & (std::uint64_t{1} << (field.bits - 1U))) != 0) {
          value |= ~mask;
        }
      }
      result.values.emplace(field.name, value);
    }
    return result;
  }
};

Layout make_layout(std::vector<ScanEntry> entries) {
  if (entries.empty()) throw std::runtime_error("empty IIO scan layout");
  std::sort(entries.begin(), entries.end(),
            [](const ScanEntry& left, const ScanEntry& right) {
              return left.index < right.index;
            });
  const std::regex type_pattern("(le|be):([su])([0-9]+)/([0-9]+)>>([0-9]+)");
  std::set<int> indices;
  std::set<std::string> names;
  std::size_t largest_alignment = 1;
  Layout result;
  for (const auto& entry : entries) {
    std::smatch match;
    if (entry.index < 0 || !indices.insert(entry.index).second ||
        !names.insert(entry.name).second ||
        !std::regex_match(entry.type, match, type_pattern)) {
      throw std::runtime_error("invalid IIO scan entry " + entry.name);
    }
    const unsigned bits = static_cast<unsigned>(std::stoul(match[3]));
    const unsigned storage = static_cast<unsigned>(std::stoul(match[4]));
    const unsigned shift = static_cast<unsigned>(std::stoul(match[5]));
    if ((storage != 8 && storage != 16 && storage != 32 && storage != 64) ||
        bits == 0 || bits > storage || shift != 0) {
      throw std::runtime_error("unsupported IIO type " + entry.type);
    }
    const std::size_t width = storage / 8U;
    result.size = (result.size + width - 1U) / width * width;
    result.fields.push_back({entry.name, result.size, width, bits,
                             match[1] == "le", match[2] == "s"});
    result.size += width;
    largest_alignment = std::max(largest_alignment, width);
  }
  result.size = (result.size + largest_alignment - 1U) /
                largest_alignment * largest_alignment;
  return result;
}

IioFsyncTuple fsync_tuple(const Row& row) {
  IioFsyncTuple tuple;
  tuple.event = static_cast<std::uint8_t>(
      row.unsigned_value(kFsyncFields[0]));
  tuple.delta_ticks = static_cast<std::uint16_t>(
      row.unsigned_value(kFsyncFields[1]));
  tuple.sequence = static_cast<std::uint32_t>(
      row.unsigned_value(kFsyncFields[2]));
  tuple.generation = static_cast<std::uint32_t>(
      row.unsigned_value(kFsyncFields[3]));
  tuple.sensor_timestamp_ticks = row.unsigned_value(kFsyncFields[4]);
  tuple.timestamp_ns = row.signed_value(kFsyncFields[5]);
  return tuple;
}

}  // namespace

struct IioSource::Impl {
  struct Device {
    fs::path path;
    fs::path character_device;
    std::string id;
    std::string name;
    Layout layout;
    double axis_scale = 0.0;
    double temperature_scale = 0.0;
    double temperature_offset = 0.0;
    int fd = -1;
    bool configured = false;
    bool buffer_enabled = false;
    bool has_all_fsync_fields = false;
    std::map<fs::path, std::string> saved;
    std::vector<std::uint8_t> pending;
    std::deque<Row> rows;
  };

  explicit Impl(IioSourceOptions requested) : options(std::move(requested)) {}

  IioSourceOptions options;
  std::array<Device, 2> devices{};
  std::atomic_bool stop_requested{false};
  IioSourceMetrics statistics{};
  std::uint64_t next_sequence = 0;
  bool used = false;
  bool discovered = false;

  Device& accel() {
    return devices[0].name == kAccelName ? devices[0] : devices[1];
  }

  Device& gyro() {
    return devices[0].name == kGyroName ? devices[0] : devices[1];
  }

  bool stopping(const volatile sig_atomic_t* signal_stop) const noexcept {
    return stop_requested.load(std::memory_order_relaxed) ||
           (signal_stop && *signal_stop != 0);
  }

  void validate_options() const {
    if (options.sysfs_root.empty() || options.device_root.empty() ||
        options.sample_rate_hz == 0 || options.buffer_length < 2 ||
        options.watermark == 0 || options.watermark > options.buffer_length ||
        options.poll_timeout_ms == 0 || options.stalled_timeout_ms == 0 ||
        options.maximum_pair_skew_ns == 0) {
      throw std::invalid_argument("invalid IIO source option");
    }
  }

  static bool has_scan_field(const Device& device, const std::string& name) {
    return fs::exists(device.path / "scan_elements" / (name + "_en")) &&
           fs::exists(device.path / "scan_elements" / (name + "_index")) &&
           fs::exists(device.path / "scan_elements" / (name + "_type"));
  }

  void discover() {
    std::vector<Device> found;
    for (const auto& entry : fs::directory_iterator(options.sysfs_root)) {
      const std::string id = entry.path().filename().string();
      if (id.rfind("iio:device", 0) != 0) continue;
      const std::string name = read_text(entry.path() / "name");
      if (name != kAccelName && name != kGyroName) continue;
      Device device;
      device.path = entry.path();
      device.id = id;
      device.name = name;
      device.character_device = fs::path(options.device_root) / id;
      if (read_text(device.path / "buffer/enable") != "0") {
        throw std::runtime_error(name + " IIO buffer is already enabled");
      }
      device.has_all_fsync_fields = std::all_of(
          kFsyncFields.begin(), kFsyncFields.end(),
          [&](const char* field) { return has_scan_field(device, field); });
      found.push_back(std::move(device));
    }
    if (found.size() != 2 || found[0].name == found[1].name) {
      throw std::runtime_error(
          "expected one icm42688-accel and one icm42688-gyro IIO device");
    }
    devices[0] = std::move(found[0]);
    devices[1] = std::move(found[1]);
    statistics.fsync_fields_available =
        devices[0].has_all_fsync_fields && devices[1].has_all_fsync_fields;
    discovered = true;
  }

  void save(Device& device, const fs::path& relative) {
    const fs::path path = device.path / relative;
    if (fs::exists(path)) device.saved.emplace(path, read_text(path));
  }

  void configure(Device& device) {
    save(device, "sampling_frequency");
    save(device, "buffer/length");
    save(device, "buffer/watermark");
    save(device, "buffer/enable");

    std::set<std::string> enabled_fields;
    if (device.name == kAccelName) {
      enabled_fields = {"in_accel_x", "in_accel_y", "in_accel_z",
                        "in_temp", "in_timestamp"};
      device.axis_scale = std::stod(read_text(device.path / "in_accel_scale"));
    } else {
      enabled_fields = {"in_anglvel_x", "in_anglvel_y", "in_anglvel_z",
                        "in_temp", "in_timestamp"};
      device.axis_scale =
          std::stod(read_text(device.path / "in_anglvel_scale"));
    }
    if (statistics.fsync_fields_available) {
      enabled_fields.insert(kFsyncFields.begin(), kFsyncFields.end());
    }
    device.temperature_scale =
        std::stod(read_text(device.path / "in_temp_scale"));
    device.temperature_offset =
        std::stod(read_text(device.path / "in_temp_offset"));
    if (!std::isfinite(device.axis_scale) || device.axis_scale <= 0.0 ||
        !std::isfinite(device.temperature_scale) ||
        device.temperature_scale <= 0.0 ||
        !std::isfinite(device.temperature_offset)) {
      throw std::runtime_error(device.name + " has invalid IIO scale/offset");
    }

    std::vector<ScanEntry> entries;
    const fs::path scan_root = device.path / "scan_elements";
    for (const auto& scan : fs::directory_iterator(scan_root)) {
      const std::string filename = scan.path().filename().string();
      if (filename.size() <= 3 ||
          filename.substr(filename.size() - 3) != "_en") {
        continue;
      }
      const std::string field = filename.substr(0, filename.size() - 3);
      device.saved.emplace(scan.path(), read_text(scan.path()));
      const bool enable = enabled_fields.count(field) != 0;
      write_text(scan.path(), enable ? "1" : "0");
      if (enable) {
        if (!has_scan_field(device, field)) {
          throw std::runtime_error(device.name + " missing IIO field " + field);
        }
        entries.push_back(
            {field, read_text(scan_root / (field + "_type")),
             std::stoi(read_text(scan_root / (field + "_index")))});
      }
    }
    for (const auto& field : enabled_fields) {
      if (std::none_of(entries.begin(), entries.end(),
                       [&](const ScanEntry& entry) {
                         return entry.name == field;
                       })) {
        throw std::runtime_error(device.name + " missing IIO field " + field);
      }
    }
    device.layout = make_layout(std::move(entries));
    device.pending.reserve(device.layout.size * options.buffer_length * 2U);

    write_text(device.path / "sampling_frequency",
               std::to_string(options.sample_rate_hz));
    write_text(device.path / "buffer/length",
               std::to_string(options.buffer_length));
    if (fs::exists(device.path / "buffer/watermark")) {
      write_text(device.path / "buffer/watermark",
                 std::to_string(options.watermark));
    }
    device.fd = ::open(device.character_device.c_str(),
                       O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (device.fd < 0) {
      throw std::runtime_error("cannot open " +
                               device.character_device.string() + ": " +
                               std::strerror(errno));
    }
    device.configured = true;
  }

  void enable(Device& device) {
    write_text(device.path / "buffer/enable", "1");
    device.buffer_enabled = true;
  }

  bool restore(Device& device) noexcept {
    if (!device.configured && !device.buffer_enabled && device.fd < 0 &&
        device.saved.empty()) {
      return true;
    }
    bool success = true;
    const auto safe_write = [&](const fs::path& path,
                                const std::string& value) {
      try {
        write_text(path, value);
      } catch (const std::exception& error) {
        std::fprintf(stderr, "IioSource restore: %s\n", error.what());
        success = false;
      }
    };

    if (device.buffer_enabled || device.configured) {
      safe_write(device.path / "buffer/enable", "0");
      device.buffer_enabled = false;
    }
    if (device.fd >= 0) {
      ::close(device.fd);
      device.fd = -1;
    }
    for (const auto& setting : device.saved) {
      if (setting.first == device.path / "buffer/enable") continue;
      safe_write(setting.first, setting.second);
    }
    const auto enable = device.saved.find(device.path / "buffer/enable");
    if (enable != device.saved.end()) safe_write(enable->first, enable->second);
    device.configured = false;
    device.pending.clear();
    device.rows.clear();
    device.saved.clear();
    return success;
  }

  bool cleanup() noexcept {
    bool success = true;
    for (auto& device : devices) {
      if (!restore(device)) success = false;
    }
    return success;
  }

  void read_ready(Device& device) {
    std::array<std::uint8_t, 65536> bytes{};
    for (;;) {
      const ssize_t count = ::read(device.fd, bytes.data(), bytes.size());
      if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
      if (count < 0 && errno == EINTR) continue;
      if (count < 0) {
        throw std::runtime_error("read " + device.character_device.string() +
                                 " failed: " + std::strerror(errno));
      }
      if (count == 0) break;
      device.pending.insert(device.pending.end(), bytes.begin(),
                            bytes.begin() + count);
      const std::size_t complete =
          device.pending.size() / device.layout.size * device.layout.size;
      for (std::size_t offset = 0; offset < complete;
           offset += device.layout.size) {
        device.rows.push_back(device.layout.decode(device.pending.data() + offset));
        if (device.rows.size() > kMaximumQueuedRows) {
          throw std::runtime_error(device.name + " IIO row queue overflow");
        }
        if (device.name == kAccelName) {
          ++statistics.accel_rows;
        } else {
          ++statistics.gyro_rows;
        }
      }
      device.pending.erase(device.pending.begin(),
                           device.pending.begin() +
                               static_cast<std::ptrdiff_t>(complete));
      if (static_cast<std::size_t>(count) < bytes.size()) break;
    }
  }

  static float checked_float(double value, const char* field) {
    if (!std::isfinite(value) ||
        value < -static_cast<double>(std::numeric_limits<float>::max()) ||
        value > static_cast<double>(std::numeric_limits<float>::max())) {
      throw std::runtime_error(std::string("invalid IIO ") + field);
    }
    return static_cast<float>(value);
  }

  bool emit_pairs(const IioSampleCallback& callback,
                  bool& callback_requested_stop) {
    auto& accel_device = accel();
    auto& gyro_device = gyro();
    bool emitted_any = false;
    while (!accel_device.rows.empty() && !gyro_device.rows.empty()) {
      const Row& accel_row = accel_device.rows.front();
      const Row& gyro_row = gyro_device.rows.front();
      const std::int64_t accel_timestamp =
          accel_row.signed_value("in_timestamp");
      const std::int64_t gyro_timestamp =
          gyro_row.signed_value("in_timestamp");
      const std::uint64_t sequence = next_sequence++;
      ++statistics.pairing_attempts;
      if (accel_timestamp <= 0 || gyro_timestamp <= 0) {
        ++statistics.timestamp_pair_rejections;
        accel_device.rows.pop_front();
        gyro_device.rows.pop_front();
        continue;
      }
      const std::uint64_t difference =
          accel_timestamp >= gyro_timestamp
              ? static_cast<std::uint64_t>(accel_timestamp - gyro_timestamp)
              : static_cast<std::uint64_t>(gyro_timestamp - accel_timestamp);
      if (difference > options.maximum_pair_skew_ns) {
        ++statistics.timestamp_pair_rejections;
        if (accel_timestamp < gyro_timestamp) {
          accel_device.rows.pop_front();
        } else {
          gyro_device.rows.pop_front();
        }
        continue;
      }

      IioFsyncTuple accel_fsync;
      IioFsyncTuple gyro_fsync;
      if (statistics.fsync_fields_available) {
        accel_fsync = fsync_tuple(accel_row);
        gyro_fsync = fsync_tuple(gyro_row);
        if (options.require_matching_fsync_tuple &&
            accel_fsync != gyro_fsync) {
          ++statistics.fsync_pair_rejections;
          accel_device.rows.pop_front();
          gyro_device.rows.pop_front();
          continue;
        }
      }

      IioSample sample;
      sample.sample_sequence = sequence;
      sample.timestamp_ns = std::min(accel_timestamp, gyro_timestamp);
      sample.accel_timestamp_ns = accel_timestamp;
      sample.gyro_timestamp_ns = gyro_timestamp;
      for (unsigned axis = 0; axis < 3; ++axis) {
        const std::string suffix(1, "xyz"[axis]);
        sample.accel_mps2[axis] = checked_float(
            static_cast<double>(
                accel_row.signed_value("in_accel_" + suffix)) *
                accel_device.axis_scale,
            "acceleration");
        sample.gyro_radps[axis] = checked_float(
            static_cast<double>(
                gyro_row.signed_value("in_anglvel_" + suffix)) *
                gyro_device.axis_scale,
            "angular velocity");
      }
      const double accel_temperature =
          (static_cast<double>(accel_row.signed_value("in_temp")) +
           accel_device.temperature_offset) *
          accel_device.temperature_scale / 1000.0;
      const double gyro_temperature =
          (static_cast<double>(gyro_row.signed_value("in_temp")) +
           gyro_device.temperature_offset) *
          gyro_device.temperature_scale / 1000.0;
      sample.temperature_c = checked_float(
          (accel_temperature + gyro_temperature) / 2.0, "temperature");
      sample.pair_validated = true;
      if (statistics.fsync_fields_available && accel_fsync == gyro_fsync &&
          accel_fsync.event != 0 && accel_fsync.timestamp_ns > 0) {
        sample.fsync_valid = true;
        sample.fsync = accel_fsync;
        ++statistics.fsync_events;
      }

      accel_device.rows.pop_front();
      gyro_device.rows.pop_front();
      callback_requested_stop = !callback(std::move(sample));
      ++statistics.emitted_samples;
      emitted_any = true;
      if (callback_requested_stop ||
          (options.maximum_samples != 0 &&
           statistics.emitted_samples >= options.maximum_samples)) {
        break;
      }
    }
    return emitted_any;
  }
};

IioSource::IioSource(IioSourceOptions options)
    : impl_(std::make_unique<Impl>(std::move(options))) {}

IioSource::~IioSource() {
  if (impl_) impl_->cleanup();
}

void IioSource::request_stop() noexcept {
  impl_->stop_requested.store(true, std::memory_order_relaxed);
}

IioSourceMetrics IioSource::metrics() const noexcept {
  return impl_->statistics;
}

int IioSource::run(const IioSampleCallback& callback,
                   const volatile sig_atomic_t* signal_stop,
                   const IioReadyCallback& ready_callback) {
  if (impl_->used || !callback) return 1;
  impl_->used = true;
  int result = 0;
  bool callback_requested_stop = false;
  try {
    impl_->validate_options();
    if (!impl_->stopping(signal_stop)) {
      impl_->discover();
      for (auto& device : impl_->devices) impl_->configure(device);
      for (auto& device : impl_->devices) impl_->enable(device);
    }

    std::uint64_t last_sample_ns = steady_now_ns();
    bool startup_notified = false;
    while (!impl_->stopping(signal_stop) && !callback_requested_stop &&
           (impl_->options.maximum_samples == 0 ||
            impl_->statistics.emitted_samples <
                impl_->options.maximum_samples)) {
      if (!startup_notified) {
        if (ready_callback) ready_callback();
        startup_notified = true;
        if (impl_->stopping(signal_stop)) break;
      }
      std::array<pollfd, 2> descriptors{{
          {impl_->devices[0].fd, POLLIN, 0},
          {impl_->devices[1].fd, POLLIN, 0},
      }};
      const int ready = ::poll(descriptors.data(), descriptors.size(),
                               static_cast<int>(impl_->options.poll_timeout_ms));
      if (ready < 0 && errno == EINTR) continue;
      if (ready < 0) {
        throw std::runtime_error(std::string("IIO poll failed: ") +
                                 std::strerror(errno));
      }
      for (std::size_t index = 0; index < descriptors.size(); ++index) {
        if ((descriptors[index].revents &
             (POLLERR | POLLHUP | POLLNVAL)) != 0) {
          throw std::runtime_error(impl_->devices[index].name +
                                   " IIO poll error");
        }
        if ((descriptors[index].revents & POLLIN) != 0) {
          impl_->read_ready(impl_->devices[index]);
        }
      }
      if (impl_->emit_pairs(callback, callback_requested_stop)) {
        last_sample_ns = steady_now_ns();
      } else if (steady_now_ns() - last_sample_ns >=
                 static_cast<std::uint64_t>(
                     impl_->options.stalled_timeout_ms) *
                     1000000ULL) {
        throw std::runtime_error("no validated IMU sample before timeout");
      }
    }
  } catch (const std::exception& error) {
    std::fprintf(stderr, "IioSource: %s\n", error.what());
    result = 1;
  } catch (...) {
    std::fprintf(stderr, "IioSource: unknown failure\n");
    result = 1;
  }

  if (!impl_->cleanup()) result = 1;
  if (result == 0 && signal_stop && *signal_stop != 0 &&
      !callback_requested_stop) {
    result = 130;
  }
  return result;
}

}  // namespace orbvi::usb::board
