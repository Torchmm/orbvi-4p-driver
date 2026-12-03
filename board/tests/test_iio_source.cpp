#include "orbvi_usb/board/iio_source.hpp"

#include <array>
#include <cassert>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <vector>

namespace fs = std::filesystem;
namespace board = orbvi::usb::board;

namespace {

struct FieldSpec {
  const char* name;
  int index;
  const char* type;
};

constexpr std::array<FieldSpec, 11> kAccelFields{{
    {"in_accel_x", 0, "be:s16/16>>0"},
    {"in_accel_y", 1, "be:s16/16>>0"},
    {"in_accel_z", 2, "be:s16/16>>0"},
    {"in_temp", 3, "le:s16/16>>0"},
    {"in_count0_fsync_event", 4, "le:u8/8>>0"},
    {"in_count1_fsync_delta_ticks", 5, "le:u16/16>>0"},
    {"in_count2_fsync_sequence", 6, "le:u32/32>>0"},
    {"in_count3_fsync_generation", 7, "le:u32/32>>0"},
    {"in_count4_sensor_timestamp_ticks", 8, "le:u64/64>>0"},
    {"in_count5_fsync_timestamp_ns", 9, "le:s64/64>>0"},
    {"in_timestamp", 10, "le:s64/64>>0"},
}};

constexpr std::array<FieldSpec, 11> kGyroFields{{
    {"in_anglvel_x", 0, "be:s16/16>>0"},
    {"in_anglvel_y", 1, "be:s16/16>>0"},
    {"in_anglvel_z", 2, "be:s16/16>>0"},
    {"in_temp", 3, "le:s16/16>>0"},
    {"in_count0_fsync_event", 4, "le:u8/8>>0"},
    {"in_count1_fsync_delta_ticks", 5, "le:u16/16>>0"},
    {"in_count2_fsync_sequence", 6, "le:u32/32>>0"},
    {"in_count3_fsync_generation", 7, "le:u32/32>>0"},
    {"in_count4_sensor_timestamp_ticks", 8, "le:u64/64>>0"},
    {"in_count5_fsync_timestamp_ns", 9, "le:s64/64>>0"},
    {"in_timestamp", 10, "le:s64/64>>0"},
}};

void write_file(const fs::path& path, const std::string& value) {
  fs::create_directories(path.parent_path());
  std::ofstream output(path);
  if (!output) throw std::runtime_error("cannot create " + path.string());
  output << value;
}

std::string read_file(const fs::path& path) {
  std::ifstream input(path);
  std::string value;
  std::getline(input, value);
  return value;
}

template <std::size_t N>
void make_device(const fs::path& root, const std::string& id,
                 const std::string& name,
                 const std::array<FieldSpec, N>& fields) {
  const fs::path device = root / id;
  write_file(device / "name", name);
  write_file(device / "sampling_frequency", "777");
  write_file(device / "buffer/length", "17");
  write_file(device / "buffer/watermark", "3");
  write_file(device / "buffer/enable", "0");
  write_file(device / "in_temp_scale", "7.548309");
  write_file(device / "in_temp_offset", "3312");
  if (name == "icm42688-accel") {
    write_file(device / "in_accel_scale", "0.5");
  } else {
    write_file(device / "in_anglvel_scale", "0.25");
  }
  for (const auto& field : fields) {
    const fs::path base = device / "scan_elements" / field.name;
    // Preserve a mixed initial scan mask so restoration is verified as an
    // exact value restore, not merely a blanket disable.
    write_file(base.string() + "_en", field.index % 2 == 0 ? "0" : "1");
    write_file(base.string() + "_index", std::to_string(field.index));
    write_file(base.string() + "_type", field.type);
  }
}

template <std::size_t N>
void assert_scan_restored(const fs::path& device,
                          const std::array<FieldSpec, N>& fields) {
  for (const auto& field : fields) {
    const std::string expected = field.index % 2 == 0 ? "0" : "1";
    assert(read_file(device / "scan_elements" /
                     (std::string(field.name) + "_en")) == expected);
  }
}

template <std::size_t N>
void assert_scan_state(const fs::path& device,
                       const std::array<FieldSpec, N>& fields,
                       const std::string& expected) {
  for (const auto& field : fields) {
    assert(read_file(device / "scan_elements" /
                     (std::string(field.name) + "_en")) == expected);
  }
}

void store_be16(std::uint8_t* target, std::int16_t value) {
  const auto bits = static_cast<std::uint16_t>(value);
  target[0] = static_cast<std::uint8_t>(bits >> 8U);
  target[1] = static_cast<std::uint8_t>(bits);
}

void store_le16(std::uint8_t* target, std::uint16_t value) {
  target[0] = static_cast<std::uint8_t>(value);
  target[1] = static_cast<std::uint8_t>(value >> 8U);
}

void store_le32(std::uint8_t* target, std::uint32_t value) {
  for (unsigned byte = 0; byte < 4; ++byte) {
    target[byte] = static_cast<std::uint8_t>(value >> (byte * 8U));
  }
}

void store_le64(std::uint8_t* target, std::uint64_t value) {
  for (unsigned byte = 0; byte < 8; ++byte) {
    target[byte] = static_cast<std::uint8_t>(value >> (byte * 8U));
  }
}

std::array<std::uint8_t, 48> row(std::int16_t x, std::int16_t y,
                                 std::int16_t z, std::uint8_t event,
                                 std::uint32_t sequence,
                                 std::int64_t timestamp,
                                 std::int64_t fsync_timestamp) {
  std::array<std::uint8_t, 48> bytes{};
  store_be16(bytes.data() + 0, x);
  store_be16(bytes.data() + 2, y);
  store_be16(bytes.data() + 4, z);
  store_le16(bytes.data() + 6, 0);  // 25 C with offset/scale fixture.
  bytes[8] = event;
  store_le16(bytes.data() + 10, 7);
  store_le32(bytes.data() + 12, sequence);
  store_le32(bytes.data() + 16, 9);
  store_le64(bytes.data() + 24, 1234 + sequence);
  store_le64(bytes.data() + 32,
             event ? static_cast<std::uint64_t>(fsync_timestamp) : 0);
  store_le64(bytes.data() + 40, static_cast<std::uint64_t>(timestamp));
  return bytes;
}

template <std::size_t N>
void write_rows(const fs::path& path,
                const std::vector<std::array<std::uint8_t, N>>& rows) {
  std::ofstream output(path, std::ios::binary | std::ios::trunc);
  if (!output) throw std::runtime_error("cannot create " + path.string());
  for (const auto& bytes : rows) {
    output.write(reinterpret_cast<const char*>(bytes.data()), bytes.size());
  }
  if (!output) throw std::runtime_error("cannot write " + path.string());
}

}  // namespace

int main() {
  std::array<char, 64> pattern{};
  std::strcpy(pattern.data(), "/tmp/orbvi-iio-test-XXXXXX");
  char* made = ::mkdtemp(pattern.data());
  assert(made != nullptr);
  const fs::path root(made);
  const fs::path sys = root / "sys";
  const fs::path dev = root / "dev";
  fs::create_directories(dev);
  // Match the audited board's current numbering but rely only on the IIO name:
  // gyro is device0 and accel is device1. Discovery must not hard-code IDs.
  make_device(sys, "iio:device0", "icm42688-gyro", kGyroFields);
  make_device(sys, "iio:device1", "icm42688-accel", kAccelFields);
  const auto first_accel = row(2, -4, 6, 1, 11, 1000000, 900000);
  const auto first_gyro = row(8, -10, 12, 1, 11, 1000200, 900000);
  // This candidate has matching sample times but a deliberately different
  // gyro FSYNC tuple. It must consume sample_sequence 1 and be rejected.
  const auto bad_accel = row(3, 4, 5, 1, 12, 2000000, 1900000);
  const auto bad_gyro = row(6, 7, 8, 1, 99, 2000100, 1900000);
  const auto third_accel = row(10, 12, 14, 0, 13, 3000000, 0);
  const auto third_gyro = row(16, 18, 20, 0, 13, 3000100, 0);
  write_rows(dev / "iio:device0",
             std::vector{first_gyro, bad_gyro, third_gyro});
  write_rows(dev / "iio:device1",
             std::vector{first_accel, bad_accel, third_accel});

  board::IioSourceOptions options;
  options.sysfs_root = sys.string();
  options.device_root = dev.string();
  options.maximum_samples = 2;
  options.poll_timeout_ms = 50;
  options.stalled_timeout_ms = 2000;
  board::IioSource source(options);
  std::vector<board::IioSample> samples;
  unsigned ready_callbacks = 0;
  const int result = source.run(
      [&](board::IioSample&& sample) {
        samples.push_back(std::move(sample));
        return true;
      },
      nullptr, [&] {
        ++ready_callbacks;
        // Readiness is issued from the first sampling-loop iteration while
        // both buffers and the complete dynamic scan masks are active.
        for (const char* id : {"iio:device0", "iio:device1"}) {
          const fs::path device = sys / id;
          assert(read_file(device / "sampling_frequency") == "1000");
          assert(read_file(device / "buffer/length") == "256");
          assert(read_file(device / "buffer/watermark") == "1");
          assert(read_file(device / "buffer/enable") == "1");
        }
        assert_scan_state(sys / "iio:device0", kGyroFields, "1");
        assert_scan_state(sys / "iio:device1", kAccelFields, "1");
      });

  assert(result == 0);
  assert(ready_callbacks == 1);
  assert(samples.size() == 2);
  assert(samples[0].sample_sequence == 0);
  assert(samples[1].sample_sequence == 2);
  assert(samples[0].pair_validated);
  assert(samples[0].accel_timestamp_ns == 1000000);
  assert(samples[0].gyro_timestamp_ns == 1000200);
  assert(samples[0].timestamp_ns == 1000000);
  assert(samples[0].fsync_valid);
  assert(samples[0].fsync.event == 1);
  assert(samples[0].fsync.delta_ticks == 7);
  assert(samples[0].fsync.sequence == 11);
  assert(samples[0].fsync.generation == 9);
  assert(samples[0].fsync.sensor_timestamp_ticks == 1245);
  assert(samples[0].fsync.timestamp_ns == 900000);
  assert(samples[0].accel_mps2[0] == 1.0F);
  assert(samples[0].accel_mps2[1] == -2.0F);
  assert(samples[0].accel_mps2[2] == 3.0F);
  assert(samples[0].gyro_radps[0] == 2.0F);
  assert(samples[0].gyro_radps[1] == -2.5F);
  assert(samples[0].gyro_radps[2] == 3.0F);
  assert(samples[0].temperature_c > 24.99F &&
         samples[0].temperature_c < 25.01F);
  assert(!samples[1].fsync_valid);
  const board::ImuSample transport = board::to_transport_sample(samples[0]);
  assert(transport.sample_sequence == samples[0].sample_sequence);
  assert(transport.accel_mps2 == samples[0].accel_mps2);
  assert(transport.gyro_radps == samples[0].gyro_radps);
  assert(transport.temperature_c == samples[0].temperature_c);
  assert(transport.accel_timestamp_ns == samples[0].accel_timestamp_ns);
  assert(transport.gyro_timestamp_ns == samples[0].gyro_timestamp_ns);
  assert(transport.fsync_valid);
  assert(transport.fsync_event == 1);
  assert(transport.fsync_delta_ticks == 7);
  assert(transport.fsync_sequence == 11);
  assert(transport.fsync_generation == 9);
  assert(transport.sensor_timestamp_ticks == 1245);
  assert(transport.fsync_timestamp_ns == 900000);
  const auto metrics = source.metrics();
  assert(metrics.emitted_samples == 2);
  assert(metrics.fsync_events == 1);
  assert(metrics.timestamp_pair_rejections == 0);
  assert(metrics.fsync_pair_rejections == 1);

  assert(read_file(sys / "iio:device0/buffer/enable") == "0");
  assert(read_file(sys / "iio:device1/buffer/enable") == "0");
  assert(read_file(sys / "iio:device0/sampling_frequency") == "777");
  assert(read_file(sys / "iio:device1/sampling_frequency") == "777");
  assert(read_file(sys / "iio:device0/buffer/length") == "17");
  assert(read_file(sys / "iio:device1/buffer/length") == "17");
  assert(read_file(sys / "iio:device0/buffer/watermark") == "3");
  assert(read_file(sys / "iio:device1/buffer/watermark") == "3");
  assert_scan_restored(sys / "iio:device0", kGyroFields);
  assert_scan_restored(sys / "iio:device1", kAccelFields);

  // A stop that predates run() must neither touch sysfs nor claim readiness.
  {
    board::IioSource stopped(options);
    stopped.request_stop();
    unsigned stopped_ready = 0;
    unsigned stopped_samples = 0;
    const int stopped_result = stopped.run(
        [&](board::IioSample&&) {
          ++stopped_samples;
          return true;
        },
        nullptr, [&] { ++stopped_ready; });
    assert(stopped_result == 0);
    assert(stopped_ready == 0);
    assert(stopped_samples == 0);
    assert(read_file(sys / "iio:device0/buffer/enable") == "0");
    assert(read_file(sys / "iio:device1/buffer/enable") == "0");
  }

  // Fail after sysfs was partially configured but before both character
  // devices were open. Readiness is suppressed and cleanup restores all saved
  // values from both devices.
  {
    const fs::path missing = dev / "iio:device1";
    const fs::path saved = dev / "iio:device1.saved";
    fs::rename(missing, saved);
    board::IioSource failed(options);
    unsigned failed_ready = 0;
    const int failed_result = failed.run(
        [](board::IioSample&&) { return true; }, nullptr,
        [&] { ++failed_ready; });
    fs::rename(saved, missing);
    assert(failed_result == 1);
    assert(failed_ready == 0);
    assert(read_file(sys / "iio:device0/buffer/enable") == "0");
    assert(read_file(sys / "iio:device1/buffer/enable") == "0");
    assert(read_file(sys / "iio:device0/sampling_frequency") == "777");
    assert(read_file(sys / "iio:device1/sampling_frequency") == "777");
    assert_scan_restored(sys / "iio:device0", kGyroFields);
    assert_scan_restored(sys / "iio:device1", kAccelFields);
  }

  // A readiness consumer is untrusted user code just like the sample
  // callback. Its exception is contained, reported as run failure, and cannot
  // bypass buffer disable / sysfs restoration.
  {
    board::IioSource throwing(options);
    unsigned throwing_ready = 0;
    unsigned throwing_samples = 0;
    const int throwing_result = throwing.run(
        [&](board::IioSample&&) {
          ++throwing_samples;
          return true;
        },
        nullptr, [&] {
          ++throwing_ready;
          assert(read_file(sys / "iio:device0/buffer/enable") == "1");
          assert(read_file(sys / "iio:device1/buffer/enable") == "1");
          throw std::runtime_error("injected ready callback failure");
        });
    assert(throwing_result == 1);
    assert(throwing_ready == 1);
    assert(throwing_samples == 0);
    assert(read_file(sys / "iio:device0/buffer/enable") == "0");
    assert(read_file(sys / "iio:device1/buffer/enable") == "0");
    assert(read_file(sys / "iio:device0/sampling_frequency") == "777");
    assert(read_file(sys / "iio:device1/sampling_frequency") == "777");
    assert_scan_restored(sys / "iio:device0", kGyroFields);
    assert_scan_restored(sys / "iio:device1", kAccelFields);
  }

  fs::remove_all(root);
  std::cout << "PASS: IIO readiness, rollback, timestamps/FSYNC and restoration\n";
  return 0;
}
