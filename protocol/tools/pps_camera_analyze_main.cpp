#include "orbvi_timesync/board_clock_sync.hpp"

#include <algorithm>
#include <charconv>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

std::vector<std::string> fields(const std::string& line) {
  std::vector<std::string> result;
  std::size_t begin = 0;
  for (;;) {
    const auto comma = line.find(',', begin);
    result.push_back(line.substr(begin, comma - begin));
    if (comma == std::string::npos) return result;
    begin = comma + 1;
  }
}

template <typename T>
T number(const std::string& text, const char* name) {
  T value{};
  const auto parsed =
      std::from_chars(text.data(), text.data() + text.size(), value);
  if (text.empty() || parsed.ec != std::errc{} ||
      parsed.ptr != text.data() + text.size()) {
    throw std::runtime_error(std::string("invalid ") + name + ": " + text);
  }
  return value;
}

struct ClockRow {
  orbvi::timesync::BoardClockObservation value;
};

struct PpsRow {
  std::uint64_t sequence = 0;
  std::int64_t realtime_ns = 0;
};

struct CameraRow {
  std::string original;
  std::uint64_t group = 0;
  unsigned slot = 0;
  unsigned camera_id = 0;
  std::int64_t raw_ns = 0;
};

template <typename Callback>
void read_rows(const std::string& path, Callback callback) {
  std::ifstream input(path);
  if (!input) throw std::runtime_error("cannot open " + path);
  std::string line;
  if (!std::getline(input, line)) throw std::runtime_error("empty " + path);
  std::size_t line_number = 1;
  while (std::getline(input, line)) {
    ++line_number;
    if (line.empty()) continue;
    try {
      callback(line, fields(line));
    } catch (const std::exception& error) {
      throw std::runtime_error(path + ":" + std::to_string(line_number) +
                               ": " + error.what());
    }
  }
}

}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc != 5) {
      std::cerr << "usage: orbvi_pps_camera_analyze CLOCK.csv PPS.csv "
                   "CAMERA.csv OUTPUT.csv\n";
      return 2;
    }
    std::vector<ClockRow> clocks;
    read_rows(argv[1], [&](const std::string&, const auto& row) {
      if (row.size() != 9) throw std::runtime_error("clock column count");
      ClockRow item;
      item.value.sequence = number<std::uint64_t>(row[0], "clock sequence");
      item.value.monotonic_raw_ns = number<std::int64_t>(row[1], "raw");
      item.value.monotonic_at_raw_ns = number<std::int64_t>(row[2], "mono");
      item.value.monotonic_at_realtime_ns =
          number<std::int64_t>(row[3], "mono realtime");
      item.value.realtime_ns = number<std::int64_t>(row[4], "realtime");
      item.value.raw_monotonic_uncertainty_ns =
          number<std::int64_t>(row[5], "raw uncertainty");
      item.value.monotonic_realtime_uncertainty_ns =
          number<std::int64_t>(row[6], "realtime uncertainty");
      item.value.receive_monotonic_ns =
          number<std::int64_t>(row[7], "receive monotonic");
      item.value.session_id = 1;
      if (number<unsigned>(row[8], "accepted") != 0) clocks.push_back(item);
    });
    std::vector<PpsRow> pps;
    read_rows(argv[2], [&](const std::string&, const auto& row) {
      if (row.size() != 5) throw std::runtime_error("PPS column count");
      pps.push_back({number<std::uint64_t>(row[0], "PPS sequence"),
                     number<std::int64_t>(row[1], "PPS realtime")});
    });
    std::vector<CameraRow> cameras;
    read_rows(argv[3], [&](const std::string& line, const auto& row) {
      if (row.size() != 17) throw std::runtime_error("camera column count");
      cameras.push_back({line, number<std::uint64_t>(row[1], "group"),
                         number<unsigned>(row[7], "slot"),
                         number<unsigned>(row[8], "camera id"),
                         number<std::int64_t>(row[11], "sensor timestamp")});
    });
    if (clocks.empty() || pps.empty() || cameras.empty()) {
      throw std::runtime_error("one or more input traces contain no data");
    }
    std::sort(clocks.begin(), clocks.end(), [](const auto& a, const auto& b) {
      return a.value.monotonic_raw_ns < b.value.monotonic_raw_ns;
    });
    std::sort(pps.begin(), pps.end(), [](const auto& a, const auto& b) {
      return a.realtime_ns < b.realtime_ns;
    });

    orbvi::timesync::BoardClockSyncConfig config;
    config.raw_to_monotonic.window_size = 512;
    config.raw_to_monotonic.minimum_lock_samples = 32;
    config.raw_to_monotonic.lock_p95_residual_ns = 50000;
    config.raw_to_monotonic.outlier_residual_ns = 1000000;
    config.monotonic_to_realtime = config.raw_to_monotonic;
    config.maximum_cross_read_uncertainty_ns = 100000;
    config.realtime_source_is_absolute = false;
    orbvi::timesync::BoardClockSync sync(config);
    sync.reset(1, clocks.front().value.receive_monotonic_ns);

    std::ofstream output(argv[4], std::ios::trunc);
    if (!output) throw std::runtime_error("cannot create output");
    output << "group_sequence,camera_slot,camera_id,sensor_raw_ns,"
              "mapped_realtime_ns,pps_sequence,pps_realtime_ns,"
              "frame_minus_pps_ns,mapping_state,raw_mono_scale,"
              "mono_realtime_scale,raw_mono_residual_p99_ns,"
              "mono_realtime_residual_p99_ns\n";
    std::size_t clock_index = 0;
    std::uint64_t mapped_rows = 0;
    std::uint64_t unmapped_rows = 0;
    for (const auto& camera : cameras) {
      std::string error;
      while (clock_index < clocks.size() &&
             clocks[clock_index].value.monotonic_raw_ns <= camera.raw_ns) {
        if (!sync.observe(clocks[clock_index].value, error)) {
          throw std::runtime_error("BoardClockSync rejected replay: " + error);
        }
        ++clock_index;
      }
      const auto mapped = sync.camera_raw_to_realtime(camera.raw_ns);
      if (!mapped) {
        ++unmapped_rows;
        continue;
      }
      const auto next = std::upper_bound(
          pps.begin(), pps.end(), *mapped,
          [](std::int64_t value, const PpsRow& item) {
            return value < item.realtime_ns;
          });
      if (next == pps.begin()) {
        ++unmapped_rows;
        continue;
      }
      const auto& pulse = *std::prev(next);
      const auto status = sync.snapshot();
      output << camera.group << ',' << camera.slot << ',' << camera.camera_id
             << ',' << camera.raw_ns << ',' << *mapped << ','
             << pulse.sequence << ',' << pulse.realtime_ns << ','
             << (*mapped - pulse.realtime_ns) << ','
             << orbvi::timesync::to_string(status.state) << ','
             << status.raw_to_monotonic.scale << ','
             << status.monotonic_to_realtime.scale << ','
             << status.raw_to_monotonic.residuals.p99_absolute_ns << ','
             << status.monotonic_to_realtime.residuals.p99_absolute_ns << '\n';
      ++mapped_rows;
    }
    output.flush();
    if (!output) throw std::runtime_error("output write failed");
    std::cout << "clock_rows=" << clocks.size() << '\n'
              << "pps_rows=" << pps.size() << '\n'
              << "camera_rows=" << cameras.size() << '\n'
              << "mapped_rows=" << mapped_rows << '\n'
              << "unmapped_rows=" << unmapped_rows << '\n'
              << "output=" << argv[4] << '\n';
    return unmapped_rows == 0 ? 0 : 1;
  } catch (const std::exception& error) {
    std::cerr << "orbvi_pps_camera_analyze: " << error.what() << '\n';
    return 2;
  }
}
