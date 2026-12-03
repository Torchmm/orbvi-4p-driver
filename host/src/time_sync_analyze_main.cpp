#include "orbvi_timesync/clock_sync.hpp"

#include <array>
#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace {

using orbvi::timesync::AffineClockSync;
using orbvi::timesync::ClockDomain;
using orbvi::timesync::ClockModel;
using orbvi::timesync::EstimatorConfig;
using orbvi::timesync::PpsEdge;
using orbvi::timesync::PpsUtcPairer;
using orbvi::timesync::SyncState;
using orbvi::timesync::UsbClockMapper;
using orbvi::timesync::UsbExchange;
using orbvi::timesync::UtcMessage;


enum class Mode { affine, pps, usb };

struct Options {
  Mode mode = Mode::affine;
  std::string input;
  ClockDomain source = ClockDomain::board_monotonic;
  ClockDomain target = ClockDomain::host_monotonic;
  std::optional<std::int64_t> tick_now_ns;
  std::optional<std::int64_t> map_time_ns;
  std::int64_t maximum_round_trip_ns = 50000000;
  EstimatorConfig estimator;
};

void usage(std::ostream& output) {
  output
      << "Usage: orbvi_time_sync_analyze --mode affine|pps|usb --input FILE [options]\n"
         "\n"
         "This is an offline ClockSync audit tool. It never opens USB, PPS,\n"
         "UART, ROS, or board devices and never changes a system clock.\n"
         "\n"
         "Affine CSV (one observation per row):\n"
         "  sensor_ns,target_ns,receive_monotonic_ns,uncertainty_ns,sequence,session_id,absolute\n"
         "PPS CSV:\n"
         "  P,sequence,local_time_ns,receive_monotonic_ns\n"
         "  U,utc_seconds,receive_monotonic_ns,valid,trusted\n"
         "USB CSV (one exchange per row):\n"
         "  host_send_ns,board_receive_ns,board_send_ns,host_receive_ns,receive_monotonic_ns,sequence,session_id\n"
         "\n"
         "Blank lines, a first header row, and lines beginning with # are ignored.\n"
         "Options:\n"
         "  --source DOMAIN              affine source clock domain\n"
         "  --target DOMAIN              affine target clock domain\n"
         "  --window N                   affine observation window\n"
         "  --min-lock-samples N         observations required for LOCKED\n"
         "  --lock-p95-ns NS             maximum P95 residual for LOCKED\n"
         "  --outlier-ns NS              locked-model outlier threshold\n"
         "  --max-drift-ppm PPM          maximum absolute fitted drift\n"
         "  --max-rtt-ns NS              USB exchange RTT gate\n"
         "  --tick-now-ns NS             advance holdover/expiry state\n"
         "  --map NS                     map one source timestamp\n"
         "  --help                       show this help\n"
         "\n"
         "Domains: ORBVI_CAMERA, ORBVI_IMU_IIO, ORBVI_IMU_SENSOR_TICKS,\n"
         "BOARD_MONOTONIC, BOARD_REALTIME, HOST_MONOTONIC, HOST_REALTIME,\n"
         "GNSS_UTC, X5_SIF_COUNTER, BOARD_MONOTONIC_RAW\n";
}

std::string trim(std::string value) {
  const auto first = value.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) return {};
  const auto last = value.find_last_not_of(" \t\r\n");
  return value.substr(first, last - first + 1U);
}

std::vector<std::string> fields(const std::string& line) {
  std::vector<std::string> result;
  std::istringstream input(line);
  std::string field;
  while (std::getline(input, field, ',')) result.push_back(trim(field));
  if (!line.empty() && line.back() == ',') result.emplace_back();
  return result;
}

template <typename Integer>
Integer integer(const std::string& text, const char* name) {
  Integer result{};
  const auto* begin = text.data();
  const auto* end = begin + text.size();
  const auto converted = std::from_chars(begin, end, result);
  if (text.empty() || converted.ec != std::errc{} || converted.ptr != end) {
    throw std::runtime_error(std::string("invalid ") + name + ": " + text);
  }
  return result;
}

double real(const std::string& text, const char* name) {
  if (text.empty()) {
    throw std::runtime_error(std::string("invalid ") + name + ": empty");
  }
  char* end = nullptr;
  errno = 0;
  const double value = std::strtod(text.c_str(), &end);
  if (errno != 0 || end != text.c_str() + text.size() ||
      !std::isfinite(value)) {
    throw std::runtime_error(std::string("invalid ") + name + ": " + text);
  }
  return value;
}

bool boolean(const std::string& text, const char* name) {
  if (text == "1" || text == "true" || text == "TRUE") return true;
  if (text == "0" || text == "false" || text == "FALSE") return false;
  throw std::runtime_error(std::string("invalid ") + name + ": " + text);
}

ClockDomain domain(const std::string& text) {
  if (text == "ORBVI_CAMERA") return ClockDomain::orbvi_camera;
  if (text == "ORBVI_IMU_IIO") return ClockDomain::orbvi_imu_iio;
  if (text == "ORBVI_IMU_SENSOR_TICKS") {
    return ClockDomain::orbvi_imu_sensor_ticks;
  }
  if (text == "BOARD_MONOTONIC") return ClockDomain::board_monotonic;
  if (text == "BOARD_REALTIME") return ClockDomain::board_realtime;
  if (text == "HOST_MONOTONIC") return ClockDomain::host_monotonic;
  if (text == "HOST_REALTIME") return ClockDomain::host_realtime;
  if (text == "GNSS_UTC") return ClockDomain::gnss_utc;
  if (text == "X5_SIF_COUNTER") return ClockDomain::x5_sif_counter;
  if (text == "BOARD_MONOTONIC_RAW") {
    return ClockDomain::board_monotonic_raw;
  }
  throw std::runtime_error("unknown clock domain: " + text);
}

Mode mode(const std::string& text) {
  if (text == "affine") return Mode::affine;
  if (text == "pps") return Mode::pps;
  if (text == "usb") return Mode::usb;
  throw std::runtime_error("unknown mode: " + text);
}

Options parse_options(int argc, char** argv) {
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--help") {
      usage(std::cout);
      std::exit(0);
    }
    if (index + 1 >= argc) {
      throw std::runtime_error("missing value for " + argument);
    }
    const std::string value = argv[++index];
    if (argument == "--mode") {
      options.mode = mode(value);
    } else if (argument == "--input") {
      options.input = value;
    } else if (argument == "--source") {
      options.source = domain(value);
    } else if (argument == "--target") {
      options.target = domain(value);
    } else if (argument == "--window") {
      options.estimator.window_size = integer<std::size_t>(value, "window");
    } else if (argument == "--min-lock-samples") {
      options.estimator.minimum_lock_samples =
          integer<std::size_t>(value, "minimum lock samples");
    } else if (argument == "--lock-p95-ns") {
      options.estimator.lock_p95_residual_ns =
          integer<std::int64_t>(value, "lock P95");
    } else if (argument == "--outlier-ns") {
      options.estimator.outlier_residual_ns =
          integer<std::int64_t>(value, "outlier threshold");
    } else if (argument == "--max-drift-ppm") {
      options.estimator.maximum_absolute_drift_ppm =
          real(value, "maximum drift");
    } else if (argument == "--max-rtt-ns") {
      options.maximum_round_trip_ns =
          integer<std::int64_t>(value, "maximum RTT");
    } else if (argument == "--tick-now-ns") {
      options.tick_now_ns = integer<std::int64_t>(value, "tick time");
    } else if (argument == "--map") {
      options.map_time_ns = integer<std::int64_t>(value, "map time");
    } else {
      throw std::runtime_error("unknown option: " + argument);
    }
  }
  if (options.input.empty()) throw std::runtime_error("--input is required");
  return options;
}

std::vector<std::vector<std::string>> read_rows(const std::string& path) {
  std::ifstream input(path);
  if (!input) throw std::runtime_error("cannot open input: " + path);
  std::vector<std::vector<std::string>> rows;
  std::string line;
  std::size_t line_number = 0;
  bool skipped_header = false;
  while (std::getline(input, line)) {
    ++line_number;
    line = trim(line);
    if (line.empty() || line.front() == '#') continue;
    auto row = fields(line);
    if (!skipped_header && !row.empty()) {
      const bool event = row.front() == "P" || row.front() == "U" ||
                         row.front() == "R" || row.front() == "S" ||
                         row.front() == "T";
      const bool header = !event &&
                          (row.front().empty() ||
                           (row.front().front() < '0' ||
                            row.front().front() > '9'));
      if (header) {
        skipped_header = true;
        continue;
      }
    }
    if (row.empty()) continue;
    rows.push_back(std::move(row));
  }
  if (!input.eof()) throw std::runtime_error("failed while reading " + path);
  if (rows.empty()) throw std::runtime_error("input contains no data rows");
  return rows;
}

void print_model(const ClockModel& model) {
  std::cout << std::fixed << std::setprecision(12)
            << "source_domain=" << orbvi::timesync::to_string(model.source_domain)
            << '\n'
            << "target_domain=" << orbvi::timesync::to_string(model.target_domain)
            << '\n'
            << "state=" << orbvi::timesync::to_string(model.state) << '\n'
            << "model_version=" << model.version << '\n'
            << "session_id=" << model.session_id << '\n'
            << "scale=" << model.scale << '\n'
            << "offset_ns=" << model.offset_ns << '\n'
            << "drift_ppm=" << model.drift_ppm << '\n'
            << "absolute_time_valid=" << (model.absolute_time_valid ? 1 : 0)
            << '\n'
            << "accepted_observations=" << model.accepted_observations << '\n'
            << "rejected_observations=" << model.rejected_observations << '\n'
            << "reset_count=" << model.reset_count << '\n'
            << "residual_samples=" << model.residuals.samples << '\n'
            << "residual_mean_ns=" << model.residuals.mean_ns << '\n'
            << "residual_stddev_ns="
            << model.residuals.standard_deviation_ns << '\n'
            << "residual_p95_abs_ns=" << model.residuals.p95_absolute_ns << '\n'
            << "residual_p99_abs_ns=" << model.residuals.p99_absolute_ns << '\n'
            << "residual_max_abs_ns=" << model.residuals.maximum_absolute_ns
            << '\n'
            << "status=" << model.status << '\n';
}

int run_affine(const Options& options,
               const std::vector<std::vector<std::string>>& rows) {
  AffineClockSync estimator(options.source, options.target, options.estimator);
  std::uint64_t rejected_rows = 0;
  for (const auto& row : rows) {
    if (row.size() != 7) throw std::runtime_error("affine row needs 7 fields");
    orbvi::timesync::Observation observation;
    observation.sensor_time_ns = integer<std::int64_t>(row[0], "sensor time");
    observation.global_time_ns = integer<std::int64_t>(row[1], "target time");
    observation.receive_monotonic_ns =
        integer<std::int64_t>(row[2], "receive time");
    observation.uncertainty_ns =
        integer<std::int64_t>(row[3], "uncertainty");
    observation.sequence = integer<std::uint64_t>(row[4], "sequence");
    observation.session_id = integer<std::uint64_t>(row[5], "session");
    observation.global_time_is_absolute = boolean(row[6], "absolute flag");
    std::string error;
    if (!estimator.observe(observation, error)) {
      ++rejected_rows;
      std::cerr << "observation_rejected=" << error << '\n';
    }
  }
  if (options.tick_now_ns) estimator.tick(*options.tick_now_ns);
  const auto model = estimator.snapshot();
  std::cout << "evidence=OFFLINE_INPUT_NOT_LIVE_HARDWARE\n";
  print_model(model);
  std::cout << "input_rows_rejected=" << rejected_rows << '\n';
  if (options.map_time_ns) {
    const auto mapped = estimator.map(*options.map_time_ns);
    std::cout << "map_source_ns=" << *options.map_time_ns << '\n'
              << "map_result_ns=";
    if (mapped) std::cout << *mapped;
    else std::cout << "UNAVAILABLE";
    std::cout << '\n';
  }
  const bool usable = model.state == SyncState::locked ||
                      model.state == SyncState::holdover;
  std::cout << "result=" << (usable && rejected_rows == 0 ? "PASS" : "FAIL")
            << '\n';
  return usable && rejected_rows == 0 ? 0 : 1;
}

int run_pps(const Options& options,
            const std::vector<std::vector<std::string>>& rows) {
  PpsUtcPairer pairer;
  std::uint64_t associations = 0;
  std::uint64_t absolute_associations = 0;
  bool latest_association_absolute = false;
  std::int64_t latency_min = std::numeric_limits<std::int64_t>::max();
  std::int64_t latency_max = std::numeric_limits<std::int64_t>::min();
  long double latency_sum = 0.0L;
  for (const auto& row : rows) {
    std::optional<orbvi::timesync::PpsAssociation> association;
    if (row.front() == "P") {
      if (row.size() != 4) throw std::runtime_error("PPS P row needs 4 fields");
      association = pairer.on_pps(
          PpsEdge{integer<std::uint64_t>(row[1], "PPS sequence"),
                  integer<std::int64_t>(row[2], "PPS local time"),
                  integer<std::int64_t>(row[3], "PPS receive time")});
    } else if (row.front() == "U") {
      if (row.size() != 5) throw std::runtime_error("PPS U row needs 5 fields");
      association = pairer.on_time_message(
          UtcMessage{integer<std::int64_t>(row[1], "UTC seconds"),
                     integer<std::int64_t>(row[2], "UTC receive time"),
                     boolean(row[3], "UTC valid flag"),
                     boolean(row[4], "UTC trusted flag")});
    } else {
      throw std::runtime_error("PPS row must start with P or U");
    }
    if (!association) continue;
    ++associations;
    latest_association_absolute = association->absolute_time_valid;
    if (latest_association_absolute) ++absolute_associations;
    latency_min = std::min(latency_min, association->pairing_latency_ns);
    latency_max = std::max(latency_max, association->pairing_latency_ns);
    latency_sum += association->pairing_latency_ns;
  }
  if (options.tick_now_ns) pairer.tick(*options.tick_now_ns);
  std::cout << "evidence=OFFLINE_INPUT_NOT_LIVE_PPS_OR_GNSS\n"
            << "state=" << orbvi::timesync::to_string(pairer.state()) << '\n'
            << "consecutive_pairs=" << pairer.consecutive_pairs() << '\n'
            << "associations=" << associations << '\n'
            << "absolute_associations=" << absolute_associations << '\n';
  if (associations != 0) {
    std::cout << std::fixed << std::setprecision(3)
              << "pair_latency_mean_ns="
              << static_cast<double>(latency_sum / associations) << '\n'
              << "pair_latency_min_ns=" << latency_min << '\n'
              << "pair_latency_max_ns=" << latency_max << '\n';
  }
  const bool locked = pairer.state() == SyncState::locked;
  std::cout << "absolute_time_valid="
            << (locked && latest_association_absolute ? 1 : 0)
            << '\n'
            << "result=" << (locked ? "PASS" : "FAIL") << '\n';
  return locked ? 0 : 1;
}

int run_usb(const Options& options,
            const std::vector<std::vector<std::string>>& rows) {
  UsbClockMapper mapper(options.estimator, options.maximum_round_trip_ns);
  std::uint64_t accepted = 0;
  std::uint64_t rejected = 0;
  std::int64_t rtt_min = std::numeric_limits<std::int64_t>::max();
  std::int64_t rtt_max = 0;
  long double rtt_sum = 0.0L;
  for (const auto& row : rows) {
    if (row.size() != 7) throw std::runtime_error("USB row needs 7 fields");
    UsbExchange exchange;
    exchange.host_send_ns = integer<std::int64_t>(row[0], "host send");
    exchange.board_receive_ns =
        integer<std::int64_t>(row[1], "board receive");
    exchange.board_send_ns = integer<std::int64_t>(row[2], "board send");
    exchange.host_receive_ns =
        integer<std::int64_t>(row[3], "host receive");
    exchange.receive_monotonic_ns =
        integer<std::int64_t>(row[4], "receive monotonic");
    exchange.sequence = integer<std::uint64_t>(row[5], "sequence");
    exchange.board_session_id = integer<std::uint64_t>(row[6], "session");
    const auto result = mapper.observe(exchange);
    if (!result.accepted) {
      ++rejected;
      std::cerr << "exchange_rejected=" << result.error << '\n';
      continue;
    }
    ++accepted;
    rtt_min = std::min(rtt_min, result.round_trip_ns);
    rtt_max = std::max(rtt_max, result.round_trip_ns);
    rtt_sum += result.round_trip_ns;
  }
  if (options.tick_now_ns) mapper.tick(*options.tick_now_ns);
  const auto model = mapper.snapshot();
  std::cout << "evidence=OFFLINE_INPUT_SOFTWARE_USB_MODEL_NOT_PPS\n";
  print_model(model);
  std::cout << "exchanges_accepted=" << accepted << '\n'
            << "exchanges_rejected=" << rejected << '\n';
  if (accepted != 0) {
    std::cout << std::fixed << std::setprecision(3)
              << "rtt_mean_ns=" << static_cast<double>(rtt_sum / accepted)
              << '\n'
              << "rtt_min_ns=" << rtt_min << '\n'
              << "rtt_max_ns=" << rtt_max << '\n';
  }
  if (options.map_time_ns) {
    const auto mapped = mapper.board_to_host(*options.map_time_ns);
    std::cout << "map_source_ns=" << *options.map_time_ns << '\n'
              << "map_result_ns=";
    if (mapped) std::cout << *mapped;
    else std::cout << "UNAVAILABLE";
    std::cout << '\n';
  }
  const bool usable = model.state == SyncState::locked ||
                      model.state == SyncState::holdover;
  std::cout << "result=" << (usable && rejected == 0 ? "PASS" : "FAIL")
            << '\n';
  return usable && rejected == 0 ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const auto options = parse_options(argc, argv);
    const auto rows = read_rows(options.input);
    switch (options.mode) {
      case Mode::affine: return run_affine(options, rows);
      case Mode::pps: return run_pps(options, rows);
      case Mode::usb: return run_usb(options, rows);
    }
  } catch (const std::exception& error) {
    std::cerr << "orbvi_time_sync_analyze: " << error.what() << '\n';
    return 2;
  }
  return 2;
}
