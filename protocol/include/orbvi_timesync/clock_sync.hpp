#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <vector>

namespace orbvi::timesync {

enum class ClockDomain : std::uint8_t {
  unknown = 0,
  orbvi_camera = 1,
  orbvi_imu_iio = 2,
  orbvi_imu_sensor_ticks = 3,
  board_monotonic = 4,
  board_realtime = 5,
  host_monotonic = 6,
  host_realtime = 7,
  gnss_utc = 8,
  livox_device = 9,  // Reserved historical wire tag; no product integration.
  livox_ptp = 10,    // Reserved historical wire tag; do not renumber.
  x5_sif_counter = 11,
  board_monotonic_raw = 12,
};

enum class SyncState : std::uint8_t {
  unsynced = 0,
  acquiring = 1,
  locked = 2,
  holdover = 3,
  invalid = 4,
};

const char* to_string(ClockDomain domain) noexcept;
const char* to_string(SyncState state) noexcept;

struct Observation {
  std::int64_t sensor_time_ns = 0;
  std::int64_t global_time_ns = 0;
  std::int64_t receive_monotonic_ns = 0;
  std::int64_t uncertainty_ns = 0;
  std::uint64_t sequence = 0;
  std::uint64_t session_id = 0;
  bool global_time_is_absolute = false;
};

struct EstimatorConfig {
  std::size_t window_size = 128;
  std::size_t minimum_lock_samples = 8;
  double maximum_absolute_drift_ppm = 2000.0;
  std::int64_t lock_p95_residual_ns = 1000000;
  std::int64_t outlier_residual_ns = 10000000;
  std::size_t maximum_consecutive_outliers = 3;
  std::int64_t holdover_after_ns = 2000000000LL;
  std::int64_t invalid_after_ns = 30000000000LL;
};

struct ResidualStatistics {
  std::size_t samples = 0;
  double mean_ns = 0.0;
  double standard_deviation_ns = 0.0;
  std::int64_t p95_absolute_ns = 0;
  std::int64_t p99_absolute_ns = 0;
  std::int64_t maximum_absolute_ns = 0;
};

struct ClockModel {
  ClockDomain source_domain = ClockDomain::unknown;
  ClockDomain target_domain = ClockDomain::unknown;
  SyncState state = SyncState::unsynced;
  std::uint64_t version = 0;
  std::uint64_t session_id = 0;
  double scale = 1.0;
  double offset_ns = 0.0;
  double drift_ppm = 0.0;
  std::uint64_t accepted_observations = 0;
  std::uint64_t rejected_observations = 0;
  std::uint64_t reset_count = 0;
  bool absolute_time_valid = false;
  std::int64_t last_observation_monotonic_ns = 0;
  ResidualStatistics residuals;
  std::string status;
};

// Sliding-window affine clock estimator. It never labels a model as absolute
// unless every accepted observation in the active session used a trusted
// absolute target. Mapping remains available during bounded HOLDOVER only.
class AffineClockSync {
 public:
  AffineClockSync(ClockDomain source, ClockDomain target,
                  EstimatorConfig config = {});

  void reset(std::uint64_t session_id,
             std::int64_t receive_monotonic_ns) noexcept;
  bool observe(const Observation& observation, std::string& error) noexcept;
  void tick(std::int64_t receive_monotonic_ns) noexcept;

  [[nodiscard]] std::optional<std::int64_t> map(
      std::int64_t sensor_time_ns) const noexcept;
  [[nodiscard]] ClockModel snapshot() const;

 private:
  bool refit(std::string& error) noexcept;
  void set_invalid(const char* reason) noexcept;

  ClockDomain source_;
  ClockDomain target_;
  EstimatorConfig config_;
  std::deque<Observation> observations_;
  ClockModel model_;
  std::int64_t last_sensor_time_ns_ = 0;
  std::uint64_t last_sequence_ = 0;
  std::size_t consecutive_outliers_ = 0;
  bool have_last_ = false;
  bool session_all_absolute_ = true;
};

enum class CounterEvent : std::uint8_t {
  first = 0,
  normal = 1,
  wrapped = 2,
  duplicate = 3,
  reset = 4,
  invalid = 5,
};

struct CounterResult {
  CounterEvent event = CounterEvent::invalid;
  std::uint64_t unwrapped_ticks = 0;
  std::int64_t time_ns = 0;
};

// Expands a wrapping unsigned hardware counter and distinguishes a plausible
// wrap from a reset/backward jump. tick_period_ns may be fractional.
class CounterUnwrapper {
 public:
  CounterUnwrapper(unsigned bit_width, double tick_period_ns,
                   std::uint64_t maximum_forward_ticks);
  CounterResult observe(std::uint64_t raw_ticks) noexcept;
  void reset() noexcept;

 private:
  unsigned bit_width_;
  double tick_period_ns_;
  std::uint64_t modulus_;
  std::uint64_t maximum_forward_ticks_;
  std::uint64_t previous_raw_ = 0;
  std::uint64_t unwrapped_ = 0;
  bool have_previous_ = false;
};

struct PpsPairerConfig {
  std::int64_t message_before_edge_ns = 150000000;
  std::int64_t message_after_edge_ns = 850000000;
  unsigned lock_pairs = 3;
  std::int64_t holdover_after_ns = 2200000000LL;
  std::int64_t invalid_after_ns = 30000000000LL;
};

struct PpsEdge {
  std::uint64_t sequence = 0;
  std::int64_t local_time_ns = 0;
  std::int64_t receive_monotonic_ns = 0;
};

struct UtcMessage {
  std::int64_t utc_seconds = 0;
  std::int64_t receive_monotonic_ns = 0;
  bool valid = false;
  bool trusted = false;
};

struct PpsAssociation {
  std::uint64_t sequence = 0;
  std::int64_t local_time_ns = 0;
  std::int64_t global_time_ns = 0;
  std::int64_t pairing_latency_ns = 0;
  bool absolute_time_valid = false;
  SyncState state = SyncState::unsynced;
};

class PpsUtcPairer {
 public:
  explicit PpsUtcPairer(PpsPairerConfig config = {});
  std::optional<PpsAssociation> on_pps(const PpsEdge& edge) noexcept;
  std::optional<PpsAssociation> on_time_message(
      const UtcMessage& message) noexcept;
  void tick(std::int64_t receive_monotonic_ns) noexcept;
  void reset() noexcept;
  [[nodiscard]] SyncState state() const noexcept { return state_; }
  [[nodiscard]] unsigned consecutive_pairs() const noexcept {
    return consecutive_pairs_;
  }

 private:
  std::optional<PpsAssociation> pair(const UtcMessage& message) noexcept;

  PpsPairerConfig config_;
  std::optional<PpsEdge> pending_edge_;
  std::optional<UtcMessage> early_message_;
  SyncState state_ = SyncState::unsynced;
  std::uint64_t last_sequence_ = 0;
  std::int64_t last_utc_seconds_ = 0;
  std::int64_t last_pair_monotonic_ns_ = 0;
  unsigned consecutive_pairs_ = 0;
};

struct UsbExchange {
  std::int64_t host_send_ns = 0;
  std::int64_t board_receive_ns = 0;
  std::int64_t board_send_ns = 0;
  std::int64_t host_receive_ns = 0;
  std::int64_t receive_monotonic_ns = 0;
  std::uint64_t sequence = 0;
  std::uint64_t board_session_id = 0;
};

struct UsbExchangeResult {
  bool accepted = false;
  std::int64_t round_trip_ns = 0;
  std::int64_t board_minus_host_ns = 0;
  std::string error;
};

// NTP-style four-timestamp estimator for a software USB control exchange.
// Its model maps board monotonic to host monotonic and is deliberately marked
// relative: USB latency cannot establish UTC or PPS-grade accuracy.
class UsbClockMapper {
 public:
  explicit UsbClockMapper(EstimatorConfig config = {},
                          std::int64_t maximum_round_trip_ns = 50000000);
  UsbExchangeResult observe(const UsbExchange& exchange) noexcept;
  void tick(std::int64_t receive_monotonic_ns) noexcept;
  [[nodiscard]] std::optional<std::int64_t> board_to_host(
      std::int64_t board_time_ns) const noexcept;
  [[nodiscard]] ClockModel snapshot() const;

 private:
  AffineClockSync estimator_;
  std::int64_t maximum_round_trip_ns_;
};

}  // namespace orbvi::timesync
