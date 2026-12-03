#include "orbvi_timesync/clock_sync.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace orbvi::timesync {
namespace {

std::int64_t percentile(std::vector<std::int64_t> values,
                        double fraction) noexcept {
  if (values.empty()) return 0;
  std::sort(values.begin(), values.end());
  const auto index = static_cast<std::size_t>(
      std::ceil(fraction * static_cast<double>(values.size())) - 1.0);
  return values[std::min(index, values.size() - 1U)];
}

bool rounded_i64(long double value, std::int64_t& output) noexcept {
  if (!std::isfinite(value) ||
      value < static_cast<long double>(std::numeric_limits<std::int64_t>::min()) ||
      value > static_cast<long double>(std::numeric_limits<std::int64_t>::max())) {
    return false;
  }
  output = static_cast<std::int64_t>(std::llround(value));
  return true;
}

}  // namespace

const char* to_string(ClockDomain domain) noexcept {
  switch (domain) {
    case ClockDomain::unknown: return "UNKNOWN";
    case ClockDomain::orbvi_camera: return "ORBVI_CAMERA";
    case ClockDomain::orbvi_imu_iio: return "ORBVI_IMU_IIO";
    case ClockDomain::orbvi_imu_sensor_ticks: return "ORBVI_IMU_SENSOR_TICKS";
    case ClockDomain::board_monotonic: return "BOARD_MONOTONIC";
    case ClockDomain::board_realtime: return "BOARD_REALTIME";
    case ClockDomain::host_monotonic: return "HOST_MONOTONIC";
    case ClockDomain::host_realtime: return "HOST_REALTIME";
    case ClockDomain::gnss_utc: return "GNSS_UTC";
    case ClockDomain::livox_device: return "LIVOX_DEVICE";
    case ClockDomain::livox_ptp: return "LIVOX_PTP";
    case ClockDomain::x5_sif_counter: return "X5_SIF_COUNTER";
    case ClockDomain::board_monotonic_raw: return "BOARD_MONOTONIC_RAW";
  }
  return "UNKNOWN";
}

const char* to_string(SyncState state) noexcept {
  switch (state) {
    case SyncState::unsynced: return "UNSYNCED";
    case SyncState::acquiring: return "ACQUIRING";
    case SyncState::locked: return "LOCKED";
    case SyncState::holdover: return "HOLDOVER";
    case SyncState::invalid: return "INVALID";
  }
  return "INVALID";
}

AffineClockSync::AffineClockSync(ClockDomain source, ClockDomain target,
                                 EstimatorConfig config)
    : source_(source), target_(target), config_(config) {
  if (source == ClockDomain::unknown || target == ClockDomain::unknown ||
      config.window_size < 2 || config.minimum_lock_samples < 2 ||
      config.minimum_lock_samples > config.window_size ||
      config.maximum_absolute_drift_ppm < 0.0 ||
      config.lock_p95_residual_ns < 0 || config.outlier_residual_ns <= 0 ||
      config.maximum_consecutive_outliers == 0 ||
      config.holdover_after_ns <= 0 ||
      config.invalid_after_ns <= config.holdover_after_ns) {
    throw std::invalid_argument("invalid affine clock estimator configuration");
  }
  model_.source_domain = source_;
  model_.target_domain = target_;
  model_.status = "no observations";
}

void AffineClockSync::reset(std::uint64_t session_id,
                            std::int64_t receive_monotonic_ns) noexcept {
  const auto resets = model_.reset_count + (model_.session_id != 0 ? 1U : 0U);
  const auto version = model_.version + 1U;
  model_ = {};
  model_.source_domain = source_;
  model_.target_domain = target_;
  model_.state = SyncState::unsynced;
  model_.version = version;
  model_.session_id = session_id;
  model_.scale = 1.0;
  model_.reset_count = resets;
  model_.last_observation_monotonic_ns = receive_monotonic_ns;
  model_.status = "session reset; no observations";
  observations_.clear();
  last_sensor_time_ns_ = 0;
  last_sequence_ = 0;
  consecutive_outliers_ = 0;
  have_last_ = false;
  session_all_absolute_ = true;
}

void AffineClockSync::set_invalid(const char* reason) noexcept {
  model_.state = SyncState::invalid;
  model_.absolute_time_valid = false;
  model_.status = reason;
  ++model_.version;
}

bool AffineClockSync::observe(const Observation& observation,
                              std::string& error) noexcept {
  if (model_.session_id == 0) {
    reset(observation.session_id, observation.receive_monotonic_ns);
  }
  if (observation.session_id == 0 ||
      observation.session_id != model_.session_id) {
    ++model_.rejected_observations;
    error = "observation session does not match active clock session";
    return false;
  }
  if (observation.sensor_time_ns <= 0 || observation.global_time_ns <= 0 ||
      observation.receive_monotonic_ns <= 0 || observation.uncertainty_ns < 0) {
    ++model_.rejected_observations;
    error = "observation contains an invalid timestamp or uncertainty";
    return false;
  }
  if (model_.state == SyncState::invalid) {
    ++model_.rejected_observations;
    error = "clock model is INVALID and requires a session reset";
    return false;
  }
  if (have_last_) {
    if (observation.sensor_time_ns <= last_sensor_time_ns_) {
      ++model_.rejected_observations;
      set_invalid("sensor clock moved backward or repeated");
      error = model_.status;
      return false;
    }
    if (observation.sequence != 0 && last_sequence_ != 0 &&
        observation.sequence <= last_sequence_) {
      ++model_.rejected_observations;
      set_invalid("clock observation sequence reset or reordered");
      error = model_.status;
      return false;
    }
  }

  if ((model_.state == SyncState::locked ||
       model_.state == SyncState::holdover) &&
      model_.accepted_observations >= config_.minimum_lock_samples) {
    const long double predicted =
        static_cast<long double>(model_.scale) * observation.sensor_time_ns +
        static_cast<long double>(model_.offset_ns);
    const long double residual =
        std::fabs(predicted - observation.global_time_ns);
    const long double allowed = static_cast<long double>(
        config_.outlier_residual_ns + observation.uncertainty_ns);
    if (!std::isfinite(residual) || residual > allowed) {
      ++model_.rejected_observations;
      ++consecutive_outliers_;
      if (consecutive_outliers_ >= config_.maximum_consecutive_outliers) {
        set_invalid("too many consecutive clock residual outliers");
      }
      error = "clock observation residual exceeds outlier limit";
      return false;
    }
  }

  consecutive_outliers_ = 0;
  observations_.push_back(observation);
  while (observations_.size() > config_.window_size) observations_.pop_front();
  ++model_.accepted_observations;
  model_.last_observation_monotonic_ns = observation.receive_monotonic_ns;
  last_sensor_time_ns_ = observation.sensor_time_ns;
  last_sequence_ = observation.sequence;
  have_last_ = true;
  session_all_absolute_ =
      session_all_absolute_ && observation.global_time_is_absolute;
  if (model_.state == SyncState::unsynced) {
    model_.state = SyncState::acquiring;
  }
  if (!refit(error)) return false;
  error.clear();
  return true;
}

bool AffineClockSync::refit(std::string& error) noexcept {
  if (observations_.size() < 2) {
    model_.status = "collecting clock observations";
    error.clear();
    return true;
  }
  long double mean_x = 0.0L;
  long double mean_y = 0.0L;
  for (const auto& observation : observations_) {
    mean_x += observation.sensor_time_ns;
    mean_y += observation.global_time_ns;
  }
  mean_x /= observations_.size();
  mean_y /= observations_.size();
  long double variance = 0.0L;
  long double covariance = 0.0L;
  for (const auto& observation : observations_) {
    const long double dx = observation.sensor_time_ns - mean_x;
    variance += dx * dx;
    covariance += dx * (observation.global_time_ns - mean_y);
  }
  if (variance <= 0.0L) {
    ++model_.rejected_observations;
    set_invalid("clock observations have zero sensor-time span");
    error = model_.status;
    return false;
  }
  const long double scale = covariance / variance;
  const long double offset = mean_y - scale * mean_x;
  const long double drift_ppm = (scale - 1.0L) * 1000000.0L;
  if (!std::isfinite(scale) || !std::isfinite(offset) ||
      std::fabs(drift_ppm) > config_.maximum_absolute_drift_ppm) {
    ++model_.rejected_observations;
    set_invalid("estimated clock drift exceeds configured limit");
    error = model_.status;
    return false;
  }

  std::vector<std::int64_t> absolute_residuals;
  absolute_residuals.reserve(observations_.size());
  long double residual_sum = 0.0L;
  long double residual_square_sum = 0.0L;
  for (const auto& observation : observations_) {
    const long double residual =
        observation.global_time_ns -
        (scale * observation.sensor_time_ns + offset);
    std::int64_t rounded = 0;
    if (!rounded_i64(residual, rounded)) {
      set_invalid("clock fit residual overflow");
      error = model_.status;
      return false;
    }
    residual_sum += residual;
    residual_square_sum += residual * residual;
    absolute_residuals.push_back(
        rounded == std::numeric_limits<std::int64_t>::min()
            ? std::numeric_limits<std::int64_t>::max()
            : std::llabs(rounded));
  }
  const long double count = observations_.size();
  const long double residual_mean = residual_sum / count;
  const long double variance_residual =
      std::max(0.0L, residual_square_sum / count -
                         residual_mean * residual_mean);

  model_.scale = static_cast<double>(scale);
  model_.offset_ns = static_cast<double>(offset);
  model_.drift_ppm = static_cast<double>(drift_ppm);
  model_.residuals.samples = observations_.size();
  model_.residuals.mean_ns = static_cast<double>(residual_mean);
  model_.residuals.standard_deviation_ns =
      static_cast<double>(std::sqrt(variance_residual));
  model_.residuals.p95_absolute_ns = percentile(absolute_residuals, 0.95);
  model_.residuals.p99_absolute_ns = percentile(absolute_residuals, 0.99);
  model_.residuals.maximum_absolute_ns =
      *std::max_element(absolute_residuals.begin(), absolute_residuals.end());
  if (observations_.size() >= config_.minimum_lock_samples &&
      model_.residuals.p95_absolute_ns <= config_.lock_p95_residual_ns) {
    model_.state = SyncState::locked;
    model_.status = "affine clock model locked";
  } else {
    model_.state = SyncState::acquiring;
    model_.status = observations_.size() < config_.minimum_lock_samples
                        ? "collecting minimum lock samples"
                        : "residual exceeds lock threshold";
  }
  model_.absolute_time_valid =
      model_.state == SyncState::locked && session_all_absolute_;
  ++model_.version;
  error.clear();
  return true;
}

void AffineClockSync::tick(std::int64_t receive_monotonic_ns) noexcept {
  if (model_.state == SyncState::unsynced ||
      model_.state == SyncState::invalid ||
      model_.last_observation_monotonic_ns <= 0 ||
      receive_monotonic_ns < model_.last_observation_monotonic_ns) {
    return;
  }
  const auto age =
      receive_monotonic_ns - model_.last_observation_monotonic_ns;
  if (age > config_.invalid_after_ns) {
    set_invalid("clock observations expired beyond holdover limit");
  } else if (age > config_.holdover_after_ns &&
             model_.state == SyncState::locked) {
    model_.state = SyncState::holdover;
    model_.status = "using bounded holdover model";
    ++model_.version;
  }
}

std::optional<std::int64_t> AffineClockSync::map(
    std::int64_t sensor_time_ns) const noexcept {
  if (sensor_time_ns <= 0 ||
      (model_.state != SyncState::locked &&
       model_.state != SyncState::holdover)) {
    return std::nullopt;
  }
  std::int64_t result = 0;
  if (!rounded_i64(static_cast<long double>(model_.scale) * sensor_time_ns +
                       static_cast<long double>(model_.offset_ns),
                   result) ||
      result <= 0) {
    return std::nullopt;
  }
  return result;
}

ClockModel AffineClockSync::snapshot() const { return model_; }

CounterUnwrapper::CounterUnwrapper(unsigned bit_width, double tick_period_ns,
                                   std::uint64_t maximum_forward_ticks)
    : bit_width_(bit_width),
      tick_period_ns_(tick_period_ns),
      modulus_(bit_width == 64 ? 0 : (std::uint64_t{1} << bit_width)),
      maximum_forward_ticks_(maximum_forward_ticks) {
  if (bit_width == 0 || bit_width > 64 || tick_period_ns <= 0.0 ||
      maximum_forward_ticks == 0 ||
      (bit_width < 64 && maximum_forward_ticks >= modulus_ / 2U)) {
    throw std::invalid_argument("invalid wrapping counter configuration");
  }
}

void CounterUnwrapper::reset() noexcept {
  previous_raw_ = 0;
  unwrapped_ = 0;
  have_previous_ = false;
}

CounterResult CounterUnwrapper::observe(std::uint64_t raw_ticks) noexcept {
  CounterResult result;
  if (bit_width_ < 64 && raw_ticks >= modulus_) return result;
  if (!have_previous_) {
    previous_raw_ = raw_ticks;
    unwrapped_ = raw_ticks;
    have_previous_ = true;
    result.event = CounterEvent::first;
  } else if (raw_ticks == previous_raw_) {
    result.event = CounterEvent::duplicate;
  } else {
    std::uint64_t delta = 0;
    bool wrapped = false;
    if (raw_ticks > previous_raw_) {
      delta = raw_ticks - previous_raw_;
    } else if (bit_width_ < 64) {
      delta = modulus_ - previous_raw_ + raw_ticks;
      wrapped = delta <= maximum_forward_ticks_;
    }
    if (delta == 0 || delta > maximum_forward_ticks_) {
      result.event = CounterEvent::reset;
      previous_raw_ = raw_ticks;
      unwrapped_ = raw_ticks;
    } else if (unwrapped_ > std::numeric_limits<std::uint64_t>::max() - delta) {
      result.event = CounterEvent::invalid;
      return result;
    } else {
      unwrapped_ += delta;
      previous_raw_ = raw_ticks;
      result.event = wrapped ? CounterEvent::wrapped : CounterEvent::normal;
    }
  }
  result.unwrapped_ticks = unwrapped_;
  const long double ns = static_cast<long double>(unwrapped_) * tick_period_ns_;
  if (!rounded_i64(ns, result.time_ns)) result.event = CounterEvent::invalid;
  return result;
}

PpsUtcPairer::PpsUtcPairer(PpsPairerConfig config) : config_(config) {
  if (config.message_before_edge_ns < 0 || config.message_after_edge_ns <= 0 ||
      config.lock_pairs == 0 || config.holdover_after_ns <= 0 ||
      config.invalid_after_ns <= config.holdover_after_ns) {
    throw std::invalid_argument("invalid PPS pairer configuration");
  }
}

void PpsUtcPairer::reset() noexcept {
  pending_edge_.reset();
  early_message_.reset();
  state_ = SyncState::unsynced;
  last_sequence_ = 0;
  last_utc_seconds_ = 0;
  last_pair_monotonic_ns_ = 0;
  consecutive_pairs_ = 0;
}

void PpsUtcPairer::tick(std::int64_t now) noexcept {
  if (pending_edge_ &&
      now - pending_edge_->receive_monotonic_ns >
          config_.message_after_edge_ns) {
    pending_edge_.reset();
    consecutive_pairs_ = 0;
    if (state_ == SyncState::locked) state_ = SyncState::acquiring;
  }
  if (early_message_ &&
      now - early_message_->receive_monotonic_ns >
          config_.message_before_edge_ns) {
    early_message_.reset();
  }
  if (last_pair_monotonic_ns_ <= 0 || now < last_pair_monotonic_ns_) return;
  const auto age = now - last_pair_monotonic_ns_;
  if (age > config_.invalid_after_ns) {
    state_ = SyncState::invalid;
  } else if (age > config_.holdover_after_ns && state_ == SyncState::locked) {
    state_ = SyncState::holdover;
  }
}

std::optional<PpsAssociation> PpsUtcPairer::on_pps(
    const PpsEdge& edge) noexcept {
  if (edge.sequence == 0 || edge.local_time_ns <= 0 ||
      edge.receive_monotonic_ns <= 0) {
    state_ = SyncState::invalid;
    return std::nullopt;
  }
  tick(edge.receive_monotonic_ns);
  if (last_sequence_ != 0 && edge.sequence != last_sequence_ + 1U) {
    consecutive_pairs_ = 0;
    state_ = SyncState::acquiring;
  }
  if (edge.sequence == last_sequence_) return std::nullopt;
  if (pending_edge_) consecutive_pairs_ = 0;
  pending_edge_ = edge;
  last_sequence_ = edge.sequence;
  if (state_ == SyncState::unsynced || state_ == SyncState::invalid) {
    state_ = SyncState::acquiring;
  }
  if (early_message_ &&
      edge.receive_monotonic_ns >= early_message_->receive_monotonic_ns &&
      edge.receive_monotonic_ns - early_message_->receive_monotonic_ns <=
          config_.message_before_edge_ns) {
    const auto message = *early_message_;
    early_message_.reset();
    return pair(message);
  }
  early_message_.reset();
  return std::nullopt;
}

std::optional<PpsAssociation> PpsUtcPairer::pair(
    const UtcMessage& message) noexcept {
  if (!pending_edge_) return std::nullopt;
  const auto latency =
      message.receive_monotonic_ns - pending_edge_->receive_monotonic_ns;
  if (latency < -config_.message_before_edge_ns ||
      latency > config_.message_after_edge_ns) {
    consecutive_pairs_ = 0;
    state_ = SyncState::acquiring;
    return std::nullopt;
  }
  if (consecutive_pairs_ != 0 &&
      message.utc_seconds != last_utc_seconds_ + 1) {
    consecutive_pairs_ = 0;
  }
  ++consecutive_pairs_;
  last_utc_seconds_ = message.utc_seconds;
  last_pair_monotonic_ns_ = message.receive_monotonic_ns;
  state_ = consecutive_pairs_ >= config_.lock_pairs ? SyncState::locked
                                                     : SyncState::acquiring;
  if (message.utc_seconds <= 0 ||
      message.utc_seconds >
          std::numeric_limits<std::int64_t>::max() / 1000000000LL) {
    state_ = SyncState::invalid;
    pending_edge_.reset();
    return std::nullopt;
  }
  PpsAssociation result;
  result.sequence = pending_edge_->sequence;
  result.local_time_ns = pending_edge_->local_time_ns;
  result.global_time_ns = message.utc_seconds * 1000000000LL;
  result.pairing_latency_ns = latency;
  result.absolute_time_valid = message.trusted && state_ == SyncState::locked;
  result.state = state_;
  pending_edge_.reset();
  return result;
}

std::optional<PpsAssociation> PpsUtcPairer::on_time_message(
    const UtcMessage& message) noexcept {
  if (!message.valid || message.utc_seconds <= 0 ||
      message.receive_monotonic_ns <= 0) {
    consecutive_pairs_ = 0;
    state_ = SyncState::invalid;
    return std::nullopt;
  }
  tick(message.receive_monotonic_ns);
  if (pending_edge_) return pair(message);
  early_message_ = message;
  if (state_ == SyncState::unsynced || state_ == SyncState::invalid) {
    state_ = SyncState::acquiring;
  }
  return std::nullopt;
}

UsbClockMapper::UsbClockMapper(EstimatorConfig config,
                               std::int64_t maximum_round_trip_ns)
    : estimator_(ClockDomain::board_monotonic,
                 ClockDomain::host_monotonic, config),
      maximum_round_trip_ns_(maximum_round_trip_ns) {
  if (maximum_round_trip_ns <= 0) {
    throw std::invalid_argument("invalid USB round-trip limit");
  }
}

UsbExchangeResult UsbClockMapper::observe(
    const UsbExchange& exchange) noexcept {
  UsbExchangeResult result;
  if (exchange.host_send_ns <= 0 || exchange.board_receive_ns <= 0 ||
      exchange.board_send_ns < exchange.board_receive_ns ||
      exchange.host_receive_ns < exchange.host_send_ns ||
      exchange.receive_monotonic_ns <= 0 || exchange.board_session_id == 0) {
    result.error = "invalid or non-monotonic USB exchange timestamps";
    return result;
  }
  const auto host_span = exchange.host_receive_ns - exchange.host_send_ns;
  const auto board_span = exchange.board_send_ns - exchange.board_receive_ns;
  if (board_span > host_span) {
    result.error = "USB exchange has negative network delay";
    return result;
  }
  result.round_trip_ns = host_span - board_span;
  if (result.round_trip_ns > maximum_round_trip_ns_) {
    result.error = "USB exchange round trip exceeds configured limit";
    return result;
  }
  const auto host_mid = exchange.host_send_ns + host_span / 2;
  const auto board_mid = exchange.board_receive_ns + board_span / 2;
  result.board_minus_host_ns = board_mid - host_mid;
  auto current = estimator_.snapshot();
  if (current.session_id != exchange.board_session_id) {
    estimator_.reset(exchange.board_session_id,
                     exchange.receive_monotonic_ns);
  }
  Observation observation;
  observation.sensor_time_ns = board_mid;
  observation.global_time_ns = host_mid;
  observation.receive_monotonic_ns = exchange.receive_monotonic_ns;
  observation.uncertainty_ns = result.round_trip_ns / 2;
  observation.sequence = exchange.sequence;
  observation.session_id = exchange.board_session_id;
  observation.global_time_is_absolute = false;
  result.accepted = estimator_.observe(observation, result.error);
  return result;
}

void UsbClockMapper::tick(std::int64_t receive_monotonic_ns) noexcept {
  estimator_.tick(receive_monotonic_ns);
}

std::optional<std::int64_t> UsbClockMapper::board_to_host(
    std::int64_t board_time_ns) const noexcept {
  return estimator_.map(board_time_ns);
}

ClockModel UsbClockMapper::snapshot() const { return estimator_.snapshot(); }

}  // namespace orbvi::timesync
