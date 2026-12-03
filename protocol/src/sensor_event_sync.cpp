#include "orbvi_timesync/sensor_event_sync.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace orbvi::timesync {
namespace {

std::int64_t percentile(std::vector<std::int64_t> values,
                        double fraction) {
  if (values.empty()) return 0;
  std::sort(values.begin(), values.end());
  const auto index = static_cast<std::size_t>(
      std::ceil(fraction * static_cast<double>(values.size())) - 1.0);
  return values[std::min(index, values.size() - 1U)];
}

bool strictly_increasing(const std::vector<std::int64_t>& values) {
  return std::adjacent_find(values.begin(), values.end(),
                            [](auto left, auto right) {
                              return right <= left;
                            }) == values.end();
}

}  // namespace

const char* to_string(EventTimingEvidence evidence) noexcept {
  switch (evidence) {
    case EventTimingEvidence::linux_software_timestamp:
      return "LINUX_SOFTWARE_TIMESTAMP";
    case EventTimingEvidence::same_hardware_edge:
      return "SAME_HARDWARE_EDGE";
  }
  return "UNKNOWN";
}

double CounterClockMapper::tick_period_ns(double frequency_hz) {
  if (!std::isfinite(frequency_hz) || frequency_hz <= 0.0) {
    throw std::invalid_argument("counter frequency must be finite and positive");
  }
  return 1000000000.0 / frequency_hz;
}

CounterClockMapper::CounterClockMapper(CounterClockConfig config)
    : config_(std::move(config)),
      source_counter_(config_.source_bit_width,
                      tick_period_ns(config_.source_frequency_hz),
                      config_.source_maximum_forward_ticks),
      target_counter_(config_.target_bit_width,
                      tick_period_ns(config_.target_frequency_hz),
                      config_.target_maximum_forward_ticks),
      estimator_(config_.source_domain, config_.target_domain,
                 config_.estimator) {
  if (config_.source_domain == ClockDomain::unknown ||
      config_.target_domain == ClockDomain::unknown) {
    throw std::invalid_argument("counter clock domains must be explicit");
  }
  status_.evidence = config_.evidence;
  status_.status = "no paired hardware-event observations";
}

void CounterClockMapper::reset(std::uint64_t session_id,
                               std::int64_t receive_monotonic_ns) noexcept {
  active_session_id_ = session_id;
  source_counter_.reset();
  target_counter_.reset();
  estimator_.reset(session_id, receive_monotonic_ns);
  status_.model = estimator_.snapshot();
  status_.hardware_link_valid = false;
  status_.last_source_event = CounterEvent::invalid;
  status_.last_target_event = CounterEvent::invalid;
  status_.status = "counter session reset; collecting paired edges";
}

bool CounterClockMapper::counter_event_usable(CounterEvent event) noexcept {
  return event == CounterEvent::first || event == CounterEvent::normal ||
         event == CounterEvent::wrapped;
}

bool CounterClockMapper::observe(const CounterPairObservation& observation,
                                 std::string& error) noexcept {
  if (observation.session_id == 0 || observation.receive_monotonic_ns <= 0) {
    error = "paired edge has invalid session or receive timestamp";
    return false;
  }
  if (active_session_id_ == 0) {
    reset(observation.session_id, observation.receive_monotonic_ns);
  }
  if (observation.session_id != active_session_id_) {
    error = "paired edge belongs to a different counter session";
    return false;
  }

  const auto source = source_counter_.observe(observation.source_raw_ticks);
  const auto target = target_counter_.observe(observation.target_raw_ticks);
  status_.last_source_event = source.event;
  status_.last_target_event = target.event;
  if (source.event == CounterEvent::reset ||
      target.event == CounterEvent::reset) {
    ++status_.counter_resets;
    status_.hardware_link_valid = false;
    status_.status = "counter reset detected; a new session is required";
    error = status_.status;
    return false;
  }
  if (!counter_event_usable(source.event) ||
      !counter_event_usable(target.event) || source.time_ns <= 0 ||
      target.time_ns <= 0) {
    error = "paired edge counter is duplicate or invalid";
    return false;
  }

  Observation fit;
  fit.sensor_time_ns = source.time_ns;
  fit.global_time_ns = target.time_ns;
  fit.receive_monotonic_ns = observation.receive_monotonic_ns;
  fit.uncertainty_ns = observation.uncertainty_ns;
  fit.sequence = observation.sequence;
  fit.session_id = observation.session_id;
  fit.global_time_is_absolute = observation.target_is_absolute;
  if (!estimator_.observe(fit, error)) {
    status_.model = estimator_.snapshot();
    status_.hardware_link_valid = false;
    status_.status = error;
    return false;
  }
  status_.model = estimator_.snapshot();
  status_.hardware_link_valid =
      config_.evidence == EventTimingEvidence::same_hardware_edge &&
      (status_.model.state == SyncState::locked ||
       status_.model.state == SyncState::holdover);
  status_.status = status_.hardware_link_valid
                       ? "shared-edge counter mapping is usable"
                       : "mapping exists but hardware-time evidence is not locked";
  error.clear();
  return true;
}

std::optional<std::int64_t> CounterClockMapper::map_source_ticks(
    std::uint64_t raw_ticks, std::string& error) noexcept {
  const auto source = source_counter_.observe(raw_ticks);
  status_.last_source_event = source.event;
  if (source.event == CounterEvent::reset) {
    ++status_.counter_resets;
    status_.hardware_link_valid = false;
    status_.status = "source counter reset detected; a new session is required";
    error = status_.status;
    return std::nullopt;
  }
  if (!counter_event_usable(source.event)) {
    error = "source counter sample is duplicate or invalid";
    return std::nullopt;
  }
  const auto mapped = estimator_.map(source.time_ns);
  if (!mapped) {
    error = "counter model is not LOCKED or HOLDOVER";
    return std::nullopt;
  }
  error.clear();
  return mapped;
}

void CounterClockMapper::tick(std::int64_t receive_monotonic_ns) noexcept {
  estimator_.tick(receive_monotonic_ns);
  status_.model = estimator_.snapshot();
  status_.hardware_link_valid =
      config_.evidence == EventTimingEvidence::same_hardware_edge &&
      (status_.model.state == SyncState::locked ||
       status_.model.state == SyncState::holdover);
  if (!status_.hardware_link_valid && status_.model.state != SyncState::locked) {
    status_.status = status_.model.status;
  }
}

CounterClockStatus CounterClockMapper::snapshot() const { return status_; }

PhaseLockResult analyze_phase_lock(
    const std::vector<std::int64_t>& reference_edges_ns,
    const std::vector<std::int64_t>& event_edges_ns,
    const PhaseLockConfig& config) {
  if (reference_edges_ns.size() < 2 || event_edges_ns.empty() ||
      !strictly_increasing(reference_edges_ns) ||
      !strictly_increasing(event_edges_ns) ||
      !std::isfinite(config.event_frequency_hz) ||
      config.event_frequency_hz <= 0.0 ||
      config.p95_residual_limit_ns < 0) {
    throw std::invalid_argument("invalid phase-lock observation set");
  }

  PhaseLockResult result;
  result.reference_intervals = reference_edges_ns.size() - 1U;
  const long double period = 1000000000.0L / config.event_frequency_hz;
  std::vector<long double> phases;
  std::size_t event_index = 0;
  while (event_index < event_edges_ns.size() &&
         event_edges_ns[event_index] < reference_edges_ns.front()) {
    ++event_index;
  }

  for (std::size_t interval = 0; interval + 1 < reference_edges_ns.size();
       ++interval) {
    const auto begin = reference_edges_ns[interval];
    const auto end = reference_edges_ns[interval + 1U];
    const auto duration = end - begin;
    const auto expected = static_cast<std::uint64_t>(
        std::llround(static_cast<long double>(duration) /
                     1000000000.0L * config.event_frequency_hz));
    result.expected_events += expected;
    std::uint64_t count = 0;
    while (event_index < event_edges_ns.size() &&
           event_edges_ns[event_index] < end) {
      const long double relative = event_edges_ns[event_index] - begin;
      long double phase = std::fmod(relative, period);
      if (phase < 0.0L) phase += period;
      phases.push_back(phase);
      ++count;
      ++event_index;
    }
    result.observed_events += count;
    if (count == expected) {
      ++result.complete_intervals;
    } else if (count < expected) {
      result.missing_events += expected - count;
    } else {
      result.extra_events += count - expected;
    }
  }

  if (phases.empty()) {
    result.status = "no event edge fell inside a reference interval";
    return result;
  }

  // Circular mean prevents a phase close to zero from being split between
  // 0 and one full event period.
  long double sine_sum = 0.0L;
  long double cosine_sum = 0.0L;
  constexpr long double kPi = 3.1415926535897932384626433832795L;
  for (const auto phase : phases) {
    const long double angle = 2.0L * kPi * phase / period;
    sine_sum += std::sin(angle);
    cosine_sum += std::cos(angle);
  }
  long double mean_angle = std::atan2(sine_sum, cosine_sum);
  if (mean_angle < 0.0L) mean_angle += 2.0L * kPi;
  const long double mean_phase = mean_angle * period / (2.0L * kPi);
  result.phase_offset_ns = static_cast<double>(mean_phase);

  std::vector<std::int64_t> absolute_residuals;
  long double sum = 0.0L;
  long double square_sum = 0.0L;
  for (const auto phase : phases) {
    long double residual = phase - mean_phase;
    if (residual > period / 2.0L) residual -= period;
    if (residual < -period / 2.0L) residual += period;
    sum += residual;
    square_sum += residual * residual;
    absolute_residuals.push_back(
        static_cast<std::int64_t>(std::llround(std::fabs(residual))));
  }
  const long double count = phases.size();
  const long double mean = sum / count;
  result.phase_residuals.samples = phases.size();
  result.phase_residuals.mean_ns = static_cast<double>(mean);
  result.phase_residuals.standard_deviation_ns = static_cast<double>(
      std::sqrt(std::max(0.0L, square_sum / count - mean * mean)));
  result.phase_residuals.p95_absolute_ns =
      percentile(absolute_residuals, 0.95);
  result.phase_residuals.p99_absolute_ns =
      percentile(absolute_residuals, 0.99);
  result.phase_residuals.maximum_absolute_ns =
      *std::max_element(absolute_residuals.begin(), absolute_residuals.end());
  result.cadence_locked = result.complete_intervals == result.reference_intervals &&
                          result.phase_residuals.p95_absolute_ns <=
                              config.p95_residual_limit_ns;
  result.hardware_phase_lock_valid =
      result.cadence_locked &&
      config.evidence == EventTimingEvidence::same_hardware_edge;
  if (result.hardware_phase_lock_valid) {
    result.status = "hardware-counter phase lock passes cadence and residual gates";
  } else if (result.cadence_locked) {
    result.status = "cadence is stable, but evidence is only software timestamps";
  } else {
    result.status = "phase lock does not pass count/residual gates";
  }
  return result;
}

}  // namespace orbvi::timesync
