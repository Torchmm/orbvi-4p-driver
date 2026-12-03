#include "orbvi_timesync/gnss_observer.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cctype>
#include <limits>
#include <stdexcept>
#include <vector>

namespace orbvi::timesync {
namespace {

bool decimal_digit(char value) noexcept {
  return value >= '0' && value <= '9';
}

int decimal_pair(std::string_view value, std::size_t offset) noexcept {
  if (offset + 1U >= value.size() || !decimal_digit(value[offset]) ||
      !decimal_digit(value[offset + 1U])) {
    return -1;
  }
  return (value[offset] - '0') * 10 + (value[offset + 1U] - '0');
}

int hexadecimal(char value) noexcept {
  if (value >= '0' && value <= '9') return value - '0';
  if (value >= 'A' && value <= 'F') return value - 'A' + 10;
  if (value >= 'a' && value <= 'f') return value - 'a' + 10;
  return -1;
}

bool leap_year(int year) noexcept {
  return year % 4 == 0 && (year % 100 != 0 || year % 400 == 0);
}

int days_in_month(int year, int month) noexcept {
  constexpr std::array<int, 12> days =
      {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  if (month < 1 || month > 12) return 0;
  return days[static_cast<std::size_t>(month - 1)] +
         (month == 2 && leap_year(year) ? 1 : 0);
}

// Howard Hinnant's civil-date algorithm, shifted to the Unix epoch.
std::int64_t days_from_civil(int year, unsigned month, unsigned day) noexcept {
  year -= month <= 2U;
  const std::int64_t era = (year >= 0 ? year : year - 399) / 400;
  const auto year_of_era = static_cast<unsigned>(year - era * 400);
  const auto day_of_year =
      (153U * (month > 2U ? month - 3U : month + 9U) + 2U) / 5U +
      day - 1U;
  const auto day_of_era = year_of_era * 365U + year_of_era / 4U -
                          year_of_era / 100U + day_of_year;
  return era * 146097 + static_cast<std::int64_t>(day_of_era) - 719468;
}

std::vector<std::string_view> split_fields(std::string_view payload) {
  std::vector<std::string_view> result;
  std::size_t start = 0;
  while (start <= payload.size()) {
    const auto comma = payload.find(',', start);
    if (comma == std::string_view::npos) {
      result.push_back(payload.substr(start));
      break;
    }
    result.push_back(payload.substr(start, comma - start));
    start = comma + 1U;
  }
  return result;
}

bool checked_add(std::int64_t left, std::int64_t right,
                 std::int64_t& output) noexcept {
  if ((right > 0 && left > std::numeric_limits<std::int64_t>::max() - right) ||
      (right < 0 && left < std::numeric_limits<std::int64_t>::min() - right)) {
    return false;
  }
  output = left + right;
  return true;
}

bool checked_subtract(std::int64_t left, std::int64_t right,
                      std::int64_t& output) noexcept {
  if ((right > 0 && left < std::numeric_limits<std::int64_t>::min() + right) ||
      (right < 0 && left > std::numeric_limits<std::int64_t>::max() + right)) {
    return false;
  }
  output = left - right;
  return true;
}

std::uint64_t signed_distance(std::int64_t left,
                              std::int64_t right) noexcept {
  constexpr std::uint64_t sign_bit = std::uint64_t{1} << 63U;
  const auto left_rank = static_cast<std::uint64_t>(left) ^ sign_bit;
  const auto right_rank = static_cast<std::uint64_t>(right) ^ sign_bit;
  return left_rank >= right_rank ? left_rank - right_rank
                                 : right_rank - left_rank;
}

}  // namespace

NmeaRmcResult parse_nmea_rmc(std::string_view sentence) noexcept {
  NmeaRmcResult result;
  while (!sentence.empty() &&
         (sentence.back() == '\r' || sentence.back() == '\n')) {
    sentence.remove_suffix(1);
  }
  if (sentence.size() < 10U || sentence.front() != '$') {
    result.error = "RMC sentence must begin with '$'";
    return result;
  }
  const auto star = sentence.rfind('*');
  if (star == std::string_view::npos || star + 3U != sentence.size()) {
    result.error = "RMC sentence needs an exact two-digit checksum";
    return result;
  }
  const int checksum_high = hexadecimal(sentence[star + 1U]);
  const int checksum_low = hexadecimal(sentence[star + 2U]);
  if (checksum_high < 0 || checksum_low < 0) {
    result.error = "RMC checksum is not hexadecimal";
    return result;
  }
  unsigned checksum = 0;
  for (std::size_t index = 1; index < star; ++index) {
    checksum ^= static_cast<unsigned char>(sentence[index]);
  }
  if (checksum != static_cast<unsigned>((checksum_high << 4) | checksum_low)) {
    result.error = "RMC checksum mismatch";
    return result;
  }

  const auto fields = split_fields(sentence.substr(1U, star - 1U));
  if (fields.size() < 10U || fields[0].size() != 5U ||
      fields[0].substr(2U) != "RMC") {
    result.error = "sentence is not a supported talker RMC record";
    return result;
  }
  result.sentence_type.assign(fields[0]);

  const auto time = fields[1];
  if (time.size() < 6U || (time.size() > 6U && time[6] != '.')) {
    result.error = "RMC UTC time must be hhmmss[.fraction]";
    return result;
  }
  const int hour = decimal_pair(time, 0);
  const int minute = decimal_pair(time, 2);
  const int second = decimal_pair(time, 4);
  if (hour < 0 || hour > 23 || minute < 0 || minute > 59 || second < 0 ||
      second > 59) {
    result.error = "RMC UTC time is outside its valid range";
    return result;
  }
  if (time.size() > 6U) {
    const auto fraction = time.substr(7U);
    if (fraction.empty() || fraction.size() > 9U ||
        !std::all_of(fraction.begin(), fraction.end(), decimal_digit)) {
      result.error = "RMC fractional second is invalid";
      return result;
    }
    std::uint32_t nanoseconds = 0;
    for (char digit : fraction) {
      nanoseconds = nanoseconds * 10U + static_cast<unsigned>(digit - '0');
    }
    for (std::size_t index = fraction.size(); index < 9U; ++index) {
      nanoseconds *= 10U;
    }
    result.fractional_nanoseconds = nanoseconds;
  }

  const auto date = fields[9];
  if (date.size() != 6U) {
    result.error = "RMC date must be ddmmyy";
    return result;
  }
  const int day = decimal_pair(date, 0);
  const int month = decimal_pair(date, 2);
  const int two_digit_year = decimal_pair(date, 4);
  const int year = two_digit_year >= 80 ? 1900 + two_digit_year
                                        : 2000 + two_digit_year;
  if (day < 1 || month < 1 || month > 12 ||
      day > days_in_month(year, month)) {
    result.error = "RMC date is outside its valid range";
    return result;
  }
  const auto days = days_from_civil(year, static_cast<unsigned>(month),
                                    static_cast<unsigned>(day));
  constexpr std::int64_t seconds_per_day = 86400;
  if (days > std::numeric_limits<std::int64_t>::max() / seconds_per_day ||
      days < std::numeric_limits<std::int64_t>::min() / seconds_per_day) {
    result.error = "RMC date overflows Unix seconds";
    return result;
  }
  result.utc_seconds = days * seconds_per_day + hour * 3600 + minute * 60 +
                       second;
  if (result.utc_seconds <= 0) {
    result.error = "RMC date precedes the supported Unix epoch";
    return result;
  }

  if (fields[2].size() != 1U ||
      (fields[2][0] != 'A' && fields[2][0] != 'V')) {
    result.error = "RMC fix status is invalid";
    return result;
  }
  if (fields.size() > 12U && !fields[12].empty()) {
    if (fields[12].size() != 1U) {
      result.error = "RMC mode field is invalid";
      return result;
    }
    result.mode = fields[12][0];
  }
  result.syntax_valid = true;
  result.fix_valid = fields[2][0] == 'A' && result.mode != 'N';
  if (!result.fix_valid) result.error = "RMC reports no valid navigation fix";
  return result;
}

GnssClockObserver::GnssClockObserver(GnssObserverConfig config)
    : config_(config),
      pairer_(config.pairer),
      estimator_(ClockDomain::board_monotonic, ClockDomain::gnss_utc,
                 config.estimator) {
  if (config.rmc_utc_second_offset < -1 ||
      config.rmc_utc_second_offset > 1 ||
      config.pps_capture_uncertainty_ns < 0 ||
      config.maximum_cross_clock_step_ns <= 0 ||
      config.base_session_id == 0) {
    throw std::invalid_argument("invalid GNSS observer configuration");
  }
  status_.trusted_utc_source = config_.trusted_utc_source;
  status_.status = "waiting for PPS and valid RMC";
  status_.model = estimator_.snapshot();
}

void GnssClockObserver::reset(std::uint64_t base_session_id,
                              std::int64_t receive_monotonic_ns) noexcept {
  if (base_session_id == 0) base_session_id = 1;
  config_.base_session_id = base_session_id;
  pairer_.reset();
  session_generation_ = 0;
  latest_pps_sequence_ = 0;
  latest_pps_uncertainty_ns_ = 0;
  previous_cross_offset_ns_ = 0;
  have_cross_offset_ = false;
  pairer_was_locked_ = false;
  const auto rejected = status_.rejected_events;
  const auto steps = status_.cross_clock_steps;
  status_ = {};
  status_.rejected_events = rejected;
  status_.cross_clock_steps = steps;
  status_.trusted_utc_source = config_.trusted_utc_source;
  status_.status = "observer reset; waiting for PPS and valid RMC";
  estimator_.reset(base_session_id, receive_monotonic_ns);
  status_.model = estimator_.snapshot();
}

std::uint64_t GnssClockObserver::next_session_id() noexcept {
  std::uint64_t result = config_.base_session_id + session_generation_;
  if (result < config_.base_session_id || result == 0) {
    result = config_.base_session_id ^ (session_generation_ | 1U);
    if (result == 0) result = 1;
  }
  ++session_generation_;
  return result;
}

void GnssClockObserver::invalidate_pairing(
    const char* reason, std::int64_t receive_monotonic_ns) noexcept {
  pairer_.reset();
  pairer_was_locked_ = false;
  latest_pps_sequence_ = 0;
  latest_pps_uncertainty_ns_ = 0;
  const auto session = next_session_id();
  estimator_.reset(session, receive_monotonic_ns);
  status_.active_session_id = 0;
  status_.pairing_state = SyncState::invalid;
  status_.model = estimator_.snapshot();
  status_.status = reason;
}

GnssObserverUpdate GnssClockObserver::on_pps(
    const PpsKernelSample& sample) noexcept {
  ++status_.pps_samples;
  if (sample.sequence == 0 || sample.assert_realtime_ns <= 0 ||
      sample.fetch_monotonic_ns <= 0 ||
      sample.cross_timestamp_uncertainty_ns < 0) {
    ++status_.rejected_events;
    return finish(std::nullopt, sample.fetch_monotonic_ns, false,
                  "invalid LinuxPPS/cross-timestamp sample");
  }
  if (have_cross_offset_) {
    const auto difference = signed_distance(
        sample.realtime_minus_monotonic_ns, previous_cross_offset_ns_);
    if (difference >
        static_cast<std::uint64_t>(config_.maximum_cross_clock_step_ns)) {
      ++status_.rejected_events;
      ++status_.cross_clock_steps;
      previous_cross_offset_ns_ = sample.realtime_minus_monotonic_ns;
      invalidate_pairing("realtime-to-monotonic offset jumped; new session required",
                         sample.fetch_monotonic_ns);
      GnssObserverUpdate update;
      update.accepted = false;
      update.error = status_.status;
      update.status = status_;
      return update;
    }
  }
  previous_cross_offset_ns_ = sample.realtime_minus_monotonic_ns;
  have_cross_offset_ = true;

  std::int64_t local_time_ns = 0;
  if (!checked_subtract(sample.assert_realtime_ns,
                        sample.realtime_minus_monotonic_ns, local_time_ns) ||
      local_time_ns <= 0) {
    ++status_.rejected_events;
    return finish(std::nullopt, sample.fetch_monotonic_ns, false,
                  "PPS assert cannot be converted to board monotonic time");
  }
  if (!checked_add(sample.cross_timestamp_uncertainty_ns,
                   config_.pps_capture_uncertainty_ns,
                   latest_pps_uncertainty_ns_)) {
    ++status_.rejected_events;
    return finish(std::nullopt, sample.fetch_monotonic_ns, false,
                  "PPS uncertainty overflows int64");
  }
  latest_pps_sequence_ = sample.sequence;
  const auto association = pairer_.on_pps(
      {sample.sequence, local_time_ns, sample.fetch_monotonic_ns});
  return finish(association, sample.fetch_monotonic_ns, true, {});
}

GnssObserverUpdate GnssClockObserver::on_rmc(
    std::string_view sentence, std::int64_t receive_monotonic_ns) noexcept {
  ++status_.rmc_sentences;
  const auto parsed = parse_nmea_rmc(sentence);
  std::int64_t adjusted_seconds = parsed.utc_seconds;
  if (parsed.syntax_valid &&
      !checked_add(parsed.utc_seconds, config_.rmc_utc_second_offset,
                   adjusted_seconds)) {
    ++status_.rejected_events;
    return finish(std::nullopt, receive_monotonic_ns, false,
                  "RMC UTC second adjustment overflows int64");
  }
  const bool valid = parsed.syntax_valid && parsed.fix_valid &&
                     parsed.fractional_nanoseconds == 0;
  const auto association = pairer_.on_time_message(
      {adjusted_seconds, receive_monotonic_ns, valid,
       valid && config_.trusted_utc_source});
  if (!valid) ++status_.rejected_events;
  const std::string error =
      valid ? std::string{}
            : (parsed.syntax_valid && parsed.fix_valid
                   ? "RMC time is not aligned to an integer UTC second"
                   : parsed.error);
  return finish(association, receive_monotonic_ns, valid, error);
}

GnssObserverUpdate GnssClockObserver::finish(
    const std::optional<PpsAssociation>& association,
    std::int64_t receive_monotonic_ns, bool event_accepted,
    std::string error) noexcept {
  GnssObserverUpdate update;
  update.accepted = event_accepted;
  update.error = std::move(error);
  status_.pairing_state = pairer_.state();
  if (!association) {
    if (status_.pairing_state != SyncState::locked) pairer_was_locked_ = false;
    status_.model = estimator_.snapshot();
    if (!update.error.empty()) status_.status = update.error;
    else status_.status = "collecting PPS/RMC associations";
    update.status = status_;
    return update;
  }

  status_.latest_pairing_latency_ns = association->pairing_latency_ns;
  if (association->state != SyncState::locked) {
    pairer_was_locked_ = false;
    status_.status = "PPS/RMC association is still acquiring";
    status_.model = estimator_.snapshot();
    update.status = status_;
    return update;
  }
  if (!pairer_was_locked_) {
    const auto session = next_session_id();
    estimator_.reset(session, receive_monotonic_ns);
    status_.active_session_id = session;
    pairer_was_locked_ = true;
  }
  if (association->sequence != latest_pps_sequence_) {
    ++status_.rejected_events;
    update.accepted = false;
    update.error = "PPS uncertainty no longer matches paired sequence";
    status_.status = update.error;
    status_.model = estimator_.snapshot();
    update.status = status_;
    return update;
  }

  Observation observation;
  observation.sensor_time_ns = association->local_time_ns;
  observation.global_time_ns = association->global_time_ns;
  observation.receive_monotonic_ns = receive_monotonic_ns;
  observation.uncertainty_ns = latest_pps_uncertainty_ns_;
  observation.sequence = association->sequence;
  observation.session_id = status_.active_session_id;
  observation.global_time_is_absolute = association->absolute_time_valid;
  std::string estimator_error;
  if (!estimator_.observe(observation, estimator_error)) {
    ++status_.rejected_events;
    update.accepted = false;
    update.error = estimator_error;
    status_.status = estimator_error;
  } else {
    ++status_.emitted_observations;
    update.observation = observation;
    status_.status = observation.global_time_is_absolute
                         ? "trusted PPS/RMC observation emitted"
                         : "untrusted/relative PPS/RMC observation emitted";
  }
  status_.model = estimator_.snapshot();
  update.status = status_;
  return update;
}

void GnssClockObserver::tick(std::int64_t receive_monotonic_ns) noexcept {
  pairer_.tick(receive_monotonic_ns);
  estimator_.tick(receive_monotonic_ns);
  status_.pairing_state = pairer_.state();
  status_.model = estimator_.snapshot();
  if (status_.pairing_state != SyncState::locked) pairer_was_locked_ = false;
  if (status_.pairing_state == SyncState::holdover) {
    status_.status = "PPS/RMC association in HOLDOVER";
  } else if (status_.pairing_state == SyncState::invalid) {
    status_.status = "PPS/RMC association expired or invalid";
  }
}

GnssObserverStatus GnssClockObserver::snapshot() const { return status_; }

}  // namespace orbvi::timesync
