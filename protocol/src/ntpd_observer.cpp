#include "orbvi_timesync/ntpd_observer.hpp"
#include "orbvi_timesync/gnss_observer.hpp"

#include <algorithm>
#include <charconv>
#include <cctype>
#include <limits>
#include <stdexcept>
#include <vector>

namespace orbvi::timesync {
namespace {

std::string_view trim(std::string_view value) noexcept {
  while (!value.empty() &&
         std::isspace(static_cast<unsigned char>(value.front())) != 0) {
    value.remove_prefix(1);
  }
  while (!value.empty() &&
         std::isspace(static_cast<unsigned char>(value.back())) != 0) {
    value.remove_suffix(1);
  }
  return value;
}

std::vector<std::string_view> words(std::string_view value) {
  std::vector<std::string_view> output;
  std::size_t position = 0;
  while (position < value.size()) {
    while (position < value.size() &&
           std::isspace(static_cast<unsigned char>(value[position])) != 0) {
      ++position;
    }
    if (position == value.size()) break;
    const auto begin = position;
    while (position < value.size() &&
           std::isspace(static_cast<unsigned char>(value[position])) == 0) {
      ++position;
    }
    output.push_back(value.substr(begin, position - begin));
  }
  return output;
}

template <typename Integer>
bool parse_integer(std::string_view text, Integer& output,
                   int base = 10) noexcept {
  if (text.empty()) return false;
  const auto parsed =
      std::from_chars(text.data(), text.data() + text.size(), output, base);
  return parsed.ec == std::errc{} &&
         parsed.ptr == text.data() + text.size();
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
  constexpr std::uint64_t sign = std::uint64_t{1} << 63U;
  const auto left_rank = static_cast<std::uint64_t>(left) ^ sign;
  const auto right_rank = static_cast<std::uint64_t>(right) ^ sign;
  return left_rank >= right_rank ? left_rank - right_rank
                                 : right_rank - left_rank;
}

}  // namespace

PpsAssertRecord parse_pps_assert(std::string_view text) noexcept {
  PpsAssertRecord result;
  text = trim(text);
  const auto dot = text.find('.');
  const auto hash = text.find('#');
  if (dot == std::string_view::npos || hash == std::string_view::npos ||
      dot == 0 || hash <= dot + 1U || hash + 1U >= text.size() ||
      text.find('.', dot + 1U) != std::string_view::npos ||
      text.find('#', hash + 1U) != std::string_view::npos) {
    result.error = "PPS assert must be seconds.nanoseconds#sequence";
    return result;
  }
  const auto nanoseconds_text = text.substr(dot + 1U, hash - dot - 1U);
  if (nanoseconds_text.size() != 9U) {
    result.error = "PPS assert nanoseconds must contain nine digits";
    return result;
  }
  std::int64_t seconds = 0;
  std::uint32_t nanoseconds = 0;
  if (!parse_integer(text.substr(0, dot), seconds) ||
      !parse_integer(nanoseconds_text, nanoseconds) ||
      !parse_integer(text.substr(hash + 1U), result.sequence) ||
      seconds < 0 || nanoseconds >= 1000000000U ||
      seconds > std::numeric_limits<std::int64_t>::max() / 1000000000LL) {
    result.error = "PPS assert contains an invalid numeric field";
    return result;
  }
  result.realtime_ns = seconds * 1000000000LL + nanoseconds;
  if (result.realtime_ns <= 0 || result.sequence == 0) {
    result.error = "no PPS assertion has been captured";
    return result;
  }
  result.valid = true;
  return result;
}

NtpqStatus parse_ntpq_status(std::string_view peers,
                            std::string_view system_variables,
                            std::string_view refid) noexcept {
  NtpqStatus result;
  bool gps_peer_present = false;
  std::size_t line_begin = 0;
  while (line_begin <= peers.size()) {
    const auto line_end = peers.find('\n', line_begin);
    auto line = trim(peers.substr(
        line_begin, line_end == std::string_view::npos
                        ? std::string_view::npos
                        : line_end - line_begin));
    char selection = ' ';
    if (!line.empty() && (line.front() == '*' || line.front() == '+' ||
                          line.front() == '-' || line.front() == 'x' ||
                          line.front() == 'o' || line.front() == '#')) {
      selection = line.front();
      line.remove_prefix(1);
      line = trim(line);
    }
    const auto fields = words(line);
    if (fields.size() >= 10U && fields[0] == "127.127.20.0" &&
        fields[1] == refid) {
      int peer_stratum = 0;
      unsigned reach = 0;
      if (parse_integer(fields[2], peer_stratum) &&
          parse_integer(fields[6], reach, 8)) {
        gps_peer_present = true;
        result.peer_stratum = peer_stratum;
        result.peer_reach = reach;
        result.gps_peer_selected = (selection == '*' || selection == 'o') && reach != 0;
      }
    }
    if (line_end == std::string_view::npos) break;
    line_begin = line_end + 1U;
  }

  const auto stratum_position = system_variables.find("stratum=");
  bool have_system_stratum = false;
  if (stratum_position != std::string_view::npos) {
    const auto begin = stratum_position + 8U;
    auto end = begin;
    while (end < system_variables.size() &&
           system_variables[end] >= '0' && system_variables[end] <= '9') {
      ++end;
    }
    have_system_stratum =
        parse_integer(system_variables.substr(begin, end - begin),
                      result.system_stratum);
  }
  const bool leap_ok = system_variables.find("leap_none") !=
                       std::string_view::npos;
  const bool sync_known =
      system_variables.find("sync_") != std::string_view::npos &&
      system_variables.find("sync_unspec") == std::string_view::npos;
  result.system_synchronized = leap_ok && sync_known && have_system_stratum &&
                               result.system_stratum > 0 &&
                               result.system_stratum < 16;
  result.query_valid = gps_peer_present && have_system_stratum &&
                       system_variables.find("status=") !=
                           std::string_view::npos;
  result.locked = result.query_valid && result.gps_peer_selected &&
                  result.system_synchronized;
  if (!result.query_valid) {
    result.status = "ntpq output is missing the exact GPS peer/system status";
  } else if (!result.gps_peer_selected) {
    result.status = "GPS refclock is not selected or has zero reach";
  } else if (!result.system_synchronized) {
    result.status = "ntpd reports leap alarm, unspecified sync, or stratum 16";
  } else {
    result.status = "ntpd selected the GPS refclock and reports synchronization";
  }
  return result;
}

bool FreshPpsEvidence::observe(const PpsAssertRecord& pps,
                               std::int64_t monotonic_ns,
                               std::int64_t realtime_ns) noexcept {
  if (!pps.valid || monotonic_ns <= 0 || maximum_age_ns_ <= 0 ||
      pps.realtime_ns > realtime_ns ||
      signed_distance(realtime_ns, pps.realtime_ns) >
          static_cast<std::uint64_t>(maximum_age_ns_)) {
    sequence_ = 0; advancing_ = false; return false;
  }
  if (sequence_ == 0 || pps.sequence < sequence_ ||
      pps.realtime_ns < assertion_ns_ || monotonic_ns < advanced_at_ns_) {
    sequence_ = pps.sequence; assertion_ns_ = pps.realtime_ns;
    advanced_at_ns_ = monotonic_ns; advancing_ = false; return false;
  }
  if (pps.sequence > sequence_ && pps.realtime_ns > assertion_ns_) {
    sequence_ = pps.sequence; assertion_ns_ = pps.realtime_ns;
    advanced_at_ns_ = monotonic_ns; advancing_ = true;
  } else if (pps.sequence != sequence_ || pps.realtime_ns != assertion_ns_) {
    sequence_ = 0; advancing_ = false; return false;
  }
  return advancing_ && monotonic_ns - advanced_at_ns_ <= maximum_age_ns_;
}

NmeaRmcResult parse_ntpq_rmc(std::string_view variables) noexcept {
  const auto begin = variables.find('$');
  if (begin != std::string_view::npos) {
    const auto star = variables.find('*', begin);
    if (star != std::string_view::npos && star + 2 < variables.size()) {
      return parse_nmea_rmc(variables.substr(begin, star + 3 - begin));
    }
  }
  return {};
}

bool FreshNmeaEvidence::observe(std::string_view variables,
                                std::int64_t monotonic_ns,
                                std::int64_t realtime_ns) noexcept {
  const auto rmc = parse_ntpq_rmc(variables);
  PpsAssertRecord record;
  record.valid = rmc.syntax_valid && rmc.fix_valid && rmc.utc_seconds > 0;
  record.sequence = static_cast<std::uint64_t>(rmc.utc_seconds);
  record.realtime_ns = rmc.utc_seconds * 1000000000LL + rmc.fractional_nanoseconds;
  return freshness_.observe(record, monotonic_ns, realtime_ns);
}

NtpdClockObserver::NtpdClockObserver(NtpdObserverConfig config)
    : config_(config),
      estimator_(ClockDomain::board_monotonic, ClockDomain::gnss_utc,
                 config.estimator) {
  if (config.capture_uncertainty_ns < 0 ||
      config.maximum_cross_clock_step_ns <= 0 ||
      config.base_session_id == 0) {
    throw std::invalid_argument("invalid ntpd observer configuration");
  }
  status_.trusted_utc_source = config_.trusted_utc_source;
  status_.status = "waiting for ntpd lock and an advancing PPS assertion";
  status_.model = estimator_.snapshot();
}

std::uint64_t NtpdClockObserver::next_session_id() noexcept {
  std::uint64_t result = config_.base_session_id + session_generation_;
  if (result < config_.base_session_id || result == 0) {
    result = config_.base_session_id ^ (session_generation_ | 1U);
    if (result == 0) result = 1;
  }
  ++session_generation_;
  return result;
}

void NtpdClockObserver::invalidate(
    const char* reason, std::int64_t receive_monotonic_ns) noexcept {
  estimator_.reset(next_session_id(), receive_monotonic_ns);
  status_.active_session_id = 0;
  status_.state = SyncState::invalid;
  status_.model = estimator_.snapshot();
  status_.status = reason;
}

void NtpdClockObserver::update_ntp_status(
    const NtpqStatus& status,
    std::int64_t receive_monotonic_ns) noexcept {
  status_.ntp = status;
  if (!status.locked) {
    if (ntp_was_locked_ || status_.active_session_id != 0) {
      invalidate("ntpd lost its selected GPS synchronization",
                 receive_monotonic_ns);
    } else {
      status_.state = SyncState::unsynced;
      status_.status = status.status;
    }
    ntp_was_locked_ = false;
    return;
  }
  if (!ntp_was_locked_) {
    status_.status = "ntpd lock acquired; waiting for PPS observations";
    status_.state = SyncState::acquiring;
  }
  ntp_was_locked_ = true;
}

NtpdObserverUpdate NtpdClockObserver::on_pps(
    const PpsAssertRecord& pps, std::int64_t receive_monotonic_ns,
    std::int64_t realtime_minus_monotonic_ns,
    std::int64_t cross_timestamp_uncertainty_ns) noexcept {
  NtpdObserverUpdate update;
  ++status_.pps_samples;
  if (!pps.valid || receive_monotonic_ns <= 0 ||
      cross_timestamp_uncertainty_ns < 0) {
    ++status_.rejected_samples;
    update.error = pps.error.empty() ? "invalid PPS/cross-clock sample"
                                     : pps.error;
    status_.status = update.error;
    update.status = status_;
    return update;
  }
  if (previous_pps_sequence_ != 0 &&
      pps.sequence <= previous_pps_sequence_) {
    ++status_.rejected_samples;
    update.error = "PPS sequence repeated or regressed";
    status_.status = update.error;
    update.status = status_;
    return update;
  }
  if (previous_pps_sequence_ != 0 &&
      pps.sequence != previous_pps_sequence_ + 1U) {
    ++status_.sequence_gaps;
    invalidate("PPS sequence gap; acquiring a new session",
               receive_monotonic_ns);
  }
  previous_pps_sequence_ = pps.sequence;

  if (have_cross_offset_ &&
      signed_distance(realtime_minus_monotonic_ns,
                      previous_cross_offset_ns_) >
          static_cast<std::uint64_t>(config_.maximum_cross_clock_step_ns)) {
    ++status_.cross_clock_steps;
    ++status_.rejected_samples;
    previous_cross_offset_ns_ = realtime_minus_monotonic_ns;
    invalidate("realtime-to-monotonic offset jumped; new session required",
               receive_monotonic_ns);
    update.error = status_.status;
    update.status = status_;
    return update;
  }
  previous_cross_offset_ns_ = realtime_minus_monotonic_ns;
  have_cross_offset_ = true;

  if (!status_.ntp.locked || !ntp_was_locked_) {
    update.error = "ntpd is not locked to the exact GPS refclock";
    status_.state = SyncState::unsynced;
    status_.status = update.error;
    update.status = status_;
    return update;
  }

  std::int64_t local_time_ns = 0;
  std::int64_t uncertainty_ns = 0;
  if (!checked_subtract(pps.realtime_ns, realtime_minus_monotonic_ns,
                        local_time_ns) ||
      local_time_ns <= 0 ||
      !checked_add(cross_timestamp_uncertainty_ns,
                   config_.capture_uncertainty_ns, uncertainty_ns)) {
    ++status_.rejected_samples;
    update.error = "PPS monotonic conversion or uncertainty overflowed";
    status_.status = update.error;
    update.status = status_;
    return update;
  }
  if (status_.active_session_id == 0) {
    status_.active_session_id = next_session_id();
    estimator_.reset(status_.active_session_id, receive_monotonic_ns);
  }

  Observation observation;
  observation.sensor_time_ns = local_time_ns;
  observation.global_time_ns = pps.realtime_ns;
  observation.receive_monotonic_ns = receive_monotonic_ns;
  observation.uncertainty_ns = uncertainty_ns;
  observation.sequence = pps.sequence;
  observation.session_id = status_.active_session_id;
  observation.global_time_is_absolute = config_.trusted_utc_source;
  std::string error;
  if (!estimator_.observe(observation, error)) {
    ++status_.rejected_samples;
    update.error = error;
    status_.status = error;
  } else {
    update.accepted = true;
    update.observation = observation;
    ++status_.emitted_observations;
    status_.status = config_.trusted_utc_source
                         ? "trusted ntpd/PPS observation emitted"
                         : "untrusted ntpd/PPS observation emitted";
  }
  status_.model = estimator_.snapshot();
  status_.state = status_.model.state;
  update.status = status_;
  return update;
}

void NtpdClockObserver::tick(
    std::int64_t receive_monotonic_ns) noexcept {
  estimator_.tick(receive_monotonic_ns);
  status_.model = estimator_.snapshot();
  if (status_.active_session_id != 0) {
    status_.state = status_.model.state;
    if (status_.state == SyncState::holdover) {
      status_.status = "PPS observations in bounded HOLDOVER";
    } else if (status_.state == SyncState::invalid) {
      status_.status = "PPS observations expired or model invalid";
      status_.active_session_id = 0;
    }
  }
}

NtpdObserverStatus NtpdClockObserver::snapshot() const { return status_; }

}  // namespace orbvi::timesync
