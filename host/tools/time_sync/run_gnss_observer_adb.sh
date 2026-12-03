#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(cd -- "${script_dir}/../../.." && pwd)"

serial=""
observer_mode="ntpd"
remote_binary=""
pps_device="/dev/pps1"
uart_device="/dev/ttyS1"
pps_assert_sysfs="/sys/class/pps/pps1/assert"
baud=""
rmc_offset=""
capture_uncertainty_ns=""
expected_sha256=""
observation_topic="/orbvi/clock_sync/observation"
reconnect_delay_seconds=5
trusted_source=0
run_once=0
dry_run=0
stop_requested=0
pending_remote_pid_file=""

usage() {
  cat <<'EOF'
Usage: run_gnss_observer_adb.sh [options]

Automatically supervises this independent path over the existing ADB USB
function without changing X5US, FunctionFS or the r2 data service:

  board orbvi_gnss_observer stdout -> adb exec-out -> ROS ClockObservation

Required:
  --pps-capture-uncertainty-ns N

Observer mode:
  --observer-mode direct|ntpd     default ntpd (coexists with vendor service)
  direct requires --baud and --rmc-utc-second-offset and owns UART/PPS
  ntpd reads vendor ntpd state/PPS sysfs and opens neither character device

Device selection and paths:
  --serial SERIAL                 required when more than one ADB device exists
  --remote-binary ABS_PATH        mode-specific default under /data/local/tmp
  --pps-device ABS_PATH           default /dev/pps1
  --uart-device ABS_PATH          default /dev/ttyS1
  --pps-assert-sysfs ABS_PATH      default /sys/class/pps/pps1/assert
  --expected-sha256 HEX           verify staged binary before every run

Trust and operation:
  --trusted-source                assert that UTC/PPS semantics were verified
  --observation-topic TOPIC       default /orbvi/clock_sync/observation
  --reconnect-delay-seconds N     default 5
  --once                          do not reconnect after either process exits
  --dry-run                       validate and print commands; contact no device
  --help

The default is deliberately untrusted. Without --trusted-source, the ROS
absolute-time gate remains closed even if the affine model locks. This script
never stops ntpd, changes a clock, deploys a file or opens a board device
itself. Prefer `--observer-mode ntpd` with the official vendor service; direct
mode will refuse an occupied UART.
EOF
}

die() {
  echo "run_gnss_observer_adb: $*" >&2
  exit 2
}

require_value() {
  [[ "$#" -ge 2 ]] || die "missing value for $1"
}

safe_absolute_path() {
  local value="$1"
  [[ "${value}" =~ ^/[A-Za-z0-9._/-]+$ ]] || return 1
  [[ "/${value#/}" != *"/../"* && "/${value#/}" != */.. ]] || return 1
}

print_command() {
  printf '  '
  printf '%q ' "$@"
  printf '\n'
}

while [[ "$#" -gt 0 ]]; do
  case "$1" in
    --serial)
      require_value "$@"; serial="$2"; shift 2 ;;
    --observer-mode)
      require_value "$@"; observer_mode="$2"; shift 2 ;;
    --remote-binary)
      require_value "$@"; remote_binary="$2"; shift 2 ;;
    --pps-device)
      require_value "$@"; pps_device="$2"; shift 2 ;;
    --uart-device)
      require_value "$@"; uart_device="$2"; shift 2 ;;
    --pps-assert-sysfs)
      require_value "$@"; pps_assert_sysfs="$2"; shift 2 ;;
    --baud)
      require_value "$@"; baud="$2"; shift 2 ;;
    --rmc-utc-second-offset)
      require_value "$@"; rmc_offset="$2"; shift 2 ;;
    --pps-capture-uncertainty-ns)
      require_value "$@"; capture_uncertainty_ns="$2"; shift 2 ;;
    --expected-sha256)
      require_value "$@"; expected_sha256="${2,,}"; shift 2 ;;
    --observation-topic)
      require_value "$@"; observation_topic="$2"; shift 2 ;;
    --reconnect-delay-seconds)
      require_value "$@"; reconnect_delay_seconds="$2"; shift 2 ;;
    --trusted-source)
      trusted_source=1; shift ;;
    --once)
      run_once=1; shift ;;
    --dry-run)
      dry_run=1; shift ;;
    --help)
      usage; exit 0 ;;
    *)
      die "unknown option: $1" ;;
  esac
done

case "${observer_mode}" in
  direct|ntpd) ;;
  *) die "--observer-mode must be direct or ntpd" ;;
esac
if [[ "${observer_mode}" == "direct" ]]; then
  case "${baud}" in
    4800|9600|19200|38400|57600|115200) ;;
    *) die "direct mode requires a supported --baud" ;;
  esac
  [[ "${rmc_offset}" == "-1" || "${rmc_offset}" == "0" ||
     "${rmc_offset}" == "1" ]] ||
    die "direct mode requires --rmc-utc-second-offset -1, 0 or 1"
elif [[ -n "${baud}" || -n "${rmc_offset}" ]]; then
  die "--baud/--rmc-utc-second-offset are direct-mode only"
fi
[[ "${capture_uncertainty_ns}" =~ ^[0-9]+$ ]] ||
  die "--pps-capture-uncertainty-ns must be a nonnegative integer"
if [[ "${trusted_source}" -eq 1 && "${capture_uncertainty_ns}" == "0" ]]; then
  die "trusted mode requires a nonzero calibrated capture uncertainty"
fi
[[ "${reconnect_delay_seconds}" =~ ^[0-9]+$ ]] ||
  die "--reconnect-delay-seconds must be an integer"
(( reconnect_delay_seconds >= 1 && reconnect_delay_seconds <= 3600 )) ||
  die "--reconnect-delay-seconds must be in [1, 3600]"
if [[ -z "${remote_binary}" ]]; then
  if [[ "${observer_mode}" == "ntpd" ]]; then
    remote_binary="/data/local/tmp/orbvi-ntpd-observer-ts02-session-v2"
  else
    remote_binary="/data/local/tmp/orbvi-gnss-observer-ts02-session-v2"
  fi
fi
safe_absolute_path "${remote_binary}" || die "unsafe remote binary path"
if [[ "${observer_mode}" == "direct" ]]; then
  safe_absolute_path "${pps_device}" || die "unsafe PPS device path"
  safe_absolute_path "${uart_device}" || die "unsafe UART device path"
else
  safe_absolute_path "${pps_assert_sysfs}" || die "unsafe PPS assert path"
fi
[[ "${observation_topic}" =~ ^/[A-Za-z0-9_/-]+$ ]] ||
  die "invalid absolute ROS observation topic"
if [[ -n "${serial}" && ! "${serial}" =~ ^[A-Za-z0-9._:-]+$ ]]; then
  die "ADB serial contains unsupported characters"
fi
if [[ -n "${expected_sha256}" &&
      ! "${expected_sha256}" =~ ^[0-9a-f]{64}$ ]]; then
  die "--expected-sha256 must contain exactly 64 hexadecimal characters"
fi
if [[ "${trusted_source}" -eq 1 && -z "${expected_sha256}" ]]; then
  die "trusted mode requires --expected-sha256 for the board observer"
fi

if [[ "${observer_mode}" == "direct" ]]; then
  observer_arguments=(
    "${remote_binary}"
    --pps "${pps_device}"
    --uart "${uart_device}"
    --baud "${baud}"
    --rmc-utc-second-offset "${rmc_offset}"
    --pps-capture-uncertainty-ns "${capture_uncertainty_ns}"
  )
else
  observer_arguments=(
    "${remote_binary}"
    --pps-assert "${pps_assert_sysfs}"
    --capture-uncertainty-ns "${capture_uncertainty_ns}"
  )
fi
if [[ "${trusted_source}" -eq 1 ]]; then
  observer_arguments+=(--trusted-source)
fi
bridge_arguments=(
  ros2 run orbvi_time_sync orbvi_clock_observation_bridge
  --ros-args
  -p "observation_topic:=${observation_topic}"
  -p eof_is_error:=true
  -p require_observation_on_eof:=true
  -p forward_diagnostics:=true
)

pid_file_for_iteration() {
  local iteration="$1"
  printf '/data/local/tmp/orbvi-timesync-%s-%s-%s.pid' \
    "${observer_mode}" "$$" "${iteration}"
}

if [[ "${dry_run}" -eq 1 ]]; then
  [[ -n "${serial}" ]] || serial="<EXACT_ADB_SERIAL>"
  dry_run_pid_file="$(pid_file_for_iteration 1)"
  echo "DRY_RUN_ONLY_NO_DEVICE_CONTACT"
  print_command adb -s "${serial}" exec-out "${observer_arguments[@]}" \
    --pid-file "${dry_run_pid_file}"
  print_command "${bridge_arguments[@]}"
  echo "trust=$([[ "${trusted_source}" -eq 1 ]] && echo trusted || echo untrusted)"
  echo "reconnect=$([[ "${run_once}" -eq 1 ]] && echo disabled || echo enabled)"
  exit 0
fi

command -v adb >/dev/null 2>&1 || die "adb is not installed"
ros_environment_ready() {
  command -v ros2 >/dev/null 2>&1 &&
    ros2 pkg prefix orbvi_time_sync >/dev/null 2>&1
}
if ! ros_environment_ready; then
  if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
    die "ROS 2 Jazzy setup is missing: /opt/ros/jazzy/setup.bash"
  fi
  if [[ ! -r "${project_dir}/host/ros2_ws/install/setup.bash" ]]; then
    die "ROS environment is not active and the source-tree workspace setup is unavailable"
  fi

  # Generated ROS setup scripts are not nounset-clean.
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  # shellcheck disable=SC1091
  source "${project_dir}/host/ros2_ws/install/setup.bash"
  set -u
fi
ros_environment_ready ||
  die "orbvi_time_sync is unavailable after sourcing the ROS workspace"

if [[ -z "${serial}" ]]; then
  mapfile -t adb_devices < <(
    adb devices | awk 'NR > 1 && $2 == "device" { print $1 }'
  )
  if [[ "${#adb_devices[@]}" -ne 1 ]]; then
    die "expected exactly one connected ADB device; use --serial"
  fi
  serial="${adb_devices[0]}"
fi

trap 'stop_requested=1' INT TERM

verify_remote() {
  adb -s "${serial}" shell test -x "${remote_binary}" || {
    echo "remote observer is absent or not executable: ${remote_binary}" >&2
    return 1
  }
  if [[ -n "${expected_sha256}" ]]; then
    local remote_hash
    remote_hash="$(
      adb -s "${serial}" shell sha256sum "${remote_binary}" |
        tr -d '\r' | awk 'NR == 1 { print tolower($1) }'
    )"
    if [[ "${remote_hash}" != "${expected_sha256}" ]]; then
      echo "remote observer SHA-256 mismatch" >&2
      return 1
    fi
  fi
}

cleanup_remote_observer() {
  local pid_file="$1"
  local remote_pid=""
  local remote_exe=""
  local pid_file_state=""
  local attempt=0
  [[ -n "${pid_file}" ]] || return 0
  safe_absolute_path "${pid_file}" || return 1

  [[ "$(adb -s "${serial}" get-state 2>/dev/null)" == "device" ]] ||
    return 1
  pid_file_state="$(
    adb -s "${serial}" shell \
      "if [ -e '${pid_file}' ]; then echo present; else echo absent; fi" \
      2>/dev/null | tr -d '\r\n'
  )" || return 1
  [[ "${pid_file_state}" == "absent" ]] && return 0
  [[ "${pid_file_state}" == "present" ]] || return 1

  remote_pid="$(
    adb -s "${serial}" shell cat "${pid_file}" 2>/dev/null |
      tr -d '\r\n'
  )" || return 1
  if [[ -z "${remote_pid}" ]]; then
    return 0
  fi
  if [[ ! "${remote_pid}" =~ ^[1-9][0-9]*$ ]]; then
    echo "refusing cleanup: invalid PID file ${pid_file}" >&2
    return 1
  fi
  remote_exe="$(
    adb -s "${serial}" shell readlink "/proc/${remote_pid}/exe" 2>/dev/null |
      tr -d '\r\n'
  )" || true
  if [[ -z "${remote_exe}" ]]; then
    adb -s "${serial}" shell rm -f "${pid_file}" >/dev/null 2>&1 || true
    return 0
  fi
  if [[ "${remote_exe}" != "${remote_binary}" ]]; then
    echo "refusing cleanup: PID ${remote_pid} exe is ${remote_exe}" >&2
    return 1
  fi

  adb -s "${serial}" shell kill -TERM "${remote_pid}" >/dev/null 2>&1 || true
  while (( attempt < 30 )); do
    remote_exe="$(
      adb -s "${serial}" shell readlink "/proc/${remote_pid}/exe" 2>/dev/null |
        tr -d '\r\n'
    )" || true
    [[ -z "${remote_exe}" ]] && break
    [[ "${remote_exe}" == "${remote_binary}" ]] || {
      echo "refusing further cleanup: PID ${remote_pid} was reused" >&2
      return 1
    }
    sleep 0.1
    attempt=$((attempt + 1))
  done
  if [[ -n "${remote_exe}" ]]; then
    adb -s "${serial}" shell kill -KILL "${remote_pid}" >/dev/null 2>&1 || true
  fi
  remote_exe="$(
    adb -s "${serial}" shell readlink "/proc/${remote_pid}/exe" 2>/dev/null |
      tr -d '\r\n'
  )" || true
  if [[ -n "${remote_exe}" ]]; then
    echo "remote observer PID ${remote_pid} did not exit" >&2
    return 1
  fi
  adb -s "${serial}" shell rm -f "${pid_file}" >/dev/null 2>&1 || true
  return 0
}

iteration=0
while [[ "${stop_requested}" -eq 0 ]]; do
  iteration=$((iteration + 1))
  echo "observer_bridge_iteration=${iteration} serial=${serial}" >&2
  set +e
  adb -s "${serial}" wait-for-device
  wait_status=$?
  if [[ "${wait_status}" -eq 0 ]]; then
    if [[ -n "${pending_remote_pid_file}" ]]; then
      cleanup_remote_observer "${pending_remote_pid_file}" &&
        pending_remote_pid_file=""
    fi
    verify_remote
    verify_status=$?
  else
    verify_status="${wait_status}"
  fi
  if [[ "${wait_status}" -eq 0 && "${verify_status}" -eq 0 ]]; then
    current_remote_pid_file="$(pid_file_for_iteration "${iteration}")"
    pending_remote_pid_file="${current_remote_pid_file}"
    adb -s "${serial}" exec-out "${observer_arguments[@]}" \
      --pid-file "${current_remote_pid_file}" |
      "${bridge_arguments[@]}"
    pipeline_status=("${PIPESTATUS[@]}")
    adb_status="${pipeline_status[0]:-125}"
    bridge_status="${pipeline_status[1]:-125}"
    echo "observer_exit=${adb_status} bridge_exit=${bridge_status}" >&2
    cleanup_remote_observer "${current_remote_pid_file}" &&
      pending_remote_pid_file=""
  else
    adb_status="${wait_status}"
    bridge_status="${verify_status}"
  fi
  set -e

  if [[ "${stop_requested}" -ne 0 ]]; then
    break
  fi
  if [[ "${run_once}" -eq 1 ]]; then
    if [[ "${adb_status}" -eq 0 && "${bridge_status}" -eq 0 ]]; then
      exit 0
    fi
    exit 1
  fi
  echo "reconnecting_after_seconds=${reconnect_delay_seconds}" >&2
  sleep "${reconnect_delay_seconds}" || true
done

if [[ -n "${pending_remote_pid_file}" ]]; then
  set +e
  cleanup_remote_observer "${pending_remote_pid_file}"
  set -e
fi

echo "GNSS observer bridge stopped" >&2
