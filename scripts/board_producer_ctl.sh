#!/usr/bin/env bash
set -euo pipefail

# Host-side lifecycle controller for the real X5 Producer.  This script uses
# non-interactive ADB only.  It deliberately does not touch configfs, the UDC,
# adbd, x5-bulkd, uvc-gadget, boot configuration, or the installed release.

default_release=/userdata/orbvi-usb/releases/orbvi-usb-imu-reuse-d2002e51ab54
release=${ORBVI_BOARD_RELEASE:-$default_release}
serial=${ORBVI_ADB_SERIAL:-}
groups=0
imu_samples=0
run_id=
tail_lines=100
dry_run=0
command=

usage() {
  cat <<'EOF'
Usage: board_producer_ctl.sh [options] COMMAND

Commands:
  start       start four-camera RAW10 + IMU Producer in the background
  stop        gracefully stop the Producer started by this controller
  status      show Producer, vendor service, socket, and UDC state
  logs        print the latest Producer log lines
  follow      follow the Producer log (Ctrl-C stops only log viewing)

Options:
  --serial SERIAL        ADB serial; otherwise use ORBVI_ADB_SERIAL or the
                         only connected ADB device
  --release PATH         immutable board release directory
  --groups N             stop after N image groups; 0 means run until stop
  --imu-samples N        stop after N IMU samples; 0 means unlimited
  --run-id ID            explicit unique run ID (start only)
  --tail-lines N         lines shown by logs/follow (default: 100)
  --dry-run              validate and print intent without contacting board
  --help                 show this help

Default release (the currently real-tested build):
  /userdata/orbvi-usb/releases/orbvi-usb-imu-reuse-d2002e51ab54

Examples:
  ./scripts/board_producer_ctl.sh start
  ./scripts/board_producer_ctl.sh status
  ./scripts/board_producer_ctl.sh logs
  ./scripts/board_producer_ctl.sh stop

The controller never changes the USB Gadget and never stops ADB, x5-bulkd,
or UVC.  stop sends SIGINT first, waits for the Producer cleanup path, then
uses SIGTERM only if needed.  It never sends SIGKILL.
EOF
}

while (($#)); do
  case "$1" in
    start|stop|status|logs|follow)
      [[ -z $command ]] || { echo "only one command is allowed" >&2; exit 2; }
      command=$1
      shift
      ;;
    --serial)
      [[ $# -ge 2 ]] || { echo "--serial requires a value" >&2; exit 2; }
      serial=$2
      shift 2
      ;;
    --release)
      [[ $# -ge 2 ]] || { echo "--release requires a value" >&2; exit 2; }
      release=$2
      shift 2
      ;;
    --groups)
      [[ $# -ge 2 ]] || { echo "--groups requires a value" >&2; exit 2; }
      groups=$2
      shift 2
      ;;
    --imu-samples)
      [[ $# -ge 2 ]] || { echo "--imu-samples requires a value" >&2; exit 2; }
      imu_samples=$2
      shift 2
      ;;
    --run-id)
      [[ $# -ge 2 ]] || { echo "--run-id requires a value" >&2; exit 2; }
      run_id=$2
      shift 2
      ;;
    --tail-lines)
      [[ $# -ge 2 ]] || { echo "--tail-lines requires a value" >&2; exit 2; }
      tail_lines=$2
      shift 2
      ;;
    --dry-run) dry_run=1; shift ;;
    --help|-h) usage; exit 0 ;;
    *) echo "unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done

[[ -n $command ]] || { usage >&2; exit 2; }
[[ $groups =~ ^[0-9]+$ ]] || { echo "--groups must be a non-negative integer" >&2; exit 2; }
[[ $imu_samples =~ ^[0-9]+$ ]] || { echo "--imu-samples must be a non-negative integer" >&2; exit 2; }
[[ $tail_lines =~ ^[1-9][0-9]*$ ]] || { echo "--tail-lines must be a positive integer" >&2; exit 2; }
[[ $release =~ ^/userdata/orbvi-usb/releases/[A-Za-z0-9._/-]+$ ]] || {
  echo "--release must be an absolute, simple path below /userdata/orbvi-usb/releases" >&2
  exit 2
}
[[ $release != *'/../'* && $release != */.. ]] || {
  echo "--release cannot contain a parent-directory component" >&2
  exit 2
}
if [[ -n $serial && ! $serial =~ ^[A-Za-z0-9._:-]+$ ]]; then
  echo "unsafe ADB serial: $serial" >&2
  exit 2
fi
if [[ -n $run_id && ! $run_id =~ ^[A-Za-z0-9][A-Za-z0-9._-]{0,79}$ ]]; then
  echo "--run-id must contain only letters, digits, dot, underscore, or dash" >&2
  exit 2
fi
if [[ $command != start && ( $groups != 0 || $imu_samples != 0 || -n $run_id ) ]]; then
  echo "--groups, --imu-samples, and --run-id are valid only with start" >&2
  exit 2
fi

if [[ -z $run_id ]]; then
  run_id="run-$(date -u +%Y%m%dT%H%M%SZ)-$$"
fi
run_dir="/userdata/orbvi-usb/runs/$run_id"

if ((dry_run)); then
  printf 'command=%s\nserial=%s\nrelease=%s\n' \
    "$command" "${serial:-<auto: exactly one ADB device>}" "$release"
  if [[ $command == start ]]; then
    printf 'run_dir=%s\ngroups=%s\nimu_samples=%s\n' \
      "$run_dir" "$groups" "$imu_samples"
  fi
  exit 0
fi

command -v adb >/dev/null 2>&1 || { echo "adb is not installed or not in PATH" >&2; exit 1; }

if [[ -z $serial ]]; then
  mapfile -t devices < <(adb devices | awk 'NR > 1 && $2 == "device" {print $1}')
  if ((${#devices[@]} != 1)); then
    echo "expected exactly one ready ADB device, found ${#devices[@]}" >&2
    echo "use --serial SERIAL when more than one device is connected" >&2
    exit 1
  fi
  serial=${devices[0]}
fi

adb_cmd=(adb -s "$serial")
[[ $("${adb_cmd[@]}" get-state 2>/dev/null) == device ]] || {
  echo "ADB device is not ready: $serial" >&2
  exit 1
}

remote_start() {
  "${adb_cmd[@]}" shell sh -s -- "$release" "$run_dir" "$groups" "$imu_samples" <<'REMOTE'
set -eu
release=$1
run_dir=$2
groups=$3
imu_samples=$4
control=/userdata/orbvi-usb/control
binary=$release/orbvi-usb-producer
socket=/run/x5-usb-gadget/bulk.sock
lock=$control/controller.lock

mkdir -p "$control" /userdata/orbvi-usb/runs
if ! mkdir "$lock" 2>/dev/null; then
  echo "controller is busy; retry after the other start/stop command finishes" >&2
  exit 75
fi
trap 'rmdir "$lock" 2>/dev/null || true' EXIT HUP INT TERM

if [ -f "$control/active_run" ]; then
  previous=$(cat "$control/active_run" 2>/dev/null || true)
  if [ -n "$previous" ] && [ -f "$previous/producer.pid" ]; then
    previous_pid=$(cat "$previous/producer.pid" 2>/dev/null || true)
    if [ -n "$previous_pid" ] && [ -e "/proc/$previous_pid/exe" ]; then
      previous_exe=$(readlink "/proc/$previous_pid/exe" 2>/dev/null || true)
      case "$previous_exe" in
        /userdata/orbvi-usb/releases/*/orbvi-usb-producer)
          echo "Producer is already running: pid=$previous_pid run=$previous" >&2
          exit 17
          ;;
      esac
    fi
  fi
fi

# Refuse to race an independently started Producer/source.  Detection is
# process-name-only; no signal is sent to an unowned process.
for name in orbvi-usb-producer orbvi-usb-transport-source orbvi-usb-service; do
  pids=$(pidof "$name" 2>/dev/null || true)
  if [ -n "$pids" ]; then
    echo "refusing to start: unowned $name process exists: $pids" >&2
    exit 17
  fi
done

[ -x "$binary" ] || { echo "Producer is missing or not executable: $binary" >&2; exit 1; }
[ -S "$socket" ] || { echo "x5-bulkd socket is unavailable: $socket" >&2; exit 1; }
x5_pid=$(pidof x5-bulkd 2>/dev/null || true)
[ -n "$x5_pid" ] || { echo "x5-bulkd is not running" >&2; exit 1; }
command -v setsid >/dev/null 2>&1 || { echo "board does not provide setsid" >&2; exit 1; }

if [ -f "$release/SHA256SUMS" ]; then
  (cd "$release" && sha256sum -c SHA256SUMS >/dev/null)
fi
[ ! -e "$run_dir" ] || { echo "run directory already exists: $run_dir" >&2; exit 17; }
mkdir "$run_dir"
printf '%s\n' "$release" >"$run_dir/release.path"
printf '%s\n' "$groups" >"$run_dir/requested_groups"
printf '%s\n' "$imu_samples" >"$run_dir/requested_imu_samples"

# The detached wrapper records both the exact Producer PID and final status.
# Its standard descriptors are disconnected from adb so adb can return while
# the Producer continues to run.
setsid sh -c '
  set +e
  release=$1
  run_dir=$2
  groups=$3
  imu_samples=$4
  "$release/orbvi-usb-producer" \
    --camera-mask 0xf \
    --external-trigger \
    --software-trigger \
    --max-skew-ns 1000000 \
    --groups "$groups" \
    --imu-samples "$imu_samples" \
    --drain-timeout-ms 30000 \
    --post-send-hold-ms 1000 \
    --probe-pixels 262144 \
    --socket /run/x5-usb-gadget/bulk.sock \
    --generation-file "$run_dir/generation" \
    --image-queue-groups 16 \
    --image-queue-bytes 268435456 \
    --image-workers 4 \
    --raw10-wire-format packed \
    --socket-write-mode gather \
    --imu-queue-samples 8192 \
    >"$run_dir/producer.log" 2>&1 &
  producer_pid=$!
  printf "%s\\n" "$producer_pid" >"$run_dir/producer.pid"
  wait "$producer_pid"
  rc=$?
  printf "%s\\n" "$rc" >"$run_dir/exit.status"
  exit "$rc"
' orbvi-producer-wrapper "$release" "$run_dir" "$groups" "$imu_samples" \
  </dev/null >/dev/null 2>&1 &
wrapper_pid=$!
printf '%s\n' "$wrapper_pid" >"$run_dir/wrapper.pid"
printf '%s\n' "$run_dir" >"$control/active_run"

wait_count=0
while [ ! -s "$run_dir/producer.pid" ] && [ "$wait_count" -lt 20 ]; do
  sleep 0.1
  wait_count=$((wait_count + 1))
done
[ -s "$run_dir/producer.pid" ] || {
  echo "Producer wrapper did not publish its PID; see $run_dir/producer.log" >&2
  exit 1
}
producer_pid=$(cat "$run_dir/producer.pid")
sleep 1
if [ ! -e "/proc/$producer_pid/exe" ]; then
  rc=$(cat "$run_dir/exit.status" 2>/dev/null || echo unknown)
  echo "Producer exited during startup: rc=$rc log=$run_dir/producer.log" >&2
  tail -n 30 "$run_dir/producer.log" 2>/dev/null || true
  exit 1
fi
actual_exe=$(readlink "/proc/$producer_pid/exe" 2>/dev/null || true)
[ "$actual_exe" = "$binary" ] || {
  echo "PID ownership mismatch: pid=$producer_pid exe=$actual_exe" >&2
  exit 1
}
echo "STARTED serial-safe pid=$producer_pid x5-bulkd=$x5_pid"
echo "run=$run_dir"
echo "log=$run_dir/producer.log"
REMOTE
}

remote_stop() {
  "${adb_cmd[@]}" shell sh -s <<'REMOTE'
set -eu
control=/userdata/orbvi-usb/control
lock=$control/controller.lock

mkdir -p "$control"
if ! mkdir "$lock" 2>/dev/null; then
  echo "controller is busy; retry after the other start/stop command finishes" >&2
  exit 75
fi
trap 'rmdir "$lock" 2>/dev/null || true' EXIT HUP INT TERM

[ -f "$control/active_run" ] || { echo "STOPPED (no controller-owned run)"; exit 0; }
run_dir=$(cat "$control/active_run" 2>/dev/null || true)
[ -n "$run_dir" ] || { echo "STOPPED (empty active-run record)"; exit 0; }
[ -f "$run_dir/producer.pid" ] || { echo "STOPPED (no Producer PID in $run_dir)"; exit 0; }
[ -f "$run_dir/release.path" ] || { echo "refusing stop: missing release ownership record" >&2; exit 1; }
producer_pid=$(cat "$run_dir/producer.pid")
release=$(cat "$run_dir/release.path")
expected=$release/orbvi-usb-producer

if [ ! -e "/proc/$producer_pid/exe" ]; then
  rc=$(cat "$run_dir/exit.status" 2>/dev/null || echo unknown)
  echo "STOPPED (already exited rc=$rc run=$run_dir)"
  exit 0
fi
actual=$(readlink "/proc/$producer_pid/exe" 2>/dev/null || true)
[ "$actual" = "$expected" ] || {
  echo "refusing stop: PID $producer_pid belongs to $actual, expected $expected" >&2
  exit 1
}

echo "sending SIGINT to Producer pid=$producer_pid"
kill -INT "$producer_pid"
count=0
while [ -e "/proc/$producer_pid/exe" ] && [ "$count" -lt 30 ]; do
  current=$(readlink "/proc/$producer_pid/exe" 2>/dev/null || true)
  [ "$current" = "$expected" ] || break
  sleep 1
  count=$((count + 1))
done

if [ -e "/proc/$producer_pid/exe" ]; then
  current=$(readlink "/proc/$producer_pid/exe" 2>/dev/null || true)
  if [ "$current" = "$expected" ]; then
    echo "graceful cleanup exceeded 30 s; sending SIGTERM"
    kill -TERM "$producer_pid"
    count=0
    while [ -e "/proc/$producer_pid/exe" ] && [ "$count" -lt 5 ]; do
      sleep 1
      count=$((count + 1))
    done
  fi
fi

if [ -e "/proc/$producer_pid/exe" ]; then
  current=$(readlink "/proc/$producer_pid/exe" 2>/dev/null || true)
  if [ "$current" = "$expected" ]; then
    echo "Producer is still running; SIGKILL was intentionally not used" >&2
    exit 1
  fi
fi
rc=$(cat "$run_dir/exit.status" 2>/dev/null || echo pending)
echo "STOPPED pid=$producer_pid rc=$rc run=$run_dir"
REMOTE
}

remote_status() {
  "${adb_cmd[@]}" shell sh -s <<'REMOTE'
set -u
control=/userdata/orbvi-usb/control
socket=/run/x5-usb-gadget/bulk.sock
echo "adb_serial=${ANDROID_SERIAL:-managed-by-host}"
echo "x5_bulkd_pids=$(pidof x5-bulkd 2>/dev/null || echo none)"
echo "adbd_pids=$(pidof adbd 2>/dev/null || echo none)"
echo "uvc_gadget_pids=$(pidof uvc-gadget 2>/dev/null || echo none)"
echo "resident_service_pids=$(pidof orbvi-usb-service 2>/dev/null || echo none)"
if [ -S "$socket" ]; then echo "bulk_socket=ready"; else echo "bulk_socket=missing"; fi
udc=/sys/class/udc/35100000.usb
if [ -d "$udc" ]; then
  echo "udc_state=$(cat "$udc/state" 2>/dev/null || echo unknown)"
  echo "udc_current_speed=$(cat "$udc/current_speed" 2>/dev/null || echo unknown)"
  echo "udc_maximum_speed=$(cat "$udc/maximum_speed" 2>/dev/null || echo unknown)"
fi
if [ ! -f "$control/active_run" ]; then
  echo "producer_state=stopped"
  echo "producer_detail=no controller-owned run"
  exit 0
fi
run_dir=$(cat "$control/active_run" 2>/dev/null || true)
echo "run=$run_dir"
if [ -z "$run_dir" ] || [ ! -f "$run_dir/producer.pid" ]; then
  echo "producer_state=stopped"
  echo "producer_detail=active run has no PID record"
  exit 0
fi
producer_pid=$(cat "$run_dir/producer.pid")
echo "producer_pid=$producer_pid"
if [ -e "/proc/$producer_pid/exe" ]; then
  actual=$(readlink "/proc/$producer_pid/exe" 2>/dev/null || true)
  expected=$(cat "$run_dir/release.path" 2>/dev/null || true)/orbvi-usb-producer
  echo "producer_exe=$actual"
  if [ "$actual" = "$expected" ]; then
    echo "producer_state=running"
  else
    echo "producer_state=ownership-mismatch"
  fi
else
  echo "producer_state=stopped"
  echo "producer_exit_status=$(cat "$run_dir/exit.status" 2>/dev/null || echo unknown)"
fi
echo "producer_log=$run_dir/producer.log"
REMOTE
}

remote_logs() {
  local follow=$1
  if [[ $follow == 1 ]]; then
    "${adb_cmd[@]}" shell sh -s -- "$tail_lines" <<'REMOTE'
set -eu
lines=$1
control=/userdata/orbvi-usb/control
[ -f "$control/active_run" ] || { echo "no controller-owned run" >&2; exit 1; }
run_dir=$(cat "$control/active_run")
[ -f "$run_dir/producer.log" ] || { echo "log not found: $run_dir/producer.log" >&2; exit 1; }
exec tail -n "$lines" -f "$run_dir/producer.log"
REMOTE
  else
    "${adb_cmd[@]}" shell sh -s -- "$tail_lines" <<'REMOTE'
set -eu
lines=$1
control=/userdata/orbvi-usb/control
[ -f "$control/active_run" ] || { echo "no controller-owned run" >&2; exit 1; }
run_dir=$(cat "$control/active_run")
[ -f "$run_dir/producer.log" ] || { echo "log not found: $run_dir/producer.log" >&2; exit 1; }
echo "run=$run_dir"
tail -n "$lines" "$run_dir/producer.log"
REMOTE
  fi
}

case "$command" in
  start)
    if [[ $groups == 0 ]]; then
      echo "Starting continuous acquisition; use '$0 ${serial:+--serial $serial }stop' to stop it." >&2
    fi
    remote_start
    ;;
  stop) remote_stop ;;
  status) remote_status ;;
  logs) remote_logs 0 ;;
  follow) remote_logs 1 ;;
esac
