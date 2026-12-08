#!/usr/bin/env bash
set -euo pipefail

script_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
root=$(CDPATH= cd -- "$script_dir/.." && pwd)

serial=
board_source=
expected_peer_pid=
board_run_dir=
log_dir=
host_sink="$root/.build-all/host/orbvi_usb_transport_sink"
verify=full
duration=30
blocks=
transfers=32
transfer_size=262144
block_size=1048576
minimum_mbps=220
ready_timeout=15
wait_data=15
idle_stop_ms=500
post_send_hold_ms=1000
hard_timeout=
dry_run=0

usage() {
  cat <<'EOF'
Usage: validate_usb_transport.sh [options]
  --serial SERIAL             required exact ADB serial
  --board-source ABS_PATH     required deployed source; never pushed/modified
  --expected-peer-pid PID     required x5-bulkd PID checked by SO_PEERCRED
  --board-run-dir ABS_PATH    required new board evidence directory
  --log-dir ABS_PATH          required new local evidence directory
  --host-sink FILE            host sink executable
  --verify full|headers       host verification mode (default full)
  --duration SEC              board/source hard run ceiling (default 30)
  --blocks N                  required exact block count, 1..1000000000
  --transfers N               async host transfers, 2..64 (default 32)
  --transfer-size BYTES       host transfer bytes (default 262144)
  --block-size BYTES          source/host block bytes (default 1048576)
  --minimum-mbps MBPS         decimal MB/s gate on both sides (default 220)
  --ready-timeout SEC         host READY deadline (default 15)
  --wait-data SEC             first USB byte deadline (default 15)
  --idle-stop-ms MS           early-source idle detector (default 500)
  --post-send-hold-ms MS      board socket drain hold, 1000..10000 (default 1000)
  --hard-timeout SEC          whole paired-run deadline after source launch
  --dry-run                   validate and print; do not create/contact anything
  --help                      show this text

This coordinates an already-deployed bounded source with the receive-only host
sink. It never pushes a file, stops/replaces a service, opens FunctionFS,
changes the Gadget/UDC, or deletes a run directory. The exact shared --blocks
limit avoids leaving a partial benchmark record in the Bulk IN byte stream.
EOF
}

while (($#)); do
  case "$1" in
    --serial) [[ $# -ge 2 ]] || exit 2; serial=$2; shift 2 ;;
    --board-source) [[ $# -ge 2 ]] || exit 2; board_source=$2; shift 2 ;;
    --expected-peer-pid)
      [[ $# -ge 2 ]] || exit 2; expected_peer_pid=$2; shift 2 ;;
    --board-run-dir) [[ $# -ge 2 ]] || exit 2; board_run_dir=$2; shift 2 ;;
    --log-dir) [[ $# -ge 2 ]] || exit 2; log_dir=$2; shift 2 ;;
    --host-sink) [[ $# -ge 2 ]] || exit 2; host_sink=$2; shift 2 ;;
    --verify) [[ $# -ge 2 ]] || exit 2; verify=$2; shift 2 ;;
    --duration) [[ $# -ge 2 ]] || exit 2; duration=$2; shift 2 ;;
    --blocks) [[ $# -ge 2 ]] || exit 2; blocks=$2; shift 2 ;;
    --transfers) [[ $# -ge 2 ]] || exit 2; transfers=$2; shift 2 ;;
    --transfer-size) [[ $# -ge 2 ]] || exit 2; transfer_size=$2; shift 2 ;;
    --block-size) [[ $# -ge 2 ]] || exit 2; block_size=$2; shift 2 ;;
    --minimum-mbps) [[ $# -ge 2 ]] || exit 2; minimum_mbps=$2; shift 2 ;;
    --ready-timeout) [[ $# -ge 2 ]] || exit 2; ready_timeout=$2; shift 2 ;;
    --wait-data) [[ $# -ge 2 ]] || exit 2; wait_data=$2; shift 2 ;;
    --idle-stop-ms) [[ $# -ge 2 ]] || exit 2; idle_stop_ms=$2; shift 2 ;;
    --post-send-hold-ms)
      [[ $# -ge 2 ]] || exit 2; post_send_hold_ms=$2; shift 2 ;;
    --hard-timeout) [[ $# -ge 2 ]] || exit 2; hard_timeout=$2; shift 2 ;;
    --dry-run) dry_run=1; shift ;;
    --help|-h) usage; exit 0 ;;
    *) echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

required=(serial board_source expected_peer_pid board_run_dir log_dir blocks)
for name in "${required[@]}"; do
  if [[ -z ${!name} ]]; then
    echo "--${name//_/-} is required" >&2
    exit 2
  fi
done
[[ $serial =~ ^[A-Za-z0-9._:-]+$ ]] || {
  echo "invalid ADB serial" >&2
  exit 2
}
[[ $expected_peer_pid =~ ^[1-9][0-9]*$ ]] &&
  ((expected_peer_pid <= 2147483647)) || {
  echo "expected peer PID must be in 1..2147483647" >&2
  exit 2
}
[[ $verify == full || $verify == headers ]] || {
  echo "--verify must be full or headers" >&2
  exit 2
}
integer_option() {
  local value=$1 minimum=$2 maximum=$3 label=$4
  [[ $value =~ ^[1-9][0-9]*$ ]] &&
    ((10#$value >= minimum && 10#$value <= maximum)) || {
    echo "$label must be an integer in ${minimum}..${maximum}" >&2
    exit 2
  }
}
integer_option "$duration" 1 3500 duration
integer_option "$blocks" 1 1000000000 blocks
integer_option "$transfers" 2 64 transfers
integer_option "$transfer_size" 16384 16777216 transfer-size
integer_option "$block_size" 4096 16777216 block-size
integer_option "$ready_timeout" 1 300 ready-timeout
integer_option "$wait_data" 1 300 wait-data
integer_option "$idle_stop_ms" 100 10000 idle-stop-ms
integer_option "$post_send_hold_ms" 1000 10000 post-send-hold-ms
[[ $minimum_mbps =~ ^[0-9]+([.][0-9]+)?$ ]] || {
  echo "minimum-mbps must be a non-negative decimal number" >&2
  exit 2
}
((transfers * transfer_size <= 256 * 1024 * 1024)) || {
  echo "requested host transfer memory exceeds 256 MiB" >&2
  exit 2
}
host_duration=$((duration + 5))
if [[ -z $hard_timeout ]]; then
  hard_timeout=$((duration + 30))
fi
integer_option "$hard_timeout" "$host_duration" 7200 hard-timeout

validate_board_path() {
  local path=$1 label=$2
  [[ $path =~ ^/[A-Za-z0-9._/-]+$ && $path != / &&
     $path != */ && $path != *//* && $path != */../* &&
     $path != */./* && $path != */.. && $path != */. ]] || {
    echo "$label must be a normalized absolute board path without spaces" >&2
    exit 2
  }
}
validate_board_path "$board_source" board-source
validate_board_path "$board_run_dir" board-run-dir
board_run_parent=${board_run_dir%/*}
[[ -n $board_run_parent && $board_run_parent != / ]] || {
  echo "board run directory must have a non-root existing parent" >&2
  exit 2
}

[[ $log_dir == /* && $log_dir != / && $log_dir != */ ]] || {
  echo "log-dir must be a non-root absolute path without a trailing slash" >&2
  exit 2
}
[[ ! -e $log_dir && ! -L $log_dir ]] || {
  echo "refusing existing local log directory: $log_dir" >&2
  exit 2
}
log_parent=$(dirname -- "$log_dir")
[[ -d $log_parent && ! -L $log_parent ]] || {
  echo "local log parent must be an existing non-symlink directory: $log_parent" >&2
  exit 2
}
[[ -f $host_sink && -x $host_sink && ! -L $host_sink ]] || {
  echo "host sink must be an executable regular non-symlink file: $host_sink" >&2
  exit 2
}
host_sink=$(realpath -- "$host_sink")

minimum_active_seconds=1
host_command=(
  "$host_sink"
  --duration "$host_duration"
  --blocks "$blocks"
  --wait-data "$wait_data"
  --idle-stop-ms "$idle_stop_ms"
  --minimum-active-seconds "$minimum_active_seconds"
  --transfers "$transfers"
  --transfer-size "$transfer_size"
  --block-size "$block_size"
  --verify "$verify"
  --minimum-mbps "$minimum_mbps"
)
remote_launch="run_dir=$board_run_dir; \
test -d \"\$run_dir\" || exit 90; \
test ! -e \"\$run_dir/source.pid\" || exit 91; \
sh -c 'echo \$\$ > $board_run_dir/source.pid; \
exec $board_source --socket /run/x5-usb-gadget/bulk.sock \
--expected-peer-pid $expected_peer_pid --duration $duration --blocks $blocks \
--block-size $block_size --connect-timeout-ms 5000 --send-timeout-ms 5000 \
--post-send-hold-ms $post_send_hold_ms \
--minimum-mbps $minimum_mbps' >\"\$run_dir/source.log\" 2>&1; \
rc=\$?; printf '%s\\n' \"\$rc\" >\"\$run_dir/exit.status\"; exit \"\$rc\""

print_command() {
  printf '%q ' "$@"
  printf '\n'
}

if ((dry_run)); then
  echo "DRY RUN: no directory, ADB connection, USB claim, or process was created."
  printf 'host: '
  print_command "${host_command[@]}"
  printf 'board preflight: adb -s %q shell %q\n' "$serial" \
    '<read-only identity/owner/UDC/ADB/UVC checks>'
  printf 'board mkdir: adb -s %q shell %q\n' "$serial" \
    "umask 077; mkdir $board_run_dir"
  printf 'board launch: adb -s %q shell %q\n' "$serial" \
    "umask 077; $remote_launch"
  printf 'local logs: %s\n' "$log_dir"
  printf 'limits: exact_blocks=%s source_duration=%ss host_duration=%ss hard_timeout=%ss post_send_hold_ms=%s\n' \
    "$blocks" "$duration" "$host_duration" "$hard_timeout" "$post_send_hold_ms"
  exit 0
fi

for command_name in adb cmp flock grep readlink realpath sed tr; do
  command -v "$command_name" >/dev/null 2>&1 || {
    echo "missing required command: $command_name" >&2
    exit 2
  }
done
host_help=$("$host_sink" --help)
if [[ $host_help != *'--blocks N'* ]]; then
  echo "host sink does not support exact --blocks stopping; rebuild it" >&2
  exit 2
fi

exec 9>"/tmp/orbvi-usb-transport-${serial}.lock"
if ! flock -n 9; then
  echo "another transport validation owns the local lock for $serial" >&2
  exit 1
fi

for process_exe in /proc/[0-9]*/exe; do
  running_exe=$(readlink -- "$process_exe" 2>/dev/null || true)
  running_name=${running_exe##*/}
  running_name=${running_name%" (deleted)"}
  if [[ $running_exe == "$host_sink" ]]; then
    echo "the selected host sink is already running: $running_exe" >&2
    exit 1
  fi
  case $running_name in
    orbvi_usb_receive|orbvi_usb_transport_sink|orbvi_4p_driver_node)
      echo "conflicting local USB owner is already running: $running_exe" >&2
      exit 1
      ;;
  esac
done

mkdir -- "$log_dir"
chmod 0700 -- "$log_dir"

host_pid=
adb_pid=
board_dir_created=0
run_completed=0
cleanup_active=0

is_running() {
  local pid=$1 ignored command_name state rest
  [[ -r /proc/$pid/stat ]] || return 1
  read -r ignored command_name state rest < "/proc/$pid/stat" || return 1
  [[ $state != Z ]]
}

wait_child() {
  local pid=$1 variable=$2 child_status
  set +e
  wait "$pid"
  child_status=$?
  set -e
  printf -v "$variable" '%s' "$child_status"
}

board_snapshot() {
  adb -s "$serial" shell "
set -eu
peer=$expected_peer_pid
peer_exe=\$(readlink /proc/\$peer/exe) || exit 20
printf 'peer_pid=%s\\npeer_exe=%s\\n' \"\$peer\" \"\$peer_exe\"
adbd_count=0
for proc in /proc/[0-9]*; do
  exe=\$(readlink \"\$proc/exe\" 2>/dev/null) || continue
  case \"\${exe##*/}\" in
    adbd) printf 'adbd=%s:%s\\n' \"\${proc##*/}\" \"\$exe\"; adbd_count=\$((adbd_count+1));;
  esac
done
udc_count=0
superspeed_count=0
for speed_file in /sys/class/udc/*/current_speed; do
  test -r \"\$speed_file\" || continue
  speed=\$(cat \"\$speed_file\")
  printf 'udc=%s:%s\\n' \"\$speed_file\" \"\$speed\"
  udc_count=\$((udc_count+1))
  case \"\$speed\" in super-speed|super-speed-plus) superspeed_count=\$((superspeed_count+1));; esac
done
uvc_function_count=0
for item in /sys/kernel/config/usb_gadget/*/functions/uvc.*; do
  test -d \"\$item\" || continue
  printf 'uvc_function=%s\\n' \"\$item\"
  uvc_function_count=\$((uvc_function_count+1))
done
uvc_link_count=0
for item in /sys/kernel/config/usb_gadget/*/configs/*/uvc.*; do
  test -L \"\$item\" || continue
  printf 'uvc_link=%s:%s\\n' \"\$item\" \"\$(readlink \"\$item\")\"
  uvc_link_count=\$((uvc_link_count+1))
done
printf 'counts=adbd:%s,udc:%s,superspeed:%s,uvc_function:%s,uvc_link:%s\\n' \
  \"\$adbd_count\" \"\$udc_count\" \"\$superspeed_count\" \
  \"\$uvc_function_count\" \"\$uvc_link_count\"
test \"\$adbd_count\" -ge 1 && test \"\$udc_count\" -ge 1 &&
test \"\$superspeed_count\" -ge 1 && test \"\$uvc_function_count\" -ge 1 &&
test \"\$uvc_link_count\" -ge 1
"
}

board_no_producer() {
  adb -s "$serial" shell "
set -eu
found=0
for proc in /proc/[0-9]*; do
  exe=\$(readlink \"\$proc/exe\" 2>/dev/null) || continue
  exe_name=\${exe##*/}
  exe_name=\${exe_name%\" (deleted)\"}
  if test \"\$exe\" = $board_source; then
    printf 'conflict_pid=%s conflict_exe=%s\\n' \"\${proc##*/}\" \"\$exe\" >&2
    found=1
    continue
  fi
  case \"\$exe_name\" in
    orbvi-usb-producer|orbvi_usb_producer|orbvi-usb-transport-source)
      printf 'conflict_pid=%s conflict_exe=%s\\n' \"\${proc##*/}\" \"\$exe\" >&2
      found=1
      ;;
  esac
done
test \"\$found\" -eq 0
"
}

stop_remote_source() {
  ((board_dir_created)) || return 0
  adb -s "$serial" shell "
run_dir=$board_run_dir
expected=$board_source
pid=\$(cat \"\$run_dir/source.pid\" 2>/dev/null) || exit 0
case \"\$pid\" in ''|*[!0-9]*) echo 'invalid source PID; refusing signal' >&2; exit 30;; esac
exe=\$(readlink \"/proc/\$pid/exe\" 2>/dev/null) || exit 0
test \"\$exe\" = \"\$expected\" || {
  echo \"source PID identity mismatch: \$pid \$exe\" >&2
  exit 31
}
kill -INT \"\$pid\"
n=0
while kill -0 \"\$pid\" 2>/dev/null && test \"\$n\" -lt 6; do sleep 1; n=\$((n+1)); done
if kill -0 \"\$pid\" 2>/dev/null; then
  exe=\$(readlink \"/proc/\$pid/exe\" 2>/dev/null) || exit 0
  test \"\$exe\" = \"\$expected\" || exit 31
  kill -TERM \"\$pid\"
  n=0
  while kill -0 \"\$pid\" 2>/dev/null && test \"\$n\" -lt 2; do sleep 1; n=\$((n+1)); done
fi
" >>"$log_dir/recovery.log" 2>&1
}

stop_host() {
  [[ -n $host_pid ]] || return 0
  if is_running "$host_pid"; then kill -INT "$host_pid" 2>/dev/null || true; fi
  for _ in {1..60}; do
    is_running "$host_pid" || break
    sleep 0.1
  done
  if is_running "$host_pid"; then kill -TERM "$host_pid" 2>/dev/null || true; fi
  wait "$host_pid" 2>/dev/null || true
  host_pid=
}

summary_field_equals() {
  local file=$1 prefix=$2 field=$3 expected=$4
  grep -Eq "^${prefix} .*[[:space:]]${field}=${expected}([[:space:]]|$)" \
    "$file" 2>/dev/null
}

collect_evidence() {
  local collection_status=0
  ((board_dir_created)) || return 0
  if [[ $(adb -s "$serial" get-state 2>/dev/null || true) != device ]]; then
    echo "ADB unavailable during evidence collection" >>"$log_dir/recovery.log"
    return 1
  fi
  adb -s "$serial" pull "$board_run_dir/source.log" \
    "$log_dir/source.log" >>"$log_dir/adb-pull.log" 2>&1 || collection_status=1
  adb -s "$serial" pull "$board_run_dir/exit.status" \
    "$log_dir/source.exit.status" >>"$log_dir/adb-pull.log" 2>&1 || collection_status=1
  adb -s "$serial" pull "$board_run_dir/source.pid" \
    "$log_dir/source.pid" >>"$log_dir/adb-pull.log" 2>&1 || collection_status=1
  board_snapshot >"$log_dir/board-after.txt" 2>"$log_dir/board-after.err" ||
    collection_status=1
  board_no_producer >>"$log_dir/board-after.txt" 2>>"$log_dir/board-after.err" ||
    collection_status=1
  if [[ ! -f $log_dir/board-after.txt ]] ||
     ! cmp -s -- "$log_dir/board-before.txt" "$log_dir/board-after.txt"; then
    echo "board x5-bulkd/adbd/UDC/UVC baseline changed" >>"$log_dir/recovery.log"
    collection_status=1
  fi
  [[ -f $log_dir/source.exit.status ]] &&
    [[ $(tr -d '[:space:]' <"$log_dir/source.exit.status") == 0 ]] ||
    collection_status=1
  summary_field_equals "$log_dir/source.log" transport_source_summary \
    complete_blocks "$blocks" || collection_status=1
  summary_field_equals "$log_dir/source.log" transport_source_summary \
    requested_blocks "$blocks" || collection_status=1
  summary_field_equals "$log_dir/source.log" transport_source_summary \
    block_goal_met 1 || collection_status=1
  summary_field_equals "$log_dir/source.log" transport_source_summary \
    post_send_hold_ms "$post_send_hold_ms" || collection_status=1
  summary_field_equals "$log_dir/source.log" transport_source_summary \
    interrupted 0 || collection_status=1
  summary_field_equals "$log_dir/source.log" transport_source_summary \
    write_failed 0 || collection_status=1
  summary_field_equals "$log_dir/source.log" transport_source_summary \
    result PASS || collection_status=1
  summary_field_equals "$log_dir/host-sink.log" transport_sink_summary \
    valid_blocks "$blocks" || collection_status=1
  summary_field_equals "$log_dir/host-sink.log" transport_sink_summary \
    partial_tail_bytes 0 || collection_status=1
  summary_field_equals "$log_dir/host-sink.log" transport_sink_summary \
    discarded_prefix_bytes 0 || collection_status=1
  summary_field_equals "$log_dir/host-sink.log" transport_sink_summary \
    blocks_completed 1 || collection_status=1
  summary_field_equals "$log_dir/host-sink.log" transport_sink_summary \
    requested_blocks "$blocks" || collection_status=1
  summary_field_equals "$log_dir/host-sink.log" transport_sink_summary \
    stop_reason blocks || collection_status=1
  summary_field_equals "$log_dir/host-sink.log" transport_sink_summary \
    result PASS || collection_status=1
  return "$collection_status"
}

finish() {
  local incoming_status=$? final_status evidence_status=0
  ((cleanup_active == 0)) || exit "$incoming_status"
  cleanup_active=1
  trap - EXIT INT TERM HUP
  set +e
  if ((run_completed == 0)); then stop_remote_source; fi
  stop_host
  if [[ -n $adb_pid ]]; then
    for _ in {1..30}; do
      is_running "$adb_pid" || break
      sleep 0.1
    done
    if is_running "$adb_pid"; then kill -TERM "$adb_pid" 2>/dev/null; fi
    wait "$adb_pid" 2>/dev/null
    adb_pid=
  fi
  collect_evidence
  evidence_status=$?
  set -e
  final_status=$incoming_status
  if ((evidence_status != 0 && final_status == 0)); then final_status=1; fi
  if ((final_status == 0)); then
    echo "PASS: exact-block USB transport benchmark and board-state recovery"
  else
    echo "FAIL: USB transport validation; preserve both run directories" >&2
  fi
  echo "local_logs=$log_dir"
  echo "board_run_dir=$board_run_dir"
  exit "$final_status"
}
trap finish EXIT
trap 'exit 130' INT TERM HUP

state=$(adb -s "$serial" get-state 2>/dev/null || true)
[[ $state == device ]] || {
  echo "ADB serial is not in device state: $serial ($state)" >&2
  exit 1
}

adb -s "$serial" shell "
set -eu
test -f $board_source && test -x $board_source && test ! -L $board_source
test \"\$(readlink -f $board_source)\" = $board_source
source_help=\$($board_source --help)
case \"\$source_help\" in *'--blocks N'*) :;; *) exit 22;; esac
case \"\$source_help\" in *'--post-send-hold-ms'*) :;; *) exit 22;; esac
test -d $board_run_parent && test -w $board_run_parent
test ! -e $board_run_dir && test ! -L $board_run_dir
test -S /run/x5-usb-gadget/bulk.sock
peer_exe=\$(readlink /proc/$expected_peer_pid/exe)
case \"\${peer_exe##*/}\" in x5-bulkd|x5-bulkd-fast) :;; *) exit 21;; esac
" >"$log_dir/board-preflight.txt" 2>"$log_dir/board-preflight.err"
board_no_producer >>"$log_dir/board-preflight.txt" \
  2>>"$log_dir/board-preflight.err"
board_snapshot >"$log_dir/board-before.txt" 2>"$log_dir/board-before.err"

adb -s "$serial" shell "umask 077; mkdir $board_run_dir"
board_dir_created=1

{
  printf 'host: '; print_command "${host_command[@]}"
  printf 'board_source=%s\nboard_run_dir=%s\nserial=%s\n' \
    "$board_source" "$board_run_dir" "$serial"
  printf 'expected_peer_pid=%s blocks=%s duration=%s hard_timeout=%s post_send_hold_ms=%s\n' \
    "$expected_peer_pid" "$blocks" "$duration" "$hard_timeout" \
    "$post_send_hold_ms"
} >"$log_dir/commands.txt"

"${host_command[@]}" >"$log_dir/host-sink.log" 2>&1 &
host_pid=$!
ready_ticks=$((ready_timeout * 10))
for ((tick = 0; tick < ready_ticks; ++tick)); do
  grep -q '^transport_sink=ready ' "$log_dir/host-sink.log" && break
  if ! is_running "$host_pid"; then
    wait_child "$host_pid" host_early_status
    host_pid=
    echo "host sink exited before READY (status=$host_early_status)" >&2
    sed -n '1,200p' "$log_dir/host-sink.log" >&2
    exit 1
  fi
  sleep 0.1
done
grep -q '^transport_sink=ready ' "$log_dir/host-sink.log" || {
  echo "host sink did not report READY within ${ready_timeout}s" >&2
  exit 1
}

# The source starts immediately after READY in this same shell. There is no
# human approval/password pause inside the receiver's first-byte window.
adb -s "$serial" shell "umask 077; $remote_launch" \
  >"$log_dir/adb-launch.log" 2>&1 &
adb_pid=$!

host_status=
adb_status=
deadline=$((SECONDS + hard_timeout))
while [[ -z $host_status || -z $adb_status ]]; do
  if [[ -z $host_status ]] && ! is_running "$host_pid"; then
    wait_child "$host_pid" host_status
    host_pid=
    if ((host_status != 0)); then break; fi
  fi
  if [[ -z $adb_status ]] && ! is_running "$adb_pid"; then
    wait_child "$adb_pid" adb_status
    adb_pid=
    if ((adb_status != 0)); then break; fi
  fi
  if ((SECONDS >= deadline)); then
    echo "paired benchmark exceeded hard timeout ${hard_timeout}s" >&2
    exit 1
  fi
  sleep 0.1
done

[[ -n $host_status && $host_status == 0 ]] || {
  echo "host sink failed with status ${host_status:-running}" >&2
  exit 1
}
[[ -n $adb_status && $adb_status == 0 ]] || {
  echo "board source/ADB launcher failed with status ${adb_status:-running}" >&2
  exit 1
}
run_completed=1
