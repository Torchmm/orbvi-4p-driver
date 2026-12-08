#!/usr/bin/env bash
set -euo pipefail

script_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
root=$(CDPATH= cd -- "$script_dir/.." && pwd)
validate_script=${ORBVI_SOAK_VALIDATE_SCRIPT:-"$script_dir/validate_ros_usb.sh"}
postflight_script="$script_dir/check_ros_usb_soak.py"
usb_sysfs_root=${ORBVI_SOAK_USB_SYSFS_ROOT:-/sys/bus/usb/devices}
soak_lock=${ORBVI_SOAK_LOCK_FILE:-"$root/.build-all/.ros-usb-soak.lock"}

install_prefix="$root/.build-all/ros/install"
config="$root/host/ros2_ws/src/orbvi_4p_driver/config/orbvi_usb.yaml"
evidence_root="$root/.build-all/ros-usb-soak"
rmw=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}
domain_id=${ROS_DOMAIN_ID:-83}

duration=1800
expected_camera_hz=10
ready_timeout=20
producer_start_grace=30
cleanup_grace=30
monitor_interval=5
minimum_images=8
minimum_imu=
minimum_diagnostic_image_groups=
minimum_diagnostic_imu_published=
minimum_usb_bytes=
imu_qos_depth=4096
dry_run=0
camera_transport=x5us
four_camera_group=0
group_reliability=best_effort
group_depth=2
minimum_group_samples=

usage() {
  printf '%s\n' \
    'Usage: validate_ros_usb_soak.sh [options]' \
    '  --install-prefix DIR   isolated ROS install prefix' \
    '  --config FILE          reviewed live-USB parameter YAML' \
    '  --raw8-uvc             soak UVC RAW8 images plus Bulk IMU/control' \
    '  --four-camera-group     enable cross-process atomic group audit' \
    '  --group-reliability Q   best_effort or reliable' \
    '  --group-depth N         aggregate QoS depth (default 2)' \
    '  --minimum-group-samples N valid aggregate callbacks' \
    '  --evidence-root DIR    parent for a unique evidence directory' \
    '  --duration SEC         minimum wall-clock soak (default 1800)' \
    '  --expected-camera-hz N expected board trigger rate 1..30 (default 10)' \
    '  --ready-timeout SEC    USB claim deadline (default 20)' \
    '  --producer-start-grace SEC' \
    '                         USB-controlled Producer startup allowance (default 30)' \
    '  --cleanup-grace SEC    graceful host cleanup allowance (default 30)' \
    '  --monitor-interval SEC resource/USB sample period (default 5)' \
    '  --minimum-images N     subscriber callbacks per camera (default 8)' \
    '  --minimum-imu N        subscriber IMU callbacks (default 1.7M/1800s scaled)' \
    '  --minimum-diagnostic-image-groups N' \
    '                         bridge groups (default duration*expected-camera-hz)' \
    '  --minimum-diagnostic-imu-published N' \
    '                         bridge IMU count (default 1700000 at 1800s)' \
    '  --minimum-usb-bytes N  Bulk-IN bytes (transport-specific default)' \
    '  --imu-qos-depth N      probe IMU KEEP_LAST depth (default 4096)' \
    '  --domain-id N          isolated ROS domain (default 83)' \
    '  --rmw NAME             RMW implementation' \
    '  --dry-run              print the exact bounded plan; create nothing' \
    '  --help                 show this text' \
    '' \
    'The ROS bridge requests START/KEEPALIVE/STOP over USB; this wrapper never' \
    'uses ADB or changes Gadget state. Python image subscribers release after' \
    'their callback threshold; sustained publication is audited through bridge' \
    'counters, USB bytes, IMU timestamps and board-side evidence.'
}

while (($#)); do
  case "$1" in
    --install-prefix) [[ $# -ge 2 ]] || exit 2; install_prefix=$2; shift 2 ;;
    --config) [[ $# -ge 2 ]] || exit 2; config=$2; shift 2 ;;
    --raw8-uvc) camera_transport=uvc-raw8; shift ;;
    --four-camera-group) four_camera_group=1; shift ;;
    --group-reliability) [[ $# -ge 2 ]] || exit 2; group_reliability=$2; shift 2 ;;
    --group-depth) [[ $# -ge 2 ]] || exit 2; group_depth=$2; shift 2 ;;
    --minimum-group-samples)
      [[ $# -ge 2 ]] || exit 2
      minimum_group_samples=$2
      shift 2
      ;;
    --evidence-root) [[ $# -ge 2 ]] || exit 2; evidence_root=$2; shift 2 ;;
    --duration) [[ $# -ge 2 ]] || exit 2; duration=$2; shift 2 ;;
    --expected-camera-hz) [[ $# -ge 2 ]] || exit 2; expected_camera_hz=$2; shift 2 ;;
    --ready-timeout) [[ $# -ge 2 ]] || exit 2; ready_timeout=$2; shift 2 ;;
    --producer-start-grace)
      [[ $# -ge 2 ]] || exit 2
      producer_start_grace=$2
      shift 2
      ;;
    --cleanup-grace) [[ $# -ge 2 ]] || exit 2; cleanup_grace=$2; shift 2 ;;
    --monitor-interval)
      [[ $# -ge 2 ]] || exit 2
      monitor_interval=$2
      shift 2
      ;;
    --minimum-images) [[ $# -ge 2 ]] || exit 2; minimum_images=$2; shift 2 ;;
    --minimum-imu) [[ $# -ge 2 ]] || exit 2; minimum_imu=$2; shift 2 ;;
    --minimum-diagnostic-image-groups)
      [[ $# -ge 2 ]] || exit 2
      minimum_diagnostic_image_groups=$2
      shift 2
      ;;
    --minimum-diagnostic-imu-published)
      [[ $# -ge 2 ]] || exit 2
      minimum_diagnostic_imu_published=$2
      shift 2
      ;;
    --minimum-usb-bytes)
      [[ $# -ge 2 ]] || exit 2
      minimum_usb_bytes=$2
      shift 2
      ;;
    --imu-qos-depth)
      [[ $# -ge 2 ]] || exit 2
      imu_qos_depth=$2
      shift 2
      ;;
    --domain-id) [[ $# -ge 2 ]] || exit 2; domain_id=$2; shift 2 ;;
    --rmw) [[ $# -ge 2 ]] || exit 2; rmw=$2; shift 2 ;;
    --dry-run) dry_run=1; shift ;;
    --help|-h) usage; exit 0 ;;
    *) echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

if [[ $camera_transport == uvc-raw8 ]]; then
  config="$root/host/ros2_ws/src/orbvi_4p_driver/config/orbvi_usb_raw8_uvc.yaml"
fi

positive_integer() {
  [[ $1 =~ ^[1-9][0-9]*$ ]]
}

positive_integer "$duration" || { echo "invalid soak duration" >&2; exit 2; }
positive_integer "$expected_camera_hz" && ((expected_camera_hz <= 30)) || {
  echo "expected camera rate must be in 1..30" >&2; exit 2;
}
positive_integer "$ready_timeout" || { echo "invalid ready timeout" >&2; exit 2; }
positive_integer "$producer_start_grace" || {
  echo "invalid Producer start grace" >&2
  exit 2
}
positive_integer "$cleanup_grace" || { echo "invalid cleanup grace" >&2; exit 2; }
positive_integer "$monitor_interval" && ((monitor_interval <= 3600)) || {
  echo "monitor interval must be in 1..3600" >&2
  exit 2
}
positive_integer "$minimum_images" || { echo "invalid minimum image count" >&2; exit 2; }
if [[ -z $minimum_imu ]]; then
  minimum_imu=$(((duration * 1700000 + 1799) / 1800))
fi
positive_integer "$minimum_imu" || { echo "invalid minimum IMU count" >&2; exit 2; }
positive_integer "$imu_qos_depth" && ((imu_qos_depth <= 65536)) || {
  echo "IMU QoS depth must be in 1..65536" >&2
  exit 2
}
[[ $group_reliability == best_effort || $group_reliability == reliable ]] || {
  echo "group reliability must be best_effort or reliable" >&2
  exit 2
}
positive_integer "$group_depth" && ((group_depth <= 64)) || {
  echo "group depth must be in 1..64" >&2
  exit 2
}
[[ $domain_id =~ ^[0-9]+$ ]] && ((domain_id <= 232)) || {
  echo "domain ID must be in 0..232" >&2
  exit 2
}
[[ -x $validate_script && -f $validate_script ]] || {
  echo "validator is not executable: $validate_script" >&2
  exit 2
}
[[ -x $postflight_script && -f $postflight_script ]] || {
  echo "postflight auditor is not executable: $postflight_script" >&2
  exit 2
}

# Four 1280x1088 RAW10 packed frames contain 6,963,200 payload bytes/group.
packed_image_bytes_per_group=6963200
if [[ -z $minimum_diagnostic_image_groups ]]; then
  minimum_diagnostic_image_groups=$((duration * expected_camera_hz))
fi
if [[ -z $minimum_group_samples ]]; then
  minimum_group_samples=$((duration * expected_camera_hz * 97 / 100))
  ((minimum_group_samples > 0)) || minimum_group_samples=1
fi
if [[ -z $minimum_diagnostic_imu_published ]]; then
  # Scale the reviewed 1.7M/1800s floor for short offline exercises as well.
  minimum_diagnostic_imu_published=$(((duration * 1700000 + 1799) / 1800))
fi
if [[ -z $minimum_usb_bytes ]]; then
  if [[ $camera_transport == uvc-raw8 ]]; then
    # Images are counted by the separate UVC diagnostic; this is a conservative
    # floor for the independent X5US IMU/session Bulk-IN path.
    minimum_usb_bytes=$((minimum_diagnostic_imu_published * 64))
  else
    minimum_usb_bytes=$((minimum_diagnostic_image_groups * packed_image_bytes_per_group))
  fi
fi
positive_integer "$minimum_diagnostic_image_groups" || {
  echo "invalid minimum diagnostic image-group count" >&2
  exit 2
}
positive_integer "$minimum_diagnostic_imu_published" || {
  echo "invalid minimum diagnostic IMU count" >&2
  exit 2
}
positive_integer "$minimum_usb_bytes" || {
  echo "invalid minimum USB byte count" >&2
  exit 2
}
positive_integer "$minimum_group_samples" || {
  echo "invalid minimum aggregate group count" >&2
  exit 2
}

# The probe timeout includes USB readiness and bounded board-service startup.
# The outer timeout is a final bound even if a child wedges.
probe_timeout=$((duration + ready_timeout + producer_start_grace))
hard_timeout=$((probe_timeout + cleanup_grace + 15))
run_id=$(date -u +%Y%m%dT%H%M%SZ)-$$
evidence_dir="$evidence_root/$run_id"
validate_log="$evidence_dir/validate.log"
resource_log="$evidence_dir/resources.log"
usb_log="$evidence_dir/usb-monitor.log"

validate_command=(
  "$validate_script"
  --install-prefix "$install_prefix"
  --config "$config"
  --timeout "$probe_timeout"
  --ready-timeout "$ready_timeout"
  --minimum-images "$minimum_images"
  --minimum-imu "$minimum_imu"
  --minimum-active-span-seconds "$duration"
  --minimum-diagnostic-image-groups "$minimum_diagnostic_image_groups"
  --minimum-diagnostic-imu-published "$minimum_diagnostic_imu_published"
  --minimum-usb-bytes "$minimum_usb_bytes"
  --imu-qos-depth "$imu_qos_depth"
  --domain-id "$domain_id"
  --rmw "$rmw"
)
if [[ $camera_transport == uvc-raw8 ]]; then
  validate_command+=(--raw8-uvc)
fi
if ((four_camera_group)); then
  validate_command+=(--four-camera-group
    --group-reliability "$group_reliability"
    --group-depth "$group_depth"
    --minimum-group-samples "$minimum_group_samples")
fi

print_plan() {
  printf '%s\n' \
    "camera_transport=$camera_transport" \
    "soak_duration_sec=$duration" \
    "probe_timeout_sec=$probe_timeout" \
    "hard_timeout_sec=$hard_timeout" \
    "monitor_interval_sec=$monitor_interval" \
    "minimum_diagnostic_image_groups=$minimum_diagnostic_image_groups" \
    "minimum_diagnostic_imu_published=$minimum_diagnostic_imu_published" \
    "minimum_usb_bytes=$minimum_usb_bytes" \
    "minimum_subscriber_images_per_camera=$minimum_images" \
    "minimum_subscriber_imu=$minimum_imu" \
    "four_camera_group_enabled=$four_camera_group" \
    "group_reliability=$group_reliability" \
    "group_depth=$group_depth" \
    "minimum_group_samples=$minimum_group_samples" \
    "evidence_dir=$evidence_dir"
  printf 'validator_command='
  printf '%q ' "${validate_command[@]}"
  printf '\n'
  printf '%s\n' \
    'monitoring=periodic_process_memory_load_and_read_only_usb_topology' \
    'payload_capture=disabled' \
    'board_action=X5UC_START_KEEPALIVE_STOP_over_USB_only'
}

if ((dry_run)); then
  printf '%s\n' 'DRY RUN: no directory, ROS process, USB access, or board action performed.'
  print_plan
  exit 0
fi

for required_command in setsid timeout tail ps awk cp flock python3 find; do
  command -v "$required_command" >/dev/null 2>&1 || {
    echo "missing required command: $required_command" >&2
    exit 2
  }
done

umask 027
mkdir -p -- "$root/.build-all" "$evidence_root"
exec {soak_lock_fd}>"$soak_lock"
if ! flock -n "$soak_lock_fd"; then
  echo "another ROS USB soak wrapper owns: $soak_lock" >&2
  exit 2
fi
if ! mkdir -- "$evidence_dir"; then
  echo "refusing non-unique evidence directory: $evidence_dir" >&2
  exit 2
fi
print_plan >"$evidence_dir/plan.txt"
printf 'RUNNING\n' >"$evidence_dir/result.txt"
printf 'started_utc=%s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)" >"$evidence_dir/timing.env"
touch -- "$evidence_dir/validator-start.marker"

sample_resources() {
  {
    printf '\n=== utc=%s epoch=%s ===\n' \
      "$(date -u +%Y-%m-%dT%H:%M:%SZ)" "$(date +%s)"
    printf 'loadavg: '
    cat /proc/loadavg 2>/dev/null || printf 'unavailable\n'
    awk '/^(MemTotal|MemAvailable|Buffers|Cached|SwapTotal|SwapFree):/ {print}' \
      /proc/meminfo 2>/dev/null || true
    ps -eo pid,ppid,etimes,pcpu,pmem,rss,vsz,stat,comm,args --sort=pid 2>/dev/null |
      awk 'NR == 1 || /orbvi_usb|ros_topic_probe|validate_ros_usb/' || true
  } >>"$resource_log"
}

sample_usb() {
  local usb_device vendor product attribute value
  {
    printf '\n=== utc=%s epoch=%s ===\n' \
      "$(date -u +%Y-%m-%dT%H:%M:%SZ)" "$(date +%s)"
    if command -v lsusb >/dev/null 2>&1; then
      printf '%s\n' '-- lsusb -t --'
      timeout --signal=TERM --kill-after=1s 5s lsusb -t 2>&1 || true
      printf '%s\n' '-- lsusb -d 3652:1056 --'
      timeout --signal=TERM --kill-after=1s 5s lsusb -d 3652:1056 2>&1 || true
    else
      printf '%s\n' 'lsusb unavailable'
    fi
    printf '%s\n' '-- matching sysfs devices --'
    for usb_device in "$usb_sysfs_root"/*; do
      [[ -r $usb_device/idVendor && -r $usb_device/idProduct ]] || continue
      read -r vendor <"$usb_device/idVendor" || continue
      read -r product <"$usb_device/idProduct" || continue
      [[ $vendor == 3652 && $product == 1056 ]] || continue
      printf 'device=%s' "$usb_device"
      for attribute in speed busnum devnum devpath bConfigurationValue; do
        if [[ -r $usb_device/$attribute ]]; then
          read -r value <"$usb_device/$attribute" || value=unreadable
          printf ' %s=%s' "$attribute" "$value"
        fi
      done
      printf '\n'
    done
  } >>"$usb_log"
}

monitor_loop() {
  local target_pid=$1 tick sample_started sample_elapsed sleep_ticks
  while kill -0 "$target_pid" 2>/dev/null; do
    sample_started=$SECONDS
    sample_resources
    sample_usb
    sample_elapsed=$((SECONDS - sample_started))
    if ((sample_elapsed < monitor_interval)); then
      sleep_ticks=$(((monitor_interval - sample_elapsed) * 10))
    else
      sleep_ticks=0
    fi
    for ((tick = 0; tick < sleep_ticks; ++tick)); do
      kill -0 "$target_pid" 2>/dev/null || return 0
      sleep 0.1
    done
  done
}

validator_pid=
monitor_pid=
tail_pid=
evidence_active=1

stop_process_group() {
  local group_leader=$1 tick grace_ticks
  [[ -n $group_leader ]] || return 0
  kill -0 -- "-$group_leader" 2>/dev/null || {
    wait "$group_leader" 2>/dev/null || true
    return 0
  }
  kill -INT -- "-$group_leader" 2>/dev/null || true
  grace_ticks=$((cleanup_grace * 10))
  for ((tick = 0; tick < grace_ticks; ++tick)); do
    kill -0 -- "-$group_leader" 2>/dev/null || break
    sleep 0.1
  done
  if kill -0 -- "-$group_leader" 2>/dev/null; then
    kill -TERM -- "-$group_leader" 2>/dev/null || true
    sleep 1
  fi
  if kill -0 -- "-$group_leader" 2>/dev/null; then
    kill -KILL -- "-$group_leader" 2>/dev/null || true
  fi
  wait "$group_leader" 2>/dev/null || true
}

wait_bounded_child() {
  local child_pid=$1 timeout_seconds=$2 tick max_ticks status
  max_ticks=$((timeout_seconds * 10))
  for ((tick = 0; tick < max_ticks; ++tick)); do
    kill -0 "$child_pid" 2>/dev/null || break
    sleep 0.1
  done
  if kill -0 "$child_pid" 2>/dev/null; then
    kill -TERM "$child_pid" 2>/dev/null || true
    sleep 0.5
  fi
  if kill -0 "$child_pid" 2>/dev/null; then
    kill -KILL "$child_pid" 2>/dev/null || true
    wait "$child_pid" 2>/dev/null || true
    return 124
  fi
  wait "$child_pid"
  status=$?
  return "$status"
}

cleanup_children() {
  local saved_status=$?
  trap - EXIT INT TERM
  if [[ -n $validator_pid ]]; then
    stop_process_group "$validator_pid"
    validator_pid=
  fi
  if [[ -n $monitor_pid ]]; then
    kill "$monitor_pid" 2>/dev/null || true
    wait_bounded_child "$monitor_pid" 8 2>/dev/null || true
    monitor_pid=
  fi
  if [[ -n $tail_pid ]]; then
    kill "$tail_pid" 2>/dev/null || true
    wait_bounded_child "$tail_pid" 5 2>/dev/null || true
    tail_pid=
  fi
  exit "$saved_status"
}

record_signal_and_exit() {
  local name=$1 status=$2
  if ((evidence_active)); then
    printf 'INTERRUPTED signal=%s status=%s\n' "$name" "$status" \
      >"$evidence_dir/result.txt"
  fi
  exit "$status"
}

trap cleanup_children EXIT
trap 'record_signal_and_exit INT 130' INT
trap 'record_signal_and_exit TERM 143' TERM

start_epoch=$(date +%s)
start_monotonic_ns=$(python3 -c 'import time; print(time.monotonic_ns())')
setsid timeout --signal=INT --kill-after="${cleanup_grace}s" \
  "${hard_timeout}s" "${validate_command[@]}" \
  >"$validate_log" 2>&1 {soak_lock_fd}>&- &
validator_pid=$!
monitor_loop "$validator_pid" {soak_lock_fd}>&- &
monitor_pid=$!
tail --pid="$validator_pid" -n +1 -f -- "$validate_log" \
  {soak_lock_fd}>&- &
tail_pid=$!

set +e
wait "$validator_pid"
validator_status=$?
set -e
validator_group_leaked=0
if kill -0 -- "-$validator_pid" 2>/dev/null; then
  validator_group_leaked=1
  stop_process_group "$validator_pid"
fi
validator_pid=

set +e
wait_bounded_child "$tail_pid" 5
tail_status=$?
set -e
tail_pid=
set +e
wait_bounded_child "$monitor_pid" 8
monitor_status=$?
set -e
monitor_pid=
# Record one final read-only snapshot after the ROS bridge has released USB.
sample_resources
sample_usb

end_epoch=$(date +%s)
end_monotonic_ns=$(python3 -c 'import time; print(time.monotonic_ns())')
elapsed_ns=$((end_monotonic_ns - start_monotonic_ns))
elapsed=$((elapsed_ns / 1000000000))
child_evidence_dir=$(sed -n 's/^logs=//p' "$validate_log" | tail -n 1)
if [[ -z $child_evidence_dir || ! -d $child_evidence_dir ]]; then
  mapfile -t new_probe_dirs < <(
    find "$root/.build-all/ros-usb-probes" -mindepth 1 -maxdepth 1 \
      -type d -newer "$evidence_dir/validator-start.marker" -print \
      2>/dev/null || true
  )
  if [[ ${#new_probe_dirs[@]} -eq 1 ]]; then
    child_evidence_dir=${new_probe_dirs[0]}
  fi
fi
printf '%s\n' "$child_evidence_dir" >"$evidence_dir/child-evidence-dir.txt"
if [[ -n $child_evidence_dir && -d $child_evidence_dir ]]; then
  mkdir -- "$evidence_dir/ros-usb-probe"
  for evidence_file in probe.log node.log usb-ready.json \
    four-camera-group.log four-camera-group.json \
    four-camera-group-timestamps.csv; do
    if [[ -f $child_evidence_dir/$evidence_file ]]; then
      cp -- "$child_evidence_dir/$evidence_file" \
        "$evidence_dir/ros-usb-probe/$evidence_file"
    fi
  done
fi

final_status=$validator_status
result=FAIL
reason=validator_exit_$validator_status
if ((validator_status == 0)); then
  # The probe now gates success on this actual IMU header timestamp span, so
  # postflight verifies the data window rather than wrapper startup time.
  minimum_span_seconds=$duration
  # Sampling itself performs bounded lsusb/sysfs/process reads and can consume
  # part of an interval.  A run covering the full monotonic duration may
  # therefore contain one fewer periodic sample than duration/interval when
  # the division is exact.  The final snapshot still closes the time span;
  # require every complete interval strictly inside the requested duration.
  minimum_monitor_samples=$(((duration - 1) / monitor_interval))
  ((minimum_monitor_samples >= 2)) || minimum_monitor_samples=2
  set +e
  timeout --signal=TERM --kill-after=2s 30s "$postflight_script" \
    "$evidence_dir/ros-usb-probe/probe.log" \
    --minimum-span-seconds "$minimum_span_seconds" \
    --minimum-image-groups "$minimum_diagnostic_image_groups" \
    --minimum-imu "$minimum_diagnostic_imu_published" \
    --minimum-usb-bytes "$minimum_usb_bytes" \
    --minimum-image-samples "$minimum_images" \
    --minimum-imu-samples "$minimum_imu" \
    --usb-monitor-log "$usb_log" \
    --resource-log "$resource_log" \
    --minimum-monitor-samples "$minimum_monitor_samples" \
    --camera-transport "$camera_transport" \
    >"$evidence_dir/postflight.json"
  postflight_status=$?
  set -e
  acceptance_groups=$((duration * expected_camera_hz))
  acceptance_imu=$(((duration * 1700000 + 1799) / 1800))
  if [[ $camera_transport == uvc-raw8 ]]; then
    acceptance_usb_bytes=$((acceptance_imu * 64))
  else
    acceptance_usb_bytes=$((acceptance_groups * packed_image_bytes_per_group))
  fi
  if ((validator_group_leaked != 0)); then
    final_status=1
    reason=validator_process_group_leaked
  elif ((tail_status != 0)); then
    final_status=1
    reason="log_tail_exit_$tail_status"
  elif ((monitor_status != 0)); then
    final_status=1
    reason="monitor_exit_$monitor_status"
  elif ((postflight_status != 0)); then
    final_status=1
    reason="strict_postflight_exit_$postflight_status"
  elif ((elapsed < duration)); then
    final_status=1
    reason="elapsed_${elapsed}s_below_required_${duration}s"
  elif ((duration < 1800 ||
          minimum_diagnostic_image_groups < acceptance_groups ||
          minimum_diagnostic_imu_published < acceptance_imu ||
          minimum_images < 8 ||
          minimum_imu < acceptance_imu ||
          minimum_usb_bytes < acceptance_usb_bytes)); then
    result=NON_ACCEPTANCE_TEST_PASS
    reason=short_or_reduced_threshold_test
  else
    result=HOST_PASS_AWAITING_BOARD_EVIDENCE
    reason=host_thresholds_duration_and_postflight_met
  fi
fi

{
  printf 'result=%s\n' "$result"
  printf 'reason=%s\n' "$reason"
  printf 'validator_status=%s\n' "$validator_status"
  printf 'elapsed_sec=%s\n' "$elapsed"
  printf 'required_duration_sec=%s\n' "$duration"
  printf 'elapsed_monotonic_ns=%s\n' "$elapsed_ns"
  printf 'monitor_status=%s\n' "$monitor_status"
  printf 'tail_status=%s\n' "$tail_status"
  printf 'validator_group_leaked=%s\n' "$validator_group_leaked"
  printf 'started_epoch=%s\n' "$start_epoch"
  printf 'ended_epoch=%s\n' "$end_epoch"
  printf 'ended_utc=%s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)"
} >>"$evidence_dir/timing.env"
printf '%s reason=%s elapsed_sec=%s\n' "$result" "$reason" "$elapsed" \
  >"$evidence_dir/result.txt"

printf '%s\n' \
  "result=$result" \
  "reason=$reason" \
  "elapsed_sec=$elapsed" \
  "evidence=$evidence_dir"
exit "$final_status"
