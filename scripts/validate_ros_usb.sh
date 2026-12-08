#!/usr/bin/env bash
set -euo pipefail

script_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
root=$(CDPATH= cd -- "$script_dir/.." && pwd)
install_prefix="$root/.build-all/ros/install"
config="$root/host/ros2_ws/src/orbvi_4p_driver/config/orbvi_usb.yaml"
ros_setup=${ROS_SETUP:-/opt/ros/jazzy/setup.bash}
rmw=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}
domain_id=${ROS_DOMAIN_ID:-83}
timeout=90
ready_timeout=20
minimum_images=5
minimum_imu=100
minimum_active_span_seconds=0
minimum_diagnostic_image_groups=
minimum_diagnostic_imu_published=
minimum_usb_bytes=1
imu_qos_depth=4096
dry_run=0
camera_transport=x5us
four_camera_group=0
group_reliability=best_effort
group_depth=2
minimum_group_samples=1

usage() {
  printf '%s\n' \
    'Usage: validate_ros_usb.sh [options]' \
    '  --install-prefix DIR   isolated ROS install prefix' \
    '  --config FILE          reviewed live-USB parameter YAML' \
    '  --raw8-uvc             validate UVC RAW8 images plus Bulk IMU/control' \
    '  --four-camera-group     enable and audit the atomic aggregate Topic' \
    '  --group-reliability Q   best_effort or reliable (default best_effort)' \
    '  --group-depth N         aggregate publisher/subscriber depth (default 2)' \
    '  --minimum-group-samples N required valid aggregate callbacks' \
    '  --timeout SEC          live topic deadline (default 90)' \
    '  --ready-timeout SEC    deadline for USB claim before READY (default 20)' \
    '  --minimum-images N     required samples per camera (default 5)' \
    '  --minimum-imu N        required IMU samples (default 100)' \
    '  --minimum-active-span-seconds N' \
    '                         required IMU timestamp span (default 0)' \
    '  --minimum-diagnostic-image-groups N' \
    '                         required bridge image groups (default: minimum-images)' \
    '  --minimum-diagnostic-imu-published N' \
    '                         required bridge IMU count (default: minimum-imu)' \
    '  --minimum-usb-bytes N  required Bulk-IN bytes before PASS (default 1)' \
    '  --imu-qos-depth N      independent IMU subscriber history (default 4096)' \
    '  --domain-id N          isolated ROS domain (default 83)' \
    '  --rmw NAME             RMW implementation (default rmw_cyclonedds_cpp)' \
    '  --dry-run              print commands without opening USB' \
    '  --help                 show this text' \
    '' \
    'Starts the subscriber first and then the ROS USB bridge. The bridge sends' \
    'X5UC START/KEEPALIVE/STOP over Bulk OUT; the resident board service starts' \
    'and stops Producer on demand. It never changes Gadget state or uses ADB.' \
    'Do not run orbvi_usb_receive or another ROS bridge in parallel.'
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
    --timeout) [[ $# -ge 2 ]] || exit 2; timeout=$2; shift 2 ;;
    --ready-timeout) [[ $# -ge 2 ]] || exit 2; ready_timeout=$2; shift 2 ;;
    --minimum-images) [[ $# -ge 2 ]] || exit 2; minimum_images=$2; shift 2 ;;
    --minimum-imu) [[ $# -ge 2 ]] || exit 2; minimum_imu=$2; shift 2 ;;
    --minimum-active-span-seconds)
      [[ $# -ge 2 ]] || exit 2
      minimum_active_span_seconds=$2
      shift 2
      ;;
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

[[ $timeout =~ ^[1-9][0-9]*$ ]] || { echo "invalid timeout" >&2; exit 2; }
[[ $ready_timeout =~ ^[1-9][0-9]*$ ]] || {
  echo "invalid USB readiness timeout" >&2
  exit 2
}
[[ $minimum_images =~ ^[1-9][0-9]*$ ]] || {
  echo "invalid minimum image count" >&2
  exit 2
}
[[ $minimum_imu =~ ^[1-9][0-9]*$ ]] || {
  echo "invalid minimum IMU count" >&2
  exit 2
}
[[ $minimum_active_span_seconds =~ ^[0-9]+$ ]] || {
  echo "invalid minimum active stream span" >&2
  exit 2
}
if [[ -z $minimum_diagnostic_image_groups ]]; then
  minimum_diagnostic_image_groups=$minimum_images
fi
if [[ -z $minimum_diagnostic_imu_published ]]; then
  minimum_diagnostic_imu_published=$minimum_imu
fi
[[ $minimum_diagnostic_image_groups =~ ^[1-9][0-9]*$ ]] || {
  echo "invalid minimum diagnostic image-group count" >&2
  exit 2
}
[[ $minimum_diagnostic_imu_published =~ ^[1-9][0-9]*$ ]] || {
  echo "invalid minimum diagnostic IMU count" >&2
  exit 2
}
[[ $minimum_usb_bytes =~ ^[1-9][0-9]*$ ]] || {
  echo "invalid minimum USB byte count" >&2
  exit 2
}
[[ $imu_qos_depth =~ ^[1-9][0-9]*$ ]] && ((imu_qos_depth <= 65536)) || {
  echo "IMU QoS depth must be in 1..65536" >&2
  exit 2
}
[[ $domain_id =~ ^[0-9]+$ ]] && ((domain_id <= 232)) || {
  echo "domain ID must be in 0..232" >&2
  exit 2
}
[[ $group_reliability == best_effort || $group_reliability == reliable ]] || {
  echo "group reliability must be best_effort or reliable" >&2
  exit 2
}
[[ $group_depth =~ ^[1-9][0-9]*$ ]] && ((group_depth <= 64)) || {
  echo "group depth must be in 1..64" >&2
  exit 2
}
[[ $minimum_group_samples =~ ^[1-9][0-9]*$ ]] || {
  echo "minimum group samples must be positive" >&2
  exit 2
}
[[ -r $ros_setup ]] || { echo "ROS setup is not readable: $ros_setup" >&2; exit 2; }
[[ -r $install_prefix/local_setup.bash ]] || {
  echo "ROS install is missing: $install_prefix" >&2
  echo "run scripts/build_all.sh --require-ros first" >&2
  exit 2
}
[[ -f $config ]] || { echo "config is not a regular file: $config" >&2; exit 2; }

install_prefix=$(realpath -- "$install_prefix")
config=$(realpath -- "$config")
run_id=$(date -u +%Y%m%dT%H%M%SZ)-$$
log_dir="$root/.build-all/ros-usb-probes/$run_id"
ready_file="$log_dir/usb-ready.json"
probe_command=(
  "$script_dir/ros_topic_probe.py"
  --timeout "$timeout"
  --live-usb
  --minimum-usb-speed-mbps 5000
  --camera-transport "$camera_transport"
  --minimum-images-per-camera "$minimum_images"
  --minimum-imu-samples "$minimum_imu"
  --minimum-active-span-seconds "$minimum_active_span_seconds"
  --minimum-diagnostic-image-groups "$minimum_diagnostic_image_groups"
  --minimum-diagnostic-imu-published "$minimum_diagnostic_imu_published"
  --minimum-usb-bytes "$minimum_usb_bytes"
  --imu-qos-depth "$imu_qos_depth"
  --usb-ready-file "$ready_file"
)
if [[ $camera_transport == uvc-raw8 ]]; then
  probe_command+=(
    --expected-camera-mask 0
    --encoding bayer_grbg8
    --bytes-per-pixel 1
  )
else
  probe_command+=(--expected-camera-mask 0x0f)
fi
node_command=(
  "$script_dir/run_ros_usb.sh"
  --install-prefix "$install_prefix"
  --config "$config"
  --domain-id "$domain_id"
  --rmw "$rmw"
)
audit_summary="$log_dir/four-camera-group.json"
audit_timestamps="$log_dir/four-camera-group-timestamps.csv"
audit_command=(ros2 run orbvi_4p_driver orbvi_four_camera_group_audit
  --ros-args -p "reliability:=$group_reliability" -p "depth:=$group_depth"
  -p "summary_path:=$audit_summary"
  -p "timestamp_csv_path:=$audit_timestamps"
  -p "sync_threshold_ns:=1000000")
if ((four_camera_group)); then
  node_command+=(--four-camera-group --group-depth "$group_depth")
  if [[ $group_reliability == reliable ]]; then
    node_command+=(--group-reliable)
  fi
fi

if ((dry_run)); then
  printf 'RMW_IMPLEMENTATION=%q ROS_DOMAIN_ID=%q ' "$rmw" "$domain_id"
  printf '%q ' "${probe_command[@]}"
  printf '\n'
  printf '%q ' "${node_command[@]}"
  printf '\n'
  if ((four_camera_group)); then
    printf '%q ' "${audit_command[@]}"
    printf '\n'
  fi
  printf '%s\n' 'The ROS bridge requests the board stream automatically over USB.'
  exit 0
fi

command -v setsid >/dev/null 2>&1 || {
  echo "missing required command: setsid" >&2
  exit 2
}
command -v timeout >/dev/null 2>&1 || {
  echo "missing required command: timeout" >&2
  exit 2
}

mkdir -p -- "$log_dir/ros"

set +u
# shellcheck disable=SC1090
source "$ros_setup"
# shellcheck disable=SC1090
source "$install_prefix/local_setup.bash"
set -u

export RMW_IMPLEMENTATION=$rmw
export ROS_DOMAIN_ID=$domain_id
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_LOG_DIR="$log_dir/ros"

probe_pid=
node_pid=
audit_pid=
stop_node() {
  [[ -n $node_pid ]] || return 0
  kill -INT -- "-$node_pid" 2>/dev/null || true
  # UsbBulkSource deliberately gives cancelled libusb transfers up to five
  # seconds to retire. Keep the ROS process grace strictly longer so normal
  # shutdown is not converted into an avoidable SIGTERM/SIGKILL.
  for _ in {1..150}; do
    kill -0 -- "-$node_pid" 2>/dev/null || break
    sleep 0.1
  done
  if kill -0 -- "-$node_pid" 2>/dev/null; then
    kill -TERM -- "-$node_pid" 2>/dev/null || true
    sleep 1
  fi
  if kill -0 -- "-$node_pid" 2>/dev/null; then
    kill -KILL -- "-$node_pid" 2>/dev/null || true
  fi
  wait "$node_pid" 2>/dev/null || true
  node_pid=
}
stop_audit() {
  [[ -n $audit_pid ]] || return 0
  # `ros2 run` is a Python launcher which waits for the actual audit process.
  # Signal the complete session and bound shutdown so a middleware teardown
  # cannot make an otherwise successful hardware run hit the outer timeout.
  kill -INT -- "-$audit_pid" 2>/dev/null || true
  for _ in {1..50}; do
    kill -0 -- "-$audit_pid" 2>/dev/null || break
    sleep 0.1
  done
  if kill -0 -- "-$audit_pid" 2>/dev/null; then
    kill -TERM -- "-$audit_pid" 2>/dev/null || true
    sleep 1
  fi
  if kill -0 -- "-$audit_pid" 2>/dev/null; then
    kill -KILL -- "-$audit_pid" 2>/dev/null || true
  fi
  wait "$audit_pid" 2>/dev/null || true
  audit_pid=
}
stop_children() {
  stop_node
  stop_audit
  if [[ -n $probe_pid ]]; then
    kill -INT "$probe_pid" 2>/dev/null || true
    wait "$probe_pid" 2>/dev/null || true
  fi
}
trap stop_children EXIT INT TERM

# The Python probe has its own deadline, but its ROS shutdown path is external
# middleware code. Wrap the complete process in a second, hard deadline so a
# wedged rclpy shutdown can never leave this validation script waiting forever.
probe_hard_timeout=$((timeout + 10))
timeout --signal=INT --kill-after=5s "${probe_hard_timeout}s" \
  "${probe_command[@]}" >"$log_dir/probe.log" 2>&1 &
probe_pid=$!

if ((four_camera_group)); then
  setsid "${audit_command[@]}" >"$log_dir/four-camera-group.log" 2>&1 &
  audit_pid=$!
fi

# Let the independent best-effort subscribers enter DDS discovery before any
# finite camera run can publish its first image.
sleep 1
setsid "${node_command[@]}" >"$log_dir/node.log" 2>&1 &
node_pid=$!

ready_ticks=$((ready_timeout * 10))
for ((tick = 0; tick < ready_ticks; ++tick)); do
  [[ -f $ready_file ]] && break
  if ! kill -0 "$node_pid" 2>/dev/null; then
    echo "ROS USB bridge exited before claiming USB; node log follows:" >&2
    sed -n '1,240p' "$log_dir/node.log" >&2
    exit 1
  fi
  if ! kill -0 "$probe_pid" 2>/dev/null; then
    echo "ROS topic probe exited before USB became ready; probe log follows:" >&2
    sed -n '1,240p' "$log_dir/probe.log" >&2
    exit 1
  fi
  sleep 0.1
done
if [[ ! -f $ready_file ]]; then
  echo "USB bridge did not report a claimed 5000Mbps connection within ${ready_timeout}s" >&2
  sed -n '1,240p' "$log_dir/node.log" >&2
  exit 1
fi

echo "READY: ROS subscriber and USB-controlled board stream are running; deadline=${timeout}s."
echo "logs=$log_dir"
sed -n '1,160p' "$ready_file"

set +e
wait "$probe_pid"
status=$?
set -e
probe_pid=
stop_node
stop_audit

sed -n '1,360p' "$log_dir/probe.log"
if ((status != 0)); then
  echo "live USB ROS probe failed; node log follows:" >&2
  sed -n '1,360p' "$log_dir/node.log" >&2
  exit "$status"
fi
if ((four_camera_group)); then
  if ! python3 - "$audit_summary" "$minimum_group_samples" <<'PY'
import json
import pathlib
import sys

path = pathlib.Path(sys.argv[1])
minimum = int(sys.argv[2])
data = json.loads(path.read_text())
errors = []
if data.get("groups_valid", 0) < minimum:
    errors.append(f"groups_valid={data.get('groups_valid')} < {minimum}")
if data.get("groups_invalid", -1) != 0:
    errors.append(f"groups_invalid={data.get('groups_invalid')}")
if data.get("group_sequence_reorders", -1) != 0:
    errors.append(f"group_sequence_reorders={data.get('group_sequence_reorders')}")
if errors:
    raise SystemExit("; ".join(errors))
print(json.dumps(data, indent=2, sort_keys=True))
PY
  then
    echo "atomic four-camera DDS audit failed" >&2
    exit 1
  fi
fi
echo "PASS: cross-process four-camera/IMU ROS topics from live 5000Mbps USB"
echo "logs=$log_dir"
