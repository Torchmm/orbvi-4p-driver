#!/usr/bin/env bash
set -euo pipefail

script_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
root=$(CDPATH= cd -- "$script_dir/.." && pwd)
stream="$root/artifacts/board_packed_cam4_20261014/cam4-packed-20.x5us"
install_prefix="$root/.build-all/ros/install"
ros_setup=${ROS_SETUP:-/opt/ros/jazzy/setup.bash}
rmw=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}
domain_id=${ROS_DOMAIN_ID:-82}
timeout=60
minimum_images=1
minimum_imu=1000
imu_qos_depth=4096

usage() {
  printf '%s\n' \
    'Usage: validate_ros_replay.sh [options]' \
    '  --stream FILE          four-camera X5US v2 capture' \
    '  --install-prefix DIR   isolated ROS install prefix' \
    '  --timeout SEC          subscriber deadline (default 60)' \
    '  --minimum-images N     required callbacks per camera (default 1)' \
    '  --minimum-imu N        required IMU callbacks (default 1000)' \
    '  --imu-qos-depth N      independent IMU subscriber history (default 4096)' \
    '  --domain-id N          isolated ROS domain (default 82)' \
    '  --rmw NAME             RMW implementation (default rmw_cyclonedds_cpp)' \
    '  --help                 show this text' \
    '' \
    'The subscriber is started before the finite replay so best-effort image' \
    'samples cannot be lost during DDS discovery. This script forces replay' \
    'mode and never opens USB or contacts the board. PASS is not USB evidence.'
}

while (($#)); do
  case "$1" in
    --stream) [[ $# -ge 2 ]] || exit 2; stream=$2; shift 2 ;;
    --install-prefix) [[ $# -ge 2 ]] || exit 2; install_prefix=$2; shift 2 ;;
    --timeout) [[ $# -ge 2 ]] || exit 2; timeout=$2; shift 2 ;;
    --minimum-images) [[ $# -ge 2 ]] || exit 2; minimum_images=$2; shift 2 ;;
    --minimum-imu) [[ $# -ge 2 ]] || exit 2; minimum_imu=$2; shift 2 ;;
    --imu-qos-depth) [[ $# -ge 2 ]] || exit 2; imu_qos_depth=$2; shift 2 ;;
    --domain-id) [[ $# -ge 2 ]] || exit 2; domain_id=$2; shift 2 ;;
    --rmw) [[ $# -ge 2 ]] || exit 2; rmw=$2; shift 2 ;;
    --help|-h) usage; exit 0 ;;
    *) echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

[[ $timeout =~ ^[1-9][0-9]*$ ]] || { echo "invalid timeout" >&2; exit 2; }
[[ $minimum_images =~ ^[1-9][0-9]*$ ]] || {
  echo "invalid minimum image count" >&2
  exit 2
}
[[ $minimum_imu =~ ^[1-9][0-9]*$ ]] || {
  echo "invalid minimum IMU count" >&2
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
[[ -f $stream ]] || { echo "stream is not a regular file: $stream" >&2; exit 2; }
[[ -r $ros_setup ]] || { echo "ROS setup is not readable: $ros_setup" >&2; exit 2; }
[[ -r $install_prefix/local_setup.bash ]] || {
  echo "ROS install is missing: $install_prefix" >&2
  echo "run scripts/build_all.sh --require-ros first" >&2
  exit 2
}
command -v setsid >/dev/null 2>&1 || {
  echo "missing required command: setsid" >&2
  exit 2
}

stream=$(realpath -- "$stream")
install_prefix=$(realpath -- "$install_prefix")
run_id=$(date -u +%Y%m%dT%H%M%SZ)-$$
log_dir="$root/.build-all/ros-replay-probes/$run_id"
mkdir -p -- "$log_dir"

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
mkdir -p -- "$ROS_LOG_DIR"

probe_pid=
node_pid=
stop_node() {
  [[ -n $node_pid ]] || return 0
  # ros2 run may retain the executable as a child. Its dedicated session makes
  # it safe to stop the whole process group without matching unrelated ROS
  # processes owned by the user.
  kill -INT -- "-$node_pid" 2>/dev/null || true
  for _ in {1..20}; do
    kill -0 -- "-$node_pid" 2>/dev/null || break
    sleep 0.1
  done
  if kill -0 -- "-$node_pid" 2>/dev/null; then
    kill -TERM -- "-$node_pid" 2>/dev/null || true
    sleep 0.5
  fi
  if kill -0 -- "-$node_pid" 2>/dev/null; then
    kill -KILL -- "-$node_pid" 2>/dev/null || true
  fi
  wait "$node_pid" 2>/dev/null || true
  node_pid=
}
stop_children() {
  stop_node
  if [[ -n $probe_pid ]]; then
    kill -INT "$probe_pid" 2>/dev/null || true
    wait "$probe_pid" 2>/dev/null || true
  fi
}
trap stop_children EXIT INT TERM

"$script_dir/ros_topic_probe.py" --timeout "$timeout" \
  --require-replay-diagnostic \
  --minimum-images-per-camera "$minimum_images" \
  --minimum-imu-samples "$minimum_imu" \
  --imu-qos-depth "$imu_qos_depth" >"$log_dir/probe.log" 2>&1 &
probe_pid=$!

# Give the independent subscriber participant time to enter discovery before
# finite best-effort samples begin. The probe itself still enforces timeout.
sleep 1
setsid ros2 run orbvi_4p_driver orbvi_4p_driver_node --ros-args \
  -p transport.mode:=replay \
  -p time.selection_policy:=auto_device_or_host \
  -p "transport.replay_path:=$stream" \
  -p transport.replay_chunk_bytes:=262144 \
  -p transport.replay_chunk_delay_ms:=50 \
  -p time.calibration_samples:=32 \
  -p qos.sensor_depth:=8 \
  -p 'cameras.rotation_degrees:=[90,90,90,90]' \
  >"$log_dir/node.log" 2>&1 &
node_pid=$!

set +e
wait "$probe_pid"
status=$?
set -e
probe_pid=
stop_node

sed -n '1,260p' "$log_dir/probe.log"
if ((status != 0)); then
  echo "ROS replay probe failed; node log follows:" >&2
  sed -n '1,260p' "$log_dir/node.log" >&2
  exit "$status"
fi
echo "PASS: cross-process typed ROS topics; OFFLINE replay, not live USB"
echo "logs=$log_dir"
