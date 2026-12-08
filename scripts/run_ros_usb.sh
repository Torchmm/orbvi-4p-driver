#!/usr/bin/env bash
set -euo pipefail

script_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
root=$(CDPATH= cd -- "$script_dir/.." && pwd)
install_prefix="$root/.build-all/ros/install"
config="$root/host/ros2_ws/src/orbvi_4p_driver/config/orbvi_usb.yaml"
ros_setup=${ROS_SETUP:-/opt/ros/jazzy/setup.bash}
rmw=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}
rmw_explicit=0
domain_id=${ROS_DOMAIN_ID:-0}
dry_run=0
raw8_uvc=0
four_camera_group=0
group_reliability=best_effort
group_depth=2
group_reliability_explicit=0
group_depth_explicit=0

usage() {
  printf '%s\n' \
    'Usage: run_ros_usb.sh [options]' \
    '  --install-prefix DIR   isolated ROS install prefix' \
    '  --config FILE          reviewed ROS parameter YAML' \
    '  --raw8-uvc             use the reviewed UVC RAW8 + Bulk IMU profile' \
    '  --four-camera-group     enable the atomic /orbvi/four_camera_group topic' \
    '                          (defaults: Fast DDS, best_effort, depth 8)' \
    '  --group-reliable        use reliable QoS for the aggregate topic' \
    '  --group-best-effort     explicitly use best-effort aggregate QoS' \
    '  --group-depth N         aggregate DDS history depth' \
    '  --domain-id N          ROS domain in 0..232' \
    '  --rmw NAME             explicit RMW implementation override' \
    '  --dry-run              print the exact launch command' \
    '  --help                 show this text' \
    '' \
    'This starts the ROS USB bridge. It requests START/KEEPALIVE/STOP from the' \
    'resident board service over Bulk OUT. It never uses sudo, ADB, or changes' \
    'Gadget state. The host USB ACL and resident board service must be ready.'
}

while (($#)); do
  case "$1" in
    --install-prefix) [[ $# -ge 2 ]] || exit 2; install_prefix=$2; shift 2 ;;
    --config) [[ $# -ge 2 ]] || exit 2; config=$2; shift 2 ;;
    --raw8-uvc) raw8_uvc=1; shift ;;
    --four-camera-group) four_camera_group=1; shift ;;
    --group-reliable) group_reliability=reliable; group_reliability_explicit=1; shift ;;
    --group-best-effort) group_reliability=best_effort; group_reliability_explicit=1; shift ;;
    --group-depth) [[ $# -ge 2 ]] || exit 2; group_depth=$2; group_depth_explicit=1; shift 2 ;;
    --domain-id) [[ $# -ge 2 ]] || exit 2; domain_id=$2; shift 2 ;;
    --rmw) [[ $# -ge 2 ]] || exit 2; rmw=$2; rmw_explicit=1; shift 2 ;;
    --dry-run) dry_run=1; shift ;;
    --help|-h) usage; exit 0 ;;
    *) echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

# A FourCameraGroup sample contains four complete 1280x1088 RAW8 images
# (about 5.6 MiB). Keep the aggregate RMW/history defaults, with best-effort
# image delivery. Explicit CLI reliability overrides remain available for
# compatibility experiments.
if ((four_camera_group)); then
  ((rmw_explicit)) || rmw=rmw_fastrtps_cpp
  ((group_reliability_explicit)) || group_reliability=best_effort
  ((group_depth_explicit)) || group_depth=8
fi

if ((raw8_uvc)); then
  config="$root/host/ros2_ws/src/orbvi_4p_driver/config/orbvi_usb_raw8_uvc.yaml"
fi

[[ $domain_id =~ ^[0-9]+$ ]] && ((domain_id <= 232)) || {
  echo "domain ID must be in 0..232" >&2
  exit 2
}
[[ $group_depth =~ ^[1-9][0-9]*$ ]] && ((group_depth <= 64)) || {
  echo "group depth must be in 1..64" >&2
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
set +u
# shellcheck disable=SC1090
source "$ros_setup"
# shellcheck disable=SC1090
source "$install_prefix/local_setup.bash"
set -u

export RMW_IMPLEMENTATION=$rmw
export ROS_DOMAIN_ID=$domain_id
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_LOG_DIR="$root/.build-all/ros-live-logs"
mkdir -p -- "$ROS_LOG_DIR"
group_enabled=false
if ((four_camera_group)); then
  group_enabled=true
fi
command_line=(ros2 launch orbvi_4p_driver orbvi_4p_driver.launch.py "config:=$config"
  "four_camera_group_enabled:=$group_enabled"
  "four_camera_group_reliability:=$group_reliability"
  "four_camera_group_qos_depth:=$group_depth")
if ((dry_run)); then
  printf 'RMW_IMPLEMENTATION=%q ROS_DOMAIN_ID=%q ' "$RMW_IMPLEMENTATION" "$ROS_DOMAIN_ID"
  printf '%q ' "${command_line[@]}"
  printf '\n'
  exit 0
fi
exec "${command_line[@]}"
