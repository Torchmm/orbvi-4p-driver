#!/usr/bin/env bash
set -euo pipefail
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
setup=${ROS_SETUP:-/opt/ros/jazzy/setup.bash}
run_tests=0
if [[ ${1:-} == --help || ${1:-} == -h ]]; then
  echo 'Usage: host/build_ros.sh [--test] [additional colcon build arguments]'
  exit 0
fi
if [[ ${1:-} == --test ]]; then run_tests=1; shift; fi
[[ -r $setup ]] || { echo "ROS setup not found: $setup" >&2; exit 2; }
set +u
source "$setup"
set -u
command -v colcon >/dev/null || { echo 'colcon not found' >&2; exit 2; }
cd "$here/ros2_ws"
colcon build --base-paths src "$@"
if [[ $run_tests == 1 ]]; then
  colcon test --return-code-on-test-failure --event-handlers console_direct+
  colcon test-result --verbose
fi
