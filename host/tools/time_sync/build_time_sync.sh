#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(cd -- "${script_dir}/../../.." && pwd)"
build_dir="${project_dir}/.build-time-sync"
ros_workspace="${project_dir}/host/ros2_ws"
run_tests=0

if [[ "${1:-}" == "--test" ]]; then
  run_tests=1
  shift
fi
if [[ "$#" -ne 0 ]]; then
  echo "usage: $0 [--test]" >&2
  exit 2
fi

cmake -S "${project_dir}" -B "${build_dir}" \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=ON \
  -DCMAKE_CXX_FLAGS=-Werror
cmake --build "${build_dir}" \
  --target orbvi_time_sync_analyze orbvi_clock_domains_probe \
           orbvi_gnss_observer_tool \
           orbvi_ntpd_observer_tool test_clock_sync \
           test_sensor_event_sync test_board_clock_sync \
           test_gnss_observer test_ntpd_observer \
  --parallel "${ORBVI_BUILD_JOBS:-2}"

if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
  echo "ROS 2 Jazzy setup not found: /opt/ros/jazzy/setup.bash" >&2
  exit 1
fi
# shellcheck disable=SC1091
set +u
source /opt/ros/jazzy/setup.bash
set -u
cd "${ros_workspace}"
colcon build --packages-up-to orbvi_time_sync \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS=-Werror

if [[ "${run_tests}" -eq 1 ]]; then
  ctest --test-dir "${build_dir}" --output-on-failure \
    -R 'clock_sync|sensor_event_sync|board_clock_sync|gnss_observer|ntpd_observer|gnss_adb_supervisor|time_sync_analyze'
  colcon test --packages-select orbvi_time_sync_msgs orbvi_time_sync
  colcon test-result --verbose
fi

echo "time-sync build complete"
