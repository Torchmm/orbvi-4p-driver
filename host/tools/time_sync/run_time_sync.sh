#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(cd -- "${script_dir}/../../.." && pwd)"
workspace="${project_dir}/host/ros2_ws"
mode="${1:-absolute}"

case "${mode}" in
  absolute)
    require_absolute=true
    target_domain=8
    ;;
  relative)
    require_absolute=false
    target_domain=6
    ;;
  *)
    echo "usage: $0 absolute|relative [additional ROS arguments]" >&2
    exit 2
    ;;
esac
shift || true

if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
  echo "ROS 2 Jazzy setup not found: /opt/ros/jazzy/setup.bash" >&2
  exit 1
fi
if [[ ! -r "${workspace}/install/setup.bash" ]]; then
  echo "time-sync workspace is not built; run host/tools/time_sync/build_time_sync.sh" >&2
  exit 1
fi

# shellcheck disable=SC1091
set +u
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "${workspace}/install/setup.bash"
set -u

echo "mode=${mode}; synchronized output remains suppressed until a usable clock observation model exists" >&2
exec ros2 run orbvi_time_sync orbvi_time_sync_node --ros-args \
  --params-file "${project_dir}/host/ros2_ws/src/orbvi_time_sync/config/time_sync.yaml" \
  -p "mapping.require_absolute:=${require_absolute}" \
  -p "mapping.target_domain:=${target_domain}" "$@"
