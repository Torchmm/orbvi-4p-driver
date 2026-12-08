#!/usr/bin/env bash
set -euo pipefail

script_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
root=$(CDPATH= cd -- "$script_dir/.." && pwd)
build_root="$root/.build-all"
jobs=$(getconf _NPROCESSORS_ONLN 2>/dev/null || printf '1\n')
board_mode=auto
ros_mode=auto

usage() {
  cat <<'EOF'
Usage: build_all.sh [options]
  --build-root DIR   local build root (default .build-all)
  --jobs N           parallel build jobs (default online CPU count)
  --skip-board       do not attempt the AArch64 cross-build
  --require-board    fail if the cross compiler/BSP inputs are unavailable
  --skip-ros         do not attempt the ROS 2 build and tests
  --require-ros      fail if ROS 2 Jazzy/colcon is unavailable
  --help             show this text

The host build and deterministic tests always run. Board and ROS builds run
when their toolchains are available, or are enforced with --require-*. This
script writes only below the selected local build root. It never uses sudo,
opens USB, contacts the board, installs files, stops services, or changes the
Gadget, UDC, device tree, boot files, or ROS source tree.

Optional environment:
  HOST_CXX       host C++ compiler passed to CMake and board host tests
  BOARD_CXX      AArch64 compiler (default aarch64-linux-gnu-g++)
  BOARD_LD_LIBRARY_PATH
                 host runtime path needed only by a bundled cross compiler
  HBN_ROOT       X5 BSP include/library root
  SYSROOT        AArch64 target sysroot used by board/build-board.sh
  ROS_SETUP      ROS setup file (default /opt/ros/jazzy/setup.bash)
EOF
}

while (($#)); do
  case "$1" in
    --build-root)
      [[ $# -ge 2 ]] || { echo "--build-root requires a value" >&2; exit 2; }
      build_root=$2
      shift 2
      ;;
    --jobs)
      [[ $# -ge 2 ]] || { echo "--jobs requires a value" >&2; exit 2; }
      jobs=$2
      shift 2
      ;;
    --skip-board) board_mode=skip; shift ;;
    --require-board) board_mode=require; shift ;;
    --skip-ros) ros_mode=skip; shift ;;
    --require-ros) ros_mode=require; shift ;;
    --help|-h) usage; exit 0 ;;
    *) echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

if [[ ! $jobs =~ ^[1-9][0-9]*$ || $jobs -gt 256 ]]; then
  echo "--jobs must be an integer in 1..256" >&2
  exit 2
fi
if [[ -z $build_root || $build_root == / ]]; then
  echo "refusing unsafe build root: ${build_root:-<empty>}" >&2
  exit 2
fi

mkdir -p -- "$build_root"
build_root=$(CDPATH= cd -- "$build_root" && pwd)

for command_name in cmake ctest; do
  if ! command -v "$command_name" >/dev/null 2>&1; then
    echo "missing required host command: $command_name" >&2
    exit 2
  fi
done

echo "== Host Release/-Werror build and CTest =="
host_cmake=(cmake -S "$root" -B "$build_root/host"
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS=-Werror)
if [[ -n ${HOST_CXX:-} ]]; then
  host_cmake+=("-DCMAKE_CXX_COMPILER=$HOST_CXX")
fi
"${host_cmake[@]}"
cmake --build "$build_root/host" --parallel "$jobs"
ctest --test-dir "$build_root/host" --output-on-failure

echo "== Standalone board-source host tests =="
host_test_env=(env "BUILD_DIR=$build_root/board-host-tests")
if [[ -n ${HOST_CXX:-} ]]; then
  host_test_env+=("CXX=$HOST_CXX")
fi
"${host_test_env[@]}" "$root/board/build-host-tests.sh"

board_cxx=${BOARD_CXX:-aarch64-linux-gnu-g++}
default_sdk="$root/board/vendor/x5"
board_sdk=${HBN_ROOT:-$default_sdk}
board_ready=1
if ! command -v "$board_cxx" >/dev/null 2>&1; then
  board_ready=0
fi
for required in \
  "$board_sdk/include/hbn_api.h" \
  "$board_sdk/include/hb_camera_interface.h" \
  "$board_sdk/include/hb_mem_mgr.h" \
  "$board_sdk/include/isp_feature/isp_pattern.h" \
  "$board_sdk/lib/libcam.so" \
  "$board_sdk/lib/libvpf.so" \
  "$board_sdk/lib/libhbmem.so" \
  "$board_sdk/lib/libalog.so"
do
  [[ -e $required ]] || board_ready=0
done

case "$board_mode:$board_ready" in
  skip:*)
    echo "== AArch64 board build: skipped by request =="
    ;;
  require:0)
    echo "AArch64 compiler or X5 BSP inputs unavailable; --require-board was set" >&2
    exit 2
    ;;
  auto:0)
    echo "== AArch64 board build: skipped (compiler/BSP inputs unavailable) =="
    ;;
  *)
    echo "== AArch64 board build (build only) =="
    board_environment=(env CXX="$board_cxx" HBN_ROOT="$board_sdk"
      "BUILD_DIR=$build_root/board")
    if [[ -n ${BOARD_LD_LIBRARY_PATH:-} ]]; then
      board_environment+=("LD_LIBRARY_PATH=$BOARD_LD_LIBRARY_PATH")
    fi
    "${board_environment[@]}" "$root/board/build-board.sh"
    ;;
esac

ros_setup=${ROS_SETUP:-/opt/ros/jazzy/setup.bash}
ros_ready=0
if [[ -r $ros_setup ]] && (
  set +u
  # shellcheck disable=SC1090
  source "$ros_setup"
  command -v colcon >/dev/null 2>&1
); then
  ros_ready=1
fi

case "$ros_mode:$ros_ready" in
  skip:*)
    echo "== ROS 2 build: skipped by request =="
    ;;
  require:0)
    echo "ROS 2 setup or colcon unavailable; --require-ros was set" >&2
    exit 2
    ;;
  auto:0)
    echo "== ROS 2 build: skipped (ROS 2 Jazzy/colcon unavailable) =="
    ;;
  *)
    echo "== ROS 2 build and tests =="
    (
      set +u
      # shellcheck disable=SC1090
      source "$ros_setup"
      set -u
      colcon --log-base "$build_root/ros/log-build" build \
        --base-paths "$root/host/ros2_ws/src" \
        --packages-select orbvi_usb_msgs orbvi_4p_driver orbvi_image_proc \
        --build-base "$build_root/ros/build" \
        --install-base "$build_root/ros/install" \
        --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo \
          -DCMAKE_CXX_FLAGS=-Werror
      colcon --log-base "$build_root/ros/log-test" test \
        --base-paths "$root/host/ros2_ws/src" \
        --packages-select orbvi_usb_msgs orbvi_4p_driver orbvi_image_proc \
        --build-base "$build_root/ros/build" \
        --install-base "$build_root/ros/install" \
        --return-code-on-test-failure \
        --event-handlers console_direct+
      colcon test-result --test-result-base "$build_root/ros/build" --verbose
    )
    ;;
esac

printf '\nBuild root: %s\n' "$build_root"
echo "PASS: local builds/tests completed; no deployment or hardware state was changed"
