#!/usr/bin/env bash
set -euo pipefail
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
root=$(CDPATH= cd -- "$here/.." && pwd)
build=${BUILD_DIR:-"$root/.build-host"}
jobs=${ORBVI_BUILD_JOBS:-2}
run_tests=1
while (($#)); do
  case "$1" in
    --build-dir) [[ $# -ge 2 ]] || { echo '--build-dir requires a value' >&2; exit 2; }; build=$2; shift 2 ;;
    --jobs) [[ $# -ge 2 ]] || { echo '--jobs requires a value' >&2; exit 2; }; jobs=$2; shift 2 ;;
    --skip-tests) run_tests=0; shift ;;
    --help|-h) echo 'Usage: host/build.sh [--build-dir DIR] [--jobs N] [--skip-tests]'; exit 0 ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done
[[ $jobs =~ ^[1-9][0-9]*$ ]] || { echo '--jobs must be positive' >&2; exit 2; }
[[ -n $build && $build != / ]] || { echo 'invalid build directory' >&2; exit 2; }
cmake -S "$here" -B "$build" -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING="$([[ $run_tests == 1 ]] && echo ON || echo OFF)" \
  -DORBVI_HOST_BUILD_BOARD_TESTS=OFF
cmake --build "$build" --parallel "$jobs"
if [[ $run_tests == 1 ]]; then ctest --test-dir "$build" --output-on-failure; fi
