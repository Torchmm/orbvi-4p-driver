#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(cd -- "${script_dir}/../.." && pwd)"
build_dir="${ORBVI_TIME_SYNC_BOARD_BUILD_DIR:-${project_dir}/.build-time-sync-aarch64}"
board_cxx="${BOARD_CXX:-aarch64-linux-gnu-g++}"
board_sysroot="${SYSROOT:-}"

if [[ "$#" -ne 0 ]]; then
  echo "usage: $0" >&2
  exit 2
fi
if ! command -v "${board_cxx}" >/dev/null 2>&1; then
  echo "missing AArch64 compiler: ${board_cxx}" >&2
  exit 2
fi
if [[ -n "${board_sysroot}" && ! -d "${board_sysroot}" ]]; then
  echo "SYSROOT is not a directory: ${board_sysroot}" >&2
  exit 2
fi

mkdir -p "${build_dir}"
compiler_options=(
  -std=c++17 -O2 -Wall -Wextra -Werror -pedantic -pthread
  -I"${project_dir}/protocol/include"
  -no-pie -static-libstdc++ -static-libgcc
)
if [[ -n "${board_sysroot}" ]]; then
  compiler_options+=("--sysroot=${board_sysroot}")
fi

"${board_cxx}" "${compiler_options[@]}" \
  "${project_dir}/protocol/tools/gnss_observer_main.cpp" \
  "${project_dir}/protocol/src/gnss_observer.cpp" \
  "${project_dir}/protocol/src/clock_sync.cpp" \
  "${project_dir}/protocol/src/session_identity.cpp" \
  -o "${build_dir}/orbvi-gnss-observer"

"${board_cxx}" "${compiler_options[@]}" \
  "${project_dir}/protocol/tools/ntpd_observer_main.cpp" \
  "${project_dir}/protocol/src/ntpd_observer.cpp" \
  "${project_dir}/protocol/src/gnss_observer.cpp" \
  "${project_dir}/protocol/src/clock_sync.cpp" \
  "${project_dir}/protocol/src/session_identity.cpp" \
  -o "${build_dir}/orbvi-ntpd-observer"

"${board_cxx}" "${compiler_options[@]}" \
  "${project_dir}/protocol/tools/clock_domains_probe_main.cpp" \
  "${project_dir}/protocol/src/board_clock_sync.cpp" \
  "${project_dir}/protocol/src/clock_sync.cpp" \
  "${project_dir}/protocol/src/session_identity.cpp" \
  -o "${build_dir}/orbvi-clock-domains-probe"

if command -v readelf >/dev/null 2>&1; then
  readelf -h "${build_dir}/orbvi-gnss-observer" | \
    grep -Eq 'Machine:[[:space:]]+AArch64'
  readelf -h "${build_dir}/orbvi-ntpd-observer" | \
    grep -Eq 'Machine:[[:space:]]+AArch64'
  readelf -h "${build_dir}/orbvi-clock-domains-probe" | \
    grep -Eq 'Machine:[[:space:]]+AArch64'
fi
echo "Built read-only AArch64 GNSS observers:"
echo "  ${build_dir}/orbvi-gnss-observer"
echo "  ${build_dir}/orbvi-ntpd-observer"
echo "  ${build_dir}/orbvi-clock-domains-probe"
echo "Build only: nothing was copied to or run on the board."
