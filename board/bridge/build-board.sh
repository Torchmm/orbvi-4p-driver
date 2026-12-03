#!/usr/bin/env sh
set -eu

root=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
build=${BUILD_DIR:-"$root/.build-board"}
cc=${CC:-aarch64-linux-gnu-gcc}
sysroot=${SYSROOT:-}

if ! command -v "$cc" >/dev/null 2>&1; then
  echo "missing AArch64 C compiler: $cc" >&2
  exit 2
fi
mkdir -p "$build" "$root/dist"
set --
if [ -n "$sysroot" ]; then
  set -- "$@" "--sysroot=$sysroot"
fi
"$cc" -std=c11 -O3 -Wall -Wextra -Werror -pedantic -pthread \
  -I"$root" "$root/bridge_core.c" "$root/x5_bulkd_fast.c" \
  "$@" -no-pie -static-libgcc -o "$build/x5-bulkd-fast"
readelf -h "$build/x5-bulkd-fast" | grep -Eq 'Machine:[[:space:]]+AArch64'
cp "$build/x5-bulkd-fast" "$root/dist/x5-bulkd-fast"
(cd "$root/dist" && sha256sum x5-bulkd-fast > SHA256SUMS)
echo "Built only; not deployed: $root/dist/x5-bulkd-fast"
