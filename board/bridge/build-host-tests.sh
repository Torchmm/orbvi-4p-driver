#!/usr/bin/env sh
set -eu

root=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
build=${BUILD_DIR:-"$root/.build-host"}
cc=${CC:-cc}

mkdir -p "$build"
"$cc" -std=c11 -O2 -Wall -Wextra -Werror -pedantic -pthread \
  -I"$root" \
  "$root/bridge_core.c" "$root/tests/test_bridge_core.c" \
  -o "$build/test_bridge_core"
"$cc" -std=c11 -O2 -Wall -Wextra -Werror -pedantic -pthread \
  -I"$root" \
  "$root/bridge_core.c" "$root/x5_bulkd_fast.c" \
  -o "$build/x5-bulkd-fast"

"$build/test_bridge_core"
"$build/x5-bulkd-fast" --self-test
echo "Host bridge build/tests: PASS"
