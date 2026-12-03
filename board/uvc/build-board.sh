#!/usr/bin/env sh
set -eu

uvc_root=${UVC_GADGET_ROOT:-}
if [ -z "$uvc_root" ] || [ ! -f "$uvc_root/lib/uvc.c" ]; then
  echo "set UVC_GADGET_ROOT to official uvc-gadget v0.3.0 source" >&2
  echo "expected commit: 3f2a557dc7f036349644e4885c5d8a2450cce2dd" >&2
  exit 2
fi

here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
root=$(CDPATH= cd -- "$here/../.." && pwd)
build=${BUILD_DIR:-"$here/.build-board"}
if [ -n "${CC:-}" ]; then
  cc=$CC
elif command -v aarch64-linux-gnu-gcc-11 >/dev/null 2>&1; then
  cc=aarch64-linux-gnu-gcc-11
else
  cc=aarch64-linux-gnu-gcc
fi
if [ -n "${CXX:-}" ]; then
  cxx=$CXX
elif command -v aarch64-linux-gnu-g++-11 >/dev/null 2>&1; then
  cxx=aarch64-linux-gnu-g++-11
else
  cxx=aarch64-linux-gnu-g++
fi
sysroot=${SYSROOT:-}
glibc_compat_header="$root/board/toolchain/glibc235_compat.h"
mkdir -p "$build"

sysroot_flag=
if [ -n "$sysroot" ]; then
  sysroot_flag="--sysroot=$sysroot"
fi

objects=
for source in configfs events stream uvc v4l2 video-buffers video-source; do
  object="$build/$source.o"
  compat_flag=
  if [ "$source" = configfs ]; then
    compat_flag="-include $glibc_compat_header"
  fi
  # shellcheck disable=SC2086
  "$cc" $sysroot_flag -std=gnu11 -O2 -Wall -Wextra -Werror \
    $compat_flag \
    -I"$uvc_root/include/uvcgadget" -I"$uvc_root/lib" \
    -c "$uvc_root/lib/$source.c" -o "$object"
  objects="$objects $object"
done

"$cxx" $sysroot_flag -std=c++17 -O3 -Wall -Wextra -Werror -pedantic \
  -include "$glibc_compat_header" \
  -pthread -I"$root/protocol/include" -I"$uvc_root/include/uvcgadget" \
  -I"$uvc_root/lib" -c "$root/protocol/src/raw8_uvc.cpp" \
  -o "$build/raw8_uvc.o"
"$cxx" $sysroot_flag -std=c++17 -O2 -Wall -Wextra -Werror -pedantic \
  -include "$glibc_compat_header" \
  -pthread -I"$root/protocol/include" -I"$uvc_root/include/uvcgadget" \
  -I"$uvc_root/lib" -c "$here/raw8_socket_source.cpp" \
  -o "$build/raw8_socket_source.o"
"$cxx" $sysroot_flag -std=c++17 -O2 -Wall -Wextra -Werror -pedantic \
  -include "$glibc_compat_header" \
  -pthread -I"$root/protocol/include" -I"$uvc_root/include/uvcgadget" \
  -I"$uvc_root/lib" -c "$here/main.cpp" -o "$build/main.o"

# shellcheck disable=SC2086
"$cxx" $sysroot_flag $objects "$build/raw8_uvc.o" \
  "$build/raw8_socket_source.o" "$build/main.o" -pthread \
  -static-libstdc++ -static-libgcc -o "$build/orbvi-raw8-uvc-gadget"

echo "Built AArch64 RAW8 UVC daemon: $build/orbvi-raw8-uvc-gadget"
if readelf --version-info "$build/orbvi-raw8-uvc-gadget" | \
    grep -Eq 'Name: GLIBC_(2\.(3[6-9]|[4-9][0-9])|[3-9])'; then
  echo "UVC daemon requires glibc newer than X5 glibc 2.35" >&2
  exit 1
fi
echo "Build only: no Gadget or running service was changed."
