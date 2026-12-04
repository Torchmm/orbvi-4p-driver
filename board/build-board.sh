#!/usr/bin/env sh
set -eu

board_root=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
orbvi_root=$(CDPATH= cd -- "$board_root/.." && pwd)
bundled_sdk="$orbvi_root/board/vendor/x5"
sdk=${HBN_ROOT:-"$bundled_sdk"}
build=${BUILD_DIR:-"$board_root/.build-board"}
if [ -n "${CXX:-}" ]; then
  cxx=$CXX
elif command -v aarch64-linux-gnu-g++-11 >/dev/null 2>&1; then
  cxx=aarch64-linux-gnu-g++-11
else
  cxx=aarch64-linux-gnu-g++
fi
sysroot=${SYSROOT:-}
glibc_compat_header="$board_root/toolchain/glibc235_compat.h"
export LC_ALL=C

# The BSP C headers use GNU extensions (e.g. anonymous ISP bitfield structs).
# Treat only third-party headers as system headers; our sources stay subject
# to -Wall -Wextra -Werror -pedantic.

if ! command -v "$cxx" >/dev/null 2>&1; then
  echo "missing AArch64 C++ compiler: $cxx" >&2
  echo "install Ubuntu packages gcc-aarch64-linux-gnu and g++-aarch64-linux-gnu, or set CXX" >&2
  exit 2
fi
for required in \
  "$sdk/include/hbn_api.h" \
  "$sdk/include/hb_camera_interface.h" \
  "$sdk/include/hb_mem_mgr.h" \
  "$sdk/include/isp_feature/isp_pattern.h" \
  "$sdk/lib/libcam.so" \
  "$sdk/lib/libvpf.so" \
  "$sdk/lib/libhbmem.so" \
  "$sdk/lib/libalog.so"
do
  if [ ! -e "$required" ]; then
    echo "missing X5 BSP build input: $required" >&2
    exit 2
  fi
done
[ -f "$glibc_compat_header" ] || {
  echo "missing X5 glibc compatibility header: $glibc_compat_header" >&2
  exit 2
}

if [ -n "$sysroot" ] && [ ! -d "$sysroot" ]; then
  echo "SYSROOT is not a directory: $sysroot" >&2
  exit 2
fi

mkdir -p "$build"
set --
if [ -n "$sysroot" ]; then
  set -- "$@" "--sysroot=$sysroot"
fi
set -- "$@" -L"$sdk/lib" -Wl,-rpath-link,"$sdk/lib"
system_lib=$(dirname -- "$sdk")/lib
if [ -d "$system_lib" ]; then
  set -- "$@" -L"$system_lib" -Wl,-rpath-link,"$system_lib"
fi

# The X5 BSP DSOs have indirect dependencies (notably libalog.so.1) in
# /usr/hobot/lib. DT_RUNPATH is not inherited while resolving dependencies of
# libcam/libvpf, so a binary that only carries RUNPATH fails before main() on
# the production image. Use a fixed DT_RPATH to the vendor-owned library
# directory instead of requiring a mutable LD_LIBRARY_PATH wrapper. libcam
# also dlopen()s sensor modules such as libsc132gs.so from the sibling sensor
# directory, so include that fixed vendor directory in the same search path.
# The production hot path performs four independent RAW10 pack/CRC/COBS jobs
# per 30 Hz group. Use the same optimization level as the measured production
# benchmark; -O2 was measurably below the 208.896 MB/s packed-pixel deadline
# once VIN copying and 1 kHz IIO were active on the X5.
"$cxx" -std=c++17 -O3 -Wall -Wextra -Werror -pedantic -pthread \
  -include "$glibc_compat_header" \
  -I"$board_root/include" -I"$orbvi_root/protocol/include" -isystem "$sdk/include" \
  "$board_root/src/main.cpp" \
  "$board_root/src/x5_camera_group.cpp" \
  "$board_root/src/nv12_transform.cpp" \
  "$board_root/src/iio_source.cpp" \
  "$board_root/src/gpio_trigger.cpp" \
  "$board_root/src/generation_store.cpp" \
  "$board_root/src/raw10_probe.cpp" \
  "$board_root/src/raw10_codec.cpp" \
  "$board_root/src/raw8_uvc_publisher.cpp" \
  "$board_root/src/time_metadata_mapper.cpp" \
  "$board_root/src/time_metadata_service.cpp" \
  "$board_root/src/device_time_status.cpp" \
  "$board_root/src/device_parameter_store.cpp" \
  "$board_root/src/parallel_image_processor.cpp" \
  "$board_root/src/async_publisher.cpp" \
  "$board_root/src/wire_encoder.cpp" \
  "$orbvi_root/protocol/src/raw10.cpp" \
  "$orbvi_root/protocol/src/raw8_uvc.cpp" \
  "$orbvi_root/protocol/src/clock_sync.cpp" \
  "$orbvi_root/protocol/src/session_identity.cpp" \
  "$orbvi_root/protocol/src/board_clock_sync.cpp" \
  "$orbvi_root/protocol/src/ntpd_observer.cpp" \
  "$orbvi_root/protocol/src/gnss_observer.cpp" \
  "$orbvi_root/protocol/src/protocol.cpp" \
  "$orbvi_root/protocol/src/control_protocol.cpp" \
  "$orbvi_root/protocol/src/device_control.cpp" \
  "$@" -Wl,-rpath,/usr/hobot/lib:/usr/hobot/lib/sensor \
  -Wl,--disable-new-dtags -no-pie \
  -lcam -lvpf -lhbmem -lalog -lpthread \
  -static-libstdc++ -static-libgcc \
  -o "$build/orbvi-usb-producer"

if command -v readelf >/dev/null 2>&1; then
  readelf -h "$build/orbvi-usb-producer" | grep -Eq 'Machine:[[:space:]]+AArch64'
fi
echo "Built AArch64 producer: $build/orbvi-usb-producer"

"$cxx" -std=c++17 -O2 -Wall -Wextra -Werror -pedantic -pthread \
  -include "$glibc_compat_header" \
  -I"$board_root/include" -I"$orbvi_root/protocol/include" -isystem "$sdk/include" \
  "$board_root/src/sif_vsync_diag_main.cpp" \
  "$board_root/src/sif_timestamp_mmio.cpp" \
  "$board_root/src/x5_camera_group.cpp" \
  "$board_root/src/nv12_transform.cpp" \
  "$board_root/src/gpio_trigger.cpp" \
  "$@" -Wl,-rpath,/usr/hobot/lib:/usr/hobot/lib/sensor \
  -Wl,--disable-new-dtags -no-pie \
  -lcam -lvpf -lhbmem -lalog -lpthread \
  -static-libstdc++ -static-libgcc \
  -o "$build/orbvi-sif-vsync-diag"
if command -v readelf >/dev/null 2>&1; then
  readelf -h "$build/orbvi-sif-vsync-diag" | \
    grep -Eq 'Machine:[[:space:]]+AArch64'
fi
echo "Built AArch64 SIF VSYNC diagnostic: $build/orbvi-sif-vsync-diag"
"$cxx" -std=c++17 -O2 -Wall -Wextra -Werror -pedantic -pthread \
  -include "$glibc_compat_header" \
  -I"$board_root/include" -I"$orbvi_root/protocol/include" \
  "$board_root/src/service_main.cpp" \
  "$board_root/src/device_control_manager.cpp" \
  "$board_root/src/device_parameter_store.cpp" \
  "$board_root/src/device_time_status.cpp" \
  "$board_root/src/time_metadata_mapper.cpp" \
  "$board_root/src/time_metadata_service.cpp" \
  "$orbvi_root/protocol/src/clock_sync.cpp" \
  "$orbvi_root/protocol/src/session_identity.cpp" \
  "$orbvi_root/protocol/src/board_clock_sync.cpp" \
  "$orbvi_root/protocol/src/ntpd_observer.cpp" \
  "$orbvi_root/protocol/src/gnss_observer.cpp" \
  "$orbvi_root/protocol/src/control_protocol.cpp" \
  "$orbvi_root/protocol/src/device_control.cpp" \
  "$orbvi_root/protocol/src/protocol.cpp" \
  "$@" -no-pie -static-libstdc++ -static-libgcc \
  -o "$build/orbvi-usb-service"
if command -v readelf >/dev/null 2>&1; then
  readelf -h "$build/orbvi-usb-service" | \
    grep -Eq 'Machine:[[:space:]]+AArch64'
fi
echo "Built AArch64 resident service: $build/orbvi-usb-service"

check_glibc_235_compatibility()
{
  binary=$1
  if readelf --version-info "$binary" | \
      grep -Eq 'Name: GLIBC_(2\.(3[6-9]|[4-9][0-9])|[3-9])'; then
    echo "binary requires glibc newer than the X5 glibc 2.35: $binary" >&2
    return 1
  fi
}
check_glibc_235_compatibility "$build/orbvi-usb-producer"
check_glibc_235_compatibility "$build/orbvi-usb-service"
check_glibc_235_compatibility "$build/orbvi-sif-vsync-diag"

"$cxx" -std=c++17 -O3 -Wall -Wextra -Werror -pedantic \
  -include "$glibc_compat_header" \
  -I"$board_root/include" -I"$orbvi_root/protocol/include" \
  "$board_root/tests/benchmark_raw10_pipeline.cpp" \
  "$board_root/src/raw10_codec.cpp" \
  "$board_root/src/wire_encoder.cpp" \
  "$orbvi_root/protocol/src/raw10.cpp" \
  "$orbvi_root/protocol/src/protocol.cpp" \
  "$@" -Wl,-rpath,/usr/hobot/lib -Wl,--disable-new-dtags -no-pie \
  -static-libstdc++ -static-libgcc \
  -o "$build/orbvi-raw10-benchmark"
if command -v readelf >/dev/null 2>&1; then
  readelf -h "$build/orbvi-raw10-benchmark" | grep -Eq 'Machine:[[:space:]]+AArch64'
fi
echo "Built AArch64 RAW10 benchmark: $build/orbvi-raw10-benchmark"
"$cxx" -std=c++17 -O3 -Wall -Wextra -Werror -pedantic -pthread \
  -include "$glibc_compat_header" \
  -I"$board_root/include" -I"$orbvi_root/protocol/include" \
  "$board_root/tests/benchmark_parallel_image_pipeline.cpp" \
  "$board_root/src/parallel_image_processor.cpp" \
  "$board_root/src/raw10_codec.cpp" \
  "$board_root/src/wire_encoder.cpp" \
  "$orbvi_root/protocol/src/raw10.cpp" \
  "$orbvi_root/protocol/src/protocol.cpp" \
  "$@" -Wl,-rpath,/usr/hobot/lib -Wl,--disable-new-dtags -no-pie \
  -static-libstdc++ -static-libgcc \
  -o "$build/orbvi-parallel-image-benchmark"
if command -v readelf >/dev/null 2>&1; then
  readelf -h "$build/orbvi-parallel-image-benchmark" | \
    grep -Eq 'Machine:[[:space:]]+AArch64'
fi
echo "Built AArch64 parallel image benchmark: $build/orbvi-parallel-image-benchmark"
"$cxx" -std=c++17 -O3 -Wall -Wextra -Werror -pedantic -pthread \
  -include "$glibc_compat_header" \
  -I"$board_root/include" -I"$orbvi_root/protocol/include" \
  "$board_root/tests/benchmark_async_publisher_pipeline.cpp" \
  "$board_root/src/async_publisher.cpp" \
  "$board_root/src/parallel_image_processor.cpp" \
  "$board_root/src/raw10_codec.cpp" \
  "$board_root/src/wire_encoder.cpp" \
  "$orbvi_root/protocol/src/raw10.cpp" \
  "$orbvi_root/protocol/src/protocol.cpp" \
  "$@" -no-pie -static-libstdc++ -static-libgcc \
  -o "$build/orbvi-publisher-pipeline-benchmark"
if command -v readelf >/dev/null 2>&1; then
  readelf -h "$build/orbvi-publisher-pipeline-benchmark" | \
    grep -Eq 'Machine:[[:space:]]+AArch64'
fi
echo "Built AArch64 publisher pipeline benchmark: $build/orbvi-publisher-pipeline-benchmark"
"$cxx" -std=c++17 -O3 -Wall -Wextra -Werror -pedantic \
  -include "$glibc_compat_header" \
  -I"$orbvi_root/protocol/include" \
  "$board_root/src/transport_source_main.cpp" \
  "$orbvi_root/protocol/src/transport_benchmark.cpp" \
  "$orbvi_root/protocol/src/protocol.cpp" \
  "$@" -no-pie -static-libstdc++ -static-libgcc \
  -o "$build/orbvi-usb-transport-source"
if command -v readelf >/dev/null 2>&1; then
  readelf -h "$build/orbvi-usb-transport-source" | \
    grep -Eq 'Machine:[[:space:]]+AArch64'
fi
echo "Built AArch64 USB transport source: $build/orbvi-usb-transport-source"
"$cxx" -std=c++17 -O3 -Wall -Wextra -Werror -pedantic -pthread \
  -include "$glibc_compat_header" \
  -I"$board_root/include" -I"$orbvi_root/protocol/include" \
  "$board_root/tests/benchmark_raw8_uvc.cpp" \
  "$orbvi_root/protocol/src/raw8_uvc.cpp" \
  "$@" -no-pie -static-libstdc++ -static-libgcc \
  -o "$build/orbvi-raw8-benchmark"
if command -v readelf >/dev/null 2>&1; then
  readelf -h "$build/orbvi-raw8-benchmark" | \
    grep -Eq 'Machine:[[:space:]]+AArch64'
fi
echo "Built AArch64 RAW8 UVC benchmark: $build/orbvi-raw8-benchmark"

if [ -n "${UVC_GADGET_ROOT:-}" ]; then
  CC="${CC:-aarch64-linux-gnu-gcc}" CXX="$cxx" SYSROOT="$sysroot" \
    BUILD_DIR="$build" UVC_GADGET_ROOT="$UVC_GADGET_ROOT" \
    "$board_root/uvc/build-board.sh"
else
  echo "RAW8 UVC daemon skipped: set UVC_GADGET_ROOT to official v0.3.0 source"
fi
echo "Build only: the binary was not copied to or run on the board."
