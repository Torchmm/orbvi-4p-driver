#!/usr/bin/env sh
set -eu

root=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
orbvi_root=$(CDPATH= cd -- "$root/.." && pwd)
build=${BUILD_DIR:-"$root/.build-host"}
cxx=${CXX:-c++}

mkdir -p "$build"
"$cxx" -std=c++17 -O2 -Wall -Wextra -Werror -pedantic \
  -I"$root/include" "$root/src/raw10_probe.cpp" \
  "$root/tests/test_raw10_probe.cpp" \
  -o "$build/test_raw10_probe"
"$build/test_raw10_probe"
"$cxx" -std=c++17 -O2 -Wall -Wextra -Werror -pedantic \
  -I"$root/include" -I"$orbvi_root/protocol/include" \
  "$root/src/raw10_codec.cpp" \
  "$orbvi_root/protocol/src/raw10.cpp" \
  "$orbvi_root/protocol/src/protocol.cpp" \
  "$root/tests/test_raw10_codec.cpp" \
  -o "$build/test_raw10_codec"
"$build/test_raw10_codec"
"$cxx" -std=c++17 -O3 -Wall -Wextra -Werror -pedantic \
  -I"$orbvi_root/protocol/include" \
  "$orbvi_root/protocol/src/raw8_uvc.cpp" \
  "$orbvi_root/protocol/tests/test_raw8_uvc.cpp" \
  -o "$build/test_raw8_uvc"
"$build/test_raw8_uvc"
"$cxx" -std=c++17 -O3 -Wall -Wextra -Werror -pedantic -pthread \
  -I"$root/include" -I"$orbvi_root/protocol/include" \
  "$root/src/raw8_uvc_publisher.cpp" \
  "$root/src/async_publisher.cpp" \
  "$root/src/parallel_image_processor.cpp" \
  "$root/src/raw10_codec.cpp" \
  "$root/src/wire_encoder.cpp" \
  "$orbvi_root/protocol/src/raw8_uvc.cpp" \
  "$orbvi_root/protocol/src/raw10.cpp" \
  "$orbvi_root/protocol/src/protocol.cpp" \
  "$root/tests/test_raw8_uvc_publisher.cpp" \
  -o "$build/test_raw8_uvc_publisher"
"$build/test_raw8_uvc_publisher"
"$cxx" -std=c++17 -O2 -Wall -Wextra -Werror -pedantic \
  -I"$root/tests" "$root/tests/test_benchmark_gate.cpp" \
  -o "$build/test_benchmark_gate"
"$build/test_benchmark_gate"
"$cxx" -std=c++17 -O2 -Wall -Wextra -Werror -pedantic -pthread \
  -I"$root/include" -I"$orbvi_root/protocol/include" "$root/src/iio_source.cpp" \
  "$root/tests/test_iio_source.cpp" \
  -o "$build/test_iio_source"
"$build/test_iio_source"
"$cxx" -std=c++17 -O2 -Wall -Wextra -Werror -pedantic -pthread \
  -I"$root/include" "$root/src/gpio_trigger.cpp" \
  "$root/tests/test_gpio_trigger.cpp" \
  -o "$build/test_gpio_trigger"
"$build/test_gpio_trigger"
sdk=${HBN_ROOT:-"$orbvi_root/board/vendor/x5"}
"$cxx" -std=c++17 -O2 -Wall -Wextra -Werror -pedantic -pthread \
  -ffunction-sections -fdata-sections \
  -I"$root/include" -I"$orbvi_root/protocol/include" -isystem "$sdk/include" \
  "$root/tests/test_main_options.cpp" \
  -Wl,--gc-sections -o "$build/test_main_options"
"$build/test_main_options"
"$cxx" -std=c++17 -O2 -Wall -Wextra -Werror -pedantic -pthread \
  -I"$root/include" "$root/src/generation_store.cpp" \
  "$root/tests/test_generation_store.cpp" \
  -o "$build/test_generation_store"
"$build/test_generation_store"
"$cxx" -std=c++17 -O2 -Wall -Wextra -Werror -pedantic \
  -I"$root/include" -I"$orbvi_root/protocol/include" \
  "$root/src/wire_encoder.cpp" \
  "$orbvi_root/protocol/src/protocol.cpp" \
  "$orbvi_root/protocol/src/stream_parser.cpp" \
  "$orbvi_root/protocol/src/control_protocol.cpp" \
  "$orbvi_root/protocol/src/device_control.cpp" \
  "$root/tests/test_wire_encoder.cpp" \
  -o "$build/test_wire_encoder"
"$build/test_wire_encoder"
"$cxx" -std=c++17 -O2 -Wall -Wextra -Werror -pedantic -pthread \
  -I"$root/include" -I"$orbvi_root/protocol/include" \
  "$root/src/parallel_image_processor.cpp" \
  "$root/src/raw10_codec.cpp" \
  "$root/src/wire_encoder.cpp" \
  "$orbvi_root/protocol/src/raw10.cpp" \
  "$orbvi_root/protocol/src/protocol.cpp" \
  "$orbvi_root/protocol/src/stream_parser.cpp" \
  "$root/tests/test_parallel_image_processor.cpp" \
  -o "$build/test_parallel_image_processor"
"$build/test_parallel_image_processor"
"$cxx" -std=c++17 -O2 -Wall -Wextra -Werror -pedantic -pthread \
  -I"$root/include" -I"$orbvi_root/protocol/include" \
  "$root/src/async_publisher.cpp" \
  "$root/src/parallel_image_processor.cpp" \
  "$root/src/raw10_codec.cpp" \
  "$root/src/wire_encoder.cpp" \
  "$orbvi_root/protocol/src/raw10.cpp" \
  "$orbvi_root/protocol/src/protocol.cpp" \
  "$orbvi_root/protocol/src/stream_parser.cpp" \
  "$orbvi_root/protocol/src/control_protocol.cpp" \
  "$orbvi_root/protocol/src/device_control.cpp" \
  "$root/tests/test_async_publisher.cpp" \
  -o "$build/test_async_publisher"
"$build/test_async_publisher"
"$cxx" -std=c++17 -O2 -Wall -Wextra -Werror -pedantic -pthread \
  -I"$root/include" -I"$orbvi_root/protocol/include" \
  "$root/src/async_publisher.cpp" \
  "$root/src/parallel_image_processor.cpp" \
  "$root/src/raw10_codec.cpp" \
  "$root/src/wire_encoder.cpp" \
  "$orbvi_root/protocol/src/raw10.cpp" \
  "$orbvi_root/protocol/src/protocol.cpp" \
  "$orbvi_root/protocol/src/stream_parser.cpp" \
  "$orbvi_root/protocol/src/control_protocol.cpp" \
  "$orbvi_root/protocol/src/device_control.cpp" \
  "$root/tests/test_service_reply_startup.cpp" \
  -o "$build/test_service_reply_startup"
"$build/test_service_reply_startup"
"$cxx" -std=c++17 -O2 -Wall -Wextra -Werror -pedantic -pthread \
  -I"$root/include" -I"$orbvi_root/protocol/include" \
  "$root/src/async_publisher.cpp" \
  "$root/src/parallel_image_processor.cpp" \
  "$root/src/raw10_codec.cpp" \
  "$root/src/wire_encoder.cpp" \
  "$orbvi_root/protocol/src/raw10.cpp" \
  "$orbvi_root/protocol/src/protocol.cpp" \
  "$root/tests/test_unix_byte_stream.cpp" \
  -o "$build/test_unix_byte_stream"
"$build/test_unix_byte_stream"
"$cxx" -std=c++17 -O2 -Wall -Wextra -Werror -pedantic -pthread \
  -I"$root/include" -I"$orbvi_root/protocol/include" -isystem "$sdk/include" \
  "$root/src/x5_camera_group.cpp" \
  "$root/src/nv12_transform.cpp" \
  "$root/tests/test_x5_camera_group_stub.cpp" \
  -o "$build/test_x5_camera_group_stub"
"$build/test_x5_camera_group_stub"
"$cxx" -std=c++17 -O2 -Wall -Wextra -Werror -pedantic \
  -I"$root/include" "$root/src/sif_timestamp_mmio.cpp" \
  "$root/tests/test_sif_timestamp_mmio.cpp" \
  -o "$build/test_sif_timestamp_mmio"
"$build/test_sif_timestamp_mmio"
