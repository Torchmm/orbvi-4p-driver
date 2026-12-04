cmake_minimum_required(VERSION 3.16)
project(orbvi_usb_host LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

get_filename_component(ORBVI_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)
set(ORBVI_HOST_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
option(ORBVI_HOST_BUILD_BOARD_TESTS
  "Build board integration helpers and cross-project tests" OFF)
set(ORBVI_PROTOCOL_BUILD_TESTS OFF CACHE BOOL "Build protocol contract tests")
set(ORBVI_PROTOCOL_INSTALL ON CACHE BOOL "Install shared protocol package")
set(ORBVI_PROTOCOL_BUILD_TOOLS ON CACHE BOOL "Build generic clock observer tools")
if(NOT TARGET orbvi_usb_protocol)
  add_subdirectory("${ORBVI_REPO_ROOT}/protocol" "${CMAKE_CURRENT_BINARY_DIR}/protocol")
endif()

find_package(PkgConfig REQUIRED)
find_package(Threads REQUIRED)
pkg_check_modules(LIBUSB REQUIRED IMPORTED_TARGET libusb-1.0)

add_library(orbvi_usb_capture ${ORBVI_HOST_DIR}/src/raw_stream_capture.cpp)
target_include_directories(orbvi_usb_capture PUBLIC ${ORBVI_HOST_DIR}/include)
target_link_libraries(orbvi_usb_capture PUBLIC orbvi_usb_protocol pthread)
target_compile_options(orbvi_usb_capture PRIVATE -Wall -Wextra -Wpedantic)

add_library(orbvi_usb_v4l2_raw8 ${ORBVI_HOST_DIR}/src/v4l2_raw8_source.cpp)
target_include_directories(orbvi_usb_v4l2_raw8 PUBLIC ${ORBVI_HOST_DIR}/include)
target_link_libraries(orbvi_usb_v4l2_raw8 PUBLIC
  orbvi_usb_raw8_uvc Threads::Threads)
target_compile_options(orbvi_usb_v4l2_raw8 PRIVATE
  -Wall -Wextra -Wpedantic)

add_library(orbvi_usb_libusb_control ${ORBVI_HOST_DIR}/src/libusb_control.cpp)
target_include_directories(orbvi_usb_libusb_control PUBLIC ${ORBVI_HOST_DIR}/include)
target_link_libraries(orbvi_usb_libusb_control PUBLIC
  orbvi_usb_protocol PkgConfig::LIBUSB)
target_compile_options(orbvi_usb_libusb_control PRIVATE
  -Wall -Wextra -Wpedantic)

add_library(orbvi_usb_receiver_summary ${ORBVI_HOST_DIR}/src/receiver_summary.cpp)
target_include_directories(orbvi_usb_receiver_summary PUBLIC ${ORBVI_HOST_DIR}/include)
target_link_libraries(orbvi_usb_receiver_summary PUBLIC orbvi_usb_protocol)
target_compile_options(orbvi_usb_receiver_summary PRIVATE
  -Wall -Wextra -Wpedantic)

if(ORBVI_HOST_BUILD_BOARD_TESTS)
add_library(orbvi_board_time_metadata
  ${ORBVI_REPO_ROOT}/board/src/time_metadata_mapper.cpp
  ${ORBVI_REPO_ROOT}/board/src/time_metadata_service.cpp
  ${ORBVI_REPO_ROOT}/board/src/device_time_status.cpp)
target_include_directories(orbvi_board_time_metadata PUBLIC
  ${ORBVI_HOST_DIR}/include ${ORBVI_REPO_ROOT}/board/include)
target_link_libraries(orbvi_board_time_metadata PUBLIC
  orbvi_board_clock_sync orbvi_ntpd_observer orbvi_usb_protocol Threads::Threads)
target_compile_options(orbvi_board_time_metadata PRIVATE
  -Wall -Wextra -Wpedantic)

endif()

# Offline-only clock/PPS/USB timing auditor. It consumes explicit CSV
# evidence, labels simulated input as such, and never opens a device or changes
# a clock.
add_executable(orbvi_time_sync_analyze ${ORBVI_HOST_DIR}/src/time_sync_analyze_main.cpp)
target_link_libraries(orbvi_time_sync_analyze PRIVATE
  orbvi_clock_sync)
target_compile_options(orbvi_time_sync_analyze PRIVATE
  -Wall -Wextra -Wpedantic)

install(TARGETS orbvi_time_sync_analyze
  RUNTIME DESTINATION bin COMPONENT time_sync)

add_executable(orbvi_usb_receive ${ORBVI_HOST_DIR}/src/receiver_main.cpp)
target_link_libraries(orbvi_usb_receive PRIVATE
  orbvi_usb_protocol orbvi_usb_capture orbvi_usb_receiver_summary
  orbvi_usb_libusb_control PkgConfig::LIBUSB pthread)
target_compile_options(orbvi_usb_receive PRIVATE -Wall -Wextra -Wpedantic)

# Read-only acceptance helper for correlating the deployed RAW8/UVC camera
# metadata with a simultaneously captured board PPS trace.  It uses the same
# bounded START/KEEPALIVE/STOP control path as the ROS node and never changes
# Gadget, camera, trigger, ntpd, or board clock configuration.
add_executable(orbvi_pps_camera_capture
  ${ORBVI_HOST_DIR}/src/pps_camera_capture_main.cpp
  ${ORBVI_HOST_DIR}/ros2_ws/src/orbvi_usb_ros/src/usb_bulk_source.cpp)
target_include_directories(orbvi_pps_camera_capture PRIVATE
  ${ORBVI_HOST_DIR}/ros2_ws/src/orbvi_usb_ros/include)
target_link_libraries(orbvi_pps_camera_capture PRIVATE
  orbvi_usb_protocol orbvi_usb_v4l2_raw8 orbvi_usb_libusb_control
  PkgConfig::LIBUSB Threads::Threads)
target_compile_options(orbvi_pps_camera_capture PRIVATE
  -Wall -Wextra -Wpedantic)

# Host-buildable copy of the board resident control service.  It has no X5
# SDK dependency; host integration tests use private Unix sockets and fake
# child processes.  Production deployment uses board/build-board.sh's AArch64
# orbvi-usb-service binary.
if(ORBVI_HOST_BUILD_BOARD_TESTS)
add_executable(orbvi_usb_service_host ${ORBVI_REPO_ROOT}/board/src/service_main.cpp
  ${ORBVI_REPO_ROOT}/board/src/device_control_manager.cpp
  ${ORBVI_REPO_ROOT}/board/src/device_parameter_store.cpp)
target_link_libraries(orbvi_usb_service_host PRIVATE orbvi_usb_protocol orbvi_board_time_metadata)
target_compile_options(orbvi_usb_service_host PRIVATE
  -Wall -Wextra -Wpedantic)

endif()

# Receive-only raw transport benchmark. Unlike orbvi_usb_receive it performs no
# X5US/image work, isolating x5-bulkd/FunctionFS/USB throughput.
add_executable(orbvi_usb_transport_sink ${ORBVI_HOST_DIR}/src/transport_sink_main.cpp)
target_link_libraries(orbvi_usb_transport_sink PRIVATE
  orbvi_usb_transport_benchmark PkgConfig::LIBUSB)
target_compile_options(orbvi_usb_transport_sink PRIVATE
  -Wall -Wextra -Wpedantic)

# Offline-only validator/converter. It has no libusb, board SDK, Gadget, or ROS
# dependency and never contacts the camera or changes a running service.
add_executable(orbvi_raw10_verify ${ORBVI_HOST_DIR}/src/raw10_verify_main.cpp)
target_link_libraries(orbvi_raw10_verify PRIVATE orbvi_usb_raw10)
target_compile_options(orbvi_raw10_verify PRIVATE -Wall -Wextra -Wpedantic)

# Saved-stream timing and integrity auditor. It deliberately has no libusb or
# ROS dependency, so a captured sample can be checked independently of the
# live receiver and publisher processes.
add_executable(orbvi_x5us_analyze ${ORBVI_HOST_DIR}/src/x5us_analyze_main.cpp)
target_link_libraries(orbvi_x5us_analyze PRIVATE orbvi_usb_protocol)
target_compile_options(orbvi_x5us_analyze PRIVATE -Wall -Wextra -Wpedantic)

# Explicit, non-CTest host-memory microbenchmark. Build and run it manually;
# its numbers do not represent USB, FunctionFS, or X5 board throughput.
if(ORBVI_HOST_BUILD_BOARD_TESTS)
add_executable(benchmark_wire_encoder EXCLUDE_FROM_ALL
  ${ORBVI_REPO_ROOT}/board/tests/benchmark_wire_encoder.cpp
  ${ORBVI_REPO_ROOT}/board/src/wire_encoder.cpp
)
target_include_directories(benchmark_wire_encoder PRIVATE ${ORBVI_REPO_ROOT}/board/include)
target_link_libraries(benchmark_wire_encoder PRIVATE orbvi_usb_protocol)
target_compile_options(benchmark_wire_encoder PRIVATE -Wall -Wextra -Wpedantic)

# Cross-buildable CPU/memory benchmark for the real producer stages. The
# threshold is four 1088x1280 packed frames at 30 fps (208.896 MB/s). Host
# results are smoke checks only; performance claims require architecture=aarch64.
add_executable(benchmark_raw10_pipeline EXCLUDE_FROM_ALL
  ${ORBVI_REPO_ROOT}/board/tests/benchmark_raw10_pipeline.cpp
  ${ORBVI_REPO_ROOT}/board/src/raw10_codec.cpp
  ${ORBVI_REPO_ROOT}/board/src/wire_encoder.cpp
)
target_include_directories(benchmark_raw10_pipeline PRIVATE ${ORBVI_REPO_ROOT}/board/include)
target_link_libraries(benchmark_raw10_pipeline PRIVATE orbvi_usb_raw10)
target_compile_options(benchmark_raw10_pipeline PRIVATE -Wall -Wextra -Wpedantic)

# Full four-camera CPU benchmark for the production fixed worker pool. It
# measures parallel RAW16->packed conversion plus image CRC/COBS preparation;
# the ordered socket/USB write path is deliberately outside this benchmark.
add_executable(benchmark_parallel_image_pipeline EXCLUDE_FROM_ALL
  ${ORBVI_REPO_ROOT}/board/tests/benchmark_parallel_image_pipeline.cpp
  ${ORBVI_REPO_ROOT}/board/src/parallel_image_processor.cpp
  ${ORBVI_REPO_ROOT}/board/src/raw10_codec.cpp
  ${ORBVI_REPO_ROOT}/board/src/wire_encoder.cpp
)
target_include_directories(benchmark_parallel_image_pipeline PRIVATE ${ORBVI_REPO_ROOT}/board/include)
target_link_libraries(benchmark_parallel_image_pipeline PRIVATE
  orbvi_usb_raw10 pthread)
target_compile_options(benchmark_parallel_image_pipeline PRIVATE
  -Wall -Wextra -Wpedantic)

# End-to-end producer benchmark with a deterministic rate-limited ByteStream.
# It proves that image preparation overlaps ordered writes while exercising the
# production queues, X5US sequence allocator, IMU priority, and drain logic.
# The stream is private host memory; this target never opens USB or bulk.sock.
add_executable(benchmark_async_publisher_pipeline EXCLUDE_FROM_ALL
  ${ORBVI_REPO_ROOT}/board/tests/benchmark_async_publisher_pipeline.cpp
  ${ORBVI_REPO_ROOT}/board/src/async_publisher.cpp
  ${ORBVI_REPO_ROOT}/board/src/parallel_image_processor.cpp
  ${ORBVI_REPO_ROOT}/board/src/raw10_codec.cpp
  ${ORBVI_REPO_ROOT}/board/src/wire_encoder.cpp
)
target_include_directories(benchmark_async_publisher_pipeline PRIVATE
  ${ORBVI_REPO_ROOT}/board/include)
target_link_libraries(benchmark_async_publisher_pipeline PRIVATE
  orbvi_usb_raw10 pthread)
target_compile_options(benchmark_async_publisher_pipeline PRIVATE
  -Wall -Wextra -Wpedantic)

endif()

include(CTest)
if(BUILD_TESTING)
  find_package(Python3 QUIET COMPONENTS Interpreter)
  if(Python3_Interpreter_FOUND)
    add_test(NAME product_scope
      COMMAND "${Python3_EXECUTABLE}" "${ORBVI_HOST_DIR}/tests/test_product_scope.py")
    add_test(NAME project_layout
      COMMAND "${Python3_EXECUTABLE}" "${ORBVI_HOST_DIR}/tests/test_project_layout.py")
  endif()
if(ORBVI_HOST_BUILD_BOARD_TESTS)
  add_executable(test_nv12_transport
    ${ORBVI_HOST_DIR}/tests/test_nv12_transport.cpp
    ${ORBVI_REPO_ROOT}/board/src/wire_encoder.cpp
    ${ORBVI_HOST_DIR}/ros2_ws/src/orbvi_usb_ros/src/core.cpp)
  target_include_directories(test_nv12_transport PRIVATE
    ${ORBVI_REPO_ROOT}/board/include ${ORBVI_HOST_DIR}/ros2_ws/src/orbvi_usb_ros/include)
  target_link_libraries(test_nv12_transport PRIVATE orbvi_usb_raw10 pthread)
  add_test(NAME nv12_transport COMMAND test_nv12_transport)
endif()

  add_executable(test_raw8_uvc ${ORBVI_REPO_ROOT}/protocol/tests/test_raw8_uvc.cpp)
  target_link_libraries(test_raw8_uvc PRIVATE orbvi_usb_raw8_uvc)
  target_compile_options(test_raw8_uvc PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME raw8_uvc_profile COMMAND test_raw8_uvc)
  add_executable(test_clock_sync ${ORBVI_HOST_DIR}/tests/test_clock_sync.cpp)
  target_link_libraries(test_clock_sync PRIVATE orbvi_clock_sync)
  target_compile_options(test_clock_sync PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME clock_sync COMMAND test_clock_sync)
  add_executable(test_sensor_event_sync ${ORBVI_HOST_DIR}/tests/test_sensor_event_sync.cpp)
  target_link_libraries(test_sensor_event_sync PRIVATE
    orbvi_sensor_event_sync)
  target_compile_options(test_sensor_event_sync PRIVATE
    -Wall -Wextra -Wpedantic)
  add_test(NAME sensor_event_sync COMMAND test_sensor_event_sync)
  add_executable(test_board_clock_sync ${ORBVI_HOST_DIR}/tests/test_board_clock_sync.cpp)
  target_link_libraries(test_board_clock_sync PRIVATE orbvi_board_clock_sync)
  target_compile_options(test_board_clock_sync PRIVATE
    -Wall -Wextra -Wpedantic)
  add_test(NAME board_clock_sync COMMAND test_board_clock_sync)
if(ORBVI_HOST_BUILD_BOARD_TESTS)
  add_executable(test_board_time_metadata
    ${ORBVI_REPO_ROOT}/board/tests/test_time_metadata_mapper.cpp)
  target_link_libraries(test_board_time_metadata PRIVATE
    orbvi_board_time_metadata)
  target_compile_options(test_board_time_metadata PRIVATE
    -Wall -Wextra -Wpedantic)
  add_test(NAME board_time_metadata COMMAND test_board_time_metadata)
endif()

  add_executable(test_gnss_observer ${ORBVI_HOST_DIR}/tests/test_gnss_observer.cpp)
  target_link_libraries(test_gnss_observer PRIVATE orbvi_gnss_observer)
  target_compile_options(test_gnss_observer PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME gnss_observer COMMAND test_gnss_observer)
  add_test(NAME gnss_observer_cli_help
    COMMAND orbvi_gnss_observer_tool --help)
  add_executable(test_ntpd_observer ${ORBVI_HOST_DIR}/tests/test_ntpd_observer.cpp)
  target_link_libraries(test_ntpd_observer PRIVATE orbvi_ntpd_observer)
  target_compile_options(test_ntpd_observer PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME ntpd_observer COMMAND test_ntpd_observer)
  add_test(NAME ntpd_observer_cli_help
    COMMAND orbvi_ntpd_observer_tool --help)
  add_test(NAME gnss_observer_offline
    COMMAND orbvi_gnss_observer_tool
      --events ${ORBVI_HOST_DIR}/tests/data/gnss_observer_events.tsv
      --rmc-utc-second-offset 0
      --trusted-source
      --pps-capture-uncertainty-ns 5000
      --session-id 9001)
  set_tests_properties(gnss_observer_offline PROPERTIES
    PASS_REGULAR_EXPRESSION "absolute_time_valid=1.*result=PASS")
  add_test(NAME gnss_adb_supervisor_dry_run
    COMMAND bash ${ORBVI_REPO_ROOT}/host/tools/time_sync/run_gnss_observer_adb.sh
      --serial TEST-SERIAL
      --pps-capture-uncertainty-ns 5000
      --expected-sha256
        fbc9c7fdf375f353a51124b00c5f32570d32519b98b6c2b593eba770c29d1216
      --once --dry-run)
  set_tests_properties(gnss_adb_supervisor_dry_run PROPERTIES
    PASS_REGULAR_EXPRESSION
      "DRY_RUN_ONLY_NO_DEVICE_CONTACT.*trust=untrusted.*reconnect=disabled")
  add_test(NAME time_sync_analyze_cli_help
    COMMAND orbvi_time_sync_analyze --help)
  add_test(NAME time_sync_analyze_affine
    COMMAND orbvi_time_sync_analyze
      --mode affine
      --input ${ORBVI_HOST_DIR}/tests/data/time_sync_affine.csv
      --source BOARD_MONOTONIC --target GNSS_UTC
      --map 11000000000)
  set_tests_properties(time_sync_analyze_affine PROPERTIES
    PASS_REGULAR_EXPRESSION "result=PASS")
  add_test(NAME time_sync_analyze_pps
    COMMAND orbvi_time_sync_analyze
      --mode pps
      --input ${ORBVI_HOST_DIR}/tests/data/time_sync_pps.csv)
  set_tests_properties(time_sync_analyze_pps PROPERTIES
    PASS_REGULAR_EXPRESSION "absolute_time_valid=1")
  add_test(NAME time_sync_analyze_usb
    COMMAND orbvi_time_sync_analyze
      --mode usb
      --input ${ORBVI_HOST_DIR}/tests/data/time_sync_usb.csv
      --map 9005000000)
  set_tests_properties(time_sync_analyze_usb PROPERTIES
    PASS_REGULAR_EXPRESSION "result=PASS")
  add_executable(test_control_protocol ${ORBVI_REPO_ROOT}/protocol/tests/test_control_protocol.cpp)
  target_link_libraries(test_control_protocol PRIVATE orbvi_usb_protocol)
  target_compile_options(test_control_protocol PRIVATE
    -Wall -Wextra -Wpedantic)
  add_test(NAME control_protocol COMMAND test_control_protocol)

  add_executable(test_stream_parser ${ORBVI_REPO_ROOT}/protocol/tests/test_stream_parser.cpp)
  target_link_libraries(test_stream_parser PRIVATE orbvi_usb_protocol)
  target_compile_options(test_stream_parser PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME stream_parser COMMAND test_stream_parser)

  add_executable(test_image_group_queue ${ORBVI_REPO_ROOT}/protocol/tests/test_image_group_queue.cpp)
  target_link_libraries(test_image_group_queue PRIVATE orbvi_usb_protocol pthread)
  target_compile_options(test_image_group_queue PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME image_group_queue COMMAND test_image_group_queue)

  add_executable(test_receiver_summary ${ORBVI_HOST_DIR}/tests/test_receiver_summary.cpp)
  target_link_libraries(test_receiver_summary PRIVATE
    orbvi_usb_receiver_summary)
  target_compile_options(test_receiver_summary PRIVATE
    -Wall -Wextra -Wpedantic)
  add_test(NAME receiver_summary COMMAND test_receiver_summary)

  add_executable(test_raw_stream_capture ${ORBVI_HOST_DIR}/tests/test_raw_stream_capture.cpp)
  target_link_libraries(test_raw_stream_capture PRIVATE orbvi_usb_capture)
  target_compile_options(test_raw_stream_capture PRIVATE
    -Wall -Wextra -Wpedantic)
  add_test(NAME raw_stream_capture COMMAND test_raw_stream_capture)

  add_executable(test_transport_benchmark ${ORBVI_HOST_DIR}/tests/test_transport_benchmark.cpp)
  target_link_libraries(test_transport_benchmark PRIVATE
    orbvi_usb_transport_benchmark)
  target_compile_options(test_transport_benchmark PRIVATE
    -Wall -Wextra -Wpedantic)
  add_test(NAME transport_benchmark_protocol COMMAND test_transport_benchmark)
  add_test(NAME transport_sink_cli_help COMMAND orbvi_usb_transport_sink --help)
  add_test(NAME transport_sink_cli_rejects_invalid_blocks
    COMMAND orbvi_usb_transport_sink --blocks invalid)
  set_tests_properties(transport_sink_cli_rejects_invalid_blocks PROPERTIES
    WILL_FAIL TRUE)

  # Host compiler/CLI smoke build of the board-side socket source. Deployment
  # still uses build-board.sh's AArch64 ELF.
if(ORBVI_HOST_BUILD_BOARD_TESTS)
  add_executable(orbvi_usb_transport_source_host
    ${ORBVI_REPO_ROOT}/board/src/transport_source_main.cpp)
  target_link_libraries(orbvi_usb_transport_source_host PRIVATE
    orbvi_usb_transport_benchmark)
  target_compile_options(orbvi_usb_transport_source_host PRIVATE
    -Wall -Wextra -Wpedantic)
  add_test(NAME transport_source_cli_help
    COMMAND orbvi_usb_transport_source_host --help)
  add_test(NAME transport_source_cli_rejects_invalid_hold
    COMMAND orbvi_usb_transport_source_host --post-send-hold-ms invalid)
  set_tests_properties(transport_source_cli_rejects_invalid_hold PROPERTIES
    WILL_FAIL TRUE)

  # Exercise the actual source executable against a private one-shot Unix
  # listener.  This opens neither the board socket nor a USB device.
  add_executable(test_transport_source_integration
    ${ORBVI_HOST_DIR}/tests/test_transport_source_integration.cpp)
  target_link_libraries(test_transport_source_integration PRIVATE
    orbvi_usb_transport_benchmark)
  target_compile_options(test_transport_source_integration PRIVATE
    -Wall -Wextra -Wpedantic)
  add_test(NAME transport_source_offline_integration
    COMMAND test_transport_source_integration
      $<TARGET_FILE:orbvi_usb_transport_source_host>)
  set_tests_properties(transport_source_offline_integration PROPERTIES
    TIMEOUT 15)
endif()

  add_test(NAME transport_validator_dry_run
    COMMAND bash ${ORBVI_HOST_DIR}/tests/test_validate_usb_transport.sh
      ${ORBVI_REPO_ROOT}/scripts/validate_usb_transport.sh)

  add_executable(test_raw10 ${ORBVI_REPO_ROOT}/protocol/tests/test_raw10.cpp)
  target_link_libraries(test_raw10 PRIVATE orbvi_usb_raw10)
  target_compile_options(test_raw10 PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME raw10_toolchain COMMAND test_raw10)
  add_test(NAME raw10_cli_help COMMAND orbvi_raw10_verify --help)
  add_test(NAME x5us_analyze_cli_help COMMAND orbvi_x5us_analyze --help)
  add_test(NAME receive_cli_help COMMAND orbvi_usb_receive --help)
  add_test(NAME receive_discard_cli
    COMMAND bash ${ORBVI_HOST_DIR}/tests/test_receiver_cli.sh
      $<TARGET_FILE:orbvi_usb_receive>)
  add_test(NAME receive_capture_requires_limit
    COMMAND orbvi_usb_receive --capture-stream unused.x5us)
  set_tests_properties(receive_capture_requires_limit PROPERTIES
    WILL_FAIL TRUE)
  add_test(NAME receive_capture_requires_v2
    COMMAND orbvi_usb_receive --protocol v1
      --capture-stream unused.x5us --capture-max-bytes 1024)
  set_tests_properties(receive_capture_requires_v2 PROPERTIES
    WILL_FAIL TRUE)
  add_test(NAME receive_until_stop_requires_v2
    COMMAND orbvi_usb_receive --protocol v1
      --capture-until-stop unused.x5us)
  set_tests_properties(receive_until_stop_requires_v2 PROPERTIES
    WILL_FAIL TRUE)
  add_test(NAME receive_capture_modes_are_exclusive
    COMMAND orbvi_usb_receive --capture-until-stop unused.x5us
      --capture-max-bytes 1024)
  set_tests_properties(receive_capture_modes_are_exclusive PROPERTIES
    WILL_FAIL TRUE)
  set(ORBVI_REAL_BOARD_SMOKE
    "${ORBVI_REPO_ROOT}/artifacts/board_smoke_20261014/real-smoke-raw16-v2.x5us")
  if(EXISTS "${ORBVI_REAL_BOARD_SMOKE}")
    add_test(NAME raw10_real_board_stream
      COMMAND orbvi_raw10_verify
        --stream "${ORBVI_REAL_BOARD_SMOKE}"
        --camera 0 --image-index 0 --rotate cw
        --output "${CMAKE_CURRENT_BINARY_DIR}/real-smoke-first-cw.raw10p"
        --output-format mipi-packed)
    set_tests_properties(raw10_real_board_stream PROPERTIES
      LABELS "real-board-offline" TIMEOUT 30)
    add_test(NAME x5us_analyze_real_board_stream
      COMMAND orbvi_x5us_analyze
        --stream "${ORBVI_REAL_BOARD_SMOKE}"
        --expect-camera-mask 1
        --min-camera-fps 30
        --min-imu-hz 900
        --max-sync-skew-ns 0)
    set_tests_properties(x5us_analyze_real_board_stream PROPERTIES
      LABELS "real-board-offline" TIMEOUT 30)
  endif()

  # This capture deliberately includes the camera/IIO startup pause.  The
  # full-run camera rate is 28.223 Hz, while skipping the first three camera
  # frames isolates a 30 Hz steady-state segment.  Requiring 29.9 Hz therefore
  # also detects an implementation that accidentally applies the gate to the
  # untrimmed timing series.
  set(ORBVI_REAL_BOARD_PACKED_STARTUP
    "${ORBVI_REPO_ROOT}/artifacts/board_packed_cam0_20261014/cam0-packed-60-ram.x5us")
  if(EXISTS "${ORBVI_REAL_BOARD_PACKED_STARTUP}")
    add_test(NAME x5us_analyze_real_board_steady_state
      COMMAND orbvi_x5us_analyze
        --stream "${ORBVI_REAL_BOARD_PACKED_STARTUP}"
        --expect-camera-mask 1
        --skip-camera-frames 3
        --min-camera-fps 29.9
        --min-imu-hz 900
        --max-sync-skew-ns 0)
    set_tests_properties(x5us_analyze_real_board_steady_state PROPERTIES
      LABELS "real-board-offline"
      PASS_REGULAR_EXPRESSION
        "camera0_steady_dt_gt_40ms=0[\r\n]+camera0_steady_dt_gt_50ms=0"
      TIMEOUT 30)
  endif()

  # Twenty complete synchronization groups captured from all four physical
  # cameras plus the paired physical IIO stream.  The bytes came through the
  # producer's Unix-socket sink rather than USB, so this is a deterministic
  # real-sensor/offline regression and must not be presented as a live USB
  # acceptance result.
  set(ORBVI_REAL_BOARD_FOUR_CAMERA
    "${ORBVI_REPO_ROOT}/artifacts/board_packed_cam4_20261014/cam4-packed-20.x5us")
  if(EXISTS "${ORBVI_REAL_BOARD_FOUR_CAMERA}")
    add_test(NAME x5us_analyze_real_board_four_camera
      COMMAND orbvi_x5us_analyze
        --stream "${ORBVI_REAL_BOARD_FOUR_CAMERA}"
        --expect-camera-mask 0xf
        --skip-camera-frames 3
        --min-camera-fps 29.5
        --min-imu-hz 900
        --max-sync-skew-ns 1000000)
    set_tests_properties(x5us_analyze_real_board_four_camera PROPERTIES
      LABELS "real-board-offline"
      PASS_REGULAR_EXPRESSION "result=PASS"
      TIMEOUT 30)
  endif()

if(ORBVI_HOST_BUILD_BOARD_TESTS)
  add_executable(test_board_raw10_codec
    ${ORBVI_REPO_ROOT}/board/tests/test_raw10_codec.cpp
    ${ORBVI_REPO_ROOT}/board/src/raw10_codec.cpp
  )
  target_include_directories(test_board_raw10_codec PRIVATE ${ORBVI_REPO_ROOT}/board/include)
  target_link_libraries(test_board_raw10_codec PRIVATE orbvi_usb_raw10)
  target_compile_options(test_board_raw10_codec PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME board_raw10_codec COMMAND test_board_raw10_codec)

  add_executable(test_parallel_image_processor
    ${ORBVI_REPO_ROOT}/board/tests/test_parallel_image_processor.cpp
    ${ORBVI_REPO_ROOT}/board/src/parallel_image_processor.cpp
    ${ORBVI_REPO_ROOT}/board/src/raw10_codec.cpp
    ${ORBVI_REPO_ROOT}/board/src/wire_encoder.cpp
  )
  target_include_directories(test_parallel_image_processor PRIVATE ${ORBVI_REPO_ROOT}/board/include)
  target_link_libraries(test_parallel_image_processor PRIVATE
    orbvi_usb_raw10 pthread)
  target_compile_options(test_parallel_image_processor PRIVATE
    -Wall -Wextra -Wpedantic)
  add_test(NAME parallel_image_processor COMMAND test_parallel_image_processor)

  add_executable(test_async_publisher
    ${ORBVI_REPO_ROOT}/board/tests/test_async_publisher.cpp
    ${ORBVI_REPO_ROOT}/board/src/async_publisher.cpp
    ${ORBVI_REPO_ROOT}/board/src/parallel_image_processor.cpp
    ${ORBVI_REPO_ROOT}/board/src/raw10_codec.cpp
    ${ORBVI_REPO_ROOT}/board/src/wire_encoder.cpp
  )
  target_include_directories(test_async_publisher PRIVATE ${ORBVI_REPO_ROOT}/board/include)
  target_link_libraries(test_async_publisher PRIVATE orbvi_usb_raw10 pthread)
  target_compile_options(test_async_publisher PRIVATE
    -Wall -Wextra -Wpedantic)
  add_test(NAME async_publisher COMMAND test_async_publisher)
  set_tests_properties(async_publisher PROPERTIES TIMEOUT 20)

  add_executable(test_service_reply_startup
    ${ORBVI_REPO_ROOT}/board/tests/test_service_reply_startup.cpp
    ${ORBVI_REPO_ROOT}/board/src/async_publisher.cpp
    ${ORBVI_REPO_ROOT}/board/src/parallel_image_processor.cpp
    ${ORBVI_REPO_ROOT}/board/src/raw10_codec.cpp
    ${ORBVI_REPO_ROOT}/board/src/wire_encoder.cpp
  )
  target_include_directories(test_service_reply_startup PRIVATE ${ORBVI_REPO_ROOT}/board/include)
  target_link_libraries(test_service_reply_startup PRIVATE orbvi_usb_raw10 Threads::Threads)
  target_compile_options(test_service_reply_startup PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME service_reply_startup COMMAND test_service_reply_startup)
  set_tests_properties(service_reply_startup PROPERTIES TIMEOUT 10)

  add_executable(test_unix_byte_stream
    ${ORBVI_REPO_ROOT}/board/tests/test_unix_byte_stream.cpp
    ${ORBVI_REPO_ROOT}/board/src/async_publisher.cpp
    ${ORBVI_REPO_ROOT}/board/src/parallel_image_processor.cpp
    ${ORBVI_REPO_ROOT}/board/src/raw10_codec.cpp
    ${ORBVI_REPO_ROOT}/board/src/wire_encoder.cpp
  )
  target_include_directories(test_unix_byte_stream PRIVATE ${ORBVI_REPO_ROOT}/board/include)
  target_link_libraries(test_unix_byte_stream PRIVATE orbvi_usb_raw10 pthread)
  target_compile_options(test_unix_byte_stream PRIVATE
    -Wall -Wextra -Wpedantic)
  add_test(NAME unix_byte_stream_gather COMMAND test_unix_byte_stream)
  set_tests_properties(unix_byte_stream_gather PROPERTIES TIMEOUT 20)

  add_executable(test_raw10_benchmark_gate
    ${ORBVI_REPO_ROOT}/board/tests/test_benchmark_gate.cpp
  )
  target_include_directories(test_raw10_benchmark_gate PRIVATE ${ORBVI_REPO_ROOT}/board/tests)
  target_compile_options(test_raw10_benchmark_gate PRIVATE
    -Wall -Wextra -Wpedantic)
  add_test(NAME raw10_benchmark_gate COMMAND test_raw10_benchmark_gate)

  add_executable(test_wire_encoder
    ${ORBVI_REPO_ROOT}/board/tests/test_wire_encoder.cpp
    ${ORBVI_REPO_ROOT}/board/src/wire_encoder.cpp
  )
  target_include_directories(test_wire_encoder PRIVATE ${ORBVI_REPO_ROOT}/board/include)
  target_link_libraries(test_wire_encoder PRIVATE orbvi_usb_protocol)
  target_compile_options(test_wire_encoder PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME wire_encoder COMMAND test_wire_encoder)

  add_executable(test_gpio_trigger
    ${ORBVI_REPO_ROOT}/board/tests/test_gpio_trigger.cpp
    ${ORBVI_REPO_ROOT}/board/src/gpio_trigger.cpp
  )
  target_include_directories(test_gpio_trigger PRIVATE ${ORBVI_REPO_ROOT}/board/include)
  target_link_libraries(test_gpio_trigger PRIVATE pthread)
  target_compile_options(test_gpio_trigger PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME gpio_trigger COMMAND test_gpio_trigger)
  set_tests_properties(gpio_trigger PROPERTIES TIMEOUT 10)

  add_executable(test_offline_e2e_stress
    ${ORBVI_HOST_DIR}/tests/test_offline_e2e_stress.cpp
    ${ORBVI_REPO_ROOT}/board/src/wire_encoder.cpp
  )
  target_include_directories(test_offline_e2e_stress PRIVATE ${ORBVI_REPO_ROOT}/board/include)
  target_link_libraries(test_offline_e2e_stress PRIVATE orbvi_usb_protocol pthread)
  target_compile_options(test_offline_e2e_stress PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME offline_e2e_stress COMMAND test_offline_e2e_stress)
  set_tests_properties(offline_e2e_stress PROPERTIES TIMEOUT 120)
endif()

endif()

install(TARGETS orbvi_usb_receive orbvi_usb_transport_sink orbvi_raw10_verify
  orbvi_x5us_analyze
  RUNTIME DESTINATION bin)

install(TARGETS orbvi_usb_capture ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(TARGETS orbvi_usb_receiver_summary
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)

install(FILES ${ORBVI_HOST_DIR}/include/orbvi_usb/raw_stream_capture.hpp
  DESTINATION include/orbvi_usb)

install(FILES ${ORBVI_HOST_DIR}/include/orbvi_usb/receiver_summary.hpp
  DESTINATION include/orbvi_usb)
install(PROGRAMS ${ORBVI_REPO_ROOT}/scripts/monitor_usb.sh DESTINATION bin RENAME orbvi_usb_monitor)
install(PROGRAMS ${ORBVI_REPO_ROOT}/scripts/usb_device_acl.sh DESTINATION bin
  RENAME orbvi_usb_acl)
install(PROGRAMS ${ORBVI_REPO_ROOT}/scripts/validate_usb_transport.sh DESTINATION bin
  RENAME orbvi_usb_transport_validate)
