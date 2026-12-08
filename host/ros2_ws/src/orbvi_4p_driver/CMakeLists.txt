cmake_minimum_required(VERSION 3.16)
project(orbvi_4p_driver LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(orbvi_usb_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBUSB REQUIRED IMPORTED_TARGET libusb-1.0)
pkg_check_modules(OPENCV REQUIRED IMPORTED_TARGET opencv4)
find_package(Threads REQUIRED)

get_filename_component(ORBVI_USB_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../.." ABSOLUTE)
if(NOT EXISTS "${ORBVI_USB_ROOT}/protocol/include/orbvi_usb/protocol.hpp")
  message(FATAL_ERROR "orbvi_4p_driver must remain inside this repository's host/ros2_ws/src")
endif()

# Build the single shared implementation without protocol's own tests/tools.
# Shared ROS cores absorb private static dependencies for installed consumers.
set(ORBVI_PROTOCOL_BUILD_TESTS OFF)
set(ORBVI_PROTOCOL_INSTALL OFF)
set(ORBVI_PROTOCOL_BUILD_TOOLS OFF)
if(NOT TARGET orbvi_usb_protocol)
  add_subdirectory("${ORBVI_USB_ROOT}/protocol" "${CMAKE_CURRENT_BINARY_DIR}/protocol")
endif()

add_library(orbvi_4p_driver_core SHARED
  src/core.cpp
)
set_target_properties(orbvi_4p_driver_core PROPERTIES
  POSITION_INDEPENDENT_CODE ON)
target_include_directories(orbvi_4p_driver_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${ORBVI_USB_ROOT}/protocol/include>
    $<BUILD_INTERFACE:${ORBVI_USB_ROOT}/host/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(orbvi_4p_driver_core
  PUBLIC Threads::Threads
    $<BUILD_INTERFACE:orbvi_usb_protocol>
    $<BUILD_INTERFACE:orbvi_usb_raw10>
    $<BUILD_INTERFACE:orbvi_usb_raw8_uvc>
  PRIVATE orbvi_usb_protocol orbvi_usb_raw10 orbvi_usb_raw8_uvc)
target_compile_options(orbvi_4p_driver_core PRIVATE -Wall -Wextra -Wpedantic)

add_library(orbvi_4p_driver_component SHARED
  src/orbvi_usb_node.cpp
  src/usb_bulk_source.cpp
  "${ORBVI_USB_ROOT}/host/src/libusb_control.cpp"
  "${ORBVI_USB_ROOT}/host/src/v4l2_raw8_source.cpp"
)
target_compile_definitions(orbvi_4p_driver_component PRIVATE
  ORBVI_USB_ROS_NO_MAIN
  ORBVI_USB_ROS_COMPONENT
)
target_link_libraries(orbvi_4p_driver_component
  orbvi_4p_driver_core orbvi_usb_protocol orbvi_usb_raw8_uvc
      PkgConfig::LIBUSB Threads::Threads)
ament_target_dependencies(orbvi_4p_driver_component
  diagnostic_msgs
  orbvi_usb_msgs
  rclcpp
  rclcpp_components
  sensor_msgs
  std_msgs
)
target_compile_options(orbvi_4p_driver_component PRIVATE
  -Wall -Wextra -Wpedantic)
rclcpp_components_register_nodes(orbvi_4p_driver_component
  "orbvi::usb::ros2::OrbviUsbNode")

add_executable(orbvi_4p_driver_node src/orbvi_usb_main.cpp)
target_link_libraries(orbvi_4p_driver_node orbvi_4p_driver_component)
ament_target_dependencies(orbvi_4p_driver_node rclcpp)
target_compile_options(orbvi_4p_driver_node PRIVATE -Wall -Wextra -Wpedantic)

add_executable(orbvi_4p_driver_image_benchmark
  src/image_pipeline_benchmark.cpp
)
target_link_libraries(orbvi_4p_driver_image_benchmark orbvi_4p_driver_core)
target_compile_options(orbvi_4p_driver_image_benchmark PRIVATE
  -Wall -Wextra -Wpedantic)

add_executable(orbvi_ros_timestamp_recorder
  src/timestamp_recorder.cpp
)
ament_target_dependencies(orbvi_ros_timestamp_recorder
  diagnostic_msgs
  rclcpp
  sensor_msgs
)
target_link_libraries(orbvi_ros_timestamp_recorder orbvi_4p_driver_component)
target_compile_options(orbvi_ros_timestamp_recorder PRIVATE
  -Wall -Wextra -Wpedantic)

add_executable(orbvi_four_camera_group_audit
  src/four_camera_group_audit.cpp
)
ament_target_dependencies(orbvi_four_camera_group_audit
  diagnostic_msgs
  orbvi_usb_msgs
  rclcpp
)
target_compile_options(orbvi_four_camera_group_audit PRIVATE
  -Wall -Wextra -Wpedantic)

add_executable(orbvi_four_camera_group_test_publisher
  src/four_camera_group_test_publisher.cpp
)
ament_target_dependencies(orbvi_four_camera_group_test_publisher
  orbvi_usb_msgs
  rclcpp
)
target_compile_options(orbvi_four_camera_group_test_publisher PRIVATE
  -Wall -Wextra -Wpedantic)

add_executable(orbvi_four_camera_group_intra_benchmark
  src/four_camera_group_intra_benchmark.cpp
)
ament_target_dependencies(orbvi_four_camera_group_intra_benchmark
  orbvi_usb_msgs
  rclcpp
)
target_compile_options(orbvi_four_camera_group_intra_benchmark PRIVATE
  -Wall -Wextra -Wpedantic)

add_library(orbvi_bayer_conversion src/bayer_conversion.cpp)
target_include_directories(orbvi_bayer_conversion PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(orbvi_bayer_conversion PUBLIC PkgConfig::OPENCV)
target_compile_options(orbvi_bayer_conversion PRIVATE -Wall -Wextra -Wpedantic)

add_executable(orbvi_bayer_converter src/bayer_converter_node.cpp)
target_link_libraries(orbvi_bayer_converter orbvi_bayer_conversion)
ament_target_dependencies(orbvi_bayer_converter rclcpp sensor_msgs)
target_compile_options(orbvi_bayer_converter PRIVATE -Wall -Wextra -Wpedantic)

add_executable(orbvi_nv12_receiver src/nv12_receiver_node.cpp)
target_include_directories(orbvi_nv12_receiver PRIVATE include)
target_link_libraries(orbvi_nv12_receiver PkgConfig::OPENCV)
ament_target_dependencies(orbvi_nv12_receiver rclcpp sensor_msgs orbvi_usb_msgs)

install(TARGETS orbvi_4p_driver_core orbvi_4p_driver_component orbvi_4p_driver_node
  orbvi_4p_driver_image_benchmark orbvi_ros_timestamp_recorder
  orbvi_four_camera_group_audit
  orbvi_four_camera_group_test_publisher
  orbvi_four_camera_group_intra_benchmark
  orbvi_bayer_conversion orbvi_bayer_converter orbvi_nv12_receiver
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY "${ORBVI_USB_ROOT}/protocol/include/orbvi_usb" DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # Portable end-to-end test also runs natively with host/tests/native/test_external_time_native.cmd.
  add_executable(test_external_time_native
    test/test_external_time_native.cpp
    "${ORBVI_USB_ROOT}/board/src/wire_encoder.cpp"
    "${ORBVI_USB_ROOT}/board/src/time_metadata_mapper.cpp")
  target_include_directories(test_external_time_native PRIVATE
    "${ORBVI_USB_ROOT}/board/include")
  target_link_libraries(test_external_time_native PRIVATE
    orbvi_4p_driver_core orbvi_usb_protocol orbvi_board_clock_sync)
  add_test(NAME test_external_time_native COMMAND test_external_time_native)
  set_tests_properties(test_external_time_native PROPERTIES TIMEOUT 15)

  find_package(ament_cmake_gtest REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_executable(test_nv12_view_portable test/test_nv12_view_portable.cpp)
  target_include_directories(test_nv12_view_portable PRIVATE include)
  add_test(NAME test_nv12_view_portable COMMAND test_nv12_view_portable)

  ament_add_gtest(test_nv12_conversion test/test_nv12_conversion.cpp)
  if(TARGET test_nv12_conversion)
    target_include_directories(test_nv12_conversion PRIVATE include)
    target_link_libraries(test_nv12_conversion PkgConfig::OPENCV)
    ament_target_dependencies(test_nv12_conversion orbvi_usb_msgs)
  endif()

  ament_add_gtest(test_bayer_conversion test/test_bayer_conversion.cpp)
  if(TARGET test_bayer_conversion)
    target_link_libraries(test_bayer_conversion orbvi_bayer_conversion)
    target_compile_options(test_bayer_conversion PRIVATE -Wall -Wextra -Wpedantic)
  endif()

  ament_add_gtest(test_orbvi_4p_driver_core test/test_core.cpp)
  if(TARGET test_orbvi_4p_driver_core)
    target_link_libraries(test_orbvi_4p_driver_core orbvi_4p_driver_core)
    target_compile_options(test_orbvi_4p_driver_core PRIVATE
      -Wall -Wextra -Wpedantic)
  endif()

  ament_add_gtest(test_image_group_message test/test_image_group_message.cpp)
  if(TARGET test_image_group_message)
    ament_target_dependencies(test_image_group_message orbvi_usb_msgs rclcpp)
  endif()

  ament_add_gtest(test_four_camera_group_message
    test/test_four_camera_group_message.cpp)
  if(TARGET test_four_camera_group_message)
    ament_target_dependencies(test_four_camera_group_message
      orbvi_usb_msgs
      rclcpp
    )
  endif()

  set(ORBVI_REAL_REPLAY_CANDIDATE
    "${ORBVI_USB_ROOT}/artifacts/board_smoke_20261014/real-smoke-raw16-v2.x5us")
  set(ORBVI_REAL_CAM4_REPLAY_CANDIDATE
    "${ORBVI_USB_ROOT}/artifacts/board_packed_cam4_20261014/cam4-packed-20.x5us")
  set(ORBVI_REAL_REPLAY "")
  set(ORBVI_REAL_CAM4_REPLAY "")
  if(EXISTS "${ORBVI_REAL_REPLAY_CANDIDATE}")
    set(ORBVI_REAL_REPLAY "${ORBVI_REAL_REPLAY_CANDIDATE}")
  endif()
  if(EXISTS "${ORBVI_REAL_CAM4_REPLAY_CANDIDATE}")
    set(ORBVI_REAL_CAM4_REPLAY "${ORBVI_REAL_CAM4_REPLAY_CANDIDATE}")
  endif()
  ament_add_gtest(test_orbvi_4p_driver_replay_topics
    test/test_replay_topics.cpp
    src/usb_bulk_source.cpp
    "${ORBVI_USB_ROOT}/host/src/libusb_control.cpp"
    "${ORBVI_USB_ROOT}/host/src/v4l2_raw8_source.cpp"
    TIMEOUT 30
  )
  if(TARGET test_orbvi_4p_driver_replay_topics)
    target_compile_definitions(test_orbvi_4p_driver_replay_topics PRIVATE
      ORBVI_USB_ROS_NO_MAIN
      "ORBVI_REAL_REPLAY_PATH=\"${ORBVI_REAL_REPLAY}\""
      "ORBVI_REAL_CAM4_REPLAY_PATH=\"${ORBVI_REAL_CAM4_REPLAY}\"")
    target_link_libraries(test_orbvi_4p_driver_replay_topics
      orbvi_4p_driver_core orbvi_usb_protocol orbvi_usb_raw8_uvc
      PkgConfig::LIBUSB Threads::Threads)
    ament_target_dependencies(test_orbvi_4p_driver_replay_topics
      diagnostic_msgs
      orbvi_usb_msgs
      rclcpp
      sensor_msgs
      std_msgs
    )
    target_compile_options(test_orbvi_4p_driver_replay_topics PRIVATE
      -Wall -Wextra -Wpedantic
      # The replay test deliberately includes orbvi_usb_node.cpp so it can
      # exercise the private node implementation without exporting it as API.
      # GCC otherwise diagnoses its anonymous helper members on the externally
      # linked node class; that warning is specific to this test-only pattern.
      -Wno-subobject-linkage)
    file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/ros_test_logs")
    set_tests_properties(test_orbvi_4p_driver_replay_topics PROPERTIES
      TIMEOUT 45
      ENVIRONMENT
        "RMW_IMPLEMENTATION=rmw_fastrtps_cpp;ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_test_logs")
  endif()

  add_test(
    NAME test_orbvi_4p_driver_topic_probe
    COMMAND "${Python3_EXECUTABLE}"
      "${ORBVI_USB_ROOT}/scripts/tests/test_ros_topic_probe.py"
  )
  set_tests_properties(test_orbvi_4p_driver_topic_probe PROPERTIES TIMEOUT 15)

  add_test(
    NAME test_orbvi_4p_driver_image_benchmark_smoke
    COMMAND orbvi_4p_driver_image_benchmark
      --iterations 2
      --minimum-groups-per-second 0
  )
  set_tests_properties(test_orbvi_4p_driver_image_benchmark_smoke PROPERTIES
    TIMEOUT 20)
endif()

ament_export_include_directories(include)
ament_export_libraries(orbvi_4p_driver_core orbvi_bayer_conversion)
ament_package()
