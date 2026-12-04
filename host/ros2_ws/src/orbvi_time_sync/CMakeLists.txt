cmake_minimum_required(VERSION 3.16)
project(orbvi_time_sync LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(orbvi_time_sync_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

get_filename_component(ORBVI_USB_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../.." ABSOLUTE)
if(NOT EXISTS "${ORBVI_USB_ROOT}/protocol/include/orbvi_timesync/clock_sync.hpp")
  message(FATAL_ERROR "orbvi_time_sync must remain inside this repository's host/ros2_ws/src")
endif()

# Build the single shared implementation without protocol's own tests/tools.
# Shared ROS cores keep installed consumers independent of private build targets.
set(ORBVI_PROTOCOL_BUILD_TESTS OFF)
set(ORBVI_PROTOCOL_INSTALL OFF)
set(ORBVI_PROTOCOL_BUILD_TOOLS OFF)
if(NOT TARGET orbvi_usb_protocol)
  add_subdirectory("${ORBVI_USB_ROOT}/protocol" "${CMAKE_CURRENT_BINARY_DIR}/protocol")
endif()

add_library(orbvi_time_sync_core SHARED
  src/adapter_core.cpp
)
set_target_properties(orbvi_time_sync_core PROPERTIES
  POSITION_INDEPENDENT_CODE ON)
target_include_directories(orbvi_time_sync_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${ORBVI_USB_ROOT}/protocol/include>
    $<INSTALL_INTERFACE:include>
)
# Keep protocol dependencies available to in-tree nodes and tests. They are
# absent from the installed core interface, whose public API is ROS-only.
target_link_libraries(orbvi_time_sync_core PUBLIC
  $<BUILD_INTERFACE:orbvi_clock_sync>)
# Match the keyword signature above; ament otherwise uses plain linking.
ament_target_dependencies(orbvi_time_sync_core PUBLIC diagnostic_msgs)
target_compile_options(orbvi_time_sync_core PRIVATE -Wall -Wextra -Wpedantic)

add_executable(orbvi_time_sync_node src/orbvi_time_sync_node.cpp)
target_link_libraries(orbvi_time_sync_node orbvi_time_sync_core)
ament_target_dependencies(orbvi_time_sync_node
  diagnostic_msgs orbvi_time_sync_msgs rclcpp sensor_msgs std_msgs)
target_compile_options(orbvi_time_sync_node PRIVATE -Wall -Wextra -Wpedantic)

set(ORBVI_TIME_SYNC_EXPORT_LIBRARIES orbvi_time_sync_core)

install(TARGETS orbvi_time_sync_core orbvi_time_sync_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY "${ORBVI_USB_ROOT}/protocol/include/orbvi_timesync"
  DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/orbvi_clock_observation_bridge.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME orbvi_clock_observation_bridge)
install(PROGRAMS scripts/orbvi_time_sync_live_probe.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME orbvi_time_sync_live_probe)
install(PROGRAMS "${ORBVI_USB_ROOT}/host/tools/time_sync/run_gnss_observer_adb.sh"
  DESTINATION lib/${PROJECT_NAME}
  RENAME orbvi_gnss_observer_adb)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_adapter_core test/test_adapter_core.cpp)
  if(TARGET test_adapter_core)
    target_link_libraries(test_adapter_core orbvi_time_sync_core)
    ament_target_dependencies(test_adapter_core diagnostic_msgs)
    target_compile_options(test_adapter_core PRIVATE -Wall -Wextra -Wpedantic)
  endif()

  ament_add_gtest(test_time_sync_topics
    test/test_time_sync_topics.cpp
    src/orbvi_time_sync_node.cpp
    TIMEOUT 20)
  if(TARGET test_time_sync_topics)
    target_compile_definitions(test_time_sync_topics PRIVATE
      ORBVI_TIME_SYNC_NO_MAIN)
    target_link_libraries(test_time_sync_topics orbvi_time_sync_core)
    ament_target_dependencies(test_time_sync_topics
      diagnostic_msgs orbvi_time_sync_msgs rclcpp sensor_msgs std_msgs)
    target_compile_options(test_time_sync_topics PRIVATE
      -Wall -Wextra -Wpedantic)
    file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/ros_test_logs")
    set_tests_properties(test_time_sync_topics PROPERTIES
      TIMEOUT 30
      ENVIRONMENT
        "RMW_IMPLEMENTATION=rmw_fastrtps_cpp;ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_test_logs")
  endif()
  add_test(NAME test_clock_observation_bridge_parser
    COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/scripts/orbvi_clock_observation_bridge.py
      --self-test)
  add_test(NAME test_time_sync_live_probe
    COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/scripts/orbvi_time_sync_live_probe.py
      --self-test)
  add_test(NAME test_time_sync_live_probe_empty_ros
    COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/scripts/orbvi_time_sync_live_probe.py
      --report-only --duration-sec 0.05)
  set_tests_properties(test_time_sync_live_probe_empty_ros PROPERTIES
    TIMEOUT 10
    ENVIRONMENT
      "RMW_IMPLEMENTATION=rmw_fastrtps_cpp;ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_test_logs")
endif()

ament_export_include_directories(include)
ament_export_libraries(${ORBVI_TIME_SYNC_EXPORT_LIBRARIES})
ament_export_dependencies(diagnostic_msgs orbvi_time_sync_msgs rclcpp)
ament_package()
