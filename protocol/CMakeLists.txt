cmake_minimum_required(VERSION 3.16)
project(orbvi_protocol VERSION 1.0.0 LANGUAGES CXX)

# Several ROS packages can embed the same source tree in one CMake build.
if(TARGET orbvi_usb_protocol)
  return()
endif()

set(_orbvi_protocol_standalone OFF)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(_orbvi_protocol_standalone ON)
endif()
option(ORBVI_PROTOCOL_BUILD_TESTS "Build portable protocol contract tests"
  ${_orbvi_protocol_standalone})
option(ORBVI_PROTOCOL_INSTALL "Install protocol libraries and CMake package"
  ${_orbvi_protocol_standalone})
set(_orbvi_protocol_tools_default OFF)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  set(_orbvi_protocol_tools_default ON)
endif()
option(ORBVI_PROTOCOL_BUILD_TOOLS "Build Linux clock observer/probe tools"
  ${_orbvi_protocol_tools_default})

find_package(Threads REQUIRED)
include(GNUInstallDirs)

function(orbvi_protocol_warnings target)
  if(MSVC)
    target_compile_options(${target} PRIVATE /W4 /utf-8)
  else()
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
  endif()
endfunction()

# Static PIC libraries can also be linked into ROS shared libraries. PUBLIC
# requirements give both embedded and installed consumers the same interface.
function(orbvi_protocol_library target)
  add_library(${target} STATIC ${ARGN})
  add_library(orbvi_protocol::${target} ALIAS ${target})
  target_compile_features(${target} PUBLIC cxx_std_17)
  set_target_properties(${target} PROPERTIES POSITION_INDEPENDENT_CODE ON
    CXX_EXTENSIONS OFF)
  target_include_directories(${target} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
  target_link_libraries(${target} PUBLIC Threads::Threads)
  orbvi_protocol_warnings(${target})
endfunction()

orbvi_protocol_library(orbvi_usb_protocol
  src/control_protocol.cpp src/device_control.cpp src/protocol.cpp src/stream_parser.cpp)
orbvi_protocol_library(orbvi_usb_raw10 src/raw10.cpp)
target_link_libraries(orbvi_usb_raw10 PUBLIC orbvi_usb_protocol)
orbvi_protocol_library(orbvi_usb_raw8_uvc src/raw8_uvc.cpp)
orbvi_protocol_library(orbvi_usb_transport_benchmark src/transport_benchmark.cpp)
target_link_libraries(orbvi_usb_transport_benchmark PUBLIC orbvi_usb_protocol)
orbvi_protocol_library(orbvi_clock_sync src/clock_sync.cpp src/session_identity.cpp)
orbvi_protocol_library(orbvi_sensor_event_sync src/sensor_event_sync.cpp)
target_link_libraries(orbvi_sensor_event_sync PUBLIC orbvi_clock_sync)
orbvi_protocol_library(orbvi_board_clock_sync src/board_clock_sync.cpp)
target_link_libraries(orbvi_board_clock_sync PUBLIC orbvi_clock_sync)
orbvi_protocol_library(orbvi_gnss_observer src/gnss_observer.cpp)
target_link_libraries(orbvi_gnss_observer PUBLIC orbvi_clock_sync)
orbvi_protocol_library(orbvi_ntpd_observer src/ntpd_observer.cpp)
target_link_libraries(orbvi_ntpd_observer PUBLIC orbvi_clock_sync orbvi_gnss_observer)

set(_orbvi_protocol_libraries
  orbvi_usb_protocol orbvi_usb_raw10 orbvi_usb_raw8_uvc
  orbvi_usb_transport_benchmark orbvi_clock_sync orbvi_sensor_event_sync
  orbvi_board_clock_sync orbvi_gnss_observer orbvi_ntpd_observer)

if(ORBVI_PROTOCOL_BUILD_TOOLS)
  if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
    message(FATAL_ERROR "ORBVI_PROTOCOL_BUILD_TOOLS requires Linux APIs")
  endif()
  add_executable(orbvi_gnss_observer_tool tools/gnss_observer_main.cpp)
  set_target_properties(orbvi_gnss_observer_tool PROPERTIES OUTPUT_NAME orbvi_gnss_observer)
  target_link_libraries(orbvi_gnss_observer_tool PRIVATE orbvi_gnss_observer)
  add_executable(orbvi_ntpd_observer_tool tools/ntpd_observer_main.cpp)
  set_target_properties(orbvi_ntpd_observer_tool PROPERTIES OUTPUT_NAME orbvi_ntpd_observer)
  target_link_libraries(orbvi_ntpd_observer_tool PRIVATE orbvi_ntpd_observer)
  add_executable(orbvi_clock_domains_probe tools/clock_domains_probe_main.cpp)
  target_link_libraries(orbvi_clock_domains_probe PRIVATE orbvi_board_clock_sync orbvi_clock_sync)
  add_executable(orbvi_pps_camera_analyze tools/pps_camera_analyze_main.cpp)
  target_link_libraries(orbvi_pps_camera_analyze PRIVATE orbvi_board_clock_sync orbvi_clock_sync)
  set(_orbvi_protocol_tools orbvi_gnss_observer_tool orbvi_ntpd_observer_tool
    orbvi_clock_domains_probe orbvi_pps_camera_analyze)
  foreach(_tool IN LISTS _orbvi_protocol_tools)
    orbvi_protocol_warnings(${_tool})
    set_target_properties(${_tool} PROPERTIES CXX_EXTENSIONS OFF)
  endforeach()
endif()

if(ORBVI_PROTOCOL_BUILD_TESTS)
  enable_testing()
  foreach(_test control_protocol device_control stream_parser raw10 raw8_uvc image_group_queue)
    add_executable(protocol_test_${_test} tests/test_${_test}.cpp)
    target_link_libraries(protocol_test_${_test} PRIVATE orbvi_usb_protocol)
    orbvi_protocol_warnings(protocol_test_${_test})
    add_test(NAME protocol_${_test} COMMAND protocol_test_${_test})
  endforeach()
  target_link_libraries(protocol_test_raw10 PRIVATE orbvi_usb_raw10)
  target_link_libraries(protocol_test_raw8_uvc PRIVATE orbvi_usb_raw8_uvc)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../board/src/device_parameter_store.cpp")
  add_executable(protocol_test_parameter_store
    ../board/tests/test_device_parameter_store.cpp ../board/src/device_parameter_store.cpp)
  target_include_directories(protocol_test_parameter_store PRIVATE ../board/include)
  target_link_libraries(protocol_test_parameter_store PRIVATE orbvi_usb_protocol)
  orbvi_protocol_warnings(protocol_test_parameter_store)
  add_test(NAME protocol_parameter_store COMMAND protocol_test_parameter_store)
  add_executable(protocol_test_device_time_status
    ../board/tests/test_device_time_status.cpp ../board/src/device_time_status.cpp)
  target_include_directories(protocol_test_device_time_status PRIVATE ../board/include)
  target_link_libraries(protocol_test_device_time_status PRIVATE orbvi_usb_protocol orbvi_ntpd_observer)
  orbvi_protocol_warnings(protocol_test_device_time_status)
  add_test(NAME protocol_device_time_status COMMAND protocol_test_device_time_status)
  add_executable(protocol_test_device_manager ../board/tests/test_device_control_manager.cpp
    ../board/src/device_control_manager.cpp ../board/src/device_parameter_store.cpp)
  target_include_directories(protocol_test_device_manager PRIVATE ../board/include)
  target_link_libraries(protocol_test_device_manager PRIVATE orbvi_usb_protocol)
  orbvi_protocol_warnings(protocol_test_device_manager)
  add_test(NAME protocol_device_manager COMMAND protocol_test_device_manager)
  add_executable(protocol_test_device_reply_stream ../board/tests/test_wire_encoder.cpp
    ../board/src/wire_encoder.cpp)
  target_include_directories(protocol_test_device_reply_stream PRIVATE ../board/include)
  target_link_libraries(protocol_test_device_reply_stream PRIVATE orbvi_usb_protocol)
  orbvi_protocol_warnings(protocol_test_device_reply_stream)
  add_test(NAME protocol_device_reply_stream COMMAND protocol_test_device_reply_stream)
  add_executable(protocol_test_nv12_transform ../board/tests/test_nv12_transform.cpp
    ../board/src/nv12_transform.cpp)
  target_include_directories(protocol_test_nv12_transform PRIVATE ../board/include)
  target_compile_features(protocol_test_nv12_transform PRIVATE cxx_std_17)
  orbvi_protocol_warnings(protocol_test_nv12_transform)
  add_test(NAME protocol_nv12_transform COMMAND protocol_test_nv12_transform)
  endif()
endif()

if(ORBVI_PROTOCOL_INSTALL)
  include(CMakePackageConfigHelpers)
  set(_orbvi_protocol_cmakedir "${CMAKE_INSTALL_LIBDIR}/cmake/orbvi_protocol")
  configure_package_config_file(cmake/orbvi_protocolConfig.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/orbvi_protocolConfig.cmake"
    INSTALL_DESTINATION "${_orbvi_protocol_cmakedir}")
  write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/orbvi_protocolConfigVersion.cmake"
    VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion)
  install(TARGETS orbvi_usb_protocol orbvi_usb_raw10 orbvi_usb_raw8_uvc
      orbvi_usb_transport_benchmark EXPORT orbvi_protocolTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})
  # Preserve the existing scoped time_sync installer as well as full installs.
  install(TARGETS orbvi_clock_sync orbvi_sensor_event_sync orbvi_board_clock_sync
      orbvi_gnss_observer orbvi_ntpd_observer
    EXPORT orbvi_protocolTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR} COMPONENT time_sync)
  if(_orbvi_protocol_tools)
    install(TARGETS orbvi_gnss_observer_tool orbvi_ntpd_observer_tool orbvi_clock_domains_probe
      RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR} COMPONENT time_sync)
    install(TARGETS orbvi_pps_camera_analyze RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
  endif()
  install(DIRECTORY include/orbvi_usb
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR} FILES_MATCHING PATTERN "*.hpp")
  install(DIRECTORY include/orbvi_timesync DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
    COMPONENT time_sync FILES_MATCHING PATTERN "*.hpp")
  install(EXPORT orbvi_protocolTargets NAMESPACE orbvi_protocol::
    DESTINATION "${_orbvi_protocol_cmakedir}")
  install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/orbvi_protocolConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/orbvi_protocolConfigVersion.cmake"
    DESTINATION "${_orbvi_protocol_cmakedir}")
endif()
