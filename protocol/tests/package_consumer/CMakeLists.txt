cmake_minimum_required(VERSION 3.16)
project(orbvi_protocol_consumer LANGUAGES CXX)
find_package(orbvi_protocol CONFIG REQUIRED)
add_executable(protocol_package_consumer main.cpp)
target_link_libraries(protocol_package_consumer PRIVATE
  orbvi_protocol::orbvi_usb_protocol
  orbvi_protocol::orbvi_usb_raw10
  orbvi_protocol::orbvi_usb_raw8_uvc
  orbvi_protocol::orbvi_usb_transport_benchmark
  orbvi_protocol::orbvi_clock_sync
  orbvi_protocol::orbvi_sensor_event_sync
  orbvi_protocol::orbvi_board_clock_sync
  orbvi_protocol::orbvi_gnss_observer
  orbvi_protocol::orbvi_ntpd_observer)
enable_testing()
add_test(NAME protocol_package_consumer COMMAND protocol_package_consumer)
