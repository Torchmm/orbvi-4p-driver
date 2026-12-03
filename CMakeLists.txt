cmake_minimum_required(VERSION 3.16)
project(orbvi_usb LANGUAGES CXX)

# Aggregate entry point; host and protocol also configure independently.
include(CTest)
option(ORBVI_HOST_BUILD_BOARD_TESTS
  "Build board integration helpers and cross-project tests" ON)
add_subdirectory(host)
