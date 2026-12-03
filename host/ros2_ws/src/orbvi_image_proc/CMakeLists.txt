cmake_minimum_required(VERSION 3.16)
project(orbvi_image_proc LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(orbvi_usb_msgs REQUIRED)
pkg_check_modules(OPENCV REQUIRED IMPORTED_TARGET opencv4)

add_library(orbvi_bayer_conversion src/bayer_conversion.cpp)
target_include_directories(orbvi_bayer_conversion
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(orbvi_bayer_conversion PUBLIC PkgConfig::OPENCV)
target_compile_options(orbvi_bayer_conversion PRIVATE
  -Wall -Wextra -Wpedantic)

add_executable(orbvi_bayer_converter src/bayer_converter_node.cpp)
target_link_libraries(orbvi_bayer_converter orbvi_bayer_conversion)
ament_target_dependencies(orbvi_bayer_converter
  rclcpp
  sensor_msgs
)
target_compile_options(orbvi_bayer_converter PRIVATE
  -Wall -Wextra -Wpedantic)

add_executable(orbvi_nv12_receiver src/nv12_receiver_node.cpp)
target_include_directories(orbvi_nv12_receiver PRIVATE include)
target_link_libraries(orbvi_nv12_receiver PkgConfig::OPENCV)
ament_target_dependencies(orbvi_nv12_receiver rclcpp sensor_msgs orbvi_usb_msgs)

install(TARGETS orbvi_bayer_conversion orbvi_bayer_converter orbvi_nv12_receiver
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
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
    target_compile_options(test_bayer_conversion PRIVATE
      -Wall -Wextra -Wpedantic)
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(orbvi_bayer_conversion)
ament_package()
