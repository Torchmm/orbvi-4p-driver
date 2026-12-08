#include "orbvi_4p_driver/orbvi_usb_node_factory.hpp"

#include <rclcpp/rclcpp.hpp>

#include <exception>
#include <iostream>
#include <memory>

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = orbvi::usb::ros2::make_orbvi_usb_node(rclcpp::NodeOptions{});
    rclcpp::spin(node);
  } catch (const std::exception& exception) {
    std::cerr << "orbvi_4p_driver: " << exception.what() << '\n';
    result = 2;
  }
  rclcpp::shutdown();
  return result;
}
