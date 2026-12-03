#pragma once

#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>

#include <memory>

namespace orbvi::usb::ros2 {

// Creates the USB bridge with the supplied ROS options.  Enabling
// use_intra_process_comms on these options lets a C++ algorithm in the same
// process receive the large Image messages without routing them through DDS.
std::shared_ptr<rclcpp::Node> make_orbvi_usb_node(
    const rclcpp::NodeOptions& options);

}  // namespace orbvi::usb::ros2
