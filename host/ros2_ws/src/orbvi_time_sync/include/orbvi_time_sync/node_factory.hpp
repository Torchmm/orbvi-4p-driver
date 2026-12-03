#pragma once

#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>

#include <memory>

namespace orbvi::time_sync::ros2 {

std::shared_ptr<rclcpp::Node> make_time_sync_node(
    const rclcpp::NodeOptions& options = rclcpp::NodeOptions{});

}  // namespace orbvi::time_sync::ros2
