from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = LaunchConfiguration("config")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=PathJoinSubstitution([
            FindPackageShare("orbvi_4p_driver"), "config", "orbvi_usb_nv12.yaml"])),
        DeclareLaunchArgument("publish_derived_images", default_value="false",
                              description="Enable optional mono/color preview topics"),
        Node(package="orbvi_4p_driver", executable="orbvi_4p_driver_node",
             name="orbvi_4p_driver", output="screen", parameters=[config]),
        Node(package="orbvi_image_proc", executable="orbvi_nv12_receiver",
             condition=IfCondition(LaunchConfiguration("publish_derived_images")),
             name="orbvi_nv12_receiver", output="screen", parameters=[{
                 "input_topic": "/orbvi/image_group", "qos_depth": 2,
                 "publish_mono": True, "publish_color": True}]),
    ])
