from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution(
        [FindPackageShare("orbvi_4p_driver"), "config", "orbvi_usb_nv12.yaml"]
    )
    config = LaunchConfiguration("config")
    group_enabled = LaunchConfiguration("four_camera_group_enabled")
    group_reliability = LaunchConfiguration("four_camera_group_reliability")
    group_depth = LaunchConfiguration("four_camera_group_qos_depth")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config",
                default_value=default_config,
                description="ORBVI USB ROS bridge parameter YAML",
            ),
            DeclareLaunchArgument(
                "four_camera_group_enabled",
                default_value="false",
                description="publish one atomic DDS sample per complete four-camera group",
            ),
            DeclareLaunchArgument(
                "four_camera_group_reliability",
                default_value="best_effort",
                description="best_effort or reliable",
            ),
            DeclareLaunchArgument(
                "four_camera_group_qos_depth",
                default_value="2",
                description="bounded aggregate DDS history depth",
            ),
            Node(
                package="orbvi_4p_driver",
                executable="orbvi_4p_driver_node",
                name="orbvi_4p_driver",
                output="screen",
                parameters=[
                    config,
                    {
                        "four_camera_group.enabled": ParameterValue(
                            group_enabled, value_type=bool
                        ),
                        "four_camera_group.reliability": group_reliability,
                        "four_camera_group.qos_depth": ParameterValue(
                            group_depth, value_type=int
                        ),
                    },
                ],
            ),
        ]
    )
