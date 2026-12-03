from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution(
        [FindPackageShare("orbvi_image_proc"), "config", "orbvi_image_proc.yaml"]
    )
    config = LaunchConfiguration("config")
    publish_mono = LaunchConfiguration("publish_mono")
    publish_color = LaunchConfiguration("publish_color")
    lazy = LaunchConfiguration("lazy")
    return LaunchDescription(
        [
            DeclareLaunchArgument("config", default_value=default_config),
            DeclareLaunchArgument("publish_mono", default_value="true"),
            DeclareLaunchArgument("publish_color", default_value="true"),
            DeclareLaunchArgument("lazy", default_value="true"),
            Node(
                package="orbvi_image_proc",
                executable="orbvi_bayer_converter",
                name="orbvi_bayer_converter",
                output="screen",
                parameters=[
                    config,
                    {
                        "publish_mono": ParameterValue(
                            publish_mono, value_type=bool
                        ),
                        "publish_color": ParameterValue(
                            publish_color, value_type=bool
                        ),
                        "lazy": ParameterValue(lazy, value_type=bool),
                    },
                ],
            ),
        ]
    )
