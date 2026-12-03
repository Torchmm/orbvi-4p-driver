from pathlib import Path

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _boolean(value: str, name: str) -> bool:
    normalized = value.strip().lower()
    if normalized in {"1", "true", "yes", "on"}:
        return True
    if normalized in {"0", "false", "no", "off"}:
        return False
    raise RuntimeError(f"{name} must be true or false")


def _observer_action(context):
    enabled = _boolean(
        LaunchConfiguration("enable_gnss_observer").perform(context),
        "enable_gnss_observer",
    )
    if not enabled:
        return []

    values = {
        name: LaunchConfiguration(name).perform(context)
        for name in (
            "adb_serial",
            "observer_mode",
            "observer_remote_binary",
            "pps_device",
            "uart_device",
            "pps_assert_sysfs",
            "gnss_baud",
            "rmc_utc_second_offset",
            "pps_capture_uncertainty_ns",
            "observer_expected_sha256",
            "observation_topic",
            "reconnect_delay_seconds",
        )
    }
    if values["observer_mode"] not in {"direct", "ntpd"}:
        raise RuntimeError("observer_mode must be direct or ntpd")
    required = ["pps_capture_uncertainty_ns"]
    if values["observer_mode"] == "direct":
        required.extend(("gnss_baud", "rmc_utc_second_offset"))
    missing = [name for name in required if not values[name]]
    if missing:
        raise RuntimeError(
            "enable_gnss_observer requires launch arguments: "
            + ", ".join(missing)
        )

    trusted = _boolean(
        LaunchConfiguration("trusted_gnss_source").perform(context),
        "trusted_gnss_source",
    )
    if trusted and not values["observer_expected_sha256"]:
        raise RuntimeError(
            "trusted_gnss_source requires observer_expected_sha256"
        )

    executable = (
        Path(get_package_prefix("orbvi_time_sync"))
        / "lib"
        / "orbvi_time_sync"
        / "orbvi_gnss_observer_adb"
    )
    command = [
        str(executable),
        "--observer-mode",
        values["observer_mode"],
        "--pps-capture-uncertainty-ns",
        values["pps_capture_uncertainty_ns"],
        "--observation-topic",
        values["observation_topic"],
        "--reconnect-delay-seconds",
        values["reconnect_delay_seconds"],
    ]
    if values["observer_remote_binary"]:
        command.extend(("--remote-binary", values["observer_remote_binary"]))
    if values["observer_mode"] == "direct":
        command.extend(
            (
                "--pps-device",
                values["pps_device"],
                "--uart-device",
                values["uart_device"],
                "--baud",
                values["gnss_baud"],
                "--rmc-utc-second-offset",
                values["rmc_utc_second_offset"],
            )
        )
    else:
        command.extend(("--pps-assert-sysfs", values["pps_assert_sysfs"]))
    if values["adb_serial"]:
        command.extend(("--serial", values["adb_serial"]))
    if values["observer_expected_sha256"]:
        command.extend(
            ("--expected-sha256", values["observer_expected_sha256"])
        )
    if trusted:
        command.append("--trusted-source")
    return [
        ExecuteProcess(
            cmd=command,
            name="orbvi_gnss_observer_adb",
            output="screen",
        )
    ]


def generate_launch_description():
    config = (
        Path(get_package_share_directory("orbvi_time_sync"))
        / "config"
        / "time_sync.yaml"
    )
    declarations = [
        DeclareLaunchArgument("enable_gnss_observer", default_value="false"),
        DeclareLaunchArgument("trusted_gnss_source", default_value="false"),
        DeclareLaunchArgument("adb_serial", default_value=""),
        DeclareLaunchArgument("observer_mode", default_value="ntpd"),
        DeclareLaunchArgument(
            "observer_remote_binary",
            default_value="",
        ),
        DeclareLaunchArgument("pps_device", default_value="/dev/pps1"),
        DeclareLaunchArgument("uart_device", default_value="/dev/ttyS1"),
        DeclareLaunchArgument(
            "pps_assert_sysfs", default_value="/sys/class/pps/pps1/assert"
        ),
        DeclareLaunchArgument("gnss_baud", default_value=""),
        DeclareLaunchArgument("rmc_utc_second_offset", default_value=""),
        DeclareLaunchArgument("pps_capture_uncertainty_ns", default_value=""),
        DeclareLaunchArgument("observer_expected_sha256", default_value=""),
        DeclareLaunchArgument(
            "observation_topic", default_value="/orbvi/clock_sync/observation"
        ),
        DeclareLaunchArgument("reconnect_delay_seconds", default_value="5"),
        DeclareLaunchArgument("require_absolute", default_value="true"),
        DeclareLaunchArgument("target_domain", default_value="8"),
    ]
    node = Node(
        package="orbvi_time_sync",
        executable="orbvi_time_sync_node",
        name="orbvi_time_sync",
        output="screen",
        parameters=[
            str(config),
            {
                "mapping.observation_topic": LaunchConfiguration(
                    "observation_topic"
                ),
                "mapping.require_absolute": ParameterValue(
                    LaunchConfiguration("require_absolute"), value_type=bool
                ),
                "mapping.target_domain": ParameterValue(
                    LaunchConfiguration("target_domain"), value_type=int
                ),
            },
        ],
    )
    return LaunchDescription(
        declarations
        + [OpaqueFunction(function=_observer_action), node]
    )
