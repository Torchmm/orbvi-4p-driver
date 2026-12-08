#!/usr/bin/env python3
"""Cross-process ROS 2 topic and transport-evidence probe for ORBVI.

The probe is receive-only: it subscribes to ROS topics and never opens USB or
contacts the board. ``--live-usb`` only passes after the bridge diagnostics
prove that the samples came from a SuperSpeed Bulk-IN connection and an active
strict X5US v2 session. Replay mode remains explicitly non-USB evidence.
"""

import argparse
import json
import math
import os
import pathlib
import sys
import time
from typing import Dict, Optional

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import Image, Imu


IMAGE_QOS_DEPTH = 1
DEFAULT_IMU_QOS_DEPTH = 4096
MAX_IMU_QOS_DEPTH = 65536
DIAGNOSTIC_QOS_DEPTH = 10
TIME_MAPPER_STATUS_NAMES = tuple(
    [f"orbvi_4p_driver/time/camera{camera}" for camera in range(4)]
    + ["orbvi_4p_driver/time/imu"]
)

REQUIRED_ZERO_STREAM_FIELDS = (
    "parser_discarded_bytes",
    "inactive_session_records",
    "parser_malformed_records",
    "parser_checksum_errors",
    "parser_sequence_errors",
    "parser_sequence_gaps",
    "image_group_id_gaps",
    "image_group_id_reorders",
    "camera_frame_id_gaps",
    "camera_frame_id_reorders",
    "image_groups_crc_dropped",
    "image_groups_queue_dropped",
    "image_groups_stale_dropped",
    "image_groups_mapping_dropped",
    "image_groups_transform_dropped",
    "imu_queue_dropped",
    "imu_stale_dropped",
    "imu_mapping_dropped",
    "imu_decode_dropped",
    "unsupported_messages",
)


def auto_int(value: str) -> int:
    return int(value, 0)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=1088)
    parser.add_argument("--encoding", default="bayer_grbg16")
    parser.add_argument("--bytes-per-pixel", type=int, default=2)
    parser.add_argument(
        "--camera-transport",
        choices=("x5us", "uvc-raw8"),
        default="x5us",
    )
    evidence = parser.add_mutually_exclusive_group()
    evidence.add_argument(
        "--live-usb",
        action="store_true",
        help=(
            "require diagnostics proving live SuperSpeed USB Bulk-IN and an "
            "active error-free X5US v2 session"
        ),
    )
    evidence.add_argument(
        "--require-replay-diagnostic",
        action="store_true",
        help="require the explicit replay/non-USB diagnostic",
    )
    parser.add_argument("--minimum-usb-speed-mbps", type=int, default=5000)
    parser.add_argument("--expected-camera-mask", type=auto_int, default=0x0F)
    parser.add_argument("--minimum-images-per-camera", type=int, default=1)
    parser.add_argument("--minimum-imu-samples", type=int, default=1)
    parser.add_argument(
        "--minimum-active-span-seconds",
        type=float,
        default=0.0,
        help=(
            "minimum IMU header timestamp span before success; this measures "
            "the active stream window instead of wrapper startup time"
        ),
    )
    parser.add_argument(
        "--minimum-diagnostic-image-groups",
        type=int,
        default=None,
        help=(
            "minimum bridge image_groups_published before success; defaults "
            "to --minimum-images-per-camera for backward compatibility"
        ),
    )
    parser.add_argument(
        "--minimum-diagnostic-imu-published",
        type=int,
        default=None,
        help=(
            "minimum bridge imu_published before success; defaults to "
            "--minimum-imu-samples for backward compatibility"
        ),
    )
    parser.add_argument(
        "--minimum-usb-bytes",
        type=int,
        default=1,
        help="minimum bridge Bulk-IN bytes before success (default 1)",
    )
    parser.add_argument(
        "--imu-qos-depth",
        type=int,
        default=DEFAULT_IMU_QOS_DEPTH,
        help=(
            "independent KEEP_LAST depth for /orbvi/imu0 (default 4096); image and "
            "subscriptions remain depth 1 to bound large-message memory"
        ),
    )
    parser.add_argument(
        "--usb-ready-file",
        default="",
        help=(
            "atomically write USB diagnostic JSON after the live bridge has "
            "claimed a SuperSpeed connection; only valid with --live-usb"
        ),
    )
    return parser.parse_args()


def values_by_key(status: DiagnosticStatus) -> Dict[str, str]:
    return {value.key: value.value for value in status.values}


def integer_value(values: Dict[str, str], key: str) -> Optional[int]:
    value = values.get(key)
    if value is None:
        return None
    try:
        return int(value, 0)
    except ValueError:
        return None


def diagnostic_level(status: DiagnosticStatus) -> int:
    level = status.level
    if isinstance(level, (bytes, bytearray)):
        level = level[0]
    return int(level)


def status_summary(status: DiagnosticStatus) -> dict:
    return {
        "level": diagnostic_level(status),
        "message": status.message,
        "values": values_by_key(status),
    }


def best_effort_volatile_qos(depth: int) -> QoSProfile:
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )


def subscriber_qos_profiles(imu_qos_depth: int) -> dict:
    return {
        "image": best_effort_volatile_qos(IMAGE_QOS_DEPTH),
        "imu": QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=imu_qos_depth,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        ),
    }


def subscriber_qos_summary(imu_qos_depth: int) -> dict:
    common = {
        "history": "keep_last",
        "reliability": "best_effort",
        "durability": "volatile",
    }
    return {
        "image": {**common, "depth": IMAGE_QOS_DEPTH, "subscriptions": 4},
        "imu": {**common, "reliability": "reliable", "depth": imu_qos_depth, "subscriptions": 1},
        "diagnostics": {
            "history": "keep_last",
            "depth": DIAGNOSTIC_QOS_DEPTH,
            "reliability": "reliable",
            "durability": "volatile",
            "subscriptions": 1,
        },
    }


def diagnostic_thresholds(args: argparse.Namespace) -> dict:
    image_groups = getattr(args, "minimum_diagnostic_image_groups", None)
    if image_groups is None:
        image_groups = args.minimum_images_per_camera
    imu_published = getattr(args, "minimum_diagnostic_imu_published", None)
    if imu_published is None:
        imu_published = args.minimum_imu_samples
    return {
        "image_groups_published": image_groups,
        "imu_published": imu_published,
        "usb_bytes": getattr(args, "minimum_usb_bytes", 1),
    }


class TopicProbe(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__(f"orbvi_usb_topic_probe_{os.getpid()}")
        self.args = args
        self.seen = set()
        self.metadata_checked = set()
        self.errors = []
        acceptance_thresholds = {
            "subscriber_images_per_camera": args.minimum_images_per_camera,
            "subscriber_imu_callbacks": args.minimum_imu_samples,
            "active_stream_span_seconds": args.minimum_active_span_seconds,
        }
        if args.live_usb:
            acceptance_thresholds["bridge_diagnostics"] = diagnostic_thresholds(
                args
            )
        else:
            acceptance_thresholds["bridge_diagnostics"] = (
                "not applied outside --live-usb"
            )
        self.summary = {
            "subscriber_qos": subscriber_qos_summary(args.imu_qos_depth),
            "subscriber_delivery_accounting": {
                "sample_counts": "callbacks delivered to this probe",
                "publisher_diagnostics": (
                    "bridge-side counts only; never satisfy subscriber minima"
                ),
                "dds_subscriber_drops_observable": False,
                "dds_drop_note": (
                    "DDS losses cannot be counted exactly without an end-to-end "
                    "sequence in each ROS message; any callback-count deficit "
                    "still fails the requested subscriber threshold"
                ),
            },
            "acceptance_thresholds": acceptance_thresholds,
        }
        self.sample_counts = {
            **{f"cam{camera}_image": 0 for camera in range(4)},
            "imu": 0,
        }
        self.first_stamp_ns = {}
        self.last_stamp_ns = {}
        self.usb_ready_written = False
        self.image_subscriptions = []
        sensor_qos = subscriber_qos_profiles(args.imu_qos_depth)
        for camera in range(4):
            self.image_subscriptions.append(
                self.create_subscription(
                    Image,
                    f"/orbvi/cam{camera}/image_raw",
                    lambda message, camera=camera: self.on_image(camera, message),
                    sensor_qos["image"],
                )
            )
        self.create_subscription(Imu, "/orbvi/imu0", self.on_imu, sensor_qos["imu"])
        diagnostic_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=DIAGNOSTIC_QOS_DEPTH,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(
            DiagnosticArray, "/orbvi/diagnostics", self.on_diagnostics, diagnostic_qos
        )

    @staticmethod
    def stamp_ns(message) -> int:
        return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec

    @classmethod
    def stamp_is_nonzero(cls, message) -> bool:
        return cls.stamp_ns(message) != 0

    def reject(self, topic: str, reason: str) -> None:
        error = f"{topic}: {reason}"
        if error not in self.errors:
            self.errors.append(error)

    def record_timed_sample(self, key: str, stamp_ns: int) -> None:
        self.sample_counts[key] += 1
        self.first_stamp_ns.setdefault(key, stamp_ns)
        self.last_stamp_ns[key] = stamp_ns

    def timed_sample_summary(self, key: str) -> dict:
        count = self.sample_counts[key]
        first = self.first_stamp_ns.get(key, 0)
        last = self.last_stamp_ns.get(key, 0)
        result = {
            "samples": count,
            "first_stamp_ns": first,
            "last_stamp_ns": last,
        }
        if count > 1 and last > first:
            result["header_rate_hz"] = (count - 1) * 1_000_000_000.0 / (last - first)
        return result

    def on_image(self, camera: int, message: Image) -> None:
        key = f"cam{camera}_image"
        self.record_timed_sample(key, self.stamp_ns(message))
        if key not in self.metadata_checked:
            topic = f"/orbvi/cam{camera}/image_raw"
            expected_frame = f"orbvi_camera{camera}_optical_frame"
            expected_step = self.args.width * self.args.bytes_per_pixel
            expected_bytes = expected_step * self.args.height
            checks = {
                "width": (message.width, self.args.width),
                "height": (message.height, self.args.height),
                "encoding": (message.encoding, self.args.encoding),
                "step": (message.step, expected_step),
                "data_bytes": (len(message.data), expected_bytes),
                "frame_id": (message.header.frame_id, expected_frame),
                "is_bigendian": (message.is_bigendian, 0),
            }
            for name, (actual, expected) in checks.items():
                if actual != expected:
                    self.reject(topic, f"{name}={actual!r}, expected {expected!r}")
            if not self.stamp_is_nonzero(message):
                self.reject(topic, "zero acquisition timestamp")
            self.summary[key] = {
                "width": message.width,
                "height": message.height,
                "encoding": message.encoding,
                "step": message.step,
                "data_bytes": len(message.data),
                "frame_id": message.header.frame_id,
            }
            self.metadata_checked.add(key)
        self.summary[key].update(self.timed_sample_summary(key))
        if self.sample_counts[key] >= self.args.minimum_images_per_camera:
            self.seen.add(key)

    def release_completed_image_subscriptions(self) -> None:
        """Stop copying multi-megabyte images after subscriber proof is met.

        Long soak duration is enforced independently by bridge diagnostics,
        USB bytes and board-side evidence. Keeping four Python image
        deserializers active after their explicit callback thresholds have
        been met would benchmark the probe rather than the C++ ROS bridge.
        """
        required = {f"cam{camera}_image" for camera in range(4)}
        if self.image_subscriptions and required.issubset(self.seen):
            for subscription in self.image_subscriptions:
                self.destroy_subscription(subscription)
            self.image_subscriptions.clear()
            self.summary["subscriber_qos"]["image"]["active_after_threshold"] = False

    def on_imu(self, message: Imu) -> None:
        self.record_timed_sample("imu", self.stamp_ns(message))
        if "imu" not in self.metadata_checked:
            if message.header.frame_id != "orbvi_imu_frame":
                self.reject("/orbvi/imu0", f"frame_id={message.header.frame_id!r}")
            if not self.stamp_is_nonzero(message):
                self.reject("/orbvi/imu0", "zero acquisition timestamp")
            if message.orientation_covariance[0] != -1.0:
                self.reject("/orbvi/imu0", "orientation_covariance[0] is not -1")
            numbers = (
                message.angular_velocity.x,
                message.angular_velocity.y,
                message.angular_velocity.z,
                message.linear_acceleration.x,
                message.linear_acceleration.y,
                message.linear_acceleration.z,
            )
            if not all(math.isfinite(value) for value in numbers):
                self.reject("/orbvi/imu0", "non-finite SI sample")
            self.summary["imu"] = {
                "frame_id": message.header.frame_id,
                "orientation_unavailable": bool(
                    message.orientation_covariance[0] == -1.0
                ),
            }
            self.metadata_checked.add("imu")
        self.summary["imu"].update(self.timed_sample_summary("imu"))
        first = self.first_stamp_ns.get("imu", 0)
        last = self.last_stamp_ns.get("imu", 0)
        active_span_seconds = max(0, last - first) / 1_000_000_000.0
        self.summary["imu"]["active_span_seconds"] = active_span_seconds
        if (
            self.sample_counts["imu"] >= self.args.minimum_imu_samples
            and active_span_seconds >= self.args.minimum_active_span_seconds
        ):
            self.seen.add("imu")

    def inspect_replay_diagnostics(self, statuses: Dict[str, DiagnosticStatus]) -> None:
        replay = statuses.get("orbvi_4p_driver/replay")
        if replay is None:
            self.summary["diagnostics_waiting"] = "replay status not received"
            return
        values = values_by_key(replay)
        if "not a USB" not in replay.message:
            self.reject("/orbvi/diagnostics", "replay status lacks USB evidence warning")
        if values.get("transport_mode") != "replay":
            self.reject("/orbvi/diagnostics", "replay status lacks transport_mode=replay")
        self.summary["diagnostics"] = {
            "replay": status_summary(replay),
        }
        self.summary.pop("diagnostics_waiting", None)
        self.seen.add("diagnostics")

    def inspect_live_diagnostics(self, statuses: Dict[str, DiagnosticStatus]) -> None:
        usb = statuses.get("orbvi_4p_driver/usb")
        stream = statuses.get("orbvi_4p_driver/x5us")
        raw8 = statuses.get("orbvi_4p_driver/uvc_raw8")
        timestamp_selection = statuses.get(
            "orbvi_4p_driver/timestamp_selection")
        raw8_required = self.args.camera_transport == "uvc-raw8"
        if usb is None or stream is None or (raw8_required and raw8 is None):
            missing = []
            if usb is None:
                missing.append("orbvi_4p_driver/usb")
            if stream is None:
                missing.append("orbvi_4p_driver/x5us")
            if raw8_required and raw8 is None:
                missing.append("orbvi_4p_driver/uvc_raw8")
            self.summary["diagnostics_waiting"] = "missing " + ", ".join(missing)
            return

        usb_values = values_by_key(usb)
        stream_values = values_by_key(stream)
        raw8_values = values_by_key(raw8) if raw8 is not None else {}
        mapper_statuses = {
            name: statuses[name]
            for name in TIME_MAPPER_STATUS_NAMES
            if name in statuses
        }
        self.summary["diagnostics"] = {
            "usb": status_summary(usb),
            "x5us": status_summary(stream),
            "time_mappers": {
                name: status_summary(value)
                for name, value in mapper_statuses.items()
            },
        }
        if raw8 is not None:
            self.summary["diagnostics"]["uvc_raw8"] = status_summary(raw8)
        if timestamp_selection is not None:
            self.summary["diagnostics"]["timestamp_selection"] = (
                status_summary(timestamp_selection)
            )

        fatal = []
        if usb_values.get("transport_mode") not in (None, "usb"):
            fatal.append(f"USB transport_mode={usb_values.get('transport_mode')!r}")
        if stream_values.get("transport_mode") not in (None, "usb"):
            fatal.append(f"X5US transport_mode={stream_values.get('transport_mode')!r}")

        usb_errors = integer_value(usb_values, "errors")
        if usb_errors is None:
            fatal.append("USB errors is missing or invalid")
        elif usb_errors != 0:
            fatal.append(f"USB errors={usb_errors}")
        usb_disconnects = integer_value(usb_values, "disconnects")
        if usb_disconnects is None:
            fatal.append("USB disconnects is missing or invalid")
        elif usb_disconnects != 0:
            fatal.append(f"USB disconnects={usb_disconnects}")
        for key in REQUIRED_ZERO_STREAM_FIELDS:
            value = integer_value(stream_values, key)
            if value is None:
                fatal.append(f"{key} is missing or invalid")
            elif value != 0:
                fatal.append(f"{key}={value}")

        parser_buffered = integer_value(stream_values, "parser_buffered_bytes")
        if parser_buffered is None:
            fatal.append("parser_buffered_bytes is missing or invalid")

        if raw8_required:
            for key in (
                "empty_frames",
                "malformed_frames",
                "callback_rejections",
                "sequence_gaps",
                "sequence_regressions",
            ):
                value = integer_value(raw8_values, key)
                if value is None:
                    fatal.append(f"UVC {key} is missing or invalid")
                elif value != 0:
                    fatal.append(f"UVC {key}={value}")

        mapper_waiting = []
        for name in TIME_MAPPER_STATUS_NAMES:
            mapper = mapper_statuses.get(name)
            if mapper is None:
                mapper_waiting.append(f"{name} status")
                continue
            values = values_by_key(mapper)
            required = {
                key: integer_value(values, key)
                for key in (
                    "valid",
                    "ready",
                    "residual_within_limit",
                    "rejected_observations",
                    "latest_delivery_residual_ns",
                    "maximum_delivery_residual_ns",
                    "delivery_residual_limit_ns",
                )
            }
            missing = [key for key, value in required.items() if value is None]
            if missing:
                fatal.append(
                    f"{name} missing or invalid " + ",".join(missing)
                )
                continue
            if required["rejected_observations"] != 0:
                fatal.append(
                    f"{name} rejected_observations="
                    f"{required['rejected_observations']}"
                )
            limit = required["delivery_residual_limit_ns"]
            if limit < 0:
                fatal.append(f"{name} delivery_residual_limit_ns={limit}")
            # A transient delivery-residual warning is a waiting condition,
            # not a permanent run failure. The diagnostic readiness check
            # below requires a later OK/residual_within_limit snapshot before
            # PASS, while maximum_delivery_residual_ns remains in evidence.
            if (
                diagnostic_level(mapper) != 0
                or required["valid"] != 1
                or required["ready"] != 1
                or required["residual_within_limit"] != 1
            ):
                mapper_waiting.append(f"{name} ready/OK")

        camera_mask = integer_value(stream_values, "camera_mask")
        session_id = stream_values.get("session_id", "")
        # A resident service control reply is itself a valid X5US session with
        # camera_mask=0.  START is followed by a second, Producer-owned session
        # with the requested camera mask.  Treat the interim mask as waiting,
        # not as a permanent diagnostic failure; the readiness checks below
        # still require the exact mask before PASS.

        if fatal:
            for reason in fatal:
                self.reject("/orbvi/diagnostics", reason)
            self.summary.pop("diagnostics_waiting", None)
            self.seen.add("diagnostics")
            return

        speed = integer_value(usb_values, "speed_mbps")
        connected = integer_value(usb_values, "connected")
        superspeed = integer_value(usb_values, "superspeed")
        connections = integer_value(usb_values, "connections")
        usb_bytes = integer_value(usb_values, "bytes")
        transfers = integer_value(usb_values, "transfers")
        groups = integer_value(stream_values, "image_groups_published")
        imu = integer_value(stream_values, "imu_published")
        thresholds = diagnostic_thresholds(self.args)
        raw8_connected = integer_value(raw8_values, "connected")
        raw8_frames = integer_value(raw8_values, "frames_delivered")
        usb_ready = (
            usb_values.get("transport_mode") == "usb"
            and diagnostic_level(usb) == 0
            and connected == 1
            and superspeed == 1
            and speed is not None
            and speed >= self.args.minimum_usb_speed_mbps
            and connections is not None
            and connections >= 1
            and usb_errors == 0
            and (
                not raw8_required
                or (
                    raw8 is not None
                    and diagnostic_level(raw8) == 0
                    and raw8_connected == 1
                )
            )
        )
        ready_file = getattr(self.args, "usb_ready_file", "")
        if usb_ready and ready_file and not self.usb_ready_written:
            target = pathlib.Path(ready_file)
            temporary = target.with_name(f".{target.name}.{os.getpid()}.tmp")
            payload = {
                "ready": True,
                "evidence": "live_usb_bridge_claimed_superspeed_bulk_in",
                "usb": status_summary(usb),
            }
            with temporary.open("x", encoding="utf-8") as output:
                json.dump(payload, output, indent=2, sort_keys=True)
                output.write("\n")
            os.replace(temporary, target)
            self.usb_ready_written = True
        waiting = []
        if usb_values.get("transport_mode") != "usb":
            waiting.append("transport_mode=usb")
        if stream_values.get("transport_mode") != "usb":
            waiting.append("X5US transport_mode=usb")
        if diagnostic_level(usb) != 0:
            waiting.append("USB diagnostic OK")
        if connected != 1:
            waiting.append("connected=1")
        if superspeed != 1:
            waiting.append("superspeed=1")
        if speed is None or speed < self.args.minimum_usb_speed_mbps:
            waiting.append(f"speed>={self.args.minimum_usb_speed_mbps}Mbps")
        if connections is None or connections < 1:
            waiting.append("connections>=1")
        if usb_bytes is None or usb_bytes < thresholds["usb_bytes"]:
            waiting.append(f"USB bytes>={thresholds['usb_bytes']}")
        if transfers is None or transfers <= 0:
            waiting.append("USB transfers>0")
        if diagnostic_level(stream) != 0:
            waiting.append("X5US diagnostic OK")
        if not session_id or session_id == "0" * 32:
            waiting.append("nonzero session_id")
        if camera_mask != self.args.expected_camera_mask:
            waiting.append(f"camera_mask=0x{self.args.expected_camera_mask:x}")
        if raw8_required:
            if stream_values.get("camera_transport") != "uvc-raw8":
                waiting.append("camera_transport=uvc-raw8")
            if raw8 is None or diagnostic_level(raw8) != 0:
                waiting.append("RAW8 UVC diagnostic OK")
            if raw8_connected != 1:
                waiting.append("RAW8 UVC connected=1")
            if raw8_frames is None or raw8_frames < thresholds["image_groups_published"]:
                waiting.append(
                    "RAW8 UVC frames_delivered>="
                    f"{thresholds['image_groups_published']}"
                )
        if groups is None or groups < thresholds["image_groups_published"]:
            waiting.append(
                "image_groups_published>="
                f"{thresholds['image_groups_published']}"
            )
        if imu is None or imu < thresholds["imu_published"]:
            waiting.append(f"imu_published>={thresholds['imu_published']}")
        # An arbitrary diagnostic tick will usually bisect a multi-megabyte
        # COBS image record. A nonzero parser buffer is normal while streaming;
        # malformed/discard/checksum/sequence counters above are the integrity
        # checks that distinguish corruption from an in-flight partial record.
        waiting.extend(mapper_waiting)
        if waiting:
            self.summary["diagnostics_waiting"] = ", ".join(waiting)
            return
        self.summary.pop("diagnostics_waiting", None)
        self.seen.add("diagnostics")

    def on_diagnostics(self, message: DiagnosticArray) -> None:
        if "diagnostics" in self.seen:
            return
        statuses = {status.name: status for status in message.status}
        if self.args.live_usb:
            self.inspect_live_diagnostics(statuses)
            return
        if self.args.require_replay_diagnostic:
            self.inspect_replay_diagnostics(statuses)
            return
        self.summary["diagnostics"] = {
            "statuses": len(message.status),
            "names": sorted(statuses),
        }
        self.seen.add("diagnostics")

    def complete(self) -> bool:
        required = {"imu", "diagnostics"}
        for camera in range(4):
            required.add(f"cam{camera}_image")
        return required.issubset(self.seen)


def evidence_label(args: argparse.Namespace) -> str:
    if args.live_usb:
        return "cross_process_ros_topics_live_usb"
    if args.require_replay_diagnostic:
        return "cross_process_ros_topics_replay_not_live_usb"
    return "cross_process_ros_topics_transport_not_verified"


def main() -> int:
    args = parse_args()
    if (
        args.timeout <= 0
        or args.width <= 0
        or args.height <= 0
        or args.bytes_per_pixel <= 0
        or args.minimum_usb_speed_mbps <= 0
        or args.expected_camera_mask < 0
        or args.expected_camera_mask > 0x0F
        or (args.camera_transport == "x5us" and args.expected_camera_mask == 0)
        or args.minimum_images_per_camera <= 0
        or args.minimum_imu_samples <= 0
        or args.minimum_active_span_seconds < 0.0
        or (
            args.minimum_diagnostic_image_groups is not None
            and args.minimum_diagnostic_image_groups <= 0
        )
        or (
            args.minimum_diagnostic_imu_published is not None
            and args.minimum_diagnostic_imu_published <= 0
        )
        or args.minimum_usb_bytes <= 0
        or args.imu_qos_depth <= 0
        or args.imu_qos_depth > MAX_IMU_QOS_DEPTH
        or (args.usb_ready_file and not args.live_usb)
    ):
        raise SystemExit(
            "timeouts, dimensions, thresholds and camera mask must be positive; "
            f"IMU QoS depth must be in 1..{MAX_IMU_QOS_DEPTH}"
        )
    rclpy.init()
    node = TopicProbe(args)
    deadline = time.monotonic() + args.timeout
    try:
        while time.monotonic() < deadline and not node.complete():
            rclpy.spin_once(node, timeout_sec=0.1)
            node.release_completed_image_subscriptions()
        required = {"imu", "diagnostics"} | {
            f"cam{camera}_{kind}"
            for camera in range(4)
            for kind in ("image", "info")
        }
        result = {
            "result": "PASS" if node.complete() and not node.errors else "FAIL",
            "seen": sorted(node.seen),
            "missing": sorted(required - node.seen),
            "errors": node.errors,
            "summary": node.summary,
            "evidence": evidence_label(args),
        }
        print(json.dumps(result, indent=2, sort_keys=True))
        return 0 if result["result"] == "PASS" else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
