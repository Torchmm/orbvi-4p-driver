#!/usr/bin/env python3
"""Strict, ROS-free postflight audit for a live ROS USB soak probe JSON."""

import argparse
import json
import pathlib
import sys
from typing import Any, Dict, List, Optional


ZERO_STREAM_FIELDS = (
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
    "image_queue_groups",
    "image_queue_bytes",
    "imu_queue_dropped",
    "imu_stale_dropped",
    "imu_mapping_dropped",
    "imu_decode_dropped",
    "imu_queue_samples",
    "unsupported_messages",
)

TIME_MAPPER_STATUS_NAMES = tuple(
    [f"orbvi_4p_driver/time/camera{camera}" for camera in range(4)]
    + ["orbvi_4p_driver/time/imu"]
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("probe_log", type=pathlib.Path)
    parser.add_argument("--minimum-span-seconds", type=float, required=True)
    parser.add_argument("--minimum-image-groups", type=int, required=True)
    parser.add_argument("--minimum-imu", type=int, required=True)
    parser.add_argument("--minimum-usb-bytes", type=int, required=True)
    parser.add_argument("--minimum-image-samples", type=int, required=True)
    parser.add_argument("--minimum-imu-samples", type=int, required=True)
    parser.add_argument("--usb-monitor-log", type=pathlib.Path, required=True)
    parser.add_argument("--resource-log", type=pathlib.Path, required=True)
    parser.add_argument("--minimum-monitor-samples", type=int, required=True)
    parser.add_argument(
        "--camera-transport",
        choices=("x5us", "uvc-raw8"),
        default="x5us",
    )
    return parser.parse_args()


def mapping(value: Any) -> Dict[str, Any]:
    return value if isinstance(value, dict) else {}


def integer(
    values: Dict[str, Any], key: str, errors: List[str]
) -> Optional[int]:
    value = values.get(key)
    try:
        return int(value, 0) if isinstance(value, str) else int(value)
    except (TypeError, ValueError):
        errors.append(f"missing or invalid integer: {key}")
        return None


def require_equal(
    values: Dict[str, Any], left: str, right: str, minimum: int, errors: List[str]
) -> None:
    left_value = integer(values, left, errors)
    right_value = integer(values, right, errors)
    if left_value is None or right_value is None:
        return
    if left_value != right_value:
        errors.append(f"{left}={left_value} != {right}={right_value}")
    if right_value < minimum:
        errors.append(f"{right}={right_value} < {minimum}")


def require_span(
    summary: Dict[str, Any], key: str, minimum_ns: int, errors: List[str]
) -> Optional[int]:
    topic = mapping(summary.get(key))
    first = integer(topic, "first_stamp_ns", errors)
    last = integer(topic, "last_stamp_ns", errors)
    if first is None or last is None:
        return None
    span = last - first
    if span < minimum_ns:
        errors.append(
            f"{key} timestamp span {span / 1e9:.6f}s < {minimum_ns / 1e9:.6f}s"
        )
    return span


def audit_time_mappers(
    diagnostics: Dict[str, Any], errors: List[str]
) -> Dict[str, Any]:
    mapper_summaries = mapping(diagnostics.get("time_mappers"))
    observed: Dict[str, Any] = {}
    for name in TIME_MAPPER_STATUS_NAMES:
        summary = mapping(mapper_summaries.get(name))
        values = mapping(summary.get("values"))
        level = integer(summary, "level", errors)
        if level is not None and level != 0:
            errors.append(f"{name} diagnostic level={level}, expected OK(0)")
        valid = integer(values, "valid", errors)
        ready = integer(values, "ready", errors)
        within = integer(values, "residual_within_limit", errors)
        rejected = integer(values, "rejected_observations", errors)
        latest = integer(values, "latest_delivery_residual_ns", errors)
        maximum = integer(values, "maximum_delivery_residual_ns", errors)
        limit = integer(values, "delivery_residual_limit_ns", errors)
        for key, value in (
            ("valid", valid),
            ("ready", ready),
            ("residual_within_limit", within),
        ):
            if value is not None and value != 1:
                errors.append(f"{name} {key}={value}, expected 1")
        if rejected is not None and rejected != 0:
            errors.append(
                f"{name} rejected_observations={rejected}, expected 0"
            )
        if limit is not None:
            if limit < 0:
                errors.append(f"{name} delivery_residual_limit_ns={limit}")
            else:
                if latest is not None and abs(latest) > limit:
                    errors.append(
                        f"{name} latest_delivery_residual_ns={latest} exceeds "
                        f"delivery_residual_limit_ns={limit}"
                    )
        observed[name] = {
            "level": level,
            "valid": valid,
            "ready": ready,
            "residual_within_limit": within,
            "rejected_observations": rejected,
            "latest_delivery_residual_ns": latest,
            "maximum_delivery_residual_ns": maximum,
            "delivery_residual_limit_ns": limit,
        }
    return observed


def read_text(path: pathlib.Path, label: str, errors: List[str]) -> str:
    try:
        return path.read_text(encoding="utf-8")
    except OSError as error:
        errors.append(f"cannot read {label}: {error}")
        return ""


def audit_usb_monitor(
    path: pathlib.Path, minimum_samples: int, errors: List[str]
) -> Dict[str, Any]:
    text = read_text(path, "USB monitor log", errors)
    samples: List[List[Dict[str, str]]] = []
    current: Optional[List[Dict[str, str]]] = None
    for line in text.splitlines():
        if line.startswith("=== utc="):
            if current is not None:
                samples.append(current)
            current = []
        elif current is not None and line.startswith("device="):
            fields: Dict[str, str] = {}
            for token in line.split():
                key, separator, value = token.partition("=")
                if separator:
                    fields[key] = value
            current.append(fields)
    if current is not None:
        samples.append(current)

    if len(samples) < minimum_samples:
        errors.append(
            f"USB monitor samples={len(samples)} < {minimum_samples}"
        )
    identities = set()
    for index, devices in enumerate(samples):
        if len(devices) != 1:
            errors.append(
                f"USB monitor sample {index} has {len(devices)} matching devices, expected 1"
            )
            continue
        device = devices[0]
        if device.get("speed") != "5000":
            errors.append(
                f"USB monitor sample {index} speed={device.get('speed')!r}, expected '5000'"
            )
        identities.add(
            tuple(
                device.get(key, "")
                for key in ("device", "busnum", "devnum", "devpath")
            )
        )
    if len(identities) > 1:
        errors.append("USB sysfs identity changed during the soak")
    return {"samples": len(samples), "identities": [list(value) for value in identities]}


def audit_resource_monitor(
    path: pathlib.Path, minimum_samples: int, errors: List[str]
) -> Dict[str, int]:
    text = read_text(path, "resource monitor log", errors)
    samples = sum(line.startswith("=== utc=") for line in text.splitlines())
    if samples < minimum_samples:
        errors.append(f"resource monitor samples={samples} < {minimum_samples}")
    return {"samples": samples}


def audit(payload: Dict[str, Any], args: argparse.Namespace) -> Dict[str, Any]:
    errors: List[str] = []
    if payload.get("result") != "PASS":
        errors.append(f"probe result is {payload.get('result')!r}, not PASS")
    if payload.get("evidence") != "cross_process_ros_topics_live_usb":
        errors.append("probe evidence is not live USB")

    summary = mapping(payload.get("summary"))
    diagnostics = mapping(summary.get("diagnostics"))
    usb = mapping(mapping(diagnostics.get("usb")).get("values"))
    stream = mapping(mapping(diagnostics.get("x5us")).get("values"))
    raw8_summary = mapping(diagnostics.get("uvc_raw8"))
    raw8 = mapping(raw8_summary.get("values"))
    time_mappers = audit_time_mappers(diagnostics, errors)

    expected_usb_strings = {
        "transport_mode": "usb",
        "direction": "bulk_in_data_x5uc_control_out",
    }
    for key, expected in expected_usb_strings.items():
        if usb.get(key) != expected:
            errors.append(f"USB {key}={usb.get(key)!r}, expected {expected!r}")

    for key, expected in (
        ("connected", 1),
        ("superspeed", 1),
        ("connections", 1),
        ("disconnects", 0),
        ("errors", 0),
    ):
        value = integer(usb, key, errors)
        if value is not None and value != expected:
            errors.append(f"USB {key}={value}, expected {expected}")
    speed = integer(usb, "speed_mbps", errors)
    if speed is not None and speed < 5000:
        errors.append(f"USB speed_mbps={speed} < 5000")
    usb_bytes = integer(usb, "bytes", errors)
    if usb_bytes is not None and usb_bytes < args.minimum_usb_bytes:
        errors.append(f"USB bytes={usb_bytes} < {args.minimum_usb_bytes}")
    transfers = integer(usb, "transfers", errors)
    if transfers is not None and transfers <= 0:
        errors.append("USB transfers is not positive")

    if stream.get("transport_mode") != "usb":
        errors.append("X5US transport_mode is not usb")
    session_id = str(stream.get("session_id", ""))
    if not session_id or session_id == "0" * 32:
        errors.append("X5US session_id is missing or zero")
    camera_mask = integer(stream, "camera_mask", errors)
    expected_camera_mask = 0 if args.camera_transport == "uvc-raw8" else 0x0F
    if camera_mask is not None and camera_mask != expected_camera_mask:
        errors.append(
            f"camera_mask=0x{camera_mask:x}, expected 0x{expected_camera_mask:x}"
        )
    session_generation = integer(stream, "session_generation_local", errors)
    if session_generation is not None and session_generation < 3:
        errors.append(
            "session_generation_local="
            f"{session_generation}, expected at least 3 "
            "(control SESSION, USB boundary and Producer SESSION)"
        )

    image_received = integer(stream, "image_groups_received", errors)
    image_published = integer(stream, "image_groups_published", errors)
    image_prepared = integer(stream, "image_prepare_batches", errors)
    image_processing = integer(stream, "image_groups_processing", errors)
    if image_published is not None and image_published < args.minimum_image_groups:
        errors.append(
            f"image_groups_published={image_published} < {args.minimum_image_groups}"
        )
    if image_received is not None and image_published is not None:
        if image_received < image_published or image_received - image_published > 1:
            errors.append(
                f"live image pipeline imbalance: received={image_received}, "
                f"published={image_published}"
            )
    if image_prepared is not None and image_published is not None:
        if image_prepared < image_published or image_prepared - image_published > 1:
            errors.append(
                f"live image preparation imbalance: prepared={image_prepared}, "
                f"published={image_published}"
            )
    if image_processing is not None and image_processing not in (0, 1):
        errors.append(f"image_groups_processing={image_processing}, expected 0 or 1")
    require_equal(
        stream,
        "imu_received",
        "imu_published",
        args.minimum_imu,
        errors,
    )
    for key in ZERO_STREAM_FIELDS:
        value = integer(stream, key, errors)
        if value is not None and value != 0:
            errors.append(f"{key}={value}, expected 0")

    raw8_observed: Dict[str, Any] = {}
    if args.camera_transport == "uvc-raw8":
        if stream.get("camera_transport") != "uvc-raw8":
            errors.append("X5US diagnostic camera_transport is not uvc-raw8")
        raw8_level = integer(raw8_summary, "level", errors)
        if raw8_level is not None and raw8_level != 0:
            errors.append(f"RAW8 UVC diagnostic level={raw8_level}, expected OK(0)")
        for key, expected in (("connected", 1),):
            value = integer(raw8, key, errors)
            raw8_observed[key] = value
            if value is not None and value != expected:
                errors.append(f"RAW8 UVC {key}={value}, expected {expected}")
        for key in (
            "empty_frames",
            "malformed_frames",
            "callback_rejections",
            "sequence_gaps",
            "sequence_regressions",
        ):
            value = integer(raw8, key, errors)
            raw8_observed[key] = value
            if value is not None and value != 0:
                errors.append(f"RAW8 UVC {key}={value}, expected 0")
        frames = integer(raw8, "frames_delivered", errors)
        raw8_bytes = integer(raw8, "bytes", errors)
        raw8_observed["frames_delivered"] = frames
        raw8_observed["bytes"] = raw8_bytes
        if frames is not None and frames < args.minimum_image_groups:
            errors.append(
                f"RAW8 UVC frames_delivered={frames} < {args.minimum_image_groups}"
            )
        minimum_raw8_bytes = args.minimum_image_groups * 5_575_680
        if raw8_bytes is not None and raw8_bytes < minimum_raw8_bytes:
            errors.append(
                f"RAW8 UVC bytes={raw8_bytes} < {minimum_raw8_bytes}"
            )

    minimum_span_ns = int(args.minimum_span_seconds * 1_000_000_000)
    spans: Dict[str, Optional[int]] = {}
    for camera in range(4):
        key = f"cam{camera}_image"
        image = mapping(summary.get(key))
        expected_metadata = {
            "width": 1280,
            "height": 1088,
            "encoding": (
                "bayer_grbg8"
                if args.camera_transport == "uvc-raw8"
                else "bayer_grbg16"
            ),
            "step": 1280 if args.camera_transport == "uvc-raw8" else 2560,
            "data_bytes": (
                1392640 if args.camera_transport == "uvc-raw8" else 2785280
            ),
        }
        for field, expected in expected_metadata.items():
            if image.get(field) != expected:
                errors.append(
                    f"{key} {field}={image.get(field)!r}, expected {expected!r}"
                )
        samples = integer(image, "samples", errors)
        if samples is not None and samples < args.minimum_image_samples:
            errors.append(
                f"{key} samples={samples} < {args.minimum_image_samples}"
            )
        # Image subscriptions are deliberately released after their explicit
        # callback proof; sustained publication comes from bridge counters.
        spans[key] = require_span(summary, key, 1, errors)
    imu_summary = mapping(summary.get("imu"))
    imu_samples = integer(imu_summary, "samples", errors)
    if imu_samples is not None and imu_samples < args.minimum_imu_samples:
        errors.append(f"imu samples={imu_samples} < {args.minimum_imu_samples}")
    spans["imu"] = require_span(summary, "imu", minimum_span_ns, errors)

    usb_monitor = audit_usb_monitor(
        args.usb_monitor_log, args.minimum_monitor_samples, errors
    )
    resource_monitor = audit_resource_monitor(
        args.resource_log, args.minimum_monitor_samples, errors
    )

    observed = {
        "usb_bytes": usb_bytes,
        "speed_mbps": speed,
        "image_groups": integer(stream, "image_groups_published", errors),
        "image_prepare_batches": integer(stream, "image_prepare_batches", errors),
        "image_groups_processing": integer(
            stream, "image_groups_processing", errors
        ),
        "imu": integer(stream, "imu_published", errors),
        "session_generation_local": session_generation,
        "timestamp_spans_ns": spans,
        "usb_monitor": usb_monitor,
        "resource_monitor": resource_monitor,
        "time_mappers": time_mappers,
        "camera_transport": args.camera_transport,
        "uvc_raw8": raw8_observed,
    }
    return {
        "result": "PASS" if not errors else "FAIL",
        "errors": errors,
        "minimum_span_seconds": args.minimum_span_seconds,
        "observed": observed,
    }


def main() -> int:
    args = parse_args()
    if (
        args.minimum_span_seconds < 0
        or args.minimum_image_groups <= 0
        or args.minimum_imu <= 0
        or args.minimum_usb_bytes <= 0
        or args.minimum_image_samples <= 0
        or args.minimum_imu_samples <= 0
        or args.minimum_monitor_samples <= 0
    ):
        raise SystemExit("postflight thresholds must be positive")
    try:
        with args.probe_log.open("r", encoding="utf-8") as source:
            payload = json.load(source)
    except (OSError, json.JSONDecodeError) as error:
        result = {"result": "FAIL", "errors": [f"cannot read probe JSON: {error}"]}
        print(json.dumps(result, indent=2, sort_keys=True))
        return 1
    result = audit(mapping(payload), args)
    print(json.dumps(result, indent=2, sort_keys=True))
    return 0 if result["result"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
