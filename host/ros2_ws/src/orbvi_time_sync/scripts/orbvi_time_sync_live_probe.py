#!/usr/bin/env python3
"""Receive-only ROS 2 time-synchronization quality probe.

This tool proves only what is visible on ROS topics. A PASS does not prove
GNSS traceability, electrical PPS integrity, camera exposure semantics, or
sensor identity; those remain separate hardware evidence.
"""

import argparse
import json
import math
import os
import pathlib
import statistics
import sys
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import rclpy
from orbvi_time_sync_msgs.msg import ClockModel
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import Image, Imu


KIND_TYPES = {
    "image": Image,
    "imu": Imu,
}
LOCKED = 2
HOLDOVER = 3
GNSS_UTC = 8


@dataclass(frozen=True)
class ModelSpec:
    source_id: str
    source_domain: int

    @property
    def key(self) -> str:
        return f"{self.source_id}:{self.source_domain}"


@dataclass(frozen=True)
class StreamSpec:
    alias: str
    kind: str
    topic: str
    minimum_count: int
    minimum_hz: float


@dataclass(frozen=True)
class PairSpec:
    left: str
    right: str
    minimum_pairs: int
    maximum_p99_absolute_ns: int
    maximum_absolute_ns: int


@dataclass
class StreamRecord:
    count: int = 0
    zero_stamps: int = 0
    repeated_stamps: int = 0
    regressing_stamps: int = 0
    stored_stamps: List[int] = field(default_factory=list)
    dropped_from_analysis: int = 0
    first_stamp_ns: Optional[int] = None
    last_stamp_ns: Optional[int] = None
    first_receive_ns: Optional[int] = None
    last_receive_ns: Optional[int] = None

    def observe(self, stamp_ns: int, receive_ns: int, maximum_stamps: int) -> None:
        self.count += 1
        if stamp_ns == 0:
            self.zero_stamps += 1
        if self.last_stamp_ns is not None:
            if stamp_ns == self.last_stamp_ns:
                self.repeated_stamps += 1
            elif stamp_ns < self.last_stamp_ns:
                self.regressing_stamps += 1
        if self.first_stamp_ns is None:
            self.first_stamp_ns = stamp_ns
            self.first_receive_ns = receive_ns
        self.last_stamp_ns = stamp_ns
        self.last_receive_ns = receive_ns
        if len(self.stored_stamps) < maximum_stamps:
            self.stored_stamps.append(stamp_ns)
        else:
            self.dropped_from_analysis += 1

    def summary(self) -> dict:
        result = {
            "count": self.count,
            "zero_stamps": self.zero_stamps,
            "repeated_stamps": self.repeated_stamps,
            "regressing_stamps": self.regressing_stamps,
            "stored_stamps": len(self.stored_stamps),
            "dropped_from_analysis": self.dropped_from_analysis,
            "first_stamp_ns": self.first_stamp_ns,
            "last_stamp_ns": self.last_stamp_ns,
        }
        if (
            self.count > 1
            and self.first_stamp_ns is not None
            and self.last_stamp_ns is not None
            and self.last_stamp_ns > self.first_stamp_ns
        ):
            result["header_rate_hz"] = (
                (self.count - 1) * 1_000_000_000.0
                / (self.last_stamp_ns - self.first_stamp_ns)
            )
        if (
            self.count > 1
            and self.first_receive_ns is not None
            and self.last_receive_ns is not None
            and self.last_receive_ns > self.first_receive_ns
        ):
            result["receive_rate_hz"] = (
                (self.count - 1) * 1_000_000_000.0
                / (self.last_receive_ns - self.first_receive_ns)
            )
        return result


@dataclass
class ModelRecord:
    messages: int = 0
    session_changes: int = 0
    version_regressions: int = 0
    last_session_id: Optional[int] = None
    last_version: Optional[int] = None
    latest: Optional[ClockModel] = None

    def observe(self, message: ClockModel) -> None:
        if self.last_session_id is not None and message.session_id != self.last_session_id:
            self.session_changes += 1
        if self.last_version is not None and message.version < self.last_version:
            self.version_regressions += 1
        self.messages += 1
        self.last_session_id = int(message.session_id)
        self.last_version = int(message.version)
        self.latest = message


def parse_model_spec(text: str) -> ModelSpec:
    parts = text.split(",")
    if len(parts) != 2 or not parts[0]:
        raise argparse.ArgumentTypeError(
            "model must be SOURCE_ID,SOURCE_DOMAIN"
        )
    try:
        domain = int(parts[1], 0)
    except ValueError as error:
        raise argparse.ArgumentTypeError("model domain must be an integer") from error
    if domain <= 0 or domain > 255:
        raise argparse.ArgumentTypeError("model domain must be in 1..255")
    return ModelSpec(parts[0], domain)


def parse_stream_spec(text: str) -> StreamSpec:
    parts = text.split(",")
    if len(parts) != 5:
        raise argparse.ArgumentTypeError(
            "stream must be ALIAS,KIND,TOPIC,MINIMUM_COUNT,MINIMUM_HZ"
        )
    alias, kind, topic = parts[:3]
    if not alias or kind not in KIND_TYPES or not topic.startswith("/"):
        raise argparse.ArgumentTypeError("invalid stream alias, kind, or topic")
    try:
        minimum_count = int(parts[3], 0)
        minimum_hz = float(parts[4])
    except ValueError as error:
        raise argparse.ArgumentTypeError(
            "stream count/rate must be numeric"
        ) from error
    if minimum_count < 0 or not math.isfinite(minimum_hz) or minimum_hz < 0:
        raise argparse.ArgumentTypeError("stream count/rate must be nonnegative")
    return StreamSpec(alias, kind, topic, minimum_count, minimum_hz)


def parse_pair_spec(text: str) -> PairSpec:
    parts = text.split(",")
    if len(parts) != 5 or not parts[0] or not parts[1]:
        raise argparse.ArgumentTypeError(
            "pair must be LEFT,RIGHT,MINIMUM_PAIRS,MAXIMUM_P99_NS,MAXIMUM_NS"
        )
    try:
        minimum_pairs = int(parts[2], 0)
        maximum_p99 = int(parts[3], 0)
        maximum = int(parts[4], 0)
    except ValueError as error:
        raise argparse.ArgumentTypeError("pair gates must be integers") from error
    if minimum_pairs <= 0 or maximum_p99 <= 0 or maximum <= 0:
        raise argparse.ArgumentTypeError("pair gates must be positive")
    if maximum < maximum_p99:
        raise argparse.ArgumentTypeError("MAXIMUM_NS must be >= MAXIMUM_P99_NS")
    return PairSpec(parts[0], parts[1], minimum_pairs, maximum_p99, maximum)


def percentile_absolute(values: List[int], fraction: float) -> int:
    if not values:
        return 0
    ordered = sorted(abs(value) for value in values)
    index = max(0, math.ceil(fraction * len(ordered)) - 1)
    return ordered[index]


def nearest_delta_statistics(left: List[int], right: List[int]) -> dict:
    if not left or not right:
        return {
            "pairs": 0,
            "meaning": "left stamp minus nearest right stamp",
        }
    right_ordered = sorted(right)
    deltas: List[int] = []
    index = 0
    for stamp in sorted(left):
        while (
            index + 1 < len(right_ordered)
            and abs(right_ordered[index + 1] - stamp)
            <= abs(right_ordered[index] - stamp)
        ):
            index += 1
        deltas.append(stamp - right_ordered[index])
    return {
        "pairs": len(deltas),
        "meaning": "left stamp minus nearest right stamp",
        "mean_ns": statistics.fmean(deltas),
        "standard_deviation_ns": (
            statistics.pstdev(deltas) if len(deltas) > 1 else 0.0
        ),
        "p95_absolute_ns": percentile_absolute(deltas, 0.95),
        "p99_absolute_ns": percentile_absolute(deltas, 0.99),
        "maximum_absolute_ns": max(abs(value) for value in deltas),
    }


def default_report_streams() -> List[StreamSpec]:
    streams = [
        StreamSpec(f"cam{camera}", "image", f"/orbvi/time_sync/cam{camera}/image_raw", 0, 0.0)
        for camera in range(4)
    ]
    streams.extend(
        [
            StreamSpec("orbvi_imu", "imu", "/orbvi/time_sync/imu0", 0, 0.0),
        ]
    )
    return streams


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration-sec", type=float, default=10.0)
    parser.add_argument("--model", action="append", type=parse_model_spec, default=[])
    parser.add_argument("--stream", action="append", type=parse_stream_spec, default=[])
    parser.add_argument("--pair", action="append", type=parse_pair_spec, default=[])
    parser.add_argument("--minimum-residual-samples", type=int, default=8)
    parser.add_argument("--maximum-model-age-sec", type=float, default=0.0)
    parser.add_argument("--maximum-model-p95-ns", type=int, default=0)
    parser.add_argument("--maximum-model-p99-ns", type=int, default=0)
    parser.add_argument("--maximum-model-absolute-ns", type=int, default=0)
    parser.add_argument("--maximum-stamps-per-stream", type=int, default=200000)
    parser.add_argument("--allow-holdover", action="store_true")
    parser.add_argument("--allow-relative", action="store_true")
    parser.add_argument("--report-only", action="store_true")
    parser.add_argument("--output", default="")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args(argv)
    if args.self_test:
        return args
    if not math.isfinite(args.duration_sec) or args.duration_sec <= 0:
        parser.error("--duration-sec must be positive")
    if args.minimum_residual_samples <= 0:
        parser.error("--minimum-residual-samples must be positive")
    if args.maximum_stamps_per_stream <= 0:
        parser.error("--maximum-stamps-per-stream must be positive")
    aliases = [stream.alias for stream in args.stream]
    if len(aliases) != len(set(aliases)):
        parser.error("stream aliases must be unique")
    model_keys = [model.key for model in args.model]
    if len(model_keys) != len(set(model_keys)):
        parser.error("model specifications must be unique")
    if args.report_only:
        if not args.stream:
            args.stream = default_report_streams()
    else:
        thresholds = (
            args.maximum_model_p95_ns,
            args.maximum_model_p99_ns,
            args.maximum_model_absolute_ns,
        )
        if not args.model or not args.stream or not args.pair:
            parser.error(
                "acceptance mode requires --model, --stream and --pair; use "
                "--report-only for discovery"
            )
        if any(value <= 0 for value in thresholds):
            parser.error("acceptance mode requires all three model residual gates")
        if (
            not math.isfinite(args.maximum_model_age_sec)
            or args.maximum_model_age_sec <= 0
        ):
            parser.error("acceptance mode requires --maximum-model-age-sec")
        if not (
            args.maximum_model_p95_ns <= args.maximum_model_p99_ns
            <= args.maximum_model_absolute_ns
        ):
            parser.error("model residual gates must satisfy P95 <= P99 <= MAX")
        if any(stream.minimum_count <= 1 or stream.minimum_hz <= 0 for stream in args.stream):
            parser.error("acceptance streams require MINIMUM_COUNT>1 and MINIMUM_HZ>0")
        known = set(aliases)
        if any(pair.left not in known or pair.right not in known for pair in args.pair):
            parser.error("pair aliases must name configured streams")
    return args


def model_to_dict(message: ClockModel) -> dict:
    return {
        "source_id": message.source_id,
        "source_domain": int(message.source_domain),
        "target_domain": int(message.target_domain),
        "state": int(message.state),
        "version": int(message.version),
        "session_id": int(message.session_id),
        "scale": float(message.scale),
        "offset_ns": float(message.offset_ns),
        "drift_ppm": float(message.drift_ppm),
        "accepted_observations": int(message.accepted_observations),
        "rejected_observations": int(message.rejected_observations),
        "reset_count": int(message.reset_count),
        "absolute_time_valid": bool(message.absolute_time_valid),
        "last_observation_monotonic_ns": int(message.last_observation_monotonic_ns),
        "residual_samples": int(message.residual_samples),
        "residual_mean_ns": float(message.residual_mean_ns),
        "residual_standard_deviation_ns": float(
            message.residual_standard_deviation_ns
        ),
        "residual_p95_absolute_ns": int(message.residual_p95_absolute_ns),
        "residual_p99_absolute_ns": int(message.residual_p99_absolute_ns),
        "residual_maximum_absolute_ns": int(message.residual_maximum_absolute_ns),
        "status": message.status,
    }


class LiveProbe(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__(f"orbvi_time_sync_live_probe_{os.getpid()}")
        self.args = args
        self.streams: Dict[str, StreamRecord] = {
            stream.alias: StreamRecord() for stream in args.stream
        }
        self.models: Dict[str, ModelRecord] = {}
        self.subscription_handles = []
        model_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.subscription_handles.append(
            self.create_subscription(
                ClockModel, "/orbvi/clock_sync/model", self.on_model, model_qos
            )
        )
        for stream in args.stream:
            # Never retain thousands of multi-megabyte image
            # samples. IMU uses a deeper receive queue; large streams use one.
            depth = 4096 if stream.kind == "imu" else 1
            sensor_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=depth,
                reliability=(ReliabilityPolicy.RELIABLE if stream.kind == "imu"
                             else ReliabilityPolicy.BEST_EFFORT),
                durability=DurabilityPolicy.VOLATILE,
            )
            self.subscription_handles.append(
                self.create_subscription(
                    KIND_TYPES[stream.kind],
                    stream.topic,
                    lambda message, alias=stream.alias: self.on_stream(alias, message),
                    sensor_qos,
                )
            )

    @staticmethod
    def stamp_ns(message) -> int:
        return int(message.header.stamp.sec) * 1_000_000_000 + int(
            message.header.stamp.nanosec
        )

    def on_stream(self, alias: str, message) -> None:
        self.streams[alias].observe(
            self.stamp_ns(message),
            time.monotonic_ns(),
            self.args.maximum_stamps_per_stream,
        )

    def on_model(self, message: ClockModel) -> None:
        key = f"{message.source_id}:{int(message.source_domain)}"
        self.models.setdefault(key, ModelRecord()).observe(message)


def validate_model(
    spec: ModelSpec, record: Optional[ModelRecord], args: argparse.Namespace
) -> Tuple[dict, List[str]]:
    errors: List[str] = []
    if record is None or record.latest is None:
        return {"messages": 0}, [f"model {spec.key} was not received"]
    model = model_to_dict(record.latest)
    result = {
        "messages": record.messages,
        "session_changes_during_probe": record.session_changes,
        "version_regressions": record.version_regressions,
        "latest": model,
    }
    permitted_states = {LOCKED, HOLDOVER} if args.allow_holdover else {LOCKED}
    if model["state"] not in permitted_states:
        errors.append(f"model {spec.key} state={model['state']} is not permitted")
    if not args.allow_relative:
        if not model["absolute_time_valid"]:
            errors.append(f"model {spec.key} is not trusted absolute time")
        if model["target_domain"] != GNSS_UTC:
            errors.append(f"model {spec.key} target domain is not GNSS_UTC")
    if model["session_id"] == 0:
        errors.append(f"model {spec.key} has zero session")
    age_ns = time.monotonic_ns() - model["last_observation_monotonic_ns"]
    result["age_ns_at_report"] = age_ns
    maximum_age_ns = int(args.maximum_model_age_sec * 1_000_000_000.0)
    if age_ns < 0 or age_ns > maximum_age_ns:
        errors.append(f"model {spec.key} is stale or from another monotonic domain")
    if record.session_changes:
        errors.append(f"model {spec.key} changed session during the probe")
    if record.version_regressions:
        errors.append(f"model {spec.key} version regressed")
    if model["rejected_observations"] != 0:
        errors.append(f"model {spec.key} rejected observations")
    if model["residual_samples"] < args.minimum_residual_samples:
        errors.append(f"model {spec.key} has too few residual samples")
    if model["residual_p95_absolute_ns"] > args.maximum_model_p95_ns:
        errors.append(f"model {spec.key} P95 residual exceeds its gate")
    if model["residual_p99_absolute_ns"] > args.maximum_model_p99_ns:
        errors.append(f"model {spec.key} P99 residual exceeds its gate")
    if model["residual_maximum_absolute_ns"] > args.maximum_model_absolute_ns:
        errors.append(f"model {spec.key} maximum residual exceeds its gate")
    finite_fields = (model["scale"], model["offset_ns"], model["drift_ppm"])
    if not all(math.isfinite(value) for value in finite_fields):
        errors.append(f"model {spec.key} has non-finite coefficients")
    return result, errors


def build_report(node: LiveProbe, args: argparse.Namespace) -> dict:
    errors: List[str] = []
    streams = {}
    specs = {stream.alias: stream for stream in args.stream}
    for alias, record in node.streams.items():
        summary = record.summary()
        spec = specs[alias]
        summary["kind"] = spec.kind
        summary["topic"] = spec.topic
        summary["minimum_count"] = spec.minimum_count
        summary["minimum_hz"] = spec.minimum_hz
        streams[alias] = summary
        if args.report_only:
            continue
        if record.count < spec.minimum_count:
            errors.append(f"stream {alias} count is below its explicit gate")
        if record.zero_stamps:
            errors.append(f"stream {alias} contains zero timestamps")
        if record.repeated_stamps or record.regressing_stamps:
            errors.append(f"stream {alias} timestamps are not strictly increasing")
        if record.dropped_from_analysis:
            errors.append(f"stream {alias} exceeded the configured stamp buffer")
        header_rate = summary.get("header_rate_hz", 0.0)
        if header_rate < spec.minimum_hz:
            errors.append(f"stream {alias} header rate is below its explicit gate")

    models = {}
    if args.report_only and not args.model:
        for key, record in node.models.items():
            models[key] = {
                "messages": record.messages,
                "session_changes_during_probe": record.session_changes,
                "version_regressions": record.version_regressions,
                "latest": model_to_dict(record.latest) if record.latest else None,
            }
    else:
        for spec in args.model:
            result, model_errors = validate_model(
                spec, node.models.get(spec.key), args
            )
            models[spec.key] = result
            errors.extend(model_errors)

    pairs = {}
    for pair in args.pair:
        key = f"{pair.left}:{pair.right}"
        stats = nearest_delta_statistics(
            node.streams[pair.left].stored_stamps,
            node.streams[pair.right].stored_stamps,
        )
        stats.update(
            {
                "minimum_pairs": pair.minimum_pairs,
                "maximum_p99_absolute_ns_gate": pair.maximum_p99_absolute_ns,
                "maximum_absolute_ns_gate": pair.maximum_absolute_ns,
                "semantic_warning": (
                    "nearest ROS header stamps do not by themselves prove "
                    "exposure, PPS edge, or physical sampling alignment"
                ),
            }
        )
        pairs[key] = stats
        if not args.report_only:
            if stats["pairs"] < pair.minimum_pairs:
                errors.append(f"pair {key} has too few samples")
            if stats.get("p99_absolute_ns", sys.maxsize) > pair.maximum_p99_absolute_ns:
                errors.append(f"pair {key} P99 exceeds its explicit gate")
            if stats.get("maximum_absolute_ns", sys.maxsize) > pair.maximum_absolute_ns:
                errors.append(f"pair {key} maximum exceeds its explicit gate")

    return {
        "evidence_class": "LIVE_ROS_TOPICS_ONLY",
        "hardware_traceability_proven": False,
        "hardware_evidence_warning": (
            "PASS does not prove GNSS traceability, PPS electrical integrity, "
            "camera exposure semantics, device identity, or common oscillator"
        ),
        "mode": "report_only" if args.report_only else "acceptance",
        "duration_requested_sec": args.duration_sec,
        "require_absolute": not args.allow_relative,
        "allow_holdover": args.allow_holdover,
        "models": models,
        "streams": streams,
        "nearest_stamp_pairs": pairs,
        "errors": errors,
        "result": "REPORT_ONLY" if args.report_only else ("PASS" if not errors else "FAIL"),
    }


def write_report(report: dict, output_path: str) -> None:
    text = json.dumps(report, indent=2, sort_keys=True) + "\n"
    if not output_path:
        sys.stdout.write(text)
        return
    target = pathlib.Path(output_path)
    temporary = target.with_name(f".{target.name}.{os.getpid()}.tmp")
    with temporary.open("x", encoding="utf-8") as output:
        output.write(text)
    os.replace(temporary, target)


def self_test() -> int:
    assert parse_model_spec("orbvi,4") == ModelSpec("orbvi", 4)
    stream = parse_stream_spec("cam0,image,/orbvi/time_sync/cam0/image_raw,10,25")
    assert stream.minimum_count == 10 and stream.minimum_hz == 25.0
    pair = parse_pair_spec("cam0,imu,3,20,30")
    assert pair.maximum_absolute_ns == 30
    stats = nearest_delta_statistics([100, 200, 300], [90, 210, 290])
    assert stats["pairs"] == 3
    assert stats["p99_absolute_ns"] == 10
    assert stats["maximum_absolute_ns"] == 10
    record = StreamRecord()
    record.observe(100, 1000, 2)
    record.observe(200, 2000, 2)
    record.observe(150, 3000, 2)
    assert record.regressing_stamps == 1
    assert record.dropped_from_analysis == 1

    acceptance = parse_args(
        [
            "--duration-sec",
            "1",
            "--model",
            "orbvi,4",
            "--stream",
            "cam0,image,/orbvi/time_sync/cam0/image_raw,3,1",
            "--stream",
            "imu,imu,/orbvi/time_sync/imu0,3,1",
            "--pair",
            "cam0,imu,3,20,30",
            "--maximum-model-p95-ns",
            "10",
            "--maximum-model-p99-ns",
            "20",
            "--maximum-model-absolute-ns",
            "30",
            "--maximum-model-age-sec",
            "1",
        ]
    )
    fake = type("FakeProbe", (), {})()
    fake.streams = {"cam0": StreamRecord(), "imu": StreamRecord()}
    for index, stamp in enumerate((100, 200, 300), start=1):
        fake.streams["cam0"].observe(stamp, index * 100, 100)
    for index, stamp in enumerate((90, 210, 290), start=1):
        fake.streams["imu"].observe(stamp, index * 100, 100)
    model = ClockModel()
    model.source_id = "orbvi"
    model.source_domain = 4
    model.target_domain = GNSS_UTC
    model.state = LOCKED
    model.version = 2
    model.session_id = 7
    model.scale = 1.0
    model.absolute_time_valid = True
    model.last_observation_monotonic_ns = time.monotonic_ns()
    model.accepted_observations = 8
    model.residual_samples = 8
    model.residual_p95_absolute_ns = 10
    model.residual_p99_absolute_ns = 20
    model.residual_maximum_absolute_ns = 30
    model_record = ModelRecord()
    model_record.observe(model)
    fake.models = {"orbvi:4": model_record}
    report = build_report(fake, acceptance)
    assert report["result"] == "PASS" and not report["errors"]
    model.last_observation_monotonic_ns = time.monotonic_ns() - 2_000_000_000
    stale = build_report(fake, acceptance)
    assert stale["result"] == "FAIL"
    assert any("stale or from another monotonic domain" in error for error in stale["errors"])
    model.last_observation_monotonic_ns = time.monotonic_ns()
    fake.streams["cam0"].repeated_stamps = 1
    assert build_report(fake, acceptance)["result"] == "FAIL"
    print("PASS: time-sync live probe parsers, monotonicity and pair statistics")
    return 0


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    if args.self_test:
        return self_test()
    rclpy.init(args=[])
    node = LiveProbe(args)
    try:
        deadline = time.monotonic() + args.duration_sec
        while rclpy.ok() and time.monotonic() < deadline:
            remaining = max(0.0, deadline - time.monotonic())
            rclpy.spin_once(node, timeout_sec=min(0.1, remaining))
        report = build_report(node, args)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    write_report(report, args.output)
    return 0 if args.report_only or report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
