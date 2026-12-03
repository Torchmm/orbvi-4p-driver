#!/usr/bin/env python3
"""Bridge read-only OBS CSV lines from stdin to typed ClockObservation data."""

from __future__ import annotations

import queue
import sys
import threading
import time
from dataclasses import dataclass


@dataclass(frozen=True)
class ParsedObservation:
    source_id: str
    source_domain: int
    target_domain: int
    session_id: int
    sequence: int
    source_time_ns: int
    target_time_ns: int
    receive_monotonic_ns: int
    uncertainty_ns: int
    target_is_absolute: bool
    reset: bool


def _unsigned(text: str, bits: int, field: str) -> int:
    value = int(text, 10)
    if value < 0 or value >= 1 << bits:
        raise ValueError(f"{field} is outside uint{bits}")
    return value


def _signed64(text: str, field: str) -> int:
    value = int(text, 10)
    if value < -(1 << 63) or value >= 1 << 63:
        raise ValueError(f"{field} is outside int64")
    return value


def _boolean(text: str, field: str) -> bool:
    if text == "0":
        return False
    if text == "1":
        return True
    raise ValueError(f"{field} must be 0 or 1")


def parse_observation_line(line: str) -> ParsedObservation | None:
    line = line.strip()
    if not line or not line.startswith("OBS,"):
        return None
    fields = line.split(",")
    if len(fields) != 12:
        raise ValueError("OBS line must contain exactly 12 CSV fields")
    source_id = fields[1]
    if not source_id or any(character.isspace() for character in source_id):
        raise ValueError("source_id is empty or contains whitespace")
    source_domain = _unsigned(fields[2], 8, "source_domain")
    target_domain = _unsigned(fields[3], 8, "target_domain")
    if source_domain == 0 or target_domain == 0:
        raise ValueError("clock domains must not be UNKNOWN")
    session_id = _unsigned(fields[4], 64, "session_id")
    sequence = _unsigned(fields[5], 64, "sequence")
    source_time_ns = _signed64(fields[6], "source_time_ns")
    target_time_ns = _signed64(fields[7], "target_time_ns")
    receive_monotonic_ns = _signed64(fields[8], "receive_monotonic_ns")
    uncertainty_ns = _signed64(fields[9], "uncertainty_ns")
    if session_id == 0 or sequence == 0:
        raise ValueError("session_id and sequence must be nonzero")
    if source_time_ns <= 0 or target_time_ns <= 0 or receive_monotonic_ns <= 0:
        raise ValueError("clock timestamps must be positive")
    if uncertainty_ns < 0:
        raise ValueError("uncertainty_ns must be nonnegative")
    return ParsedObservation(
        source_id=source_id,
        source_domain=source_domain,
        target_domain=target_domain,
        session_id=session_id,
        sequence=sequence,
        source_time_ns=source_time_ns,
        target_time_ns=target_time_ns,
        receive_monotonic_ns=receive_monotonic_ns,
        uncertainty_ns=uncertainty_ns,
        target_is_absolute=_boolean(fields[10], "target_is_absolute"),
        reset=_boolean(fields[11], "reset"),
    )


def local_receive_monotonic_ns() -> int:
    """Return the consumer-host expiry clock, never the remote board clock."""
    value = time.monotonic_ns()
    if value <= 0:
        raise RuntimeError("host CLOCK_MONOTONIC returned a nonpositive value")
    return value


def bridged_receive_monotonic_ns(observation: ParsedObservation) -> int:
    """Deliberately discard the remote expiry epoch and use the host epoch."""
    del observation
    return local_receive_monotonic_ns()


def self_test() -> int:
    parsed = parse_observation_line(
        "OBS,orbvi,4,8,77,3,8000000000,1704067203000000000,"
        "8200000000,6000,1,1"
    )
    assert parsed is not None
    assert parsed.source_id == "orbvi"
    assert parsed.source_domain == 4 and parsed.target_domain == 8
    assert parsed.session_id == 77 and parsed.sequence == 3
    assert parsed.target_is_absolute and parsed.reset
    before = time.monotonic_ns()
    bridged = bridged_receive_monotonic_ns(parsed)
    after = time.monotonic_ns()
    assert before <= bridged <= after
    assert bridged != parsed.receive_monotonic_ns
    assert parse_observation_line("result=PASS") is None
    try:
        parse_observation_line("OBS,orbvi,4,8,0,3,1,2,3,4,1,1")
    except ValueError:
        pass
    else:
        raise AssertionError("zero session was not rejected")
    print("PASS: ClockObservation stdin bridge parser")
    return 0


def run_ros() -> int:
    import rclpy
    from orbvi_time_sync_msgs.msg import ClockObservation
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

    class ObservationBridge(Node):
        def __init__(self) -> None:
            super().__init__("orbvi_clock_observation_bridge")
            topic = self.declare_parameter(
                "observation_topic", "/orbvi/clock_sync/observation"
            ).value
            self._exit_on_eof = bool(self.declare_parameter("exit_on_eof", True).value)
            self._eof_is_error = bool(
                self.declare_parameter("eof_is_error", False).value
            )
            self._require_observation_on_eof = bool(
                self.declare_parameter("require_observation_on_eof", True).value
            )
            self._forward_diagnostics = bool(
                self.declare_parameter("forward_diagnostics", True).value
            )
            qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=100,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            self._publisher = self.create_publisher(ClockObservation, topic, qos)
            self._lines: queue.Queue[str] = queue.Queue(maxsize=1024)
            self._eof = threading.Event()
            self._failed = False
            self._observations = 0
            self._reader = threading.Thread(target=self._read_stdin, daemon=True)
            self._reader.start()
            self._timer = self.create_timer(0.01, self._drain)

        @property
        def failed(self) -> bool:
            return self._failed

        def _read_stdin(self) -> None:
            try:
                for line in sys.stdin:
                    self._lines.put(line)
            finally:
                self._eof.set()

        def _drain(self) -> None:
            for _ in range(128):
                try:
                    line = self._lines.get_nowait()
                except queue.Empty:
                    break
                try:
                    parsed = parse_observation_line(line)
                except (ValueError, TypeError) as error:
                    self._failed = True
                    self.get_logger().error(f"rejected OBS line: {error}")
                    continue
                if parsed is None:
                    diagnostic = line.strip()
                    if diagnostic and self._forward_diagnostics:
                        self.get_logger().warning(f"board observer: {diagnostic}")
                    continue
                message = ClockObservation()
                message.source_id = parsed.source_id
                message.source_domain = parsed.source_domain
                message.target_domain = parsed.target_domain
                message.session_id = parsed.session_id
                message.sequence = parsed.sequence
                message.source_time_ns = parsed.source_time_ns
                message.target_time_ns = parsed.target_time_ns
                # OBS comes from the board, so its receive_monotonic_ns is in
                # the board clock domain. AffineClockSync expiry is evaluated
                # in this Ubuntu process and must use this host's monotonic
                # clock. source_time_ns still retains the original board PPS
                # sampling time used by the affine fit.
                message.receive_monotonic_ns = bridged_receive_monotonic_ns(parsed)
                message.uncertainty_ns = parsed.uncertainty_ns
                message.target_is_absolute = parsed.target_is_absolute
                message.reset = parsed.reset
                self._publisher.publish(message)
                self._observations += 1
            if self._exit_on_eof and self._eof.is_set() and self._lines.empty():
                if self._eof_is_error:
                    self._failed = True
                    self.get_logger().error("board observer stream ended unexpectedly")
                elif self._require_observation_on_eof and self._observations == 0:
                    self._failed = True
                    self.get_logger().error(
                        "board observer stream ended without a valid observation"
                    )
                rclpy.shutdown()

    node = None
    failed = False
    try:
        rclpy.init(args=sys.argv)
        node = ObservationBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            failed = node.failed
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 1 if failed else 0


if __name__ == "__main__":
    if len(sys.argv) == 2 and sys.argv[1] == "--self-test":
        raise SystemExit(self_test())
    raise SystemExit(run_ros())
