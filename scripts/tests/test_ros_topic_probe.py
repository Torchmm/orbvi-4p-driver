#!/usr/bin/env python3

import argparse
import pathlib
import sys
import tempfile
import unittest

from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from rclpy.qos import DurabilityPolicy, HistoryPolicy, ReliabilityPolicy

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import ros_topic_probe  # noqa: E402


def status(name, level, message, **values):
    result = DiagnosticStatus()
    result.name = name
    result.level = level
    result.message = message
    result.values = [
        KeyValue(key=key, value=str(value)) for key, value in values.items()
    ]
    return result


def probe(live_usb=True, ready_file=""):
    result = ros_topic_probe.TopicProbe.__new__(ros_topic_probe.TopicProbe)
    result.args = argparse.Namespace(
        live_usb=live_usb,
        require_replay_diagnostic=not live_usb,
        minimum_usb_speed_mbps=5000,
        camera_transport="x5us",
        expected_camera_mask=0x0F,
        minimum_images_per_camera=5,
        minimum_imu_samples=100,
        minimum_diagnostic_image_groups=None,
        minimum_diagnostic_imu_published=None,
        minimum_usb_bytes=1,
        imu_qos_depth=4096,
        usb_ready_file=ready_file,
    )
    result.seen = set()
    result.errors = []
    result.summary = {
        "subscriber_qos": ros_topic_probe.subscriber_qos_summary(
            result.args.imu_qos_depth
        ),
        "acceptance_thresholds": {
            "subscriber_images_per_camera": result.args.minimum_images_per_camera,
            "subscriber_imu_callbacks": result.args.minimum_imu_samples,
            "bridge_diagnostics": ros_topic_probe.diagnostic_thresholds(result.args),
        },
    }
    result.usb_ready_written = False
    return result


def valid_live_statuses():
    usb = status(
        "orbvi_4p_driver/usb",
        DiagnosticStatus.OK,
        "read-only Bulk-IN connected",
        transport_mode="usb",
        direction="bulk_in_only",
        connected=1,
        superspeed=1,
        speed_mbps=5000,
        connections=1,
        disconnects=0,
        bytes=123456,
        transfers=32,
        errors=0,
    )
    stream = status(
        "orbvi_4p_driver/x5us",
        DiagnosticStatus.OK,
        "strict X5US v2 session active",
        transport_mode="usb",
        session_id="0123456789abcdef0123456789abcdef",
        camera_mask=15,
        image_groups_published=5,
        imu_published=100,
        parser_discarded_bytes=0,
        inactive_session_records=0,
        parser_malformed_records=0,
        parser_checksum_errors=0,
        parser_sequence_errors=0,
        parser_sequence_gaps=0,
        parser_buffered_bytes=0,
        image_group_id_gaps=0,
        image_group_id_reorders=0,
        camera_frame_id_gaps=0,
        camera_frame_id_reorders=0,
        image_groups_crc_dropped=0,
        image_groups_queue_dropped=0,
        image_groups_stale_dropped=0,
        image_groups_mapping_dropped=0,
        image_groups_transform_dropped=0,
        imu_queue_dropped=0,
        imu_stale_dropped=0,
        imu_mapping_dropped=0,
        imu_decode_dropped=0,
        unsupported_messages=0,
    )
    statuses = {usb.name: usb, stream.name: stream}
    for name in ros_topic_probe.TIME_MAPPER_STATUS_NAMES:
        mapper = status(
            name,
            DiagnosticStatus.OK,
            "mapping ready",
            valid=1,
            ready=1,
            residual_within_limit=1,
            rejected_observations=0,
            latest_delivery_residual_ns=1000000,
            maximum_delivery_residual_ns=2000000,
            delivery_residual_limit_ns=50000000,
        )
        statuses[name] = mapper
    return statuses


def valid_raw8_uvc_statuses():
    statuses = valid_live_statuses()
    stream = statuses["orbvi_4p_driver/x5us"]
    for value in stream.values:
        if value.key == "camera_mask":
            value.value = "0"
    stream.values.append(KeyValue(key="camera_transport", value="uvc-raw8"))
    raw8 = status(
        "orbvi_4p_driver/uvc_raw8",
        DiagnosticStatus.OK,
        "four-camera RAW8 UVC stream connected",
        connected=1,
        frames_delivered=5,
        empty_frames=0,
        malformed_frames=0,
        callback_rejections=0,
        sequence_gaps=0,
        sequence_regressions=0,
    )
    statuses[raw8.name] = raw8
    return statuses


class LiveUsbDiagnosticsTest(unittest.TestCase):
    def test_valid_live_usb_is_accepted(self):
        target = probe()
        target.inspect_live_diagnostics(valid_live_statuses())
        self.assertIn("diagnostics", target.seen)
        self.assertEqual(target.errors, [])
        self.assertNotIn("mode", target.summary["diagnostics"])

    def test_valid_raw8_uvc_and_bulk_imu_are_accepted(self):
        target = probe()
        target.args.camera_transport = "uvc-raw8"
        target.args.expected_camera_mask = 0
        target.inspect_live_diagnostics(valid_raw8_uvc_statuses())
        self.assertIn("diagnostics", target.seen)
        self.assertEqual(target.errors, [])
        self.assertIn("uvc_raw8", target.summary["diagnostics"])

    def test_raw8_uvc_sequence_gap_is_rejected(self):
        target = probe()
        target.args.camera_transport = "uvc-raw8"
        target.args.expected_camera_mask = 0
        statuses = valid_raw8_uvc_statuses()
        raw8 = statuses["orbvi_4p_driver/uvc_raw8"]
        for value in raw8.values:
            if value.key == "sequence_gaps":
                value.value = "1"
        target.inspect_live_diagnostics(statuses)
        self.assertIn("diagnostics", target.seen)
        self.assertIn("/orbvi/diagnostics: UVC sequence_gaps=1", target.errors)

    def test_superspeed_claim_writes_atomic_ready_evidence(self):
        with tempfile.TemporaryDirectory() as directory:
            ready_file = pathlib.Path(directory) / "usb-ready.json"
            target = probe(ready_file=str(ready_file))
            target.inspect_live_diagnostics(valid_live_statuses())
            self.assertTrue(ready_file.is_file())
            text = ready_file.read_text(encoding="utf-8")
            self.assertIn("live_usb_bridge_claimed_superspeed_bulk_in", text)
            self.assertEqual(list(ready_file.parent.glob(".*.tmp")), [])

    def test_replay_cannot_pass_as_live_usb(self):
        target = probe()
        replay = status(
            "orbvi_4p_driver/replay",
            DiagnosticStatus.WARN,
            "file replay; not a USB or live-hardware test",
            transport_mode="replay",
        )
        target.inspect_live_diagnostics({replay.name: replay})
        self.assertNotIn("diagnostics", target.seen)
        self.assertIn("orbvi_4p_driver/usb", target.summary["diagnostics_waiting"])

    def test_integrity_error_is_rejected(self):
        target = probe()
        statuses = valid_live_statuses()
        stream = statuses["orbvi_4p_driver/x5us"]
        for value in stream.values:
            if value.key == "parser_checksum_errors":
                value.value = "1"
        target.inspect_live_diagnostics(statuses)
        self.assertIn("diagnostics", target.seen)
        self.assertIn("/orbvi/diagnostics: parser_checksum_errors=1", target.errors)

    def test_required_zero_fields_reject_missing_or_nonzero_values(self):
        required = (
            ("orbvi_4p_driver/usb", "disconnects"),
            ("orbvi_4p_driver/x5us", "parser_discarded_bytes"),
            ("orbvi_4p_driver/x5us", "inactive_session_records"),
        )
        for status_name, key in required:
            with self.subTest(status=status_name, key=key, condition="missing"):
                target = probe()
                statuses = valid_live_statuses()
                current = statuses[status_name]
                current.values = [value for value in current.values if value.key != key]
                target.inspect_live_diagnostics(statuses)
                self.assertIn("diagnostics", target.seen)
                self.assertTrue(any(key in error for error in target.errors))
            with self.subTest(status=status_name, key=key, condition="nonzero"):
                target = probe()
                statuses = valid_live_statuses()
                for value in statuses[status_name].values:
                    if value.key == key:
                        value.value = "1"
                target.inspect_live_diagnostics(statuses)
                self.assertIn("diagnostics", target.seen)
                self.assertTrue(any(key in error for error in target.errors))

    def test_parser_buffer_is_required_but_nonzero_is_an_inflight_record(self):
        target = probe()
        statuses = valid_live_statuses()
        stream = statuses["orbvi_4p_driver/x5us"]
        stream.values = [
            value for value in stream.values if value.key != "parser_buffered_bytes"
        ]
        target.inspect_live_diagnostics(statuses)
        self.assertIn("diagnostics", target.seen)
        self.assertIn(
            "/orbvi/diagnostics: parser_buffered_bytes is missing or invalid",
            target.errors,
        )

        target = probe()
        statuses = valid_live_statuses()
        for value in statuses["orbvi_4p_driver/x5us"].values:
            if value.key == "parser_buffered_bytes":
                value.value = "4096"
        target.inspect_live_diagnostics(statuses)
        self.assertIn("diagnostics", target.seen)
        self.assertEqual(target.errors, [])

    def test_mapper_statuses_are_required_and_must_be_ready(self):
        target = probe()
        statuses = valid_live_statuses()
        del statuses["orbvi_4p_driver/time/camera3"]
        target.inspect_live_diagnostics(statuses)
        self.assertNotIn("diagnostics", target.seen)
        self.assertIn(
            "orbvi_4p_driver/time/camera3 status",
            target.summary["diagnostics_waiting"],
        )

        target = probe()
        statuses = valid_live_statuses()
        mapper = statuses["orbvi_4p_driver/time/imu"]
        mapper.level = DiagnosticStatus.WARN
        for value in mapper.values:
            if value.key == "ready":
                value.value = "0"
            elif value.key == "residual_within_limit":
                value.value = "0"
        target.inspect_live_diagnostics(statuses)
        self.assertNotIn("diagnostics", target.seen)
        self.assertIn(
            "orbvi_4p_driver/time/imu ready/OK",
            target.summary["diagnostics_waiting"],
        )

    def test_mapper_rejections_are_rejected_but_historical_max_is_evidence(self):
        target = probe()
        statuses = valid_live_statuses()
        mapper = statuses["orbvi_4p_driver/time/camera0"]
        for value in mapper.values:
            if value.key == "rejected_observations":
                value.value = "1"
            elif value.key == "maximum_delivery_residual_ns":
                value.value = "50000001"
        target.inspect_live_diagnostics(statuses)
        self.assertIn("diagnostics", target.seen)
        self.assertTrue(
            any("rejected_observations=1" in error for error in target.errors)
        )
        self.assertFalse(
            any("exceeds delivery_residual_limit_ns" in error for error in target.errors)
        )

    def test_missing_mapper_field_is_rejected(self):
        target = probe()
        statuses = valid_live_statuses()
        mapper = statuses["orbvi_4p_driver/time/camera1"]
        mapper.values = [
            value for value in mapper.values if value.key != "delivery_residual_limit_ns"
        ]
        target.inspect_live_diagnostics(statuses)
        self.assertIn("diagnostics", target.seen)
        self.assertTrue(
            any("delivery_residual_limit_ns" in error for error in target.errors)
        )

    def test_missing_transport_marker_waits(self):
        target = probe()
        statuses = valid_live_statuses()
        for current in statuses.values():
            current.values = [
                value for value in current.values if value.key != "transport_mode"
            ]
        target.inspect_live_diagnostics(statuses)
        self.assertNotIn("diagnostics", target.seen)
        self.assertIn("transport_mode=usb", target.summary["diagnostics_waiting"])

    def test_strict_diagnostic_thresholds_wait_independently(self):
        with tempfile.TemporaryDirectory() as directory:
            ready_file = pathlib.Path(directory) / "usb-ready.json"
            target = probe(ready_file=str(ready_file))
            target.args.minimum_diagnostic_image_groups = 30
            target.args.minimum_diagnostic_imu_published = 900
            target.args.minimum_usb_bytes = 209000000
            statuses = valid_live_statuses()
            target.inspect_live_diagnostics(statuses)
            self.assertTrue(ready_file.is_file())
            self.assertNotIn("diagnostics", target.seen)
            waiting = target.summary["diagnostics_waiting"]
            self.assertIn("USB bytes>=209000000", waiting)
            self.assertIn("image_groups_published>=30", waiting)
            self.assertIn("imu_published>=900", waiting)

            replacements = {
                "bytes": "209000000",
                "image_groups_published": "30",
                "imu_published": "900",
            }
            for current in statuses.values():
                for value in current.values:
                    if value.key in replacements:
                        value.value = replacements[value.key]
            target.inspect_live_diagnostics(statuses)
            self.assertIn("diagnostics", target.seen)
            self.assertEqual(target.errors, [])

    def test_publisher_count_does_not_satisfy_subscriber_threshold(self):
        target = probe()
        statuses = valid_live_statuses()
        for value in statuses["orbvi_4p_driver/x5us"].values:
            if value.key == "imu_published":
                value.value = "985"
        target.inspect_live_diagnostics(statuses)
        self.assertIn("diagnostics", target.seen)
        self.assertNotIn("imu", target.seen)
        self.assertFalse(target.complete())

    def test_replay_mode_has_explicit_non_usb_evidence(self):
        target = probe(live_usb=False)
        replay = status(
            "orbvi_4p_driver/replay",
            DiagnosticStatus.WARN,
            "file replay; not a USB or live-hardware test",
            transport_mode="replay",
        )
        target.inspect_replay_diagnostics({replay.name: replay})
        self.assertIn("diagnostics", target.seen)
        self.assertEqual(target.errors, [])
        self.assertNotIn("mode", target.summary["diagnostics"])
        self.assertEqual(
            ros_topic_probe.evidence_label(target.args),
            "cross_process_ros_topics_replay_not_live_usb",
        )


class SubscriberQosTest(unittest.TestCase):
    def test_imu_has_independent_deep_history(self):
        profiles = ros_topic_probe.subscriber_qos_profiles(4096)
        self.assertIsNot(profiles["image"], profiles["imu"])
        self.assertEqual(profiles["image"].depth, 1)
        self.assertEqual(profiles["imu"].depth, 4096)
        self.assertEqual(profiles["image"].reliability, ReliabilityPolicy.BEST_EFFORT)
        self.assertEqual(profiles["imu"].reliability, ReliabilityPolicy.RELIABLE)
        for profile in profiles.values():
            self.assertEqual(profile.history, HistoryPolicy.KEEP_LAST)
            self.assertEqual(profile.durability, DurabilityPolicy.VOLATILE)

    def test_summary_identifies_callback_counts_and_qos(self):
        summary = ros_topic_probe.subscriber_qos_summary(8192)
        self.assertEqual(summary["image"]["depth"], 1)
        self.assertEqual(summary["imu"]["depth"], 8192)
        self.assertEqual(summary["image"]["reliability"], "best_effort")
        self.assertEqual(summary["imu"]["reliability"], "reliable")
        target = probe()
        self.assertEqual(
            target.summary["acceptance_thresholds"]["bridge_diagnostics"],
            {"image_groups_published": 5, "imu_published": 100, "usb_bytes": 1},
        )


if __name__ == "__main__":
    unittest.main()
