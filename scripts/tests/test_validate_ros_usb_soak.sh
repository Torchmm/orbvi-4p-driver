#!/usr/bin/env bash
set -euo pipefail

script_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
wrapper=${1:-"$script_dir/../validate_ros_usb_soak.sh"}
bash -n "$wrapper"

test_root=$(mktemp -d /tmp/orbvi-ros-soak-test.XXXXXX)
cleanup() {
  [[ $test_root == /tmp/orbvi-ros-soak-test.* ]] || return 1
  rm -rf -- "$test_root"
}
trap cleanup EXIT

dry_evidence="$test_root/dry-evidence"
dry_output=$(
  ORBVI_SOAK_VALIDATE_SCRIPT=/bin/true \
    "$wrapper" --evidence-root "$dry_evidence" --dry-run
)
grep -q '^DRY RUN:' <<<"$dry_output"
grep -q '^soak_duration_sec=1800$' <<<"$dry_output"
grep -q '^minimum_diagnostic_image_groups=18000$' <<<"$dry_output"
grep -q '^minimum_diagnostic_imu_published=1700000$' <<<"$dry_output"
grep -q '^minimum_usb_bytes=125337600000$' <<<"$dry_output"
legacy_output=$(ORBVI_SOAK_VALIDATE_SCRIPT=/bin/true "$wrapper" --expected-camera-hz 30 --dry-run)
grep -q '^minimum_diagnostic_image_groups=54000$' <<<"$legacy_output"
grep -q '^minimum_usb_bytes=376012800000$' <<<"$legacy_output"
grep -q -- '--timeout 1850' <<<"$dry_output"
grep -q '^monitoring=periodic_process_memory_load_and_read_only_usb_topology$' \
  <<<"$dry_output"
grep -q '^payload_capture=disabled$' <<<"$dry_output"
grep -q '^board_action=X5UC_START_KEEPALIVE_STOP_over_USB_only$' <<<"$dry_output"
[[ ! -e $dry_evidence ]]

if ORBVI_SOAK_VALIDATE_SCRIPT=/bin/true "$wrapper" --duration 0 --dry-run \
  >"$test_root/invalid.out" 2>&1; then
  echo "zero duration unexpectedly accepted" >&2
  exit 1
fi
grep -q 'invalid soak duration' "$test_root/invalid.out"

fake_bin="$test_root/bin"
mkdir -p -- "$fake_bin"
cat >"$fake_bin/lsusb" <<'EOF'
#!/usr/bin/env bash
printf '%s\n' 'offline fake lsusb'
EOF
chmod +x "$fake_bin/lsusb"

fake_validator="$test_root/fake-validator.sh"
cat >"$fake_validator" <<'EOF'
#!/usr/bin/env bash
set -euo pipefail
fake_log_dir=${FAKE_CHILD_LOG_DIR:?}
mkdir -p -- "$fake_log_dir"
if [[ -n ${FAKE_ARGV_FILE:-} ]]; then
  printf '%q ' "$@" >"$FAKE_ARGV_FILE"
  printf '\n' >>"$FAKE_ARGV_FILE"
fi
printf '{}\n' >"$fake_log_dir/usb-ready.json"
cp -- "${FAKE_PROBE_JSON:?}" "$fake_log_dir/probe.log"
printf '%s\n' 'offline node' >"$fake_log_dir/node.log"
printf '%s\n' "$$" >"${FAKE_PID_FILE:?}"
if [[ -n ${FAKE_STUBBORN_PID_FILE:-} ]]; then
  (
    trap '' INT TERM
    printf '%s\n' "$BASHPID" >"$FAKE_STUBBORN_PID_FILE"
    while :; do sleep 1 || true; done
  ) &
fi
trap 'exit 130' INT TERM
printf '%s\n' 'READY: offline fake validator'
printf 'logs=%s\n' "$fake_log_dir"
sleep "${FAKE_SLEEP_SEC:-2}"
printf '%s\n' 'PASS: offline fake validator'
EOF
chmod +x "$fake_validator"

fake_probe_json="$test_root/fake-probe.json"
cat >"$fake_probe_json" <<'EOF'
{
  "result": "PASS",
  "evidence": "cross_process_ros_topics_live_usb",
  "summary": {
    "cam0_image": {"width": 1280, "height": 1088, "encoding": "bayer_grbg16", "step": 2560, "data_bytes": 2785280, "samples": 1, "first_stamp_ns": 1000000000, "last_stamp_ns": 3000000000},
    "cam1_image": {"width": 1280, "height": 1088, "encoding": "bayer_grbg16", "step": 2560, "data_bytes": 2785280, "samples": 1, "first_stamp_ns": 1000000000, "last_stamp_ns": 3000000000},
    "cam2_image": {"width": 1280, "height": 1088, "encoding": "bayer_grbg16", "step": 2560, "data_bytes": 2785280, "samples": 1, "first_stamp_ns": 1000000000, "last_stamp_ns": 3000000000},
    "cam3_image": {"width": 1280, "height": 1088, "encoding": "bayer_grbg16", "step": 2560, "data_bytes": 2785280, "samples": 1, "first_stamp_ns": 1000000000, "last_stamp_ns": 3000000000},
    "imu": {"samples": 1, "first_stamp_ns": 1000000000, "last_stamp_ns": 3000000000},
    "diagnostics": {
      "usb": {"values": {"transport_mode": "usb", "direction": "bulk_in_data_x5uc_control_out", "connected": "1", "superspeed": "1", "speed_mbps": "5000", "connections": "1", "disconnects": "0", "errors": "0", "bytes": "1", "transfers": "1"}},
      "x5us": {"values": {
        "transport_mode": "usb", "session_id": "0123456789abcdef0123456789abcdef", "camera_mask": "15", "session_generation_local": "3",
        "image_groups_received": "1", "image_groups_published": "1", "image_groups_processing": "0", "image_prepare_batches": "1", "imu_received": "1", "imu_published": "1",
        "parser_discarded_bytes": "0", "inactive_session_records": "0", "parser_buffered_bytes": "0", "parser_malformed_records": "0", "parser_checksum_errors": "0", "parser_sequence_errors": "0", "parser_sequence_gaps": "0",
        "image_group_id_gaps": "0", "image_group_id_reorders": "0", "camera_frame_id_gaps": "0", "camera_frame_id_reorders": "0",
        "image_groups_crc_dropped": "0", "image_groups_queue_dropped": "0", "image_groups_stale_dropped": "0", "image_groups_mapping_dropped": "0", "image_groups_transform_dropped": "0",
        "image_queue_groups": "0", "image_queue_bytes": "0", "imu_queue_dropped": "0", "imu_stale_dropped": "0", "imu_mapping_dropped": "0", "imu_decode_dropped": "0", "imu_queue_samples": "0",
        "unsupported_messages": "0"
      }},
      "time_mappers": {
        "orbvi_4p_driver/time/camera0": {"level": 0, "values": {"valid": "1", "ready": "1", "residual_within_limit": "1", "rejected_observations": "0", "latest_delivery_residual_ns": "1000000", "maximum_delivery_residual_ns": "2000000", "delivery_residual_limit_ns": "50000000"}},
        "orbvi_4p_driver/time/camera1": {"level": 0, "values": {"valid": "1", "ready": "1", "residual_within_limit": "1", "rejected_observations": "0", "latest_delivery_residual_ns": "1000000", "maximum_delivery_residual_ns": "2000000", "delivery_residual_limit_ns": "50000000"}},
        "orbvi_4p_driver/time/camera2": {"level": 0, "values": {"valid": "1", "ready": "1", "residual_within_limit": "1", "rejected_observations": "0", "latest_delivery_residual_ns": "1000000", "maximum_delivery_residual_ns": "2000000", "delivery_residual_limit_ns": "50000000"}},
        "orbvi_4p_driver/time/camera3": {"level": 0, "values": {"valid": "1", "ready": "1", "residual_within_limit": "1", "rejected_observations": "0", "latest_delivery_residual_ns": "1000000", "maximum_delivery_residual_ns": "2000000", "delivery_residual_limit_ns": "50000000"}},
        "orbvi_4p_driver/time/imu": {"level": 0, "values": {"valid": "1", "ready": "1", "residual_within_limit": "1", "rejected_observations": "0", "latest_delivery_residual_ns": "1000000", "maximum_delivery_residual_ns": "2000000", "delivery_residual_limit_ns": "50000000"}}
      }
    }
  }
}
EOF

direct_usb_log="$test_root/direct-usb.log"
direct_resource_log="$test_root/direct-resource.log"
for sample in 1 2; do
  printf '\n=== utc=offline-%s epoch=%s ===\n' "$sample" "$sample" \
    >>"$direct_usb_log"
  printf '%s\n' \
    'device=/offline/1-1 speed=5000 busnum=1 devnum=2 devpath=1' \
    >>"$direct_usb_log"
  printf '\n=== utc=offline-%s epoch=%s ===\n' "$sample" "$sample" \
    >>"$direct_resource_log"
done

"$script_dir/../check_ros_usb_soak.py" \
  "$fake_probe_json" \
  --minimum-span-seconds 2 \
  --minimum-image-groups 1 \
  --minimum-imu 1 \
  --minimum-usb-bytes 1 \
  --minimum-image-samples 1 \
  --minimum-imu-samples 1 \
  --usb-monitor-log "$direct_usb_log" \
  --resource-log "$direct_resource_log" \
  --minimum-monitor-samples 2 \
  >"$test_root/postflight-pass.json"
grep -q '"result": "PASS"' "$test_root/postflight-pass.json"

bad_probe_json="$test_root/bad-probe.json"
sed 's/"disconnects": "0"/"disconnects": "1"/' \
  "$fake_probe_json" >"$bad_probe_json"
if "$script_dir/../check_ros_usb_soak.py" \
  "$bad_probe_json" \
  --minimum-span-seconds 2 \
  --minimum-image-groups 1 \
  --minimum-imu 1 \
  --minimum-usb-bytes 1 \
  --minimum-image-samples 1 \
  --minimum-imu-samples 1 \
  --usb-monitor-log "$direct_usb_log" \
  --resource-log "$direct_resource_log" \
  --minimum-monitor-samples 2 \
  >"$test_root/postflight-fail.json"; then
  echo "postflight unexpectedly accepted a disconnect" >&2
  exit 1
fi
grep -q 'USB disconnects=1, expected 0' "$test_root/postflight-fail.json"

bad_mapper_json="$test_root/bad-mapper.json"
sed '0,/"rejected_observations": "0"/s//"rejected_observations": "1"/' \
  "$fake_probe_json" >"$bad_mapper_json"
if "$script_dir/../check_ros_usb_soak.py" \
  "$bad_mapper_json" \
  --minimum-span-seconds 2 \
  --minimum-image-groups 1 \
  --minimum-imu 1 \
  --minimum-usb-bytes 1 \
  --minimum-image-samples 1 \
  --minimum-imu-samples 1 \
  --usb-monitor-log "$direct_usb_log" \
  --resource-log "$direct_resource_log" \
  --minimum-monitor-samples 2 \
  >"$test_root/postflight-bad-mapper.json"; then
  echo "postflight unexpectedly accepted a mapper rejection" >&2
  exit 1
fi
grep -q 'rejected_observations=1, expected 0' \
  "$test_root/postflight-bad-mapper.json"

slow_usb_log="$test_root/slow-usb.log"
sed 's/speed=5000/speed=480/' "$direct_usb_log" >"$slow_usb_log"
if "$script_dir/../check_ros_usb_soak.py" \
  "$fake_probe_json" \
  --minimum-span-seconds 2 \
  --minimum-image-groups 1 \
  --minimum-imu 1 \
  --minimum-usb-bytes 1 \
  --minimum-image-samples 1 \
  --minimum-imu-samples 1 \
  --usb-monitor-log "$slow_usb_log" \
  --resource-log "$direct_resource_log" \
  --minimum-monitor-samples 2 \
  >"$test_root/postflight-slow-usb.json"; then
  echo "postflight unexpectedly accepted 480Mbps monitor samples" >&2
  exit 1
fi
grep -q "expected '5000'" "$test_root/postflight-slow-usb.json"

restarted_probe_json="$test_root/stale-session.json"
sed 's/"session_generation_local": "3"/"session_generation_local": "2"/' \
  "$fake_probe_json" >"$restarted_probe_json"
if "$script_dir/../check_ros_usb_soak.py" \
  "$restarted_probe_json" \
  --minimum-span-seconds 2 \
  --minimum-image-groups 1 \
  --minimum-imu 1 \
  --minimum-usb-bytes 1 \
  --minimum-image-samples 1 \
  --minimum-imu-samples 1 \
  --usb-monitor-log "$direct_usb_log" \
  --resource-log "$direct_resource_log" \
  --minimum-monitor-samples 2 \
  >"$test_root/postflight-restarted-session.json"; then
  echo "postflight unexpectedly accepted a pre-Producer SESSION" >&2
  exit 1
fi
grep -q 'session_generation_local=2, expected at least 3' \
  "$test_root/postflight-restarted-session.json"

processing_probe_json="$test_root/processing-probe.json"
sed 's/"image_groups_processing": "0"/"image_groups_processing": "2"/' \
  "$fake_probe_json" >"$processing_probe_json"
if "$script_dir/../check_ros_usb_soak.py" \
  "$processing_probe_json" \
  --minimum-span-seconds 2 \
  --minimum-image-groups 1 \
  --minimum-imu 1 \
  --minimum-usb-bytes 1 \
  --minimum-image-samples 1 \
  --minimum-imu-samples 1 \
  --usb-monitor-log "$direct_usb_log" \
  --resource-log "$direct_resource_log" \
  --minimum-monitor-samples 2 \
  >"$test_root/postflight-processing.json"; then
  echo "postflight unexpectedly accepted in-flight image work" >&2
  exit 1
fi
grep -q 'image_groups_processing=2, expected 0 or 1' \
  "$test_root/postflight-processing.json"

unprepared_probe_json="$test_root/unprepared-probe.json"
sed 's/"image_prepare_batches": "1"/"image_prepare_batches": "3"/' \
  "$fake_probe_json" >"$unprepared_probe_json"
if "$script_dir/../check_ros_usb_soak.py" \
  "$unprepared_probe_json" \
  --minimum-span-seconds 2 \
  --minimum-image-groups 1 \
  --minimum-imu 1 \
  --minimum-usb-bytes 1 \
  --minimum-image-samples 1 \
  --minimum-imu-samples 1 \
  --usb-monitor-log "$direct_usb_log" \
  --resource-log "$direct_resource_log" \
  --minimum-monitor-samples 2 \
  >"$test_root/postflight-unprepared.json"; then
  echo "postflight unexpectedly accepted mismatched preparation accounting" >&2
  exit 1
fi
grep -q 'live image preparation imbalance: prepared=3, published=1' \
  "$test_root/postflight-unprepared.json"

empty_sysfs="$test_root/fake-sysfs"
fake_usb_device="$empty_sysfs/1-1"
mkdir -p -- "$fake_usb_device"
printf '%s\n' 3652 >"$fake_usb_device/idVendor"
printf '%s\n' 1056 >"$fake_usb_device/idProduct"
printf '%s\n' 5000 >"$fake_usb_device/speed"
printf '%s\n' 1 >"$fake_usb_device/busnum"
printf '%s\n' 2 >"$fake_usb_device/devnum"
printf '%s\n' 1 >"$fake_usb_device/devpath"
printf '%s\n' 1 >"$fake_usb_device/bConfigurationValue"
live_evidence_root="$test_root/live-evidence"
FAKE_CHILD_LOG_DIR="$test_root/fake-child-evidence" \
FAKE_PID_FILE="$test_root/fake.pid" \
FAKE_ARGV_FILE="$test_root/fake.argv" \
FAKE_PROBE_JSON="$fake_probe_json" \
FAKE_SLEEP_SEC=2 \
ORBVI_SOAK_VALIDATE_SCRIPT="$fake_validator" \
ORBVI_SOAK_USB_SYSFS_ROOT="$empty_sysfs" \
ORBVI_SOAK_LOCK_FILE="$test_root/soak.lock" \
PATH="$fake_bin:$PATH" \
  "$wrapper" \
    --evidence-root "$live_evidence_root" \
    --duration 2 \
    --ready-timeout 1 \
    --producer-start-grace 1 \
    --cleanup-grace 2 \
    --monitor-interval 1 \
    --minimum-images 1 \
    --minimum-imu 1 \
    --minimum-diagnostic-image-groups 1 \
    --minimum-diagnostic-imu-published 1 \
    --minimum-usb-bytes 1 \
    --imu-qos-depth 1 \
    >"$test_root/live.out"

mapfile -t evidence_dirs < <(find "$live_evidence_root" -mindepth 1 -maxdepth 1 -type d)
[[ ${#evidence_dirs[@]} -eq 1 ]]
evidence_dir=${evidence_dirs[0]}
grep -q '^NON_ACCEPTANCE_TEST_PASS ' "$evidence_dir/result.txt"
elapsed=$(sed -n 's/^elapsed_sec=//p' "$evidence_dir/timing.env" | tail -n 1)
[[ $elapsed =~ ^[0-9]+$ && $elapsed -ge 2 ]]
grep -q 'offline fake lsusb' "$evidence_dir/usb-monitor.log"
grep -q 'validate_ros_usb' "$evidence_dir/resources.log"
grep -q '"cross_process_ros_topics_live_usb"' \
  "$evidence_dir/ros-usb-probe/probe.log"
grep -q '^offline node$' "$evidence_dir/ros-usb-probe/node.log"
[[ -f $evidence_dir/ros-usb-probe/usb-ready.json ]]
grep -q '"result": "PASS"' "$evidence_dir/postflight.json"
grep -q -- '--timeout 4' "$test_root/fake.argv"
grep -q -- '--minimum-diagnostic-image-groups 1' "$test_root/fake.argv"
grep -q -- '--minimum-diagnostic-imu-published 1' "$test_root/fake.argv"
grep -q -- '--minimum-usb-bytes 1' "$test_root/fake.argv"
if find "$evidence_dir" -type f -iname '*capture*' | grep -q .; then
  echo "unexpected payload capture artifact" >&2
  exit 1
fi

orphan_evidence_root="$test_root/orphan-evidence"
set +e
FAKE_CHILD_LOG_DIR="$test_root/fake-orphan-child" \
FAKE_PID_FILE="$test_root/fake-orphan-leader.pid" \
FAKE_STUBBORN_PID_FILE="$test_root/fake-orphan-descendant.pid" \
FAKE_PROBE_JSON="$fake_probe_json" \
FAKE_SLEEP_SEC=1 \
ORBVI_SOAK_VALIDATE_SCRIPT="$fake_validator" \
ORBVI_SOAK_USB_SYSFS_ROOT="$empty_sysfs" \
ORBVI_SOAK_LOCK_FILE="$test_root/soak.lock" \
PATH="$fake_bin:$PATH" \
  "$wrapper" \
    --evidence-root "$orphan_evidence_root" \
    --duration 1 \
    --ready-timeout 1 \
    --producer-start-grace 1 \
    --cleanup-grace 1 \
    --monitor-interval 1 \
    --minimum-images 1 \
    --minimum-imu 1 \
    --minimum-diagnostic-image-groups 1 \
    --minimum-diagnostic-imu-published 1 \
    --minimum-usb-bytes 1 \
    --imu-qos-depth 1 \
    >"$test_root/orphan.out" 2>&1
orphan_status=$?
set -e
[[ $orphan_status -ne 0 ]]
mapfile -t orphan_dirs < <(
  find "$orphan_evidence_root" -mindepth 1 -maxdepth 1 -type d
)
[[ ${#orphan_dirs[@]} -eq 1 ]]
grep -q 'reason=validator_process_group_leaked' \
  "${orphan_dirs[0]}/result.txt"
orphan_pid=$(<"$test_root/fake-orphan-descendant.pid")
if kill -0 "$orphan_pid" 2>/dev/null; then
  echo "stubborn validator descendant survived cleanup" >&2
  exit 1
fi

signal_evidence_root="$test_root/signal-evidence"
FAKE_CHILD_LOG_DIR="$test_root/fake-signal-child" \
FAKE_PID_FILE="$test_root/fake-signal.pid" \
FAKE_PROBE_JSON="$fake_probe_json" \
FAKE_SLEEP_SEC=30 \
ORBVI_SOAK_VALIDATE_SCRIPT="$fake_validator" \
ORBVI_SOAK_USB_SYSFS_ROOT="$empty_sysfs" \
ORBVI_SOAK_LOCK_FILE="$test_root/soak.lock" \
PATH="$fake_bin:$PATH" \
  "$wrapper" \
    --evidence-root "$signal_evidence_root" \
    --duration 30 \
    --ready-timeout 1 \
    --producer-start-grace 1 \
    --cleanup-grace 2 \
    --monitor-interval 1 \
    --minimum-images 1 \
    --minimum-imu 1 \
    --minimum-diagnostic-image-groups 1 \
    --minimum-diagnostic-imu-published 1 \
    --minimum-usb-bytes 1 \
    --imu-qos-depth 1 \
    >"$test_root/signal.out" 2>&1 &
wrapper_pid=$!

for _ in {1..50}; do
  [[ -s $test_root/fake-signal.pid ]] && break
  sleep 0.1
done
[[ -s $test_root/fake-signal.pid ]]
fake_pid=$(<"$test_root/fake-signal.pid")
if FAKE_CHILD_LOG_DIR="$test_root/second-child" \
  FAKE_PID_FILE="$test_root/second.pid" \
  FAKE_PROBE_JSON="$fake_probe_json" \
  FAKE_SLEEP_SEC=1 \
  ORBVI_SOAK_VALIDATE_SCRIPT="$fake_validator" \
  ORBVI_SOAK_USB_SYSFS_ROOT="$empty_sysfs" \
  ORBVI_SOAK_LOCK_FILE="$test_root/soak.lock" \
  PATH="$fake_bin:$PATH" \
    "$wrapper" \
      --evidence-root "$test_root/alternate-evidence" \
      --duration 1 \
      --ready-timeout 1 \
      --producer-start-grace 1 \
      --cleanup-grace 1 \
      --monitor-interval 1 \
      --minimum-images 1 \
      --minimum-imu 1 \
      --minimum-diagnostic-image-groups 1 \
      --minimum-diagnostic-imu-published 1 \
      --minimum-usb-bytes 1 \
      --imu-qos-depth 1 \
      >"$test_root/second.out" 2>"$test_root/second.err"; then
  echo "concurrent soak wrapper unexpectedly acquired the same evidence root" >&2
  exit 1
fi
grep -q 'another ROS USB soak wrapper owns' "$test_root/second.err"
kill -TERM "$wrapper_pid"
set +e
wait "$wrapper_pid"
signal_status=$?
set -e
[[ $signal_status -eq 143 ]]
for _ in {1..30}; do
  kill -0 "$fake_pid" 2>/dev/null || break
  sleep 0.1
done
if kill -0 "$fake_pid" 2>/dev/null; then
  echo "fake validator survived wrapper TERM cleanup" >&2
  exit 1
fi
mapfile -t signal_dirs < <(
  find "$signal_evidence_root" -mindepth 1 -maxdepth 1 -type d
)
[[ ${#signal_dirs[@]} -eq 1 ]]
grep -q '^INTERRUPTED signal=TERM status=143$' "${signal_dirs[0]}/result.txt"

printf '%s\n' 'PASS: ROS USB soak wrapper offline tests'
