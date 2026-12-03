#!/usr/bin/env bash
set -euo pipefail

validator=$1
bash -n "$validator"
temp_root=$(mktemp -d /tmp/orbvi-transport-dry-run.XXXXXX)
trap 'rmdir "$temp_root"' EXIT
log_dir="$temp_root/evidence"

output=$(
  "$validator" \
    --serial TEST-SERIAL \
    --host-sink /bin/true \
    --board-source /userdata/orbvi/releases/review/orbvi-usb-transport-source \
    --expected-peer-pid 123 \
    --board-run-dir /userdata/orbvi/transport-runs/dry-run-001 \
    --log-dir "$log_dir" \
    --verify headers \
    --duration 9 \
    --blocks 64 \
    --transfers 8 \
    --transfer-size 65536 \
    --block-size 4096 \
    --minimum-mbps 1.5 \
    --post-send-hold-ms 1200 \
    --dry-run
)

grep -q '^DRY RUN:' <<<"$output"
grep -q -- '--blocks 64' <<<"$output"
grep -q 'board launch: adb -s TEST-SERIAL' <<<"$output"
grep -q 'exact_blocks=64' <<<"$output"
grep -q 'post_send_hold_ms=1200' <<<"$output"
[[ ! -e $log_dir ]]
