#!/usr/bin/env bash
set -euo pipefail

script_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
root=$(CDPATH= cd -- "$script_dir/.." && pwd)
producer="$root/.build-all/board/orbvi-usb-producer"
service=""
uvc_daemon=""
require_raw8_uvc=0
output_root="$root/.build-all/releases"
release_id=""

usage() {
  cat <<'EOF'
Usage: prepare_board_release.sh [options]
  --producer FILE    AArch64 producer to package
  --service FILE     AArch64 resident service (default: producer sibling)
  --uvc-daemon FILE  AArch64 RAW8 UVC daemon (default: producer sibling)
  --require-raw8-uvc fail unless the RAW8 UVC daemon is present
  --output-root DIR  local release parent
  --release-id ID    unique ID using letters, digits, dot, underscore or dash
  --help             show this text

Creates a new local, immutable-by-convention release directory containing the
producer, available AArch64 benchmarks, and SHA256SUMS. The final directory
must not already exist. This script never contacts the board, deploys files,
copies vendor libraries, changes services, or removes an older release.
EOF
}

while (($#)); do
  case "$1" in
    --producer)
      [[ $# -ge 2 ]] || { echo "--producer requires a value" >&2; exit 2; }
      producer=$2
      shift 2
      ;;
    --service)
      [[ $# -ge 2 ]] || { echo "--service requires a value" >&2; exit 2; }
      service=$2
      shift 2
      ;;
    --uvc-daemon)
      [[ $# -ge 2 ]] || { echo "--uvc-daemon requires a value" >&2; exit 2; }
      uvc_daemon=$2
      shift 2
      ;;
    --require-raw8-uvc) require_raw8_uvc=1; shift ;;
    --output-root)
      [[ $# -ge 2 ]] || { echo "--output-root requires a value" >&2; exit 2; }
      output_root=$2
      shift 2
      ;;
    --release-id)
      [[ $# -ge 2 ]] || { echo "--release-id requires a value" >&2; exit 2; }
      release_id=$2
      shift 2
      ;;
    --help|-h) usage; exit 0 ;;
    *) echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

for command_name in readelf sha256sum install; do
  if ! command -v "$command_name" >/dev/null 2>&1; then
    echo "missing required command: $command_name" >&2
    exit 2
  fi
done
if [[ ! -f $producer || -L $producer ]]; then
  echo "producer must be a regular, non-symlink file: $producer" >&2
  exit 2
fi
if ! readelf -h -- "$producer" | grep -Eq 'Machine:[[:space:]]+AArch64'; then
  echo "producer is not an AArch64 ELF: $producer" >&2
  exit 2
fi

producer_dir=$(CDPATH= cd -- "$(dirname -- "$producer")" && pwd)
producer="$producer_dir/$(basename -- "$producer")"
if [[ -z $service ]]; then
  service="$producer_dir/orbvi-usb-service"
fi
if [[ ! -f $service || -L $service ]] ||
    ! readelf -h -- "$service" | grep -Eq 'Machine:[[:space:]]+AArch64'; then
  echo "resident service must be a regular AArch64 ELF: $service" >&2
  exit 2
fi
service_dir=$(CDPATH= cd -- "$(dirname -- "$service")" && pwd)
service="$service_dir/$(basename -- "$service")"
if [[ -z $uvc_daemon ]]; then
  uvc_daemon="$producer_dir/orbvi-raw8-uvc-gadget"
fi
if [[ -e $uvc_daemon ]]; then
  if [[ ! -f $uvc_daemon || -L $uvc_daemon ]] ||
      ! readelf -h -- "$uvc_daemon" | grep -Eq 'Machine:[[:space:]]+AArch64'; then
    echo "RAW8 UVC daemon must be a regular AArch64 ELF: $uvc_daemon" >&2
    exit 2
  fi
elif ((require_raw8_uvc)); then
  echo "RAW8 UVC daemon is required but missing: $uvc_daemon" >&2
  exit 2
else
  uvc_daemon=""
fi
producer_hash=$(sha256sum -- "$producer" | awk '{print $1}')
if [[ -z $release_id ]]; then
  release_id="orbvi-usb-$(date -u +%Y%m%dT%H%M%SZ)-${producer_hash:0:12}"
fi
if [[ ! $release_id =~ ^[A-Za-z0-9][A-Za-z0-9._-]{0,95}$ ]]; then
  echo "invalid release ID: $release_id" >&2
  exit 2
fi
if [[ -z $output_root || $output_root == / ]]; then
  echo "refusing unsafe output root: ${output_root:-<empty>}" >&2
  exit 2
fi

mkdir -p -- "$output_root"
output_root=$(CDPATH= cd -- "$output_root" && pwd)
release_dir="$output_root/$release_id"
if ! mkdir -- "$release_dir"; then
  echo "release directory already exists or cannot be created: $release_dir" >&2
  exit 1
fi

install -m 0755 -- "$producer" "$release_dir/orbvi-usb-producer"
install -m 0755 -- "$service" "$release_dir/orbvi-usb-service"
install -m 0755 -- "$root/board/time_sync/orbvi-time-ctl" "$release_dir/orbvi-time-ctl"
install -m 0444 -- "$root/board/time_sync/README.md" "$release_dir/EXTERNAL_TIME.txt"
if [[ -n $uvc_daemon ]]; then
  install -m 0755 -- "$uvc_daemon" "$release_dir/orbvi-raw8-uvc-gadget"
fi
for benchmark in orbvi-raw10-benchmark orbvi-parallel-image-benchmark \
  orbvi-publisher-pipeline-benchmark orbvi-usb-transport-source \
  orbvi-raw8-benchmark; do
  candidate="$producer_dir/$benchmark"
  if [[ -f $candidate && ! -L $candidate ]] && \
      readelf -h -- "$candidate" | grep -Eq 'Machine:[[:space:]]+AArch64'; then
    install -m 0755 -- "$candidate" "$release_dir/$benchmark"
  fi
done
(
  cd "$release_dir"
  sha256sum -- orbvi-* > SHA256SUMS
)
printf 'release_id=%s\ncreated_utc=%s\nsource_producer=%s\n' \
  "$release_id" "$(date -u +%Y-%m-%dT%H:%M:%SZ)" "$producer" \
  > "$release_dir/BUILD_INFO.txt"
chmod 0444 "$release_dir/SHA256SUMS" "$release_dir/BUILD_INFO.txt"

echo "Prepared local board release: $release_dir"
echo "Board destination must be a new unique directory such as:"
echo "  /userdata/orbvi-usb/releases/$release_id"
echo "No board connection, deployment, service change, or cleanup was performed."
