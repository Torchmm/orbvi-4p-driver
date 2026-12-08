#!/usr/bin/env bash
set -euo pipefail

script_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
root=$(CDPATH= cd -- "$script_dir/.." && pwd)
stream="$root/artifacts/board_smoke_20261014/real-smoke-raw16-v2.x5us"
install_prefix="$root/.build-all/ros/install"
ros_setup=${ROS_SETUP:-/opt/ros/jazzy/setup.bash}
calibration_samples=32
chunk_delay_ms=0
verify=1
dry_run=0

usage() {
  cat <<'EOF'
Usage: run_offline_replay.sh [options]
  --stream FILE             saved X5US v2 stream
  --install-prefix DIR      ROS workspace install prefix
  --calibration-samples N   timestamp mapper observations (default 32)
  --chunk-delay-ms N        optional delay between replay chunks
  --skip-verify             skip the preflight x5us analyzer when unavailable
  --dry-run                 validate and print the exact ROS command only
  --help                    show this text

This launcher forces transport.mode=replay and ROS_LOCALHOST_ONLY=1. It reads
an ordinary file and never opens USB, contacts the board, changes an ACL,
starts/stops a board service, or modifies Gadget state. Replay is not evidence
of USB throughput, live timing, hardware synchronization, or recovery.
EOF
}

while (($#)); do
  case "$1" in
    --stream)
      [[ $# -ge 2 ]] || { echo "--stream requires a value" >&2; exit 2; }
      stream=$2
      shift 2
      ;;
    --install-prefix)
      [[ $# -ge 2 ]] || { echo "--install-prefix requires a value" >&2; exit 2; }
      install_prefix=$2
      shift 2
      ;;
    --calibration-samples)
      [[ $# -ge 2 ]] || { echo "--calibration-samples requires a value" >&2; exit 2; }
      calibration_samples=$2
      shift 2
      ;;
    --chunk-delay-ms)
      [[ $# -ge 2 ]] || { echo "--chunk-delay-ms requires a value" >&2; exit 2; }
      chunk_delay_ms=$2
      shift 2
      ;;
    --skip-verify) verify=0; shift ;;
    --dry-run) dry_run=1; shift ;;
    --help|-h) usage; exit 0 ;;
    *) echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

if [[ ! $calibration_samples =~ ^[1-9][0-9]*$ || $calibration_samples -gt 100000 ]]; then
  echo "--calibration-samples must be an integer in 1..100000" >&2
  exit 2
fi
if [[ ! $chunk_delay_ms =~ ^[0-9]+$ || $chunk_delay_ms -gt 60000 ]]; then
  echo "--chunk-delay-ms must be an integer in 0..60000" >&2
  exit 2
fi
if [[ ! -f $stream ]]; then
  echo "replay stream is not a regular file: $stream" >&2
  exit 2
fi
if ! command -v realpath >/dev/null 2>&1; then
  echo "missing required command: realpath" >&2
  exit 2
fi
stream=$(realpath -- "$stream")

analyzer="$root/.build-all/host/orbvi_x5us_analyze"
if ((verify)); then
  if [[ -x $analyzer ]]; then
    "$analyzer" --stream "$stream"
  else
    echo "preflight analyzer not found: $analyzer" >&2
    echo "run scripts/build_all.sh first, or pass --skip-verify" >&2
    exit 2
  fi
fi

if [[ ! -r $ros_setup ]]; then
  echo "ROS setup is not readable: $ros_setup" >&2
  exit 2
fi
if [[ ! -r $install_prefix/local_setup.bash ]]; then
  echo "ROS install prefix is not built: $install_prefix" >&2
  echo "run scripts/build_all.sh --require-ros first" >&2
  exit 2
fi

set +u
# shellcheck disable=SC1090
source "$ros_setup"
# shellcheck disable=SC1090
source "$install_prefix/local_setup.bash"
set -u
if ! command -v ros2 >/dev/null 2>&1; then
  echo "ros2 is unavailable after sourcing the requested setup files" >&2
  exit 2
fi

export ROS_LOCALHOST_ONLY=1
log_root="$root/.build-all/replay-logs"
mkdir -p -- "$log_root"
export ROS_LOG_DIR="$log_root"

command_line=(ros2 run orbvi_4p_driver orbvi_4p_driver_node --ros-args
  -p transport.mode:=replay
  -p time.selection_policy:=auto_device_or_host
  -p "transport.replay_path:=$stream"
  -p "transport.replay_chunk_delay_ms:=$chunk_delay_ms"
  -p "time.calibration_samples:=$calibration_samples")

echo "OFFLINE ONLY: file replay is not USB or live-board evidence"
if ((dry_run)); then
  printf 'Command:'
  printf ' %q' "${command_line[@]}"
  printf '\n'
  exit 0
fi
exec "${command_line[@]}"
