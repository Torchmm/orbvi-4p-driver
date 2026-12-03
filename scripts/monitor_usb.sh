#!/usr/bin/env bash
set -euo pipefail

vid="3652"
pid="1056"
interval="1"
duration="0"
log_dir="./orbvi-usb-monitor-$(date +%Y%m%d-%H%M%S)"

usage() {
  cat <<'EOF'
Usage: monitor_usb.sh [options]
  --vid HEX          vendor id without 0x (default 3652)
  --pid HEX          product id without 0x (default 1056)
  --interval SEC     polling interval (default 1)
  --duration SEC     stop after SEC; 0 means until Ctrl-C
  --log-dir DIR      output directory

This script is read-only. It polls the actual device sysfs speed and records
udev/kernel USB events. It never resets, unbinds, or reconfigures the device.
EOF
}

while (($#)); do
  case "$1" in
    --vid) vid=${2:?missing VID}; shift 2 ;;
    --pid) pid=${2:?missing PID}; shift 2 ;;
    --interval) interval=${2:?missing interval}; shift 2 ;;
    --duration) duration=${2:?missing duration}; shift 2 ;;
    --log-dir) log_dir=${2:?missing log directory}; shift 2 ;;
    --help|-h) usage; exit 0 ;;
    *) echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

if [[ ! $vid =~ ^[0-9A-Fa-f]{4}$ || ! $pid =~ ^[0-9A-Fa-f]{4}$ ]]; then
  echo "VID and PID must each contain exactly four hexadecimal digits" >&2
  exit 2
fi
if [[ ! $interval =~ ^[0-9]+([.][0-9]+)?$ || ! $duration =~ ^[0-9]+$ ]]; then
  echo "interval must be numeric and duration must be an integer" >&2
  exit 2
fi
if [[ $interval =~ ^0+([.]0+)?$ ]]; then
  echo "interval must be greater than zero" >&2
  exit 2
fi

if ! mkdir -p "$log_dir"; then
  echo "cannot create log directory: $log_dir" >&2
  exit 1
fi
samples="$log_dir/samples.csv"
events="$log_dir/events.log"
topology="$log_dir/topology.log"
kernel="$log_dir/kernel.log"

printf '%s\n' 'timestamp,node,busnum,devnum,devpath,speed_mbps,version,authorized' > "$samples"
printf '%s monitor_start vid=%s pid=%s interval=%s duration=%s\n' \
  "$(date --iso-8601=ns)" "$vid" "$pid" "$interval" "$duration" > "$events"
{
  printf '%s initial_lsusb\n' "$(date --iso-8601=ns)"
  lsusb 2>&1 || true
  lsusb -t 2>&1 || true
} > "$topology"

udev_pid=""
journal_pid=""
stopped=0
sleep_pid=""
cleanup() {
  if [[ -n $sleep_pid ]]; then kill "$sleep_pid" 2>/dev/null || true; fi
  if [[ -n $udev_pid ]]; then kill "$udev_pid" 2>/dev/null || true; fi
  if [[ -n $journal_pid ]]; then kill "$journal_pid" 2>/dev/null || true; fi
  if [[ -n $udev_pid ]]; then wait "$udev_pid" 2>/dev/null || true; fi
  if [[ -n $journal_pid ]]; then wait "$journal_pid" 2>/dev/null || true; fi
  printf '%s monitor_stop\n' "$(date --iso-8601=ns)" >> "$events" || true
}
request_stop() {
  stopped=1
  if [[ -n $sleep_pid ]]; then kill "$sleep_pid" 2>/dev/null || true; fi
}
trap request_stop INT TERM
trap cleanup EXIT

if command -v udevadm >/dev/null 2>&1; then
  stdbuf -oL udevadm monitor --kernel --property --subsystem-match=usb \
    >> "$events" 2>&1 &
  udev_pid=$!
fi

if command -v journalctl >/dev/null 2>&1; then
  journalctl -k -f -n 0 -o short-iso --case-sensitive=no \
    --grep='usb|xhci|3652|1056|disconnect|reset|timeout|error' \
    >> "$kernel" 2>&1 &
  journal_pid=$!
fi

find_device() {
  local node node_vid node_pid
  for node in /sys/bus/usb/devices/*; do
    [[ -r "$node/idVendor" && -r "$node/idProduct" ]] || continue
    read -r node_vid < "$node/idVendor" || continue
    read -r node_pid < "$node/idProduct" || continue
    if [[ ${node_vid,,} == ${vid,,} && ${node_pid,,} == ${pid,,} ]]; then
      printf '%s\n' "$node"
      return 0
    fi
  done
  return 1
}

start_ns=$(date +%s%N)
duration_ns=$((duration * 1000000000))
previous=""
while :; do
  if ((stopped)); then break; fi
  now=$(date --iso-8601=ns)
  node=$(find_device 2>/dev/null || true)
  if [[ -n $node ]]; then
    read -r busnum < "$node/busnum" || busnum="?"
    read -r devnum < "$node/devnum" || devnum="?"
    read -r devpath < "$node/devpath" || devpath="?"
    read -r speed < "$node/speed" || speed="?"
    read -r version < "$node/version" || version="?"
    read -r authorized < "$node/authorized" || authorized="?"
    state="attached:${node##*/}:$speed:$version:$authorized"
    printf '%s,%s,%s,%s,%s,%s,%s,%s\n' "$now" "${node##*/}" "$busnum" \
      "$devnum" "$devpath" "$speed" "${version// /}" "$authorized" >> "$samples"
  else
    state="detached"
    printf '%s,,,,,,,\n' "$now" >> "$samples"
  fi

  if [[ $state != "$previous" ]]; then
    printf '%s state=%s\n' "$now" "$state" | tee -a "$events"
    {
      printf '%s state=%s\n' "$now" "$state"
      lsusb 2>&1 || true
      lsusb -t 2>&1 || true
    } >> "$topology"
    previous=$state
  fi

  sleep_for=$interval
  if ((duration > 0)); then
    elapsed_ns=$(($(date +%s%N) - start_ns))
    remaining_ns=$((duration_ns - elapsed_ns))
    if ((remaining_ns <= 0)); then break; fi
    sleep_for=$(awk -v interval="$interval" -v remaining_ns="$remaining_ns" \
      'BEGIN { remaining = remaining_ns / 1000000000; \
                if (interval < remaining) print interval; \
                else printf "%.9f\n", remaining }')
  fi
  sleep "$sleep_for" &
  sleep_pid=$!
  wait "$sleep_pid" 2>/dev/null || true
  sleep_pid=""
done

exit 0
