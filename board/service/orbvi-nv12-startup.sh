#!/bin/sh
# S99auto_startup runs this after the manufacturer's S92 USB Bulk/ADB bridge.
# This hook uses that bridge as-is; no configfs changes or USB reenumeration.
set -eu
base=${ORBVI_USB_BASE:-/userdata/orbvi-usb}
service_dir=$base/service
log=$base/logs/nv12-startup.log
[ -e "$service_dir/nv12.autostart.enabled" ] || exit 0
mkdir -p "$base/logs"
say() { echo "$(date -u +%Y-%m-%dT%H:%M:%SZ) $*" >>"$log"; }

if [ "$(cat "$service_dir/producer.image-transport" 2>/dev/null)" != nv12-bulk ] ||
   [ "$(cat "$service_dir/producer.trigger-frequency-hz" 2>/dev/null)" != 10 ]; then
  say 'NV12 startup refused: require nv12-bulk and 10 Hz'
  exit 1
fi

start_time() (
  # Site settings are locally reviewed shell assignments. Keep them isolated
  # from the USB service and preserve any existing persistent configuration.
  if [ -r "$service_dir/external-time.env" ]; then
    set -a
    . "$service_dir/external-time.env"
    set +a
  fi
  proc=${ORBVI_TIME_PROC:-/proc}
  for item in "$proc"/[0-9]*; do
    [ -r "$item/comm" ] || continue
    if [ "$(cat "$item/comm")" = ntpd ]; then
      say "reusing existing ntpd pid=${item##*/}; time trust remains the Producer observer's decision"
      return 0
    fi
  done
  time_ctl=$service_dir/orbvi-time-ctl
  [ -x "$time_ctl" ] || { say 'external time controller missing'; return 1; }
  : "${ORBVI_TIME_STATE:=/run/orbvi-time}"
  : "${ORBVI_TIME_CONFIG:=$base/time/ntp.conf}"
  : "${ORBVI_TIME_UART:=/dev/ttyS1}"
  : "${ORBVI_TIME_PPS:=/dev/pps1}"
  : "${ORBVI_TIME_BAUD:=115200}"
  export ORBVI_TIME_STATE ORBVI_TIME_CONFIG ORBVI_TIME_UART ORBVI_TIME_PPS ORBVI_TIME_BAUD
  if [ ! -e "$ORBVI_TIME_CONFIG" ]; then
    mkdir -p "$(dirname "$ORBVI_TIME_CONFIG")" || return 1
    "$time_ctl" configure >>"$log" 2>&1 || return 1
  fi
  # The controller checks competing clock writers, device owners, and UDP123.
  # No PPS/RMC lock wait: the host may START capture with the board clock.
  "$time_ctl" start >>"$log" 2>&1
)
if start_time; then
  say 'time service initialization finished; external lock is not assumed'
else
  say 'external time initialization failed/refused; continuing with board-clock timestamps'
fi
[ -x "$service_dir/orbvi-usb-service-ctl" ] || { say 'USB service controller missing'; exit 1; }
say 'starting resident service IDLE; only host START acquires/sends four-camera NV12 10 Hz and IMU'
if "$service_dir/orbvi-usb-service-ctl" start >>"$log" 2>&1; then
  exit 0
fi
say 'USB service startup failed; inspect service.log'
exit 1
