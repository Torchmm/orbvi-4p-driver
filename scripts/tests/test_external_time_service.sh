#!/usr/bin/env bash
set -euo pipefail
root=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
mkdir -p "$root/.build-external-time"
scratch_parent=$(CDPATH= cd -- "$root/.build-external-time" && pwd -P)
scratch=$(mktemp -d "$scratch_parent/service-test.XXXXXX")
cleanup() {
  case "$scratch" in "$scratch_parent"/service-test.*) rm -rf -- "$scratch" ;;
    *) echo 'refusing cleanup outside the named test directory' >&2; return 1 ;;
  esac
}
trap cleanup EXIT
export ORBVI_TIME_STATE=$scratch/state ORBVI_TIME_PROC=$scratch/proc
export ORBVI_TIME_UART=$scratch/ttyS1 ORBVI_TIME_PPS=$scratch/pps1
export ORBVI_TIME_GPS_LINK=$scratch/gps0 ORBVI_TIME_PPS_LINK=$scratch/gpspps0
export ORBVI_TIME_NTPD=$scratch/ntpd
mkdir -p "$ORBVI_TIME_PROC"
touch "$ORBVI_TIME_UART" "$ORBVI_TIME_PPS"
ctl=$root/board/time_sync/orbvi-time-ctl
sh "$ctl" configure
[[ ! -e $ORBVI_TIME_STATE/ntpd.pid ]]
grep -q '127.127.20.0 mode 89' "$ORBVI_TIME_STATE/ntp.conf"
grep -q 'tinker panic 0' "$ORBVI_TIME_STATE/ntp.conf"
[[ $(readlink "$ORBVI_TIME_GPS_LINK") == "$ORBVI_TIME_UART" ]]
# A competing writer blocks start; no daemon, kill or clock command is executed.
mkdir -p "$ORBVI_TIME_PROC/123"
printf 'chronyd\n' >"$ORBVI_TIME_PROC/123/comm"
if sh "$ctl" start >"$scratch/out" 2>&1; then echo 'competing daemon accepted'; exit 1; fi
grep -q 'competing' "$scratch/out"
# Serial aliases must resolve before checking FD owners.
printf 'serial-reader\n' >"$ORBVI_TIME_PROC/123/comm"
mkdir -p "$ORBVI_TIME_PROC/123/fd"
ln -s "$ORBVI_TIME_UART" "$scratch/serial-alias"
ln -s "$ORBVI_TIME_UART" "$ORBVI_TIME_PROC/123/fd/3"
original_uart=$ORBVI_TIME_UART
export ORBVI_TIME_UART=$scratch/serial-alias
if sh "$ctl" start >"$scratch/out" 2>&1; then echo 'aliased UART owner accepted'; exit 1; fi
grep -q 'competing device owner' "$scratch/out"
export ORBVI_TIME_UART=$original_uart
rm "$ORBVI_TIME_PROC/123/fd/3"
# A bound NTP port from an unknown process must also prevent another daemon.
mkdir -p "$ORBVI_TIME_PROC/net"
printf '0: 00000000:007B 00000000:0000 07 0 0 0 0 0 7777\n' >"$ORBVI_TIME_PROC/net/udp"
if sh "$ctl" start >"$scratch/out" 2>&1; then echo 'unknown NTP socket accepted'; exit 1; fi
grep -q 'NTP port' "$scratch/out"
rm "$ORBVI_TIME_PROC/net/udp"
# An existing ntpd using this exact reviewed configuration is reused, never owned.
printf 'ntpd\n' >"$ORBVI_TIME_PROC/123/comm"
printf 'ntpd\0-g\0-c\0%s\0' "$ORBVI_TIME_STATE/ntp.conf" >"$ORBVI_TIME_PROC/123/cmdline"
sh "$ctl" start
[[ ! -e $ORBVI_TIME_STATE/ntpd.pid ]]
sh "$ctl" status | grep -q 'external'
if sh "$ctl" stop >"$scratch/out" 2>&1; then echo 'unowned daemon stop accepted'; exit 1; fi
grep -q 'unowned' "$scratch/out"
# Never overwrite a device alias belonging to another receiver.
rm "$ORBVI_TIME_GPS_LINK"
ln -s "$scratch/other-uart" "$ORBVI_TIME_GPS_LINK"
if sh "$ctl" configure >"$scratch/out" 2>&1; then echo 'conflicting device alias accepted'; exit 1; fi
grep -q 'alias' "$scratch/out"
# Supervisor production defaults and NV12 admission are verified with an inert service.
base=$scratch/base
mkdir -p "$base/service" "$base/releases/test" "$base/service-state"
printf '%s\n' "$base/releases/test" >"$base/service/release.path"
printf 'nv12-bulk\n' >"$base/service/producer.image-transport"
printf '/tmp/custom-pps/assert\n' >"$base/service/producer.time-pps-assert"
printf '.EXT.\n' >"$base/service/producer.time-refid"
printf '#!/bin/sh\nexit 0\n' >"$base/releases/test/orbvi-usb-producer"
cat >"$base/releases/test/orbvi-usb-service" <<EOF
#!/bin/sh
if [ "\$1" = --help ]; then
 echo '--producer-image-transport --producer-time-authority --producer-time-pps-assert --producer-time-refid'
 exit 0
fi
printf '%s\\n' "\$@" >'$scratch/arguments'
touch '$base/service-state/stop.request'
EOF
chmod +x "$base/releases/test/"*
ORBVI_USB_BASE=$base sh "$root/board/service/orbvi-usb-service-supervisor"
grep -Fxq 'nv12-bulk' "$scratch/arguments"
grep -Fxq 'external-pps-uart' "$scratch/arguments"
grep -Fxq '1000000' "$scratch/arguments"
grep -Fxq '/tmp/custom-pps/assert' "$scratch/arguments"
grep -Fxq '.EXT.' "$scratch/arguments"
echo 'PASS: external time configure, competing writer refusal, compatible reuse, unowned stop refusal'
