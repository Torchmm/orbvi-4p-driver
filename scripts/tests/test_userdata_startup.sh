#!/usr/bin/env bash
set -euo pipefail

root=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
startup=$root/board/service/userdata-startup.sh
scratch=$(mktemp -d)
trap 'rm -rf "$scratch"' EXIT

make_fixture() {
  local name=$1
  local base=$scratch/$name/base
  local gadget=$scratch/$name/gadget
  mkdir -p "$base/service" "$base/uvc-profile-state" "$base/logs" \
    "$base/releases/r2" "$base/releases/r8" \
    "$gadget/functions/uvc.fisheye/streaming/uncompressed"
  for release in r2 r8; do
    printf '#!/bin/sh\nexit 0\n' >"$base/releases/$release/orbvi-usb-service"
    printf '#!/bin/sh\nexit 0\n' >"$base/releases/$release/orbvi-usb-producer"
    chmod +x "$base/releases/$release/orbvi-usb-service" \
      "$base/releases/$release/orbvi-usb-producer"
  done
  printf '#!/bin/sh\nexit 0\n' >"$base/releases/r8/orbvi-raw8-uvc-gadget"
  chmod +x "$base/releases/r8/orbvi-raw8-uvc-gadget"
  printf '%s\n' "$base/releases/r2" >"$base/uvc-profile-state/release.path"
  printf '%s\n' x5us-bulk >"$base/uvc-profile-state/producer.image-transport"
  printf '%s\n' raw8 >"$base/uvc-profile-state/mode"
  printf '%s\n' "$base/releases/r8" >"$base/service/raw8.release.path"
  printf '%s\n' "$base/releases/r8" >"$base/service/release.path"
  printf '%s\n' raw8-uvc >"$base/service/producer.image-transport"
  for tool in orbvi-raw8-uvc-profile orbvi-raw8-uvc-ctl orbvi-usb-service-ctl orbvi-time-ctl; do
    cat >"$base/service/$tool" <<EOF
#!/bin/sh
printf '%s %s\\n' '$tool' "\$*" >>'$base/calls.log'
exit 0
EOF
    chmod +x "$base/service/$tool"
  done
  printf '%s\n%s\n' "$base" "$gadget"
}

mapfile -t fixture < <(make_fixture enabled_cold)
base=${fixture[0]}; gadget=${fixture[1]}
: >"$base/service/raw8.autostart.enabled"
ORBVI_USB_BASE=$base ORBVI_USB_GADGET_ROOT=$gadget "$startup"
grep -Fx 'orbvi-raw8-uvc-profile apply APPROVE-USB-REENUMERATION' "$base/calls.log"
[[ $(<"$base/service/release.path") == "$base/releases/r2" ]]
[[ $(<"$base/service/producer.image-transport") == x5us-bulk ]]

mapfile -t fixture < <(make_fixture enabled_idempotent)
base=${fixture[0]}; gadget=${fixture[1]}
: >"$base/service/raw8.autostart.enabled"
mkdir -p "$gadget/functions/uvc.fisheye/streaming/uncompressed/r8/2560x1089"
ORBVI_USB_BASE=$base ORBVI_USB_GADGET_ROOT=$gadget "$startup"
grep -Fx 'orbvi-raw8-uvc-ctl start' "$base/calls.log"
grep -Fx 'orbvi-usb-service-ctl start' "$base/calls.log"
[[ $(<"$base/service/release.path") == "$base/releases/r8" ]]
[[ $(<"$base/service/producer.image-transport") == raw8-uvc ]]

mapfile -t fixture < <(make_fixture disabled_cold)
base=${fixture[0]}; gadget=${fixture[1]}
ORBVI_USB_BASE=$base ORBVI_USB_GADGET_ROOT=$gadget "$startup"
grep -Fx 'orbvi-usb-service-ctl start' "$base/calls.log"
[[ $(<"$base/service/release.path") == "$base/releases/r2" ]]
[[ $(<"$base/service/producer.image-transport") == x5us-bulk ]]
[[ $(<"$base/uvc-profile-state/mode") == legacy ]]

mapfile -t fixture < <(make_fixture explicit_time)
base=${fixture[0]}; gadget=${fixture[1]}
: >"$base/service/external-time.autostart.enabled"
ORBVI_USB_BASE=$base ORBVI_USB_GADGET_ROOT=$gadget "$startup"
grep -Fx 'orbvi-time-ctl start' "$base/calls.log"
[[ $(head -n 1 "$base/calls.log") == 'orbvi-time-ctl start' ]]

echo 'PASS: userdata startup RAW8/legacy reconciliation'
