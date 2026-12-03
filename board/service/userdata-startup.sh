#!/bin/sh
# Installed as /userdata/startup.sh only after manual real-USB validation.
# S99auto_startup invokes it after the vendor Gadget/ADB/x5-bulkd startup.
#
# RAW8 is opt-in through raw8.autostart.enabled. Configfs does not survive a
# reboot, so a cold boot must rebuild the reviewed profile. Before doing so we
# restore the saved legacy pointers: orbvi-raw8-uvc-profile will then preserve
# the real r2/vendor rollback target instead of saving r8 as its own baseline.
set -eu

base=${ORBVI_USB_BASE:-/userdata/orbvi-usb}
gadget=${ORBVI_USB_GADGET_ROOT:-/sys/kernel/config/usb_gadget/x5-vision}
service_dir=$base/service
state=$base/uvc-profile-state
logs=$base/logs
log=$logs/startup.log
profile=$service_dir/orbvi-raw8-uvc-profile
uvc_ctl=$service_dir/orbvi-raw8-uvc-ctl
service_ctl=$service_dir/orbvi-usb-service-ctl
enabled=$service_dir/raw8.autostart.enabled
frame=$gadget/functions/uvc.fisheye/streaming/uncompressed/r8/2560x1089
approval=APPROVE-USB-REENUMERATION

mkdir -p "$logs"

say()
{
  echo "$(date -u +%Y-%m-%dT%H:%M:%SZ) $*" >>"$log"
}

write_value()
{
  value=$1
  target=$2
  temporary=$target.tmp.$$
  printf '%s\n' "$value" >"$temporary"
  mv "$temporary" "$target"
}

valid_release()
{
  checked=$1
  case "$checked" in "$base"/releases/*) ;; *) return 1 ;; esac
  [ -x "$checked/orbvi-usb-service" ] &&
    [ -x "$checked/orbvi-usb-producer" ]
}

restore_legacy_pointers()
{
  legacy_release=$(cat "$state/release.path" 2>/dev/null || true)
  legacy_transport=$(cat "$state/producer.image-transport" 2>/dev/null || true)
  valid_release "$legacy_release" || {
    say "invalid or missing legacy release: $legacy_release"
    return 1
  }
  case "$legacy_transport" in x5us-bulk) ;; *)
    say "invalid legacy image transport: $legacy_transport"
    return 1
  esac
  write_value "$legacy_release" "$service_dir/release.path"
  write_value "$legacy_transport" "$service_dir/producer.image-transport"
  say "restored legacy pointers release=$legacy_release transport=$legacy_transport"
}

# Explicit marker opts this installed controller into boot time discipline.
# Default startup continues to observe the existing vendor daemon only.
if [ -e "$service_dir/external-time.autostart.enabled" ]; then
  time_ctl=$service_dir/orbvi-time-ctl
  [ -x "$time_ctl" ] || { say "missing external time controller"; exit 1; }
  # Optional site settings are shell variables in a locally reviewed file.
  if [ -r "$service_dir/external-time.env" ]; then
    set -a
    . "$service_dir/external-time.env"
    set +a
  fi
  "$time_ctl" start >>"$log" 2>&1 || { say "external time startup refused; inspect owners/config"; exit 1; }
fi

[ -x "$service_ctl" ] || {
  say "missing service controller: $service_ctl"
  exit 1
}

if [ -e "$enabled" ]; then
  candidate=$(cat "$service_dir/raw8.release.path" 2>/dev/null || true)
  valid_release "$candidate" && [ -x "$candidate/orbvi-raw8-uvc-gadget" ] || {
    say "invalid RAW8 candidate: $candidate"
    restore_legacy_pointers
    exec "$service_ctl" start
  }
  [ -x "$profile" ] && [ -x "$uvc_ctl" ] || {
    say "RAW8 profile/controller missing; using legacy"
    restore_legacy_pointers
    exec "$service_ctl" start
  }

  if [ -d "$frame" ]; then
    # Idempotent manual invocation in an already configured boot.
    write_value "$candidate" "$service_dir/release.path"
    write_value raw8-uvc "$service_dir/producer.image-transport"
    "$uvc_ctl" start >>"$log" 2>&1
    say "RAW8 profile already present; starting resident service"
    exec "$service_ctl" start
  fi

  restore_legacy_pointers
  say "cold boot detected; scheduling transactional RAW8 profile apply"
  if "$profile" apply "$approval" >>"$log" 2>&1; then
    exit 0
  fi
  say "RAW8 profile apply did not start; falling back to legacy service"
  restore_legacy_pointers
  exec "$service_ctl" start
fi

# Disabling the marker is a deferred, non-disruptive rollback. After the next
# reboot configfs is vendor/legacy again; restore the saved r2 pointers before
# starting the resident service. The current RAW8 session stays untouched.
current_transport=$(cat "$service_dir/producer.image-transport" 2>/dev/null || true)
if [ ! -d "$frame" ] &&
   { [ "$(cat "$state/mode" 2>/dev/null || true)" = raw8 ] ||
     [ "$current_transport" = raw8-uvc ]; }; then
  restore_legacy_pointers
  write_value legacy "$state/mode"
  say "RAW8 autostart disabled; selected legacy boot"
fi
exec "$service_ctl" start
