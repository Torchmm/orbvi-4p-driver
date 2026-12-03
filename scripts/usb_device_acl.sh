#!/usr/bin/env bash
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: usb_device_acl.sh grant|revoke|status [VID:PID]

Grant, revoke, or inspect one temporary per-user ACL on the currently
enumerated ORBVI USB device node. The script requires exactly one matching
VID:PID and revalidates its sysfs bus/device mapping. It does not install a
udev rule and does not change the device, driver, interface, Gadget, or USB
configuration. Re-enumeration automatically discards the ACL because it
creates a new device node.
EOF
}

if [[ $# -lt 1 || $# -gt 2 ]]; then
  usage >&2
  exit 2
fi

action=$1
vid_pid=${2:-3652:1056}
case "$action" in
  grant|revoke|status) ;;
  -h|--help)
    usage
    exit 0
    ;;
  *)
    usage >&2
    exit 2
    ;;
esac

if [[ ! $vid_pid =~ ^[[:xdigit:]]{4}:[[:xdigit:]]{4}$ ]]; then
  echo "invalid VID:PID: $vid_pid" >&2
  exit 2
fi

for command_name in lsusb getfacl; do
  if ! command -v "$command_name" >/dev/null 2>&1; then
    echo "missing required command: $command_name" >&2
    exit 2
  fi
done
if [[ $action != status ]]; then
  for command_name in setfacl sudo; do
    if ! command -v "$command_name" >/dev/null 2>&1; then
      echo "missing required command: $command_name" >&2
      exit 2
    fi
  done
fi

mapfile -t devices < <(lsusb -d "$vid_pid")
if [[ ${#devices[@]} -ne 1 ]]; then
  echo "expected exactly one $vid_pid device, found ${#devices[@]}" >&2
  printf '%s\n' "${devices[@]}" >&2
  exit 1
fi

read -r _ bus _ device_field _ <<<"${devices[0]}"
device=${device_field%:}
if [[ ! $bus =~ ^[0-9]{3}$ || ! $device =~ ^[0-9]{3}$ ]]; then
  echo "could not parse lsusb result: ${devices[0]}" >&2
  exit 1
fi
node="/dev/bus/usb/$bus/$device"
if [[ ! -c $node ]]; then
  echo "resolved path is not a USB character device: $node" >&2
  exit 1
fi

expected_vid=${vid_pid%:*}
expected_pid=${vid_pid#*:}
sysfs_matches=()
for candidate in /sys/bus/usb/devices/*; do
  [[ -r $candidate/busnum && -r $candidate/devnum && \
     -r $candidate/idVendor && -r $candidate/idProduct ]] || continue
  read -r candidate_bus < "$candidate/busnum" || continue
  read -r candidate_device < "$candidate/devnum" || continue
  read -r candidate_vid < "$candidate/idVendor" || continue
  read -r candidate_pid < "$candidate/idProduct" || continue
  if ((candidate_bus == 10#$bus && candidate_device == 10#$device)) && \
      [[ ${candidate_vid,,} == ${expected_vid,,} && \
         ${candidate_pid,,} == ${expected_pid,,} ]]; then
    sysfs_matches+=("$candidate")
  fi
done
if [[ ${#sysfs_matches[@]} -ne 1 ]]; then
  echo "could not uniquely revalidate $node as $vid_pid in sysfs" >&2
  exit 1
fi

if [[ $action == status ]]; then
  echo "node=$node vid_pid=$vid_pid sysfs=${sysfs_matches[0]}"
  getfacl --absolute-names "$node"
  exit 0
fi

login_user=${SUDO_USER:-$(id -un)}
if [[ $login_user == root ]]; then
  echo "run this script as the desktop login user; it invokes sudo only for setfacl" >&2
  exit 2
fi
if [[ $action == grant ]]; then
  echo "warning: this grants $login_user access to the complete composite USB node" >&2
  sudo setfacl -m "u:${login_user}:rw" -- "$node"
  echo "granted user=$login_user node=$node vid_pid=$vid_pid"
  getfacl --absolute-names "$node"
else
  sudo setfacl -x "u:${login_user}" -- "$node"
  echo "revoked user=$login_user node=$node vid_pid=$vid_pid"
fi
