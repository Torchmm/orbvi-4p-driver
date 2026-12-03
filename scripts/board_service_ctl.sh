#!/usr/bin/env bash
set -euo pipefail

script_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
root=$(CDPATH= cd -- "$script_dir/.." && pwd)
local_release="$root/.build-resident-releases/orbvi-usb-resident-control-20261015-r2"
release_id=orbvi-usb-resident-control-20261015-r2
serial=${ORBVI_ADB_SERIAL:-}
command=
lines=100

usage() {
  cat <<'EOF'
Usage: board_service_ctl.sh [--serial SERIAL] [options] COMMAND

Commands:
  deploy            push a new immutable release and service scripts; do not run
  start             manually start the idle resident service (no capture yet)
  stop              stop Producer if active, then stop resident service
  restart           controlled stop/start of the resident service
  status            read service, Producer, Gadget and USB state
  logs              show retained service and current Producer logs
  enable-autostart  install the validated RAW8 cold-boot hook (does not reboot)
  disable-autostart select legacy/r2 on the next reboot (no live disconnect)
  enable-nv12-autostart  boot time + resident IDLE; host START owns NV12/IMU
  disable-nv12-autostart disable future NV12 idle boot (no live stop)

Options:
  --serial SERIAL       ADB serial; auto-select only when exactly one is ready
  --local-release DIR   local immutable release bundle
  --release-id ID       matching board release directory name
  --lines N             log tail length (default 100)

deploy/start/stop/restart/enable/disable change board state. status/logs are
read-only. enable/disable do not immediately change configfs or disconnect USB;
RAW8 enable selects the reviewed profile switch at boot. NV12 enable reuses
the manufacturer USB bridge and boots the resident service IDLE for host START.
EOF
}

while (($#)); do
  case "$1" in
    deploy|start|stop|restart|status|logs|enable-autostart|disable-autostart|enable-nv12-autostart|disable-nv12-autostart)
      [[ -z $command ]] || { echo "only one command is allowed" >&2; exit 2; }
      command=$1; shift ;;
    --serial) [[ $# -ge 2 ]] || exit 2; serial=$2; shift 2 ;;
    --local-release) [[ $# -ge 2 ]] || exit 2; local_release=$2; shift 2 ;;
    --release-id) [[ $# -ge 2 ]] || exit 2; release_id=$2; shift 2 ;;
    --lines) [[ $# -ge 2 ]] || exit 2; lines=$2; shift 2 ;;
    --help|-h) usage; exit 0 ;;
    *) echo "unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done
[[ -n $command ]] || { usage >&2; exit 2; }
[[ $release_id =~ ^[A-Za-z0-9][A-Za-z0-9._-]{0,95}$ ]] || {
  echo "invalid release ID" >&2; exit 2;
}
[[ $lines =~ ^[1-9][0-9]*$ ]] || { echo "invalid --lines" >&2; exit 2; }
if [[ -z $serial ]]; then
  mapfile -t devices < <(adb devices | awk 'NR > 1 && $2 == "device" {print $1}')
  ((${#devices[@]} == 1)) || { echo "expected exactly one ready ADB device" >&2; exit 1; }
  serial=${devices[0]}
fi
adb_cmd=(adb -s "$serial")
[[ $("${adb_cmd[@]}" get-state 2>/dev/null) == device ]] || {
  echo "ADB device is not ready: $serial" >&2; exit 1;
}
remote_release="/userdata/orbvi-usb/releases/$release_id"
remote_ctl=/userdata/orbvi-usb/service/orbvi-usb-service-ctl

case "$command" in
  deploy)
    [[ -f $local_release/SHA256SUMS &&
       -x $local_release/orbvi-usb-service &&
       -x $local_release/orbvi-usb-producer ]] || {
      echo "incomplete local release: $local_release" >&2; exit 1;
    }
    release_state=$("${adb_cmd[@]}" shell \
      "if test -e '$remote_release'; then echo EXISTS; else echo ABSENT; fi" | tr -d '\r')
    if [[ $release_state == EXISTS ]]; then
      echo "refusing to overwrite existing board release: $remote_release" >&2
      exit 1
    fi
    "${adb_cmd[@]}" shell \
      "mkdir -p /userdata/orbvi-usb/releases /userdata/orbvi-usb/service"
    "${adb_cmd[@]}" shell "mkdir '$remote_release'"
    "${adb_cmd[@]}" push "$local_release/." "$remote_release/"
    "${adb_cmd[@]}" push "$root/board/service/orbvi-usb-service-supervisor" /userdata/orbvi-usb/service/
    "${adb_cmd[@]}" push "$root/board/service/orbvi-usb-service-ctl" /userdata/orbvi-usb/service/
    "${adb_cmd[@]}" push "$root/board/service/userdata-startup.sh" /userdata/orbvi-usb/service/
    "${adb_cmd[@]}" shell \
      "chmod 0755 /userdata/orbvi-usb/service/orbvi-usb-service-supervisor /userdata/orbvi-usb/service/orbvi-usb-service-ctl /userdata/orbvi-usb/service/userdata-startup.sh"
    "${adb_cmd[@]}" shell \
      "printf '%s\\n' '$remote_release' > /userdata/orbvi-usb/service/release.path"
    "${adb_cmd[@]}" shell \
      "cd '$remote_release' && sha256sum -c SHA256SUMS"
    echo "DEPLOYED (not started, autostart not enabled): $remote_release"
    ;;
  start|stop|restart|status)
    "${adb_cmd[@]}" shell "'$remote_ctl' '$command'"
    if [[ $command == status ]]; then
      "${adb_cmd[@]}" shell \
        'if test -e /userdata/orbvi-usb/service/raw8.autostart.enabled; then echo raw8_autostart=enabled; else echo raw8_autostart=disabled; fi'
    fi
    ;;
  logs)
    "${adb_cmd[@]}" shell "'$remote_ctl' logs '$lines'"
    ;;
  enable-nv12-autostart)
    boot_stage=/userdata/orbvi-usb/.nv12-autostart-stage
    "${adb_cmd[@]}" shell "mkdir -p '$boot_stage'"
    # Vendor adb supports its normal PTY shell; upload scripts rather than
    # sending an stdin heredoc or asking for an unsupported shell -T mode.
    for payload in orbvi-nv12-autostart-ctl orbvi-nv12-startup.sh orbvi-usb-service-supervisor orbvi-usb-service-ctl; do
      "${adb_cmd[@]}" push "$root/board/service/$payload" "$boot_stage/"
    done
    "${adb_cmd[@]}" push "$root/board/time_sync/orbvi-time-ctl" "$boot_stage/"
    "${adb_cmd[@]}" shell "ORBVI_USB_BOOT_STAGE='$boot_stage' sh '$boot_stage/orbvi-nv12-autostart-ctl' enable"
    ;;
  disable-nv12-autostart)
    "${adb_cmd[@]}" shell "'/userdata/orbvi-usb/service/orbvi-nv12-autostart-ctl' disable"
    ;;
  enable-autostart)
    startup_source="$root/board/service/userdata-startup.sh"
    startup_hash=$(sha256sum "$startup_source" | awk '{print $1}')
    "${adb_cmd[@]}" push "$startup_source" \
      /userdata/orbvi-usb/service/userdata-startup.sh.new
    "${adb_cmd[@]}" shell '
      source_new=/userdata/orbvi-usb/service/userdata-startup.sh.new
      source=/userdata/orbvi-usb/service/userdata-startup.sh
      target=/userdata/startup.sh
      marker=/userdata/orbvi-usb/service/raw8.autostart.enabled
      state=/userdata/orbvi-usb/uvc-profile-state
      expected_hash='"$startup_hash"'
      test -x /userdata/orbvi-usb/service/orbvi-usb-service-ctl || exit 1
      test -x /userdata/orbvi-usb/service/orbvi-raw8-uvc-profile || exit 1
      test -x /userdata/orbvi-usb/service/orbvi-raw8-uvc-ctl || exit 1
      test "$(cat "$state/mode" 2>/dev/null)" = raw8 || {
        echo refusing-autostart-before-live-RAW8-validation >&2
        exit 1
      }
      candidate=$(cat /userdata/orbvi-usb/service/raw8.release.path) || exit 1
      active=$(cat /userdata/orbvi-usb/service/release.path) || exit 1
      test "$candidate" = "$active" || {
        echo refusing-autostart-release-mismatch >&2
        exit 1
      }
      actual_hash=$(sha256sum "$source_new" | awk "{print \$1}") || exit 1
      test "$actual_hash" = "$expected_hash" || {
        echo startup-upload-hash-mismatch >&2
        exit 1
      }
      if test -e "$target"; then
        if ! cmp -s "$source_new" "$target"; then
          old_hash=$(sha256sum "$target" | awk "{print \$1}") || exit 1
          test "$old_hash" = 37aad5c69a3bf26fc87d042feb69624cabadbd3f3f44f75d7aad7c547902394e || {
            echo refusing-to-overwrite-unrecognized-/userdata/startup.sh >&2
            exit 1
          }
          backup=/userdata/startup.sh.pre-r8.6
          if test -e "$backup"; then
            cmp -s "$target" "$backup" || {
              echo existing-startup-backup-mismatch >&2
              exit 1
            }
          else
            cp -p "$target" "$backup" || exit 1
          fi
        fi
      fi
      chmod 0755 "$source_new"
      mv "$source_new" "$source"
      cp "$source" "$target" || exit 1
      chmod 0755 "$target"
      : >"$marker"
      sync
      echo RAW8_AUTOSTART_ENABLED_no_reboot_performed
    '
    ;;
  disable-autostart)
    "${adb_cmd[@]}" shell '
      source=/userdata/orbvi-usb/service/userdata-startup.sh
      target=/userdata/startup.sh
      marker=/userdata/orbvi-usb/service/raw8.autostart.enabled
      test -e "$target" && cmp -s "$source" "$target" || {
        echo managed-autostart-hook-not-installed >&2
        exit 1
      }
      rm -f "$marker"
      sync
      echo RAW8_AUTOSTART_DISABLED_legacy-selected-on-next-reboot
    '
    ;;
esac
