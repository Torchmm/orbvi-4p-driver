#!/usr/bin/env bash
set -euo pipefail
root=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
mkdir -p "$root/.build-nv12-startup"
scratch_parent=$(CDPATH= cd -- "$root/.build-nv12-startup" && pwd -P)
scratch=$(mktemp -d "$scratch_parent/test.XXXXXX")
cleanup() {
  case "$scratch" in "$scratch_parent"/test.*) rm -rf -- "$scratch" ;;
    *) echo 'refusing cleanup outside fixture root' >&2; return 1 ;;
  esac
}
trap cleanup EXIT
fail() { echo "FAIL: $*" >&2; exit 1; }
selected=${1:-all}
want() { [[ $selected == all || $selected == "$1" ]]; }
supervisor=$root/board/service/orbvi-usb-service-supervisor
startup=$root/board/service/orbvi-nv12-startup.sh
installer=$root/board/service/orbvi-nv12-autostart-ctl
make_base() {
  base=$scratch/$1
  mkdir -p "$base/service" "$base/service-state" "$base/releases/test" "$base/proc"
  printf '%s\n' "$base/releases/test" >"$base/service/release.path"
  printf '#!/bin/sh\nexit 0\n' >"$base/releases/test/orbvi-usb-producer"
  cat >"$base/releases/test/orbvi-usb-service" <<EOF
#!/bin/sh
if [ "\$1" = --help ]; then
  echo '--producer-image-transport --producer-trigger-frequency-hz --producer-time-authority'
  exit 0
fi
printf '%s\\n' "\$@" >'$base/arguments'
touch '$base/service-state/stop.request'
EOF
  chmod +x "$base/releases/test/"*
}
if want supervisor; then
  make_base supervisor
  ORBVI_USB_BASE=$base sh "$supervisor"
  if grep -Fxq -- '--capture-mode' "$base/arguments"; then fail 'unsupported capture flag forwarded'; fi
  grep -Fxq 'external-pps-uart' "$base/arguments" || fail 'external time observer not enabled'
  rm "$base/service-state/stop.request"
  printf 'nv12-bulk\n' >"$base/service/producer.image-transport"
  ORBVI_USB_BASE=$base sh "$supervisor"
  grep -Fxq 'nv12-bulk' "$base/arguments" || fail 'NV12 transport not forwarded'
  echo 'PASS: supervisor preserves host-controlled interface and NV12 settings'
fi
if want boot; then
  [[ -f $startup ]] || fail 'NV12 idle boot hook missing'
  make_base boot
  export ORBVI_USB_BASE=$base ORBVI_TIME_PROC=$base/proc
  printf 'nv12-bulk\n' >"$base/service/producer.image-transport"
  printf '10\n' >"$base/service/producer.trigger-frequency-hz"
  for tool in orbvi-time-ctl orbvi-usb-service-ctl; do
    cat >"$base/service/$tool" <<EOF
#!/bin/sh
printf '%s %s\\n' '$tool' "\$*" >>'$base/calls'
printf '%s|%s|%s|%s\\n' "\${ORBVI_TIME_CONFIG:-}" "\${ORBVI_TIME_UART:-}" "\${ORBVI_TIME_PPS:-}" "\${ORBVI_TIME_BAUD:-}" >>'$base/environment'
[ '$tool' != orbvi-time-ctl ] || [ ! -e '$base/time-fail' ]
EOF
    chmod +x "$base/service/$tool"
  done
  sh "$startup"
  [[ ! -e $base/calls ]] || fail 'disabled boot hook started service'
  : >"$base/service/nv12.autostart.enabled"
  mkdir -p "$base/proc/522"
  printf 'ntpd\n' >"$base/proc/522/comm"
  : >"$base/time-fail"
  sh "$startup"
  [[ $(cat "$base/calls") == 'orbvi-usb-service-ctl start' ]] || fail 'existing ntpd was reconfigured'
  grep -q 'existing ntpd.*522' "$base/logs/nv12-startup.log"
  rm "$base/proc/522/comm" "$base/calls"
  sh "$startup"
  grep -Fxq 'orbvi-time-ctl configure' "$base/calls"
  grep -Fxq 'orbvi-usb-service-ctl start' "$base/calls" || fail 'time failure prevented idle service startup'
  grep -q 'board.clock' "$base/logs/nv12-startup.log"
  grep -Fq "$base/time/ntp.conf|/dev/ttyS1|/dev/pps1|115200" "$base/environment"
  rm "$base/time-fail" "$base/calls"
  sh "$startup"
  [[ $(cat "$base/calls") == $'orbvi-time-ctl configure\norbvi-time-ctl start\norbvi-usb-service-ctl start' ]] || fail 'time startup order incorrect'
  mkdir -p "$base/time"
  touch "$base/time/ntp.conf"
  rm "$base/calls"
  sh "$startup"
  [[ $(cat "$base/calls") == $'orbvi-time-ctl start\norbvi-usb-service-ctl start' ]] || fail 'existing persistent config overwritten'
  printf 'ORBVI_TIME_CONFIG=%q\nORBVI_TIME_BAUD=9600\n' "$base/site.conf" >"$base/service/external-time.env"
  touch "$base/site.conf"
  rm "$base/calls"
  sh "$startup"
  grep -Fq "$base/site.conf|/dev/ttyS1|/dev/pps1|9600" "$base/environment"
  grep -q 'IDLE.*host START' "$base/logs/nv12-startup.log" || fail 'boot log does not explain host capture ownership'
  echo 'PASS: NV12 idle boot reuses ntpd and starts service through missing time input/failure'
fi
if want install; then
  [[ -f $installer ]] || fail 'NV12 idle autostart installer missing'
  make_base install
  export ORBVI_USB_BASE=$base ORBVI_USB_STARTUP=$base/startup.sh
  cp "$startup" "$base/service/orbvi-nv12-startup.sh"
  cp "$installer" "$base/service/orbvi-nv12-autostart-ctl"
  cp "$supervisor" "$base/service/orbvi-usb-service-supervisor"
  printf '#!/bin/sh\nexit 0\n' >"$base/service/orbvi-usb-service-ctl"
  chmod +x "$base/service/orbvi-usb-service-ctl"
  cat >"$ORBVI_USB_STARTUP" <<'EOF'
#!/bin/sh
# S99 invokes this after the manufacturer's S92 USB Bulk/ADB startup.
# Camera ownership now belongs only to the current Jetson run_usb_ros.sh.
# Do not start the retired RAW8/JPEG service or reconfigure the USB gadget.
exit 0
EOF
  cp "$ORBVI_USB_STARTUP" "$base/original"
  sh "$installer" enable
  cmp -s "$base/original" "$ORBVI_USB_STARTUP.pre-nv12" || fail 'startup backup not preserved'
  cmp -s "$startup" "$ORBVI_USB_STARTUP" || fail 'hook not installed'
  [[ ! -e $base/service/service.capture-mode ]] || fail 'installer configured autonomous capture'
  [[ $(cat "$base/service/producer.image-transport") == nv12-bulk ]]
  [[ $(cat "$base/service/producer.trigger-frequency-hz") == 10 ]]
  [[ -e $base/service/nv12.autostart.enabled ]]
  [[ ! -e $base/arguments ]] || fail 'enabling started live service'
  sh "$installer" enable
  sh "$installer" disable
  [[ ! -e $base/service/nv12.autostart.enabled ]]
  cmp -s "$startup" "$ORBVI_USB_STARTUP" || fail 'disable changed installed hook'
  [[ ! -e $base/arguments ]] || fail 'disable interrupted live service'
  printf '#!/bin/sh\necho custom\nexit 0\n' >"$ORBVI_USB_STARTUP"
  cp "$ORBVI_USB_STARTUP" "$base/custom"
  printf 'x5us-bulk\n' >"$base/service/producer.image-transport"
  if sh "$installer" enable >"$base/refusal" 2>&1; then fail 'custom startup overwritten'; fi
  cmp -s "$base/custom" "$ORBVI_USB_STARTUP"
  [[ $(cat "$base/service/producer.image-transport") == x5us-bulk ]] || fail 'refusal changed transport configuration'
  grep -q 'unrecognized' "$base/refusal"
  # Upgrading a previously installed hook compares against the old installed
  # source before replacing it, and never replaces the benign original backup.
  stage=$base/.nv12-autostart-stage
  mkdir -p "$stage"
  for payload in orbvi-nv12-startup.sh orbvi-nv12-autostart-ctl orbvi-usb-service-supervisor orbvi-usb-service-ctl; do
    cp "$base/service/$payload" "$stage/$payload"
  done
  cp "$base/service/orbvi-nv12-startup.sh" "$ORBVI_USB_STARTUP"
  printf '\n# next managed version\n' >>"$stage/orbvi-nv12-startup.sh"
  ORBVI_USB_BOOT_STAGE=$stage sh "$installer" enable
  cmp -s "$stage/orbvi-nv12-startup.sh" "$ORBVI_USB_STARTUP" || fail 'old managed startup did not upgrade'
  cmp -s "$stage/orbvi-nv12-startup.sh" "$base/service/orbvi-nv12-startup.sh" || fail 'installed managed source not upgraded'
  cmp -s "$base/original" "$ORBVI_USB_STARTUP.pre-nv12" || fail 'upgrade changed original startup backup'
  printf '\n# user modification\n' >>"$ORBVI_USB_STARTUP"
  cp "$ORBVI_USB_STARTUP" "$base/modified"
  printf '\n# future managed version\n' >>"$stage/orbvi-nv12-startup.sh"
  if ORBVI_USB_BOOT_STAGE=$stage sh "$installer" enable >"$base/refusal" 2>&1; then fail 'modified managed hook accepted'; fi
  cmp -s "$base/modified" "$ORBVI_USB_STARTUP" || fail 'modified managed hook overwritten'
  cmp -s "$base/original" "$ORBVI_USB_STARTUP.pre-nv12"
  sh "$installer" disable
  cp "$base/original" "$ORBVI_USB_STARTUP"
  sed -i 's/--producer-image-transport //' "$base/releases/test/orbvi-usb-service"
  if sh "$installer" enable >"$base/refusal" 2>&1; then fail 'unsupported NV12 autostart accepted'; fi
  [[ ! -e $base/service/nv12.autostart.enabled ]]
  echo 'PASS: reviewed startup install, backup, idempotency, and deferred disable'
fi
if want host; then
  make_base host
  export ADB_TEST_BASE=$base
  mkdir -p "$scratch/bin"
  export ADB_TEST_CALLS=$scratch/adb-calls
  cat >"$scratch/bin/adb" <<'EOF'
#!/usr/bin/env bash
set -euo pipefail
for arg; do [[ $arg != -T ]] || { echo 'vendor adb rejects -T' >&2; exit 1; }; done
printf '%s\n' "$*" >>"$ADB_TEST_CALLS"
[[ $1 != -s ]] || shift 2
case "$1" in
  get-state) echo device;;
  push)
    [[ -f $2 ]] || exit 1
    remote=${3#/userdata/orbvi-usb/}
    [[ $remote != "$3" && $remote != *..* ]] || exit 1
    destination=$ADB_TEST_BASE/$remote
    if [[ $destination == */ ]]; then mkdir -p "$destination"; else mkdir -p "$(dirname "$destination")"; fi
    cp "$2" "$destination"
    ;;
  shell)
    [[ $# == 2 ]] || exit 1
    case "$2" in
      *orbvi-nv12-autostart-ctl*enable*)
        if [[ $2 == *'.nv12-autostart-stage'* ]]; then
          stage=$ADB_TEST_BASE/.nv12-autostart-stage
        else
          stage=$ADB_TEST_BASE/service
        fi
        ORBVI_USB_BASE=$ADB_TEST_BASE ORBVI_USB_STARTUP=$ADB_TEST_BASE/startup.sh ORBVI_USB_BOOT_STAGE=$stage sh "$stage/orbvi-nv12-autostart-ctl" enable
        ;;
      *orbvi-nv12-autostart-ctl*disable*)
        ORBVI_USB_BASE=$ADB_TEST_BASE ORBVI_USB_STARTUP=$ADB_TEST_BASE/startup.sh sh "$ADB_TEST_BASE/service/orbvi-nv12-autostart-ctl" disable
        ;;
      'mkdir -p '*|'chmod 0755 '*) :;;
      *) echo "unexpected test shell command: $2" >&2; exit 1;;
    esac
    ;;
  *) exit 1;;
esac
EOF
  chmod +x "$scratch/bin/adb"
  # Rejected host enable must not replace the shared scripts before admission.
  for payload in orbvi-usb-service-ctl orbvi-usb-service-supervisor orbvi-nv12-startup.sh orbvi-nv12-autostart-ctl; do
    printf '#!/bin/sh\n# old shared %s\nexit 0\n' "$payload" >"$base/service/$payload"
    cp "$base/service/$payload" "$base/$payload.before"
    chmod +x "$base/service/$payload"
  done
  printf '#!/bin/sh\necho custom\nexit 0\n' >"$base/startup.sh"
  if PATH="$scratch/bin:$PATH" bash "$root/scripts/board_service_ctl.sh" --serial fixture enable-nv12-autostart >"$base/refusal" 2>&1; then fail 'custom host startup accepted'; fi
  for payload in orbvi-usb-service-ctl orbvi-usb-service-supervisor orbvi-nv12-startup.sh orbvi-nv12-autostart-ctl; do
    cmp -s "$base/service/$payload" "$base/$payload.before" || fail "rejected custom enable changed shared $payload"
  done
  printf '#!/bin/sh\nexit 0\n' >"$base/startup.sh"
  touch "$base/service/raw8.autostart.enabled"
  if PATH="$scratch/bin:$PATH" bash "$root/scripts/board_service_ctl.sh" --serial fixture enable-nv12-autostart >"$base/refusal" 2>&1; then fail 'RAW8 host startup accepted'; fi
  for payload in orbvi-usb-service-ctl orbvi-usb-service-supervisor orbvi-nv12-startup.sh orbvi-nv12-autostart-ctl; do
    cmp -s "$base/service/$payload" "$base/$payload.before" || fail "rejected RAW8 enable changed shared $payload"
  done
  rm "$base/service/raw8.autostart.enabled"
  PATH="$scratch/bin:$PATH" bash "$root/scripts/board_service_ctl.sh" --serial fixture enable-nv12-autostart
  grep -q 'push .*orbvi-nv12-startup.sh ' "$ADB_TEST_CALLS"
  grep -q 'push .*orbvi-time-ctl ' "$ADB_TEST_CALLS"
  grep -q 'shell .*orbvi-nv12-autostart-ctl.*enable' "$ADB_TEST_CALLS"
  if awk '/push / && $NF !~ /\/\.nv12-autostart-stage\// { bad = 1 } END {exit !bad}' "$ADB_TEST_CALLS"; then fail 'enable uploaded outside staging directory'; fi
  : >"$ADB_TEST_CALLS"
  PATH="$scratch/bin:$PATH" bash "$root/scripts/board_service_ctl.sh" --serial fixture disable-nv12-autostart
  if grep -q 'push ' "$ADB_TEST_CALLS"; then fail 'disable uploaded shared scripts'; fi
  grep -q 'shell .*orbvi-nv12-autostart-ctl.*disable' "$ADB_TEST_CALLS"
  echo 'PASS: host NV12 boot commands use push plus normal vendor-compatible adb shell'
fi
if want status; then
  make_base status
  set +e
  ORBVI_USB_BASE=$base sh "$root/board/service/orbvi-usb-service-ctl" status >"$base/status"
  rc=$?
  set -e
  [[ $rc == 3 ]]
  grep -Fxq 'nv12_autostart=disabled' "$base/status"
  touch "$base/service/nv12.autostart.enabled"
  ORBVI_USB_BASE=$base sh "$root/board/service/orbvi-usb-service-ctl" status >"$base/status" || [[ $? == 3 ]]
  grep -Fxq 'nv12_autostart=enabled' "$base/status"
  echo 'PASS: service status reports future NV12 idle boot mode'
fi
