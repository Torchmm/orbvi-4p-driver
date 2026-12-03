# RAW8 UVC daemon

This daemon is the userspace half of the scheme-book RAW8 UVC path. It uses
the official `uvc-gadget` v0.3.0 library sources, listens on
`/run/x5-usb-gadget/raw8.sock`, validates complete 5,575,680-byte ORBVI frames,
and queues them to the UVC V4L2 output device.

Build input is pinned to official commit
`3f2a557dc7f036349644e4885c5d8a2450cce2dd`:

```bash
git clone --depth 1 --branch v0.3.0 \
  https://gitlab.freedesktop.org/camera/uvc-gadget.git /tmp/uvc-gadget-v0.3.0
UVC_GADGET_ROOT=/tmp/uvc-gadget-v0.3.0 \
  CC=aarch64-linux-gnu-gcc CXX=aarch64-linux-gnu-g++ \
  ./board/uvc/build-board.sh
```

Do not start this daemon against the current MJPEG descriptor. Changing the
live UVC descriptor or replacing the vendor daemon disconnects/re-enumerates
USB and requires the documented approval and rollback procedure.

`orbvi-raw8-uvc-supervisor` and `orbvi-raw8-uvc-ctl` provide restart-safe daemon
ownership after deployment. `orbvi-raw8-uvc-profile` is the transactional
descriptor switch. Its `plan`, `status` and `logs` commands are read-only;
`apply` and `rollback` require the exact `APPROVE-USB-REENUMERATION` token and
run detached because the operation temporarily disconnects the ADB transport.
The switch preserves the legacy MJPEG descriptor and the ADB/Bulk functions;
automatic rollback restores the vendor UVC daemon and `x5us-bulk` mode.

After live RAW8 validation, `board/service/userdata-startup.sh` may be installed
with `scripts/board_service_ctl.sh enable-autostart`. At cold boot it restores
the saved legacy pointers before scheduling the transactional apply, so a
failure still returns to the real r2/vendor baseline. `disable-autostart`
selects that legacy baseline on the next reboot without changing the current
USB session.
