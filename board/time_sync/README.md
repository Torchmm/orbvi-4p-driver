# External PPS/UART board time

These are deployable source files; no command here has been run against a board.
The read-only producer never adjusts time or opens the UART/PPS character device.
An existing compatible ntpd is the sole clock writer and UART/PPS consumer.

Production uses external time while locked and otherwise publishes mapped board
CLOCK_REALTIME acquisition timestamps. Missing external input does not stop
capture/publication; local metadata never asserts external UTC trust. See
[external time behavior](../../docs/EXTERNAL_TIME.md) for the `device_or_board` and opt-in strict policies.

## Explicit board commissioning

Default wiring is `/dev/ttyS1`, 115200 8N1, `/dev/pps1`, and
`/sys/class/pps/pps1/assert`. The NTP NMEA driver uses `/dev/gps0` and
`/dev/gpspps0` aliases. Driver20 mode89 is baud bits80 + RMC1 + ZDA8.
RMC must be enabled (with a valid checksum, active status, UTC date and time);
ZDA alone is insufficient for this implementation's serial freshness evidence.
This is an external calendar authority, not an assertion of GNSS provenance.

1. Inspect existing vendor ntpd command line/config, clock writers, UART owners
   (including gpsd and getty), device aliases, PPS edge polarity and NMEA phase.
2. Install the reviewed release `orbvi-time-ctl` as
   `/userdata/orbvi-usb/service/orbvi-time-ctl`. Set executable permissions.
3. For an existing compatible daemon, set `ORBVI_TIME_CONFIG` to its actual `-c`
   config path (a daemon without `-c` uses `/etc/ntp.conf`). The controller reuses it if its NMEA mode/PPS configuration and
   device aliases match. It also checks canonical UART/PPS FD owners and UDP123 bindings. It refuses other clock writers; it never stops them.
4. Otherwise, explicitly run `orbvi-time-ctl configure` then inspect the generated
   `/run/orbvi-time/ntp.conf`. Run `orbvi-time-ctl start` only when ready to permit
   system clock adjustment, including a large initial step from a wrong epoch.
   `-g` plus `tinker panic 0` permits that initial correction. Do not run another
   time daemon concurrently. No network time fallback is configured.
5. `orbvi-time-ctl status` checks daemon ownership/running state, not UTC lock.
   Inspect `/run/orbvi-time/ntpd.log`, `ntpq -n -c peers -c rv -c cv` and sysfs PPS.
   `orbvi-time-ctl stop` stops only a PID recorded by this controller with matching
   kernel start time and command-line configuration. Existing daemons are unowned.

Paths and baud can be configured through environment variables:
`ORBVI_TIME_UART`, `ORBVI_TIME_PPS`, `ORBVI_TIME_BAUD` (4800, 9600, 19200,
38400, 57600, 115200), `ORBVI_TIME_CONFIG`, `ORBVI_TIME_STATE`,
`ORBVI_TIME_NTPD`, `ORBVI_TIME_REFID` (default GPS), `ORBVI_TIME_GPS_LINK`, and
`ORBVI_TIME_PPS_LINK`. Driver aliases must be the standard paths on the real board;
alternate alias paths are intended for mock tests. Existing aliases are never replaced.
Changing UART/baud in the controller must match the physical serial source.

For cold boot, put the reviewed configuration at a persistent path (for example
`/userdata/orbvi-usb/service/external-time.conf`), and set that path using
`ORBVI_TIME_CONFIG` in `/userdata/orbvi-usb/service/external-time.env`.
The file contains shell variable assignments and is sourced only after explicit
opt-in. Install/review device aliases during board setup. Create
`service/external-time.autostart.enabled` only after commissioning. The checked-in
startup then explicitly invokes the controller before capture; without this marker,
startup continues to use the existing vendor time service. It does not silently
start a second daemon. Stop/remove competing vendor startup by its own documented
administration flow before opting in; this controller never kills it.

## Producer lock and timestamp policy

Producer/resident/supervisor defaults are `external-pps-uart`, with a configurable
1,000,000ns source uncertainty **budget**, not a measured accuracy guarantee.
`--time-capture-uncertainty-ns` / `--producer-time-capture-uncertainty-ns` overrides
it. Trusted GNSS compatibility requires an explicitly supplied nonzero budget;
`simulated-mcu` and `disabled` remain selectable.

Producer `--time-pps-assert PATH` and `--time-refid .GPS.` override the read-only
PPS sysfs path and selected ntpd refid. Resident equivalents have `--producer-`
prefix; supervisor settings are `producer.time-pps-assert`, `producer.time-refid`,
`producer.time-authority`, and `producer.time-capture-uncertainty-ns` files.
Changing the daemon refid must update producer settings too.

Lock requires all of: selected `*` or PPS-selected `o` NMEA127.127.20.0 peer,
nonzero reach, synchronized leap/stratum status, a fresh advancing PPS assertion,
and fresh advancing checksum-valid RMC calendar seconds from ntpq clock variables.
A first sample establishes a baseline. Frozen/missing/invalid serial or PPS evidence
fails closed; the freshness bound is 2.5 seconds. Queries are bounded to 500ms and
are interruptible during shutdown. A daemon omitting `cv` timecode cannot certify
external time and does not unlock publication through host receive time.

Commissioning MUST verify which UTC second the RMC names relative to the PPS edge
(preceding, same, following) and driver polarity/offset settings. Confirm at the
source with oscilloscope/reference measurements; a constant one-second phase error
cannot be proven absent from a selected peer or software freshness test. Confirm
first lock from a wrong epoch, mapping generation change on clock steps, UART-only
loss, PPS-only loss, recovery, and sustained capture. Camera MONOTONIC_RAW and IMU
MONOTONIC capture clocks map onto disciplined REALTIME; bulk images use v2 metadata
and IMU uses v3. Wire layout is unchanged, external source5 requires upgraded readers.

Mock tests never adjust a clock: `scripts/tests/test_external_time_service.sh`,
`scripts/tests/test_userdata_startup.sh`, and `host/tests/native/test_ntpd_native.cmd`.
On Windows Git Bash, set `MSYS=winsymlinks:nativestrict` for real temporary symlinks.
