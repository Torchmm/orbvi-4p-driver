# Experimental high-throughput `x5-data` bridge

This directory contains an **offline-built, not yet deployed** replacement for
the vendor `x5-bulkd`.  It preserves both externally visible contracts:

- the exact FunctionFS interface `ff/58/35`, FS/HS/SS endpoint descriptors,
  SuperSpeed `wMaxPacketSize=1024`, and `bMaxBurst=15`;
- one full-duplex Unix `SOCK_STREAM` client at
  `/run/x5-usb-gadget/bulk.sock`, with an unmodified byte stream in both
  directions.

It does not parse X5US and therefore cannot alter record boundaries, sequence
numbers, timestamps, CRCs, image data, or IMU priority.

## Why this is a candidate bottleneck fix

Static disassembly of the captured vendor binary
`artifacts/vendor_x5_bulkd/x5-bulkd` (SHA256
`08323f7bc65c3a3daaa499f207f438e67b4d520f4639a17571072188e17860bd`)
shows this board-side data path:

1. `recv(..., 65536)` from `bulk.sock` into a 64 KiB buffer;
2. `send(..., MSG_NOSIGNAL)` into an internal Unix `socketpair`;
3. a second worker reads the socketpair into another 64 KiB buffer;
4. one synchronous `write()` of at most 64 KiB to FunctionFS `ep1`.

Thus every byte crosses two userspace buffers and two Unix-socket operations,
and the USB IN endpoint has at most one 64 KiB synchronous request in flight.
The live evidence currently peaks near 110--137 MB/s while the packed four
camera target is about 209 MB/s.  That correlation is evidence of a plausible
bridge bottleneck, not proof of causality.

`x5-bulkd-fast` removes the internal socketpair and its extra copy.  It
coalesces producer stream fragments for up to 1 ms into aligned 1 MiB buffers
and writes those buffers directly to `ep1`.  The reverse, low-volume command
direction remains on an independent worker so an `ep2` read cannot block USB
IN.  Chunk size, socket buffer size, and coalescing latency are runtime
parameters.  The first real trial should compare 256 KiB, 1 MiB, and 2 MiB;
larger is not assumed to be faster on the X5 FunctionFS/DWC3 implementation.

Native FunctionFS AIO was deliberately not made the default in this revision.
Multiple queued endpoint requests may improve throughput further, but support
and completion ordering must first be demonstrated on the exact vendor kernel.
A synchronous large-request bridge is a smaller, reversible first experiment.

## Offline build and verification

```sh
./build-host-tests.sh

CC=/tmp/orbvi-cross-root/usr/bin/aarch64-linux-gnu-gcc-11 \
LD_LIBRARY_PATH=/tmp/orbvi-cross-root/usr/lib/x86_64-linux-gnu \
SYSROOT=/tmp/orbvi-cross-root \
./build-board.sh
```

The host test checks the embedded descriptor layout and sends deterministic
32 MiB streams in both directions (with deliberately fragmented producer
writes on the hot path), then compares every byte.  It is not a USB throughput
result.  The board build only writes
`dist/x5-bulkd-fast`; it never uses ADB and never changes the device.

## Safety boundary for any future board trial

Merely pushing `dist/x5-bulkd-fast` to a new `/userdata` directory is safe and
does not affect the running gadget.  **Starting it cannot be tested in parallel
with the vendor daemon**, because the existing `x5-bulkd` owns `ep0`, `ep1`,
`ep2`, `bulk.sock`, and `bulk.ready`.

The following actions are therefore approval-gated and were not performed:

1. stop the existing `x5-bulkd` process;
2. remove or rename its live `bulk.sock`/`bulk.ready` nodes;
3. open FunctionFS `ep0` from the replacement and write descriptors;
4. stop the replacement and restart the vendor daemon.

Closing the last `ep0` descriptor disables `ffs.x5-data`.  On a bound composite
gadget this can reset or re-enumerate the whole USB device; ADB and UVC may
disconnect even though their processes are not stopped.  No claim of an
ADB-preserving hot swap is made.

A real trial must first stage the exact vendor executable path/arguments and a
board-local watchdog that does not depend on ADB.  The watchdog should impose
a short deadline (for example 120 seconds): unless a post-enumeration commit
sentinel is created, it kills the experimental daemon and restarts the original
daemon with the saved arguments.  If the original daemon cannot re-enable the
function, the documented final recovery is a manual USB replug or board reboot.
No Gadget links, ConfigFS attributes, UDC binding, device tree, ADB process, or
UVC process need to be modified for this experiment.

After explicit approval, invoke the replacement with the same paths as the
vendor process:

```sh
x5-bulkd-fast \
  --mount /dev/usb-ffs/x5-data \
  --socket /run/x5-usb-gadget/bulk.sock \
  --ready /run/x5-usb-gadget/bulk.ready \
  --chunk-bytes 1048576 \
  --socket-buffer-bytes 8388608 \
  --coalesce-ms 1
```

Success requires a real host transport benchmark with zero byte/CRC/sequence
errors, then the camera Producer test.  The purpose-built A/B commands are:

```sh
# Host, started first (vendor baseline and fast candidate use the same command)
orbvi_usb_transport_sink \
  --duration 15 --wait-data 30 \
  --transfers 32 --transfer-size 262144 \
  --block-size 1048576 --verify full --minimum-mbps 220

# Board source; substitute the PID of the bridge under test
orbvi-usb-transport-source \
  --socket /run/x5-usb-gadget/bulk.sock \
  --expected-peer-pid X5_BULKD_PID \
  --duration 15 --block-size 1048576 \
  --connect-timeout-ms 5000 --send-timeout-ms 5000 \
  --minimum-mbps 220
```

See `../../docs/OPERATIONS.md`.  Run the vendor baseline before
an approval-gated switch, then run the candidate inside the rollback watchdog
window.  Require full verification and at least 220 MB/s for both processes;
an offline PASS does not establish USB throughput or make this daemon
production-ready.
