# Vendor `x5-bulkd` review and optimization evidence

Date: 2026-10-15.  This review is static/offline except for the cited logs.  No
board process, Gadget, UDC, FunctionFS mount, ADB service, or UVC service was
changed while producing it.

## Verified facts

- Captured vendor binary:
  `artifacts/vendor_x5_bulkd/x5-bulkd`, 14,584 bytes, AArch64 ELF, SHA256
  `08323f7bc65c3a3daaa499f207f438e67b4d520f4639a17571072188e17860bd`.
- It imports only libc/pthread-era symbols; it does not use Linux AIO,
  `io_uring`, `splice`, `vmsplice`, `sendfile`, or `writev`.
- Its descriptor blob is at ELF file offset `0x21b8`, length 105.  Its string
  blob is at `0x2228`, length 33.
- The interface is vendor class/subclass/protocol `ff/58/35`, with one bulk IN
  and one bulk OUT endpoint.  At SuperSpeed both endpoints use 1024-byte max
  packets and companion `bMaxBurst=15`.
- Disassembly around `0x401620` allocates two 64 KiB buffers.  At `0x4018f8`
  it calls `recv(..., 65536)` from the accepted producer socket.  It forwards
  through an internal `socketpair`; the worker at `0x401bc0` reads another
  64 KiB buffer and uses a synchronous `write()` to the endpoint.
- Bulk OUT is handled independently, which avoids an OUT read blocking IN.
  The replacement retains that property.
- The shipped script creates `ffs.x5-data`, mounts FunctionFS, starts
  `x5-bulkd`, waits for `bulk.ready`, links the function, then binds the UDC.
  It also starts ADB and UVC as separate functions/processes.
- The replacement AArch64 binary contains byte-for-byte identical descriptor
  and string blobs, verified with `cmp` against those two vendor ELF ranges.

## Live evidence and bounded inference

The real four-camera run in
`artifacts/live_usb_20261015_0915/cam4-urb32-001-host.log` reports active bins
of 109.1 and 113.7 MB/s, with a short 135.2 MB/s bin.  Its board log reports
209,653,252 wire bytes for 30 groups and a producer image queue high-water mark
of 12 groups / 133,693,440 input bytes.  Packing itself measured 263.594 MB/s.

The queue growth proves that this end-to-end run did not sustain the required
roughly 209.65 MB/s wire rate.  Static disassembly proves an avoidable 64 KiB,
extra-copy bridge architecture.  Together they make the bridge a strong
bottleneck candidate.  They do **not** prove it is the only bottleneck, nor do
they prove that a larger synchronous FunctionFS request will exceed 220 MB/s.
Only the real A/B transport benchmark can establish that.

## Implemented candidate

`x5-bulkd-fast`:

- preserves the descriptor and Unix-stream contracts;
- treats all producer bytes as opaque and ordered;
- eliminates the internal socketpair and one 64 KiB userspace copy;
- defaults to an aligned 1 MiB direct FunctionFS IN write with a bounded 1 ms
  coalescing window;
- retains a separate blocking OUT worker;
- exposes chunk/socket-buffer/coalescing parameters and per-session counters;
- removes its socket and ready file on normal exit.

Offline results:

```text
host -Wall -Wextra -Werror -pedantic build       PASS
2 x (32 MiB + 731 byte) full-duplex comparison  PASS
embedded descriptor structural self-test         PASS
fake-FunctionFS ready/socket/TERM cleanup         PASS
ASan + UBSan (LeakSanitizer disabled by sandbox) PASS
AArch64 cross-build                              PASS
AArch64 machine/interpreter check                PASS
vendor/candidate descriptor blob cmp             PASS
```

AArch64 artifact:

```text
board/bridge/dist/x5-bulkd-fast
size       24,456 bytes
Build ID   4a96cf08b0a84c1feffa264fc84dc5e71dd4cacf
SHA256     5efc20cd17364602ed026ecbd4039444ee406d04149431afde0dc63bf0159281
ABI        GLIBC_2.17 and GLIBC_2.34; /lib/ld-linux-aarch64.so.1
```

The lifecycle test used three ordinary files in a new `/tmp` directory as
`ep0/ep1/ep2`: the daemon created `bulk.ready` and `bulk.sock`, accepted a Unix
client, forwarded all 31 test bytes to fake `ep1`, reported one input read and
one endpoint write, then removed both runtime nodes on TERM.  This verifies
userspace lifecycle wiring only; ordinary files cannot emulate FunctionFS USB
request semantics.

## Unverified items

- The candidate has not been executed on the board or against FunctionFS.
- The X5 kernel's maximum useful synchronous request size is unknown.
- Real throughput, CPU consumption, cancellation behavior during USB reset,
  descriptor re-enumeration behavior, and command OUT traffic are unverified.
- A native AIO queue is not enabled; it is a second optimization only if large
  synchronous writes remain below target and the exact kernel passes an AIO
  ordering/error-injection probe.

## Change and rollback boundary

Pushing the binary to a new `/userdata` directory is non-disruptive.  Any
actual start requires the sole current owner of FunctionFS to exit.  Its last
`ep0` close may disable the function and reset the complete composite USB
device, interrupting ADB and UVC.  Therefore a runtime A/B trial requires
explicit approval and a board-local timed rollback watchdog; it cannot rely on
ADB remaining connected.  Rollback is the exact captured vendor executable
with its saved `/proc/<pid>/cmdline`, not a rebuilt approximation.  ConfigFS
links, the UDC, device tree, ADB, and UVC must remain untouched.
