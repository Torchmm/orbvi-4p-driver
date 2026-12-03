#!/usr/bin/env python3
"""One-shot Unix-stream sink for non-USB board smoke tests.

The sink deliberately does not understand X5US.  It exists only to exercise
the producer's real camera/IIO/serializer path without connecting to the
single-client x5-bulkd socket or touching the USB gadget.
"""

import argparse
import os
import socket
import stat
import sys
import time


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--socket", required=True)
    parser.add_argument(
        "--output",
        help="optional new file for the exact byte stream; existing files are refused",
    )
    parser.add_argument("--accept-timeout", type=float, default=15.0)
    parser.add_argument("--read-timeout", type=float, default=15.0)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.accept_timeout <= 0 or args.read_timeout <= 0:
        raise SystemExit("timeouts must be positive")
    if os.path.lexists(args.socket):
        raise SystemExit(f"refusing to replace existing path: {args.socket}")

    listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    bound_inode = None
    try:
        listener.bind(args.socket)
        os.chmod(args.socket, 0o600)
        bound_inode = os.lstat(args.socket).st_ino
        listener.listen(1)
        listener.settimeout(args.accept_timeout)
        print(f"READY socket={args.socket}", flush=True)
        connection, _ = listener.accept()
        total = 0
        chunks = 0
        started = time.monotonic()
        output = open(args.output, "xb", buffering=0) if args.output else None
        with connection, output if output is not None else _NullOutput():
            connection.settimeout(args.read_timeout)
            while True:
                block = connection.recv(1024 * 1024)
                if not block:
                    break
                if output is not None:
                    output.write(block)
                total += len(block)
                chunks += 1
        elapsed = time.monotonic() - started
        rate = total / elapsed / 1_000_000 if elapsed > 0 else 0.0
        print(
            f"EOF bytes={total} chunks={chunks} elapsed_s={elapsed:.6f} "
            f"sink_MBps={rate:.3f}",
            flush=True,
        )
        return 0
    except (OSError, socket.timeout) as error:
        print(f"fake sink failed: {error}", file=sys.stderr, flush=True)
        return 1
    finally:
        listener.close()
        try:
            status = os.lstat(args.socket)
            if bound_inode is not None and stat.S_ISSOCK(status.st_mode) and status.st_ino == bound_inode:
                os.unlink(args.socket)
        except FileNotFoundError:
            pass


class _NullOutput:
    def __enter__(self):
        return self

    def __exit__(self, _type, _value, _traceback):
        return False


if __name__ == "__main__":
    raise SystemExit(main())
