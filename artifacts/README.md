# External test artifacts

Large real-device captures and run logs are intentionally not stored in Git.
The build and unit tests do not require them. Tests that depend on an absent
capture are omitted or skipped.

To run the optional real-payload regression tests, restore the files at these
paths and verify their SHA-256 digests before building:

| Path | Bytes | SHA-256 |
| --- | ---: | --- |
| `board_smoke_20261014/real-smoke-raw16-v2.x5us` | 11,179,769 | `8bc758144817a7266b266fdd04d2ace0ac434ee1f4ad06f13ba03b067ce10041` |
| `board_packed_cam0_20261014/cam0-packed-60-ram.x5us` | 105,339,396 | `3514804e18e3731bee923584e0dedcb34abad46f238efc3ee322a15a1001ac43` |
| `board_packed_cam4_20261014/cam4-packed-20.x5us` | 140,058,638 | `f2f57332b34e67c770ee7e13b8c0b1bcf23535c21cc0cacd124801a3c62fca64` |

These files contain real sensor payloads but are offline evidence. Their
presence does not by itself prove live USB throughput or hardware acceptance.

