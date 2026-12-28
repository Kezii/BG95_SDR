#!/usr/bin/env python3
"""mk_smem_demo.py — build a fake SMEM image with a valid IQRN ring header.

Used by `run_sim.sh --smem-demo`.  The QEMU `mdm9205-a7` board has plain DDR
at physical 0x81e52000, so loading this blob at that address gives the A7's
SMEM VA window a *real* ring header to read.  It is a stand-in for the DSP
producer (issue #26), not the producer: nothing advances `head` after boot,
so the consumer drains exactly `--head` bytes once.

Layout (sdr_tools/smem_ring.py, the single ring definition):
    header  12 x u32 LE at SMEM+0x25d10
    data    `size` bytes at SMEM+0x25d10+0x100, mask-indexed by `size`

The data is a byte ramp (i & 0xff) starting at `tail`, so the expected
checksum of the first `head` bytes is `4 * sum(range(256))` = 0x1fe00 for a
1024-byte run with head=0x400.
"""
from __future__ import annotations

import argparse
import struct

RING_OFF = 0x25D10
DATA_OFF = 0x100
MAGIC = 0x4E524951  # 'IQRN'
VERSION = 1
FMT_16SC = 1


def build(head: int, size: int, seq: int, rate_khz: int) -> bytes:
    if size < 0x1000 or (size & (size - 1)):
        raise SystemExit("size must be a power of two >= 0x1000")
    if head > size:
        raise SystemExit("head must not exceed size")
    if RING_OFF + DATA_OFF + size > 0x4C000:
        raise SystemExit("ring does not fit the usable 0x4c000 window")
    blob = bytearray(RING_OFF + DATA_OFF + head)
    fmt = (FMT_16SC << 24) | (0 << 16) | (rate_khz & 0xFFFF)
    struct.pack_into(
        "<12I",
        blob,
        RING_OFF,
        MAGIC,
        VERSION,
        RING_OFF + DATA_OFF,  # base_off = data area SMEM offset
        size,
        head,  # head: bytes published by the (fake) producer
        0,     # tail
        seq,
        fmt,
        0,      # overflow
        head,   # block_bytes
        0,      # crc16
        0,      # reserved
    )
    for i in range(head):
        blob[RING_OFF + DATA_OFF + i] = i & 0xFF
    return bytes(blob)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--head", type=lambda s: int(s, 0), default=0x400)
    ap.add_argument("--size", type=lambda s: int(s, 0), default=0x10000)
    ap.add_argument("--seq", type=int, default=1)
    ap.add_argument("--rate-khz", type=int, default=7680)
    args = ap.parse_args()
    blob = build(args.head, args.size, args.seq, args.rate_khz)
    with open(args.out, "wb") as f:
        f.write(blob)
    print(
        "  blob %d B: ring_off=0x%x head=%d seq=%d expected checksum=0x%x"
        % (len(blob), RING_OFF, args.head, args.seq, 4 * sum(range(256)))
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
