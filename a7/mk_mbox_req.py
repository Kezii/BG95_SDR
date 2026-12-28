#!/usr/bin/env python3
"""mk_mbox_req.py — build one synthetic D7RQ request block for the sim.

Used by `run_sim.sh --mbox-demo`.  The QEMU `mdm9205-a7` board has plain DDR at
physical 0x81E88000 (SMEM+0x36000), so loading this 0x100-byte block there lets
the A7's mailbox responder — which reads it through the SMEM VA window — see a
real request.  Contract: `custom_firmware/docs/repl_demo.md` §2/§3.

  request   SMEM+0x36000  PA 0x81E88000  magic "D7RQ"
  response  SMEM+0x36100  PA 0x81E88100  (written by the A7, zero here)

The block is a stand-in for the DSP producer, not the producer: nothing sends a
second request, so the A7 answers exactly once.
"""
from __future__ import annotations

import argparse
import struct

REQ_OFF = 0x36000
REQ_MAGIC = 0x51523744  # 'D7RQ' little-endian
VERSION = 1
DATA_LEN = 64

OP_PING = 1
OP_INFO = 2
OP_TIME = 3
OP_COUNTER = 4
OP_ECHO = 5
OP_PMIC = 6

OP_NAMES = {
    OP_PING: "PING",
    OP_INFO: "INFO",
    OP_TIME: "TIME",
    OP_COUNTER: "COUNTER",
    OP_ECHO: "ECHO",
    OP_PMIC: "PMIC",
}


def build(op: int, seq: int = 1, arg0: int = 0, arg1: int = 0,
          payload: bytes = b"") -> bytes:
    if op not in OP_NAMES:
        raise SystemExit(f"unknown op {op} (1..6)")
    if len(payload) > DATA_LEN:
        raise SystemExit(f"payload {len(payload)} > {DATA_LEN}")
    # 0x100-byte block: header + data, everything else zero.
    block = bytearray(0x100)
    struct.pack_into(
        "<10I",  # magic, version, seq, ack, op, status, arg0, arg1, len (+ pad)
        block,
        0,
        REQ_MAGIC,
        VERSION,
        seq,
        0,          # ack: nothing processed yet
        op,
        0,          # status: producer leaves it 0
        arg0,
        arg1,
        len(payload),
        0,
    )
    block[0x24:0x24 + len(payload)] = payload
    return bytes(block)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--op", type=int, default=OP_PING)
    ap.add_argument("--seq", type=int, default=1)
    ap.add_argument("--arg0", type=lambda s: int(s, 0), default=0)
    ap.add_argument("--arg1", type=lambda s: int(s, 0), default=0)
    ap.add_argument("--payload", default="")
    args = ap.parse_args()

    payload = args.payload.encode()
    if args.op == OP_ECHO and not payload:
        payload = b"hello-a7"
    block = build(args.op, args.seq, args.arg0, args.arg1, payload)
    with open(args.out, "wb") as f:
        f.write(block)
    print(
        "  request op=%d(%s) seq=%d len=%d payload=%r @ SMEM+0x%x (PA 0x%x)"
        % (args.op, OP_NAMES[args.op], args.seq, len(payload), payload,
           REQ_OFF, 0x81E52000 + REQ_OFF)
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
