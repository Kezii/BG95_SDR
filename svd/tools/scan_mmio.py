"""Thumb/ARM MMIO access scanner (linear sweep + tiny constant tracker).

Tracks register constants from movw/movt/mov/add/sub/ldr-literal inside a
basic block and reports load/store effective addresses that resolve to a
constant.  Used to recover peripheral base addresses and register offsets from
Cortex-M / Cortex-A images that ship without symbols.

Usage: python3 scan_mmio.py rpm.elf [--arm] [--min=0x1000] [--cs]
  --cs  aggregate by 4 KiB page (default: list distinct addresses)
"""
import sys, struct, collections
import capstone
from capstone import arm as A
from mem import Img

TRACK_W = {"movw", "mov", "movs", "add", "adds", "sub", "subs"}
BRANCH = {"b", "bl", "bx", "blx", "cbz", "cbnz", "beq", "bne", "bgt", "blt",
          "bge", "ble", "bhi", "bls", "bcs", "bcc", "bmi", "bpl", "bvs", "bvc"}


def scan(name, thumb=True, mins=0x1000, maxs=0xF0000000):
    img = Img(name)
    md = capstone.Cs(capstone.CS_ARCH_ARM,
                     capstone.CS_MODE_THUMB if thumb else capstone.CS_MODE_ARM)
    md.detail = True
    md.skipdata = True
    hits = []
    for base, blob in [(v, img.read(v, e - v)) for v, e, o, m in img.segs if e > v]:
        regs = {}
        for insn in md.disasm(blob, base):
            if insn.id == 0:            # skipdata
                regs.clear()
                continue
            m, ops = insn.mnemonic, insn.operands
            if m in BRANCH:
                regs.clear()
                continue
            try:
                if m in TRACK_W and len(ops) == 2 and ops[0].type == A.ARM_OP_REG and ops[1].type == A.ARM_OP_IMM:
                    regs[ops[0].reg] = ops[1].imm & 0xFFFFFFFF
                    continue
                if m.startswith("movt") and len(ops) == 2 and ops[0].reg in regs:
                    regs[ops[0].reg] = (regs[ops[0].reg] & 0xFFFF) | ((ops[1].imm & 0xFFFF) << 16)
                    continue
                if m in ("add", "adds", "add.w", "sub", "subs", "sub.w") and len(ops) == 3 \
                        and ops[1].type == A.ARM_OP_REG and ops[2].type == A.ARM_OP_IMM and ops[1].reg in regs:
                    s = 1 if m.startswith("add") else -1
                    regs[ops[0].reg] = (regs[ops[1].reg] + s * ops[2].imm) & 0xFFFFFFFF
                    continue
                if m in ("ldr", "ldr.w", "ldrb", "ldrh") and len(ops) == 2 \
                        and ops[1].type == A.ARM_OP_MEM and ops[1].mem.base == A.ARM_REG_PC:
                    ea = (insn.address + 4 + ops[1].mem.disp) & ~1 if thumb else insn.address + 8 + ops[1].mem.disp
                    v = img.tryread(ea & ~3, 4)
                    if v:
                        regs[ops[0].reg] = struct.unpack("<I", v)[0]
                    continue
                if ops and ops[-1].type == A.ARM_OP_MEM:
                    mb, disp = ops[-1].mem.base, ops[-1].mem.disp
                    if mb in regs:
                        ea = (regs[mb] + disp) & 0xFFFFFFFF
                        if mins <= ea < maxs:
                            kind = "R" if m.startswith("ldr") else ("W" if m.startswith("str") else "?")
                            sz = 1 if m.endswith("b") else 2 if m.endswith("h") else 4
                            hits.append((insn.address, ea, sz, kind, m))
            finally:
                # invalidate written registers (except the ones we just set)
                pass
    return hits


def main():
    name = sys.argv[1]
    thumb = "--arm" not in sys.argv
    mins = next((int(a.split("=")[1], 0) for a in sys.argv if a.startswith("--min=")), 0x1000)
    hits = scan(name, thumb, mins)
    if "--cs" in sys.argv:
        c = collections.Counter((ea >> 12 << 12, sz, k) for _, ea, sz, k, m in hits)
        for (pg, sz, k), n in sorted(c.items()):
            print("%08x %s%d x%d" % (pg, k, sz, n))
    else:
        for pc, ea, sz, k, m in hits:
            print("%08x  %s%d  %08x  %s" % (pc, k, sz, ea, m))


if __name__ == "__main__":
    main()
