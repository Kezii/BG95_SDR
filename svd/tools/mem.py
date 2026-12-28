"""Read memory by vaddr from ELF images in work/extract/ (read-only)."""
import os, struct
from elftools.elf.elffile import ELFFile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
EXTRACT = os.path.join(ROOT, "work", "extract")


class Img:
    def __init__(self, name):
        self.name = name
        self.path = os.path.join(EXTRACT, name)
        self.f = open(self.path, "rb")
        self.elf = ELFFile(self.f)
        self.segs = []
        for p in self.elf.iter_segments():
            # Qualcomm MBN ELFs use PT_DYNAMIC for their load segments
            if p["p_type"] not in ("PT_LOAD", "PT_DYNAMIC"):
                continue
            if p["p_vaddr"] == 0:
                continue
            self.segs.append((p["p_vaddr"], p["p_vaddr"] + p["p_filesz"],
                              p["p_offset"], p["p_memsz"]))

    def read(self, vaddr, n):
        for va, ve, off, mem in self.segs:
            if va <= vaddr and vaddr + n <= ve:
                self.f.seek(off + (vaddr - va))
                return self.f.read(n)
        raise ValueError("0x%x+0x%x not in %s" % (vaddr, n, self.name))

    def tryread(self, vaddr, n):
        try:
            return self.read(vaddr, n)
        except ValueError:
            return None

    def u32(self, vaddr):
        return struct.unpack("<I", self.read(vaddr, 4))[0]

    def cstr(self, vaddr, maxlen=256):
        out = b""
        for i in range(maxlen):
            b = self.tryread(vaddr + i, 1)
            if not b or b == b"\x00":
                break
            out += b
        return out.decode("latin1")


def hexdump(img, vaddr, n, base=None):
    base = vaddr if base is None else base
    data = img.read(vaddr, n)
    for i in range(0, n, 16):
        chunk = data[i:i + 16]
        hx = " ".join("%02x" % b for b in chunk)
        asc = "".join(chr(b) if 32 <= b < 127 else "." for b in chunk)
        print("%08x  %-47s  %s" % (vaddr + i, hx, asc))
