#!/usr/bin/env python3
"""Independent re-check of the generated SVD files (does not trust build_svd.py).

Checks, per file:
  * XML well-formedness
  * every <peripheral> has name/baseAddress/size/description and a
    <addressBlock> that matches the size
  * every <register>: addressOffset + (dim-1)*dimIncrement + size/8 <= block size,
    offset aligned to register width, access in the CMSIS enum, dim>1 implies a
    %s in the name and a dimIncrement
  * no two peripherals overlap (unless `derivedFrom`/alias or same base+size)
  * prints a coverage table (peripherals / registers / fields / documented IRQs)

Exit code 1 on any error.
"""
import glob, os, sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
ACCESS_OK = {"read-only", "write-only", "read-write", "writeOnce", "read-writeOnce"}


def num(el, tag, default=None):
    e = el.find(tag)
    if e is None:
        return default
    return int(e.text, 0)


def check(path, err):
    tree = ET.parse(path)
    dev = tree.getroot()
    periphs = []
    for p in dev.iter("peripheral"):
        name = p.findtext("name")
        base = num(p, "baseAddress")
        size = num(p, "size")
        desc = (p.findtext("description") or "").strip()
        if not name:
            err.append("%s: peripheral without name" % path)
            continue
        if base is None or size is None:
            err.append("%s/%s: missing baseAddress/size" % (path, name))
            continue
        if not desc:
            err.append("%s/%s: empty description" % (path, name))
        ab = p.find("addressBlock")
        if ab is None:
            err.append("%s/%s: no addressBlock" % (path, name))
        else:
            if num(ab, "offset", 0) != 0 or num(ab, "size") != size:
                err.append("%s/%s: addressBlock does not match size 0x%x" % (path, name, size))
        nreg = nfield = 0
        seen = set()
        for r in p.iter("register"):
            rn = r.findtext("name")
            if rn in seen:
                err.append("%s/%s: duplicate register %s" % (path, name, rn))
            seen.add(rn)
            off = num(r, "addressOffset")
            rsize = num(r, "size", 32) or 32
            dim = num(r, "dim", 1)
            inc = num(r, "dimIncrement", 0)
            acc = (r.findtext("access") or "read-write").strip()
            if acc not in ACCESS_OK:
                err.append("%s/%s/%s: bad access %r" % (path, name, rn, acc))
            if dim > 1 and (inc == 0 or "%s" not in (rn or "")):
                err.append("%s/%s/%s: dim without dimIncrement/%%s" % (path, name, rn))
            end = off + (dim - 1) * inc + rsize // 8
            if end > size:
                err.append("%s/%s/%s: ends at 0x%x > block 0x%x"
                           % (path, name, rn, end, size))
            if off % (rsize // 8):
                err.append("%s/%s/%s: offset 0x%x not aligned" % (path, name, rn, off))
            nreg += 1
            nfield += len(list(r.iter("field")))
        nirq = len(list(p.iter("interrupt")))
        periphs.append((name, base, size, nreg, nfield, nirq))
    periphs.sort(key=lambda x: x[1])
    for a, b in zip(periphs, periphs[1:]):
        if b[1] < a[1] + a[2] and not (a[1] == b[1] and a[2] == b[2]):
            err.append("%s: %s overlaps %s" % (path, a[0], b[0]))
    return periphs


def main():
    err = []
    files = sorted(glob.glob(os.path.join(HERE, "*.svd")))
    if not files:
        print("no SVD files found")
        return 1
    for f in files:
        pl = check(f, err)
        nreg = sum(x[3] for x in pl)
        nfld = sum(x[4] for x in pl)
        nirq = sum(x[5] for x in pl)
        print("%-22s %2d peripherals %4d registers %4d fields %3d interrupts"
              % (os.path.basename(f), len(pl), nreg, nfld, nirq))
    if err:
        print("\n%d PROBLEM(S):" % len(err))
        for e in err:
            print("  -", e)
        return 1
    print("\nall SVD files structurally OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
