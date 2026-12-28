"""Extract the modem interrupt name->number table from qdsp6sw_2.elf.

The QuRT/DAL devcfg for the modem PD contains a table of 16-byte entries
    { u32 number; u32 attr; u32 magic(0x800); char *name; }
at 0x801810a0 .. 0x80181a30 (145 entries).  The names are the SoC interrupt
sources seen by the modem (rxfe/decoh/tdec/usb20s/uart0_dm/q6_qtimer/...).

We treat `number` as the GIC SPI id (medium confidence: the numbers line up with
the A7's GIC-400 ID space and with the classic Qualcomm SPI layout, but the
firmware never says so explicitly).

Output: svd/interrupts.csv  (number,attr,name,table_entry)
"""
import csv, os, struct
from mem import Img, ROOT

OUT = os.path.join(ROOT, "svd", "interrupts.csv")
START, END = 0x801810a0, 0x80181a30


def main():
    img = Img("qdsp6sw_2.elf")
    rows = []
    p = START
    while p < END:
        num, attr, magic, namep = struct.unpack("<IIII", img.read(p, 16))
        name = img.cstr(namep, 48)
        if magic != 0x800 or not name:
            break
        rows.append((num, attr, name, "0x%08x" % p))
        p += 16
    with open(OUT, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["number", "attr", "name", "table_entry"])
        w.writerows(rows)
    print("wrote %s (%d entries)" % (OUT, len(rows)))
    print("numbers used: %d..%d" % (rows[0][0], rows[-1][0]))


if __name__ == "__main__":
    main()
