"""Extract the static peripheral base maps from the BG95 firmware images.

Two independent encodings are known (both are Qualcomm DAL / HWIO tables that
the firmware itself uses at runtime, so they are ground truth for the addresses
this build actually programs):

  1. A7 (apps.elf) and QuRT (qdsp6sw_2.elf): the DAL "BaseMap" property.
     Entries are 5 x u32, stride 0x14:
         { char *name; u32 phys_base; u32 size; u32 fixed_va; u32 sub_region_list; }
     `fixed_va` non-zero means "this region is already mapped at this VA"
     (identity for the A7: VA == PA).  `sub_region_list` is an array of
     3 x u32 { char *name; u32 offset_in_region; u32 size; } terminated by 0.

  2. Hexagon modem PD (qdsp6sw.elf): the HWIO block-address table.
     Entries are 3 x u32, stride 0x0c:
         { char *name; u32 offset; u32 size; }
     The offsets are relative to the MSS_TOP window (the QuRT map gives
     MSS_TOP: phys 0x04000000 -> VA 0xEC000000), so absolute VA = 0xEC000000+off.

Outputs svd/maps.json.  Read-only: nothing under work/extract is modified.
"""
import json, os, struct, sys
from mem import Img, ROOT

OUT = os.path.join(ROOT, "svd", "maps.json")


def is_ascii_name(img, p, minlen=2):
    try:
        s = img.cstr(p, 64)
    except ValueError:
        return None
    if len(s) < minlen or not all(32 <= ord(c) < 127 for c in s):
        return None
    return s


def find_tables(img, stride, count_field=2, min_entries=8, cand_range=(0x80000000, 0xFE000000)):
    """Find maximal runs of {name_ptr, u32, u32, ...} with the given stride."""
    runs = []
    for va, ve, off, mem in img.segs:
        if ve <= va:
            continue
        d = img.read(va, ve - va)
        n = len(d)
        p = 0
        while p + stride <= n:
            q, c = p, 0
            while q + stride <= n:
                nm = struct.unpack_from("<I", d, q)[0]
                b, sz = struct.unpack_from("<II", d, q + 4)
                if cand_range[0] <= nm < cand_range[1] and is_ascii_name(img, nm) \
                        and b < 0x10000000 and 0 < sz < 0x4000000:
                    c += 1
                    q += stride
                else:
                    break
            if c >= min_entries:
                runs.append((va + p, c))
            p += 4
    # keep only maximal runs
    out = []
    for a, c in runs:
        if out and a - out[-1][0] < out[-1][1] * stride and a > out[-1][0]:
            continue
        out.append((a, c))
    return out


def read_subregions(img, p):
    subs = []
    for _ in range(64):
        try:
            nm, off, sz = struct.unpack("<III", img.read(p, 12))
        except ValueError:
            break
        if nm == 0:
            break
        name = is_ascii_name(img, nm)
        if name is None:
            break
        subs.append({"name": name, "offset": off, "size": sz})
        p += 12
    return subs


def dal_basemap(img, table, count):
    regions = []
    p = table
    for _ in range(count):
        nm, phys, size, fixed_va, sub = struct.unpack("<IIIII", img.read(p, 0x14))
        name = is_ascii_name(img, nm) or "?"
        regions.append({
            "name": name,
            "phys_base": phys,
            "size": size,
            "va": fixed_va if fixed_va else phys,
            "identity_mapped": fixed_va == phys and phys != 0,
            "sub_regions": read_subregions(img, sub) if sub else [],
            "table_entry": "0x%08x" % p,
        })
        p += 0x14
    return regions


def hwio_table(img, table, count, add_off=0):
    blocks = []
    p = table
    for _ in range(count):
        nm, off, size = struct.unpack("<III", img.read(p, 12))
        name = is_ascii_name(img, nm) or "?"
        blocks.append({
            "name": name,
            "offset": off,
            "size": size,
            "va": off + add_off,
            "table_entry": "0x%08x" % p,
        })
        p += 12
    return blocks


def main():
    maps = {}

    apps = Img("apps.elf")
    t = find_tables(apps, 0x14, min_entries=8)
    # the A7 BaseMap is the run whose entries carry a sub-region list
    best = [x for x in t if x[1] >= 20]
    maps["a7"] = {
        "image": "apps.elf",
        "table": "0x%08x" % best[0][0],
        "encoding": "DAL BaseMap {name, phys, size, fixed_va, subregions}, stride 0x14",
        "regions": dal_basemap(apps, *best[0]),
    }

    qurt = Img("qdsp6sw_2.elf")
    t2 = [x for x in find_tables(qurt, 0x14, min_entries=8) if x[1] >= 20]
    maps["mss_dal"] = {
        "image": "qdsp6sw_2.elf",
        "table": "0x%08x" % t2[0][0],
        "encoding": "DAL BaseMap (QuRT view), stride 0x14; fixed_va = DSP VA",
        "regions": dal_basemap(qurt, *t2[0]),
    }

    dsp = Img("qdsp6sw.elf")
    t3 = [x for x in find_tables(dsp, 0x0c, min_entries=20) if x[1] >= 20]

    def looks_like_hwio(run):
        """HWIO block tables: SHOUTY block names, no log-descriptor names."""
        p, c = run
        good = 0
        for k in range(c):
            n = is_ascii_name(dsp, struct.unpack("<I", dsp.read(p + 12 * k, 4))[0]) or ""
            if n and n == n.upper() and n.replace("_", "").isalnum() \
                    and "RFLM_" not in n and "WARNING" not in n:
                good += 1
        return good >= 0.9 * c

    t3 = [x for x in t3 if looks_like_hwio(x)]
    # the MSS block table is the one that starts with MSS_APU0132_5
    t3.sort(key=lambda x: -x[1])
    maps["mss_hwio"] = {
        "image": "qdsp6sw.elf",
        "table": "0x%08x" % t3[0][0],
        "encoding": "HWIO block table {name, offset, size}, stride 0x0c; "
                    "offset is relative to MSS_TOP (DSP VA 0xEC000000)",
        "blocks": hwio_table(dsp, t3[0][0], t3[0][1], 0xEC000000),
    }
    # the second longest run is the APSS/QDSS/LPASS/BLSP block table
    maps["mss_hwio_apss"] = {
        "image": "qdsp6sw.elf",
        "table": "0x%08x" % t3[1][0],
        "encoding": "HWIO block table {name, offset, size}, stride 0x0c (APSS view)",
        "blocks": hwio_table(dsp, t3[1][0], t3[1][1]),
    }

    with open(OUT, "w") as f:
        json.dump(maps, f, indent=1)
    print("wrote", OUT)
    for k, v in maps.items():
        key = "regions" if "regions" in v else "blocks"
        print("  %-16s %3d entries  table %s" % (k, len(v[key]), v["table"]))


if __name__ == "__main__":
    main()
