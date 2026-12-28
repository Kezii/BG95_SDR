#!/usr/bin/env python3
"""
mkimage.py -- turn a linked ELF32 into a vendor-style MBN for the BG95-M3.

  python3 mkimage.py --elf apps.elf --out out/apps.mbn --machine arm \
      --image-base 0x81300000 --entry auto --sign none

The input Rust ELF keeps its own section headers; they are dropped.  Only
PT_LOAD segments are packaged, in PHDR order.  The output is rebuilt from the
segments, not patched in place, so it is reproducible: the same input bytes and
the same options give the same output bytes (checked by --selftest).

--sign none        unsigned dev image: hash table + a zero 0x30-byte cert slot
--sign stock-cert  keep the X.509 chain of a stock image (layout fidelity, not
                   a fresh signature: we do not hold the signing key)

The manifest (`<out-stem>.manifest.json`) records every segment, its SHA-384,
the file offset, the entry, the flags and the output SHA-256.

No flashing, no device access.
"""

from __future__ import annotations

import argparse
import json
import shutil
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import mbn  # noqa: E402
import validate  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
VENDOR = ROOT / "BG95M3LAR02A04_01.003.01.003" / "update"


def parse_hex(value: str) -> int:
    return int(value, 0)


def parse_patches(items: list[str] | None) -> list[tuple[int, bytes]]:
    out = []
    for item in items or []:
        if "=" not in item:
            raise SystemExit(f"--patch needs ADDR=HEXBYTES, got {item!r}")
        addr, data = item.split("=", 1)
        out.append((parse_hex(addr), bytes.fromhex(data)))
    return out


def machine_from_elf(elf: mbn.Elf32) -> str:
    for name, spec in mbn.MACHINES.items():
        if spec.e_machine == elf.e_machine:
            return name
    raise SystemExit(f"cannot infer machine from e_machine={elf.e_machine}")


def manifest_path(out: Path) -> Path:
    return out.with_suffix(".manifest.json")


def _load_xbl_sec_segment(raw: bytes, label: str) -> mbn.Segment:
    """Load an XBL_SEC (0x05000005 @ 0x08600000) segment from either:
    - a standalone extracted `xbl_sec.bin` (inner ELF32 with entry 0x08603000),
    - a Firehose/EDL ELF carrying a `0x05000000` PT_LOAD segment, or
    - a raw `sbl.bin` / `sbl1.mbn` (0x2800 header + ELF#1 + inner XBL_SEC ELF).
    """
    # 1. Outer ELF at offset 0 (e.g. prog_firehose_nand_mdm9x05.elf or standalone xbl_sec.bin)
    if raw[:4] == mbn.ELF_MAGIC:
        ref_elf = mbn.Elf32.parse(raw, label)
        matches = [s for s in ref_elf.segments if (s.flags & 0x07000000) == 0x05000000]
        if matches:
            return matches[0]
        # Standalone extracted inner XBL_SEC ELF (entry 0x08603000, ARM)
        if ref_elf.e_machine == mbn.EM_ARM and any(s.vaddr == 0x08603000 for s in ref_elf.loads()):
            return mbn.Segment(
                p_type=mbn.PT_LOAD,
                offset=0,
                vaddr=0x08600000,
                paddr=0x08600000,
                filesz=len(raw),
                memsz=len(raw),
                flags=0x05000005,
                align=0x1000,
                data=raw,
            )

    # 2. sbl1.mbn / sbl.bin (0x2800 prefix + ELF#1 with relative-offset XBL_SEC)
    sbl_off = 0x2800
    if len(raw) > sbl_off + 52 and raw[sbl_off : sbl_off + 4] == mbn.ELF_MAGIC:
        import struct

        e_phoff = struct.unpack_from("<I", raw, sbl_off + 28)[0]
        e_phentsize, e_phnum = struct.unpack_from("<HH", raw, sbl_off + 42)
        if e_phentsize == 32 and sbl_off + e_phoff + e_phnum * 32 <= len(raw):
            for i in range(e_phnum):
                p = struct.unpack_from("<8I", raw, sbl_off + e_phoff + i * 32)
                if p[0] == mbn.PT_LOAD and (p[6] & 0x07000000) == 0x05000000 and p[4] >= 0x4000:
                    guess = sbl_off + p[1]
                    for delta in (0, 0x24):
                        start = guess + delta
                        if start + p[4] <= len(raw) and raw[start : start + 4] == mbn.ELF_MAGIC:
                            inner = raw[start : start + p[4]]
                            return mbn.Segment(
                                p_type=mbn.PT_LOAD,
                                offset=0,
                                vaddr=0x08600000,
                                paddr=0x08600000,
                                filesz=len(inner),
                                memsz=len(inner),
                                flags=0x05000005,
                                align=0x1000,
                                data=inner,
                            )

    raise mbn.BuildError(f"no XBL_SEC (0x05000000) segment or standalone xbl_sec.bin found in {label}")


def build_and_write(
    elf_path: str,
    out_path: str,
    *,
    machine: str,
    image_base: int | None,
    entry: int | None,
    flags: int | None,
    sign: str,
    template_path: str | None = None,
    cert_from_path: str | None = None,
    rebase: bool = False,
    patches: list[tuple[int, bytes]] | None = None,
    image_id: int | None = None,
    info_vaddr: int | None = None,
    keep_high_flags: bool | None = None,
    normalized_elf: bool = False,
    xbl_sec_from: str | None = None,
    quiet: bool = False,
) -> mbn.BuildResult:
    elf = mbn.Elf32.read(elf_path)
    if machine in (None, "auto"):
        machine = machine_from_elf(elf)
    template = mbn.read_mbn(template_path) if template_path else None
    cert_from = mbn.read_mbn(cert_from_path) if cert_from_path else None
    xbl_sec_seg = None
    if xbl_sec_from:
        raw_xbl_src = Path(xbl_sec_from).read_bytes()
        xbl_sec_seg = _load_xbl_sec_segment(raw_xbl_src, xbl_sec_from)
    result = mbn.build_mbn(
        elf,
        machine=machine,
        image_base=image_base,
        entry=entry,
        flags=flags,
        sign=sign,
        template=template,
        cert_from=cert_from,
        rebase=rebase,
        patches=patches or [],
        image_id=image_id,
        info_vaddr=info_vaddr,
        keep_high_flags=keep_high_flags,
        normalized_elf=normalized_elf,
        xbl_sec_seg=xbl_sec_seg,
    )
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_bytes(result.data)
    man = manifest_path(out)
    man.write_text(json.dumps(result.manifest, indent=2) + "\n")
    if not quiet:
        m = result.manifest
        loads = [s for s in m["segments"] if s["type"] == 1]
        limit = int(m["partition_size"], 16)
        pct = 100.0 * m["size"] / limit if limit else 0
        print(
            f"{out}: {m['size']} B ({pct:.1f}% of {m['partition']} "
            f"{limit} B), {len(loads)} LOAD segments, "
            f"entry {m['entry']}, flags {m['e_flags']}, sign={m['sign']}"
        )
        if m["source_normalized"]:
            print(
                "  note: --normalized-elf: input had the normalizer's p_type=2; "
                "output segments are p_type=1 (PT_LOAD)"
            )
        if m["ignored_segments"]:
            kinds = ", ".join(
                f"ph[{s['phdr']}] type {s['type']} @ {s['vaddr']}"
                for s in m["ignored_segments"]
            )
            print(f"  note: dropped non-PT_LOAD headers: {kinds}")
        print(f"  manifest: {man}")
    return result


# --------------------------------------------------------------------------
# selftest
# --------------------------------------------------------------------------


def _first_diff(a: bytes, b: bytes) -> list[int]:
    return [i for i in range(min(len(a), len(b))) if a[i] != b[i]]


def _diff_summary(src: bytes, out: bytes, limit: int = 8) -> str:
    if src == out:
        return "byte-identical"
    if len(src) != len(out):
        return f"length differs: source {len(src)}, rebuild {len(out)}"
    diffs = _first_diff(src, out)
    head = ", ".join(f"0x{i:x}" for i in diffs[:limit])
    more = "" if len(diffs) <= limit else f" ... (+{len(diffs) - limit})"
    return f"{len(diffs)} differing bytes at {head}{more}"


def _selftest_one(name: str, machine: str, outdir: Path) -> tuple[bool, list[str]]:
    src_path, is_vendor = _selftest_source(name)
    log: list[str] = []
    if src_path is None:
        return False, [f"stock/local image missing: {VENDOR / name}"]
    stock = mbn.read_mbn(src_path)
    rel = src_path.relative_to(ROOT) if src_path.is_relative_to(ROOT) else src_path
    mode_tag = "vendor-signed" if is_vendor else "offline-packaged"
    log.append(
        f"source {rel} [{mode_tag}] ({len(stock.data)} B, "
        f"{len(stock.elf.segments)} PHDRs)"
    )
    log.append(
        f"  table: {len(stock.slots)} slots x 0x30, "
        f"cert blob {len(stock.cert_blob)} B, "
        f"ph[1] filesz 0x{stock.ph1.filesz:x}"
    )
    if not stock.standard_layout:
        return False, log + ["  slot[0] != SHA-384(ph[0] block): non-standard layout"]

    # The rebuild uses the stock file itself as *input ELF* (so the segments
    # are its segments) and as *template* (so the opaque header words and the
    # cert blob are carried).  Offsets, sizes, PHDR flags and every hash are
    # recomputed and checked against the template by build_mbn().
    sign_mode = "stock-cert" if is_vendor else "none"
    try:
        result = mbn.build_mbn(
            stock.elf,
            machine=machine,
            image_base=None,
            entry=stock.elf.e_entry,
            flags=stock.elf.e_flags,
            sign=sign_mode,
            template=stock if is_vendor else None,
        )
    except Exception as exc:  # noqa: BLE001
        return False, log + [f"  rebuild failed: {type(exc).__name__}: {exc}"]

    outdir.mkdir(parents=True, exist_ok=True)
    rebuilt_path = outdir / f"rebuilt_{name}"
    rebuilt_path.write_bytes(result.data)
    manifest_path(rebuilt_path).write_text(json.dumps(result.manifest, indent=2) + "\n")

    ok = True
    if result.data == stock.data:
        log.append(f"  rebuild {len(result.data)} B: byte-identical PASS")
    else:
        ok = False
        log.append(f"  rebuild {len(result.data)} B: DIFFERS -- {_diff_summary(stock.data, result.data)}")

    carried = result.manifest["ph1"]["carried_header_words"]
    log.append(
        "  header: sizes+hash+ids derived; carried opaque words "
        + (", ".join(carried) if carried else "none")
    )

    # independent validator on the rebuilt bytes
    rep = validate.validate_bytes(result.data, str(rebuilt_path), machine=machine)
    log.append(
        f"  validate: {'PASS' if rep.ok else 'FAIL'} "
        f"({sum(1 for c in rep.checks if c.ok)} pass / "
        f"{len(rep.failures)} fail), signature={rep.signature}"
    )
    if not rep.ok:
        ok = False
        for c in rep.failures:
            log.append(f"    FAIL {c.name}: {c.detail}")
    if is_vendor and rep.signature != "valid":
        ok = False
        log.append(f"    signature should verify on an unmodified stock image, got {rep.signature}")

    # idempotency: build the same thing again
    again = mbn.build_mbn(
        stock.elf,
        machine=machine,
        image_base=None,
        entry=stock.elf.e_entry,
        flags=stock.elf.e_flags,
        sign=sign_mode,
        template=stock if is_vendor else None,
    )
    same = again.data == result.data
    log.append(f"  idempotent rebuild: {'PASS' if same else 'FAIL'}")
    ok = ok and same
    return ok, log


def _selftest_source(name: str) -> tuple[Path | None, bool]:
    """Return (path, is_vendor_signed) for selftest.

    Prefers the unmodified vendor MBN under BG95M3LAR02A04_01.003.01.003/update/.
    Falls back to the packaged offline dev MBN in packaging/out/ when the
    vendor bundle is not unpacked next to this folder.
    """
    vendor_p = VENDOR / name
    if vendor_p.is_file():
        return vendor_p, True
    local_p = HERE / "out" / name
    if local_p.is_file():
        return local_p, False
    return None, False


def _selftest_unsigned(machine: str, outdir: Path, log: list[str]) -> bool:
    """A fresh, unsigned image from a stock (or local packaged) image's segments.

    Proves the new-image path (no stock template): derived header, zero cert
    slot, low-3-bit segment flags, validator PASS.
    """
    name = "apps.mbn" if machine == "arm" else "qdsp6sw.mbn"
    src, _ = _selftest_source(name)
    if src is None:
        log.append(f"  source image missing for {name}")
        return False
    stock = mbn.read_mbn(src)
    base = {"arm": 0x81300000, "hexagon": 0x80000000}[machine]
    try:
        res = mbn.build_mbn(
            stock.elf,
            machine=machine,
            image_base=base,
            entry=stock.elf.e_entry,
            sign="none",
            keep_high_flags=False,
        )
    except Exception as exc:  # noqa: BLE001
        log.append(f"  unsigned build failed: {type(exc).__name__}: {exc}")
        return False
    p = outdir / f"unsigned_{name}"
    p.write_bytes(res.data)
    manifest_path(p).write_text(json.dumps(res.manifest, indent=2) + "\n")
    rep = validate.validate_bytes(res.data, str(p), machine=machine)
    log.append(
        f"  unsigned {name}: {len(res.data)} B, cert slot "
        f"{res.manifest['ph1']['cert_blob_size']} B, validate "
        f"{'PASS' if rep.ok else 'FAIL'}, signature={rep.signature}"
    )
    for c in rep.failures:
        log.append(f"    FAIL {c.name}: {c.detail}")
    return rep.ok


def _selftest_negative(log: list[str]) -> bool:
    """The validator must reject a corrupted hash and an out-of-range entry."""
    src, is_vendor = _selftest_source("apps.mbn")
    if src is None:
        log.append("  source apps.mbn missing")
        return False
    stock = mbn.read_mbn(src)
    res = mbn.build_mbn(
        stock.elf,
        machine="arm",
        entry=stock.elf.e_entry,
        flags=stock.elf.e_flags,
        sign="stock-cert" if is_vendor else "none",
        template=stock if is_vendor else None,
    )
    ok = True

    # (a) flip one byte inside the first non-empty LOAD segment
    bad = bytearray(res.data)
    seg = next(s for s in stock.elf.segments if s.p_type == 1 and s.filesz)
    bad[seg.offset] ^= 0xFF
    rep = validate.validate_bytes(bytes(bad), "<corrupt-segment>", machine="arm")
    caught = any(c.name == "segment-hashes" and not c.ok for c in rep.checks)
    log.append(f"  corrupt segment byte -> validator rejects: {'PASS' if caught else 'FAIL'}")
    ok = ok and caught

    # (b) move the entry outside every segment
    bad = bytearray(res.data)
    bad[24:28] = (0).to_bytes(4, "little")  # e_entry
    rep = validate.validate_bytes(bytes(bad), "<bad-entry>", machine="arm")
    caught = any(c.name == "entry-in-load" and not c.ok for c in rep.checks)
    log.append(f"  entry=0 -> validator rejects: {'PASS' if caught else 'FAIL'}")
    ok = ok and caught

    # (c) break the self-describing ph[0]
    bad = bytearray(res.data)
    bad[0x34:0x38] = (1).to_bytes(4, "little")  # ph[0].p_type = PT_LOAD
    rep = validate.validate_bytes(bytes(bad), "<bad-ph0>", machine="arm")
    # a bad ph[0] may be caught by the parser or by the dedicated check
    caught = any(c.name == "ph0-self-describing" and not c.ok for c in rep.checks)
    caught = caught or any(not c.ok for c in rep.checks)
    log.append(f"  ph[0] p_type!=0 -> validator rejects: {'PASS' if caught else 'FAIL'}")
    ok = ok and caught
    return ok


def selftest(outdir: Path | None = None) -> int:
    outdir = outdir or (HERE / "out" / "selftest")
    if outdir.exists():
        shutil.rmtree(outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    print("=" * 78)
    print("W5 packaging selftest -- stock MBN round-trip")
    print("=" * 78)
    print(
        "Stock images are the vendor files, not work/extract/*.mbn:\n"
        "  work/extract/apps.mbn and work/extract/qdsp6sw.mbn are directories\n"
        "  produced by work/tools/mbn_extract.py (normalized ELF + per-segment\n"
        "  blobs).  The byte comparison must use the unmodified vendor files in\n"
        "  BG95M3LAR02A04_01.003.01.003/update/.\n"
    )
    all_ok = True
    for name, machine in (("apps.mbn", "arm"), ("qdsp6sw.mbn", "hexagon")):
        print(f"[{machine}] {name}")
        ok, log = _selftest_one(name, machine, outdir)
        for line in log:
            print("  " + line)
        print(f"  => {'PASS' if ok else 'FAIL'}\n")
        all_ok = all_ok and ok

    print("[unsigned] fresh dev image from the stock segments (not written to NAND)")
    log: list[str] = []
    ok = _selftest_unsigned("arm", outdir, log) and _selftest_unsigned(
        "hexagon", outdir, log
    )
    for line in log:
        print("  " + line)
    print(f"  => {'PASS' if ok else 'FAIL'}\n")
    all_ok = all_ok and ok

    print("[negative] validator must reject broken images")
    log = []
    ok = _selftest_negative(log)
    for line in log:
        print("  " + line)
    print(f"  => {'PASS' if ok else 'FAIL'}\n")
    all_ok = all_ok and ok

    print(f"artifacts: {outdir.relative_to(HERE) if outdir.is_relative_to(HERE) else outdir}")
    print("=" * 78)
    print("SELFTEST: " + ("PASS" if all_ok else "FAIL"))
    print("=" * 78)
    return 0 if all_ok else 1


# --------------------------------------------------------------------------


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description="package an ELF32 into a BG95-M3 vendor-style MBN"
    )
    ap.add_argument("--elf", help="input ELF32 (Rust output or a stock .mbn)")
    ap.add_argument("--out", help="output .mbn path")
    ap.add_argument("--machine", default="auto", choices=["auto", "arm", "hexagon"])
    ap.add_argument("--image-base", default=None, help="expected load base (hex)")
    ap.add_argument("--entry", default="auto", help="entry VA (hex) or 'auto'")
    ap.add_argument("--flags", default=None, help="e_flags override (hex)")
    ap.add_argument("--sign", default="none", choices=["none", "stock-cert"])
    ap.add_argument("--template", default=None, help="stock .mbn for opaque header words/flags")
    ap.add_argument("--cert-from", default=None, help="stock .mbn to take the cert blob from")
    ap.add_argument("--rebase", action="store_true", help="shift VMAs to --image-base")
    ap.add_argument("--patch", action="append", metavar="ADDR=HEX", help="patch bytes at a VA")
    ap.add_argument("--image-id", default=None, type=lambda v: int(v, 0))
    ap.add_argument("--info-vaddr", default=None, help="ph[1] p_vaddr (hex, default 0)")
    ap.add_argument("--xbl-sec", default=None, help="reference firehose/sbl1 ELF to copy XBL_SEC (0x05000005) segment from")
    ap.add_argument("--keep-flags", dest="keep_flags", action="store_true", default=None)
    ap.add_argument("--drop-flags", dest="keep_flags", action="store_false")
    ap.add_argument(
        "--normalized-elf",
        action="store_true",
        help="accept a work/tools/normalize_elf.py input (all p_type=2) and "
        "re-emit the vendor p_type=1; never used by build.sh",
    )
    ap.add_argument("--selftest", action="store_true", help="run the stock round-trip")
    ap.add_argument("--selftest-dir", default=None)
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args(argv)

    if args.selftest:
        return selftest(Path(args.selftest_dir) if args.selftest_dir else None)
    if not args.elf or not args.out:
        ap.error("--elf and --out are required unless --selftest is used")

    try:
        build_and_write(
            args.elf,
            args.out,
            machine=args.machine,
            image_base=parse_hex(args.image_base) if args.image_base else None,
            entry=parse_hex(args.entry) if args.entry not in (None, "auto") else None,
            flags=parse_hex(args.flags) if args.flags else None,
            sign=args.sign,
            template_path=args.template,
            cert_from_path=args.cert_from,
            rebase=args.rebase,
            patches=parse_patches(args.patch),
            image_id=args.image_id,
            info_vaddr=parse_hex(args.info_vaddr) if args.info_vaddr else None,
            keep_high_flags=args.keep_flags,
            normalized_elf=args.normalized_elf,
            xbl_sec_from=args.xbl_sec,
            quiet=args.quiet,
        )
    except (mbn.BuildError, mbn.ElfError, OSError) as exc:
        print(f"mkimage: error: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
