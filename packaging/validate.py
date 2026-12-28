#!/usr/bin/env python3
"""
validate.py -- check a vendor-style MBN against the SBL1 loader rules.

Exit status is non-zero if any structural check fails.  The checks that matter
(and the reason each exists):

  * ELF32 little-endian, e_type=2, no section headers
  * e_machine / e_flags match the target (40/0x05000002 ARM,
    164/0x67 Hexagon)
  * ph[0] is the self-describing header block (PT_NULL, offset 0,
    p_filesz = 52 + 32*phnum)
  * ph[1] is the metadata block at file 0x1000 and is big enough for the
    MBN header + one 48-byte slot per program header
  * slot[0] = SHA-384(ELF header + PHDR table), slot[1] = zero,
    slot[i] = SHA-384(segment bytes) or zero when the segment is empty
  * entry lies inside an executable PT_LOAD segment
  * PT_LOAD ranges do not overlap and stay inside the file
  * the file ends exactly at the last non-empty segment
  * the image fits the target partition (apps 2240 sectors, qdsp 5888)

The ECDSA-P384 signature over (MBN header || hash table) is verified when the
`cryptography` package is available and the image carries a stock cert blob.
That check is a warning by default (a dev image is unsigned, and a deliberately
patched stock image keeps a stale signature); pass --require-signature to make
it fatal.

No device access.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Sequence

import layout
import mbn
from mbn import MBN_HDR_SIZE, HASH_SIZE, HASH_TABLE_OFF, PT_LOAD, PT_NULL, Segment

EXPECTED = {
    "arm": {"e_machine": 40, "e_flags": 0x05000002, "partition": "apps"},
    "hexagon": {"e_machine": 164, "e_flags": 0x67, "partition": "qdsp"},
}
MACHINE_BY_EM = {40: "arm", 164: "hexagon"}


@dataclass
class Check:
    name: str
    ok: bool
    detail: str = ""
    fatal: bool = True


@dataclass
class Report:
    path: str
    size: int = 0
    machine: str = "?"
    entry: int = 0
    flags: int = 0
    checks: list[Check] = field(default_factory=list)
    segments: list[Segment] = field(default_factory=list)
    signature: str = "not checked"
    mbn: object | None = None

    def add(self, name: str, ok: bool, detail: str = "", fatal: bool = True) -> None:
        self.checks.append(Check(name, ok, detail, fatal))

    @property
    def ok(self) -> bool:
        return all(c.ok for c in self.checks if c.fatal)

    @property
    def failures(self) -> list[Check]:
        return [c for c in self.checks if c.fatal and not c.ok]

    def render(self, verbose: bool = False) -> str:
        lines = []
        head = f"{self.path}  {self.size} B  machine={self.machine}"
        head += f"  flags=0x{self.flags:08x}  entry=0x{self.entry:x}"
        lines.append(head)
        if self.segments:
            lines.append(
                f"  {'ph':>3} {'type':>4} {'perm':>4} {'vaddr':>10} {'memsz':>10} "
                f"{'filesz':>10} {'offset':>10}  sha384"
            )
            for s in self.segments:
                perm = "".join(
                    c if s.flags & bit else "-"
                    for bit, c in ((4, "R"), (2, "W"), (1, "X"))
                )
                note = ""
                if s.index == 0:
                    note = "header block"
                elif s.index == 1:
                    note = "metadata (zero slot)"
                elif s.is_empty:
                    note = "empty"
                elif s.data:
                    note = "ok"
                lines.append(
                    f"  {s.index:3d} {s.p_type:4d} {perm:>4} 0x{s.vaddr:08x} "
                    f"0x{s.memsz:08x} 0x{s.filesz:08x} 0x{s.offset:08x}  {note}"
                )
        fails = 0
        warns = 0
        for c in self.checks:
            if c.ok:
                continue
            if c.fatal:
                fails += 1
                lines.append(f"  FAIL  {c.name}: {c.detail}")
            else:
                warns += 1
                lines.append(f"  warn  {c.name}: {c.detail}")
        if verbose:
            for c in self.checks:
                if c.ok and c.detail:
                    lines.append(f"  ok    {c.name}: {c.detail}")
        passed = sum(1 for c in self.checks if c.ok)
        lines.append(
            f"  checks: {passed} pass, {fails} fail, {warns} warn  "
            f"signature={self.signature}"
        )
        lines.append("  RESULT: " + ("PASS" if self.ok else "FAIL"))
        return "\n".join(lines)


# --------------------------------------------------------------------------
# signature
# --------------------------------------------------------------------------


def _der_len(buf: bytes, off: int) -> int:
    if off + 2 > len(buf) or buf[off] != 0x30:
        raise ValueError("not a DER SEQUENCE")
    first = buf[off + 1]
    if first & 0x80:
        n = first & 0x7F
        return 2 + n + int.from_bytes(buf[off + 2 : off + 2 + n], "big")
    return 2 + first


def verify_signature(m: mbn.MbnFile) -> tuple[str, str]:
    """Verify the stock ECDSA-P384/SHA-384 signature over header+hash table."""
    if not m.cert_blob or not any(m.cert_blob):
        return "none", "no cert blob (unsigned)"
    try:
        from cryptography import x509
        from cryptography.hazmat.primitives import hashes
        from cryptography.hazmat.primitives.asymmetric import ec
    except Exception:
        return "unavailable", "python 'cryptography' not installed"
    blob = m.cert_blob
    try:
        n = _der_len(blob, 0)
        sig = blob[:n]
        certs = []
        i = n
        while i < len(blob):
            if blob[i] == 0x00:  # qdsp6sw has a one-byte pad before the chain
                j = i
                while j < len(blob) and blob[j] == 0x00:
                    j += 1
                if j < len(blob) and blob[j] == 0x30:
                    i = j
                    continue
                break
            ln = _der_len(blob, i)
            certs.append(x509.load_der_x509_certificate(blob[i : i + ln]))
            i += ln
        if not certs:
            return "invalid", "no certificate after the signature"
        ph1 = m.elf.segments[1]
        table_end = ph1.offset + HASH_TABLE_OFF + HASH_SIZE * len(m.elf.segments)
        # the signature covers the MBN info-block header (0xA8) + hash table
        signed = m.data[ph1.offset : table_end]
        certs[0].public_key().verify(sig, signed, ec.ECDSA(hashes.SHA384()))
        return "valid", certs[0].subject.rfc4514_string()
    except Exception as exc:  # noqa: BLE001 - report any verification failure
        return "invalid", f"{type(exc).__name__}: {exc}"


# --------------------------------------------------------------------------
# validator
# --------------------------------------------------------------------------


def validate_bytes(
    data: bytes,
    path: str = "<memory>",
    *,
    machine: str | None = None,
    partition: str | None = None,
    expect_entry: int | None = None,
    expect_flags: int | None = None,
    check_signature: bool = True,
    require_signature: bool = False,
    allow_non_exec_entry: bool = False,
) -> Report:
    rep = Report(path=path, size=len(data))
    try:
        m = mbn.parse_mbn(data, path)
    except Exception as exc:  # noqa: BLE001
        rep.add("parse", False, f"{type(exc).__name__}: {exc}")
        return rep
    rep.mbn = m
    elf = m.elf
    rep.entry = elf.e_entry
    rep.flags = elf.e_flags
    rep.segments = elf.segments
    rep.machine = MACHINE_BY_EM.get(elf.e_machine, str(elf.e_machine))

    if machine in (None, "auto"):
        machine = MACHINE_BY_EM.get(elf.e_machine)
    exp = EXPECTED.get(machine or "", None)
    if machine and exp is None:
        rep.add("machine", False, f"unknown machine {machine!r}")
        return rep

    # -- ELF basics -------------------------------------------------------
    rep.add("elf32-le", True, "ELF32, little-endian")
    rep.add(
        "e_type",
        elf.e_type == mbn.ET_EXEC,
        f"e_type={elf.e_type} (need 2 = ET_EXEC)",
    )
    if exp:
        rep.add(
            "e_machine",
            elf.e_machine == exp["e_machine"],
            f"e_machine={elf.e_machine} (need {exp['e_machine']})",
        )
        flags = expect_flags if expect_flags is not None else exp["e_flags"]
        rep.add(
            "e_flags",
            elf.e_flags == flags,
            f"e_flags=0x{elf.e_flags:08x} (need 0x{flags:08x})",
        )
    else:
        rep.add("e_machine", False, f"unmapped e_machine={elf.e_machine}")
    rep.add(
        "no-sections",
        elf.e_shnum == 0 and elf.e_shoff == 0,
        f"e_shnum={elf.e_shnum} e_shoff=0x{elf.e_shoff:x} (vendor MBNs have none)",
        fatal=False,
    )
    rep.add("phnum", len(elf.segments) >= 3, f"{len(elf.segments)} program headers")

    # -- ph[0]: self-describing block -------------------------------------
    ph0, ph1 = elf.segments[0], elf.segments[1]
    want0 = mbn.ELF_HDR_SIZE + mbn.PHDR_SIZE * len(elf.segments)
    rep.add(
        "ph0-self-describing",
        ph0.p_type == PT_NULL and ph0.offset == 0 and ph0.filesz == want0,
        f"type={ph0.p_type} off=0x{ph0.offset:x} filesz=0x{ph0.filesz:x} "
        f"(need 0, 0, 0x{want0:x})",
    )
    # -- ph[1]: metadata block --------------------------------------------
    table_size = HASH_SIZE * len(elf.segments)
    rep.add(
        "ph1-metadata",
        ph1.p_type == PT_NULL
        and ph1.offset == mbn.INFO_FILE_OFF
        and ph1.filesz >= MBN_HDR_SIZE + table_size,
        f"type={ph1.p_type} off=0x{ph1.offset:x} filesz=0x{ph1.filesz:x} "
        f"(need type 0, off 0x{mbn.INFO_FILE_OFF:x}, "
        f"filesz >= 0x{MBN_HDR_SIZE + table_size:x})",
    )
    rep.add(
        "ph1-standard-layout",
        m.standard_layout,
        "slot[0] is not SHA-384(ph[0] block): this image uses a vendor-specific "
        "header layout (tz/cmnlib do)"
        if not m.standard_layout
        else "slot[0] = SHA-384(ph[0] block)",
    )

    # -- hash table --------------------------------------------------------
    if len(m.slots) == len(elf.segments):
        rep.add(
            "table-size",
            True,
            f"{len(m.slots)} slots x 0x{HASH_SIZE:x} = 0x{table_size:x}",
        )
        hdr_hash = hashlib.sha384(data[: ph0.filesz]).digest()
        rep.add(
            "hash[0]-header-block",
            m.slots[0] == hdr_hash,
            "SHA-384 of ELF header + PHDR table",
        )
        rep.add(
            "hash[1]-zero",
            m.slots[1] == b"\x00" * HASH_SIZE,
            "slot for ph[1] must be zero",
        )
        bad = []
        for s in elf.segments[2:]:
            want = hashlib.sha384(s.data).digest() if s.filesz else b"\x00" * HASH_SIZE
            if m.slots[s.index] != want:
                bad.append(s.index)
        rep.add(
            "segment-hashes",
            not bad,
            "all segment hashes match" if not bad else f"mismatch at ph{bad}",
        )
    else:
        rep.add("table-size", False, f"table ends past ph[1].p_filesz")

    # -- segments ----------------------------------------------------------
    loads = elf.loads()
    bad_type = [s.index for s in elf.segments[2:] if s.p_type != PT_LOAD]
    rep.add(
        "load-p_type",
        not bad_type,
        "all loadable segments are PT_LOAD (1)" if not bad_type else f"ph{bad_type}",
    )
    bad_size = [s.index for s in loads if s.filesz > s.memsz]
    rep.add(
        "filesz<=memsz",
        not bad_size,
        "ok" if not bad_size else f"ph{bad_size}",
    )
    inside = [
        s.index
        for s in loads
        if s.filesz and (s.offset < 0 or s.offset + s.filesz > len(data))
    ]
    rep.add("segments-in-file", not inside, "ok" if not inside else f"ph{inside}")

    # entry
    entry_seg = next(
        (s for s in loads if s.vaddr <= elf.e_entry < s.vaddr + s.memsz), None
    )
    rep.add(
        "entry-in-load",
        entry_seg is not None,
        f"entry=0x{elf.e_entry:x} "
        + (
            f"inside ph[{entry_seg.index}] 0x{entry_seg.vaddr:x}.."
            f"0x{entry_seg.end_vaddr():x}"
            if entry_seg
            else "is outside every PT_LOAD range"
        ),
    )
    if entry_seg is not None and not allow_non_exec_entry:
        rep.add(
            "entry-executable",
            bool(entry_seg.flags & 4),
            f"ph[{entry_seg.index}] flags=0x{entry_seg.flags:08x} (need X bit)",
        )
    if expect_entry is not None:
        rep.add(
            "entry-expected",
            elf.e_entry == expect_entry,
            f"0x{elf.e_entry:x} != 0x{expect_entry:x}",
        )
    if machine == "hexagon":
        rep.add(
            "entry-4byte",
            elf.e_entry % 4 == 0,
            f"Hexagon packets are 4 bytes; entry 0x{elf.e_entry:x} is "
            f"{elf.e_entry % 4}-aligned",
        )

    # overlap (use memsz, ignore zero-length ranges)
    ranges = sorted(
        (s.vaddr, s.vaddr + s.memsz, s.index) for s in loads if s.memsz
    )
    overlaps = []
    for (a0, a1, ai), (b0, b1, bi) in zip(ranges, ranges[1:]):
        if b0 < a1:
            overlaps.append(f"ph{ai}[0x{a0:x}-0x{a1:x}) / ph{bi}[0x{b0:x}-0x{b1:x})")
    rep.add(
        "no-overlap",
        not overlaps,
        "; ".join(overlaps) if overlaps else f"{len(ranges)} non-empty LOAD ranges",
    )

    # file tail
    last = max(
        (s.offset + s.filesz for s in loads if s.filesz),
        default=ph1.offset + ph1.filesz,
    )
    rep.add(
        "file-end",
        last == len(data),
        f"last segment ends at 0x{last:x}, file is 0x{len(data):x}",
    )

    # padding
    pad = data[ph1.offset + m.content_end : ph1.offset + ph1.filesz]
    rep.add(
        "ph1-padding",
        not pad or set(pad) == {mbn.PAD_BYTE},
        f"0x{len(pad):x} bytes after the cert blob must be 0x{mbn.PAD_BYTE:02x}",
        fatal=False,
    )

    # -- partition ---------------------------------------------------------
    part = partition or (exp["partition"] if exp else None)
    if part:
        try:
            limit = layout.size_of(part)
        except KeyError as exc:
            rep.add("partition", False, str(exc))
        else:
            rep.add(
                "fits-partition",
                len(data) <= limit,
                f"{len(data)} B <= {part} {limit} B "
                f"({layout.sectors_of(part)} sectors)",
            )

    # -- signature ---------------------------------------------------------
    if check_signature:
        status, detail = verify_signature(m)
        rep.signature = status
        if status == "invalid":
            rep.add(
                "signature",
                False,
                detail + " (expected for a patched/unsigned dev image)",
                fatal=require_signature,
            )
        elif status == "valid":
            rep.add("signature", True, detail)
        elif status == "unavailable":
            rep.add("signature", True, detail, fatal=False)
    return rep


def validate_file(path: str | Path, **kwargs) -> Report:
    p = Path(path)
    return validate_bytes(p.read_bytes(), str(p), **kwargs)


def main(argv: Sequence[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="validate a vendor-style MBN")
    ap.add_argument("images", nargs="+", help=".mbn file(s)")
    ap.add_argument("--machine", default="auto", choices=["auto", "arm", "hexagon"])
    ap.add_argument("--partition", default=None, help="apps|qdsp|... (default by machine)")
    ap.add_argument("--expect-entry", default=None, help="hex entry address")
    ap.add_argument("--expect-flags", default=None, help="hex e_flags")
    ap.add_argument(
        "--require-signature", action="store_true", help="an invalid signature is fatal"
    )
    ap.add_argument("--no-signature", action="store_true", help="skip signature check")
    ap.add_argument("--allow-non-exec-entry", action="store_true")
    ap.add_argument("-v", "--verbose", action="store_true")
    ap.add_argument("--json", action="store_true", help="machine-readable report")
    args = ap.parse_args(argv)

    rc = 0
    reports = []
    for image in args.images:
        rep = validate_file(
            image,
            machine=args.machine,
            partition=args.partition,
            expect_entry=int(args.expect_entry, 0) if args.expect_entry else None,
            expect_flags=int(args.expect_flags, 0) if args.expect_flags else None,
            check_signature=not args.no_signature,
            require_signature=args.require_signature,
            allow_non_exec_entry=args.allow_non_exec_entry,
        )
        reports.append(rep)
        if args.json:
            continue
        print(rep.render(verbose=args.verbose))
        print()
        if not rep.ok:
            rc = 1
    if args.json:
        print(
            json.dumps(
                [
                    {
                        "path": r.path,
                        "size": r.size,
                        "machine": r.machine,
                        "entry": f"0x{r.entry:x}",
                        "flags": f"0x{r.flags:08x}",
                        "ok": r.ok,
                        "signature": r.signature,
                        "checks": [
                            {"name": c.name, "ok": c.ok, "detail": c.detail}
                            for c in r.checks
                        ],
                    }
                    for r in reports
                ],
                indent=2,
            )
        )
        if any(not r.ok for r in reports):
            rc = 1
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
