#!/usr/bin/env python3
"""
verify_backup_and_rollback.py -- Offline NAND backup hash verifier & safe
reversible Firehose XML generator for BG95-M3 OpenSDR (`apps` + `qdsp`).

STRICTLY OFFLINE: never opens serial ports, USB devices, EDL, or Firehose.
Enforces the safety invariants in bg95-sdr-fw/FLASH_SAFETY.md:
  1. Verifies mandatory stock partition backups (`sbl`, `mibib`, `efs2`,
     `efs2_factory`, `efs2apps`, `tz`, `rpm`, `apps`, `qdsp`, `qdsp_paging`,
     `qdsp_tiny`) exist, have expected non-zero sizes, and match their
     SHA-256 manifest (`backup_sha256.json`).
  2. Enforces a hard partition allowlist: ONLY `apps` (sector 19072, 2240 sec)
     and `qdsp` (sector 10112, 5888 sec) may ever appear in generated
     rawprogram XMLs. Any attempt to emit `sbl`, `mibib`, `tz`, `rpm`,
     `efs2*`, `multi_image`, or `secdata` is rejected.
  3. Generates BOTH `rawprogram_sdr_apps_qdsp.xml` (custom SDR images) and
     `rawprogram_rollback_stock.xml` (1-command restore of verified stock
     `apps` & `qdsp` backup images).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import layout  # noqa: E402

# Partitions that MUST be backed up and SHA-256 verified before any flash.
REQUIRED_BACKUP_PARTITIONS = (
    "sbl",
    "mibib",
    "efs2_factory",
    "efs2apps_factory",
    "efs2",
    "qdsp_paging",
    "qdsp",
    "qdsp_tiny",
    "tz",
    "rpm",
    "tz_devcfg",
    "apps",
    "multi_image",
    "efs2apps",
)

# Hard allowlist: custom SDR flashing may ONLY touch `apps` and/or `qdsp`.
FLASH_ALLOWLIST = frozenset({"apps", "qdsp"})
ALLOWLIST_GEOMETRY = {
    name: (str(layout.start_sector_of(name)), str(layout.sectors_of(name)))
    for name in FLASH_ALLOWLIST
}


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def create_backup_manifest(backup_dir: Path, out_manifest: Path) -> dict:
    """Hash all backup partition binaries in `backup_dir` and write JSON manifest."""
    entries = {}
    for part in REQUIRED_BACKUP_PARTITIONS:
        p = backup_dir / f"{part}.bin"
        if not p.is_file():
            raise FileNotFoundError(f"missing required backup partition file: {p}")
        size = p.stat().st_size
        if size == 0:
            raise ValueError(f"backup partition file is empty: {p}")
        entries[part] = {
            "filename": p.name,
            "size": size,
            "sha256": sha256_file(p),
        }
    manifest = {
        "schema": "bg95-nand-backup-v1",
        "sector_size": layout.SECTOR_SIZE,
        "partitions": entries,
    }
    out_manifest.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n")
    return manifest


def verify_backup_manifest(backup_dir: Path, manifest_path: Path) -> tuple[bool, list[str]]:
    """Verify every required stock partition exists and matches its SHA-256."""
    errors: list[str] = []
    if not manifest_path.is_file():
        return False, [f"manifest missing: {manifest_path}"]
    data = json.loads(manifest_path.read_text())
    parts = data.get("partitions", {})
    for part in REQUIRED_BACKUP_PARTITIONS:
        if part not in parts:
            errors.append(f"manifest missing required partition: {part}")
            continue
        meta = parts[part]
        p = backup_dir / meta["filename"]
        if not p.is_file():
            errors.append(f"backup file missing: {p}")
            continue
        if p.stat().st_size != meta["size"]:
            errors.append(f"size mismatch for {part}: {p.stat().st_size} != {meta['size']}")
            continue
        actual = sha256_file(p)
        if actual != meta["sha256"]:
            errors.append(f"SHA-256 mismatch for {part}: {actual} != {meta['sha256']}")
    return len(errors) == 0, errors


def emit_safe_rawprogram_xml(images: dict[str, str], out_xml: Path, erase: bool = True) -> str:
    """Generate a Firehose rawprogram XML strictly restricted to FLASH_ALLOWLIST.

    Defaults to `erase=True` (emitting block-aligned `<erase>` before `<program>`)
    matching stock `rawprogram_nand_p2K_b128K.xml` for 2 KiB-page / 128 KiB-block
    SLC NAND. Every `<erase>` and `<program>` tag is double-checked against
    `ALLOWLIST_GEOMETRY` so an unqualified `<erase/>` (which wipes the full NAND
    in `prog_firehose_nand_mdm9x05.elf`) can never be emitted.
    """
    if not images:
        raise ValueError("images map must not be empty")
    forbidden = set(images.keys()) - FLASH_ALLOWLIST
    if forbidden:
        raise PermissionError(
            f"REFUSED: partition(s) {sorted(forbidden)} are outside FLASH_ALLOWLIST "
            f"{sorted(FLASH_ALLOWLIST)}; boot-chain/EFS partitions must NEVER be flashed"
        )
    xml_text = layout.rawprogram_xml(images, erase=erase)
    # Double-check parsed XML contains ONLY allowlisted <erase>/<program> tags.
    root = ET.fromstring(xml_text)
    allowed_ranges = set(ALLOWLIST_GEOMETRY.values())
    for elem in list(root):
        if elem.tag == "program":
            label = elem.attrib.get("label", "")
            if label not in FLASH_ALLOWLIST:
                raise PermissionError(f"REFUSED: unexpected XML label {label!r}")
            geom = (elem.attrib.get("start_sector", ""), elem.attrib.get("num_partition_sectors", ""))
            if geom != ALLOWLIST_GEOMETRY[label]:
                raise PermissionError(f"REFUSED: geometry mismatch for {label!r}: {geom}")
        elif elem.tag == "erase":
            geom = (elem.attrib.get("start_sector", ""), elem.attrib.get("num_partition_sectors", ""))
            if geom not in allowed_ranges:
                raise PermissionError(f"REFUSED: unexpected <erase> range {geom!r}")
            if elem.attrib.get("PAGES_PER_BLOCK") != "64" or elem.attrib.get("SECTOR_SIZE_IN_BYTES") != "2048":
                raise PermissionError("REFUSED: <erase> missing required 2K/128K NAND geometry")
        else:
            raise PermissionError(f"REFUSED: disallowed XML command <{elem.tag}>")
    out_xml.write_text(xml_text)
    return xml_text


def selftest() -> int:
    print("=" * 72)
    print("Safe Reversible Flash & Rollback Offline Selftest")
    print("=" * 72)
    with tempfile.TemporaryDirectory(prefix="bg95_flash_safety_") as td:
        tmp = Path(td)
        bdir = tmp / "nand_backup"
        bdir.mkdir()
        for idx, part in enumerate(REQUIRED_BACKUP_PARTITIONS):
            (bdir / f"{part}.bin").write_bytes(f"STOCK-{part}-{idx}".encode() * 64)

        manifest_p = bdir / "backup_sha256.json"
        create_backup_manifest(bdir, manifest_p)
        ok, errs = verify_backup_manifest(bdir, manifest_p)
        assert ok and not errs, f"valid backup failed verification: {errs}"
        print("[1/4] Backup SHA-256 manifest creation & verification: PASS")

        # Tamper detection: corrupt 1 byte in efs2.bin and confirm failure.
        efs_p = bdir / "efs2.bin"
        orig = efs_p.read_bytes()
        efs_p.write_bytes(bytes([orig[0] ^ 0xFF]) + orig[1:])
        ok_bad, errs_bad = verify_backup_manifest(bdir, manifest_p)
        assert not ok_bad and any("SHA-256 mismatch for efs2" in e for e in errs_bad)
        efs_p.write_bytes(orig)
        print("[2/4] Backup tamper detection (1-byte flip in efs2.bin): PASS")

        # Allowlist enforcement: refuse sbl/tz/rpm/efs2 writes.
        for forbidden_part in ("sbl", "mibib", "tz", "rpm", "efs2"):
            refused = False
            try:
                emit_safe_rawprogram_xml({forbidden_part: f"{forbidden_part}.bin"}, tmp / "bad.xml")
            except PermissionError:
                refused = True
            assert refused, f"expected refusal for {forbidden_part}"
        print("[3/4] Partition allowlist blocks sbl/mibib/tz/rpm/efs2: PASS")

        # Emit both custom SDR flash XML and 1-command stock rollback XML.
        sdr_xml = tmp / "rawprogram_sdr_apps_qdsp.xml"
        rb_xml = tmp / "rawprogram_rollback_stock.xml"
        emit_safe_rawprogram_xml({"apps": "apps.mbn", "qdsp": "qdsp6sw.mbn"}, sdr_xml)
        emit_safe_rawprogram_xml({"apps": "apps.bin", "qdsp": "qdsp.bin"}, rb_xml)
        for p in (sdr_xml, rb_xml):
            root = ET.parse(p).getroot()
            progs = {el.attrib["label"]: el.attrib["start_sector"] for el in root.findall("program")}
            erases = {(el.attrib["start_sector"], el.attrib["num_partition_sectors"]) for el in root.findall("erase")}
            assert progs == {"apps": "19072", "qdsp": "10112"}, progs
            assert erases == {("19072", "2240"), ("10112", "5888")}, erases
            assert all(el.attrib.get("PAGES_PER_BLOCK") == "64" for el in root.findall("program"))
        print("[4/4] Custom SDR & instant rollback Firehose XML generation (with safe <erase>): PASS")

    print("FLASH_SAFETY SELFTEST: PASS")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Offline NAND backup verifier & safe XML generator")
    ap.add_argument("--selftest", action="store_true", help="run offline selftest")
    ap.add_argument("--create-manifest", metavar="BACKUP_DIR", help="hash required backups in dir")
    ap.add_argument("--verify-manifest", metavar="BACKUP_DIR", help="verify backup_sha256.json")
    ap.add_argument("--emit-sdr-xml", metavar="OUT_XML", help="emit apps+qdsp custom SDR XML")
    ap.add_argument("--emit-rollback-xml", metavar="OUT_XML", help="emit apps+qdsp stock rollback XML")
    args = ap.parse_args()

    if args.selftest:
        return selftest()
    if args.create_manifest:
        bdir = Path(args.create_manifest)
        create_backup_manifest(bdir, bdir / "backup_sha256.json")
        print(f"wrote {bdir / 'backup_sha256.json'}")
        return 0
    if args.verify_manifest:
        bdir = Path(args.verify_manifest)
        ok, errs = verify_backup_manifest(bdir, bdir / "backup_sha256.json")
        if not ok:
            for e in errs:
                print(f"FAIL: {e}", file=sys.stderr)
            return 1
        print(f"BACKUP VERIFY: PASS (all {len(REQUIRED_BACKUP_PARTITIONS)} critical partitions match SHA-256)")
        return 0
    if args.emit_sdr_xml:
        emit_safe_rawprogram_xml({"apps": "apps.mbn", "qdsp": "qdsp6sw.mbn"}, Path(args.emit_sdr_xml))
        print(f"wrote {args.emit_sdr_xml}")
        return 0
    if args.emit_rollback_xml:
        emit_safe_rawprogram_xml({"apps": "apps.bin", "qdsp": "qdsp.bin"}, Path(args.emit_rollback_xml))
        print(f"wrote {args.emit_rollback_xml}")
        return 0
    ap.print_help()
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
