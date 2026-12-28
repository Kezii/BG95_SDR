#!/usr/bin/env python3
"""
layout.py -- MIBIB partition geometry for the BG95-M3 (MDM9205) NAND.

Source of truth: `reports/01_partition_map.md` (cross-checked there against
`update/firehose/rawprogram_nand_p2K_b128K.xml`, the on-flash MIBIB at
`partition_complete_p2K_b128K.mbn` +0x800, and the firehose-side
`partition.mbn`).  25 partitions, 2 KiB sectors, 128 KiB erase blocks,
32768 sectors = 64 MiB total.

Note on the task's "(3328, 3328)" shorthand: the numbers given for
qdsp_paging/qdsp/qdsp_tiny/apps/dam_app are the *sizes* in 2 KiB sectors, not
the start sectors.  The start sectors below are computed from the report's byte
offsets; e.g. `apps` is 2240 sectors starting at 19072 (byte 0x2540000), not at
2240.  Verified: sum(sectors) == 32768 and every offset matches the report.

No device access: this module only computes numbers and writes an XML file.
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass
from pathlib import Path

SECTOR_SIZE = 2048
BLOCK_SIZE = 128 * 1024  # MIBIB unit (64 sectors)
TOTAL_SECTORS = 32768
TOTAL_BYTES = TOTAL_SECTORS * SECTOR_SIZE  # 64 MiB


@dataclass(frozen=True)
class Partition:
    name: str
    start_sector: int
    sectors: int
    image: str | None = None
    note: str = ""

    @property
    def offset(self) -> int:
        return self.start_sector * SECTOR_SIZE

    @property
    def size(self) -> int:
        return self.sectors * SECTOR_SIZE

    @property
    def end_sector(self) -> int:
        return self.start_sector + self.sectors

    @property
    def end(self) -> int:
        return self.end_sector * SECTOR_SIZE

    @property
    def start_block(self) -> int:
        return self.start_sector * SECTOR_SIZE // BLOCK_SIZE

    @property
    def blocks(self) -> int:
        return self.size // BLOCK_SIZE


#: (name, start_sector, sectors, rawprogram image, note) -- reports/01 §2
_PARTITIONS = [
    ("reserved",           0,    64,   None,                           ""),
    ("sbl",               64,   832,   "sbl1.mbn",                     "SBL1, not ours"),
    ("mibib",            896,   256,   "partition_complete_p2K_b128K.mbn", "on-flash MIBIB"),
    ("qdsp_swap",       1152,  1664,   None,                           "empty"),
    ("efs2_factory",    2816,   512,   None,                           "EFS, runtime"),
    ("efs2apps_factory", 3328,  512,   None,                           "EFS, runtime"),
    ("efs2",            3840,  2944,   None,                           "EFS, runtime"),
    ("qdsp_paging",     6784,  3328,   "qdsp6sw_paging.bin",           "6.5 MB page pool"),
    ("qdsp",           10112,  5888,   "qdsp6sw.mbn",                  "OUR DSP image"),
    ("qdsp_tiny",      16000,  2048,   "qdsp6sw_2.mbn",                "second DSP PD, untouched"),
    ("tz",             18048,   576,   "tz.mbn",                       "QSEE, not ours"),
    ("rpm",            18624,   256,   "rpm.mbn",                      "RPM, not ours"),
    ("tz_devcfg",      18880,   192,   "devcfg.mbn",                   "TZ config, not ours"),
    ("apps",           19072,  2240,   "apps.mbn",                     "OUR Cortex-A7 image"),
    ("acdb",           21312,   320,   None,                           "audio cal, no file"),
    ("apdp",           21632,   256,   None,                           "empty"),
    ("loader_sti",     21888,   192,   None,                           "empty"),
    ("multi_image",    22080,   256,   "multi_image.mbn",              "MULT manifest"),
    ("multi_image_qti",22336,   256,   None,                           "empty in this XML"),
    ("scrub",          22592,  6016,   None,                           "empty"),
    ("secdata",        28608,   192,   None,                           "empty"),
    ("misc",           28800,   256,   None,                           "empty"),
    ("dam_app",        29056,   704,   None,                           "DAM app (commented out)"),
    ("dam_cfg",        29760,   192,   None,                           "DAM cfg (commented out)"),
    ("efs2apps",       29952,  2816,   None,                           "EFS apps data"),
]

PARTITIONS = [
    Partition(name, start, sectors, image, note)
    for name, start, sectors, image, note in _PARTITIONS
]

BY_NAME = {p.name: p for p in PARTITIONS}


def _check() -> None:
    if sum(p.sectors for p in PARTITIONS) != TOTAL_SECTORS:
        raise AssertionError("partition table does not add up to 32768 sectors")
    cursor = 0
    for p in PARTITIONS:
        if p.start_sector != cursor:
            raise AssertionError(f"{p.name}: start {p.start_sector} != {cursor}")
        cursor = p.end_sector


_check()


def get(name: str) -> Partition:
    try:
        return BY_NAME[name]
    except KeyError:
        raise KeyError(
            f"unknown partition {name!r}; known: {', '.join(BY_NAME)}"
        ) from None


def offset_of(name: str) -> int:
    """Byte offset of the partition on the NAND."""
    return get(name).offset


def size_of(name: str) -> int:
    """Partition size in bytes."""
    return get(name).size


def sectors_of(name: str) -> int:
    return get(name).sectors


def start_sector_of(name: str) -> int:
    return get(name).start_sector


def end_of(name: str) -> int:
    """Byte offset one past the partition."""
    return get(name).end


def table() -> str:
    lines = [
        f"{'#':>2}  {'partition':<17} {'start_sector':>12} {'sectors':>7} "
        f"{'offset':>10} {'end':>10} {'size':>10}  image",
        "-" * 92,
    ]
    for i, p in enumerate(PARTITIONS, 1):
        lines.append(
            f"{i:2d}  {p.name:<17} {p.start_sector:12d} {p.sectors:7d} "
            f"0x{p.offset:08x} 0x{p.end:08x} {p.size:10d}  {p.image or '-'}"
        )
    lines.append("-" * 92)
    lines.append(
        f"    {'TOTAL':<17} {0:12d} {sum(p.sectors for p in PARTITIONS):7d} "
        f"0x0        0x{TOTAL_BYTES:08x} {TOTAL_BYTES:10d}"
    )
    return "\n".join(lines)


BANNER = """\
<!--
  ============================================================================
  DO NOT RUN ON THIS BENCH.  This file is documentation of the *stock* layout,
  generated offline by custom_firmware/packaging/layout.py.
  The bench rules (AGENTS.md, "Flash and persistence") forbid EDL/Firehose,
  raw NAND writes, PMIC access and boot-chain writes.  Flashing apps.mbn or
  qdsp6sw.mbn here would overwrite the boot chain that keeps the modem alive.
  Keep this file out of any QFIL/Firehose run unless the project owner has
  explicitly authorised a flash and the deploy.md checklist is satisfied.
  ============================================================================
-->
"""


def rawprogram_xml(images: dict[str, str], erase: bool = False) -> str:
    """Firehose rawprogram0.xml for a subset of partitions.

    `images` maps partition name -> filename as QFIL should find it.  Only the
    partitions named are emitted; nothing is defaulted, so an accidental run
    cannot reprogram the boot chain.  `erase=True` emits the `<erase>` entry
    the stock XML puts before each `<program>` (NAND `program` does not erase).
    """
    for name in images:
        if name not in BY_NAME:
            raise KeyError(f"unknown partition {name!r}")
        if not BY_NAME[name].image:
            raise ValueError(f"partition {name!r} is not an image partition")
    out = ['<?xml version="1.0" encoding="UTF-8" ?>', BANNER, "<data>"]
    for name, filename in images.items():
        p = get(name)
        if erase:
            out.append(
                '  <erase PAGES_PER_BLOCK="64" SECTOR_SIZE_IN_BYTES="2048" '
                f'num_partition_sectors="{p.sectors}" '
                'physical_partition_number="0" '
                f'start_sector="{p.start_sector}"/>  <!-- {p.name} -->'
            )
        out.append(
            '  <program PAGES_PER_BLOCK="64" SECTOR_SIZE_IN_BYTES="2048" '
            'file_sector_offset="0" '
            f'filename="{filename}" label="{p.name}" '
            f'last_sector="{p.end_sector - 1}" '
            f'num_partition_sectors="{p.sectors}" '
            'physical_partition_number="0" '
            f'start_sector="{p.start_sector}"/>'
        )
    out.append("</data>")
    out.append("")
    return "\n".join(out)


def _cmd_table(_args: argparse.Namespace) -> int:
    print(table())
    return 0


def _cmd_json(_args: argparse.Namespace) -> int:
    print(
        json.dumps(
            {
                "sector_size": SECTOR_SIZE,
                "block_size": BLOCK_SIZE,
                "total_sectors": TOTAL_SECTORS,
                "total_bytes": TOTAL_BYTES,
                "partitions": [
                    {
                        "name": p.name,
                        "start_sector": p.start_sector,
                        "sectors": p.sectors,
                        "offset": p.offset,
                        "size": p.size,
                        "start_block": p.start_block,
                        "blocks": p.blocks,
                        "image": p.image,
                        "note": p.note,
                    }
                    for p in PARTITIONS
                ],
            },
            indent=2,
        )
    )
    return 0


def _cmd_rawprogram(args: argparse.Namespace) -> int:
    images: dict[str, str] = {}
    for item in args.image or []:
        if "=" not in item:
            print(f"--image needs NAME=FILENAME, got {item!r}", file=sys.stderr)
            return 2
        name, filename = item.split("=", 1)
        images[name] = filename
    if not images:
        images = {"apps": "apps.mbn", "qdsp": "qdsp6sw.mbn"}
    xml = rawprogram_xml(images, erase=args.erase)
    if args.out in (None, "-"):
        sys.stdout.write(xml)
    else:
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(xml)
        print(f"wrote {args.out}  (DO NOT RUN ON THIS BENCH)", file=sys.stderr)
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    sub = ap.add_subparsers(dest="cmd")
    sub.add_parser("table", help="human partition table (default)")
    sub.add_parser("json", help="machine-readable table")
    rp = sub.add_parser("rawprogram", help="emit a firehose rawprogram XML")
    rp.add_argument("--out", default="-", help="output path ('-' = stdout)")
    rp.add_argument(
        "--image",
        action="append",
        metavar="NAME=FILENAME",
        help="partition to include (repeatable); default apps + qdsp",
    )
    rp.add_argument(
        "--erase",
        action="store_true",
        help="emit <erase> before each <program> (NAND program does not erase)",
    )
    args = ap.parse_args(argv)
    if args.cmd in (None, "table"):
        return _cmd_table(args)
    if args.cmd == "json":
        return _cmd_json(args)
    if args.cmd == "rawprogram":
        return _cmd_rawprogram(args)
    ap.print_help()
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
