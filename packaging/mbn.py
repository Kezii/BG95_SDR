#!/usr/bin/env python3
"""
mbn.py -- ELF32 reader/writer for the vendor "MBN" form used by the BG95-M3
(MDM9205) SBL1 loader.

What the stock files actually are (verified against
`BG95M3LAR02A04_01.003.01.003/update/{apps,qdsp6sw,qdsp6sw_2,rpm,devcfg}.mbn`):

  file 0x0000   ELF32 header (e_type=2, e_machine=40/164, no sections)
  file 0x0034   program header table, 32 bytes each
  ph[0]         PT_NULL, p_offset=0, p_filesz=0x34+32*phnum  (self-describing)
  ph[1]         PT_NULL, p_offset=0x1000, p_filesz=info block size
  ph[2..]       PT_LOAD (p_type=1) -- the real segments, packed in PHDR order
  file 0x1000   info block:
                  +0x000  42 x u32 MBN header (0xA8 bytes)
                  +0x0A8  48-byte slot per PROGRAM HEADER (not only LOAD):
                            slot[0] = SHA-384(elf header + phdr table)
                            slot[1] = zero (cannot hash itself)
                            slot[n] = SHA-384(segment file bytes) or zero
                  +0x0A8+0x30*phnum
                          cert blob: ECDSA-P384/SHA-384 signature over
                          (MBN header || hash table), then the X.509 chain
                  ...      0xFF fill up to p_filesz

The prompt for this workstream said "one SHA-384 per loadable segment".  The
bytes say otherwise: the table has one slot per *program header* and the first
two slots are the header hash and a zero.  That is what `apps.mbn` and
`qdsp6sw.mbn` contain and what the byte-identical round-trip in `--selftest`
proves, so that is what this writer emits.

Sizing rule observed in seven stock images:
    p_filesz(ph[1]) = align_up(0xA8 + 0x30*phnum + len(cert), 16) + 0x1000
and segment file offsets:
    off[2]  = align_up(0x1000 + p_filesz(ph[1]), p_align[2])
    off[i]  = align_up(off[i-1] + p_filesz[i-1], p_align[i])
The file ends at the last non-empty segment; trailing empty segments do not
extend it (qdsp6sw.mbn ph[18]).

No device access, no flashing: this module only reads/writes host files.
"""

from __future__ import annotations

import dataclasses
import hashlib
import struct
from pathlib import Path
from typing import Iterable, Sequence

# --------------------------------------------------------------------------
# constants
# --------------------------------------------------------------------------

ELF_MAGIC = b"\x7fELF"
ELF_HDR_FMT = "<16sHHIIIIIHHHHHH"
ELF_HDR_SIZE = 52
PHDR_FMT = "<8I"
PHDR_SIZE = 32

PT_NULL = 0
PT_LOAD = 1
ET_EXEC = 2
EM_ARM = 40
EM_HEXAGON = 164

#: ph[1] is always at file 0x1000 in every stock image we hold.
INFO_FILE_OFF = 0x1000
#: MBN header: 42 u32 = 0xA8 bytes.
MBN_HDR_WORDS = 42
MBN_HDR_SIZE = MBN_HDR_WORDS * 4
#: one SHA-384 slot per program header.
HASH_SIZE = 0x30
#: first slot (ph[0] = the ELF header block) sits at +0xA8.
HASH_TABLE_OFF = 0xA8
#: vendor-observed `cert chain area` field (+0x24); it is a reserved size, not
#: len(cert blob): apps.mbn's blob is 0x85B bytes but the field is 0x1800.
CERT_AREA_DEFAULT = 0x1800
#: `--sign none` writes this many zero bytes after the hash table.
CERT_ZERO_SLOT = 0x30
#: pad byte the vendor uses after the cert blob.
PAD_BYTE = 0xFF
#: default PT_NULL flag words seen in the vendor images.
PH0_FLAGS = 0x07000000
PH1_FLAGS = 0x02200000

#: header words the writer cannot derive: opaque per-image vendor metadata.
#: 0x18/0x20 are the signature/cert pointers, 0x38..0x48 are image id/version
#: words.  They are copied from --template (0 for a new image).
CARRIED_WORDS = (6, 8, 14, 15, 16, 17, 18)  # 0x18, 0x20, 0x38..0x48


@dataclasses.dataclass(frozen=True)
class MachineSpec:
    name: str
    e_machine: int
    e_flags: int
    image_id: int
    partition: str
    max_image: int  # bytes, from layout.py at import time below


#: partition sizes are filled from layout.py (single source of truth); the
#: values here are only used if layout.py cannot be imported.
MACHINES = {
    "arm": MachineSpec("arm", EM_ARM, 0x05000002, 4, "apps", 0),
    "hexagon": MachineSpec("hexagon", EM_HEXAGON, 0x67, 12, "qdsp", 0),
}


def _load_partition_sizes() -> None:
    try:
        import layout  # local module, same directory

        for spec in MACHINES.values():
            MACHINES[spec.name] = dataclasses.replace(
                spec, max_image=layout.size_of(spec.partition)
            )
    except Exception:  # pragma: no cover - packaging always ships layout.py
        for spec in MACHINES.values():
            MACHINES[spec.name] = dataclasses.replace(
                spec, max_image={"apps": 2240, "qdsp": 5888}[spec.partition] * 2048
            )


def align_up(value: int, alignment: int) -> int:
    if alignment is None or alignment <= 1:
        return value
    return (value + alignment - 1) // alignment * alignment


def sha384(data: bytes) -> bytes:
    return hashlib.sha384(data).digest()


def hexs(value: int) -> str:
    return f"0x{value:x}"


_load_partition_sizes()


# --------------------------------------------------------------------------
# ELF32
# --------------------------------------------------------------------------


@dataclasses.dataclass
class Segment:
    """One program header plus its file bytes."""

    p_type: int
    offset: int
    vaddr: int
    paddr: int
    filesz: int
    memsz: int
    flags: int
    align: int
    data: bytes = b""
    index: int = -1

    @property
    def is_load(self) -> bool:
        return self.p_type == PT_LOAD

    @property
    def is_empty(self) -> bool:
        return self.filesz == 0

    def end_vaddr(self) -> int:
        return self.vaddr + self.memsz

    def pack(self) -> bytes:
        return struct.pack(
            PHDR_FMT,
            self.p_type,
            self.offset,
            self.vaddr,
            self.paddr,
            self.filesz,
            self.memsz,
            self.flags,
            self.align,
        )

    def to_dict(self) -> dict:
        return {
            "phdr": self.index,
            "type": self.p_type,
            "flags": hexs(self.flags),
            "vaddr": hexs(self.vaddr),
            "paddr": hexs(self.paddr),
            "filesz": hexs(self.filesz),
            "memsz": hexs(self.memsz),
            "align": hexs(self.align),
            "file_offset": hexs(self.offset),
            "sha384": sha384(self.data).hex() if self.data else None,
            "empty": self.is_empty,
        }


class ElfError(ValueError):
    pass


@dataclasses.dataclass
class Elf32:
    e_ident: bytes
    e_type: int
    e_machine: int
    e_version: int
    e_entry: int
    e_phoff: int
    e_shoff: int
    e_flags: int
    e_ehsize: int
    e_phentsize: int
    e_phnum: int
    e_shentsize: int
    e_shnum: int
    e_shstrndx: int
    segments: list[Segment]
    raw: bytes = b""
    path: str = ""

    # -- parsing --------------------------------------------------------
    @classmethod
    def parse(cls, data: bytes, path: str = "") -> "Elf32":
        if len(data) < ELF_HDR_SIZE or data[:4] != ELF_MAGIC:
            raise ElfError("not an ELF file (magic)")
        if data[4] != 1:
            raise ElfError(f"EI_CLASS={data[4]} (need 1 = ELF32)")
        if data[5] != 1:
            raise ElfError(f"EI_DATA={data[5]} (need 1 = little-endian)")
        fields = struct.unpack_from(ELF_HDR_FMT, data, 0)
        (
            e_ident,
            e_type,
            e_machine,
            e_version,
            e_entry,
            e_phoff,
            e_shoff,
            e_flags,
            e_ehsize,
            e_phentsize,
            e_phnum,
            e_shentsize,
            e_shnum,
            e_shstrndx,
        ) = fields
        if e_phentsize != PHDR_SIZE:
            raise ElfError(f"e_phentsize={e_phentsize} (need {PHDR_SIZE})")
        if e_phoff + e_phnum * PHDR_SIZE > len(data):
            raise ElfError("program header table runs past EOF")
        segments: list[Segment] = []
        for i in range(e_phnum):
            off = e_phoff + i * PHDR_SIZE
            p = struct.unpack_from(PHDR_FMT, data, off)
            seg = Segment(*p, index=i)
            if seg.filesz and seg.offset + seg.filesz > len(data):
                raise ElfError(
                    f"ph[{i}] file range 0x{seg.offset:x}+0x{seg.filesz:x} past EOF"
                )
            seg.data = data[seg.offset : seg.offset + seg.filesz] if seg.filesz else b""
            segments.append(seg)
        return cls(
            e_ident=e_ident,
            e_type=e_type,
            e_machine=e_machine,
            e_version=e_version,
            e_entry=e_entry,
            e_phoff=e_phoff,
            e_shoff=e_shoff,
            e_flags=e_flags,
            e_ehsize=e_ehsize,
            e_phentsize=e_phentsize,
            e_phnum=e_phnum,
            e_shentsize=e_shentsize,
            e_shnum=e_shnum,
            e_shstrndx=e_shstrndx,
            segments=segments,
            raw=data,
            path=path,
        )

    @classmethod
    def read(cls, path: str | Path) -> "Elf32":
        p = Path(path)
        return cls.parse(p.read_bytes(), str(p))

    # -- helpers ---------------------------------------------------------
    def loads(self) -> list[Segment]:
        return [s for s in self.segments if s.is_load]

    def image_base(self) -> int:
        loads = self.loads()
        if not loads:
            raise ElfError("no PT_LOAD segments")
        return min(s.vaddr for s in loads)

    def image_top(self) -> int:
        return max((s.end_vaddr() for s in self.loads()), default=0)

    def header_block(self, e_phoff: int = ELF_HDR_SIZE) -> bytes:
        """ELF header + program headers exactly as they would be written."""
        ehdr = struct.pack(
            ELF_HDR_FMT,
            self.e_ident,
            self.e_type,
            self.e_machine,
            self.e_version,
            self.e_entry,
            e_phoff,
            0,  # e_shoff
            self.e_flags,
            ELF_HDR_SIZE,
            PHDR_SIZE,
            len(self.segments),
            self.e_shentsize,
            0,  # e_shnum
            0,  # e_shstrndx
        )
        return ehdr + b"".join(s.pack() for s in self.segments)


# --------------------------------------------------------------------------
# MBN info block
# --------------------------------------------------------------------------


def header_words_from_template(
    template: "MbnFile | None", image_id: int, has_cert: bool
) -> tuple[list[int], list[int]]:
    """Return (words, carried_indices).

    Derived fields are filled by `build_mbn` once sizes are known; the opaque
    ones come from the template (or stay zero).
    """
    words = [0] * MBN_HDR_WORDS
    words[0] = image_id          # 0x00 image id
    words[1] = 6                 # 0x04 header version, 6 in all stock images
    words[7] = 0x68 if has_cert else 0       # 0x1C signature length (stock 0x68)
    words[9] = CERT_AREA_DEFAULT if has_cert else 0  # 0x24 reserved cert area
    words[11] = 0x78             # 0x2C constant in stock
    if image_id == 5 and template is None:
        words[14] = 3            # 0x38 OEM metadata sw_id/type word matching MDM9205 firehose
    words[19] = 0x102            # 0x4C constant in stock
    words[20] = 0x2013           # 0x50 constant in stock
    carried: list[int] = []
    if template is not None:
        for idx in CARRIED_WORDS:
            if idx in (6, 8) and not has_cert:  # signature / cert pointers
                continue
            words[idx] = template.header_words[idx]
            carried.append(idx)
    return words, carried


@dataclasses.dataclass
class MbnFile:
    """A parsed .mbn, in enough detail to repack it."""

    elf: Elf32
    header_words: list[int]
    slots: list[bytes]
    cert_blob: bytes
    cert_pad: int
    content_end: int  # offset inside ph[1] where the cert blob ends
    standard_layout: bool
    data: bytes
    path: str = ""

    @property
    def ph1(self) -> Segment:
        return self.elf.segments[1]

    def slot(self, index: int) -> bytes:
        return self.slots[index]

    def header_dict(self) -> dict:
        return {f"0x{i * 4:02x}": hexs(v) for i, v in enumerate(self.header_words)}


def _der_object_len(buf: bytes, off: int) -> int:
    """Length of a DER SEQUENCE starting at buf[off], including its header."""
    if off + 2 > len(buf) or buf[off] != 0x30:
        raise ValueError("not a DER SEQUENCE")
    first = buf[off + 1]
    if first & 0x80:
        count = first & 0x7F
        if count == 0 or off + 2 + count > len(buf):
            raise ValueError("bad DER length")
        length = int.from_bytes(buf[off + 2 : off + 2 + count], "big")
        return 2 + count + length
    return 2 + first


def parse_mbn(data: bytes, path: str = "") -> MbnFile:
    elf = Elf32.parse(data, path)
    if len(elf.segments) < 2:
        raise ElfError("MBN needs at least ph[0] and ph[1]")
    ph0, ph1 = elf.segments[0], elf.segments[1]
    if ph0.p_type != PT_NULL or ph1.p_type != PT_NULL:
        raise ElfError("ph[0]/ph[1] must be PT_NULL")
    if ph1.offset + MBN_HDR_SIZE > len(data):
        raise ElfError("ph[1] is too small to hold the MBN header")
    words = list(struct.unpack_from(f"<{MBN_HDR_WORDS}I", data, ph1.offset))
    n = len(elf.segments)
    table_end = HASH_TABLE_OFF + HASH_SIZE * n
    standard = False
    slots: list[bytes] = []
    cert = b""
    cert_pad = 0
    content_end = table_end
    if table_end <= ph1.filesz:
        slots = [
            data[ph1.offset + HASH_TABLE_OFF + i * HASH_SIZE :][:HASH_SIZE]
            for i in range(n)
        ]
        # hash of the self-describing block, over the *file* bytes (ph[0].p_filesz)
        standard = slots[0] == sha384(data[: ph0.filesz])
        # walk the cert blob: DER SEQUENCEs separated by zero pad bytes
        blob = data[ph1.offset + table_end : ph1.offset + ph1.filesz]
        start = 0
        cursor = 0
        while cursor < len(blob):
            if blob[cursor] == 0x00:
                nxt = cursor
                while nxt < len(blob) and blob[nxt] == 0x00:
                    nxt += 1
                if nxt < len(blob) and blob[nxt] == 0x30:
                    if cursor == 0:
                        cert_pad = nxt
                    cursor = nxt
                    continue
                break
            if blob[cursor] != 0x30:
                break
            try:
                cursor += _der_object_len(blob, cursor)
            except ValueError:
                break
        cert = blob[cert_pad:cursor]
        content_end = table_end + cursor
        if cursor == 0:
            # no DER at all: an unsigned image's zero cert slot, then 0xFF fill
            trimmed = blob.rstrip(bytes([PAD_BYTE]))
            content_end = table_end + len(trimmed)
            cert = blob[cert_pad : len(trimmed)]
    return MbnFile(
        elf=elf,
        header_words=words,
        slots=slots,
        cert_blob=cert,
        cert_pad=cert_pad,
        content_end=content_end,
        standard_layout=standard,
        data=data,
        path=path,
    )


def read_mbn(path: str | Path) -> MbnFile:
    p = Path(path)
    return parse_mbn(p.read_bytes(), str(p))


# --------------------------------------------------------------------------
# writer
# --------------------------------------------------------------------------


@dataclasses.dataclass
class BuildResult:
    data: bytes
    manifest: dict
    mbn: MbnFile


class BuildError(ValueError):
    pass


def _apply_patches(
    segs: Sequence[Segment], patches: Iterable[tuple[int, bytes]]
) -> list[Segment]:
    out = [dataclasses.replace(s, data=bytes(s.data)) for s in segs]
    for addr, patch in patches:
        hit = None
        for seg in out:
            if seg.vaddr <= addr and addr + len(patch) <= seg.vaddr + seg.memsz:
                hit = seg
                break
        if hit is None:
            raise BuildError(f"patch address 0x{addr:x} is outside every LOAD segment")
        rel = addr - hit.vaddr
        if rel + len(patch) > len(hit.data):
            raise BuildError(
                f"patch at 0x{addr:x} lands past the file bytes of ph[{hit.index}]"
            )
        buf = bytearray(hit.data)
        buf[rel : rel + len(patch)] = patch
        hit.data = bytes(buf)
    return out


def build_mbn(
    elf: Elf32,
    *,
    machine: str,
    image_base: int | None = None,
    entry: int | None = None,
    flags: int | None = None,
    sign: str = "none",
    template: MbnFile | None = None,
    cert_from: MbnFile | None = None,
    rebase: bool = False,
    patches: Iterable[tuple[int, bytes]] = (),
    image_id: int | None = None,
    info_vaddr: int | None = None,
    keep_high_flags: bool | None = None,
    normalized_elf: bool = False,
    xbl_sec_seg: Segment | None = None,
) -> BuildResult:
    if machine not in MACHINES:
        raise BuildError(f"unknown machine {machine!r} (use arm|hexagon)")
    spec = MACHINES[machine]
    if elf.e_machine != spec.e_machine:
        raise BuildError(
            f"e_machine={elf.e_machine} does not match machine={machine} "
            f"({spec.e_machine})"
        )
    if sign not in ("none", "stock-cert"):
        raise BuildError("sign must be 'none' or 'stock-cert'")

    # The vendor convention is p_type = 1 (PT_LOAD).  `work/extract/*.elf` is
    # a *normalized* Ghidra/QEMU input where work/tools/normalize_elf.py has
    # rewritten every non-null p_type to 2; accept that only with an explicit
    # --normalized-elf, and still emit 1.
    if normalized_elf:
        # every non-null p_type is a load in the normalizer's output (it also
        # keeps empty segments as p_type=2 so the PHDR numbering survives)
        loads = [
            dataclasses.replace(s) for s in elf.segments if s.p_type != PT_NULL
        ]
    else:
        loads = [dataclasses.replace(s) for s in elf.loads()]
    if not loads:
        raise BuildError(
            "input ELF has no loadable segments"
            + (" (normalized mode)" if normalized_elf else "; need p_type=1 PT_LOAD")
        )
    selected = {s.index for s in loads}
    ignored = [
        s for s in elf.segments if s.index not in selected and s.p_type != PT_NULL
    ]  # PT_ARM_EXIDX, PT_NOTE, PT_GNU_STACK ... are not loaded by SBL1
    for s in loads:  # never propagate the normalizer's p_type=2
        s.p_type = PT_LOAD

    # -- optional rebase -------------------------------------------------
    delta = 0
    if image_base is not None:
        base = min(s.vaddr for s in loads)
        exec_bases = {s.vaddr for s in loads if (s.flags & 1) and s.filesz}
        if base != image_base and (rebase or image_base not in exec_bases):
            if not rebase:
                raise BuildError(
                    f"lowest LOAD vaddr is 0x{base:x}, requested image base "
                    f"0x{image_base:x}; pass --rebase to shift the headers "
                    f"(the code itself must be position-independent)"
                )
            delta = image_base - base
    if delta:
        for s in loads:
            s.vaddr += delta
            s.paddr += delta
    image_base = min(s.vaddr for s in loads)

    loads = _apply_patches(loads, patches)

    if entry is None:
        entry = elf.e_entry + delta
    if flags is None:
        flags = spec.e_flags
    if image_id is None:
        image_id = spec.image_id
    if keep_high_flags is None:
        keep_high_flags = template is not None

    # -- p_flags: low 3 bits are R/W/X; high bits are vendor-only ---------
    tpl_loads = template.elf.loads() if template is not None else []
    for i, s in enumerate(loads):
        if (
            keep_high_flags
            and i < len(tpl_loads)
            and tpl_loads[i].vaddr == s.vaddr
            and tpl_loads[i].memsz == s.memsz
        ):
            s.flags = tpl_loads[i].flags
        else:
            s.flags &= 0x7

    if xbl_sec_seg is not None:
        loads.append(dataclasses.replace(xbl_sec_seg))

    # -- build the PHDR list ---------------------------------------------
    phnum = 2 + len(loads)
    ph0 = Segment(PT_NULL, 0, 0, 0, ELF_HDR_SIZE + PHDR_SIZE * phnum, 0, PH0_FLAGS, 0, index=0)
    if template is not None:
        info_vaddr = template.ph1.vaddr if info_vaddr is None else info_vaddr
    if info_vaddr is None:
        info_vaddr = 0x81E51000 if xbl_sec_seg is not None else 0
    ph1 = Segment(
        PT_NULL, INFO_FILE_OFF, info_vaddr, info_vaddr, 0, 0, PH1_FLAGS, 0x1000, index=1
    )
    segments = [ph0, ph1] + loads
    for i, s in enumerate(segments):
        s.index = i

    # -- cert blob --------------------------------------------------------
    cert_src = template if template is not None else cert_from
    if sign == "stock-cert":
        if cert_src is None or not cert_src.cert_blob:
            raise BuildError(
                "--sign stock-cert needs --template or --cert-from with a "
                "parseable cert blob"
            )
        cert = cert_src.cert_blob
        cert_pad = bytes(cert_src.cert_pad)
    else:
        cert = b""
        cert_pad = b""

    # -- info block size (vendor rule) -----------------------------------
    table_size = HASH_SIZE * phnum
    content_len = HASH_TABLE_OFF + table_size + len(cert_pad) + len(cert)
    if sign == "stock-cert":
        ph1_filesz = align_up(content_len, 16) + 0x1000
    else:
        # Unsigned MBN v6: PBL requires image_size == code_size + sig_size(0) + cert_size(0)
        # and ph1.filesz == 0xA8 + image_size (exact, no +0x1000 padding mismatch).
        ph1_filesz = content_len
    ph1.filesz = ph1_filesz
    ph1.memsz = 0x2000 if xbl_sec_seg is not None else align_up(ph1_filesz, 0x1000)

    # -- file offsets (vendor packing rule) ------------------------------
    # p_align is the *load* alignment; the file is packed on at most 0x1000,
    # and segments with p_align 4 (e.g. apps ph[6]/ph[7]) are packed byte-tight.
    def file_align(a: int) -> int:
        return min(max(a, 1), 0x1000)

    cursor = max(0x3000, align_up(INFO_FILE_OFF + ph1_filesz, 0x1000)) if xbl_sec_seg is not None else align_up(INFO_FILE_OFF + ph1_filesz, 0x1000)
    for s in loads:
        s.offset = align_up(cursor, file_align(s.align))
        if s.filesz:
            cursor = s.offset + s.filesz
        else:
            cursor = s.offset
    file_size = max(
        (s.offset + s.filesz for s in loads if s.filesz), default=ph1.offset + ph1_filesz
    )

    # -- MBN header -------------------------------------------------------
    words, carried = header_words_from_template(template, image_id, sign == "stock-cert")
    words[4] = ph1_filesz - MBN_HDR_SIZE   # 0x10: everything after the header
    words[5] = table_size                  # 0x14: hash table size

    # -- assemble, then hash ---------------------------------------------
    tmp = bytearray(elf.header_block())
    # patch the ELF header fields that the writer owns
    struct.pack_into("<H", tmp, 16, ET_EXEC)           # e_type
    struct.pack_into("<H", tmp, 40, ELF_HDR_SIZE)      # e_ehsize
    struct.pack_into("<I", tmp, 24, entry)             # e_entry
    struct.pack_into("<I", tmp, 28, ELF_HDR_SIZE)      # e_phoff
    struct.pack_into("<I", tmp, 32, 0)                 # e_shoff
    struct.pack_into("<I", tmp, 36, flags)             # e_flags
    struct.pack_into("<H", tmp, 42, PHDR_SIZE)         # e_phentsize
    struct.pack_into("<H", tmp, 44, phnum)             # e_phnum
    if xbl_sec_seg is not None:
        # Match MDM9205 PBL/firehose ELF32 header (e_shentsize=0)
        struct.pack_into("<H", tmp, 46, 0)
    # e_shentsize is otherwise left as-is: stock apps/qdsp6sw keep 40 even with e_shnum=0
    struct.pack_into("<H", tmp, 48, 0)                 # e_shnum
    struct.pack_into("<H", tmp, 50, 0)                 # e_shstrndx
    header_block = bytes(tmp[:ELF_HDR_SIZE]) + b"".join(s.pack() for s in segments)

    # segment bytes live in phdrs but are not part of the header block
    slots = [b"\x00" * HASH_SIZE for _ in range(phnum)]
    slots[0] = sha384(header_block)
    for i, s in enumerate(segments):
        if i >= 2 and s.filesz:
            slots[i] = sha384(s.data)

    info = bytearray()
    info += struct.pack(f"<{MBN_HDR_WORDS}I", *words)
    info += b"".join(slots)
    info += cert_pad
    info += cert
    content_end = len(info)
    info += bytes([PAD_BYTE]) * (ph1_filesz - len(info))

    out = bytearray(header_block)
    out += b"\x00" * (INFO_FILE_OFF - len(out))
    out += info
    for s in segments[2:]:
        if not s.filesz:
            continue
        if len(out) > s.offset:
            raise BuildError(
                f"ph[{s.index}] offset 0x{s.offset:x} overlaps previous data "
                f"(0x{len(out):x})"
            )
        out += b"\x00" * (s.offset - len(out))
        out += s.data
    if len(out) != file_size:
        raise BuildError(f"internal size mismatch: 0x{len(out):x} != 0x{file_size:x}")

    # -- self-checks ------------------------------------------------------
    if not (any(s.vaddr <= entry < s.vaddr + s.memsz for s in loads)):
        raise BuildError(f"entry 0x{entry:x} is outside every LOAD segment")
    if file_size > spec.max_image:
        raise BuildError(
            f"image is 0x{file_size:x} bytes, {spec.partition} partition is "
            f"0x{spec.max_image:x}"
        )
    if template is not None:
        _check_against_template(segments, ph1, template)

    manifest = {
        "tool": "mbn.py",
        "format": "qualcomm-mbn-elf32",
        "source": elf.path or "<memory>",
        "source_sha256": hashlib.sha256(elf.raw).hexdigest() if elf.raw else None,
        "machine": machine,
        "e_machine": spec.e_machine,
        "e_type": ET_EXEC,
        "e_flags": hexs(flags),
        "entry": hexs(entry),
        "image_base": hexs(image_base),
        "image_top": hexs(max(s.end_vaddr() for s in loads)),
        "partition": spec.partition,
        "partition_size": hexs(spec.max_image),
        "size": file_size,
        "sign": sign,
        "rebased": bool(delta),
        "source_normalized": normalized_elf,
        "patches": [{"addr": hexs(a), "bytes": d.hex()} for a, d in patches],
        "ignored_segments": [
            {"phdr": s.index, "type": s.p_type, "vaddr": hexs(s.vaddr), "filesz": hexs(s.filesz)}
            for s in ignored
        ],
        "ph1": {
            "file_offset": hexs(ph1.offset),
            "vaddr": hexs(ph1.vaddr),
            "filesz": hexs(ph1.filesz),
            "hash_slots": phnum,
            "hash_table_offset": hexs(HASH_TABLE_OFF),
            "cert_blob_size": len(cert),
            "content_end": hexs(content_end),
            "pad_byte": hexs(PAD_BYTE),
            "carried_header_words": [f"0x{i * 4:02x}" for i in carried],
        },
        "header_words": {f"0x{i * 4:02x}": hexs(v) for i, v in enumerate(words)},
        "segments": [s.to_dict() for s in segments],
        "sha256": hashlib.sha256(out).hexdigest(),
    }
    mb = MbnFile(
        elf=Elf32.parse(bytes(out), "<built>"),
        header_words=words,
        slots=slots,
        cert_blob=cert,
        cert_pad=len(cert_pad),
        content_end=content_end,
        standard_layout=True,
        data=bytes(out),
    )
    return BuildResult(bytes(out), manifest, mb)


def _check_against_template(
    segments: Sequence[Segment], ph1: Segment, template: MbnFile
) -> None:
    """Fail loudly if the derived layout differs from the stock image.

    This is the check that makes the byte-identical selftest meaningful: the
    offsets, sizes and PHDR flags are recomputed, not copied.
    """
    tpl = template.elf
    if len(tpl.segments) != len(segments):
        raise BuildError(
            f"template has {len(tpl.segments)} PHDRs, build has {len(segments)}"
        )
    problems = []
    for i, (a, b) in enumerate(zip(segments, tpl.segments)):
        for field in ("offset", "vaddr", "paddr", "filesz", "memsz", "flags"):
            if getattr(a, field) != getattr(b, field):
                problems.append(
                    f"ph[{i}].{field}: built 0x{getattr(a, field):x} != "
                    f"stock 0x{getattr(b, field):x}"
                )
    if problems:
        raise BuildError(
            "derived layout does not match the stock template:\n  "
            + "\n  ".join(problems)
        )


# --------------------------------------------------------------------------
# tiny CLI: `python3 mbn.py info IMAGE`
# --------------------------------------------------------------------------


def _cmd_info(argv: Sequence[str]) -> int:
    import sys

    args = [a for a in argv if a != "info"]
    if len(args) != 1:
        print("usage: python3 mbn.py info IMAGE.mbn", file=sys.stderr)
        return 2
    m = read_mbn(args[0])
    print(f"{args[0]}: {len(m.data)} bytes, {len(m.elf.segments)} PHDRs")
    print(f"  standard_layout={m.standard_layout} cert={len(m.cert_blob)}B")
    print(f"  {'ph':>3} {'type':>4} {'vaddr':>10} {'filesz':>10} {'memsz':>10} {'flags':>10} {'off':>10}")
    for s in m.elf.segments:
        print(
            f"  {s.index:3d} {s.p_type:4d} 0x{s.vaddr:08x} 0x{s.filesz:08x} "
            f"0x{s.memsz:08x} 0x{s.flags:08x} 0x{s.offset:08x}"
        )
    return 0


if __name__ == "__main__":  # pragma: no cover
    import sys

    _load_partition_sizes()
    raise SystemExit(_cmd_info(sys.argv[1:]))
