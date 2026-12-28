#!/usr/bin/env python3
"""bg95_extract_xbl_sec.py -- Extract & SHA-384-verify Qualcomm XBL_SEC from a stock BG95-M3.

PBL mask ROM on MDM9205/BG95-M3 unconditionally requires a Qualcomm-signed
XBL_SEC segment (PA 0x08600000, p_flags OS mask 0x05000000) inside any Sahara
EDL ELF, even when OEM Secure Boot is off (AT+QSECBOOTSTAT? = 0).

Because every BG95-M3 already carries an exact byte-identical copy of XBL_SEC
inside its own `sbl` NAND partition (at `sbl` ELF#1's `0x05000000` segment),
users do NOT need an external proprietary `prog_firehose_nand_mdm9x05.elf`!
This tool extracts `xbl_sec.bin` directly from the user's own stock BG95-M3
over USB AT (`AT+QCFGEXT="nandtest",0,sbl,...`) — or offline from a saved
`sbl.bin` / `sbl1.mbn` — and cryptographically verifies its internal SHA-384
segment hash table before writing `xbl_sec.bin`.

Usage:
  bg95_extract_xbl_sec.py --selftest
  bg95_extract_xbl_sec.py --out ./xbl_sec.bin [--at-port /dev/ttyUSB2]
  bg95_extract_xbl_sec.py --from-file ./sbl.bin --out ./xbl_sec.bin
"""

from __future__ import annotations

import argparse
import hashlib
import os
import re
import select
import struct
import sys
import termios
import time
from pathlib import Path
from typing import Callable

XBL_SEC_PADDR = 0x08600000
XBL_SEC_ENTRY = 0x08603000
XBL_SEC_FLAGS = 0x05000005
SBL_ELF1_OFF = 0x2800
ELF_MAGIC = b"\x7fELF"
MBN_HASH_TABLE_OFF = 0xA8
SHA384_LEN = 48

AT_VID_QUECTEL = "2c7c"
AT_PID_STOCK = "0700"
AT_IFACE_NUM = "02"


class XblSecError(RuntimeError):
    """Raised on extraction or cryptographic verification failure."""


def validate_xbl_sec_bytes(blob: bytes) -> dict:
    """Validate an extracted standalone XBL_SEC inner ELF and verify all SHA-384 hashes."""
    if len(blob) < 0x4000 or blob[:4] != ELF_MAGIC:
        raise XblSecError(f"invalid XBL_SEC header (len={len(blob)}, magic={blob[:4]!r})")
    if blob[4] != 1 or blob[5] != 1:
        raise XblSecError("XBL_SEC must be ELF32 little-endian")

    (
        _ident,
        e_type,
        e_machine,
        _e_ver,
        e_entry,
        e_phoff,
        _e_shoff,
        _e_flags,
        _e_ehsize,
        e_phentsize,
        e_phnum,
    ) = struct.unpack_from("<16sHHIIIIIHHH", blob, 0)

    if e_type != 2 or e_machine != 40:
        raise XblSecError(f"unexpected XBL_SEC ELF type/machine ({e_type}/{e_machine})")
    if e_phentsize != 32 or e_phnum < 3 or e_phoff + e_phnum * 32 > len(blob):
        raise XblSecError(f"invalid XBL_SEC PHDR table (phoff={e_phoff:#x}, phnum={e_phnum})")

    phdrs = [struct.unpack_from("<8I", blob, e_phoff + i * 32) for i in range(e_phnum)]
    ph0, ph1 = phdrs[0], phdrs[1]
    if ph0[0] != 0 or ph1[0] != 0:
        raise XblSecError("XBL_SEC ph[0] and ph[1] must be PT_NULL")

    # Verify SHA-384 hash table in ph[1] (+0xA8, one 48-byte slot per PHDR).
    ht_base = ph1[1] + MBN_HASH_TABLE_OFF
    if ht_base + e_phnum * SHA384_LEN > len(blob):
        raise XblSecError("XBL_SEC ph[1] hash table truncated")

    # Slot 0 covers ELF header + PHDR table (ph[0].p_filesz bytes from offset 0).
    slot0 = blob[ht_base : ht_base + SHA384_LEN]
    expect0 = hashlib.sha384(blob[: ph0[4]]).digest()
    if slot0 != expect0:
        raise XblSecError(
            f"XBL_SEC ph[0] SHA-384 mismatch: {slot0.hex()[:16]} != {expect0.hex()[:16]}"
        )

    load_count = 0
    entry_covered = False
    for i in range(2, e_phnum):
        p_type, p_off, p_va, _p_pa, p_fsz, p_msz, _p_flg, _p_aln = phdrs[i]
        if p_type == 1:
            load_count += 1
            if p_va <= e_entry < p_va + p_msz:
                entry_covered = True
        if p_fsz == 0:
            continue
        if p_off + p_fsz > len(blob):
            raise XblSecError(f"XBL_SEC ph[{i}] exceeds blob length ({p_off + p_fsz:#x} > {len(blob):#x})")
        slot = blob[ht_base + i * SHA384_LEN : ht_base + (i + 1) * SHA384_LEN]
        expect = hashlib.sha384(blob[p_off : p_off + p_fsz]).digest()
        if slot != expect:
            raise XblSecError(
                f"XBL_SEC ph[{i}] SHA-384 mismatch: {slot.hex()[:16]} != {expect.hex()[:16]}"
            )

    if load_count == 0 or not entry_covered:
        raise XblSecError(f"XBL_SEC entry {e_entry:#x} not inside any PT_LOAD segment")

    return {
        "size": len(blob),
        "entry": f"0x{e_entry:08x}",
        "phnum": e_phnum,
        "load_segments": load_count,
        "sha256": hashlib.sha256(blob).hexdigest(),
    }


def extract_xbl_sec_from_bytes(data: bytes) -> bytes:
    """Extract and validate XBL_SEC from raw `xbl_sec.bin`, `sbl.bin`/`sbl1.mbn`, or Firehose ELF."""
    # Case 1: standalone XBL_SEC inner ELF directly
    if data[:4] == ELF_MAGIC and len(data) < 0x40000:
        try:
            validate_xbl_sec_bytes(data)
            e_entry = struct.unpack_from("<I", data, 24)[0]
            if e_entry == XBL_SEC_ENTRY:
                return data
        except XblSecError:
            pass

    # Case 2: Outer ELF at offset 0 (e.g. prog_firehose_nand_mdm9x05.elf or packaged EDL ELF)
    # or at offset 0x2800 (sbl1.mbn / sbl.bin).
    for base_off in (0, SBL_ELF1_OFF):
        if base_off + 52 > len(data) or data[base_off : base_off + 4] != ELF_MAGIC:
            continue
        e_phoff = struct.unpack_from("<I", data, base_off + 28)[0]
        e_phentsize, e_phnum = struct.unpack_from("<HH", data, base_off + 42)
        if e_phentsize != 32 or base_off + e_phoff + e_phnum * 32 > len(data):
            continue
        for i in range(e_phnum):
            p = struct.unpack_from("<8I", data, base_off + e_phoff + i * 32)
            p_type, p_off, _p_va, _p_pa, p_fsz, _p_msz, p_flags, _p_aln = p
            if p_type == 1 and (p_flags & 0x07000000) == 0x05000000 and p_fsz >= 0x4000:
                # In standard ELF (firehose), XBL_SEC starts at base_off + p_off.
                # In sbl1.mbn (relative-p_offset convention), XBL_SEC starts at
                # base_off + p_off + 0x24 (scan nearby window for \x7fELF).
                guess = base_off + p_off
                for delta in (0, 0x24):
                    start = guess + delta
                    if start + p_fsz <= len(data) and data[start : start + 4] == ELF_MAGIC:
                        cand = data[start : start + p_fsz]
                        validate_xbl_sec_bytes(cand)
                        return cand
                # Fallback scan within +-0x100 of guess
                lo = max(0, guess - 0x100)
                hi = min(len(data) - p_fsz, guess + 0x100)
                pos = data.find(ELF_MAGIC, lo, hi + 4)
                if pos >= 0 and pos + p_fsz <= len(data):
                    cand = data[pos : pos + p_fsz]
                    validate_xbl_sec_bytes(cand)
                    return cand

    raise XblSecError("no valid XBL_SEC (0x05000000) ELF found in input bytes")


def find_stock_at_port() -> str | None:
    """Locate the stock BG95-M3 AT ttyUSB port (2c7c:0700 iface 02) via sysfs."""
    tty_root = Path("/sys/class/tty")
    if not tty_root.is_dir():
        return None
    for entry in sorted(tty_root.iterdir()):
        if not entry.name.startswith("ttyUSB"):
            continue
        dev_link = entry / "device"
        if not dev_link.exists():
            continue
        cur = dev_link.resolve()
        vid = pid = ifnum = None
        for _ in range(5):
            if ifnum is None and (cur / "bInterfaceNumber").is_file():
                ifnum = (cur / "bInterfaceNumber").read_text().strip().lower()
            if vid is None and (cur / "idVendor").is_file():
                vid = (cur / "idVendor").read_text().strip().lower()
            if pid is None and (cur / "idProduct").is_file():
                pid = (cur / "idProduct").read_text().strip().lower()
            if vid and pid and ifnum:
                break
            if cur.parent == cur:
                break
            cur = cur.parent
        if vid == AT_VID_QUECTEL and pid == AT_PID_STOCK and ifnum == AT_IFACE_NUM:
            return f"/dev/{entry.name}"
    return None


class PosixAtLink:
    """Minimal raw POSIX serial AT client (zero external dependencies)."""

    def __init__(self, port: str, timeout: float = 3.0):
        self.port = port
        self.timeout = timeout
        self.fd = -1

    def open(self) -> "PosixAtLink":
        fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0
            attrs[1] = 0
            attrs[2] = (attrs[2] & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS)) | termios.CS8 | termios.CLOCAL | termios.CREAD
            attrs[3] = 0
            attrs[4] = termios.B115200
            attrs[5] = termios.B115200
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            termios.tcflush(fd, termios.TCIOFLUSH)
        except Exception:
            os.close(fd)
            raise
        self.fd = fd
        return self

    def close(self) -> None:
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1

    def cmd(self, line: str, timeout: float | None = None) -> str:
        tmo = self.timeout if timeout is None else timeout
        termios.tcflush(self.fd, termios.TCIFLUSH)
        os.write(self.fd, (line + "\r\n").encode("ascii"))
        buf = bytearray()
        deadline = time.monotonic() + tmo
        while time.monotonic() < deadline:
            left = max(0.01, deadline - time.monotonic())
            r, _, _ = select.select([self.fd], [], [], left)
            if not r:
                continue
            chunk = os.read(self.fd, 8192)
            if not chunk:
                continue
            buf.extend(chunk)
            text = buf.decode("latin1", "replace")
            if "\r\nOK\r\n" in text or text.endswith("OK\r\n") or "\r\nERROR\r\n" in text or "+CME ERROR:" in text:
                return text
        raise XblSecError(f"AT command timed out: {line!r} (partial={buf[:120]!r})")


_HEX_BYTE_RE = re.compile(r"^[0-9A-Fa-f]{2}(?:\s+[0-9A-Fa-f]{2})*$")


def parse_nandtest_hex(reply: str, expected_len: int) -> bytes:
    """Parse hex bytes returned by `AT+QCFGEXT="nandtest",0,<part>,<off>,<len>`."""
    if "\nERROR" in reply or reply.strip().endswith("ERROR") or "+CME ERROR" in reply:
        raise XblSecError(f"nandtest returned ERROR: {reply.strip()!r}")
    for raw_line in reply.splitlines():
        line = raw_line.strip()
        if not line or line.startswith("AT+") or line == "OK":
            continue
        if line.startswith("+QCFGEXT:"):
            line = line.split(":", 1)[1].strip()
        if _HEX_BYTE_RE.match(line):
            out = bytes.fromhex(line)
            if len(out) == expected_len:
                return out
    raise XblSecError(f"no {expected_len}-byte hex payload in nandtest reply: {reply[:160]!r}")


def extract_xbl_sec_over_at(
    send_at: Callable[[str], str],
    *,
    chunk_size: int = 512,
    log: Callable[[str], None] = print,
) -> bytes:
    """Extract & SHA-384-verify XBL_SEC directly from a running stock BG95-M3 over AT."""
    if not (16 <= chunk_size <= 1000):
        raise ValueError("chunk_size must be in 16..1000")

    # 1. Basic AT & Secure Boot sanity check
    send_at("ATE0")
    sb = send_at("AT+QSECBOOTSTAT?")
    m_sb = re.search(r"\+QSECBOOTSTAT:\s*(\d+)", sb)
    if m_sb and int(m_sb.group(1)) != 0:
        raise XblSecError(
            f"target reports AT+QSECBOOTSTAT? = {m_sb.group(1)} (Secure Boot fused ON); "
            "unsigned custom firmware cannot run on fused modules"
        )

    def read_sbl(offset: int, length: int) -> bytes:
        out = bytearray()
        cur = offset
        rem = length
        while rem > 0:
            take = min(rem, chunk_size)
            last_err: Exception | None = None
            for _attempt in range(3):
                try:
                    rep = send_at(f'AT+QCFGEXT="nandtest",0,sbl,{cur},{take}')
                    out.extend(parse_nandtest_hex(rep, take))
                    last_err = None
                    break
                except Exception as exc:
                    last_err = exc
            if last_err is not None:
                raise XblSecError(f"sbl read failed at {cur:#x}+{take}: {last_err}") from last_err
            cur += take
            rem -= take
        return bytes(out)

    # 2. Read ELF#1 header + PHDR table at sbl+0x2800 (dynamically finds XBL_SEC on any FW rev)
    log("Reading SBL1 ELF#1 header from NAND partition 'sbl'...")
    hdr = read_sbl(SBL_ELF1_OFF, 0x300)
    if hdr[:4] != ELF_MAGIC:
        raise XblSecError(f"expected ELF magic at sbl+{SBL_ELF1_OFF:#x}, got {hdr[:4]!r}")

    e_phoff = struct.unpack_from("<I", hdr, 28)[0]
    e_phentsize, e_phnum = struct.unpack_from("<HH", hdr, 42)
    if e_phentsize != 32 or e_phoff + e_phnum * 32 > len(hdr):
        raise XblSecError(f"SBL1 ELF#1 PHDR table invalid (phoff={e_phoff:#x}, phnum={e_phnum})")

    xbl_ph = None
    for i in range(e_phnum):
        p = struct.unpack_from("<8I", hdr, e_phoff + i * 32)
        if p[0] == 1 and (p[6] & 0x07000000) == 0x05000000 and p[4] >= 0x4000:
            xbl_ph = p
            break
    if xbl_ph is None:
        raise XblSecError("no XBL_SEC (0x05000000) segment found in SBL1 ELF#1")

    p_off, p_fsz = xbl_ph[1], xbl_ph[4]
    guess = SBL_ELF1_OFF + p_off
    # Probe window around guess (sbl1.mbn uses +0x24 relative-offset convention)
    probe = read_sbl(guess, 0x80)
    rel = probe.find(ELF_MAGIC)
    if rel < 0:
        raise XblSecError(f"inner XBL_SEC ELF magic not found near sbl+{guess:#x}")
    xbl_start = guess + rel

    log(f"Extracting XBL_SEC from sbl+{xbl_start:#x} ({p_fsz} B in {chunk_size}-B chunks)...")
    t0 = time.monotonic()
    blob = read_sbl(xbl_start, p_fsz)
    elapsed = time.monotonic() - t0

    info = validate_xbl_sec_bytes(blob)
    log(
        f"Extracted & SHA-384 verified XBL_SEC ({info['size']} B, entry={info['entry']}, "
        f"sha256={info['sha256'][:16]}...) in {elapsed:.1f}s"
    )
    return blob


# ---------------------------------------------------------------------------
# Offline Selftest
# ---------------------------------------------------------------------------

def _build_synthetic_sbl_with_xbl_sec() -> tuple[bytes, bytes]:
    """Build a synthetic SBL1 image containing a valid SHA-384-hashed XBL_SEC inner ELF."""
    # Inner XBL_SEC ELF32: ph[0]=ehdr+phdrs, ph[1]=MBN hash table, ph[2]=code, ph[3]=data
    text = b"\x00\xf0\x20\xe3" * 256  # 1 KiB ARM NOPs
    data = b"\xAA\x55\x11\x22" * 128  # 512 B data
    phnum = 4
    ehdr_sz = 52 + phnum * 32  # 0xB4
    ph1_off = ehdr_sz
    ph1_sz = 0x3000 - ph1_off
    ph2_off = 0x3000
    ph3_off = 0x4000

    ident = b"\x7fELF\x01\x01\x01" + b"\x00" * 9
    ehdr = struct.pack(
        "<16sHHIIIIIHHHHHH",
        ident, 2, 40, 1, XBL_SEC_ENTRY, 52, 0, 0x05000000, 52, 32, phnum, 0, 0, 0,
    )
    ph0 = struct.pack("<8I", 0, 0, 0, 0, ehdr_sz, 0, 0x07000000, 0)
    ph1 = struct.pack("<8I", 0, ph1_off, 0x0861B000, 0x0861B000, ph1_sz, 0x3000, 0x02200000, 0x1000)
    ph2 = struct.pack("<8I", 1, ph2_off, XBL_SEC_ENTRY, XBL_SEC_ENTRY, len(text), len(text), 5, 0x1000)
    ph3 = struct.pack("<8I", 1, ph3_off, 0x08610000, 0x08610000, len(data), len(data), 6, 0x1000)
    hdr_blk = ehdr + ph0 + ph1 + ph2 + ph3

    ph1_buf = bytearray(b"\xFF" * ph1_sz)
    ph1_buf[0:MBN_HASH_TABLE_OFF] = b"\x00" * MBN_HASH_TABLE_OFF
    slots = [
        hashlib.sha384(hdr_blk).digest(),
        b"\x00" * SHA384_LEN,
        hashlib.sha384(text).digest(),
        hashlib.sha384(data).digest(),
    ]
    for idx, sl in enumerate(slots):
        off = MBN_HASH_TABLE_OFF + idx * SHA384_LEN
        ph1_buf[off : off + SHA384_LEN] = sl

    xbl = bytearray(ph3_off + len(data))
    xbl[0:ehdr_sz] = hdr_blk
    xbl[ph1_off : ph1_off + ph1_sz] = ph1_buf
    xbl[ph2_off : ph2_off + len(text)] = text
    xbl[ph3_off : ph3_off + len(data)] = data
    xbl_bytes = bytes(xbl)

    # Outer SBL1 image: 0x2800 header + ELF#1 with XBL_SEC at relative offset + 0x24
    sbl_xbl_off = 0x10000
    sbl_ph_off = sbl_xbl_off - SBL_ELF1_OFF - 0x24
    sbl_ehdr = struct.pack(
        "<16sHHIIIIIHHHHHH",
        ident, 2, 40, 1, 0x08C1EE38, 52, 0, 0, 52, 32, 3, 0, 0, 0,
    )
    sbl_ph0 = struct.pack("<8I", 0, 0, 0, 0, 52 + 96, 0, 0x07000000, 0)
    sbl_ph1 = struct.pack("<8I", 0, 0x1000, 0x81E51000, 0x81E51000, 0x1000, 0x2000, 0x02200000, 0x1000)
    sbl_ph2 = struct.pack("<8I", 1, sbl_ph_off, XBL_SEC_PADDR, XBL_SEC_PADDR, len(xbl_bytes), len(xbl_bytes), XBL_SEC_FLAGS, 0x1000)

    sbl = bytearray(sbl_xbl_off + len(xbl_bytes))
    sbl[SBL_ELF1_OFF : SBL_ELF1_OFF + 52 + 96] = sbl_ehdr + sbl_ph0 + sbl_ph1 + sbl_ph2
    sbl[sbl_xbl_off : sbl_xbl_off + len(xbl_bytes)] = xbl_bytes
    return bytes(sbl), xbl_bytes


def run_selftest() -> int:
    sbl_img, expected_xbl = _build_synthetic_sbl_with_xbl_sec()

    # 1. Direct file extraction (sbl1.mbn style + standalone style)
    got1 = extract_xbl_sec_from_bytes(sbl_img)
    assert got1 == expected_xbl, "file extraction from synthetic sbl mismatch"
    got2 = extract_xbl_sec_from_bytes(expected_xbl)
    assert got2 == expected_xbl, "standalone xbl_sec validation mismatch"

    # 2. Tamper rejection
    tampered = bytearray(expected_xbl)
    tampered[0x3010] ^= 0xFF
    try:
        validate_xbl_sec_bytes(bytes(tampered))
        raise AssertionError("tampered XBL_SEC should have been rejected")
    except XblSecError:
        pass

    # 3. Mock AT extraction over `AT+QCFGEXT="nandtest",0,sbl,...`
    def mock_at(cmd: str) -> str:
        if cmd == "ATE0":
            return "\r\nOK\r\n"
        if cmd == "AT+QSECBOOTSTAT?":
            return "\r\n+QSECBOOTSTAT: 0\r\n\r\nOK\r\n"
        m = re.match(r'^AT\+QCFGEXT="nandtest",0,sbl,(\d+),(\d+)$', cmd)
        if m:
            off, ln = int(m.group(1)), int(m.group(2))
            chunk = sbl_img[off : off + ln]
            hex_str = " ".join(f"{b:02X}" for b in chunk)
            return f"\r\n{hex_str}\r\n\r\nOK\r\n"
        return "\r\nERROR\r\n"

    got3 = extract_xbl_sec_over_at(mock_at, chunk_size=512, log=lambda _s: None)
    assert got3 == expected_xbl, "mock AT extraction mismatch"

    print("bg95_extract_xbl_sec.py --selftest: ALL CHECKS PASS")
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description="Extract & SHA-384-verify Qualcomm XBL_SEC from a stock BG95-M3 or sbl.bin"
    )
    ap.add_argument("--selftest", action="store_true", help="run offline unit tests")
    ap.add_argument("--from-file", type=Path, help="extract offline from sbl.bin / sbl1.mbn / firehose ELF")
    ap.add_argument("--at-port", help="stock BG95-M3 AT ttyUSB path (auto-detected if omitted)")
    ap.add_argument("--chunk-size", type=int, default=512, help="AT nandtest read chunk size (default 512)")
    ap.add_argument("--out", type=Path, help="output path for extracted xbl_sec.bin")
    args = ap.parse_args(argv)

    if args.selftest:
        return run_selftest()
    if not args.out:
        ap.error("--out is required unless --selftest is given")

    try:
        if args.from_file:
            blob = extract_xbl_sec_from_bytes(args.from_file.read_bytes())
            info = validate_xbl_sec_bytes(blob)
            print(
                f"Extracted XBL_SEC from {args.from_file} "
                f"({info['size']} B, entry={info['entry']}, sha256={info['sha256']})"
            )
        else:
            port = args.at_port or find_stock_at_port()
            if not port:
                raise XblSecError(
                    "stock BG95-M3 AT port (2c7c:0700 iface 02) not found; "
                    "pass --at-port /dev/ttyUSBX or --from-file <sbl.bin>"
                )
            print(f"Opening stock BG95-M3 AT port {port}...")
            link = PosixAtLink(port).open()
            try:
                blob = extract_xbl_sec_over_at(link.cmd, chunk_size=args.chunk_size)
            finally:
                link.close()
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_bytes(blob)
        print(f"Wrote {args.out} ({len(blob)} B)")
        return 0
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
