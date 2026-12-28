#!/usr/bin/env python3
"""bg95_safe_firehose.py -- Allowlist-locked Sahara + Firehose Backup/Flash/Rollback Tool.

Pure Python 3 + pyusb (lazy-imported; `--selftest` is 100% offline with zero USB/tty I/O).

Enforces strict non-bypassable silicon safety invariants for BG95-M3 (MDM9205):
  1. HARD PARTITION ALLOWLIST: ONLY `apps` (sectors 19072..21311, 2240 sectors)
     and `qdsp` (sectors 10112..15999, 5888 sectors) may EVER be erased or
     programmed. Boot chain (`sbl`, `mibib`, `tz`, `rpm`, `tz_devcfg`),
     NV/calibration (`efs2`, `efs2_factory`, `efs2apps`, `efs2apps_factory`),
     and security (`multi_image`, `secdata`) are unconditionally locked out.
  2. NO BARE `<erase/>`: Every `<erase>` must carry explicit 2K/128K NAND
     geometry (`SECTOR_SIZE_IN_BYTES="2048"`, `PAGES_PER_BLOCK="64"`,
     `physical_partition_number="0"`) matching an allowlisted partition exactly.
  3. MANDATORY VERIFIED BACKUP GATE: `flash` and `rollback` refuse to run
     unless `<backup-dir>/backup_sha256.json` exists and passes SHA-256
     verification for all 14 critical partitions via `verify_backup_and_rollback.py`.
  4. MANDATORY MBN VALIDATION GATE: Every `.mbn` passed to `flash` must pass
     `packaging/validate.py` and fit inside its target partition.
  5. MANDATORY READ-BACK SHA-256 VERIFICATION: Immediately after every
     `<program>`, the written sectors are read back via `<read>` and asserted
     byte-for-byte SHA-256 identical to the 0xFF-padded image. `<power value="reset"/>`
     is NEVER sent unless read-back verification passes.

Usage:
  bg95_safe_firehose.py --selftest
  bg95_safe_firehose.py backup   --out-dir <dir> [--loader <prog_firehose.elf>]
  bg95_safe_firehose.py flash    --backup-dir <dir> [--apps <apps.mbn>] [--qdsp <qdsp6sw.mbn>] [--loader ...] [--reset]
  bg95_safe_firehose.py rollback --backup-dir <dir> [--only apps|qdsp|both] [--loader ...] [--reset]
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import struct
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
import zlib
from pathlib import Path
from typing import Callable, Iterable

FW_ROOT = Path(__file__).resolve().parents[1]
PACKAGING_DIR = FW_ROOT / "packaging"
TOOLS_DIR = FW_ROOT / "tools"
for _p in (PACKAGING_DIR, TOOLS_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import bg95_extract_xbl_sec as xbl_ext  # noqa: E402
import layout  # noqa: E402
import mkimage  # noqa: E402
import validate  # noqa: E402
import verify_backup_and_rollback as vbr  # noqa: E402

# ---------------------------------------------------------------------------
# Constants & Hard Safety Allowlist
# ---------------------------------------------------------------------------

SECTOR_SIZE = layout.SECTOR_SIZE  # 2048
PAGES_PER_BLOCK = 64              # 128 KiB erase block
NAND_ERASE_BYTE = 0xFF
DEFAULT_MAX_PAYLOAD = 16384       # 16 KiB (MDM9205 Firehose SRAM limit)

USB_VID_QCOM = 0x05C6
USB_PID_EDL = 0x9008
USB_VID_QUECTEL = 0x2C7C
USB_PID_STOCK = 0x0700
USB_PID_BG95SDR = 0x0795
USB_BCD_FLASHER = 0x0196
BULK_ATTR = 2

# DIAG software-EDL trigger frame (`4B 65 01 00` + CRC-16 + HDLC flag)
DIAG_EDL_CMD = bytes([0x4B, 0x65, 0x01, 0x00, 0x54, 0x0F, 0x7E])

# Open-source BG95SDR Flasher (`BFL1`) USB protocol constants
BFL1_MAGIC = b"BFL1"
BFL1_OP_INFO = 0x0001
BFL1_OP_READ_SECTORS = 0x0002
BFL1_OP_ERASE_BLOCK = 0x0003
BFL1_OP_WRITE_SECTOR = 0x0004
BFL1_OP_CHECK_BBM = 0x0005
BFL1_OP_REBOOT = 0x0006
BFL1_ERASE_KEY = 0x45524153  # "ERAS"
BFL1_MAX_READ_SECTORS = 64
BFL1_STATUS_OK = 0x0000
BFL1_STATUS_FORBIDDEN = 0xE003

# Sahara v2 command IDs
SAHARA_HELLO = 0x01
SAHARA_HELLO_RESP = 0x02
SAHARA_READ_DATA = 0x03
SAHARA_END_IMAGE_TX = 0x04
SAHARA_DONE = 0x05
SAHARA_DONE_RESP = 0x06
SAHARA_RESET = 0x07
SAHARA_RESET_RESP = 0x08
SAHARA_64_READ_DATA = 0x12

SAHARA_VERSION = 2
SAHARA_VERSION_MIN = 1
SAHARA_MODE_IMAGE_TX = 0
SAHARA_MAX_READ = 0x100000

# Hard allowlist: ONLY `apps` and `qdsp` may EVER be erased or programmed.
ALLOWLIST_PARTITIONS: dict[str, tuple[int, int, int, str]] = {
    # name: (start_sector, num_partition_sectors, last_sector, expected_machine)
    "apps": (19072, 2240, 21311, "arm"),
    "qdsp": (10112, 5888, 15999, "hexagon"),
}

# Cross-check hardcoded allowlist geometry against `packaging/layout.py` at import time.
for _name, (_s0, _cnt, _last, _mach) in ALLOWLIST_PARTITIONS.items():
    _p = layout.get(_name)
    assert _p.start_sector == _s0, f"layout mismatch for {_name} start_sector"
    assert _p.sectors == _cnt, f"layout mismatch for {_name} sectors"
    assert _p.end_sector - 1 == _last, f"layout mismatch for {_name} last_sector"
    assert _name in vbr.FLASH_ALLOWLIST, f"{_name} not in verify_backup_and_rollback.FLASH_ALLOWLIST"

CONFIGURE_XML = (
    '<?xml version="1.0" encoding="UTF-8" ?>'
    '<data><configure MemoryName="nand" Verbose="0" AlwaysValidate="0"'
    ' MaxPayloadSizeToTargetInBytes="16384" ZlpAwareHost="1"'
    ' SkipStorageInit="0" /></data>'
)

POWER_RESET_XML = (
    '<?xml version="1.0" encoding="UTF-8" ?>'
    '<data><power value="reset" /></data>'
)


# ---------------------------------------------------------------------------
# Exceptions
# ---------------------------------------------------------------------------

class FirehoseToolError(RuntimeError):
    """Base error for safe Firehose operations."""


class SafetyViolationError(PermissionError):
    """Raised when any allowlist, erase, backup, or validation safety gate rejects an action."""


class SaharaProtocolError(FirehoseToolError):
    """Sahara framing or status error."""


class FirehoseProtocolError(FirehoseToolError):
    """Firehose XML/NAK/framing error."""


class VerificationError(FirehoseToolError):
    """Read-back SHA-256 verification failure."""


class TransportTimeout(FirehoseToolError):
    """USB bulk transfer timeout."""


# ---------------------------------------------------------------------------
# Helpers & XML Safety Firewall
# ---------------------------------------------------------------------------

def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def sha256_file(path: Path) -> str:
    return vbr.sha256_file(path)


def pad_nand_sectors(data: bytes, sector_size: int = SECTOR_SIZE) -> bytes:
    """Pad `data` to a 2048-byte NAND sector boundary with 0xFF."""
    if not data:
        raise ValueError("payload must not be empty")
    rem = len(data) % sector_size
    if rem == 0:
        return data
    return data + bytes([NAND_ERASE_BYTE]) * (sector_size - rem)


def assert_allowlisted_partition(name: str) -> tuple[int, int, int, str]:
    if name not in ALLOWLIST_PARTITIONS:
        raise SafetyViolationError(
            f"REFUSED: partition {name!r} is NOT in hard allowlist "
            f"{sorted(ALLOWLIST_PARTITIONS)}. Only 'apps' and 'qdsp' may ever be modified."
        )
    return ALLOWLIST_PARTITIONS[name]


def build_read_xml(start_sector: int, num_sectors: int, filename: str = "read.bin") -> str:
    if start_sector < 0 or num_sectors <= 0 or start_sector + num_sectors > layout.TOTAL_SECTORS:
        raise SafetyViolationError(
            f"REFUSED: <read> range [{start_sector}, +{num_sectors}) out of 64 MiB NAND bounds"
        )
    last_sector = start_sector + num_sectors - 1
    return (
        '<?xml version="1.0" encoding="UTF-8" ?>'
        f'<data><read SECTOR_SIZE_IN_BYTES="{SECTOR_SIZE}" PAGES_PER_BLOCK="{PAGES_PER_BLOCK}" '
        f'physical_partition_number="0" start_sector="{start_sector}" '
        f'num_partition_sectors="{num_sectors}" last_sector="{last_sector}" '
        f'filename="{filename}" /></data>'
    )


def build_erase_xml(part_name: str) -> str:
    start_sector, num_sectors, last_sector, _ = assert_allowlisted_partition(part_name)
    return (
        '<?xml version="1.0" encoding="UTF-8" ?>'
        f'<data><erase SECTOR_SIZE_IN_BYTES="{SECTOR_SIZE}" PAGES_PER_BLOCK="{PAGES_PER_BLOCK}" '
        f'physical_partition_number="0" start_sector="{start_sector}" '
        f'num_partition_sectors="{num_sectors}" last_sector="{last_sector}" /></data>'
    )


def build_program_xml(part_name: str, num_written_sectors: int, filename: str) -> str:
    start_sector, max_sectors, _, _ = assert_allowlisted_partition(part_name)
    if num_written_sectors <= 0 or num_written_sectors > max_sectors:
        raise SafetyViolationError(
            f"REFUSED: <program> for {part_name!r} requests {num_written_sectors} sectors "
            f"(allowed 1..{max_sectors})"
        )
    last_sector = start_sector + num_written_sectors - 1
    return (
        '<?xml version="1.0" encoding="UTF-8" ?>'
        f'<data><program SECTOR_SIZE_IN_BYTES="{SECTOR_SIZE}" PAGES_PER_BLOCK="{PAGES_PER_BLOCK}" '
        f'physical_partition_number="0" file_sector_offset="0" '
        f'filename="{filename}" label="{part_name}" '
        f'start_sector="{start_sector}" num_partition_sectors="{num_written_sectors}" '
        f'last_sector="{last_sector}" /></data>'
    )


def assert_safe_firehose_xml(xml_text: str, *, allow_reset: bool = False) -> None:
    """Non-bypassable Firehose XML safety firewall checked before EVERY USB write."""
    try:
        root = ET.fromstring(xml_text)
    except ET.ParseError as exc:
        raise SafetyViolationError(f"REFUSED: malformed Firehose XML: {exc}") from exc
    if root.tag != "data":
        raise SafetyViolationError(f"REFUSED: unexpected Firehose root <{root.tag}>")

    children = list(root)
    if not children:
        raise SafetyViolationError("REFUSED: empty <data/> Firehose command")

    allowed_erase_geoms = {
        (s0, cnt, last) for (s0, cnt, last, _) in ALLOWLIST_PARTITIONS.values()
    }

    for elem in children:
        tag = elem.tag
        if tag in ("configure", "nop", "getstorageinfo"):
            continue
        elif tag == "read":
            if elem.attrib.get("SECTOR_SIZE_IN_BYTES") != str(SECTOR_SIZE):
                raise SafetyViolationError("REFUSED: <read> missing SECTOR_SIZE_IN_BYTES=2048")
            try:
                s0 = int(elem.attrib["start_sector"])
                cnt = int(elem.attrib["num_partition_sectors"])
            except (KeyError, ValueError) as exc:
                raise SafetyViolationError(f"REFUSED: <read> invalid sector bounds: {exc}") from exc
            if s0 < 0 or cnt <= 0 or s0 + cnt > layout.TOTAL_SECTORS:
                raise SafetyViolationError(f"REFUSED: <read> out of NAND bounds ({s0}, +{cnt})")
        elif tag == "erase":
            # NEVER allow bare <erase/> or missing attributes (bare <erase/> wipes full NAND!)
            required = (
                "SECTOR_SIZE_IN_BYTES",
                "PAGES_PER_BLOCK",
                "physical_partition_number",
                "start_sector",
                "num_partition_sectors",
                "last_sector",
            )
            missing = [k for k in required if k not in elem.attrib]
            if missing:
                raise SafetyViolationError(
                    f"REFUSED: bare or incomplete <erase> missing {missing}; full-NAND wipe blocked!"
                )
            if (
                elem.attrib["SECTOR_SIZE_IN_BYTES"] != str(SECTOR_SIZE)
                or elem.attrib["PAGES_PER_BLOCK"] != str(PAGES_PER_BLOCK)
                or elem.attrib["physical_partition_number"] != "0"
            ):
                raise SafetyViolationError(
                    f"REFUSED: <erase> has non-2K/128K NAND geometry: {elem.attrib}"
                )
            try:
                geom = (
                    int(elem.attrib["start_sector"]),
                    int(elem.attrib["num_partition_sectors"]),
                    int(elem.attrib["last_sector"]),
                )
            except ValueError as exc:
                raise SafetyViolationError(f"REFUSED: <erase> non-integer sectors: {exc}") from exc
            if geom not in allowed_erase_geoms:
                raise SafetyViolationError(
                    f"REFUSED: <erase> geometry {geom} is outside allowlist {sorted(allowed_erase_geoms)}"
                )
        elif tag == "program":
            label = elem.attrib.get("label", "")
            s0_allow, max_cnt, last_allow, _ = assert_allowlisted_partition(label)
            if (
                elem.attrib.get("SECTOR_SIZE_IN_BYTES") != str(SECTOR_SIZE)
                or elem.attrib.get("PAGES_PER_BLOCK") != str(PAGES_PER_BLOCK)
                or elem.attrib.get("physical_partition_number") != "0"
            ):
                raise SafetyViolationError(
                    f"REFUSED: <program> for {label!r} missing required 2K/128K NAND geometry"
                )
            try:
                s0 = int(elem.attrib["start_sector"])
                cnt = int(elem.attrib["num_partition_sectors"])
                last = int(elem.attrib["last_sector"])
            except (KeyError, ValueError) as exc:
                raise SafetyViolationError(f"REFUSED: <program> invalid sector attributes: {exc}") from exc
            if s0 != s0_allow or cnt <= 0 or cnt > max_cnt or last != s0 + cnt - 1 or last > last_allow:
                raise SafetyViolationError(
                    f"REFUSED: <program> range ({s0}, +{cnt}, last={last}) violates "
                    f"{label!r} bounds ({s0_allow}, max={max_cnt}, last={last_allow})"
                )
        elif tag == "power":
            if not allow_reset or elem.attrib.get("value") != "reset":
                raise SafetyViolationError(
                    f"REFUSED: <power {elem.attrib}> not permitted here (allow_reset={allow_reset})"
                )
        else:
            raise SafetyViolationError(f"REFUSED: disallowed Firehose XML command <{tag}>")


def verify_backup_gate(backup_dir: Path) -> Path:
    """Mandatory backup verification gate before any flash or rollback."""
    manifest_path = backup_dir / "backup_sha256.json"
    if not manifest_path.is_file():
        raise SafetyViolationError(
            f"REFUSED: backup manifest missing at {manifest_path}. "
            "Run `bg95_safe_firehose.py backup --out-dir <dir>` first!"
        )
    ok, errs = vbr.verify_backup_manifest(backup_dir, manifest_path)
    if not ok:
        raise SafetyViolationError(
            "REFUSED: backup verification FAILED for critical partitions:\n  - "
            + "\n  - ".join(errs)
        )
    return manifest_path


def validate_mbn_for_partition(part_name: str, image_path: Path) -> bytes:
    """Validate an MBN against `packaging/validate.py` and partition bounds, returning raw bytes."""
    _, max_sectors, _, expected_machine = assert_allowlisted_partition(part_name)
    if not image_path.is_file():
        raise SafetyViolationError(f"REFUSED: image file not found: {image_path}")
    raw = image_path.read_bytes()
    max_bytes = max_sectors * SECTOR_SIZE
    if len(raw) == 0 or len(raw) > max_bytes:
        raise SafetyViolationError(
            f"REFUSED: {image_path} size {len(raw)} B out of range for {part_name} (1..{max_bytes} B)"
        )
    rep = validate.validate_bytes(
        raw,
        str(image_path),
        machine=expected_machine,
        partition=part_name,
        check_signature=False,
    )
    if not rep.ok:
        fails = "; ".join(f"{c.name}: {c.detail}" for c in rep.failures)
        raise SafetyViolationError(f"REFUSED: validate.py rejected {image_path}: {fails}")
    return raw


# ---------------------------------------------------------------------------
# USB Bulk Transport (pyusb, lazy-imported only when opening real USB)
# ---------------------------------------------------------------------------

def zlp_needed(nbytes: int, max_packet: int, aware: bool = True) -> bool:
    return bool(aware and max_packet > 0 and nbytes > 0 and nbytes % max_packet == 0)


def _choose_bulk_endpoints(endpoints: Iterable) -> tuple[object | None, object | None]:
    out_ep = in_ep = None
    for ep in endpoints:
        if (getattr(ep, "bmAttributes", 0) & 0x03) != BULK_ATTR:
            continue
        if ep.bEndpointAddress & 0x80:
            if in_ep is None or ep.wMaxPacketSize > in_ep.wMaxPacketSize:
                in_ep = ep
        else:
            if out_ep is None or ep.wMaxPacketSize > out_ep.wMaxPacketSize:
                out_ep = ep
    return out_ep, in_ep


class UsbBulkTransport:
    """pyusb bulk transport for 05c6:9008 Sahara/Firehose/BFL1."""

    def __init__(
        self,
        vid: int = USB_VID_QCOM,
        pid: int = USB_PID_EDL,
        bcd_device: int | None = None,
        timeout: float = 20.0,
        zlp_aware: bool = True,
        log: Callable[[str], None] = print,
    ):
        self.vid = vid
        self.pid = pid
        self.bcd_device = bcd_device
        self.timeout = timeout
        self.zlp_aware = zlp_aware
        self.log = log
        self.dev = None
        self.ep_in = None
        self.ep_out = None
        self.maxpacket_in = 512
        self.maxpacket_out = 512
        self._detached: list[int] = []
        self._rx_buf = bytearray()

    def open(self, retries: int = 8, delay: float = 0.5) -> "UsbBulkTransport":
        import usb.core  # lazy import: --selftest never loads libusb
        import usb.util

        def _match(d) -> bool:
            return self.bcd_device is None or int(getattr(d, "bcdDevice", -1)) == self.bcd_device

        dev = None
        for attempt in range(retries):
            dev = usb.core.find(idVendor=self.vid, idProduct=self.pid, custom_match=_match)
            if dev is not None:
                break
            if attempt + 1 < retries:
                self.log(f"waiting for {self.vid:04x}:{self.pid:04x} ({attempt + 1}/{retries})...")
                time.sleep(delay)
        if dev is None:
            raise FirehoseToolError(f"USB device {self.vid:04x}:{self.pid:04x} not found")
        self.dev = dev

        # Detach kernel driver (e.g. qcserial) if bound before claiming interface.
        try:
            cfg = dev.get_active_configuration()
        except usb.core.USBError:
            dev.set_configuration()
            cfg = dev.get_active_configuration()

        for intf in cfg:
            try:
                if dev.is_kernel_driver_active(intf.bInterfaceNumber):
                    dev.detach_kernel_driver(intf.bInterfaceNumber)
                    self._detached.append(intf.bInterfaceNumber)
            except (NotImplementedError, usb.core.USBError):
                pass

        eps = [ep for intf in cfg for ep in intf]
        self.ep_out, self.ep_in = _choose_bulk_endpoints(eps)
        if self.ep_out is None or self.ep_in is None:
            raise FirehoseToolError("no bulk IN/OUT endpoints on 05c6:9008")
        self.maxpacket_out = int(self.ep_out.wMaxPacketSize)
        self.maxpacket_in = int(self.ep_in.wMaxPacketSize)
        self.log(
            f"USB {self.vid:04x}:{self.pid:04x} opened "
            f"(ep_out=0x{self.ep_out.bEndpointAddress:02x} mps={self.maxpacket_out}, "
            f"ep_in=0x{self.ep_in.bEndpointAddress:02x} mps={self.maxpacket_in})"
        )
        return self

    def write(self, data: bytes, zlp: bool | None = None) -> None:
        import usb.core

        timeout_ms = max(1000, int(self.timeout * 1000))
        try:
            self.dev.write(self.ep_out, data, timeout=timeout_ms)
        except usb.core.USBError as exc:
            raise FirehoseToolError(f"bulk write failed: {exc}") from exc
        aware = self.zlp_aware if zlp is None else zlp
        if zlp_needed(len(data), self.maxpacket_out, aware):
            try:
                self.dev.write(self.ep_out, b"", timeout=timeout_ms)
            except usb.core.USBError as exc:
                raise FirehoseToolError(f"ZLP write failed: {exc}") from exc

    def read_some(self, size: int, timeout: float) -> bytes:
        import usb.core

        if self._rx_buf:
            take = min(size, len(self._rx_buf))
            out = bytes(self._rx_buf[:take])
            del self._rx_buf[:take]
            return out

        mps = max(512, self.maxpacket_in)
        req_len = ((max(size, mps) + mps - 1) // mps) * mps
        try:
            chunk = self.dev.read(self.ep_in, req_len, timeout=max(1, int(timeout * 1000)))
            raw = bytes(chunk or b"")
        except usb.core.USBTimeoutError:
            return b""
        except usb.core.USBError as exc:
            if getattr(exc, "errno", None) in (110, 60):
                return b""
            raise FirehoseToolError(f"bulk read failed: {exc}") from exc
        if len(raw) <= size:
            return raw
        self._rx_buf.extend(raw[size:])
        return raw[:size]

    def read_exact(self, size: int, timeout: float | None = None) -> bytes:
        timeout = self.timeout if timeout is None else timeout
        out = bytearray()
        deadline = time.monotonic() + timeout
        while len(out) < size:
            left = deadline - time.monotonic()
            if left <= 0:
                raise TransportTimeout(f"timeout reading {size} B (got {len(out)} B)")
            chunk = self.read_some(min(size - len(out), 1 << 20), max(0.05, left))
            if chunk:
                out.extend(chunk)
        return bytes(out)

    def close(self) -> None:
        if self.dev is None:
            return
        try:
            import usb.util

            usb.util.dispose_resources(self.dev)
        except Exception:
            pass
        self.dev = None
        self._detached.clear()


# ---------------------------------------------------------------------------
# Sahara Programmer Uploader
# ---------------------------------------------------------------------------

def _sahara_packet(cmd: int, payload: bytes = b"") -> bytes:
    return struct.pack("<II", cmd, 8 + len(payload)) + payload


class SaharaUploader:
    def __init__(self, link, log: Callable[[str], None] = print, timeout: float = 15.0):
        self.link = link
        self.log = log
        self.timeout = timeout

    def _read_packet(self, timeout: float | None = None) -> tuple[int, bytes]:
        hdr = self.link.read_exact(8, timeout if timeout is not None else self.timeout)
        cmd, length = struct.unpack_from("<II", hdr, 0)
        if length < 8 or length > 0x1000000:
            raise SaharaProtocolError(f"invalid Sahara length {length:#x} for cmd 0x{cmd:02x}")
        payload = self.link.read_exact(length - 8, timeout if timeout is not None else self.timeout) if length > 8 else b""
        return cmd, payload

    def try_upload_programmer(self, loader_path: Path, hello_timeout: float = 1.5) -> bool:
        """If target is in Sahara mode, upload `loader_path` and return True.

        If no Sahara HELLO arrives within `hello_timeout`, returns False so the
        caller can attach directly to an already-running Firehose programmer.
        """
        hdr = self.link.read_some(8, timeout=hello_timeout)
        if not hdr:
            self.log("no Sahara HELLO received; assuming Firehose programmer is already active")
            return False
        if hdr.startswith((b"<?xm", b"<dat")):
            if hasattr(self.link, "_rx_buf"):
                self.link._rx_buf = bytearray(hdr) + self.link._rx_buf
            self.log("Firehose XML banner detected; Firehose programmer is already active")
            return False
        if len(hdr) < 8:
            hdr += self.link.read_exact(8 - len(hdr), self.timeout)
        cmd, length = struct.unpack_from("<II", hdr, 0)
        if cmd != SAHARA_HELLO or length < 32 or length > 0x100:
            raise SaharaProtocolError(f"expected SAHARA_HELLO (0x01), got cmd=0x{cmd:02x} len={length}")
        payload = self.link.read_exact(length - 8, self.timeout)
        version, version_min, _max_cmd, mode = struct.unpack_from("<IIII", payload, 0)
        self.log(f"Sahara HELLO v{version}/min{version_min} mode={mode}")

        resp = _sahara_packet(
            SAHARA_HELLO_RESP,
            struct.pack("<10I", min(version, SAHARA_VERSION), SAHARA_VERSION_MIN, 0, SAHARA_MODE_IMAGE_TX, 0, 0, 0, 0, 0, 0),
        )
        self.link.write(resp, zlp=False)

        blob = loader_path.read_bytes()
        if not blob:
            raise SaharaProtocolError(f"loader ELF is empty: {loader_path}")
        self.log(f"Sahara uploading {loader_path.name} ({len(blob)} B)...")
        served = 0
        while True:
            cmd, payload = self._read_packet(max(self.timeout, 30.0))
            if cmd == SAHARA_READ_DATA:
                _img_id, off, dlen = struct.unpack_from("<III", payload, 0)
                if dlen == 0 or off + dlen > len(blob):
                    raise SaharaProtocolError(f"READ_DATA out of bounds: {off:#x}+{dlen:#x} > {len(blob):#x}")
                self.link.write(blob[off : off + dlen], zlp=False)
                served += dlen
            elif cmd == SAHARA_64_READ_DATA:
                _img_id, off, dlen = struct.unpack_from("<QQQ", payload, 0)
                if dlen == 0 or off + dlen > len(blob):
                    raise SaharaProtocolError(f"READ_DATA64 out of bounds: {off:#x}+{dlen:#x} > {len(blob):#x}")
                self.link.write(blob[off : off + dlen], zlp=False)
                served += dlen
            elif cmd == SAHARA_END_IMAGE_TX:
                img_id, status = struct.unpack_from("<II", payload, 0)
                if status != 0:
                    raise SaharaProtocolError(f"Sahara END_IMAGE_TX error img={img_id} status=0x{status:x}")
                self.link.write(_sahara_packet(SAHARA_DONE), zlp=False)
                dcmd, dpay = self._read_packet(max(self.timeout, 30.0))
                if dcmd != SAHARA_DONE_RESP:
                    raise SaharaProtocolError(f"expected SAHARA_DONE_RESP (0x06), got 0x{dcmd:02x}")
                dstatus = struct.unpack_from("<I", dpay, 0)[0] if len(dpay) >= 4 else 0
                # SAHARA_DONE_RESP image_tx_status: 0 = pending, 1 = complete (both OK).
                if dstatus not in (0, 1):
                    raise SaharaProtocolError(f"SAHARA_DONE_RESP status=0x{dstatus:x}")
                self.log(f"Sahara upload complete ({served} B served); Firehose starting")
                return True
            else:
                raise SaharaProtocolError(f"unexpected Sahara cmd 0x{cmd:02x} during programmer upload")


# ---------------------------------------------------------------------------
# Allowlist-Locked Firehose Client
# ---------------------------------------------------------------------------

def _firehose_response_end(buf: bytes) -> int | None:
    text = buf.decode("latin1", "replace")
    i = text.find("</data>")
    if i >= 0:
        return i + len("</data>")
    if text.find("<data") >= 0:
        return None
    j = text.find("<response")
    if j < 0:
        return None
    k = text.find(">", j)
    if k < 0:
        return None
    if text[k - 1] == "/":
        return k + 1
    end = text.find("</response>", k)
    return end + len("</response>") if end >= 0 else None


def _parse_firehose_xml(text: str) -> dict:
    value = None
    m = re.search(r'<response\b[^>]*\bvalue\s*=\s*"([A-Za-z]+)"', text)
    if m:
        value = m.group(1).upper()
    attrs: dict[str, str] = {}
    for k, v in re.findall(r'(\w+)\s*=\s*"([^"]*)"', text):
        attrs.setdefault(k, v)
    logs = re.findall(r'<log\b[^>]*value\s*=\s*"([^"]*)"', text)
    logs += re.findall(r"<log\b[^>]*>(.*?)</log>", text, re.S)
    return {"value": value, "attrs": attrs, "logs": logs, "raw": text}


class SafeFirehoseClient:
    """Allowlist-locked Firehose client with mandatory XML firewall and read-back verify."""

    def __init__(self, link, log: Callable[[str], None] = print, timeout: float = 60.0):
        self.link = link
        self.log = log
        self.timeout = timeout
        self.max_payload = DEFAULT_MAX_PAYLOAD
        self._buf = b""

    def _read_next_packet(self, timeout: float | None = None) -> dict:
        timeout = self.timeout if timeout is None else timeout
        deadline = time.monotonic() + timeout
        while True:
            end = _firehose_response_end(self._buf)
            if end is not None:
                text = self._buf[:end].decode("latin1", "replace")
                self._buf = self._buf[end:]
                return _parse_firehose_xml(text)
            left = deadline - time.monotonic()
            if left <= 0:
                raise TransportTimeout(
                    f"timed out waiting for Firehose XML response ({len(self._buf)} B buffered)"
                )
            chunk = self.link.read_some(65536, max(0.05, left))
            if chunk:
                self._buf += chunk

    def _read_response(self, timeout: float | None = None) -> dict:
        """Consume any leading `<log>` packets until a `<response value="ACK|NAK">` arrives."""
        deadline = time.monotonic() + (self.timeout if timeout is None else timeout)
        while True:
            left = deadline - time.monotonic()
            if left <= 0:
                raise TransportTimeout("timed out waiting for Firehose <response>")
            pkt = self._read_next_packet(left)
            if pkt["value"] is not None:
                return pkt

    def _take_raw(self, size: int, timeout: float | None = None) -> bytes:
        timeout = self.timeout if timeout is None else timeout
        out = bytearray()
        if self._buf:
            take = min(size, len(self._buf))
            out.extend(self._buf[:take])
            self._buf = self._buf[take:]
        if len(out) < size:
            out.extend(self.link.read_exact(size - len(out), timeout))
        return bytes(out)

    def send_xml(self, xml_text: str, *, allow_reset: bool = False, timeout: float | None = None) -> dict:
        assert_safe_firehose_xml(xml_text, allow_reset=allow_reset)
        self.link.write(xml_text.encode("utf-8"))
        resp = self._read_response(timeout)
        if resp["value"] != "ACK":
            logs = "; ".join(resp["logs"][:4])
            raise FirehoseProtocolError(f"Firehose NAK/error ({resp['value']}): {logs or resp['raw']}")
        return resp

    def drain_startup_logs(self) -> int:
        """Drain unsolicited Firehose startup `<log>` XML packets before `<configure>`."""
        drained = 0
        self._buf = b""
        for _ in range(64):
            chunk = self.link.read_some(4096, timeout=0.25)
            if not chunk:
                break
            drained += 1
        if drained:
            self.log(f"drained {drained} Firehose startup banner packet(s)")
        return drained

    def configure(self) -> dict:
        self.drain_startup_logs()
        resp = self.send_xml(CONFIGURE_XML)
        if "MaxPayloadSizeToTargetInBytes" in resp["attrs"]:
            try:
                negotiated = int(resp["attrs"]["MaxPayloadSizeToTargetInBytes"])
                aligned = max(SECTOR_SIZE, (negotiated // SECTOR_SIZE) * SECTOR_SIZE)
                self.max_payload = min(DEFAULT_MAX_PAYLOAD, aligned)
            except ValueError:
                pass
        self.log(f"Firehose configured: MemoryName=nand, MaxPayload={self.max_payload} B, ZlpAwareHost=1")
        return resp

    def read_sectors(self, start_sector: int, num_sectors: int, label: str = "nand") -> bytes:
        chunk_sectors = max(1, self.max_payload // SECTOR_SIZE)
        out = bytearray()
        cur = start_sector
        rem = num_sectors
        while rem > 0:
            take = min(rem, chunk_sectors)
            xml_text = build_read_xml(cur, take, filename=f"{label}.bin")
            resp = self.send_xml(xml_text, timeout=max(self.timeout, 120.0))
            if resp["attrs"].get("rawmode", "").lower() not in ("true", "1"):
                raise FirehoseProtocolError(f"<read> ACK missing rawmode='true': {resp['raw']}")
            data = self._take_raw(take * SECTOR_SIZE, timeout=max(self.timeout, 120.0))
            done = self._read_response(max(self.timeout, 60.0))
            if done["value"] != "ACK":
                raise FirehoseProtocolError(f"<read> completion failed: {done['raw']}")
            out.extend(data)
            cur += take
            rem -= take
        return bytes(out)

    def erase_partition(self, part_name: str) -> dict:
        xml_text = build_erase_xml(part_name)
        s0, cnt, last, _ = ALLOWLIST_PARTITIONS[part_name]
        self.log(f"  <erase> {part_name}: start_sector={s0}, sectors={cnt}, last_sector={last}")
        return self.send_xml(xml_text, timeout=max(self.timeout, 120.0))

    def program_and_verify_partition(self, part_name: str, raw_payload: bytes, filename: str) -> dict:
        s0, max_sectors, _, _ = assert_allowlisted_partition(part_name)
        padded = pad_nand_sectors(raw_payload, SECTOR_SIZE)
        num_written_sectors = len(padded) // SECTOR_SIZE
        if num_written_sectors > max_sectors:
            raise SafetyViolationError(
                f"REFUSED: padded payload ({num_written_sectors} sectors) exceeds {part_name} ({max_sectors} sectors)"
            )
        expected_sha256 = sha256_bytes(padded)

        # 1. Explicit geometry-locked <erase> of the allowlisted partition.
        self.erase_partition(part_name)

        # 2. <program> handshake: wait for ACK rawmode="true", stream padded bytes, wait for ACK rawmode="false".
        prog_xml = build_program_xml(part_name, num_written_sectors, filename)
        self.log(
            f"  <program> {part_name}: start_sector={s0}, written_sectors={num_written_sectors} "
            f"({len(padded)} B, sha256={expected_sha256[:16]}...)"
        )
        resp = self.send_xml(prog_xml, timeout=max(self.timeout, 120.0))
        if resp["attrs"].get("rawmode", "").lower() not in ("true", "1"):
            raise FirehoseProtocolError(f"<program> ACK missing rawmode='true': {resp['raw']}")

        offset = 0
        chunk_bytes = max(SECTOR_SIZE, (self.max_payload // SECTOR_SIZE) * SECTOR_SIZE)
        while offset < len(padded):
            chunk = padded[offset : offset + chunk_bytes]
            self.link.write(chunk)
            offset += len(chunk)

        done = self._read_response(max(self.timeout, 120.0))
        if done["value"] != "ACK" or done["attrs"].get("rawmode", "").lower() not in ("false", "0", ""):
            raise FirehoseProtocolError(f"<program> completion failed: {done['raw']}")

        # 3. MANDATORY READ-BACK SHA-256 VERIFICATION.
        self.log(f"  <read> verify {part_name}: reading back {num_written_sectors} sectors...")
        readback = self.read_sectors(s0, num_written_sectors, label=f"{part_name}_verify")
        actual_sha256 = sha256_bytes(readback)
        if actual_sha256 != expected_sha256:
            raise VerificationError(
                f"READ-BACK VERIFICATION FAILED for {part_name}: "
                f"expected sha256={expected_sha256}, got {actual_sha256}"
            )
        self.log(f"  VERIFY PASS {part_name}: sha256={actual_sha256}")
        return {
            "partition": part_name,
            "start_sector": s0,
            "written_sectors": num_written_sectors,
            "bytes": len(padded),
            "sha256": actual_sha256,
        }

    def power_reset(self) -> dict:
        self.log("  <power value='reset'/>")
        return self.send_xml(POWER_RESET_XML, allow_reset=True)


# ---------------------------------------------------------------------------
# High-Level Workflows (Backup / Flash / Rollback)
# ---------------------------------------------------------------------------

def backup_all_partitions(client: SafeFirehoseClient, out_dir: Path, log: Callable[[str], None] = print) -> dict:
    """Read all 25 NAND partitions from `layout.py`, write `backup_sha256.json`, and verify."""
    out_dir.mkdir(parents=True, exist_ok=True)
    entries: dict[str, dict] = {}
    for idx, part in enumerate(layout.PARTITIONS, 1):
        log(
            f"[{idx:2d}/{len(layout.PARTITIONS)}] reading {part.name:<17} "
            f"(sectors {part.start_sector}..{part.end_sector - 1}, {part.sectors} sec = {part.size} B)"
        )
        data = client.read_sectors(part.start_sector, part.sectors, label=part.name)
        if len(data) != part.size:
            raise FirehoseProtocolError(
                f"short read for {part.name}: got {len(data)} B, expected {part.size} B"
            )
        dst = out_dir / f"{part.name}.bin"
        dst.write_bytes(data)
        entries[part.name] = {
            "filename": dst.name,
            "start_sector": part.start_sector,
            "sectors": part.sectors,
            "size": len(data),
            "sha256": sha256_bytes(data),
        }

    manifest = {
        "schema": "bg95-nand-backup-v1",
        "sector_size": SECTOR_SIZE,
        "total_partitions": len(entries),
        "partitions": entries,
    }
    manifest_path = out_dir / "backup_sha256.json"
    manifest_path.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n")

    ok, errs = vbr.verify_backup_manifest(out_dir, manifest_path)
    if not ok:
        raise VerificationError("backup self-verification failed: " + "; ".join(errs))
    log(
        f"BACKUP COMPLETE: {len(entries)}/25 partitions saved to {out_dir} "
        f"(all {len(vbr.REQUIRED_BACKUP_PARTITIONS)} critical partitions SHA-256 verified)"
    )
    return manifest


def flash_allowlisted(
    client: SafeFirehoseClient,
    backup_dir: Path,
    images: dict[str, Path],
    *,
    reset: bool = False,
) -> list[dict]:
    """Safety-gated flash of allowlisted `apps` and/or `qdsp` MBNs with read-back verification."""
    if not images:
        raise SafetyViolationError("REFUSED: specify at least one of --apps or --qdsp")

    # Gate 1: Verify mandatory 14-partition stock backup manifest BEFORE touching flash.
    verify_backup_gate(backup_dir)

    # Gate 2 & 3: Enforce allowlist + validate EVERY MBN via packaging/validate.py BEFORE erasing anything.
    validated: list[tuple[str, bytes, str]] = []
    for part_name, img_path in images.items():
        assert_allowlisted_partition(part_name)
        raw = validate_mbn_for_partition(part_name, img_path)
        validated.append((part_name, raw, img_path.name))

    # Gate 4: Erase + Program + Mandatory Read-Back SHA-256 Verify.
    results = []
    for part_name, raw, fname in validated:
        res = client.program_and_verify_partition(part_name, raw, fname)
        results.append(res)

    # Gate 5: Optional reset ONLY after ALL read-back verifications pass.
    if reset:
        client.power_reset()
    return results


def rollback_allowlisted(
    client: SafeFirehoseClient,
    backup_dir: Path,
    *,
    only: str = "both",
    reset: bool = False,
) -> list[dict]:
    """Restore verified stock `apps.bin` and/or `qdsp.bin` with read-back verification."""
    if only not in ("apps", "qdsp", "both"):
        raise SafetyViolationError(f"REFUSED: --only must be apps|qdsp|both, got {only!r}")

    verify_backup_gate(backup_dir)
    targets = ["apps", "qdsp"] if only == "both" else [only]

    results = []
    for part_name in targets:
        assert_allowlisted_partition(part_name)
        bin_path = backup_dir / f"{part_name}.bin"
        if not bin_path.is_file():
            raise SafetyViolationError(f"REFUSED: missing backup image {bin_path}")
        raw = bin_path.read_bytes()
        res = client.program_and_verify_partition(part_name, raw, bin_path.name)
        results.append(res)

    if reset:
        client.power_reset()
    return results


# ---------------------------------------------------------------------------
# Open-Source BG95SDR Flasher (`BFL1` over USB 2c7c:0796)
# ---------------------------------------------------------------------------

def _bfl1_pack(op_or_status: int, flags: int, arg0: int, arg1: int) -> bytes:
    return struct.pack("<4sHHII", BFL1_MAGIC, op_or_status, flags, arg0, arg1)


def _bfl1_unpack(pkt: bytes) -> tuple[int, int, int, int]:
    if len(pkt) < 16 or pkt[:4] != BFL1_MAGIC:
        raise FirehoseProtocolError(f"invalid BFL1 response packet ({len(pkt)} B: {pkt[:16]!r})")
    _magic, status, flags, arg0, arg1 = struct.unpack_from("<4sHHII", pkt, 0)
    return status, flags, arg0, arg1


class OpenFlasherClient:
    """Allowlist-locked client for the open-source bare-metal Rust EDL flasher (`2c7c:0796`)."""

    def __init__(self, link, log: Callable[[str], None] = print, timeout: float = 60.0):
        self.link = link
        self.log = log
        self.timeout = timeout
        self.info: dict = {}

    def _cmd_resp(self, op: int, flags: int, arg0: int, arg1: int) -> tuple[int, int, int, int]:
        self.link.write(_bfl1_pack(op, flags, arg0, arg1), zlp=False)
        resp = self.link.read_exact(16, self.timeout)
        return _bfl1_unpack(resp)

    def configure(self) -> dict:
        self.link.write(_bfl1_pack(BFL1_OP_INFO, 0, 0, 0), zlp=False)
        info_raw = self.link.read_exact(80, self.timeout)
        status, _flags, _ln, crc = _bfl1_unpack(self.link.read_exact(16, self.timeout))
        if status != BFL1_STATUS_OK:
            raise FirehoseProtocolError(f"BFL1 OP_INFO failed: status=0x{status:04x}")
        calc_crc = zlib.crc32(info_raw[:76]) & 0xFFFFFFFF
        stored_crc = struct.unpack_from("<I", info_raw, 76)[0]
        if calc_crc != stored_crc or calc_crc != crc:
            raise FirehoseProtocolError(
                f"BFL1 OP_INFO CRC mismatch: calc={calc_crc:#x} stored={stored_crc:#x} resp={crc:#x}"
            )
        fields = struct.unpack_from("<4s18I", info_raw, 0)
        self.info = {
            "version": fields[1],
            "nand_id": fields[2],
            "page_size": fields[3],
            "pages_per_block": fields[4],
            "total_sectors": fields[5],
            "total_blocks": fields[6],
            "allow_qdsp": (fields[7], fields[8]),
            "allow_apps": (fields[9], fields[10]),
            "boot_regs": {
                "chip_select": fields[11],
                "flash_status": fields[12],
                "dev0_cfg0": fields[13],
                "dev0_cfg1": fields[14],
                "dev0_ecc_cfg": fields[15],
                "read_id": fields[16],
                "erased_cfg": fields[17],
                "ecc_buf_cfg": fields[18],
            },
        }
        if self.info["page_size"] != SECTOR_SIZE or self.info["total_sectors"] != layout.TOTAL_SECTORS:
            raise FirehoseProtocolError(f"unexpected NAND geometry: {self.info}")
        self.log(
            f"OpenFlasher BFL1 v{self.info['version']} ready: "
            f"NAND_ID=0x{self.info['nand_id']:08X} ({self.info['total_sectors']}x{self.info['page_size']} B, "
            f"boot CFG0=0x{self.info['boot_regs']['dev0_cfg0']:08X} "
            f"CFG1=0x{self.info['boot_regs']['dev0_cfg1']:08X} "
            f"ECC=0x{self.info['boot_regs']['dev0_ecc_cfg']:08X})"
        )
        return self.info

    def read_sectors(self, start_sector: int, num_sectors: int, label: str = "nand") -> bytes:
        if start_sector < 0 or num_sectors <= 0 or start_sector + num_sectors > layout.TOTAL_SECTORS:
            raise SafetyViolationError(
                f"REFUSED: read range [{start_sector}, +{num_sectors}) out of 64 MiB NAND bounds"
            )
        out = bytearray()
        cur = start_sector
        rem = num_sectors
        while rem > 0:
            take = min(rem, BFL1_MAX_READ_SECTORS)
            self.link.write(_bfl1_pack(BFL1_OP_READ_SECTORS, 0, cur, take), zlp=False)
            data = self.link.read_exact(take * SECTOR_SIZE, max(self.timeout, 120.0))
            status, _erased_cnt, ok_cnt, resp_crc = _bfl1_unpack(
                self.link.read_exact(16, max(self.timeout, 60.0))
            )
            if status != BFL1_STATUS_OK or ok_cnt != take:
                raise FirehoseProtocolError(
                    f"BFL1 READ_SECTORS({label} {cur}+{take}) failed: status=0x{status:04x}, ok={ok_cnt}"
                )
            calc_crc = zlib.crc32(data) & 0xFFFFFFFF
            if calc_crc != resp_crc:
                raise VerificationError(
                    f"BFL1 READ_SECTORS({label} {cur}+{take}) USB CRC mismatch: "
                    f"calc={calc_crc:#010x} != dev={resp_crc:#010x}"
                )
            out.extend(data)
            cur += take
            rem -= take
        return bytes(out)

    def check_bad_block(self, block: int) -> bool:
        status, _flags, _blk, is_bad = self._cmd_resp(BFL1_OP_CHECK_BBM, 0, block, 0)
        if status != BFL1_STATUS_OK:
            raise FirehoseProtocolError(f"BFL1 CHECK_BBM(blk={block}) failed: status=0x{status:04x}")
        return bool(is_bad)

    def erase_block(self, block: int) -> None:
        # Host-side allowlist check (firmware ALSO enforces the exact same allowlist in silicon!).
        s0 = block * PAGES_PER_BLOCK
        in_allow = any(
            a0 <= s0 and s0 + PAGES_PER_BLOCK <= a0 + cnt
            for (a0, cnt, _, _) in ALLOWLIST_PARTITIONS.values()
        )
        if not in_allow:
            raise SafetyViolationError(
                f"REFUSED: block {block} (sector {s0}) is outside allowlisted apps/qdsp partitions"
            )
        status, _flags, _blk, _ = self._cmd_resp(BFL1_OP_ERASE_BLOCK, 0, block, BFL1_ERASE_KEY)
        if status == BFL1_STATUS_FORBIDDEN:
            raise SafetyViolationError(f"REFUSED by firmware allowlist: erase block {block}")
        if status != BFL1_STATUS_OK:
            raise FirehoseProtocolError(f"BFL1 ERASE_BLOCK(blk={block}) failed: status=0x{status:04x}")

    def write_sector(self, sector: int, page: bytes) -> None:
        if len(page) != SECTOR_SIZE:
            raise ValueError(f"page must be {SECTOR_SIZE} B, got {len(page)}")
        in_allow = any(a0 <= sector < a0 + cnt for (a0, cnt, _, _) in ALLOWLIST_PARTITIONS.values())
        if not in_allow:
            raise SafetyViolationError(
                f"REFUSED: sector {sector} is outside allowlisted apps/qdsp partitions"
            )
        crc = zlib.crc32(page) & 0xFFFFFFFF
        self.link.write(_bfl1_pack(BFL1_OP_WRITE_SECTOR, 0, sector, crc), zlp=False)
        self.link.write(page, zlp=False)
        status, _flags, _sec, dev_crc = _bfl1_unpack(self.link.read_exact(16, self.timeout))
        if status == BFL1_STATUS_FORBIDDEN:
            raise SafetyViolationError(f"REFUSED by firmware allowlist: write sector {sector}")
        if status != BFL1_STATUS_OK or dev_crc != crc:
            raise FirehoseProtocolError(
                f"BFL1 WRITE_SECTOR(sec={sector}) failed: status=0x{status:04x}, crc={dev_crc:#010x}"
            )

    def program_and_verify_partition(self, part_name: str, raw_payload: bytes, filename: str) -> dict:
        s0, max_sectors, _, _ = assert_allowlisted_partition(part_name)
        padded = pad_nand_sectors(raw_payload, SECTOR_SIZE)
        # Trim trailing erased sectors: both native 0xFF pages and legacy Qualcomm
        # Firehose 0xEE erased-page sentinels (so rollbacks from Firehose backups
        # leave erased tail pages genuinely erased instead of writing 0xEEs).
        erased_ff = bytes([0xFF]) * SECTOR_SIZE
        erased_ee = bytes([0xEE]) * SECTOR_SIZE
        num_written_sectors = len(padded) // SECTOR_SIZE
        while num_written_sectors > 1:
            tail = padded[(num_written_sectors - 1) * SECTOR_SIZE : num_written_sectors * SECTOR_SIZE]
            if tail == erased_ff or tail == erased_ee:
                num_written_sectors -= 1
            else:
                break
        padded = padded[: num_written_sectors * SECTOR_SIZE]
        if num_written_sectors > max_sectors:
            raise SafetyViolationError(
                f"REFUSED: padded payload ({num_written_sectors} sectors) exceeds {part_name} ({max_sectors} sectors)"
            )
        expected_sha256 = sha256_bytes(padded)
        start_blk = s0 // PAGES_PER_BLOCK
        num_blks = max_sectors // PAGES_PER_BLOCK

        # 1. Erase all good blocks in the allowlisted partition (never touch any other partition!).
        self.log(
            f"  [BFL1] erasing {part_name}: blocks {start_blk}..{start_blk + num_blks - 1} "
            f"({num_blks} x 128 KiB)"
        )
        bad_blocks: list[int] = []
        for blk in range(start_blk, start_blk + num_blks):
            if self.check_bad_block(blk):
                bad_blocks.append(blk)
                continue
            self.erase_block(blk)
        if bad_blocks:
            raise FirehoseProtocolError(
                f"partition {part_name} has factory bad blocks {bad_blocks}; "
                "bad-block skipping not yet enabled — aborting before programming"
            )

        # 2. Program EVERY 2 KiB sector (including all-0xFF interior pages so SBL1's
        # QPIC BCH ECC reader sees a programmed page instead of FLASH_DEVICE_FAIL_PAGE_ERASED!).
        self.log(
            f"  [BFL1] programming {part_name} ({filename}): {num_written_sectors} sectors "
            f"({len(padded)} B, sha256={expected_sha256[:16]}...)"
        )
        for i in range(num_written_sectors):
            page = padded[i * SECTOR_SIZE : (i + 1) * SECTOR_SIZE]
            self.write_sector(s0 + i, page)

        # 3. MANDATORY READ-BACK SHA-256 VERIFICATION.
        self.log(f"  [BFL1] verifying {part_name}: reading back {num_written_sectors} sectors...")
        readback = self.read_sectors(s0, num_written_sectors, label=f"{part_name}_verify")
        actual_sha256 = sha256_bytes(readback)
        if actual_sha256 != expected_sha256:
            raise VerificationError(
                f"READ-BACK VERIFICATION FAILED for {part_name}: "
                f"expected sha256={expected_sha256}, got {actual_sha256}"
            )
        self.log(f"  VERIFY PASS {part_name}: sha256={actual_sha256}")
        return {
            "partition": part_name,
            "start_sector": s0,
            "written_sectors": num_written_sectors,
            "bytes": len(padded),
            "sha256": actual_sha256,
        }

    def power_reset(self) -> dict:
        self.log("  [BFL1] REBOOT -> warm SoC reset to NAND")
        status, _f, _a0, _a1 = self._cmd_resp(BFL1_OP_REBOOT, 0, 0, 0)
        if status != BFL1_STATUS_OK:
            raise FirehoseProtocolError(f"BFL1 REBOOT failed: status=0x{status:04x}")
        return {"value": "ACK"}


def _find_default_loader() -> Path | None:
    env_loader = os.environ.get("BG95_FIREHOSE_LOADER")
    cands: list[Path] = []
    if env_loader:
        cands.append(Path(env_loader))
    cands.append(FW_ROOT / "packaging" / "prog_firehose_nand_mdm9x05.elf")
    for c in cands:
        if c.is_file():
            return c
    return None


def _find_flasher_raw_elf() -> Path:
    cands = [
        PACKAGING_DIR / "out" / "bg95_flasher_raw.elf",
        FW_ROOT / "target" / "flasher" / "armv7a-none-eabi" / "release" / "bg95-a7",
    ]
    for c in cands:
        if c.is_file():
            return c
    raise FirehoseToolError(
        "open-source flasher ELF not built yet (packaging/out/bg95_flasher_raw.elf). "
        "Run `./build.sh a7` first!"
    )


def _find_usb_vid_pid(vid: int, pid: int, bcd_device: int | None = None) -> bool:
    import usb.core

    if bcd_device is None:
        return usb.core.find(idVendor=vid, idProduct=pid) is not None
    return (
        usb.core.find(
            idVendor=vid,
            idProduct=pid,
            custom_match=lambda d: int(getattr(d, "bcdDevice", -1)) == bcd_device,
        )
        is not None
    )


def _find_stock_diag_tty() -> str | None:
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
        if vid == "2c7c" and pid == "0700" and ifnum == "00":
            return f"/dev/{entry.name}"
    return None


def _trigger_edl_from_running_device(log: Callable[[str], None]) -> bool:
    """If BG95SDR (2c7c:0795) or stock BG95 (2c7c:0700) is connected, reboot it into EDL (05c6:9008)."""
    import usb.core

    dev_sdr = usb.core.find(idVendor=USB_VID_QUECTEL, idProduct=USB_PID_BG95SDR)
    if dev_sdr is not None:
        log("BG95SDR (2c7c:0795) detected; sending vendor REQ_REBOOT_EDL (0xFE)...")
        try:
            dev_sdr.ctrl_transfer(0x40, 0xFE, 50, 0, b"", timeout=2000)
        except usb.core.USBError:
            pass
        return True

    if _find_usb_vid_pid(USB_VID_QUECTEL, USB_PID_STOCK):
        diag_tty = _find_stock_diag_tty()
        if not diag_tty:
            raise FirehoseToolError(
                "stock BG95-M3 (2c7c:0700) detected, but DIAG tty (iface 00) not found; "
                "enter EDL manually via USB_BOOT strap"
            )
        log(f"Stock BG95-M3 (2c7c:0700) detected; sending software EDL trigger on {diag_tty}...")
        import termios

        fd = os.open(diag_tty, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            attrs = termios.tcgetattr(fd)
            attrs[0] = attrs[1] = attrs[3] = 0
            attrs[2] = (attrs[2] & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS)) | termios.CS8 | termios.CLOCAL | termios.CREAD
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            os.write(fd, DIAG_EDL_CMD)
            time.sleep(0.2)
        finally:
            os.close(fd)
        return True

    return False


def _resolve_or_extract_xbl_sec(
    explicit: Path | None,
    cache_dirs: list[Path],
    at_port: str | None,
    log: Callable[[str], None],
) -> Path:
    """Locate an existing verified `xbl_sec.bin` or extract it live from stock BG95-M3 `sbl`."""
    candidates: list[Path] = []
    if explicit is not None:
        candidates.append(explicit)
    env_xbl = os.environ.get("BG95_XBL_SEC")
    if env_xbl:
        candidates.append(Path(env_xbl))
    for d in cache_dirs:
        candidates.append(d / "xbl_sec.bin")
        candidates.append(d / "sbl.bin")
    candidates.append(PACKAGING_DIR / "out" / "xbl_sec.bin")

    save_dir = (
        cache_dirs[0]
        if (cache_dirs and not (cache_dirs[0] / "backup_sha256.json").is_file())
        else (PACKAGING_DIR / "out")
    )
    for cand in candidates:
        if not cand.is_file():
            continue
        raw = cand.read_bytes()
        blob = xbl_ext.extract_xbl_sec_from_bytes(raw)
        if len(raw) == len(blob):
            log(f"Using verified XBL_SEC: {cand} ({len(blob)} B)")
            return cand
        save_dir.mkdir(parents=True, exist_ok=True)
        out_p = save_dir / "xbl_sec.bin"
        out_p.write_bytes(blob)
        log(f"Extracted & verified XBL_SEC from {cand} -> {out_p} ({len(blob)} B)")
        return out_p

    # Live extraction from connected stock BG95-M3 (2c7c:0700) over AT!
    port = at_port or xbl_ext.find_stock_at_port()
    if port:
        log(f"No cached xbl_sec.bin found; extracting directly from stock BG95-M3 ({port})...")
        at_link = xbl_ext.PosixAtLink(port).open()
        try:
            blob = xbl_ext.extract_xbl_sec_over_at(at_link.cmd, log=log)
        finally:
            at_link.close()
        save_dir.mkdir(parents=True, exist_ok=True)
        out_p = save_dir / "xbl_sec.bin"
        out_p.write_bytes(blob)
        log(f"Cached verified XBL_SEC at {out_p} (keep this file for unbrickable EDL recovery!)")
        return out_p

    raise FirehoseToolError(
        "no xbl_sec.bin found and no stock BG95-M3 AT port (2c7c:0700) detected. "
        "Connect a stock BG95-M3 (auto-extracts XBL_SEC from 'sbl'), or pass "
        "--xbl-sec <xbl_sec.bin|sbl.bin>, or pass --loader <prog_firehose_nand_mdm9x05.elf>."
    )


def _assemble_open_flasher_edl(xbl_sec_path: Path, cache_dir: Path, log: Callable[[str], None]) -> Path:
    raw_elf = _find_flasher_raw_elf()
    cache_dir.mkdir(parents=True, exist_ok=True)
    out_elf = cache_dir / "bg95_flasher_edl.elf"
    mkimage.build_and_write(
        str(raw_elf),
        str(out_elf),
        machine="arm",
        image_base=None,
        entry=None,
        flags=0x0,
        sign="none",
        image_id=5,
        info_vaddr=0x81E51000,
        xbl_sec_from=str(xbl_sec_path),
        quiet=True,
    )
    log(f"Assembled open-source EDL flasher: {out_elf} ({out_elf.stat().st_size} B)")
    return out_elf


def _connect_open_flasher(
    xbl_sec: Path | None,
    cache_dirs: list[Path],
    at_port: str | None,
    timeout: float,
    log: Callable[[str], None],
) -> tuple[UsbBulkTransport, OpenFlasherClient]:
    """Connect to (or boot via Sahara into) the open-source `05c6:9008` (bcdDevice 0x0196) BFL1 NAND flasher."""
    # Fast path: open-source flasher is already running!
    if _find_usb_vid_pid(USB_VID_QCOM, USB_PID_EDL, bcd_device=USB_BCD_FLASHER):
        log("BG95SDR Open Flasher (05c6:9008 bcdDevice=0x0196) already active; attaching directly")
        link = UsbBulkTransport(
            vid=USB_VID_QCOM, pid=USB_PID_EDL, bcd_device=USB_BCD_FLASHER,
            timeout=timeout, zlp_aware=False, log=log,
        ).open()
        try:
            client = OpenFlasherClient(link, log=log, timeout=timeout)
            client.configure()
            return link, client
        except Exception:
            link.close()
            raise

    # Resolve / extract XBL_SEC BEFORE rebooting a stock BG95-M3 out of AT mode!
    xbl_path = _resolve_or_extract_xbl_sec(xbl_sec, cache_dirs, at_port, log)
    edl_elf = _assemble_open_flasher_edl(xbl_path, PACKAGING_DIR / "out", log)

    # Enter PBL EDL (05c6:9008) if currently in stock (2c7c:0700) or BG95SDR (2c7c:0795).
    if not _find_usb_vid_pid(USB_VID_QCOM, USB_PID_EDL):
        if _trigger_edl_from_running_device(log):
            deadline = time.monotonic() + 12.0
            while time.monotonic() < deadline:
                if _find_usb_vid_pid(USB_VID_QCOM, USB_PID_EDL):
                    break
                time.sleep(0.25)

    # Upload open-source EDL flasher ELF over Sahara v2 (05c6:9008).
    edl_link = UsbBulkTransport(vid=USB_VID_QCOM, pid=USB_PID_EDL, timeout=timeout, log=log).open(retries=16, delay=0.5)
    try:
        uploader = SaharaUploader(edl_link, log=log, timeout=timeout)
        uploaded = uploader.try_upload_programmer(edl_elf, hello_timeout=3.0)
        if not uploaded:
            raise FirehoseToolError(
                "target on 05c6:9008 did not send Sahara HELLO (is another programmer already running?)"
            )
    finally:
        edl_link.close()

    # Wait for `bg95-flasher` to disconnect PBL (250 ms) and re-enumerate with bcdDevice 0x0196.
    log("Waiting for BG95SDR Open Flasher (05c6:9008 bcdDevice=0x0196) USB enumeration...")
    time.sleep(0.8)
    link = UsbBulkTransport(
        vid=USB_VID_QCOM, pid=USB_PID_EDL, bcd_device=USB_BCD_FLASHER,
        timeout=timeout, zlp_aware=False, log=log,
    ).open(retries=24, delay=0.35)
    try:
        client = OpenFlasherClient(link, log=log, timeout=timeout)
        client.configure()
        return link, client
    except Exception:
        link.close()
        raise


def _connect_and_configure(loader: Path | None, timeout: float, log: Callable[[str], None]) -> tuple[UsbBulkTransport, SafeFirehoseClient]:
    link = UsbBulkTransport(timeout=timeout, log=log).open()
    try:
        if loader is not None:
            uploader = SaharaUploader(link, log=log, timeout=timeout)
            uploaded = uploader.try_upload_programmer(loader)
            if uploaded:
                time.sleep(0.5)
        client = SafeFirehoseClient(link, log=log, timeout=timeout)
        client.configure()
        return link, client
    except Exception:
        link.close()
        raise


# ---------------------------------------------------------------------------
# Offline Selftest (100% Mock Sahara + Mock Firehose NAND, ZERO USB/tty I/O)
# ---------------------------------------------------------------------------

class _MockSaharaFirehoseLink:
    """In-memory mock Sahara + Firehose 64 MiB NAND device for offline selftests."""

    def __init__(self, loader_blob: bytes, nand: bytearray, *, corrupt_next_read: bool = False):
        self.loader_blob = loader_blob
        self.nand = nand
        self.corrupt_next_read = corrupt_next_read
        self.maxpacket_out = 512
        self.maxpacket_in = 512
        self.reset_count = 0
        self.erased_ranges: list[tuple[int, int]] = []
        self.programmed_ranges: list[tuple[int, int]] = []

        self._phase = "sahara_hello"
        self._rx_queue = bytearray()
        self._program_ctx: dict | None = None
        self._sahara_req_idx = 0

        # Enqueue initial Sahara HELLO (48 B)
        self._rx_queue.extend(
            _sahara_packet(
                SAHARA_HELLO,
                struct.pack("<10I", SAHARA_VERSION, SAHARA_VERSION_MIN, 1024, SAHARA_MODE_IMAGE_TX, 0, 0, 0, 0, 0, 0),
            )
        )

    def write(self, data: bytes, zlp: bool | None = None) -> None:
        if self._phase == "sahara_hello":
            cmd, _ln = struct.unpack_from("<II", data, 0)
            assert cmd == SAHARA_HELLO_RESP, f"expected HELLO_RESP, got 0x{cmd:02x}"
            self._phase = "sahara_read"
            # Request loader in two halves
            half = len(self.loader_blob) // 2
            self._sahara_chunks = [(0, half), (half, len(self.loader_blob) - half)]
            self._sahara_req_idx = 0
            off, ln = self._sahara_chunks[0]
            self._rx_queue.extend(_sahara_packet(SAHARA_READ_DATA, struct.pack("<III", 13, off, ln)))
            return

        if self._phase == "sahara_read":
            off, ln = self._sahara_chunks[self._sahara_req_idx]
            assert data == self.loader_blob[off : off + ln], "Sahara chunk mismatch"
            self._sahara_req_idx += 1
            if self._sahara_req_idx < len(self._sahara_chunks):
                off2, ln2 = self._sahara_chunks[self._sahara_req_idx]
                self._rx_queue.extend(_sahara_packet(SAHARA_READ_DATA, struct.pack("<III", 13, off2, ln2)))
            else:
                self._phase = "sahara_done"
                self._rx_queue.extend(_sahara_packet(SAHARA_END_IMAGE_TX, struct.pack("<II", 13, 0)))
            return

        if self._phase == "sahara_done":
            cmd, _ln = struct.unpack_from("<II", data, 0)
            assert cmd == SAHARA_DONE
            self._phase = "firehose"
            self._rx_queue.extend(_sahara_packet(SAHARA_DONE_RESP, struct.pack("<I", 0)))
            return

        assert self._phase == "firehose"

        # If currently in rawmode <program>, accumulate raw sector payload bytes.
        if self._program_ctx is not None:
            ctx = self._program_ctx
            ctx["buf"].extend(data)
            if len(ctx["buf"]) >= ctx["expect"]:
                raw = bytes(ctx["buf"][: ctx["expect"]])
                byte_off = ctx["start_sector"] * SECTOR_SIZE
                self.nand[byte_off : byte_off + len(raw)] = raw
                self.programmed_ranges.append((ctx["start_sector"], ctx["num_sectors"]))
                self._program_ctx = None
                self._rx_queue.extend(
                    b'<?xml version="1.0" encoding="UTF-8" ?>'
                    b'<data><response value="ACK" rawmode="false" /></data>'
                )
            return

        # Parse Firehose XML command
        root = ET.fromstring(data.decode("utf-8"))
        elem = list(root)[0]
        tag = elem.tag
        if tag == "configure":
            self._rx_queue.extend(
                b'<?xml version="1.0" encoding="UTF-8" ?>'
                b'<data><log value="mock firehose ready"/>'
                b'<response value="ACK" MemoryName="nand" MaxPayloadSizeToTargetInBytes="1048576" /></data>'
            )
        elif tag == "read":
            s0 = int(elem.attrib["start_sector"])
            cnt = int(elem.attrib["num_partition_sectors"])
            byte_off = s0 * SECTOR_SIZE
            payload = bytearray(self.nand[byte_off : byte_off + cnt * SECTOR_SIZE])
            if self.corrupt_next_read and payload:
                payload[0] ^= 0x55
                self.corrupt_next_read = False
            self._rx_queue.extend(
                b'<?xml version="1.0" encoding="UTF-8" ?>'
                b'<data><response value="ACK" rawmode="true" /></data>'
            )
            self._rx_queue.extend(payload)
            self._rx_queue.extend(
                b'<?xml version="1.0" encoding="UTF-8" ?>'
                b'<data><response value="ACK" rawmode="false" /></data>'
            )
        elif tag == "erase":
            assert "start_sector" in elem.attrib and "num_partition_sectors" in elem.attrib
            s0 = int(elem.attrib["start_sector"])
            cnt = int(elem.attrib["num_partition_sectors"])
            byte_off = s0 * SECTOR_SIZE
            self.nand[byte_off : byte_off + cnt * SECTOR_SIZE] = bytes([NAND_ERASE_BYTE]) * (cnt * SECTOR_SIZE)
            self.erased_ranges.append((s0, cnt))
            self._rx_queue.extend(
                b'<?xml version="1.0" encoding="UTF-8" ?>'
                b'<data><response value="ACK" /></data>'
            )
        elif tag == "program":
            s0 = int(elem.attrib["start_sector"])
            cnt = int(elem.attrib["num_partition_sectors"])
            self._program_ctx = {"start_sector": s0, "num_sectors": cnt, "expect": cnt * SECTOR_SIZE, "buf": bytearray()}
            self._rx_queue.extend(
                b'<?xml version="1.0" encoding="UTF-8" ?>'
                b'<data><response value="ACK" rawmode="true" /></data>'
            )
        elif tag == "power" and elem.attrib.get("value") == "reset":
            self.reset_count += 1
            self._rx_queue.extend(
                b'<?xml version="1.0" encoding="UTF-8" ?>'
                b'<data><response value="ACK" /></data>'
            )
        else:
            self._rx_queue.extend(
                b'<?xml version="1.0" encoding="UTF-8" ?>'
                b'<data><response value="NAK" /></data>'
            )

    def read_some(self, size: int, timeout: float) -> bytes:
        if not self._rx_queue:
            return b""
        take = min(size, len(self._rx_queue))
        out = bytes(self._rx_queue[:take])
        del self._rx_queue[:take]
        return out

    def read_exact(self, size: int, timeout: float | None = None) -> bytes:
        if len(self._rx_queue) < size:
            raise TransportTimeout(f"mock short read: want {size}, have {len(self._rx_queue)}")
        out = bytes(self._rx_queue[:size])
        del self._rx_queue[:size]
        return out


def _make_synthetic_valid_mbn(machine: str) -> bytes:
    """Build a minimal structurally valid unsigned MBN via `packaging/mbn.py` for offline tests."""
    import mbn

    if machine == "arm":
        e_machine, e_flags, vaddr = 40, 0x05000002, 0x81300000
        code = b"\x00\x00\xa0\xe1" * 64  # ARM NOPs
    else:
        e_machine, e_flags, vaddr = 164, 0x67, 0x80000000
        code = b"\x00\xc0\x00\x7f" * 64  # Hexagon NOPs

    # Construct a minimal raw ELF32 with 1 executable PT_LOAD segment.
    ehdr = struct.pack(
        "<16sHHIIIIIHHHHHH",
        b"\x7fELF\x01\x01\x01" + b"\x00" * 9,
        2,          # ET_EXEC
        e_machine,
        1,          # EV_CURRENT
        vaddr,      # e_entry
        52,         # e_phoff
        0,          # e_shoff
        e_flags,
        52,         # e_ehsize
        32,         # e_phentsize
        1,          # e_phnum
        0, 0, 0,
    )
    phdr = struct.pack("<IIIIIIII", 1, 0x1000, vaddr, vaddr, len(code), len(code), 5, 0x1000)
    raw_elf = ehdr + phdr + b"\x00" * (0x1000 - len(ehdr) - len(phdr)) + code
    elf = mbn.Elf32.parse(raw_elf)
    return mbn.build_mbn(elf, machine=machine, image_base=vaddr, entry=vaddr, flags=e_flags, sign="none").data


def run_selftest() -> int:
    print("=" * 74)
    print("bg95_safe_firehose.py -- Offline Safety & Mock Sahara/Firehose Selftest")
    print("=" * 74)
    quiet = lambda _msg: None

    # (a) Allowlist rejection of protected partitions
    for forbidden in ("sbl", "mibib", "tz", "rpm", "tz_devcfg", "efs2", "efs2_factory", "efs2apps", "multi_image", "secdata"):
        for fn in (
            lambda p=forbidden: assert_allowlisted_partition(p),
            lambda p=forbidden: build_erase_xml(p),
            lambda p=forbidden: build_program_xml(p, 1, f"{p}.bin"),
        ):
            try:
                fn()
                raise AssertionError(f"expected SafetyViolationError for {forbidden}")
            except SafetyViolationError:
                pass
    print("[1/7] Allowlist rejects sbl/mibib/tz/rpm/efs2*/multi_image/secdata: PASS")

    # (b) Bare <erase/> and dangerous XML command rejection
    dangerous_xmls = [
        '<?xml version="1.0"?><data><erase/></data>',
        '<?xml version="1.0"?><data><erase physical_partition_number="0"/></data>',
        '<?xml version="1.0"?><data><erase SECTOR_SIZE_IN_BYTES="2048" PAGES_PER_BLOCK="64" physical_partition_number="0" start_sector="64" num_partition_sectors="832" last_sector="895"/></data>',
        '<?xml version="1.0"?><data><program SECTOR_SIZE_IN_BYTES="2048" PAGES_PER_BLOCK="64" physical_partition_number="0" label="sbl" start_sector="64" num_partition_sectors="10" last_sector="73"/></data>',
        '<?xml version="1.0"?><data><program SECTOR_SIZE_IN_BYTES="2048" PAGES_PER_BLOCK="64" physical_partition_number="0" label="apps" start_sector="19072" num_partition_sectors="2241" last_sector="21312"/></data>',
        '<?xml version="1.0"?><data><patch SECTOR_SIZE_IN_BYTES="2048" byte_offset="0" filename="DISK" physical_partition_number="0" size_in_bytes="4" start_sector="0" value="0"/></data>',
        '<?xml version="1.0"?><data><power value="reset"/></data>',
    ]
    for bad_xml in dangerous_xmls:
        try:
            assert_safe_firehose_xml(bad_xml)
            raise AssertionError(f"firewall failed to block: {bad_xml}")
        except SafetyViolationError:
            pass
    print("[2/7] XML firewall blocks bare <erase/>, wrong geometry, <patch>, unapproved reset: PASS")

    with tempfile.TemporaryDirectory(prefix="bg95_safe_fh_test_") as td:
        tmp = Path(td)
        # Prepare deterministic 64 MiB mock NAND populated with distinct per-partition patterns
        stock_nand = bytearray([NAND_ERASE_BYTE]) * layout.TOTAL_BYTES
        for idx, part in enumerate(layout.PARTITIONS):
            hdr = f"STOCK-PART-{idx:02d}-{part.name}".encode("ascii")
            stock_nand[part.offset : part.offset + len(hdr)] = hdr
            # Tag last 16 bytes of each partition too
            tail = f"END-{idx:02d}-{part.name[:8]}".encode("ascii")
            stock_nand[part.end - len(tail) : part.end] = tail
        stock_snapshot = bytes(stock_nand)

        loader_path = tmp / "mock_prog_firehose.elf"
        loader_blob = b"\x7fELF" + os.urandom(4092)
        loader_path.write_bytes(loader_blob)

        # Prefer real packaged MBNs if available, else synthesize structurally valid MBNs
        apps_mbn_path = PACKAGING_DIR / "out" / "apps.mbn"
        qdsp_mbn_path = PACKAGING_DIR / "out" / "qdsp6sw.mbn"
        if not apps_mbn_path.is_file():
            apps_mbn_path = tmp / "apps.mbn"
            apps_mbn_path.write_bytes(_make_synthetic_valid_mbn("arm"))
        if not qdsp_mbn_path.is_file():
            qdsp_mbn_path = tmp / "qdsp6sw.mbn"
            qdsp_mbn_path.write_bytes(_make_synthetic_valid_mbn("hexagon"))

        # (c) Missing / corrupted backup gate rejection
        empty_bdir = tmp / "no_backup"
        empty_bdir.mkdir()
        try:
            verify_backup_gate(empty_bdir)
            raise AssertionError("expected refusal on missing backup")
        except SafetyViolationError:
            pass

        # Corrupt MBN rejection
        bad_mbn = tmp / "corrupt_apps.mbn"
        bad_mbn.write_bytes(b"NOT_AN_ELF_MBN" * 64)
        try:
            validate_mbn_for_partition("apps", bad_mbn)
            raise AssertionError("expected validate.py rejection on corrupt MBN")
        except SafetyViolationError:
            pass
        print("[3/7] Missing backup & invalid MBN rejected before touching flash: PASS")

        # (d) Mock Sahara upload + Firehose configure + full 25-partition backup
        mock_link = _MockSaharaFirehoseLink(loader_blob, stock_nand)
        uploader = SaharaUploader(mock_link, log=quiet)
        assert uploader.try_upload_programmer(loader_path) is True
        client = SafeFirehoseClient(mock_link, log=quiet)
        client.configure()

        backup_dir = tmp / "nand_backup"
        manifest = backup_all_partitions(client, backup_dir, log=quiet)
        assert manifest["total_partitions"] == 25
        assert len(list(backup_dir.glob("*.bin"))) == 25
        print("[4/7] Mock Sahara upload + 25-partition Firehose backup + SHA-256 manifest: PASS")

        # Tamper 1 byte in backup efs2.bin -> flash must refuse!
        efs_bin = backup_dir / "efs2.bin"
        orig_efs = efs_bin.read_bytes()
        efs_bin.write_bytes(bytes([orig_efs[0] ^ 0x01]) + orig_efs[1:])
        try:
            flash_allowlisted(client, backup_dir, {"apps": apps_mbn_path})
            raise AssertionError("expected refusal on tampered backup")
        except SafetyViolationError:
            pass
        efs_bin.write_bytes(orig_efs)
        print("[5/7] Tampered backup (1-byte flip in efs2.bin) blocks flash: PASS")

        # (e) Flash apps-only -> verify read-back + non-allowlisted NAND untouched
        res_apps = flash_allowlisted(client, backup_dir, {"apps": apps_mbn_path}, reset=False)
        assert len(res_apps) == 1 and res_apps[0]["partition"] == "apps"
        assert mock_link.reset_count == 0

        # Flash apps + qdsp with --reset -> verify both + reset sent ONLY after verify
        res_both = flash_allowlisted(
            client, backup_dir, {"apps": apps_mbn_path, "qdsp": qdsp_mbn_path}, reset=True
        )
        assert len(res_both) == 2 and mock_link.reset_count == 1

        # Verify every byte outside `apps` and `qdsp` is 100% untouched!
        apps_p, qdsp_p = layout.get("apps"), layout.get("qdsp")
        for part in layout.PARTITIONS:
            if part.name not in ("apps", "qdsp"):
                assert stock_nand[part.offset : part.end] == stock_snapshot[part.offset : part.end], (
                    f"protected partition {part.name} was modified!"
                )

        # Verify read-back bitflip triggers VerificationError and does NOT send reset
        mock_link.corrupt_next_read = True
        prev_resets = mock_link.reset_count
        try:
            flash_allowlisted(client, backup_dir, {"apps": apps_mbn_path}, reset=True)
            raise AssertionError("expected VerificationError on read-back corruption")
        except VerificationError:
            pass
        assert mock_link.reset_count == prev_resets, "reset must NOT be sent after failed read-back!"
        print("[6/7] Flash apps-only & apps+qdsp + read-back SHA-256 verify + bitflip guard: PASS")

        # (f) Rollback both apps + qdsp -> entire 64 MiB NAND matches original stock byte-for-byte!
        rb_res = rollback_allowlisted(client, backup_dir, only="both", reset=True)
        assert len(rb_res) == 2
        assert bytes(stock_nand) == stock_snapshot, "NAND after rollback differs from original stock!"
        assert apps_p.sectors == 2240 and qdsp_p.sectors == 5888
        print("[7/8] Firehose rollback apps+qdsp restores 64 MiB NAND byte-for-byte: PASS")

        # (g) Open-source BFL1 flasher mock round-trip: backup, allowlist enforcement, flash, bitflip guard, rollback!
        bfl_nand = bytearray(stock_snapshot)
        bfl_link = _MockBfl1Link(bfl_nand)
        bfl_client = OpenFlasherClient(bfl_link, log=quiet)
        bfl_info = bfl_client.configure()
        assert bfl_info["nand_id"] == 0x1100BA98

        # Firmware-level allowlist must reject protected blocks/sectors even if invoked directly!
        for bad_blk in (0, 1, 14, 60, 282, 291, 295, 468):
            bfl_link.write(_bfl1_pack(BFL1_OP_ERASE_BLOCK, 0, bad_blk, BFL1_ERASE_KEY))
            st, _, _, _ = _bfl1_unpack(bfl_link.read_exact(16))
            assert st == BFL1_STATUS_FORBIDDEN, f"BFL1 firmware allowlist failed for blk {bad_blk}"

        bfl_bak = tmp / "bfl_backup"
        bfl_man = backup_all_partitions(bfl_client, bfl_bak, log=quiet)
        assert bfl_man["total_partitions"] == 25
        flash_allowlisted(bfl_client, bfl_bak, {"apps": apps_mbn_path, "qdsp": qdsp_mbn_path}, reset=True)
        assert bfl_link.reset_count == 1
        for part in layout.PARTITIONS:
            if part.name not in ("apps", "qdsp"):
                assert bfl_nand[part.offset : part.end] == stock_snapshot[part.offset : part.end]
        bfl_link.corrupt_next_read = True
        try:
            flash_allowlisted(bfl_client, bfl_bak, {"apps": apps_mbn_path}, reset=True)
            raise AssertionError("expected VerificationError on BFL1 read-back corruption")
        except VerificationError:
            pass
        assert bfl_link.reset_count == 1, "BFL1 must NOT reset after failed read-back!"
        rollback_allowlisted(bfl_client, bfl_bak, only="both", reset=True)
        assert bytes(bfl_nand) == stock_snapshot, "BFL1 rollback NAND mismatch!"
        print("[8/8] OpenFlasher BFL1 backup/allowlist/flash/bitflip/rollback round-trip: PASS")

    print("=" * 74)
    print("BG95_SAFE_FIREHOSE SELFTEST: PASS (all 8 safety & round-trip checks green)")
    print("=" * 74)
    return 0


class _MockBfl1Link:
    """In-memory mock BG95SDR Open Flasher (`2c7c:0796`, `BFL1`) for offline selftests."""

    def __init__(self, nand: bytearray):
        self.nand = nand
        self.reset_count = 0
        self.corrupt_next_read = False
        self._rx = bytearray()
        self._pending_write: tuple[int, int] | None = None

    @staticmethod
    def _allow_block(blk: int) -> bool:
        return (158 <= blk < 250) or (298 <= blk < 333)

    @staticmethod
    def _allow_sector(sec: int) -> bool:
        return (10112 <= sec < 16000) or (19072 <= sec < 21312)

    def write(self, data: bytes, zlp: bool | None = None) -> None:
        if self._pending_write is not None:
            sec, expect_crc = self._pending_write
            self._pending_write = None
            calc = zlib.crc32(data) & 0xFFFFFFFF
            if calc != expect_crc:
                self._rx.extend(_bfl1_pack(0xE011, 0, sec, calc))
                return
            if not self._allow_sector(sec):
                self._rx.extend(_bfl1_pack(BFL1_STATUS_FORBIDDEN, 0, sec, calc))
                return
            off = sec * SECTOR_SIZE
            self.nand[off : off + SECTOR_SIZE] = data
            self._rx.extend(_bfl1_pack(BFL1_STATUS_OK, 0, sec, calc))
            return

        _magic, op, _flags, arg0, arg1 = struct.unpack_from("<4sHHII", data, 0)
        if op == BFL1_OP_INFO:
            body = struct.pack(
                "<4s18I",
                BFL1_MAGIC, 1, 0x1100BA98, SECTOR_SIZE, PAGES_PER_BLOCK,
                layout.TOTAL_SECTORS, layout.TOTAL_SECTORS // PAGES_PER_BLOCK,
                10112, 5888, 19072, 2240,
                0, 0x20, 0xAA5408C0, 0x0804745C, 0x42040700, 0x1100BA98, 2, 0x203,
            )
            crc = zlib.crc32(body) & 0xFFFFFFFF
            self._rx.extend(body + struct.pack("<I", crc))
            self._rx.extend(_bfl1_pack(BFL1_STATUS_OK, 0, 80, crc))
        elif op == BFL1_OP_READ_SECTORS:
            off = arg0 * SECTOR_SIZE
            payload = bytearray(self.nand[off : off + arg1 * SECTOR_SIZE])
            if self.corrupt_next_read and payload:
                payload[0] ^= 0x55
                self.corrupt_next_read = False
            crc = zlib.crc32(payload) & 0xFFFFFFFF
            self._rx.extend(payload)
            self._rx.extend(_bfl1_pack(BFL1_STATUS_OK, 0, arg1, crc))
        elif op == BFL1_OP_ERASE_BLOCK:
            if arg1 != BFL1_ERASE_KEY or not self._allow_block(arg0):
                self._rx.extend(_bfl1_pack(BFL1_STATUS_FORBIDDEN, 0, arg0, 0))
            else:
                off = arg0 * PAGES_PER_BLOCK * SECTOR_SIZE
                sz = PAGES_PER_BLOCK * SECTOR_SIZE
                self.nand[off : off + sz] = bytes([NAND_ERASE_BYTE]) * sz
                self._rx.extend(_bfl1_pack(BFL1_STATUS_OK, 0, arg0, 0))
        elif op == BFL1_OP_WRITE_SECTOR:
            self._pending_write = (arg0, arg1)
        elif op == BFL1_OP_CHECK_BBM:
            self._rx.extend(_bfl1_pack(BFL1_STATUS_OK, 0, arg0, 0))
        elif op == BFL1_OP_REBOOT:
            self.reset_count += 1
            self._rx.extend(_bfl1_pack(BFL1_STATUS_OK, 0, arg0, 0))

    def read_exact(self, size: int, timeout: float | None = None) -> bytes:
        if len(self._rx) < size:
            raise TransportTimeout(f"mock BFL1 short read: want {size}, have {len(self._rx)}")
        out = bytes(self._rx[:size])
        del self._rx[:size]
        return out


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        prog="bg95_safe_firehose.py",
        description=(
            "Allowlist-locked BG95-M3 NAND backup / flash / rollback tool. "
            "Uses the self-contained open-source Rust EDL flasher by default "
            "(no proprietary Firehose binary required), with optional legacy --loader support."
        ),
    )
    ap.add_argument("--selftest", action="store_true", help="run 100%% offline mock Firehose + BFL1 selftest")
    ap.add_argument("--timeout", type=float, default=30.0, help="USB transfer timeout (seconds)")

    sub = ap.add_subparsers(dest="cmd")

    def _add_common(p: argparse.ArgumentParser) -> None:
        p.add_argument(
            "--backend",
            choices=("auto", "open", "firehose"),
            default="auto",
            help="flasher backend (default: auto = open-source BFL1 unless --loader is passed)",
        )
        p.add_argument("--xbl-sec", type=Path, default=None, help="path to cached xbl_sec.bin or sbl.bin")
        p.add_argument("--at-port", default=None, help="stock BG95-M3 AT ttyUSB path for live XBL_SEC extraction")
        p.add_argument("--loader", type=Path, default=None, help="optional legacy prog_firehose_nand_mdm9x05.elf")

    p_xbl = sub.add_parser("extract-xbl-sec", help="extract & SHA-384-verify xbl_sec.bin from stock BG95-M3")
    p_xbl.add_argument("--out", required=True, type=Path, help="output path for xbl_sec.bin")
    p_xbl.add_argument("--from-file", type=Path, default=None, help="extract offline from sbl.bin / sbl1.mbn")
    p_xbl.add_argument("--at-port", default=None, help="stock BG95-M3 AT ttyUSB path (auto-detected if omitted)")

    p_bak = sub.add_parser("backup", help="backup all 25 NAND partitions + SHA-256 manifest")
    p_bak.add_argument(
        "--out-dir", "--backup-dir", dest="out_dir", required=True, type=Path,
        help="output directory for *.bin + backup_sha256.json + cached xbl_sec.bin",
    )
    _add_common(p_bak)

    p_fl = sub.add_parser("flash", help="flash allowlisted apps and/or qdsp with read-back verification")
    p_fl.add_argument("--backup-dir", required=True, type=Path, help="verified stock NAND backup directory")
    p_fl.add_argument("--apps", type=Path, default=None, help="path to validated apps.mbn")
    p_fl.add_argument("--qdsp", type=Path, default=None, help="path to validated qdsp6sw.mbn")
    p_fl.add_argument("--reset", action="store_true", help="reboot ONLY after read-back verify passes")
    _add_common(p_fl)

    p_rb = sub.add_parser("rollback", help="restore verified stock apps.bin and/or qdsp.bin from backup")
    p_rb.add_argument("--backup-dir", required=True, type=Path, help="verified stock NAND backup directory")
    p_rb.add_argument("--only", choices=("apps", "qdsp", "both"), default="both", help="partition(s) to restore")
    p_rb.add_argument("--reset", action="store_true", help="reboot ONLY after read-back verify passes")
    _add_common(p_rb)

    return ap


def _open_client(args, cache_dirs: list[Path], log: Callable[[str], None]):
    use_firehose = (args.backend == "firehose") or (args.backend == "auto" and args.loader is not None)
    if use_firehose:
        loader = args.loader if args.loader is not None else _find_default_loader()
        return _connect_and_configure(loader, args.timeout, log)
    return _connect_open_flasher(args.xbl_sec, cache_dirs, args.at_port, args.timeout, log)


def main(argv: list[str] | None = None) -> int:
    ap = build_parser()
    args = ap.parse_args(argv)

    if args.selftest:
        return run_selftest()
    if not args.cmd:
        ap.print_help()
        return 2

    log = lambda msg: print(msg, flush=True)

    try:
        if args.cmd == "extract-xbl-sec":
            if args.from_file:
                blob = xbl_ext.extract_xbl_sec_from_bytes(args.from_file.read_bytes())
                info = xbl_ext.validate_xbl_sec_bytes(blob)
                log(f"Extracted XBL_SEC from {args.from_file} ({info['size']} B, sha256={info['sha256']})")
            else:
                port = args.at_port or xbl_ext.find_stock_at_port()
                if not port:
                    raise FirehoseToolError("stock BG95-M3 AT port (2c7c:0700 iface 02) not found")
                at_link = xbl_ext.PosixAtLink(port).open()
                try:
                    blob = xbl_ext.extract_xbl_sec_over_at(at_link.cmd, log=log)
                finally:
                    at_link.close()
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_bytes(blob)
            log(f"Wrote verified XBL_SEC to {args.out} ({len(blob)} B)")
            return 0

        if args.cmd == "backup":
            link, client = _open_client(args, [args.out_dir], log)
            try:
                backup_all_partitions(client, args.out_dir, log=log)
            finally:
                link.close()
            # Ensure xbl_sec.bin is also saved inside the backup dir from sbl.bin!
            sbl_bin = args.out_dir / "sbl.bin"
            xbl_out = args.out_dir / "xbl_sec.bin"
            if sbl_bin.is_file() and not xbl_out.is_file():
                try:
                    xbl_out.write_bytes(xbl_ext.extract_xbl_sec_from_bytes(sbl_bin.read_bytes()))
                    log(f"Saved verified XBL_SEC to {xbl_out}")
                except Exception as exc:
                    log(f"warning: could not extract xbl_sec.bin from sbl.bin: {exc}")
            return 0

        if args.cmd == "flash":
            images: dict[str, Path] = {}
            if args.apps is not None:
                images["apps"] = args.apps
            if args.qdsp is not None:
                images["qdsp"] = args.qdsp
            if not images:
                raise SafetyViolationError("REFUSED: specify --apps and/or --qdsp")
            # Run ALL offline safety gates BEFORE even opening USB!
            verify_backup_gate(args.backup_dir)
            for pname, ipath in images.items():
                validate_mbn_for_partition(pname, ipath)
            link, client = _open_client(args, [args.backup_dir], log)
            try:
                flash_allowlisted(client, args.backup_dir, images, reset=args.reset)
            finally:
                link.close()
            return 0

        if args.cmd == "rollback":
            verify_backup_gate(args.backup_dir)
            link, client = _open_client(args, [args.backup_dir], log)
            try:
                rollback_allowlisted(client, args.backup_dir, only=args.only, reset=args.reset)
            finally:
                link.close()
            return 0

    except (SafetyViolationError, FirehoseToolError, xbl_ext.XblSecError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1

    return 2


if __name__ == "__main__":
    raise SystemExit(main())
