#!/usr/bin/env python3
"""bg95_stock_ftm_probe.py -- Strictly RX-ONLY stock Quectel BG95-M3 AT + DIAG probe.

Targets a stock Quectel BG95-M3 (USB VID:PID 2c7c:0700) over its standard Linux
serial interfaces:
  - Qualcomm HDLC DIAG port (USB interface 00, typically /dev/ttyUSB0)
  - Quectel AT command port (USB interface 02, typically /dev/ttyUSB2)

SAFETY GUARANTEES (enforced in code):
  1. ZERO flash / NAND / EFS / NV writes ever.
  2. TX PA remains STRICTLY OFF at all times (no AT+QTXFTM, no FTM TX/PA/PDM
     enable opcodes, no calibration writes).
  3. Raw termios (ICANON=0, ECHO=0, CS8|CREAD|CLOCAL, B115200) is always applied
     before writing a single byte to any tty.
  4. Passive sysfs port discovery (/sys/class/tty/ttyUSB* matching 2c7c:0700
     interface numbers) never probes unrelated serial adapters (e.g. CH340).
  5. `--selftest` runs 100% in-memory without touching any /dev/tty* or USB node.

Subcommands:
  info         Query read-only AT identification + DIAG VERNO / ESN / EXT_BUILD_ID.
  rxftm        Strictly RX-only FTM frequency sweep (699..2200 MHz) via AT+QRXFTM
               and/or DIAG_CONTROL_F (mode 3 FTM), reading real SDR105 RX AGC /
               RSSI / LNA state, and restoring online mode cleanly on exit.
  diag-raw     Send one safe, read-only DIAG command (refusing flash/EFS/NV-write,
               EDL, reset, poke, and TX/PA opcodes) and dump response hex + ASCII.
  log-capture  Enable specific Qualcomm DIAG log code(s) via DIAG_LOG_CONFIG_F
               (0x73), capture live DIAG_LOG_F (0x10) packets, and disable logs
               cleanly on exit.
"""
from __future__ import annotations

import argparse
import binascii
import csv
import dataclasses
import json
import os
import re
import select
import signal
import struct
import sys
import termios
import time
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

# ---------------------------------------------------------------------------
# Constants: USB IDs, HDLC framing, and Qualcomm DIAG opcodes
# ---------------------------------------------------------------------------

QUECTEL_VID_HEX = "2c7c"
BG95_STOCK_PID_HEX = "0700"
DIAG_IFACE_HEX = "00"
AT_IFACE_HEX = "02"

DEFAULT_DIAG_PORT = "/dev/ttyUSB0"
DEFAULT_AT_PORT = "/dev/ttyUSB2"

HDLC_FLAG = 0x7E
HDLC_ESC = 0x7D
HDLC_ESC_XOR = 0x20

# Standard Qualcomm DIAG command codes
DIAG_VERNO_F = 0x00
DIAG_ESN_F = 0x01
DIAG_PEEK_BYTE_F = 0x02
DIAG_PEEK_WORD_F = 0x03
DIAG_PEEK_DWORD_F = 0x04
DIAG_POKE_BYTE_F = 0x05
DIAG_POKE_WORD_F = 0x06
DIAG_POKE_DWORD_F = 0x07
DIAG_OUTP_F = 0x08
DIAG_OUTPW_F = 0x09
DIAG_POKE_ALT_BYTE_F = 0x0A
DIAG_POKE_ALT_WORD_F = 0x0B
DIAG_POKE_ALT_DWORD_F = 0x0C
DIAG_LOG_F = 0x10
DIAG_NV_READ_F = 0x26
DIAG_NV_WRITE_F = 0x27
DIAG_CONTROL_F = 0x29
DIAG_DLOAD_F = 0x3A
DIAG_SPC_F = 0x41
DIAG_PASSWORD_F = 0x46
DIAG_SECURITY_ALT_F = 0x47
DIAG_NV_WRITE_ONLINE_F = 0x48
DIAG_NV_WRITE_ALT_F = 0x49
DIAG_SUBSYS_CMD_F = 0x4B
DIAG_FS_OP_F = 0x59
DIAG_SERIAL_MODE_CHANGE_F = 0x60
DIAG_LOG_CONFIG_F = 0x73
DIAG_EXT_BUILD_ID_F = 0x7C
DIAG_EXT_MSG_CONFIG_F = 0x7D
DIAG_SUBSYS_CMD_VER_2_F = 0x80
DIAG_EXT_LOG_F = 0x98

# DIAG_CONTROL_F operating modes
DIAG_MODE_OFFLINE_A_F = 0
DIAG_MODE_OFFLINE_D_F = 1
DIAG_MODE_RESET_F = 2
DIAG_MODE_FTM_F = 3
DIAG_MODE_ONLINE_F = 4
DIAG_MODE_LPM_F = 5
DIAG_MODE_POWER_OFF_F = 6

# DIAG_LOG_CONFIG_F (0x73) operations
LOG_CONFIG_DISABLE_OP = 0
LOG_CONFIG_RETRIEVE_ID_RANGES_OP = 1
LOG_CONFIG_RETRIEVE_VALID_MASK_OP = 2
LOG_CONFIG_SET_MASK_OP = 3
LOG_CONFIG_GET_LOGMASK_OP = 4

# Subsystem IDs for DIAG_SUBSYS_CMD_F (0x4B) / DIAG_SUBSYS_CMD_VER_2_F (0x80)
DIAG_SUBSYS_FTM = 0x0B
DIAG_SUBSYS_NV = 0x12
DIAG_SUBSYS_FS = 0x13  # EFS2
DIAG_SUBSYS_PMIC = 0x16
DIAG_SUBSYS_FTM_CAL = 0x1C
DIAG_SUBSYS_DIAG_SERV = 0x32
DIAG_SUBSYS_STORAGE = 0x44
DIAG_SUBSYS_BOOT = 0x4B
DIAG_SUBSYS_FLASH_PROG = 0x50
DIAG_SUBSYS_DLOAD = 0x65  # Software EDL trigger (4B 65 01 00)

# Strictly read-only EFS2 (subsys 0x13) command IDs
EFS2_READONLY_CMDS = frozenset({
    0x0000,  # EFS2_DIAG_HELLO
    0x0001,  # EFS2_DIAG_QUERY
    0x0003,  # EFS2_DIAG_CLOSE
    0x0004,  # EFS2_DIAG_READ
    0x000B,  # EFS2_DIAG_OPENDIR
    0x000C,  # EFS2_DIAG_READDIR
    0x000D,  # EFS2_DIAG_CLOSEDIR
    0x000F,  # EFS2_DIAG_STAT
    0x0010,  # EFS2_DIAG_LSTAT
    0x0011,  # EFS2_DIAG_FSTAT
    0x0027,  # EFS2_DIAG_GET
})

# FTM subsys (0x0B) RF common / LTE RX-only command IDs (never TX/PA/cal)
FTM_RF_SUBSYS_CMD_COMMON = 0x0000
FTM_RF_SUBSYS_CMD_LTE = 0x001D

# FTM RF command IDs (offset +4 in 4B 0B <subsys_cmd:u16> <ftm_cmd:u16>)
FTM_CMD_SET_CHAN = 0x0001
FTM_CMD_SET_MODE = 0x0003
FTM_CMD_SET_LNA_RANGE = 0x000C
FTM_CMD_GET_RX_AGC = 0x000D
FTM_CMD_GET_RX_LEVEL_DBM = 0x000E
FTM_CMD_SET_RX_BURST = 0x0010
FTM_CMD_SET_SECONDARY_CHAIN = 0x0015

# Explicitly forbidden FTM RF command IDs (TX / PA / PDM / cal / crash)
FTM_FORBIDDEN_RF_CMDS = frozenset({
    0x0006,  # FTM_SET_PDM
    0x0007,  # FTM_SET_TX_ON
    0x0008,  # FTM_SET_PA_RANGE
    0x0009,  # FTM_SET_PA_STATE / PDM
    0x000A,  # FTM_SET_TX_WAVEFORM / TX_ON variant
    0x000B,  # FTM_SET_PA_STATE
    0x0011,  # FTM_SET_TX_FRAME_MATRIX
    0x0012,  # FTM_SET_TX_POWER_DBM
    0x0013,  # FTM_SET_TX_SWEEP
    0x0014,  # FTM_CALIBRATION_STATE
    0x0016,  # FTM_SET_TX_GAIN_INDEX
    0x0017,  # FTM_SET_TX_POWER_LEVEL
    0x0018,  # FTM_SET_PA_BIAS
    0x0019,  # FTM_SET_TX_LIN_VS_TEMP
    0x001A,  # FTM_SET_TX_DC_CAL
    0x0025,  # FTM_SET_TX_ON (extended)
    0x0026,  # FTM_SET_TX_POWER (extended)
    0x0384,  # Known BG95 FTM IQ command that resets the modem
})

# Forbidden FTM subsys_cmd_id groups (TX, NV write, calibration, RFNV)
FTM_FORBIDDEN_SUBSYS_CMDS = frozenset({
    0x0004,  # FTM_TX_RX_FREQ_CAL
    0x000B,  # FTM_RFNV_C
    0x0011,  # FTM_COMMON_NV / CAL
    0x0015,  # FTM_CALIBRATION
    0x0016,  # FTM_TX_SWEEP_CAL
    0x0020,  # FTM_RF_CAL_WRITE
})

# Primary DIAG opcodes always refused in diag-raw (write / flash / reset / auth)
FORBIDDEN_PRIMARY_OPCODES: Dict[int, str] = {
    DIAG_POKE_BYTE_F: "DIAG_POKE_BYTE_F (memory write)",
    DIAG_POKE_WORD_F: "DIAG_POKE_WORD_F (memory write)",
    DIAG_POKE_DWORD_F: "DIAG_POKE_DWORD_F (memory write)",
    DIAG_OUTP_F: "DIAG_OUTP_F (hardware I/O port write)",
    DIAG_OUTPW_F: "DIAG_OUTPW_F (hardware I/O port write)",
    DIAG_POKE_ALT_BYTE_F: "DIAG_POKE_ALT_BYTE_F (memory write)",
    DIAG_POKE_ALT_WORD_F: "DIAG_POKE_ALT_WORD_F (memory write)",
    DIAG_POKE_ALT_DWORD_F: "DIAG_POKE_ALT_DWORD_F (memory write)",
    DIAG_NV_WRITE_F: "DIAG_NV_WRITE_F (NV flash write)",
    DIAG_DLOAD_F: "DIAG_DLOAD_F (download/flash mode switch)",
    DIAG_SPC_F: "DIAG_SPC_F (service programming unlock)",
    DIAG_PASSWORD_F: "DIAG_PASSWORD_F (security unlock)",
    DIAG_SECURITY_ALT_F: "DIAG_SECURITY_ALT_F (security/NV unlock)",
    DIAG_NV_WRITE_ONLINE_F: "DIAG_NV_WRITE_ONLINE_F (NV flash write)",
    DIAG_NV_WRITE_ALT_F: "DIAG_NV_WRITE_ALT_F (NV flash write)",
    DIAG_FS_OP_F: "DIAG_FS_OP_F (legacy EFS1 filesystem operation)",
    DIAG_SERIAL_MODE_CHANGE_F: "DIAG_SERIAL_MODE_CHANGE_F (serial mode/DLOAD switch)",
}

FORBIDDEN_SUBSYS_IDS: Dict[int, str] = {
    DIAG_SUBSYS_NV: "NV/DMSS write subsystem",
    DIAG_SUBSYS_PMIC: "PMIC register write subsystem",
    DIAG_SUBSYS_FTM_CAL: "FTM RF calibration/NV write subsystem",
    DIAG_SUBSYS_DIAG_SERV: "DIAG_SERV flash/storage subsystem",
    DIAG_SUBSYS_STORAGE: "Storage/flash subsystem",
    DIAG_SUBSYS_BOOT: "Bootloader/flash subsystem",
    DIAG_SUBSYS_FLASH_PROG: "Flash programmer subsystem",
    DIAG_SUBSYS_DLOAD: "Software EDL/DLOAD mode trigger (0x65)",
}

# Standard read-only AT queries for `info`
INFO_AT_COMMANDS: Tuple[str, ...] = (
    "ATI",
    "AT+QGMR",
    "AT+QSECBOOTSTAT?",
    "AT+CFUN?",
    "AT+QCFG=?",
    "AT+QRXFTM=?",
    "AT+QFTM=?",
    "AT+QENG=?",
)

# ---------------------------------------------------------------------------
# BG95-M3 LTE & GSM Band Tables (verified against stock BG95-M3 firmware)
# ---------------------------------------------------------------------------

# (band_name, f_dl_low_mhz, earfcn_low, earfcn_high)
# Downlink freq: f_mhz = f_dl_low_mhz + 0.1 * (earfcn - earfcn_low)
LTE_BAND_TABLE: Tuple[Tuple[str, float, int, int], ...] = (
    ("LTE BAND71", 617.0, 68586, 68935),   # 617.0 - 651.9 MHz
    ("LTE BAND85", 728.0, 70366, 70545),   # 728.0 - 745.9 MHz
    ("LTE BAND12", 729.0, 5010, 5179),     # 729.0 - 745.9 MHz
    ("LTE BAND13", 746.0, 5180, 5279),     # 746.0 - 755.9 MHz
    ("LTE BAND28", 758.0, 9210, 9659),     # 758.0 - 802.9 MHz
    ("LTE BAND20", 791.0, 6150, 6449),     # 791.0 - 820.9 MHz
    ("LTE BAND27", 852.0, 9040, 9209),     # 852.0 - 868.9 MHz
    ("LTE BAND26", 859.0, 8690, 9039),     # 859.0 - 893.9 MHz
    ("LTE BAND18", 860.0, 5850, 5999),     # 860.0 - 874.9 MHz
    ("LTE BAND5",  869.0, 2400, 2649),     # 869.0 - 893.9 MHz
    ("LTE BAND19", 875.0, 6000, 6149),     # 875.0 - 889.9 MHz
    ("LTE BAND8",  925.0, 3450, 3799),     # 925.0 - 959.9 MHz
    ("LTE BAND3",  1805.0, 1200, 1949),    # 1805.0 - 1879.9 MHz
    ("LTE BAND2",  1930.0, 600, 1199),     # 1930.0 - 1989.9 MHz
    ("LTE BAND25", 1930.0, 8040, 8689),    # 1930.0 - 1994.9 MHz
    ("LTE BAND1",  2110.0, 0, 599),        # 2110.0 - 2169.9 MHz
    ("LTE BAND4",  2110.0, 1950, 2399),    # 2110.0 - 2154.9 MHz
    ("LTE BAND66", 2110.0, 66436, 67335),  # 2110.0 - 2199.9 MHz
)

# Preferred band priority when mapping an arbitrary MHz frequency in 699..2200 MHz
SWEEP_PREFERRED_BANDS: Tuple[str, ...] = (
    "LTE BAND12",
    "LTE BAND85",
    "LTE BAND13",
    "LTE BAND28",
    "LTE BAND20",
    "LTE BAND27",
    "LTE BAND5",
    "LTE BAND26",
    "LTE BAND18",
    "LTE BAND19",
    "LTE BAND8",
    "LTE BAND3",
    "LTE BAND2",
    "LTE BAND25",
    "LTE BAND1",
    "LTE BAND66",
    "LTE BAND4",
    "LTE BAND71",
)

LTE_BAND_BY_NAME: Dict[str, Tuple[float, int, int]] = {
    name: (f_lo, n_lo, n_hi) for name, f_lo, n_lo, n_hi in LTE_BAND_TABLE
}

# GSM ARFCN segments: name -> ((n_lo, n_hi, f_lo_mhz, step_mhz), ...)
GSM_BAND_TABLE: Dict[str, Tuple[Tuple[int, int, float, float], ...]] = {
    "GSM850":  ((128, 251, 869.2, 0.2),),
    "GSM900":  ((1, 124, 935.0, 0.2), (975, 1023, 925.2, 0.2)),
    "GSM1800": ((512, 885, 1805.2, 0.2),),
    "GSM1900": ((512, 810, 1930.2, 0.2),),
}


# ---------------------------------------------------------------------------
# 1. CRC-16/X.25 (0x8408) and Qualcomm HDLC Framing / Deframing
# ---------------------------------------------------------------------------

_REV8 = bytes(int(f"{i:08b}"[::-1], 2) for i in range(256))


def crc16_x25_ref(data: bytes) -> int:
    """Reference bit-by-bit CRC-16/X.25 (reflected poly 0x8408, init/xor 0xFFFF)."""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0x8408
            else:
                crc >>= 1
    return crc ^ 0xFFFF


def crc16_x25(data: bytes) -> int:
    """Fast CRC-16/X.25 matching Qualcomm DIAG HDLC FCS (bit-exact with ref)."""
    r = binascii.crc_hqx(bytes(data).translate(_REV8), 0xFFFF)
    return ((_REV8[r & 0xFF] << 8) | _REV8[(r >> 8) & 0xFF]) ^ 0xFFFF


def hdlc_escape(raw: bytes) -> bytes:
    """Escape 0x7E and 0x7D bytes using 0x7D prefix + XOR 0x20."""
    out = bytearray()
    for b in raw:
        if b == HDLC_FLAG or b == HDLC_ESC:
            out.append(HDLC_ESC)
            out.append(b ^ HDLC_ESC_XOR)
        else:
            out.append(b)
    return bytes(out)


def hdlc_unescape(escaped: bytes) -> bytes:
    """Reverse HDLC byte-stuffing (0x7D <b^0x20> -> b)."""
    out = bytearray()
    i = 0
    n = len(escaped)
    while i < n:
        b = escaped[i]
        if b == HDLC_ESC:
            if i + 1 >= n:
                raise ValueError("Truncated HDLC escape sequence at end of frame")
            out.append(escaped[i + 1] ^ HDLC_ESC_XOR)
            i += 2
        else:
            out.append(b)
            i += 1
    return bytes(out)


def hdlc_encode(payload: bytes, leading_flag: bool = False) -> bytes:
    """Frame a DIAG payload with CRC-16/X.25 LE, HDLC escaping, and 0x7E delimiter.

    With `leading_flag=False` (default), emits `<escaped(payload + crc_le)> 0x7E`,
    matching `EdlSaharaLoader.cpp`'s Qualcomm DIAG wire format.
    With `leading_flag=True`, prepends an extra `0x7E` to flush prior line noise.
    """
    crc = crc16_x25(payload)
    body = hdlc_escape(payload + struct.pack("<H", crc))
    if leading_flag:
        return bytes((HDLC_FLAG,)) + body + bytes((HDLC_FLAG,))
    return body + bytes((HDLC_FLAG,))


@dataclasses.dataclass
class HdlcFrame:
    payload: bytes
    crc_ok: bool
    crc_received: int
    crc_expected: int
    raw_unescaped: bytes


def hdlc_decode_chunk(chunk: bytes) -> Optional[HdlcFrame]:
    """Decode one unsplit HDLC frame body (without surrounding 0x7E delimiters)."""
    if not chunk:
        return None
    try:
        raw = hdlc_unescape(chunk)
    except ValueError:
        return None
    if len(raw) < 3:
        return None
    payload = raw[:-2]
    crc_rx = struct.unpack_from("<H", raw, len(raw) - 2)[0]
    crc_exp = crc16_x25(payload)
    return HdlcFrame(
        payload=payload,
        crc_ok=(crc_rx == crc_exp),
        crc_received=crc_rx,
        crc_expected=crc_exp,
        raw_unescaped=raw,
    )


class HdlcDeframer:
    """Incremental streaming Qualcomm HDLC deframer supporting shared 0x7E flags."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.bad_crc_count = 0
        self.malformed_count = 0

    def feed(self, data: bytes) -> List[HdlcFrame]:
        """Feed arbitrary received bytes and return all complete decoded frames."""
        frames: List[HdlcFrame] = []
        for b in data:
            if b == HDLC_FLAG:
                if self._buf:
                    frame = hdlc_decode_chunk(bytes(self._buf))
                    self._buf.clear()
                    if frame is None:
                        self.malformed_count += 1
                    else:
                        if not frame.crc_ok:
                            self.bad_crc_count += 1
                        frames.append(frame)
            else:
                self._buf.append(b)
        return frames

    def reset(self) -> None:
        self._buf.clear()


def hdlc_decode_stream(stream: bytes) -> List[HdlcFrame]:
    """Convenience helper to decode all complete HDLC frames from a byte buffer."""
    return HdlcDeframer().feed(stream)


# ---------------------------------------------------------------------------
# 2. Safety Validator (strictly read-only / RX-only, ZERO flash/TX writes)
# ---------------------------------------------------------------------------

class UnsafeDiagCommandError(ValueError):
    """Raised when a DIAG command violates read-only / RX-only safety policy."""


def validate_diag_command(payload: bytes) -> None:
    """Refuse any flash, EFS write, NV write, EDL, poke, reset, or TX/PA opcode."""
    if not payload:
        raise UnsafeDiagCommandError("Empty DIAG command payload is not allowed")

    opcode = payload[0]
    if opcode in FORBIDDEN_PRIMARY_OPCODES:
        raise UnsafeDiagCommandError(
            f"Refused unsafe DIAG opcode 0x{opcode:02X}: "
            f"{FORBIDDEN_PRIMARY_OPCODES[opcode]}"
        )

    if opcode == DIAG_CONTROL_F:
        if len(payload) < 3:
            raise UnsafeDiagCommandError(
                "Refused truncated DIAG_CONTROL_F (0x29): expected 3 bytes [0x29, mode_lo, mode_hi]"
            )
        mode = struct.unpack_from("<H", payload, 1)[0]
        if mode not in (DIAG_MODE_FTM_F, DIAG_MODE_ONLINE_F):
            raise UnsafeDiagCommandError(
                f"Refused DIAG_CONTROL_F (0x29) mode={mode}: only mode 3 (FTM RX) "
                "or mode 4 (ONLINE) are permitted; offline/reset/power-off are blocked"
            )
        return

    if opcode in (DIAG_SUBSYS_CMD_F, DIAG_SUBSYS_CMD_VER_2_F):
        if len(payload) < 4:
            raise UnsafeDiagCommandError(
                f"Refused truncated subsystem DIAG command 0x{opcode:02X} (< 4 bytes)"
            )
        subsys_id = payload[1]
        subsys_cmd = struct.unpack_from("<H", payload, 2)[0]

        if subsys_id in FORBIDDEN_SUBSYS_IDS:
            raise UnsafeDiagCommandError(
                f"Refused unsafe DIAG subsystem 0x{subsys_id:02X}: "
                f"{FORBIDDEN_SUBSYS_IDS[subsys_id]}"
            )

        if subsys_id == DIAG_SUBSYS_FS:
            if subsys_cmd not in EFS2_READONLY_CMDS:
                raise UnsafeDiagCommandError(
                    f"Refused non-read-only EFS2 (subsys 0x13) command 0x{subsys_cmd:04X}: "
                    "EFS writes/creates/unlinks/formats are strictly prohibited"
                )
            return

        if subsys_id == DIAG_SUBSYS_FTM:
            if subsys_cmd in FTM_FORBIDDEN_SUBSYS_CMDS:
                raise UnsafeDiagCommandError(
                    f"Refused FTM TX/calibration/NV subsys_cmd 0x{subsys_cmd:04X}"
                )
            if len(payload) >= 6:
                ftm_cmd = struct.unpack_from("<H", payload, 4)[0]
                if ftm_cmd in FTM_FORBIDDEN_RF_CMDS:
                    raise UnsafeDiagCommandError(
                        f"Refused unsafe FTM RF command 0x{ftm_cmd:04X} "
                        "(TX/PA/PDM/calibration/modem-reset commands are strictly blocked)"
                    )
            return


# ---------------------------------------------------------------------------
# 3. DIAG Protocol Builders & Decoders (VERNO, ESN, EXT_BUILD_ID, LOG_CONFIG)
# ---------------------------------------------------------------------------

def parse_hex_bytes(text: str) -> bytes:
    """Parse hex string accepting spaces, colons, commas, or 0x prefixes."""
    cleaned = re.sub(r"(?i)0x|[\s,:_-]+", "", text.strip())
    if not cleaned:
        raise ValueError("Empty hex string")
    if len(cleaned) % 2 != 0:
        raise ValueError(f"Odd-length hex string ({len(cleaned)} nibbles): {text!r}")
    return bytes.fromhex(cleaned)


def parse_log_code(text: str) -> int:
    """Parse a 16-bit Qualcomm DIAG log code such as '0xB139' or 'B139'."""
    s = text.strip()
    if s.lower().startswith("0x"):
        val = int(s, 16)
    else:
        val = int(s, 16)
    if not (0 <= val <= 0xFFFF):
        raise ValueError(f"Log code out of 16-bit range: {text!r}")
    return val


def split_log_code(code: int) -> Tuple[int, int]:
    """Split a 16-bit DIAG log code into (equip_id: 0..15, item_id: 0..4095)."""
    if not (0 <= code <= 0xFFFF):
        raise ValueError(f"Log code 0x{code:X} out of 16-bit range")
    return (code >> 12) & 0x0F, code & 0x0FFF


def build_log_config_disable() -> bytes:
    """Build DIAG_LOG_CONFIG_F (0x73) LOG_CONFIG_DISABLE_OP (op=0)."""
    return struct.pack("<B3xI", DIAG_LOG_CONFIG_F, LOG_CONFIG_DISABLE_OP)


def build_log_config_retrieve_ranges() -> bytes:
    """Build DIAG_LOG_CONFIG_F (0x73) LOG_CONFIG_RETRIEVE_ID_RANGES_OP (op=1)."""
    return struct.pack("<B3xI", DIAG_LOG_CONFIG_F, LOG_CONFIG_RETRIEVE_ID_RANGES_OP)


def parse_log_config_ranges(payload: bytes) -> Optional[List[int]]:
    """Parse 16 equipment-ID item counts from DIAG_LOG_CONFIG_F op=1 reply."""
    if len(payload) < 12 + 16 * 4 or payload[0] != DIAG_LOG_CONFIG_F:
        return None
    op, status = struct.unpack_from("<II", payload, 4)
    if op != LOG_CONFIG_RETRIEVE_ID_RANGES_OP or status != 0:
        return None
    return list(struct.unpack_from("<16I", payload, 12))


def build_log_mask_bytes(item_ids: Iterable[int], num_bits: Optional[int] = None) -> Tuple[int, bytes]:
    """Build the little-endian bitmask bytes for a single equip_id's item IDs.

    Returns (num_bits, mask_bytes) where bit `item_id` is set at
    `mask_bytes[item_id >> 3] |= (1 << (item_id & 7))`.
    """
    items = sorted(set(int(i) for i in item_ids))
    for item in items:
        if not (0 <= item <= 0x0FFF):
            raise ValueError(f"Log item_id 0x{item:X} out of 12-bit range (0..0xFFF)")

    min_bits = (items[-1] + 1) if items else 0
    if num_bits is None:
        final_bits = min_bits
    else:
        if num_bits < min_bits:
            raise ValueError(
                f"num_bits ({num_bits}) too small for max item_id 0x{items[-1]:03X}"
            )
        final_bits = int(num_bits)

    nbytes = (final_bits + 7) // 8
    mask = bytearray(nbytes)
    for item in items:
        mask[item >> 3] |= 1 << (item & 7)
    return final_bits, bytes(mask)


def build_log_config_set_mask(
    equip_id: int,
    item_ids: Iterable[int],
    num_bits: Optional[int] = None,
) -> bytes:
    """Build DIAG_LOG_CONFIG_F (0x73) LOG_CONFIG_SET_MASK_OP (op=3) payload."""
    if not (0 <= equip_id <= 0x0F):
        raise ValueError(f"equip_id {equip_id} out of range 0..15")
    final_bits, mask = build_log_mask_bytes(item_ids, num_bits=num_bits)
    return struct.pack(
        "<B3xIII",
        DIAG_LOG_CONFIG_F,
        LOG_CONFIG_SET_MASK_OP,
        equip_id,
        final_bits,
    ) + mask


def build_log_mask_packets_for_codes(
    codes: Sequence[int],
    equip_ranges: Optional[Sequence[int]] = None,
) -> List[Tuple[int, int, bytes]]:
    """Group 16-bit log codes by equip_id and build SET_MASK (0x73 op=3) packets.

    Returns list of (equip_id, num_bits, packet_bytes).
    """
    by_equip: Dict[int, List[int]] = {}
    for code in codes:
        eq, item = split_log_code(code)
        by_equip.setdefault(eq, []).append(item)

    packets: List[Tuple[int, int, bytes]] = []
    for eq in sorted(by_equip):
        items = sorted(set(by_equip[eq]))
        req_bits: Optional[int] = None
        if equip_ranges is not None and eq < len(equip_ranges) and equip_ranges[eq] > 0:
            req_bits = max(int(equip_ranges[eq]), items[-1] + 1)
        final_bits, mask = build_log_mask_bytes(items, num_bits=req_bits)
        pkt = struct.pack(
            "<B3xIII",
            DIAG_LOG_CONFIG_F,
            LOG_CONFIG_SET_MASK_OP,
            eq,
            final_bits,
        ) + mask
        packets.append((eq, final_bits, pkt))
    return packets


@dataclasses.dataclass
class DiagLogPacket:
    log_code: int
    timestamp_raw: int
    payload: bytes
    extended: bool = False


def decode_diag_log_packet(frame_payload: bytes) -> Optional[DiagLogPacket]:
    """Decode DIAG_LOG_F (0x10) or DIAG_EXT_LOG_F (0x98) frame payload."""
    if not frame_payload:
        return None
    cmd = frame_payload[0]
    if cmd == DIAG_LOG_F:
        if len(frame_payload) < 16:
            return None
        inner_len = struct.unpack_from("<H", frame_payload, 4)[0]
        log_code = struct.unpack_from("<H", frame_payload, 6)[0]
        ts_raw = struct.unpack_from("<Q", frame_payload, 8)[0]
        end = min(len(frame_payload), 4 + inner_len) if inner_len >= 12 else len(frame_payload)
        return DiagLogPacket(
            log_code=log_code,
            timestamp_raw=ts_raw,
            payload=frame_payload[16:end],
            extended=False,
        )
    if cmd == DIAG_EXT_LOG_F:
        # [0x98][ver:u8][id:u32][cmd=0x10][more:u8][outer:u16][inner:u16][code:u16][ts:u64][data]
        if len(frame_payload) >= 22 and frame_payload[6] == DIAG_LOG_F:
            inner = decode_diag_log_packet(frame_payload[6:])
            if inner is not None:
                inner.extended = True
                return inner
    return None


def decode_diag_verno(payload: bytes) -> Dict[str, Any]:
    """Decode DIAG_VERNO_F (0x00) response."""
    if not payload or payload[0] != DIAG_VERNO_F:
        return {"raw_hex": payload.hex()}
    out: Dict[str, Any] = {"opcode": "0x00", "length": len(payload)}
    if len(payload) >= 55:
        def _s(a: int, b: int) -> str:
            return payload[a:b].split(b"\x00", 1)[0].decode("ascii", errors="replace").strip()

        out.update({
            "comp_date": _s(1, 12),
            "comp_time": _s(12, 20),
            "rel_date": _s(20, 31),
            "rel_time": _s(31, 39),
            "ver_dir": _s(39, 47),
            "scm": payload[47],
            "mob_cai_rev": payload[48],
            "mob_model": payload[49],
            "mob_firm_rev": struct.unpack_from("<H", payload, 50)[0],
            "slot_cycle_index": payload[52],
            "msm_ver": struct.unpack_from("<H", payload, 53)[0],
        })
    else:
        out["raw_hex"] = payload.hex()
    return out


def decode_diag_esn(payload: bytes) -> Dict[str, Any]:
    """Decode DIAG_ESN_F (0x01) response."""
    if len(payload) >= 5 and payload[0] == DIAG_ESN_F:
        esn = struct.unpack_from("<I", payload, 1)[0]
        return {"opcode": "0x01", "esn": f"0x{esn:08X}", "raw_hex": payload.hex()}
    return {"opcode": f"0x{payload[0]:02X}" if payload else None, "raw_hex": payload.hex()}


def decode_diag_ext_build_id(payload: bytes) -> Dict[str, Any]:
    """Decode DIAG_EXT_BUILD_ID_F (0x7C) response."""
    if len(payload) < 12 or payload[0] != DIAG_EXT_BUILD_ID_F:
        return {"raw_hex": payload.hex()}
    msm_hw_ver, mob_model = struct.unpack_from("<II", payload, 4)
    tail = payload[12:]
    parts = [p.decode("ascii", errors="replace") for p in tail.split(b"\x00") if p]
    return {
        "opcode": "0x7C",
        "msm_hw_version": f"0x{msm_hw_ver:08X}",
        "mob_model": mob_model,
        "build_id": parts[0] if len(parts) >= 1 else "",
        "model_string": parts[1] if len(parts) >= 2 else "",
        "extra_strings": parts[2:] if len(parts) > 2 else [],
    }


def build_diag_control_mode(mode: int) -> bytes:
    """Build DIAG_CONTROL_F (0x29) packet after safety validation."""
    pkt = struct.pack("<BH", DIAG_CONTROL_F, mode)
    validate_diag_command(pkt)
    return pkt


def build_ftm_rf_cmd(ftm_cmd_id: int, subsys_cmd_id: int = FTM_RF_SUBSYS_CMD_COMMON, body: bytes = b"") -> bytes:
    """Build a validated RX-only FTM RF command packet (subsys 0x0B)."""
    req_len = 10 + len(body)
    rsp_len = 12
    pkt = struct.pack(
        "<BBHHHH",
        DIAG_SUBSYS_CMD_F,
        DIAG_SUBSYS_FTM,
        subsys_cmd_id,
        ftm_cmd_id,
        req_len,
        rsp_len,
    ) + body
    validate_diag_command(pkt)
    return pkt


def format_hexdump(data: bytes, width: int = 16) -> str:
    """Format bytes as classic offset | hex | ASCII dump."""
    if not data:
        return "(0 bytes)"
    lines: List[str] = []
    for off in range(0, len(data), width):
        chunk = data[off : off + width]
        hex_part = " ".join(f"{b:02X}" for b in chunk)
        ascii_part = "".join(chr(b) if 0x20 <= b <= 0x7E else "." for b in chunk)
        lines.append(f"  {off:04X}: {hex_part:<{width * 3 - 1}}  |{ascii_part}|")
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# 4. Band / Frequency <-> EARFCN / ARFCN Mapping & +QRXFTM Parser
# ---------------------------------------------------------------------------

def lte_earfcn_to_mhz(band: str, earfcn: int) -> float:
    f_lo, n_lo, n_hi = LTE_BAND_BY_NAME[band]
    if not (n_lo <= earfcn <= n_hi):
        raise ValueError(f"EARFCN {earfcn} out of range {n_lo}..{n_hi} for {band}")
    return round(f_lo + 0.1 * (earfcn - n_lo), 4)


def freq_mhz_to_lte_channel(
    freq_mhz: float,
    preferred_band: Optional[str] = None,
) -> Optional[Tuple[str, int, float]]:
    """Map a downlink frequency in MHz to (band_name, earfcn, exact_freq_mhz)."""
    candidates = [preferred_band] if preferred_band else list(SWEEP_PREFERRED_BANDS)
    for band in candidates:
        if band not in LTE_BAND_BY_NAME:
            continue
        f_lo, n_lo, n_hi = LTE_BAND_BY_NAME[band]
        f_hi = f_lo + 0.1 * (n_hi - n_lo)
        if f_lo - 1e-6 <= freq_mhz <= f_hi + 1e-6:
            ch = n_lo + int(round((freq_mhz - f_lo) * 10.0))
            ch = max(n_lo, min(n_hi, ch))
            return band, ch, lte_earfcn_to_mhz(band, ch)
    return None


def build_rxftm_sweep_plan(
    start_mhz: float = 699.0,
    stop_mhz: float = 2200.0,
    step_mhz: float = 10.0,
    band: Optional[str] = None,
) -> List[Tuple[str, int, float]]:
    """Generate unique (band, earfcn, freq_mhz) RX sweep points within [start, stop]."""
    if step_mhz <= 0:
        raise ValueError("step_mhz must be > 0")
    if stop_mhz < start_mhz:
        raise ValueError("stop_mhz must be >= start_mhz")
    norm_band = band.replace("_", " ").upper() if band else None
    if norm_band is not None and norm_band not in LTE_BAND_BY_NAME:
        raise ValueError(
            f"Unknown LTE band {band!r}; known: {', '.join(sorted(LTE_BAND_BY_NAME))}"
        )

    plan: List[Tuple[str, int, float]] = []
    seen = set()
    f = start_mhz
    while f <= stop_mhz + 1e-6:
        mapped = freq_mhz_to_lte_channel(f, preferred_band=norm_band)
        if mapped is not None:
            key = (mapped[0], mapped[1])
            if key not in seen:
                seen.add(key)
                plan.append(mapped)
        f += step_mhz
    return plan


_QRXFTM_RE = re.compile(rb"\+QRXFTM:\s*(-?\d+)\s*,\s*(-?\d+)")


def parse_qrxftm_reply(raw: bytes) -> Optional[Tuple[int, int]]:
    """Parse `+QRXFTM: <raw_x10>,<level_dbm>` reply into (raw_x10, level_dbm)."""
    m = _QRXFTM_RE.search(raw)
    if not m:
        return None
    return int(m.group(1)), int(m.group(2))


# ---------------------------------------------------------------------------
# 5. Passive Sysfs Port Discovery & Safe Raw Termios Serial I/O
# ---------------------------------------------------------------------------

def _read_small_text(path: Path) -> str:
    try:
        return path.read_text(encoding="ascii", errors="ignore").strip().lower()
    except OSError:
        return ""


def discover_bg95_ports() -> Dict[str, Optional[str]]:
    """Passively inspect /sys/class/tty/ttyUSB* for stock BG95-M3 (2c7c:0700).

    Never opens any /dev/tty* or /dev/bus/usb/* file.
    """
    found: Dict[str, Optional[str]] = {"diag": None, "at": None}
    tty_root = Path("/sys/class/tty")
    if not tty_root.is_dir():
        return found

    entries = sorted(p.name for p in tty_root.iterdir() if p.name.startswith("ttyUSB"))
    for name in entries:
        dev_link = tty_root / name / "device"
        try:
            cur = dev_link.resolve()
        except OSError:
            continue
        vid = pid = ifnum = ""
        for _ in range(5):
            if not ifnum:
                ifnum = _read_small_text(cur / "bInterfaceNumber")
            if not vid:
                vid = _read_small_text(cur / "idVendor")
            if not pid:
                pid = _read_small_text(cur / "idProduct")
            if vid and pid and ifnum:
                break
            if cur.parent == cur:
                break
            cur = cur.parent
        if vid == QUECTEL_VID_HEX and pid == BG95_STOCK_PID_HEX:
            if ifnum == DIAG_IFACE_HEX and found["diag"] is None:
                found["diag"] = f"/dev/{name}"
            elif ifnum == AT_IFACE_HEX and found["at"] is None:
                found["at"] = f"/dev/{name}"
    return found


def open_raw_tty(path: str, baud: int = termios.B115200) -> int:
    """Open a tty in non-blocking raw mode BEFORE any byte is transmitted."""
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        if os.isatty(fd):
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0  # iflag
            attrs[1] = 0  # oflag
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] = 0  # lflag (ICANON=0, ECHO=0)
            attrs[4] = baud
            attrs[5] = baud
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            termios.tcflush(fd, termios.TCIOFLUSH)
    except Exception:
        os.close(fd)
        raise
    return fd


class RawSerialPort:
    """Minimal zero-dependency raw POSIX tty wrapper (context-managed)."""

    def __init__(self, path: str, baud: int = termios.B115200) -> None:
        self.path = path
        self.fd = open_raw_tty(path, baud=baud)

    def close(self) -> None:
        if self.fd >= 0:
            try:
                os.close(self.fd)
            finally:
                self.fd = -1

    def __enter__(self) -> "RawSerialPort":
        return self

    def __exit__(self, *_exc: Any) -> None:
        self.close()

    def drain(self, wait_s: float = 0.08) -> bytes:
        out = bytearray()
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            rem = max(0.005, deadline - time.monotonic())
            r, _, _ = select.select([self.fd], [], [], min(0.02, rem))
            if not r:
                continue
            try:
                chunk = os.read(self.fd, 65536)
                if chunk:
                    out.extend(chunk)
                    deadline = time.monotonic() + 0.03
            except BlockingIOError:
                pass
        return bytes(out)

    def write_all(self, data: bytes, timeout_s: float = 2.0) -> None:
        sent = 0
        deadline = time.monotonic() + timeout_s
        while sent < len(data):
            rem = deadline - time.monotonic()
            if rem <= 0:
                raise TimeoutError(f"Timed out writing to {self.path}")
            _, w, _ = select.select([], [self.fd], [], min(0.1, rem))
            if not w:
                continue
            try:
                n = os.write(self.fd, data[sent:])
                if n <= 0:
                    raise OSError(f"Short write (0 bytes) on {self.path}")
                sent += n
            except BlockingIOError:
                continue

    def read_some(self, timeout_s: float = 0.2, max_bytes: int = 65536) -> bytes:
        r, _, _ = select.select([self.fd], [], [], max(0.0, timeout_s))
        if not r:
            return b""
        try:
            return os.read(self.fd, max_bytes)
        except BlockingIOError:
            return b""


class AtClient:
    """Strictly read-only / RX-FTM Quectel AT port client."""

    # AT prefixes explicitly forbidden (TX FTM, EFS/NV/flash writes, firmware update)
    _FORBIDDEN_AT_PATTERNS = (
        re.compile(r"(?i)^\s*AT\+QTXFTM\b"),
        re.compile(r"(?i)^\s*AT\+QFUPL\b"),
        re.compile(r"(?i)^\s*AT\+QFDEL\b"),
        re.compile(r"(?i)^\s*AT\+QNVFW\b"),
        re.compile(r"(?i)^\s*AT\+QNVFC\b"),
        re.compile(r"(?i)^\s*AT\+QNVFD\b"),
        re.compile(r"(?i)^\s*AT\+QFOTADL\b"),
        re.compile(r"(?i)^\s*AT\+QFOPEN\b"),
        re.compile(r"(?i)^\s*AT\+QFWRITE\b"),
        re.compile(r"(?i)^\s*AT\+QCFG\s*=\s*\"[^\"]+\"\s*,"),  # block persistent QCFG writes
    )

    def __init__(self, port: str) -> None:
        self.ser = RawSerialPort(port)
        self.ser.drain(0.08)

    def close(self) -> None:
        self.ser.close()

    def __enter__(self) -> "AtClient":
        return self

    def __exit__(self, *_exc: Any) -> None:
        self.close()

    @classmethod
    def assert_safe_at(cls, cmd: str) -> None:
        for pat in cls._FORBIDDEN_AT_PATTERNS:
            if pat.search(cmd):
                raise UnsafeDiagCommandError(
                    f"Refused unsafe AT command {cmd!r}: TX/flash/EFS/NV writes are blocked"
                )

    def command(self, cmd: str, timeout_s: float = 1.5, idle_s: float = 0.15) -> str:
        self.assert_safe_at(cmd)
        self.ser.drain(0.03)
        self.ser.write_all((cmd.strip() + "\r\n").encode("ascii"))
        buf = bytearray()
        deadline = time.monotonic() + timeout_s
        last_rx = time.monotonic()
        while time.monotonic() < deadline:
            chunk = self.ser.read_some(timeout_s=0.05)
            if chunk:
                buf.extend(chunk)
                last_rx = time.monotonic()
                if b"\r\nOK\r\n" in buf or b"\r\nERROR\r\n" in buf or b"+CME ERROR:" in buf:
                    # Short drain for any trailing bytes
                    extra = self.ser.read_some(timeout_s=0.03)
                    if extra:
                        buf.extend(extra)
                    break
            elif buf and (time.monotonic() - last_rx) >= idle_s:
                break
        return buf.decode("latin1", errors="replace").strip()

    def command_raw(self, cmd: str, timeout_s: float = 0.8, idle_s: float = 0.12) -> bytes:
        self.assert_safe_at(cmd)
        self.ser.drain(0.02)
        self.ser.write_all((cmd.strip() + "\r\n").encode("ascii"))
        buf = bytearray()
        deadline = time.monotonic() + timeout_s
        last_rx = time.monotonic()
        while time.monotonic() < deadline:
            chunk = self.ser.read_some(timeout_s=0.04)
            if chunk:
                buf.extend(chunk)
                last_rx = time.monotonic()
            elif buf and (time.monotonic() - last_rx) >= idle_s:
                break
        return bytes(buf)


class DiagClient:
    """Strictly read-only / RX-only Qualcomm HDLC DIAG client."""

    def __init__(self, port: str) -> None:
        self.ser = RawSerialPort(port)
        self.deframer = HdlcDeframer()
        self.ser.drain(0.1)

    def close(self) -> None:
        self.ser.close()

    def __enter__(self) -> "DiagClient":
        return self

    def __exit__(self, *_exc: Any) -> None:
        self.close()

    def send(self, payload: bytes, leading_flag: bool = True) -> None:
        validate_diag_command(payload)
        self.ser.write_all(hdlc_encode(payload, leading_flag=leading_flag))

    def recv_frames(self, timeout_s: float = 0.8, idle_s: float = 0.15, max_frames: int = 32) -> List[HdlcFrame]:
        frames: List[HdlcFrame] = []
        deadline = time.monotonic() + timeout_s
        last_rx = time.monotonic()
        while time.monotonic() < deadline and len(frames) < max_frames:
            rem = deadline - time.monotonic()
            chunk = self.ser.read_some(timeout_s=min(0.05, rem))
            if chunk:
                last_rx = time.monotonic()
                frames.extend(self.deframer.feed(chunk))
            elif frames and (time.monotonic() - last_rx) >= idle_s:
                break
        return frames

    def transact(
        self,
        payload: bytes,
        timeout_s: float = 1.0,
        expect_opcode: Optional[int] = None,
    ) -> List[HdlcFrame]:
        self.ser.drain(0.02)
        self.deframer.reset()
        self.send(payload)
        frames = self.recv_frames(timeout_s=timeout_s)
        if expect_opcode is not None:
            matching = [f for f in frames if f.crc_ok and f.payload and f.payload[0] == expect_opcode]
            if matching:
                return matching
        return frames


# ---------------------------------------------------------------------------
# 6. Subcommands: info, rxftm, diag-raw, log-capture
# ---------------------------------------------------------------------------

def resolve_ports(args: argparse.Namespace) -> Tuple[str, str]:
    discovered = discover_bg95_ports()
    at_port = args.at_port or discovered.get("at") or DEFAULT_AT_PORT
    diag_port = args.diag_port or discovered.get("diag") or DEFAULT_DIAG_PORT
    return at_port, diag_port


def cmd_info(args: argparse.Namespace) -> int:
    at_port, diag_port = resolve_ports(args)
    report: Dict[str, Any] = {
        "ports": {"at": at_port, "diag": diag_port},
        "at": {},
        "diag": {},
    }

    if not args.skip_at:
        try:
            with AtClient(at_port) as at:
                for cmd in INFO_AT_COMMANDS:
                    report["at"][cmd] = at.command(cmd, timeout_s=args.timeout)
        except Exception as exc:
            report["at"]["_error"] = str(exc)

    if not args.skip_diag:
        try:
            with DiagClient(diag_port) as diag:
                for name, req, op, decoder in (
                    ("DIAG_VERNO_F", bytes([DIAG_VERNO_F]), DIAG_VERNO_F, decode_diag_verno),
                    ("DIAG_ESN_F", bytes([DIAG_ESN_F]), DIAG_ESN_F, decode_diag_esn),
                    ("DIAG_EXT_BUILD_ID_F", bytes([DIAG_EXT_BUILD_ID_F]), DIAG_EXT_BUILD_ID_F, decode_diag_ext_build_id),
                ):
                    frames = diag.transact(req, timeout_s=args.timeout, expect_opcode=op)
                    if frames:
                        report["diag"][name] = {
                            "crc_ok": frames[0].crc_ok,
                            "decoded": decoder(frames[0].payload),
                        }
                    else:
                        report["diag"][name] = {"error": "no response"}
        except Exception as exc:
            report["diag"]["_error"] = str(exc)

    if args.json:
        print(json.dumps(report, indent=2))
        return 0

    print(f"=== BG95-M3 Read-Only Probe Info (AT={at_port}, DIAG={diag_port}) ===")
    if not args.skip_at:
        print("\n--- AT Queries ---")
        for cmd, resp in report["at"].items():
            print(f"[{cmd}]")
            for line in str(resp).splitlines():
                print(f"  {line}")
    if not args.skip_diag:
        print("\n--- DIAG Queries ---")
        for name, info in report["diag"].items():
            print(f"[{name}] {json.dumps(info)}")
    return 0


def _enter_at_ftm(at: AtClient) -> bool:
    for _ in range(3):
        at.command("AT+CFUN=0", timeout_s=3.5)
        at.command("AT+QRFTESTMODE=1", timeout_s=3.5)
        q = at.command("AT+QRFTESTMODE?", timeout_s=1.5)
        if "+QRFTESTMODE: 1" in q:
            return True
        time.sleep(0.3)
    return False


def _restore_online(at: Optional[AtClient], diag: Optional[DiagClient], used_diag_ftm: bool) -> None:
    if at is not None:
        try:
            at.command("AT+QRXFTM=0", timeout_s=1.5)
        except Exception:
            pass
        try:
            at.command("AT+QRFTESTMODE=0", timeout_s=2.5)
        except Exception:
            pass
        try:
            at.command("AT+CFUN=1", timeout_s=5.0)
        except Exception:
            pass
    if diag is not None and used_diag_ftm:
        try:
            diag.transact(build_diag_control_mode(DIAG_MODE_ONLINE_F), timeout_s=1.5)
        except Exception:
            pass


def _measure_qrxftm(
    at: AtClient,
    band: str,
    earfcn: int,
    path: int = 0,
    lna: int = 0,
    bw: Optional[int] = None,
) -> Optional[Tuple[int, int]]:
    if bw is None:
        cmd = f'AT+QRXFTM=1,"{band}",{earfcn},{path},{lna}'
    else:
        cmd = f'AT+QRXFTM=1,"{band}",{earfcn},{path},{lna},{bw}'
    part1 = at.command_raw(cmd, timeout_s=0.65, idle_s=0.12)
    parsed = parse_qrxftm_reply(part1)
    if parsed is not None:
        return parsed
    # Quectel BG95 quirk: pending +QRXFTM URC often flushes on the next AT command
    part2 = at.command_raw("AT", timeout_s=0.70, idle_s=0.12)
    return parse_qrxftm_reply(part1 + part2)


def _query_diag_rx_agc(diag: DiagClient) -> Optional[Dict[str, Any]]:
    """Read-only DIAG FTM RX AGC / RX level query (never touches TX/PA)."""
    frames = diag.transact(build_ftm_rf_cmd(FTM_CMD_GET_RX_AGC), timeout_s=0.6)
    for fr in frames:
        if fr.crc_ok and len(fr.payload) >= 12 and fr.payload[0] == DIAG_SUBSYS_CMD_F:
            val_i16 = struct.unpack_from("<h", fr.payload, 10)[0]
            return {"rx_agc_raw": val_i16, "resp_hex": fr.payload.hex()}
    return None


def cmd_rxftm(args: argparse.Namespace) -> int:
    at_port, diag_port = resolve_ports(args)
    plan = build_rxftm_sweep_plan(
        start_mhz=args.start_mhz,
        stop_mhz=args.stop_mhz,
        step_mhz=args.step_mhz,
        band=args.band,
    )
    if not plan:
        print("No valid BG95-M3 LTE downlink channels fall inside the requested range.", file=sys.stderr)
        return 2

    lna_states = list(range(6)) if args.lna_sweep else [args.lna]
    stop_requested = False

    def _handle_sig(_signum: int, _frame: Any) -> None:
        nonlocal stop_requested
        stop_requested = True

    old_int = signal.signal(signal.SIGINT, _handle_sig)
    old_term = signal.signal(signal.SIGTERM, _handle_sig)

    at: Optional[AtClient] = None
    diag: Optional[DiagClient] = None
    used_diag_ftm = False
    rows: List[Dict[str, Any]] = []

    try:
        if args.mode in ("at", "hybrid"):
            at = AtClient(at_port)
        if args.mode in ("diag", "hybrid"):
            diag = DiagClient(diag_port)

        if diag is not None and args.mode in ("diag", "hybrid"):
            # DIAG_CONTROL_F mode 3 = FTM (RX-only; TX PA is never enabled)
            diag.transact(build_diag_control_mode(DIAG_MODE_FTM_F), timeout_s=1.5)
            used_diag_ftm = True

        if at is not None:
            if not _enter_at_ftm(at):
                print("ERROR: failed to enter FTM mode via AT+CFUN=0 / AT+QRFTESTMODE=1", file=sys.stderr)
                return 1

        if not args.json:
            print(
                f"# RX-ONLY FTM sweep: mode={args.mode} points={len(plan)} "
                f"range={args.start_mhz:.1f}..{args.stop_mhz:.1f} MHz "
                f"lna={lna_states} bw={args.bw} (TX PA STRICTLY OFF)"
            )
            print(f"{'BAND':<11} {'EARFCN':>6} {'FREQ_MHz':>9} {'LNA':>3} {'RAW_x10':>8} {'RSSI_dBm':>9}  DIAG_AGC")

        for band, earfcn, f_mhz in plan:
            if stop_requested:
                break
            for lna in lna_states:
                if stop_requested:
                    break
                row: Dict[str, Any] = {
                    "band": band,
                    "earfcn": earfcn,
                    "freq_mhz": f_mhz,
                    "path": args.path,
                    "lna": lna,
                    "bw": args.bw,
                    "raw_x10": None,
                    "rssi_dbm": None,
                    "diag_rx_agc": None,
                }
                if at is not None:
                    res = _measure_qrxftm(at, band, earfcn, path=args.path, lna=lna, bw=args.bw)
                    if res is not None:
                        row["raw_x10"], row["rssi_dbm"] = res
                if diag is not None:
                    agc = _query_diag_rx_agc(diag)
                    if agc is not None:
                        row["diag_rx_agc"] = agc["rx_agc_raw"]
                rows.append(row)
                if not args.json:
                    raw_s = str(row["raw_x10"]) if row["raw_x10"] is not None else "n/a"
                    dbm_s = f"{row['rssi_dbm']} dBm" if row["rssi_dbm"] is not None else "n/a"
                    agc_s = str(row["diag_rx_agc"]) if row["diag_rx_agc"] is not None else "-"
                    print(f"{band:<11} {earfcn:>6} {f_mhz:>9.2f} {lna:>3} {raw_s:>8} {dbm_s:>9}  {agc_s}", flush=True)
    finally:
        if not args.keep_ftm:
            _restore_online(at, diag, used_diag_ftm)
            if not args.json:
                print("# Restored modem to online mode (AT+CFUN=1 / MODE_ONLINE_F).")
        if at is not None:
            at.close()
        if diag is not None:
            diag.close()
        signal.signal(signal.SIGINT, old_int)
        signal.signal(signal.SIGTERM, old_term)

    if args.csv:
        with open(args.csv, "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(
                fh,
                fieldnames=["band", "earfcn", "freq_mhz", "path", "lna", "bw", "raw_x10", "rssi_dbm", "diag_rx_agc"],
            )
            w.writeheader()
            w.writerows(rows)

    if args.json:
        print(json.dumps({"mode": args.mode, "tx_pa": "STRICTLY_OFF", "points": rows}, indent=2))
    return 0


def cmd_diag_raw(args: argparse.Namespace) -> int:
    try:
        payload = parse_hex_bytes(" ".join(args.hex))
        validate_diag_command(payload)
    except (ValueError, UnsafeDiagCommandError) as exc:
        print(f"REFUSED: {exc}", file=sys.stderr)
        return 2

    _, diag_port = resolve_ports(args)
    with DiagClient(diag_port) as diag:
        frames = diag.transact(payload, timeout_s=args.timeout)

    print(f"TX ({len(payload)} bytes) -> {diag_port}: {payload.hex(' ').upper()}")
    if not frames:
        print("RX: (no response frames within timeout)")
        return 1

    for idx, fr in enumerate(frames):
        crc_status = "OK" if fr.crc_ok else f"BAD (rx=0x{fr.crc_received:04X}, exp=0x{fr.crc_expected:04X})"
        op_s = f"0x{fr.payload[0]:02X}" if fr.payload else "empty"
        print(f"\nRX Frame #{idx} (len={len(fr.payload)}, opcode={op_s}, crc={crc_status}):")
        print(format_hexdump(fr.payload))
    return 0


def cmd_log_capture(args: argparse.Namespace) -> int:
    codes: List[int] = []
    for raw_item in args.code:
        for tok in raw_item.split(","):
            tok = tok.strip()
            if tok:
                codes.append(parse_log_code(tok))
    if not codes:
        print("ERROR: at least one --code <hex> is required", file=sys.stderr)
        return 2
    code_set = set(codes)

    at_port, diag_port = resolve_ports(args)

    # Read-only check of AT+QCFG="dbgctl" if requested (NEVER modifies EFS)
    if args.check_dbgctl:
        try:
            with AtClient(at_port) as at:
                dbg = at.command('AT+QCFG="dbgctl"', timeout_s=1.5)
                print(f"# Read-only AT+QCFG=\"dbgctl\" status: {dbg.splitlines()[0] if dbg else 'n/a'}")
                if '"dbgctl",2' in dbg:
                    print("# NOTE: dbgctl=2 suppresses some qdsp6sw.elf logs (not modified; zero-flash-write policy).")
        except Exception as exc:
            print(f"# NOTE: skipped dbgctl check ({exc})", file=sys.stderr)

    stop_requested = False

    def _handle_sig(_signum: int, _frame: Any) -> None:
        nonlocal stop_requested
        stop_requested = True

    old_int = signal.signal(signal.SIGINT, _handle_sig)
    old_term = signal.signal(signal.SIGTERM, _handle_sig)

    out_fh = open(args.out, "w", encoding="utf-8") if args.out else None
    counts: Dict[int, int] = {}
    matched_count = 0

    try:
        with DiagClient(diag_port) as diag:
            # Query firmware equip_id ranges (read-only)
            ranges: Optional[List[int]] = None
            rng_frames = diag.transact(
                build_log_config_retrieve_ranges(),
                timeout_s=1.0,
                expect_opcode=DIAG_LOG_CONFIG_F,
            )
            for fr in rng_frames:
                if fr.crc_ok:
                    parsed = parse_log_config_ranges(fr.payload)
                    if parsed is not None:
                        ranges = parsed
                        break

            mask_pkts = build_log_mask_packets_for_codes(codes, equip_ranges=ranges)
            for eq, nbits, pkt in mask_pkts:
                diag.transact(pkt, timeout_s=1.0, expect_opcode=DIAG_LOG_CONFIG_F)
                print(
                    f"# Enabled DIAG_LOG_CONFIG_F (0x73) equip_id=0x{eq:X} "
                    f"num_bits={nbits} codes={[f'0x{c:04X}' for c in sorted(code_set) if (c >> 12) == eq]}",
                    flush=True,
                )

            t0 = time.monotonic()
            deadline = t0 + max(0.1, args.secs)
            try:
                while not stop_requested and time.monotonic() < deadline:
                    rem = deadline - time.monotonic()
                    chunk = diag.ser.read_some(timeout_s=min(0.1, rem))
                    if not chunk:
                        continue
                    for fr in diag.deframer.feed(chunk):
                        if not fr.crc_ok:
                            continue
                        pkt = decode_diag_log_packet(fr.payload)
                        if pkt is None:
                            continue
                        counts[pkt.log_code] = counts.get(pkt.log_code, 0) + 1
                        if not args.all_logs and pkt.log_code not in code_set:
                            continue
                        matched_count += 1
                        rel_t = time.monotonic() - t0
                        print(
                            f"{rel_t:7.3f}s code=0x{pkt.log_code:04X} "
                            f"ts=0x{pkt.timestamp_raw:016X} len={len(pkt.payload):4d} "
                            f"{pkt.payload[:48].hex()}",
                            flush=True,
                        )
                        if out_fh is not None:
                            out_fh.write(json.dumps({
                                "t_s": round(rel_t, 6),
                                "code": f"0x{pkt.log_code:04X}",
                                "timestamp": f"0x{pkt.timestamp_raw:016X}",
                                "len": len(pkt.payload),
                                "payload_hex": pkt.payload.hex(),
                            }) + "\n")
            finally:
                # Always disable log mask cleanly on exit
                try:
                    diag.transact(build_log_config_disable(), timeout_s=0.8)
                except Exception:
                    pass
    finally:
        if out_fh is not None:
            out_fh.close()
        signal.signal(signal.SIGINT, old_int)
        signal.signal(signal.SIGTERM, old_term)

    summary = {f"0x{k:04X}": v for k, v in sorted(counts.items())}
    print(f"# Capture complete: matched={matched_count}, all_log_counts={summary}")
    return 0


# ---------------------------------------------------------------------------
# 7. Pure In-Memory --selftest Suite (ZERO serial or USB access)
# ---------------------------------------------------------------------------

def run_selftest() -> int:
    """Verify HDLC, CRC-16/X.25, DIAG log-mask builder, safety guards, and parsers."""
    passed = 0

    def check(name: str, cond: bool, detail: str = "") -> None:
        nonlocal passed
        if not cond:
            raise AssertionError(f"FAIL [{name}]: {detail}")
        passed += 1
        print(f"  [PASS] {name}")

    print("=== bg95_stock_ftm_probe.py --selftest (100% in-memory, zero device I/O) ===")

    # 1. CRC-16/X.25 standard & EdlSaharaLoader.cpp frozen vector
    check("crc16_x25 check value ('123456789' == 0x906E)",
          crc16_x25(b"123456789") == 0x906E and crc16_x25_ref(b"123456789") == 0x906E,
          f"got 0x{crc16_x25(b'123456789'):04X}")
    check("crc16_x25 empty == 0x0000",
          crc16_x25(b"") == 0x0000 and crc16_x25_ref(b"") == 0x0000)

    # Exact match with bg95-sdr-fw/soapy_bg95_usb/src/EdlSaharaLoader.cpp line 36:
    # kDiagEdlCmd[7] = {0x4B, 0x65, 0x01, 0x00, 0x54, 0x0F, 0x7E}
    edl_payload = bytes([0x4B, 0x65, 0x01, 0x00])
    edl_expected_wire = bytes([0x4B, 0x65, 0x01, 0x00, 0x54, 0x0F, 0x7E])
    check("crc16_x25 matches EdlSaharaLoader.cpp kDiagEdlCmd (0x0F54)",
          crc16_x25(edl_payload) == 0x0F54 and crc16_x25_ref(edl_payload) == 0x0F54,
          f"got 0x{crc16_x25(edl_payload):04X}")
    check("hdlc_encode matches EdlSaharaLoader.cpp exact 7-byte wire frame",
          hdlc_encode(edl_payload, leading_flag=False) == edl_expected_wire,
          f"got {hdlc_encode(edl_payload, leading_flag=False).hex()}")

    # Bit-exactness between fast binascii path and reference bit-by-bit path
    all_bytes = bytes(range(256))
    for sample in (b"\x00", b"\x01", b"\x7c", b"\x7d\x7e\x7d\x7e", all_bytes):
        check(f"crc16_x25 fast == ref (len={len(sample)})",
              crc16_x25(sample) == crc16_x25_ref(sample))

    # 2. HDLC escaping, framing, streaming deframing, and CRC tamper detection
    tricky = bytes([0x7E, 0x7D, 0x5E, 0x5D, 0x00, 0xFF, 0x7E, 0x7D])
    wire = hdlc_encode(tricky, leading_flag=True)
    check("hdlc_encode escapes interior 0x7E/0x7D cleanly",
          wire[0] == 0x7E and wire[-1] == 0x7E and 0x7E not in wire[1:-1])
    dec = hdlc_decode_stream(wire)
    check("hdlc_decode_stream round-trips tricky escape payload",
          len(dec) == 1 and dec[0].crc_ok and dec[0].payload == tricky)

    # Find a payload whose CRC itself contains 0x7E or 0x7D to prove CRC bytes are escaped too
    crc_esc_payload = None
    for i in range(65536):
        cand = struct.pack("<H", i)
        c = crc16_x25(cand)
        if (c & 0xFF) in (0x7D, 0x7E) or ((c >> 8) & 0xFF) in (0x7D, 0x7E):
            crc_esc_payload = cand
            break
    assert crc_esc_payload is not None
    w_esc = hdlc_encode(crc_esc_payload, leading_flag=False)
    d_esc = hdlc_decode_stream(w_esc)
    check("hdlc escapes 0x7D/0x7E occurring inside CRC bytes",
          0x7E not in w_esc[:-1] and len(d_esc) == 1 and d_esc[0].crc_ok and d_esc[0].payload == crc_esc_payload)

    # Incremental byte-by-byte deframer with shared 0x7E delimiters & empty 7E 7E gaps
    p1, p2, p3 = b"\x00", b"\x7c", bytes([0x10, 0x00, 0x7E, 0x7D, 0xAA])
    combined = b"\x7e\x7e" + hdlc_encode(p1) + hdlc_encode(p2) + b"\x7e" + hdlc_encode(p3)
    df = HdlcDeframer()
    got_frames: List[HdlcFrame] = []
    for i in range(len(combined)):
        got_frames.extend(df.feed(combined[i : i + 1]))
    check("HdlcDeframer byte-by-byte shared-delimiter stream",
          [f.payload for f in got_frames] == [p1, p2, p3] and all(f.crc_ok for f in got_frames))

    # Negative CRC tamper check
    tampered = bytearray(hdlc_encode(b"\x7c\x01\x02\x03"))
    tampered[1] ^= 0x01
    df_bad = HdlcDeframer()
    bad_frames = df_bad.feed(bytes(tampered))
    check("HdlcDeframer detects 1-bit CRC tamper",
          len(bad_frames) == 1 and (not bad_frames[0].crc_ok) and df_bad.bad_crc_count == 1)

    # Truncated frame (< 3 bytes) rejected as malformed
    df_short = HdlcDeframer()
    short_frames = df_short.feed(b"\x7e\x01\x02\x7e")
    check("HdlcDeframer rejects <3-byte truncated frame",
          len(short_frames) == 0 and df_short.malformed_count == 1)

    # 3. DIAG_LOG_CONFIG_F (0x73) bitmask builder & DIAG_LOG_F (0x10) decoder
    eq, item = split_log_code(0xB139)
    check("split_log_code(0xB139) == (0xB, 0x139)", eq == 0xB and item == 0x139)

    nbits, mask = build_log_mask_bytes([0x139])
    check("build_log_mask_bytes([0x139]) sets byte 39 bit 1",
          nbits == 0x13A and len(mask) == 40 and mask[39] == (1 << 1) and sum(mask) == 2,
          f"nbits={nbits} len={len(mask)} byte39=0x{mask[39]:02X}")

    pkts = build_log_mask_packets_for_codes([0x1000, 0x1007, 0x1008, 0xB139, 0xB16E])
    check("build_log_mask_packets_for_codes groups into 2 equip_ids (0x1, 0xB)",
          len(pkts) == 2 and [p[0] for p in pkts] == [0x1, 0xB])

    eq1, nbits1, pkt1 = pkts[0]
    cmd1, op1, e1, b1 = struct.unpack_from("<B3xIII", pkt1, 0)
    mask1 = pkt1[16:]
    check("DIAG_LOG_CONFIG_F packet header & boundary bits for equip 0x1",
          cmd1 == 0x73 and op1 == 3 and e1 == 1 and b1 == 9 and mask1 == bytes([0x81, 0x01]),
          f"hdr=({cmd1},{op1},{e1},{b1}) mask={mask1.hex()}")

    eqb, nbitsb, pktb = pkts[1]
    maskb = pktb[16:]
    check("DIAG_LOG_CONFIG_F multi-code mask for equip 0xB (0xB139 & 0xB16E)",
          eqb == 0xB and nbitsb == 0x16F
          and (maskb[0x139 >> 3] & (1 << (0x139 & 7))) != 0
          and (maskb[0x16E >> 3] & (1 << (0x16E & 7))) != 0)

    # Range-sized mask check + disable packet check
    fake_ranges = [0] * 16
    fake_ranges[0xB] = 0x400
    pkts_rng = build_log_mask_packets_for_codes([0xB139], equip_ranges=fake_ranges)
    check("DIAG_LOG_CONFIG_F respects firmware equip_ranges num_bits",
          pkts_rng[0][1] == 0x400 and len(pkts_rng[0][2]) == 16 + (0x400 // 8))
    check("DIAG_LOG_CONFIG_F disable op=0 encoding",
          build_log_config_disable() == bytes([0x73, 0, 0, 0, 0, 0, 0, 0]))

    # DIAG_LOG_F (0x10) packet decode round-trip
    log_body = b"\xDE\xAD\xBE\xEF\x01\x02"
    inner_len = 12 + len(log_body)
    fake_log_frame = struct.pack("<BBHHHQ", DIAG_LOG_F, 0, inner_len, inner_len, 0xB139, 0x0011223344556677) + log_body
    decoded_log = decode_diag_log_packet(fake_log_frame)
    check("decode_diag_log_packet decodes 0x10 code, timestamp, payload",
          decoded_log is not None
          and decoded_log.log_code == 0xB139
          and decoded_log.timestamp_raw == 0x0011223344556677
          and decoded_log.payload == log_body)

    # 4. Safety guards (read-only / RX-only enforcement)
    safe_cmds = [
        b"\x00",                                # DIAG_VERNO_F
        b"\x01",                                # DIAG_ESN_F
        b"\x7c",                                # DIAG_EXT_BUILD_ID_F
        build_log_config_retrieve_ranges(),     # DIAG_LOG_CONFIG_F op=1
        build_diag_control_mode(DIAG_MODE_FTM_F),
        build_diag_control_mode(DIAG_MODE_ONLINE_F),
        bytes([0x4B, 0x13, 0x0F, 0x00]),        # EFS2 STAT (read-only)
        build_ftm_rf_cmd(FTM_CMD_GET_RX_AGC),   # FTM RX AGC (read-only)
    ]
    for idx, sc in enumerate(safe_cmds):
        validate_diag_command(sc)
    check(f"validate_diag_command permits all {len(safe_cmds)} safe read-only/RX commands", True)

    unsafe_cmds = [
        ("DIAG_DLOAD_F", bytes([0x3A])),
        ("DIAG_NV_WRITE_F", bytes([0x27, 0x00, 0x00])),
        ("DIAG_POKE_BYTE_F", bytes([0x05, 0x00, 0x00, 0x00, 0x00])),
        ("DIAG_FS_OP_F (EFS1)", bytes([0x59, 0x00])),
        ("DIAG_CONTROL_F RESET", bytes([0x29, 0x02, 0x00])),
        ("DIAG_CONTROL_F POWER_OFF", bytes([0x29, 0x06, 0x00])),
        ("EDL software trigger 4B 65 01 00", bytes([0x4B, 0x65, 0x01, 0x00])),
        ("EFS2 WRITE 4B 13 05 00", bytes([0x4B, 0x13, 0x05, 0x00])),
        ("EFS2 UNLINK 4B 13 08 00", bytes([0x4B, 0x13, 0x08, 0x00])),
        ("EFS2 PUT 4B 13 26 00", bytes([0x4B, 0x13, 0x26, 0x00])),
        ("FTM_SET_TX_ON", bytes([0x4B, 0x0B, 0x00, 0x00, 0x07, 0x00])),
        ("FTM_SET_PA_STATE", bytes([0x4B, 0x0B, 0x00, 0x00, 0x0B, 0x00])),
        ("FTM_IQ_0x0384 reset cmd", bytes([0x4B, 0x0B, 0x1D, 0x00, 0x84, 0x03])),
    ]
    for label, uc in unsafe_cmds:
        blocked = False
        try:
            validate_diag_command(uc)
        except UnsafeDiagCommandError:
            blocked = True
        check(f"validate_diag_command blocks {label}", blocked)

    # AT safety guard checks
    for bad_at in ('AT+QTXFTM=1,"LTE BAND3",19200,0,0,10', 'AT+QCFG="dbgctl",0', 'AT+QNVFW="/nv/item",01'):
        blocked = False
        try:
            AtClient.assert_safe_at(bad_at)
        except UnsafeDiagCommandError:
            blocked = True
        check(f"AtClient.assert_safe_at blocks {bad_at}", blocked)

    # 5. Band/frequency sweep planner & response parsers
    plan = build_rxftm_sweep_plan(699.0, 2200.0, step_mhz=10.0)
    check("rxftm sweep plan covers 729..2200 MHz bands cleanly (step=10 MHz)",
          len(plan) >= 30 and plan[0][0] in ("LTE BAND12", "LTE BAND85") and plan[-1][0] == "LTE BAND66",
          f"count={len(plan)} first={plan[0]} last={plan[-1]}")
    check("freq_mhz_to_lte_channel(1842.5) -> LTE BAND3 EARFCN 1575",
          freq_mhz_to_lte_channel(1842.5) == ("LTE BAND3", 1575, 1842.5))
    check("parse_qrxftm_reply parses negative RSSI",
          parse_qrxftm_reply(b"\r\n+QRXFTM: -842,-84\r\nOK\r\n") == (-842, -84))

    fake_verno = (
        bytes([DIAG_VERNO_F])
        + b"Aug 01 2023"
        + b"12:00:00"
        + b"Aug 01 2023"
        + b"12:00:00"
        + b"BG95M3  "
        + struct.pack("<BBBHBH", 0x3A, 6, 95, 1024, 2, 0x9205)
    )
    dec_verno = decode_diag_verno(fake_verno)
    check("decode_diag_verno decodes 55-byte VERNO reply",
          dec_verno["comp_date"] == "Aug 01 2023"
          and dec_verno["ver_dir"] == "BG95M3"
          and dec_verno["mob_firm_rev"] == 1024
          and dec_verno["msm_ver"] == 0x9205)

    fake_ext_id = struct.pack("<B3xII", DIAG_EXT_BUILD_ID_F, 0x000AA0E1, 4096) + b"MDM9205_BG95\x00BG95-M3\x00"
    dec_ext = decode_diag_ext_build_id(fake_ext_id)
    check("decode_diag_ext_build_id decodes build_id & model",
          dec_ext["msm_hw_version"] == "0x000AA0E1"
          and dec_ext["build_id"] == "MDM9205_BG95"
          and dec_ext["model_string"] == "BG95-M3")

    print(f"\nALL {passed}/{passed} SELFTEST CHECKS PASSED (100%).")
    return 0


# ---------------------------------------------------------------------------
# 8. CLI Entry Point
# ---------------------------------------------------------------------------

def build_arg_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        prog="bg95_stock_ftm_probe.py",
        description="Strictly RX-ONLY probe for stock Quectel BG95-M3 (2c7c:0700) over AT + Qualcomm HDLC DIAG.",
    )
    ap.add_argument("--selftest", action="store_true",
                    help="Run pure in-memory selftest suite (zero serial/USB access)")
    ap.add_argument("--at-port", default=None,
                    help=f"AT serial port (default: auto-detect 2c7c:0700 iface 02, fallback {DEFAULT_AT_PORT})")
    ap.add_argument("--diag-port", default=None,
                    help=f"DIAG serial port (default: auto-detect 2c7c:0700 iface 00, fallback {DEFAULT_DIAG_PORT})")
    ap.add_argument("--timeout", type=float, default=1.5,
                    help="Per-command timeout in seconds (default: 1.5)")

    sub = ap.add_subparsers(dest="subcmd")

    # info
    p_info = sub.add_parser("info", help="Read-only AT + DIAG (VERNO, ESN, EXT_BUILD_ID) identification")
    p_info.add_argument("--skip-at", action="store_true", help="Skip AT queries")
    p_info.add_argument("--skip-diag", action="store_true", help="Skip DIAG queries")
    p_info.add_argument("--json", action="store_true", help="Emit JSON output")
    p_info.set_defaults(func=cmd_info)

    # rxftm
    p_rx = sub.add_parser("rxftm", help="Strictly RX-only FTM frequency sweep (TX PA strictly OFF)")
    p_rx.add_argument("--mode", choices=("at", "diag", "hybrid"), default="at",
                      help="RX FTM control backend (default: at)")
    p_rx.add_argument("--start-mhz", type=float, default=699.0, help="Sweep start MHz (default: 699.0)")
    p_rx.add_argument("--stop-mhz", type=float, default=2200.0, help="Sweep stop MHz (default: 2200.0)")
    p_rx.add_argument("--step-mhz", type=float, default=10.0, help="Sweep step MHz (default: 10.0)")
    p_rx.add_argument("--band", default=None, help='Pin a single band, e.g. "LTE BAND3"')
    p_rx.add_argument("--path", type=int, default=0, help="RX path index (default: 0)")
    p_rx.add_argument("--lna", type=int, default=0, choices=range(6), help="Fixed LNA state 0..5 (default: 0)")
    p_rx.add_argument("--lna-sweep", action="store_true", help="Step LNA state 0..5 at each frequency")
    p_rx.add_argument("--bw", type=int, default=None, choices=(0, 1, 2), help="Optional LTE RX BW index (0..2)")
    p_rx.add_argument("--keep-ftm", action="store_true", help="Do not restore AT+CFUN=1 / online mode on exit")
    p_rx.add_argument("--csv", default=None, help="Write sweep results to CSV file")
    p_rx.add_argument("--json", action="store_true", help="Emit JSON output")
    p_rx.set_defaults(func=cmd_rxftm)

    # diag-raw
    p_raw = sub.add_parser("diag-raw", help="Send one safe read-only DIAG command and hex-dump response")
    p_raw.add_argument("hex", nargs="+", help="Hex bytes of DIAG payload (e.g. '7c' or '00')")
    p_raw.set_defaults(func=cmd_diag_raw)

    # log-capture
    p_log = sub.add_parser("log-capture", help="Enable DIAG_LOG_CONFIG_F (0x73) mask and capture live logs")
    p_log.add_argument("--code", action="append", required=True,
                       help="16-bit hex DIAG log code(s), repeatable or comma-separated (e.g. 0xB139)")
    p_log.add_argument("--secs", type=float, default=5.0, help="Capture duration in seconds (default: 5.0)")
    p_log.add_argument("--all-logs", action="store_true", help="Print all received log codes, not only --code")
    p_log.add_argument("--check-dbgctl", action="store_true",
                       help='Passively query AT+QCFG="dbgctl" (read-only, never modifies EFS)')
    p_log.add_argument("--out", default=None, help="Optional JSONL file to save captured log packets")
    p_log.set_defaults(func=cmd_log_capture)

    return ap


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = build_arg_parser()
    args = ap.parse_args(argv)
    if args.selftest:
        return run_selftest()
    if not getattr(args, "func", None):
        ap.print_help()
        return 2
    return int(args.func(args))


if __name__ == "__main__":
    sys.exit(main())
