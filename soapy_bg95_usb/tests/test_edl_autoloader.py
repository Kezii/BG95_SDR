#!/usr/bin/env python3
"""
End-to-end verification suite for SoapyBG95 Automatic EDL/Sahara Loader & Volatile EP0 Opcodes.

Uses real Linux PTYs (pty.openpty()) and a mock MUSB1 BG95SDR server — NEVER touches /dev/ttyUSB*!

Verifies:
  1. Stock BG95-M3 DIAG PTY: exact 7-byte HDLC EDL command (4b650100540f7e) & ACK handling.
  2. Qualcomm PBL EDL PTY: real Sahara v2 MODE_IMAGE_TX (HELLO -> HELLO_RESP -> multi-chunk
     32-bit READ_DATA (0x03) + 64-bit READ_DATA (0x12) -> END_IMAGE_TX -> DONE -> DONE_RESP)
     with byte-for-byte SHA-256 verification of the uploaded volatile ELF.
  3. Combined DIAG -> Sahara transition via `bg95_edl_load --diag-tty ... --edl-tty ... --fw ...`.
  4. MUSB1 BG95SDR server exercising `libbg95UsbSdrSupport.so` via SoapySDR Python API:
     - `dsp_fw` kwarg -> `REQ_DSP_LOAD (0x40)` OCIMEM (0x08620000) chunk reassembly (SHA-256 exact)
       + `REQ_DSP_BOOT (0x41)` (entry_pa, flags) + `readSetting("dsp_status")` (`REQ_DSP_STATUS 0x42`)
     - `BG95_SDR_DSP_BIN` env var -> `REQ_DSP_LOAD (0x40)` DDR (0x80000000 + offset > 64 KiB,
       verifying wIndex high-offset byte `(offset >> 16) & 0xFF` and `target_mem = 1`)
     - `writeSetting("reboot_edl", ...)` -> `REQ_REBOOT_EDL (0xFE)` with exact `wValue=delay_ms`
     - `writeSetting("reboot_stock", ...)` -> `REQ_REBOOT_STOCK (0xFF)` with exact `wValue=delay_ms`
"""

import hashlib
import json
import os
import pty
import random
import select
import struct
import subprocess
import sys
import tempfile
import termios
import threading
import tty

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(SCRIPT_DIR)
BUILD_DIR = os.path.join(ROOT_DIR, "build")
EDL_LOAD_BIN = os.path.join(BUILD_DIR, "bg95_edl_load")

# Ensure SoapySDR loads the freshly built plugin from build/
os.environ["SOAPY_SDR_PLUGIN_PATH"] = BUILD_DIR
import SoapySDR  # noqa: E402

sys.path.insert(0, SCRIPT_DIR)
from test_soapy_bg95_usb import MockBg95SdrState, MockMusb1Server  # noqa: E402

# ---- Frozen Wire Constants -----------------------------------------------

DIAG_EDL_CMD = bytes.fromhex("4b650100540f7e")

SAHARA_HELLO = 0x01
SAHARA_HELLO_RESP = 0x02
SAHARA_READ_DATA = 0x03
SAHARA_END_IMAGE_TX = 0x04
SAHARA_DONE = 0x05
SAHARA_DONE_RESP = 0x06
SAHARA_64_READ_DATA = 0x12

REQ_DSP_LOAD = 0x40
REQ_DSP_BOOT = 0x41
REQ_DSP_STATUS = 0x42
REQ_REBOOT_EDL = 0xFE
REQ_REBOOT_STOCK = 0xFF


def pty_read_exact(fd: int, n: int, timeout_s: float = 5.0) -> bytes:
    buf = bytearray()
    deadline = threading.Event()
    import time
    end_t = time.monotonic() + timeout_s
    while len(buf) < n:
        rem = end_t - time.monotonic()
        if rem <= 0:
            raise TimeoutError(f"PTY read timed out: got {len(buf)}/{n} bytes ({buf.hex()})")
        r, _, _ = select.select([fd], [], [], rem)
        if not r:
            raise TimeoutError(f"PTY select timed out: got {len(buf)}/{n} bytes")
        chunk = os.read(fd, n - len(buf))
        if not chunk:
            raise EOFError(f"PTY EOF: got {len(buf)}/{n} bytes")
        buf.extend(chunk)
    return bytes(buf)


def pty_write_all(fd: int, data: bytes, timeout_s: float = 5.0) -> None:
    import time
    view = memoryview(data)
    sent = 0
    end_t = time.monotonic() + timeout_s
    while sent < len(data):
        rem = end_t - time.monotonic()
        if rem <= 0:
            raise TimeoutError(f"PTY write timed out after {sent}/{len(data)} bytes")
        _, w, _ = select.select([], [fd], [], rem)
        if not w:
            raise TimeoutError(f"PTY write select timed out after {sent}/{len(data)} bytes")
        n = os.write(fd, view[sent:])
        if n <= 0:
            raise OSError("PTY write returned 0")
        sent += n


def open_raw_pty():
    master_fd, slave_fd = pty.openpty()
    tty.setraw(slave_fd, termios.TCSANOW)
    tty.setraw(master_fd, termios.TCSANOW)
    slave_path = os.ttyname(slave_fd)
    return master_fd, slave_fd, slave_path


# ---- Test 1 & 2: Stock BG95-M3 DIAG PTY + Qualcomm PBL Sahara v2 PTY -----

def run_diag_simulator(master_fd: int, result: dict, prefix_noise: bytes = b""):
    try:
        rx = pty_read_exact(master_fd, len(DIAG_EDL_CMD), timeout_s=5.0)
        result["rx"] = rx
        if rx != DIAG_EDL_CMD:
            result["error"] = f"DIAG cmd mismatch: got {rx.hex()}, expected {DIAG_EDL_CMD.hex()}"
            return
        pty_write_all(master_fd, prefix_noise + DIAG_EDL_CMD, timeout_s=5.0)
        result["ok"] = True
    except Exception as exc:
        result["error"] = repr(exc)


def run_sahara_pbl_simulator(master_fd: int, elf_size: int, use_64bit_mix: bool, result: dict):
    try:
        # 1. Send 48-byte SAHARA_HELLO
        hello = struct.pack("<IIIIIIIIIIII", SAHARA_HELLO, 48, 2, 1, 1024, 0, 0, 0, 0, 0, 0, 0)
        assert len(hello) == 48
        pty_write_all(master_fd, hello, timeout_s=5.0)

        # 2. Read & verify 48-byte SAHARA_HELLO_RESP
        resp = pty_read_exact(master_fd, 48, timeout_s=5.0)
        fields = struct.unpack("<IIIIIIIIIIII", resp)
        cmd, length, ver, ver_min, status, mode = fields[:6]
        if (cmd, length, ver, ver_min, status, mode) != (SAHARA_HELLO_RESP, 48, 2, 1, 0, 0):
            result["error"] = f"Bad SAHARA_HELLO_RESP: {fields[:6]}"
            return
        if any(fields[6:]):
            result["error"] = f"Non-zero reserved words in SAHARA_HELLO_RESP: {fields[6:]}"
            return

        # 3. Request the entire ELF in non-uniform chunks (including header, segments, odd tail)
        #    and mix 32-bit SAHARA_READ_DATA (0x03) + 64-bit SAHARA_64_READ_DATA (0x12).
        chunk_plan = []
        # First request ELF header (52 B) and program headers (256 B) like real Qualcomm PBL
        pos = 0
        sizes = [52, 256, 1024, 4096, 333, 8192, 4096, 1777, 16384]
        idx = 0
        while pos < elf_size:
            sz = min(sizes[idx % len(sizes)], elf_size - pos)
            chunk_plan.append((pos, sz))
            pos += sz
            idx += 1

        # Reorder middle chunks slightly to ensure loader honors arbitrary offsets!
        if len(chunk_plan) > 4:
            chunk_plan[2], chunk_plan[3] = chunk_plan[3], chunk_plan[2]

        received = bytearray(elf_size)
        image_id = 13  # SBL/EDL image id
        for i, (off, sz) in enumerate(chunk_plan):
            if use_64bit_mix and (i % 2 == 1):
                req = struct.pack("<IIQQQ", SAHARA_64_READ_DATA, 32, image_id, off, sz)
            else:
                req = struct.pack("<IIIII", SAHARA_READ_DATA, 20, image_id, off, sz)
            pty_write_all(master_fd, req, timeout_s=5.0)
            chunk = pty_read_exact(master_fd, sz, timeout_s=5.0)
            received[off:off + sz] = chunk

        # 4. Send SAHARA_END_IMAGE_TX (status=0)
        end_pkt = struct.pack("<IIII", SAHARA_END_IMAGE_TX, 16, image_id, 0)
        pty_write_all(master_fd, end_pkt, timeout_s=5.0)

        # 5. Receive 8-byte SAHARA_DONE
        done_pkt = pty_read_exact(master_fd, 8, timeout_s=5.0)
        done_cmd, done_len = struct.unpack("<II", done_pkt)
        if (done_cmd, done_len) != (SAHARA_DONE, 8):
            result["error"] = f"Bad SAHARA_DONE: cmd={done_cmd:#x} len={done_len}"
            return

        # 6. Send 12-byte SAHARA_DONE_RESP (image_tx_status=0)
        done_resp = struct.pack("<III", SAHARA_DONE_RESP, 12, 0)
        pty_write_all(master_fd, done_resp, timeout_s=5.0)

        result["sha256"] = hashlib.sha256(received).hexdigest()
        result["chunks"] = len(chunk_plan)
        result["bytes"] = len(received)
        result["ok"] = True
    except Exception as exc:
        result["error"] = repr(exc)


def test_pty_diag_and_sahara():
    print("=== [1/3] PTY Stock BG95-M3 DIAG Trigger + Qualcomm PBL Sahara v2 Upload ===")

    rng = random.Random(0xB695ED1)
    synthetic_elf = b"\x7fELF\x01\x01\x01\x00" + rng.randbytes(65536 + 777)
    expected_sha = hashlib.sha256(synthetic_elf).hexdigest()

    with tempfile.TemporaryDirectory(prefix="bg95_sahara_") as td:
        elf_path = os.path.join(td, "bg95_a7_edl.elf")
        with open(elf_path, "wb") as f:
            f.write(synthetic_elf)

        # Combined DIAG -> Sahara test via real PTYs
        diag_m, diag_s, diag_path = open_raw_pty()
        edl_m, edl_s, edl_path = open_raw_pty()
        diag_res = {}
        sahara_res = {}
        try:
            t_diag = threading.Thread(
                target=run_diag_simulator,
                args=(diag_m, diag_res, b"\x10\x00\x7e"),  # leading async DIAG bytes before ACK
                daemon=True,
            )
            t_sahara = threading.Thread(
                target=run_sahara_pbl_simulator,
                args=(edl_m, len(synthetic_elf), True, sahara_res),
                daemon=True,
            )
            t_diag.start()
            t_sahara.start()

            proc = subprocess.run(
                [EDL_LOAD_BIN, "--diag-tty", diag_path, "--edl-tty", edl_path, "--fw", elf_path],
                capture_output=True,
                text=True,
                timeout=15,
            )
            t_diag.join(timeout=5.0)
            t_sahara.join(timeout=5.0)

            print(proc.stdout.rstrip())
            if proc.stderr.strip():
                print(proc.stderr.rstrip(), file=sys.stderr)

            assert proc.returncode == 0, f"bg95_edl_load failed (rc={proc.returncode})"
            assert diag_res.get("ok"), f"DIAG simulator failed: {diag_res}"
            assert diag_res["rx"] == DIAG_EDL_CMD, "DIAG wire bytes mismatch"
            assert sahara_res.get("ok"), f"Sahara simulator failed: {sahara_res}"
            assert sahara_res["sha256"] == expected_sha, (
                f"Sahara ELF SHA-256 mismatch: got {sahara_res['sha256']} != {expected_sha}"
            )
            print(
                f"[PASS] DIAG EDL cmd ({DIAG_EDL_CMD.hex()}) ACKed + Sahara v2 uploaded "
                f"{sahara_res['bytes']} B in {sahara_res['chunks']} chunks (32+64-bit READ_DATA) "
                f"SHA-256={expected_sha[:16]}..."
            )
        finally:
            for fd in (diag_m, diag_s, edl_m, edl_s):
                try:
                    os.close(fd)
                except OSError:
                    pass


# ---- Test 3: MUSB1 Volatile EP0 Opcodes (0x40, 0x41, 0x42, 0xFE, 0xFF) ---

class VolatileBg95SdrState(MockBg95SdrState):
    def __init__(self):
        super().__init__()
        self.dsp_chunks = {}  # (target_mem, offset) -> bytes
        self.dsp_mem = {}     # target_mem -> bytearray
        self.dsp_loaded_bytes = 0
        self.dsp_state = 0    # 0=idle, 1=loaded, 2=running
        self.dsp_entry_pa = 0
        self.dsp_flags = 0
        self.reboot_events = []  # list of (b_req, delay_ms)

    def handle_setup(self, setup: bytes, out_data: bytes):
        bm_req_type, b_req, w_val, w_idx, w_len = struct.unpack("<BBHHH", setup)
        is_in = (bm_req_type & 0x80) != 0
        req_type = (bm_req_type >> 5) & 0x03

        if req_type == 2:
            with self.lock:
                if not is_in and b_req == REQ_DSP_LOAD:
                    target_mem = (w_idx >> 8) & 0xFF
                    offset = ((w_idx & 0xFF) << 16) | w_val
                    assert len(out_data) <= 512, f"REQ_DSP_LOAD chunk > 512 B: {len(out_data)}"
                    self.dsp_chunks[(target_mem, offset)] = bytes(out_data)
                    buf = self.dsp_mem.setdefault(target_mem, bytearray())
                    end = offset + len(out_data)
                    if end > len(buf):
                        buf.extend(b"\x00" * (end - len(buf)))
                    buf[offset:end] = out_data
                    self.dsp_loaded_bytes += len(out_data)
                    self.dsp_state = 1
                    return None
                if not is_in and b_req == REQ_DSP_BOOT:
                    assert len(out_data) == 8, f"REQ_DSP_BOOT len={len(out_data)}"
                    entry_pa, flags = struct.unpack("<II", out_data)
                    self.dsp_entry_pa = entry_pa
                    self.dsp_flags = flags
                    self.dsp_state = 2
                    self.dsp_heartbeat += 10
                    return None
                if is_in and b_req == REQ_DSP_STATUS:
                    self.dsp_heartbeat += 1
                    return struct.pack(
                        "<IIII",
                        self.dsp_state,
                        self.dsp_entry_pa,
                        self.dsp_loaded_bytes,
                        self.dsp_heartbeat,
                    )[:w_len]
                if not is_in and b_req in (REQ_REBOOT_EDL, REQ_REBOOT_STOCK):
                    assert len(out_data) == 0, f"REQ_REBOOT expected 0 B, got {len(out_data)}"
                    self.reboot_events.append((b_req, w_val))
                    return None

        return super().handle_setup(setup, out_data)


class VolatileMusb1Server(MockMusb1Server):
    def __init__(self):
        super().__init__(host="127.0.0.1", port=0)
        self.state = VolatileBg95SdrState()


def test_musb1_volatile_ep0_opcodes():
    print("\n=== [2/3] MUSB1 Volatile EP0 Opcodes via libbg95UsbSdrSupport.so (OCIMEM + Reboot) ===")

    rng = random.Random(0xD5910AD)
    dsp_ocimem_bin = rng.randbytes(4096 + 137)  # 9 chunks: 8x512 + 137
    ocimem_sha = hashlib.sha256(dsp_ocimem_bin).hexdigest()

    dsp_ddr_bin = rng.randbytes(70000 + 33)  # > 64 KiB -> tests wIndex high-offset byte!
    ddr_sha = hashlib.sha256(dsp_ddr_bin).hexdigest()

    with tempfile.TemporaryDirectory(prefix="bg95_dsp_") as td:
        ocimem_path = os.path.join(td, "bg95_dsp_ocimem.bin")
        ddr_path = os.path.join(td, "bg95_dsp_ddr.bin")
        with open(ocimem_path, "wb") as f:
            f.write(dsp_ocimem_bin)
        with open(ddr_path, "wb") as f:
            f.write(dsp_ddr_bin)

        # Case A: OCIMEM load via `dsp_fw` kwarg + dsp_status + reboot_edl + reboot_stock
        srv = VolatileMusb1Server()
        srv.start()
        try:
            dev = SoapySDR.Device({
                "driver": "bg95usb",
                "musb": srv.endpoint,
                "dsp_fw": ocimem_path,
                "dsp_entry": "0x08620000",
                "dsp_flags": "0x00000003",
            })
            try:
                status_json = dev.readSetting("dsp_status")
                print(f"  readSetting('dsp_status') = {status_json}")
                st = json.loads(status_json)
                assert st["state"] == 2, f"Expected DSP state=2, got {st}"
                assert st["entry_pa"] == 0x08620000, f"Unexpected entry_pa: {st}"
                assert st["loaded_bytes"] == len(dsp_ocimem_bin), f"Unexpected loaded_bytes: {st}"
                assert st["dsp_heartbeat"] > 42, f"Unexpected dsp_heartbeat: {st}"

                assert 0 in srv.state.dsp_mem, "OCIMEM target_mem=0 not populated"
                got_sha = hashlib.sha256(bytes(srv.state.dsp_mem[0])).hexdigest()
                assert got_sha == ocimem_sha, f"OCIMEM reassembly SHA-256 mismatch: {got_sha} != {ocimem_sha}"
                assert srv.state.dsp_flags == 0x00000003, f"Unexpected dsp_flags: {srv.state.dsp_flags:#x}"
                print(
                    f"[PASS] REQ_DSP_LOAD (OCIMEM, {len(dsp_ocimem_bin)} B) + REQ_DSP_BOOT + "
                    f"REQ_DSP_STATUS verified (SHA-256={got_sha[:16]}...)"
                )

                dev.writeSetting("reboot_edl", "250")
                dev.writeSetting("reboot_stock", "75")
                assert srv.state.reboot_events == [
                    (REQ_REBOOT_EDL, 250),
                    (REQ_REBOOT_STOCK, 75),
                ], f"Unexpected reboot events: {srv.state.reboot_events}"
                print("[PASS] REQ_REBOOT_EDL (0xFE, delay_ms=250) & REQ_REBOOT_STOCK (0xFF, delay_ms=75) verified")
            finally:
                dev = None
        finally:
            srv.stop()

        # Case B: DDR load (>64 KiB, testing 24-bit offset & target_mem=1) via BG95_SDR_DSP_BIN env var
        print("\n=== [3/3] MUSB1 DDR DSP Load (>64 KiB, BG95_SDR_DSP_BIN env) ===")
        srv2 = VolatileMusb1Server()
        srv2.start()
        old_env = os.environ.get("BG95_SDR_DSP_BIN")
        os.environ["BG95_SDR_DSP_BIN"] = ddr_path
        try:
            dev2 = SoapySDR.Device({
                "driver": "bg95usb",
                "musb": srv2.endpoint,
                "dsp_entry": "0x80010000",  # DDR + 0x10000 -> crosses 0x20000 boundary!
            })
            try:
                st2 = json.loads(dev2.readSetting("dsp_status"))
                assert st2["state"] == 2
                assert st2["entry_pa"] == 0x80010000
                assert st2["loaded_bytes"] == len(dsp_ddr_bin)
                assert 1 in srv2.state.dsp_mem, "DDR target_mem=1 not populated"
                slice_bytes = bytes(srv2.state.dsp_mem[1][0x10000:0x10000 + len(dsp_ddr_bin)])
                got_ddr_sha = hashlib.sha256(slice_bytes).hexdigest()
                assert got_ddr_sha == ddr_sha, f"DDR reassembly SHA-256 mismatch: {got_ddr_sha} != {ddr_sha}"
                print(
                    f"[PASS] REQ_DSP_LOAD (DDR @ 0x80010000, {len(dsp_ddr_bin)} B via BG95_SDR_DSP_BIN) "
                    f"verified (SHA-256={got_ddr_sha[:16]}...)"
                )
            finally:
                dev2 = None
        finally:
            if old_env is None:
                os.environ.pop("BG95_SDR_DSP_BIN", None)
            else:
                os.environ["BG95_SDR_DSP_BIN"] = old_env
            srv2.stop()


def main():
    test_pty_diag_and_sahara()
    test_musb1_volatile_ep0_opcodes()
    print("\n=== ALL EDL/SAHARA AUTOLOADER + VOLATILE EP0 OPCODE TESTS PASSED ===")
    return 0


if __name__ == "__main__":
    sys.exit(main())
