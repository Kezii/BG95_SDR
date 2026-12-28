#!/usr/bin/env python3
"""
Mock MUSB1 BG95SDR device server + live E2E SoapySDR 0.9.0 test suite.

Implements the frozen `SDR_USB_PROTOCOL.md` (BSDR v1) wire contract over
`MUSB1` (16-byte LE header `<4sBBBBII`, magic b"MUSB", ver=1) on both TCP and
AF_UNIX sockets, and verifies:
  1. `SoapySDRUtil --find="driver=bg95usb,musb=..."`
  2. `SoapySDRUtil --probe="driver=bg95usb,musb=..."`
  3. Compiled C++ `test_soapy_client` exercising all control, gain, antenna,
     DC-offset, settings, CS16/CF32 NCO tone streaming, overflow flag, and
     TX->RX digital loopback over BOTH TCP and AF_UNIX!
"""

import argparse
import math
import os
import select
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time

# ---- MUSB1 Wire Protocol -------------------------------------------------

MUSB1_MAGIC = b"MUSB"
MUSB1_VERSION = 1
MUSB1_HDR = struct.Struct("<4sBBBBII")
MUSB1_HDR_SIZE = 16
MUSB1_IFACE_CTRL = 0xFF
MUSB1_IFACE_0 = 0

MUSB1_MSG_HELLO = 0x01
MUSB1_MSG_BUS_EVENT = 0x02
MUSB1_MSG_EP0_SETUP = 0x03
MUSB1_MSG_EP0_DATA = 0x04
MUSB1_MSG_BULK_OUT = 0x05
MUSB1_MSG_BULK_IN = 0x06
MUSB1_MSG_PING = 0x0A
MUSB1_MSG_PONG = 0x0B

MUSB1_FLAG_ZLP = 1 << 0

# ---- BG95SDR USB Protocol (SDR_USB_PROTOCOL.md) ------------------

USB_VID = 0x2C7C
USB_PID = 0x0795

REQ_GET_INFO = 0x01
REQ_SET_FREQ = 0x10
REQ_GET_FREQ = 0x11
REQ_SET_SAMPLE_RATE = 0x12
REQ_GET_SAMPLE_RATE = 0x13
REQ_SET_BANDWIDTH = 0x14
REQ_GET_BANDWIDTH = 0x15
REQ_SET_GAIN = 0x16
REQ_GET_GAIN = 0x17
REQ_SET_ANTENNA = 0x18
REQ_GET_ANTENNA = 0x19
REQ_SET_AGC = 0x1A
REQ_GET_AGC = 0x1B
REQ_SET_DC_OFFSET = 0x1C
REQ_STREAM_CTRL = 0x20
REQ_GET_STATS = 0x21
REQ_RFFE_RW = 0x30
REQ_RFFE_GET_LAST = 0x31

CAP_ALL = 0x01 | 0x02 | 0x04 | 0x08 | 0x10 | 0x20

STREAM_STOP = 0
STREAM_RX = 1
STREAM_TX = 2
STREAM_DUPLEX = 3

STREAM_FLAG_FRAMED = 1 << 0
STREAM_FLAG_TEST_TONE = 1 << 1
STREAM_FLAG_LOOPBACK = 1 << 2

IQ_HDR = struct.Struct("<4sHHII")
IQ_FLAG_OVERFLOW = 1 << 0
IQ_FLAG_TEST_TONE = 1 << 1
IQ_FLAG_TX_BURST = 1 << 2


def make_usb_string_desc(text: str) -> bytes:
    raw = text.encode("utf-16le")
    return bytes([2 + len(raw), 0x03]) + raw


USB_DEV_DESC = struct.pack(
    "<BBHBBBBHHHBBBB",
    18,       # bLength
    0x01,     # bDescriptorType = DEVICE
    0x0200,   # bcdUSB = 2.00
    0xFF,     # bDeviceClass = Vendor
    0x00,     # bDeviceSubClass
    0x00,     # bDeviceProtocol
    64,       # bMaxPacketSize0
    USB_VID,  # idVendor
    USB_PID,  # idProduct
    0x0100,   # bcdDevice
    1,        # iManufacturer
    2,        # iProduct
    3,        # iSerialNumber
    1,        # bNumConfigurations
)

USB_CFG_DESC = (
    # Configuration descriptor (9B)
    struct.pack("<BBHBBBBB", 9, 0x02, 32, 1, 1, 0, 0x80, 250) +
    # Interface 0 descriptor (9B): Vendor / 'S' / 0x01, 2 endpoints
    struct.pack("<BBBBBBBBB", 9, 0x04, 0, 0, 2, 0xFF, 0x53, 0x01, 0) +
    # EP1 IN 0x81 Bulk 512B (7B)
    struct.pack("<BBBBHB", 7, 0x05, 0x81, 0x02, 512, 0) +
    # EP1 OUT 0x01 Bulk 512B (7B)
    struct.pack("<BBBBHB", 7, 0x05, 0x01, 0x02, 512, 0)
)

USB_STRINGS = {
    0: bytes([4, 0x03, 0x09, 0x04]),  # LANGID en-US
    1: make_usb_string_desc("BG95SDR (Embassy)"),
    2: make_usb_string_desc("MDM9205 SDR105 USB SDR"),
    3: make_usb_string_desc("BG95SDR01"),
}


def encode_musb1(msg_type: int, iface: int, flags: int, seq: int, payload: bytes) -> bytes:
    return MUSB1_HDR.pack(MUSB1_MAGIC, MUSB1_VERSION, msg_type, iface, flags, seq, len(payload)) + payload


class MockBg95SdrState:
    def __init__(self):
        self.lock = threading.Lock()
        self.dev_addr = 0
        self.config = 0
        self.freq_hz = {0: 915_000_000, 1: 915_000_000}
        self.rate_hz = {0: 1_920_000, 1: 1_920_000}
        self.bw_hz = {0: 5_000_000, 1: 5_000_000}
        # gains[(ch, elem_id)] = mdb
        self.gains_mdb = {
            (0, 0): 30000,
            (0, 1): 18000,
            (0, 2): 12000,
            (0, 3): 0,
            (1, 0): 0,
            (1, 4): 0,
        }
        self.antenna = {0: 0, 1: 2}
        self.agc = {0: 0, 1: 0}
        self.dc_offset = {0: 1, 1: 0}
        self.stream_mode = STREAM_STOP
        self.stream_flags = STREAM_FLAG_FRAMED
        self.rffe_last = (0, 0)
        self.rx_frames = 0
        self.rx_drops = 0
        self.tx_frames = 0
        self.tx_underruns = 0
        self.rffe_ops = 0
        self.dsp_heartbeat = 42

        # Tone generator state
        self.tone_seq = 0
        self.tone_sample_idx = 0
        self.vstmr_ts = 192000  # 10 ms initial offset

    def handle_setup(self, setup: bytes, out_data: bytes) -> bytes | None:
        bm_req_type, b_req, w_val, w_idx, w_len = struct.unpack("<BBHHH", setup)
        is_in = (bm_req_type & 0x80) != 0
        req_type = (bm_req_type >> 5) & 0x03

        # Standard USB 2.0 requests
        if req_type == 0:
            if is_in and b_req == 0x06:  # GET_DESCRIPTOR
                desc_type = (w_val >> 8) & 0xFF
                desc_idx = w_val & 0xFF
                if desc_type == 0x01:
                    return USB_DEV_DESC[:w_len]
                if desc_type == 0x02:
                    return USB_CFG_DESC[:w_len]
                if desc_type == 0x03:
                    return USB_STRINGS.get(desc_idx, b"\x02\x03")[:w_len]
                return b""
            if not is_in and b_req == 0x05:  # SET_ADDRESS
                with self.lock:
                    self.dev_addr = w_val & 0x7F
                return None
            if not is_in and b_req == 0x09:  # SET_CONFIGURATION
                with self.lock:
                    self.config = w_val & 0xFF
                return None
            return b"" if is_in else None

        # Vendor requests (SDR_USB_PROTOCOL.md §2)
        if req_type == 2:
            with self.lock:
                self.dsp_heartbeat += 1
                if is_in:
                    if b_req == REQ_GET_INFO:
                        return struct.pack(
                            "<4sHHIIIIII",
                            b"BSDR",
                            1,
                            0x021B,
                            CAP_ALL,
                            699_000,
                            2_200_000,
                            15_360_000,
                            1,
                            0x00010000,
                        )[:w_len]
                    if b_req == REQ_GET_FREQ:
                        return struct.pack("<Q", self.freq_hz.get(w_idx, 915_000_000))[:w_len]
                    if b_req == REQ_GET_SAMPLE_RATE:
                        return struct.pack("<I", self.rate_hz.get(w_idx, 1_920_000))[:w_len]
                    if b_req == REQ_GET_BANDWIDTH:
                        return struct.pack("<I", self.bw_hz.get(w_idx, 5_000_000))[:w_len]
                    if b_req == REQ_GET_GAIN:
                        return struct.pack("<i", self.gains_mdb.get((w_idx, w_val), 0))[:w_len]
                    if b_req == REQ_GET_ANTENNA:
                        return struct.pack("<I", self.antenna.get(w_idx, 0))[:w_len]
                    if b_req == REQ_GET_AGC:
                        return struct.pack("<I", self.agc.get(w_idx, 0))[:w_len]
                    if b_req == REQ_GET_STATS:
                        return struct.pack(
                            "<IIIIII",
                            self.rx_frames,
                            self.rx_drops,
                            self.tx_frames,
                            self.tx_underruns,
                            self.rffe_ops,
                            self.dsp_heartbeat,
                        )[:w_len]
                    if b_req == REQ_RFFE_GET_LAST:
                        return struct.pack("<BBH", self.rffe_last[0], self.rffe_last[1], 0)[:w_len]
                    return b"\x00" * w_len
                else:
                    if b_req == REQ_SET_FREQ and len(out_data) >= 8:
                        self.freq_hz[w_idx] = struct.unpack_from("<Q", out_data, 0)[0]
                    elif b_req == REQ_SET_SAMPLE_RATE and len(out_data) >= 4:
                        self.rate_hz[w_idx] = struct.unpack_from("<I", out_data, 0)[0]
                    elif b_req == REQ_SET_BANDWIDTH and len(out_data) >= 4:
                        self.bw_hz[w_idx] = struct.unpack_from("<I", out_data, 0)[0]
                    elif b_req == REQ_SET_GAIN and len(out_data) >= 8:
                        elem_id, mdb = struct.unpack_from("<Ii", out_data, 0)
                        self.gains_mdb[(w_idx, elem_id)] = mdb
                        if w_idx == 0 and elem_id in (1, 2, 3):
                            self.gains_mdb[(0, 0)] = (
                                self.gains_mdb.get((0, 1), 0)
                                + self.gains_mdb.get((0, 2), 0)
                                + self.gains_mdb.get((0, 3), 0)
                            )
                    elif b_req == REQ_SET_ANTENNA and len(out_data) >= 4:
                        self.antenna[w_idx] = struct.unpack_from("<I", out_data, 0)[0]
                    elif b_req == REQ_SET_AGC and len(out_data) >= 4:
                        self.agc[w_idx] = 1 if struct.unpack_from("<I", out_data, 0)[0] else 0
                    elif b_req == REQ_SET_DC_OFFSET and len(out_data) >= 4:
                        self.dc_offset[w_idx] = 1 if struct.unpack_from("<I", out_data, 0)[0] else 0
                    elif b_req == REQ_STREAM_CTRL and len(out_data) >= 8:
                        mode, flags = struct.unpack_from("<II", out_data, 0)
                        was_rx = bool(self.stream_mode & STREAM_RX)
                        now_rx = bool(mode & STREAM_RX)
                        self.stream_mode = mode
                        self.stream_flags = flags
                        if now_rx and not was_rx:
                            self.tone_seq = 0
                            self.tone_sample_idx = 0
                    elif b_req == REQ_RFFE_RW and len(out_data) >= 4:
                        val, _is_rd, _rsvd = struct.unpack_from("<BBH", out_data, 0)
                        self.rffe_last = (val, 0)
                        self.rffe_ops += 1
                    return None
        return b"" if is_in else None

    def next_tone_packet(self) -> bytes:
        n_pairs = 124
        with self.lock:
            seq = self.tone_seq
            self.tone_seq += 1
            idx0 = self.tone_sample_idx
            self.tone_sample_idx += n_pairs
            rate = max(1, self.rate_hz.get(0, 1_920_000))
            ts = self.vstmr_ts & 0xFFFFFFFF
            self.vstmr_ts += int(round(n_pairs * 19_200_000.0 / rate))
            framed = bool(self.stream_flags & STREAM_FLAG_FRAMED)
            self.rx_frames += 1

        # Complex exponential at fs/16, amplitude 20000 LSB
        amp = 20000.0
        w = 2.0 * math.pi / 16.0
        samples = bytearray(n_pairs * 4)
        for i in range(n_pairs):
            phi = w * (idx0 + i)
            iv = int(round(amp * math.cos(phi)))
            qv = int(round(amp * math.sin(phi)))
            struct.pack_into("<hh", samples, i * 4, iv, qv)

        if not framed:
            return bytes(samples)

        flags = IQ_FLAG_TEST_TONE
        if seq == 15:
            # Inject one overflow bit on frame 15 to verify SOAPY_SDR_END_ABRUPT propagation
            flags |= IQ_FLAG_OVERFLOW
            with self.lock:
                self.rx_drops += 1
        return IQ_HDR.pack(b"BQI1", flags, n_pairs, seq, ts) + bytes(samples)


class MockMusb1Server:
    def __init__(self, host="127.0.0.1", port=0, unix_path=None):
        self.unix_path = unix_path
        self.state = MockBg95SdrState()
        self.stop_evt = threading.Event()
        self.tx_seq = 0

        if unix_path:
            if os.path.exists(unix_path):
                os.unlink(unix_path)
            self.srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            self.srv.bind(unix_path)
            self.srv.listen(4)
            self.endpoint = f"unix://{unix_path}"
        else:
            self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.srv.bind((host, port))
            self.srv.listen(4)
            bound_host, bound_port = self.srv.getsockname()
            self.endpoint = f"tcp://{bound_host}:{bound_port}"

        self.srv.settimeout(0.1)
        self.thread = threading.Thread(target=self._accept_loop, daemon=True)

    def start(self):
        self.thread.start()

    def stop(self):
        self.stop_evt.set()
        try:
            self.srv.close()
        except OSError:
            pass
        self.thread.join(timeout=2.0)
        if self.unix_path and os.path.exists(self.unix_path):
            try:
                os.unlink(self.unix_path)
            except OSError:
                pass

    def _next_seq(self) -> int:
        self.tx_seq += 1
        return self.tx_seq

    def _accept_loop(self):
        while not self.stop_evt.is_set():
            try:
                conn, _ = self.srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            self._serve_client(conn)

    def _serve_client(self, conn: socket.socket):
        conn.setblocking(False)
        send_lock = threading.Lock()
        client_done = threading.Event()

        def send_frame(msg_type: int, iface: int, flags: int, payload: bytes):
            raw = encode_musb1(msg_type, iface, flags, self._next_seq(), payload)
            with send_lock:
                view = memoryview(raw)
                sent = 0
                while sent < len(raw) and not client_done.is_set():
                    try:
                        n = conn.send(view[sent:])
                        if n <= 0:
                            client_done.set()
                            return
                        sent += n
                    except BlockingIOError:
                        select.select([], [conn], [], 0.05)
                    except OSError:
                        client_done.set()
                        return

        # Greet immediately with MUSB1 HELLO (like real QEMU mdm9205_usb_host_bridge.c)
        hello_pay = struct.pack("<HHBBBBI", USB_VID, USB_PID, 1, 0, 0, 1, 0x00010000)
        send_frame(MUSB1_MSG_HELLO, MUSB1_IFACE_CTRL, 0, hello_pay)

        def rx_producer():
            while not self.stop_evt.is_set() and not client_done.is_set():
                with self.state.lock:
                    mode = self.state.stream_mode
                    flags = self.state.stream_flags
                if (mode & STREAM_RX) and (flags & STREAM_FLAG_TEST_TONE) and not (flags & STREAM_FLAG_LOOPBACK):
                    pkt = self.state.next_tone_packet()
                    send_frame(MUSB1_MSG_BULK_IN, MUSB1_IFACE_0, 0, pkt)
                    time.sleep(0.0005)
                else:
                    time.sleep(0.005)

        prod = threading.Thread(target=rx_producer, daemon=True)
        prod.start()

        rx_buf = bytearray()
        try:
            while not self.stop_evt.is_set() and not client_done.is_set():
                r, _, _ = select.select([conn], [], [], 0.05)
                if not r:
                    continue
                try:
                    chunk = conn.recv(65536)
                except OSError:
                    break
                if not chunk:
                    break
                rx_buf.extend(chunk)

                while len(rx_buf) >= MUSB1_HDR_SIZE:
                    idx = rx_buf.find(MUSB1_MAGIC)
                    if idx < 0:
                        rx_buf.clear()
                        break
                    if idx > 0:
                        del rx_buf[:idx]
                    if len(rx_buf) < MUSB1_HDR_SIZE:
                        break
                    _magic, ver, mtype, iface, _flags, _seq, plen = MUSB1_HDR.unpack_from(rx_buf, 0)
                    if ver != MUSB1_VERSION or plen > 65536:
                        del rx_buf[:1]
                        continue
                    if len(rx_buf) < MUSB1_HDR_SIZE + plen:
                        break
                    payload = bytes(rx_buf[MUSB1_HDR_SIZE:MUSB1_HDR_SIZE + plen])
                    del rx_buf[:MUSB1_HDR_SIZE + plen]

                    if mtype == MUSB1_MSG_HELLO:
                        send_frame(MUSB1_MSG_HELLO, MUSB1_IFACE_CTRL, 0, hello_pay)
                    elif mtype == MUSB1_MSG_PING:
                        send_frame(MUSB1_MSG_PONG, MUSB1_IFACE_CTRL, 0, payload)
                    elif mtype == MUSB1_MSG_EP0_SETUP and len(payload) >= 8:
                        resp = self.state.handle_setup(payload[:8], payload[8:])
                        if resp is not None:
                            zlp_flag = MUSB1_FLAG_ZLP if len(resp) == 0 else 0
                            send_frame(MUSB1_MSG_EP0_DATA, MUSB1_IFACE_CTRL, zlp_flag, resp)
                    elif mtype == MUSB1_MSG_BULK_OUT and iface == MUSB1_IFACE_0:
                        with self.state.lock:
                            self.state.tx_frames += 1
                            loopback = bool(self.state.stream_flags & STREAM_FLAG_LOOPBACK)
                            rx_on = bool(self.state.stream_mode & STREAM_RX)
                            if loopback and rx_on:
                                self.state.rx_frames += 1
                        if loopback and rx_on:
                            # Echo BQI1 TX frame directly back as RX frame
                            send_frame(MUSB1_MSG_BULK_IN, MUSB1_IFACE_0, 0, payload)
        finally:
            client_done.set()
            with self.state.lock:
                self.state.stream_mode = STREAM_STOP
            prod.join(timeout=1.0)
            try:
                conn.close()
            except OSError:
                pass


def run_cmd(cmd, env):
    print(f"\n$ {' '.join(cmd)}")
    proc = subprocess.run(cmd, env=env, capture_output=True, text=True, timeout=30)
    if proc.stdout:
        print(proc.stdout.rstrip())
    if proc.stderr:
        print(proc.stderr.rstrip(), file=sys.stderr)
    return proc


def main():
    ap = argparse.ArgumentParser(description="BG95SDR MUSB1 mock server & SoapySDR E2E verifier")
    ap.add_argument("--serve-only", action="store_true", help="Run mock server indefinitely")
    ap.add_argument("--port", type=int, default=0, help="TCP port (0=ephemeral)")
    ap.add_argument("--unix", type=str, default=None, help="AF_UNIX socket path")
    ap.add_argument("--plugin-dir", type=str, default=None, help="Directory containing libbg95UsbSdrSupport.so")
    ap.add_argument("--client", type=str, default=None, help="Path to compiled test_soapy_client")
    args = ap.parse_args()

    if args.serve_only:
        srv = MockMusb1Server(port=args.port, unix_path=args.unix)
        srv.start()
        print(f"Mock BG95-SDR MUSB1 server listening on {srv.endpoint}", flush=True)
        try:
            while True:
                time.sleep(1.0)
        except KeyboardInterrupt:
            pass
        finally:
            srv.stop()
        return 0

    script_dir = os.path.dirname(os.path.abspath(__file__))
    root_dir = os.path.dirname(script_dir)
    plugin_dir = args.plugin_dir or os.path.join(root_dir, "build")
    client_bin = args.client or os.path.join(plugin_dir, "test_soapy_client")

    env = os.environ.copy()
    env["SOAPY_SDR_PLUGIN_PATH"] = plugin_dir

    # 1) Test over TCP MUSB1
    tcp_srv = MockMusb1Server(host="127.0.0.1", port=args.port)
    tcp_srv.start()
    try:
        dev_args = f"driver=bg95usb,musb={tcp_srv.endpoint}"
        print(f"=== [1/3] SoapySDRUtil --find & --probe ({dev_args}) ===")
        p_find = run_cmd(["SoapySDRUtil", f"--find={dev_args}"], env)
        if p_find.returncode != 0 or "driver = bg95usb" not in p_find.stdout:
            print("[FAIL] SoapySDRUtil --find did not discover bg95usb device", file=sys.stderr)
            return 1

        p_probe = run_cmd(["SoapySDRUtil", f"--probe={dev_args}"], env)
        required_probe_tokens = [
            "driver=bg95usb",
            "hardware=MDM9205-SDR105",
            "hwid=0x021B",
            "RX_MAIN",
            "RX_AUX",
            "TX_MAIN",
            "LOOPBACK",
            "LNA",
            "VGA",
            "TIA",
            "TX_PA",
            "CS16",
            "CF32",
            "test_tone",
            "stats",
        ]
        missing = [tok for tok in required_probe_tokens if tok not in p_probe.stdout]
        if p_probe.returncode != 0 or missing:
            print(f"[FAIL] SoapySDRUtil --probe failed or missing tokens: {missing}", file=sys.stderr)
            return 1

        print(f"\n=== [2/3] C++ E2E Client over MUSB1 TCP ({dev_args}) ===")
        p_cli = run_cmd([client_bin, dev_args], env)
        if p_cli.returncode != 0:
            return p_cli.returncode
    finally:
        tcp_srv.stop()

    # 2) Test over AF_UNIX MUSB1
    with tempfile.TemporaryDirectory(prefix="bg95_musb_") as td:
        sock_path = os.path.join(td, "usb0.sock")
        unix_srv = MockMusb1Server(unix_path=sock_path)
        unix_srv.start()
        try:
            unix_args = f"driver=bg95usb,musb={unix_srv.endpoint}"
            print(f"\n=== [3/3] C++ E2E Client over MUSB1 AF_UNIX ({unix_args}) ===")
            p_unix = run_cmd([client_bin, unix_args], env)
            if p_unix.returncode != 0:
                return p_unix.returncode
        finally:
            unix_srv.stop()

    print("\n=== ALL MOCK MUSB1 TCP + AF_UNIX + SoapySDRUtil + C++ E2E TESTS PASSED ===")
    return 0


if __name__ == "__main__":
    sys.exit(main())
