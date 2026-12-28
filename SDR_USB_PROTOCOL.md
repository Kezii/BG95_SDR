# BG95SDR USB Wire Protocol (`BSDR` v1)

Frozen wire contract shared across:
- `bg95-sdr-fw/hal` & `bg95-sdr-fw/rf` (Rust `no_std` protocol/RF types)
- `bg95-sdr-fw/a7/bg95-a7` (Cortex-A7 Embassy DWC3 USB 2.0 HS device firmware)
- `bg95-sdr-fw/dsp/bg95-dsp` (Hexagon DSP SDR105/CCS/RXFE/TX_TOP firmware)
- `bg95-sdr-fw/soapy_bg95_usb` (SoapySDR 0.9.0 C++ host plugin over `libusb-1.0` and `MUSB1` TCP/Unix socket)

---

## 1. USB Device Descriptors (High-Speed USB 2.0)

- **VID / PID**: `0x2C7C` / `0x0795` (non-overlapping with stock Quectel `0x2C7C:0x0700` so Linux `option` does not bind)
- **Strings**:
  - `1` (`iManufacturer`): `"BG95SDR (Embassy)"`
  - `2` (`iProduct`): `"BG95SDR MDM9205 SDR105"`
  - `3` (`iSerialNumber`): `"BG95SDR01"`
- **Configuration 1** (`bNumInterfaces = 1`, `bmAttributes = 0x80`, `bMaxPower = 250` [500 mA]):
  - **Interface 0**: `bInterfaceClass = 0xFF` (Vendor), `bInterfaceSubClass = 0x53` (`'S'`), `bInterfaceProtocol = 0x01`, `bNumEndpoints = 2`:
    - **EP1 IN (`0x81`, DWC3 phys EP 3)**: Bulk IN, `wMaxPacketSize = 512` (RX I/Q stream)
    - **EP1 OUT (`0x01`, DWC3 phys EP 2)**: Bulk OUT, `wMaxPacketSize = 512` (TX I/Q stream)

---

## 2. Vendor EP0 Control Requests (`bmRequestType`: `0x40` Host->Dev, `0xC0` Dev->Host)

All multi-byte fields are **little-endian**. `wIndex` selects direction/channel (`0 = RX`, `1 = TX`) unless noted.

| `bRequest` | Name | Dir | `wValue` | `wIndex` | Payload | Semantics |
|---:|---|---|---|---|---|---|
| `0x01` | `GET_INFO` | IN | `0` | `0` | 32 B | `{magic="BSDR"[4], u16 ver=1, u16 hwid=0x021B, u32 caps, u32 min_freq_khz, u32 max_freq_khz, u32 max_rate_hz, u32 dsp_status, u32 fw_rev}` |
| `0x10` | `SET_FREQ` | OUT | `0` | `ch` | 8 B | `{u64 freq_hz}` (699_000_000 .. 2_200_000_000 Hz; SDR105 PLL + band switch) |
| `0x11` | `GET_FREQ` | IN | `0` | `ch` | 8 B | `{u64 freq_hz}` |
| `0x12` | `SET_SAMPLE_RATE` | OUT | `0` | `ch` | 4 B | `{u32 rate_hz}` (`240_000`, `480_000`, `960_000`, `1_920_000`, `3_840_000`, `7_680_000`, `15_360_000`) |
| `0x13` | `GET_SAMPLE_RATE` | IN | `0` | `ch` | 4 B | `{u32 rate_hz}` |
| `0x14` | `SET_BANDWIDTH` | OUT | `0` | `ch` | 4 B | `{u32 bw_hz}` (`200_000`, `1_400_000`, `3_000_000`, `5_000_000`, `10_000_000`, `15_000_000`, `20_000_000`) |
| `0x15` | `GET_BANDWIDTH` | IN | `0` | `ch` | 4 B | `{u32 bw_hz}` |
| `0x16` | `SET_GAIN` | OUT | `elem` | `ch` | 8 B | `{u32 elem_id, i32 gain_mdb}` (`0=OVERALL`, `1=LNA` [0..36 dB], `2=VGA` [0..30 dB], `3=TIA` [0..12 dB], `4=TX_PA` [-30..+23 dBm]) |
| `0x17` | `GET_GAIN` | IN | `elem` | `ch` | 4 B | `{i32 gain_mdb}` |
| `0x18` | `SET_ANTENNA` | OUT | `0` | `ch` | 4 B | `{u32 ant_id}` (`0=RX_MAIN`, `1=RX_AUX`, `2=TX_MAIN`, `3=LOOPBACK`) |
| `0x19` | `GET_ANTENNA` | IN | `0` | `ch` | 4 B | `{u32 ant_id}` |
| `0x1A` | `SET_AGC` | OUT | `0` | `ch` | 4 B | `{u32 enable}` (`0=manual`, `1=auto`) |
| `0x1B` | `GET_AGC` | IN | `0` | `ch` | 4 B | `{u32 enable}` |
| `0x1C` | `SET_DC_OFFSET` | OUT | `0` | `ch` | 4 B | `{u32 enable}` (`0=off`, `1=on`) |
| `0x20` | `STREAM_CTRL` | OUT | `0` | `0` | 8 B | `{u32 mode (0=STOP, 1=RX, 2=TX, 3=DUPLEX), u32 flags (bit0=FRAMED_HDR, bit1=TEST_TONE, bit2=LOOPBACK)}` |
| `0x21` | `GET_STATS` | IN | `0` | `0` | 24 B | `{u32 rx_frames, u32 rx_drops, u32 tx_frames, u32 tx_underruns, u32 rffe_ops, u32 dsp_heartbeat}` |
| `0x30` | `RFFE_RW` | OUT | `bus<<8\|usid` | `addr` | 4 B | `{u8 val, u8 is_read, u16 rsvd}` (optional MIPI RFFE debug peek/poke) |
| `0x31` | `RFFE_GET_LAST` | IN | `0` | `0` | 4 B | `{u8 val, u8 status, u16 rsvd}` |
| `0x40` | `REQ_DSP_LOAD` | OUT | `offset_lo16` | `(target_mem<<8)\|offset_hi8` | `<=512` B | Copy volatile DSP payload into target memory (`target_mem=0`: OCIMEM `0x0862_0000`, max 32 KiB; `target_mem=1`: DDR `0x8000_0000`) |
| `0x41` | `REQ_DSP_BOOT` | OUT | `0` | `0` | 8 B | `{u32 entry_pa, u32 flags}` (`flags` bit 0 = `1`: real QDSP6SS hardware reset-release sequence; bit 0 = `0`: dry-run/sim) |
| `0x42` | `REQ_DSP_STATUS` | IN | `0` | `0` | 16 B | `{u32 state, u32 entry_pa, u32 loaded_bytes, u32 dsp_heartbeat}` (`state`: `0=IDLE, 1=LOADED, 2=BOOTING, 3=RUNNING, 0xFF=ERR`) |
| `0xFE` | `REQ_REBOOT_EDL` | OUT | `delay_ms` | `0` | 0 B | Write `0x00000001` to `TCSR_BOOT_MISC_DETECT` (`0x0193D100`) and trigger `APCS_WDT` (`0x0B017000`: `+0x08=1, +0x14=1, +0x04=1`) warm reset back into PBL EDL (`05c6:9008`) |
| `0xFF` | `REQ_REBOOT_STOCK` | OUT | `delay_ms` | `0` | 0 B | Write `0x00000000` to `TCSR_BOOT_MISC_DETECT` (`0x0193D100`) and trigger `APCS_WDT` (`0x0B017000`: `+0x08=1, +0x14=1, +0x04=1`) warm reset back into stock (`2c7c:0700`) |

`caps` bitmask in `GET_INFO`:
- `bit 0 (0x01)`: `CAP_RX`
- `bit 1 (0x02)`: `CAP_TX`
- `bit 2 (0x04)`: `CAP_CS16`
- `bit 3 (0x08)`: `CAP_DSP_SMEM` (Hexagon DSP peer active)
- `bit 4 (0x10)`: `CAP_TEST_TONE` (NCO test-tone generator available for sim/bench)
- `bit 5 (0x20)`: `CAP_LOOPBACK` (TX->RX digital loopback)

---

## 3. Bulk I/Q Streaming Format (`EP1 IN 0x81`, `EP1 OUT 0x01`)

When `STREAM_CTRL.flags & 0x01` (`FRAMED_HDR`, default):
```c
struct Bg95IqFrameHdr {
    uint8_t  magic[4];   // "BQI1"
    uint16_t flags;      // bit0=OVERFLOW, bit1=TEST_TONE, bit2=TX_BURST
    uint16_t n_pairs;    // number of CS16 (i16 I, i16 Q) sample pairs following (e.g. 124 -> 512 B USB packet)
    uint32_t seq;        // monotonic frame sequence counter
    uint32_t vstmr_ts;   // 19.2 MHz UNIV_STMR / QTimer timestamp
}; // 16 bytes, followed by n_pairs * 4 bytes of LE int16_t {I, Q}
```
When `FRAMED_HDR == 0`, payloads are raw packed little-endian `CS16` (`int16_t I, int16_t Q`).

---

## 4. Safe Reversible Flashing Contract (NEVER Run Against Physical Device Automatically)

- **RAM-only / EDL dry-run first** and **full NAND partition backup (`dump_flash.py`) mandatory** before ever touching real flash.
- Stock partitions (`sbl1`, `tz`, `rpm`, `efs2`, `modem` NV) MUST NEVER be erased; custom firmware replaces ONLY `apps` (`apps.mbn`) and/or `modem` (`qdsp6sw.mbn`) as signed/wrapped ELF/MBN with SHA-256 verified stock backups for instant 1-command Firehose rollback.
