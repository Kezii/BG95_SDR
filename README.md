# BG95_SDR

Open-source, bare-metal **`no_std` Rust firmware** and **SoapySDR USB 2.0 HS driver** that turns a **Quectel BG95-M3** IoT cellular modem (**Qualcomm MDM9205 + SDR105 RF transceiver**) into a **half-duplex Software-Defined Radio (RX + arbitrary continuous I/Q TX)**.

![](docs/spectrum.png)
![](docs/device.png)

> **Hardware prerequisite:** Requires an unlocked/unsigned-boot BG95-M3 (`AT+QSECBOOTSTAT? = 0`). Only the `apps` (Cortex-A7) and `qdsp` (Hexagon QDSP6v67) partitions are replaced; `SBL1`, `TZ/QSEE`, `RPM`, `MIBIB`, and all `EFS`/NV/IMEI/calibration partitions remain 100% factory stock.

---

## Highlights & Silicon-Verified Performance

Measured directly on physical Quectel BG95-M3 hardware (`HWID 0x021B`):

### Receiver (RX)
- **Frequency coverage:** **`430 – 2290 MHz`** (physical VCO gap `1146 – 1289 MHz`):
  - `430 – 698.9 MHz` (`D=6`): 70 cm Ham, 433.92 MHz ISM, 446 MHz PMR, UHF, B71
  - `699 – 1145 MHz` (`D=4`): LTE LB (B12/B20/B28/B5/B8), 868 / 915 MHz ISM, 1090 MHz ADS-B
  - `1290 – 2290 MHz` (`D=2`): 23 cm, L-Band, GPS L1 1575.42 MHz, LTE MB (B3/B2/B1/B66), S-Band
- **Sample rates (0 drops / 0 overflows):**
  - `0.24`, `0.48`, `0.96`, `1.92`, `3.84`, **`7.68 MSps`** (`CS16`, up to `30.72 MB/s` over USB 2.0 HS)
  - **`10.24 MSps`** & **`12.288 MSps`** (`CS8` packed over USB, `6.6 MHz` `-3 dB` / `10 MHz` usable BW)
  - `15.36 MSps` (experimental ADC overclock)
- **ADC / Front-end:** True unpadded 16-bit output from RXFE decimation of the `61.44 MHz` quadrature ΣΔ ADC (`~10.5 ENOB` wideband, `~12.5–13.5 ENOB` narrowband), hardware analog BBF (`0.2 – 20 MHz`), MIPI RFFE gain staging (`LNA / VGA / TIA`).

### Transmitter (TX — Half-Duplex Arbitrary Continuous I/Q)
- **Sample rates (lossless via `SoapySDR::writeStream()`, `CS16` & `CF32`):**
  - **`1.92 MSps`** (`7.68 MB/s`), **`3.84 MSps`** (`15.36 MB/s`), **`7.68 MSps`** (`30.72 MB/s`)
- **RF signal quality (measured over-the-air on B210 & RTL-SDR):**
  - CW SNR **`+62 – 64.6 dB`**, LO suppression **`-38 .. -40 dBc`**, IRR **`46 – 47.5 dB`**, Two-Tone IMD3 **`-41.5 dBc`**
  - WBFM `1 kHz` (`±75 kHz` dev @ `1.92 MSps`): **`61.6 – 63.8 dB` audio SINAD**, `0` glitches, `0.000%` dropouts (both raw `framed=false` and `"BQI1"` `framed=true` including arbitrary short packets via DWC3 `TRB_CTRL_CSP`)
- **TX frequency coverage & front-end notes:**
  - **`700 – 980 MHz`** (`div=12`): native LB diplexer sweet spot (868 / 915 MHz ISM, full linear output)
  - **`605 – 700 MHz`** (`div=12`): PLL locked, `~15 dB` front-end filter roll-off
  - **`430 – 595 MHz`** (`div=16`): PLL locked, `~30 – 60 dB` attenuated by the BG95-M3 external LB duplexer (no dedicated 450 MHz PA path on this hardware variant)
  - **`1150 – 1970 MHz`** (`div=6`): PLL locked (native MB PA path `1710 – 1980 MHz`)
  - Open-loop 19.2 MHz XO offset is `~+16.4 ppm` (`~+14.3 kHz` @ `867 MHz`)
- **TX gain staging & hardware safety:**
  - Boots **strictly TX OFF** (`SDR105 0x8A00=0`, `IOTFE 0x00=0`, `QM52042 0x00=0`)
  - **`0 – 40 dB` (Mode A):** External PAs **OFF** (SDR105 driver + passive bypass only — ideal for bench/lab testing)
  - **`41 – 60 dB` (Mode B):** Enables the linear continuous-duty LTE PA (`IOTFE`, up to ~`+20..+23 dBm` nominal). The 2G/GSM PA (`QM52042`, +33 dBm burst-only) is **never** enabled.
  - **Fail-safe TX underrun auto-mute watchdog:** If the host stops sending samples (e.g., `Ctrl-C`, `kill -9`, or crash without `deactivateStream()`), the DSP automatically tears down PA, TX PLL, and RF gate after **`200 ms`** (`1.5 s` startup grace) so no stray LO carrier stays on air.

---

## Architecture

```text
Host (GQRX / SDR++ / GNU Radio / FutureSDR / Python)
  └── SoapySDR plugin: libbg95UsbSdrSupport.so ("driver=bg95usb")
        └── USB 2.0 HS (VID 0x2C7C, PID 0x0795, EP0 vendor + Bulk IN 0x81 / OUT 0x01)
              └── Cortex-A7 (`a7/bg95-a7`, apps.mbn @ 0x81300000)
                    ├── Embassy async runtime + Synopsys DWC3 dual circular TRB rings
                    │     (16x4 KiB Bulk IN, 8x4 KiB Bulk OUT with TRB_CTRL_CSP)
                    ├── GLINK-RPM PMIC RF/USB rail bring-up + Line-1 EDL recovery cookie
                    └── Shared SMEM IPC (`SdrSmemCtrl`, 64 KiB `IQRN` RX ring, 64 KiB `TXRN` TX ring)
                          └── Hexagon QDSP6v67 (`dsp/bg95-dsp`, qdsp6sw.mbn @ 0x80000000)
                                ├── RX: SDR105 -> MANTICORE ΣΔ ADC -> RXFE NB0/BRDG -> IQRN
                                └── TX: TXRN -> MSS_SHARED_MEM TX_BRDG -> TXC_A0 -> TXR_A0 -> DACC -> SDR105 -> IOTFE
```

### Repository Layout

| Path | Description |
|---|---|
| `a7/bg95-a7/` | Cortex-A7 `no_std` Rust Embassy USB 2.0 HS SDR firmware (`apps.mbn`) + open-source bare-metal QPIC SPI-NAND EDL flasher (`--features flasher`) |
| `dsp/bg95-dsp/` | Hexagon QDSP6v67 `no_std` Rust RX/TX DSP & RF silicon engine (`qdsp6sw.mbn`) |
| `crates/bg95-embassy-usb/` | Synopsys DWC3 USB 2.0 HS circular TRB ring driver (`embassy-usb-driver`) |
| `crates/bg95-embassy-time/` | MDM9205 QTimer / ARM CNTP Embassy time driver |
| `hal/bg95-hal/` | Shared `BSDR` v1 USB protocol, SMEM IPC structs, UART/GIC/L2VIC/SDR105 HAL |
| `rf/` | `bg95-rf`: host-testable RXFE, TXLM, DACC, PMIC SPMI, SDR105 MIPI RFFE contracts |
| `pac/bg95-pac/` & `svd/` | Reverse-engineered CMSIS-SVDs and typed PAC (`a7`, `dsp`, `rpm` views) |
| `soapy_bg95_usb/` | C++17 SoapySDR plugin (`bg95usb`) + `bg95_edl_load` CLI + mock tests |
| `packaging/` | Offline ELF→MBN packer (`mkimage.py`), SHA-384 validator (`validate.py`), Arch Linux `PKGBUILD` |
| `tools/` | `bg95_safe_firehose.py` (self-contained open-source backup/flash/rollback), `bg95_extract_xbl_sec.py` (on-device `XBL_SEC` extractor), `bg95_rx_tx_regression.py` (dual-SDR RX/TX test), `bg95sdr_soak_and_rf_test.py` |
| `99-bg95sdr.rules` | Linux udev rules for `2c7c:0795` (BG95SDR) and `05c6:9008` (Qualcomm EDL) |
| `docs/`, `ARCHITECTURE.md`, `SDR_USB_PROTOCOL.md`, `FLASH_SAFETY.md` | Protocol specification, hardware maps, and flash safety invariants |

---

## Building from Source

### Prerequisites
- **Rust stable** with `armv7a-none-eabi` target + `arm-none-eabi-gcc` linker (for Cortex-A7 `apps.mbn`)
- **Rust nightly** with `rust-src` component + LLVM Hexagon toolchain (`clang` / `ld.lld`, for Hexagon `qdsp6sw.mbn`)
- **CMake**, C++17 compiler, **`SoapySDR`**, **`libusb-1.0`** (for the host plugin)
- **Python 3** (`pyusb`, `numpy`, `scipy` for flashing/testing tools)

### 1. Build Firmware (`apps.mbn` + `qdsp6sw.mbn` + Open-Source EDL Flasher)
```bash
./build.sh a7 && ./build.sh dsp && ./build.sh pack
# Outputs:
#   packaging/out/apps.mbn
#   packaging/out/qdsp6sw.mbn
#   packaging/out/bg95_flasher_raw.elf
```

### 2. Build & Install the SoapySDR Plugin
```bash
cmake -S soapy_bg95_usb -B soapy_bg95_usb/build -DCMAKE_BUILD_TYPE=Release
cmake --build soapy_bg95_usb/build -j"$(nproc)"

# Install plugin + udev rules (or build the Arch package under packaging/arch/)
sudo install -Dm755 soapy_bg95_usb/build/libbg95UsbSdrSupport.so \
  /usr/lib/SoapySDR/modules0.9/libbg95UsbSdrSupport.so
sudo install -Dm644 99-bg95sdr.rules /etc/udev/rules.d/99-bg95sdr.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### 3. Run Offline Host Tests (No Hardware Required)
```bash
cargo test -p bg95-embassy-usb -p bg95-hal -p bg95-rf
python3 soapy_bg95_usb/tests/test_soapy_bg95_usb.py
python3 tools/bg95_extract_xbl_sec.py --selftest
python3 tools/bg95_safe_firehose.py --selftest
```

---

## Flashing & Recovery (Read [`FLASH_SAFETY.md`](FLASH_SAFETY.md) First!)

> **100% self-contained — no external vendor Firehose binary needed:** No proprietary Qualcomm/Quectel binaries are distributed in this repository, and you do **not** need to source `prog_firehose_nand_mdm9x05.elf`. Plug in a stock BG95-M3 (`2c7c:0700`) and `bg95_safe_firehose.py` automatically extracts & SHA-384-verifies Qualcomm's mandatory `XBL_SEC` stage (`109,616 B`) from your own module's `sbl` partition over AT (~4 s), assembles our open-source `no_std` Rust QPIC SPI-NAND EDL flasher (`bg95-a7 --features flasher`), reboots into EDL via DIAG, and performs backup/flash/rollback with a **hard firmware-level 2-partition allowlist** (`apps` & `qdsp` only). *(Legacy Qualcomm Firehose remains supported via optional `--loader /path/to/prog_firehose_nand_mdm9x05.elf`.)*

1. **Always take a full 25-partition NAND backup first** (automatically extracts & caches `xbl_sec.bin` from your stock BG95-M3, enters EDL, and backs up all 64 MiB including `EFS`/IMEI/RF calibration and stock `apps`/`qdsp` in ~36 s):
   ```bash
   python3 tools/bg95_safe_firehose.py backup \
     --backup-dir ./nand_backup_my_bg95
   ```
   *(Keep `./nand_backup_my_bg95` — including `xbl_sec.bin` and `backup_sha256.json` — archived safely for unbrickable EDL recovery.)*

2. **Flash only `apps` and `qdsp`** (both the host tool **and** the bare-metal Rust flasher in silicon enforce the strict 2-partition allowlist — refusing to erase or write `sbl`, `mibib`, `tz`, `rpm`, `efs2*`, or any other partition — and read back SHA-256 after programming):
   ```bash
   python3 tools/bg95_safe_firehose.py flash \
     --backup-dir ./nand_backup_my_bg95 \
     --apps packaging/out/apps.mbn \
     --qdsp packaging/out/qdsp6sw.mbn \
     --reset
   ```
   `apps.mbn` sets the Qualcomm EDL reboot cookie as its very first instruction before initializing peripherals, and clears it only after USB enumeration succeeds — providing automatic EDL recovery if a boot ever faults.

3. **Return to EDL anytime while running BG95SDR** (`bg95_safe_firehose.py` also triggers this automatically):
   ```bash
   python3 -c 'import usb.core; d=usb.core.find(idVendor=0x2c7c,idProduct=0x0795); d.ctrl_transfer(0x40,0xFE,50,0,b"")'
   ```

4. **Instant rollback to 100% factory stock Quectel firmware** (~17 s using your backup's cached `xbl_sec.bin`):
   ```bash
   python3 tools/bg95_safe_firehose.py rollback \
     --backup-dir ./nand_backup_my_bg95 \
     --only apps qdsp \
     --reset
   ```

---

## Quick Start

```bash
# Probe device via SoapySDR
SoapySDRUtil --probe="driver=bg95usb"

# Run RX + TX dual-SDR regression suite (requires a second RTL-SDR receiver)
python3 tools/bg95_rx_tx_regression.py --cycles 2
```

Compatible with **GQRX**, **SDR++**, **GNU Radio (`gr-soapy`)**, **FutureSDR / `seify`** (`driver=soapy,soapy_driver=bg95usb`), and **Python `SoapySDR`**.

---

## Disclaimer & RF Compliance

This project is provided for **educational, research, and experimentation purposes only**. Transmitting RF energy is regulated by law worldwide: always use a dummy load, shielded RF environment, or an appropriately licensed / ISM frequency band with compliant power limits. You are solely responsible for hardware safety (including flashing NAND) and regulatory compliance.

## License

Released under the [MIT License](LICENSE).
