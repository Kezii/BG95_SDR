# BG95-M3 OpenSDR — Safe Reversible Flashing & Instant Rollback Runbook

> **SAFETY CONTRACT**: Never execute EDL, Firehose, or raw NAND writes automatically or without explicit operator authorization and a verified full NAND backup. All scripts in `bg95-sdr-fw/packaging/` are **strictly offline** and never touch `/dev/ttyUSB*`.

---

## 1. Golden Rules (Zero-Brick Invariants)

1. **Mandatory Full NAND Backup First**: Before ever writing a single sector to real NAND, dump all 25 MIBIB partitions via `tools/bg95_safe_firehose.py backup --backup-dir <backup_dir>` (which automatically extracts & SHA-384-verifies your device's `xbl_sec.bin`, boots the open-source bare-metal Rust EDL flasher, dumps all 64 MiB, and writes `backup_sha256.json`).
2. **Never Touch Protected Boot / NV Partitions (Enforced in Host *and* Silicon)**:
   - **FORBIDDEN** (must NEVER be erased or programmed): `reserved`, `sbl` (`sbl1.mbn`), `mibib`, `efs2_factory`, `efs2apps_factory`, `efs2` (IMEI / RF cal / NV), `efs2apps`, `tz`, `rpm`, `tz_devcfg`, `multi_image`, `multi_image_qti`, `secdata`.
   - **ALLOWLISTED ONLY**: `apps` (blocks `298..333`, start sector `19072`, 2240 sectors = 4.375 MiB) and/or `qdsp` (blocks `158..250`, start sector `10112`, 5888 sectors = 11.5 MiB).
   - Both the host tool (`tools/bg95_safe_firehose.py`) and the bare-metal Rust EDL flasher firmware (`a7/bg95-a7/src/qpic_nand.rs`) independently enforce this exact 2-partition allowlist; any erase/program command outside `apps` or `qdsp` is rejected on-device with `0xE003 FORBIDDEN`.
3. **Check Secure Boot eFuse Before Flashing**:
   - Run `AT+QSECBOOTSTAT?` on the target unit.
   - Only proceed with unsigned (`--sign none`) MBN images if the module returns `+QSECBOOTSTAT: 0`. If `1`, unsigned images will be rejected by SBL1 and must NOT be flashed (recover via EDL stock rollback if ever attempted).
4. **RAM-Only / QEMU Dry-Run First**:
   - Always verify `bg95-a7` and `bg95-dsp` in QEMU (`mdm9205-a7` + `mdm9205`) and validate the packaged MBNs offline (`packaging/validate.py` + `packaging/mkimage.py --selftest`) before touching hardware.

---

## 2. Step-by-Step Offline Build, Package & Validation

All commands below are **100% offline** (zero device access):

```sh
# 1. Verify workspace & RF unit tests
cd bg95-sdr-fw
cargo test --offline
(cd rf && cargo test --offline)

# 2. Build bare-metal ELFs (A7 + DSP)
cargo build -p bg95-a7 --target armv7a-none-eabi --release --offline
# (DSP requires nightly hexagon target with -Z build-std=core)

# 3. Package ELFs into SBL1-compliant vendor MBN containers
cd packaging
python3 mkimage.py --elf ../target/armv7a-none-eabi/release/bg95-a7 \
    --out out/apps.mbn --machine arm --image-base 0x81300000 --entry auto --sign none

# 4. Validate structural integrity, SHA-384 segment hashes, entry, & partition limits
python3 validate.py out/apps.mbn
python3 validate.py out/qdsp6sw.mbn

# 5. Run offline selftests (round-trip + negative tamper checks + allowlist checks)
python3 mkimage.py --selftest
python3 verify_backup_and_rollback.py --selftest
```

---

## 3. Mandatory Full NAND Backup & Hash Verification (Self-Contained, Zero External Vendor Binaries)

Before any flash attempt on physical hardware (with a stock Quectel BG95-M3 `2c7c:0700` connected):

```sh
python3 tools/bg95_safe_firehose.py backup --backup-dir ~/bg95_backups/unit01_stock/
```

This single command:
1. Extracts & SHA-384-verifies Qualcomm's mandatory `XBL_SEC` (`109,616 B`) directly from your module's stock `sbl` partition over AT (`AT+QCFGEXT="nandtest",0,sbl,...`) and caches it at `~/bg95_backups/unit01_stock/xbl_sec.bin`.
2. Splices `xbl_sec.bin` onto our open-source bare-metal Rust QPIC SPI-NAND flasher (`packaging/out/bg95_flasher_raw.elf`), triggers software EDL via DIAG, and uploads it via Sahara v2.
3. Reads all 25 MIBIB partitions (64 MiB) with 4-bit BCH ECC + USB CRC-32 and writes `backup_sha256.json`.
4. Copy `~/bg95_backups/unit01_stock/` (including `xbl_sec.bin` and `backup_sha256.json`) to read-only archival storage before proceeding.

---

## 4. Safe Two-Partition Flash & Instant 1-Command Rollback

Both `flash` and `rollback` touch **ONLY**:
- `apps` (blocks `298..333`, `start_sector=19072`, `num_sectors=2240`)
- `qdsp` (blocks `158..250`, `start_sector=10112`, `num_sectors=5888`)

Every flash and rollback reads back the programmed sectors and verifies an exact SHA-256 match before rebooting. *(Pass `--loader /path/to/prog_firehose_nand_mdm9x05.elf` only if you explicitly wish to use legacy Qualcomm Firehose instead of the default open-source flasher.)*

### Flash OpenSDR Firmware
```sh
python3 tools/bg95_safe_firehose.py flash \
    --backup-dir ~/bg95_backups/unit01_stock/ \
    --apps packaging/out/apps.mbn \
    --qdsp packaging/out/qdsp6sw.mbn \
    --reset
```
On boot, the module enumerates as **`2C7C:0795` (`BG95SDR MDM9205 SDR105`)** instead of stock `2C7C:0700`.

### Instant 1-Command Stock Rollback
Because `sbl`, `mibib`, `tz`, `rpm`, and `efs2*` are never modified, EDL (`USB_BOOT` -> `VDD_EXT`, or software EDL trigger `0xFE` from `2c7c:0795`) is ALWAYS reachable in PBL ROM regardless of what is in `apps` or `qdsp`. To restore 100% stock Quectel BG95-M3 behavior:
```sh
python3 tools/bg95_safe_firehose.py rollback \
    --backup-dir ~/bg95_backups/unit01_stock/ \
    --only apps qdsp \
    --reset
```
Confirm the module re-enumerates as stock `2C7C:0700` and answers `AT` / `ATI` / `AT+GSN` (IMEI intact).
