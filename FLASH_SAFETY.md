# BG95-M3 OpenSDR — Safe Reversible Flashing & Instant Rollback Runbook

> **SAFETY CONTRACT**: Never execute EDL, Firehose, or raw NAND writes automatically or without explicit operator authorization and a verified full NAND backup. All scripts in `bg95-sdr-fw/packaging/` are **strictly offline** and never touch `/dev/ttyUSB*`.

---

## 1. Golden Rules (Zero-Brick Invariants)

1. **Mandatory Full NAND Backup First**: Before ever writing a single sector to real NAND, dump all 25 MIBIB partitions via `dump_flash.py` (EDL read-only Firehose) and lock down their SHA-256 hashes with `packaging/verify_backup_and_rollback.py --create-manifest <backup_dir>`.
2. **Never Touch Protected Boot / NV Partitions**:
   - **FORBIDDEN** (must NEVER be erased or programmed): `reserved`, `sbl` (`sbl1.mbn`), `mibib`, `efs2_factory`, `efs2apps_factory`, `efs2` (IMEI / RF cal / NV), `efs2apps`, `tz`, `rpm`, `tz_devcfg`, `multi_image`, `multi_image_qti`, `secdata`.
   - **ALLOWLISTED ONLY**: `apps` (start sector `19072`, 2240 sectors = 4.375 MiB) and/or `qdsp` (start sector `10112`, 5888 sectors = 11.5 MiB).
   - `packaging/verify_backup_and_rollback.py` enforces `FLASH_ALLOWLIST = {"apps", "qdsp"}` in code and refuses to emit XML touching any other partition.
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

## 3. Mandatory Full NAND Backup & Hash Verification (Authorized Operator Only)

Before any flash attempt on physical hardware:

1. Enter EDL mode (`05c6:9008`) by briefly strapping `USB_BOOT` to `VDD_EXT` during power-on, then release.
2. Dump all 25 MIBIB partitions using the read-only EDL dumper (`dump_flash.py`) into a timestamped backup directory (e.g. `~/bg95_backups/unit01_stock/`).
3. Compute and verify the SHA-256 manifest of all 12 critical partitions (`sbl`, `mibib`, `efs2_factory`, `efs2apps_factory`, `efs2`, `qdsp_paging`, `qdsp`, `qdsp_tiny`, `tz`, `rpm`, `apps`, `efs2apps`):
   ```sh
   python3 packaging/verify_backup_and_rollback.py \
       --create-manifest ~/bg95_backups/unit01_stock/
   python3 packaging/verify_backup_and_rollback.py \
       --verify-manifest ~/bg95_backups/unit01_stock/
   ```
4. Copy the backup directory + `backup_sha256.json` to read-only archival storage before proceeding.

---

## 4. Safe Two-Partition Flash & Instant 1-Command Rollback (Authorized Operator Only)

Generate the allowlisted custom SDR and instant rollback Firehose XMLs offline:

```sh
python3 packaging/verify_backup_and_rollback.py \
    --emit-sdr-xml packaging/out/rawprogram_sdr_apps_qdsp.xml
python3 packaging/verify_backup_and_rollback.py \
    --emit-rollback-xml packaging/out/rawprogram_rollback_stock.xml
```

Both XMLs touch **ONLY**:
- `apps` (`start_sector="19072"`, `num_partition_sectors="2240"`, `SECTOR_SIZE_IN_BYTES="2048"`)
- `qdsp` (`start_sector="10112"`, `num_partition_sectors="5888"`, `SECTOR_SIZE_IN_BYTES="2048"`)

**Do NOT pass `patch_p2K_b128K.xml`** (MIBIB is untouched).

### Flash OpenSDR Firmware
With the device in EDL (`05c6:9008`), run Firehose with `prog_firehose_nand_mdm9x05.elf`, `partition_nand.xml`, and `packaging/out/rawprogram_sdr_apps_qdsp.xml` (using `packaging/out/apps.mbn` + `packaging/out/qdsp6sw.mbn`), then reset. On boot, the module enumerates as **`2C7C:0795` (`BG95-M3 OpenSDR`)** instead of stock `2C7C:0700`.

### Instant 1-Command Stock Rollback
Because `sbl`, `mibib`, `tz`, `rpm`, and `efs2*` are never modified, EDL (`USB_BOOT` -> `VDD_EXT`) is ALWAYS reachable in PBL ROM regardless of what is in `apps` or `qdsp`. To restore 100% stock Quectel BG95-M3 behavior:
1. Verify backup integrity:
   ```sh
   python3 packaging/verify_backup_and_rollback.py --verify-manifest ~/bg95_backups/unit01_stock/
   ```
2. Enter EDL (`05c6:9008`) and run Firehose with `packaging/out/rawprogram_rollback_stock.xml` pointing to the verified stock `apps.bin` and `qdsp.bin` backups, then `<power value="reset"/>`.
3. Confirm the module re-enumerates as stock `2C7C:0700` and answers `AT` / `ATI` / `AT+GSN` (IMEI intact).
