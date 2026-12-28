# Deployment — `apps` and `qdsp` on the BG95-M3

This file documents the **complete** path from a Rust ELF to a booting image,
and the exact procedure a future, explicitly authorised session would run.
Nothing in this directory performs a flash, and this bench must not.

```
┌──────────────────────────────────────────────────────────────────────────┐
│  BENCH BAN (AGENTS.md, "Flash and persistence") — READ BEFORE ANYTHING    │
│                                                                          │
│  No raw NAND/flash erase or program, no EDL/Firehose, no PMIC, no        │
│  boot-chain/partition writes, no reflashing. `AT+QCFGEXT="dump",1` is an │
│  EFS/NV write and is also out of scope.                                  │
│  The commands below are DOCUMENTATION of what an authorised owner would  │
│  run; running them here would overwrite the boot chain that keeps the    │
│  modem alive. If a task seems to need one: stop and ask.                 │
└──────────────────────────────────────────────────────────────────────────┘
```

## 1. Artifact flow

```
a7/bg95-a7  --cargo build-->  bg95-a7 (ELF32, .text @ 0x81300000)
                                      │
                                 mkimage.py --machine arm
                                      │  segments -> vendor MBN container
                                      ▼
                              out/apps.mbn  +  out/apps.manifest.json
                                      │
                                 validate.py  (structure, hashes, entry,
                                      │        overlap, partition size)
                                      ▼
                              QFIL / QFlash / firehose
                                      │  (Sahara + prog_firehose_nand_mdm9x05)
                                      ▼
                              NAND partition `apps` @ sector 19072

dsp/bg95-dsp --cargo +nightly build--> bg95-dsp (ELF32, .text @ 0x80000000)
                                      │
                                 mkimage.py --machine hexagon
                                      ▼
                          out/qdsp6sw.mbn + out/qdsp6sw.manifest.json
                                      │
                                 validate.py
                                      ▼
                              NAND partition `qdsp` @ sector 10112
```

The manifest records every PHDR, its file offset, VMA, SHA-384, the entry, the
flags, the partition limit and the output SHA-256. It is deterministic: same
ELF + same options = same bytes (checked by `--selftest`).

## 2. Partition / offset math

2 KiB sectors, 128 KiB MIBIB blocks. Source: `reports/01_partition_map.md`.

| partition | start sector | sectors | byte offset | byte end | size |
|---|---:|---:|---:|---:|---:|
| `qdsp_paging` | 6784 | 3328 | `0x00d40000` | `0x013c0000` | 6 815 744 |
| `qdsp` | 10112 | 5888 | `0x013c0000` | `0x01f40000` | 12 058 624 |
| `qdsp_tiny` | 16000 | 2048 | `0x01f40000` | `0x02340000` | 4 194 304 |
| `apps` | 19072 | 2240 | `0x02540000` | `0x029a0000` | 4 587 520 |
| `dam_app` | 29056 | 704 | `0x038c0000` | `0x03a20000` | 1 441 792 |

`sector = byte_offset / 2048`; the image must satisfy
`size <= partition size` (the validator enforces it). Stock sizes for scale:
`apps.mbn` 3 574 492 B (77.9 % of the partition), `qdsp6sw.mbn` 11 373 459 B
(94.3 %).

The two partitions are **not** adjacent to the boot-chain images: `sbl` (64),
`mibib` (896), `tz` (18048), `rpm` (18624), `multi_image` (22080) are far
away. A partial flash that only names `apps` and `qdsp` cannot touch them —
provided the XML is the only one sent and no `patch` step runs.

## 3. Secure boot — do not assume

* All 11 signed stock images carry the **SecTools test chain**, not a customer
  chain (`reports/05_boot_chain_secure_boot.md` §3.1). The stock package has
  only the non-secure firehose XMLs, i.e. it is built for the
  secure-boot-disabled flow.
* Secure boot is **disabled by default** and is enabled by blowing an eFuse;
  the state is per-module and **irreversible**.
* The eFuse state of *this* unit has **never been measured**. `AT+QSECBOOTSTAT?`
  → `+QSECBOOTSTAT: 0|1` is the first hardware step and is unmeasured here.
  **Do not assume 0.**
* If it returns `1`, an unsigned `apps.mbn`/`qdsp6sw.mbn` will not pass SBL1
  verification. The failure mode is a boot loop / brick until the stock,
  correctly signed images are restored — and the stock images are only
  test-signed, so a customer-provisioned module would need its own keys.
* `--sign stock-cert` only copies the stock cert blob; it does **not** create a
  valid signature for changed segments (we do not have the key). The validator
  reports `signature=invalid` in that case, by design.

## 4. The QFIL / Firehose procedure (documentation only)

### 4.1 Vendor flow (what QFlash does)

1. Power the module off.
2. Short **USB_BOOT** to **VDD_EXT** and power on; the PBL samples the strap
   and enumerates as the Qualcomm download device (`05c6:9008`). Release the
   strap after enumeration. (Quectel QFlash guide: "Short-circuit VDD_EXT and
   USB_BOOT to get Quectel Download Port".)
3. Start QFlash, select the Quectel Download Port, choose the firmware
   directory, press Start. The tool pushes the Sahara programmer
   `update/firehose/prog_firehose_nand_mdm9x05.elf`, then speaks Firehose.
4. Firehose sequence (same for QFIL "Flat Build"):
   - `configure` from `update/firehose/partition_nand.xml` (NAND, 2 KiB page,
     128 KiB block, the 25-partition table);
   - `program` for every entry in `rawprogram_nand_p2K_b128K.xml`
     (erase + write per partition);
   - `patch` from `patch_p2K_b128K.xml` (two MIBIB fields: `efs2apps` size and
     the MIBIB CRC). Only relevant when `mibib` itself is programmed;
   - `<power value="reset"/>`.
5. The module reboots into the new image set.

### 4.2 Minimal two-partition flow (for a future authorised session)

Generate the XML from the single source of truth:

```sh
python3 layout.py rawprogram --out out/rawprogram_apps_qdsp.xml \
    --image apps=apps.mbn --image qdsp=qdsp6sw.mbn
```

It contains exactly two `<program>` elements:

```xml
<program SECTOR_SIZE_IN_BYTES="2048" file_sector_offset="0"
         filename="apps.mbn" label="apps" num_partition_sectors="2240"
         physical_partition_number="0" start_sector="19072"/>
<program SECTOR_SIZE_IN_BYTES="2048" file_sector_offset="0"
         filename="qdsp6sw.mbn" label="qdsp" num_partition_sectors="5888"
         physical_partition_number="0" start_sector="10112"/>
```

Then, in an authorised session:

1. Enter EDL as in §4.1 step 2 (hardware strap; there is **no** AT/DIAG
   command that enters EDL — `reports/exploit/path_E_boot_edl.md`).
2. Send `configure` with `partition_nand.xml` (unchanged).
3. Send `program` from `out/rawprogram_apps_qdsp.xml`, with `apps.mbn` and
   `qdsp6sw.mbn` in the tool's search directory.
4. **Do not** send `patch_p2K_b128K.xml`: it patches the MIBIB image, which is
   not being programmed.
5. `<power value="reset"/>`, then verify the modem enumerates and `AT` answers.

Caveats, stated plainly:

* QFIL/QFlash normally program the **whole** set. A partial rawprogram is
  accepted by Firehose (the command set is per-file; see
  `reports/exploit/path_E_boot_edl.md` F1), but it has **not** been exercised
  on this module. Treat it as unverified.
* `program` does not necessarily erase first on NAND. Either add `<erase>`
  entries for the two partitions (`layout.py rawprogram --erase`) or accept
  that stale bytes past the new image remain. A shorter image with stale tail
  data is harmless for `apps` only if SBL1 obeys `p_filesz`; that is the
  expected behaviour but unverified.
* Erasing `qdsp` removes the stock DSP image. Erasing `apps` removes the stock
  modem. Both are recoverable only by reflashing the stock files.
* The `qdsp_paging` and `qdsp_tiny` images are **not** touched. Our DSP image
  is a single flat image; it does not use the Clade/`0xD4` windows, so the
  stock page pool is simply unused by us. Leaving it in place is deliberate:
  it is one less thing to restore.

## 5. Open risk: the `multi_image` MULT manifest

`multi_image.mbn` (partition `multi_image`, sector 22080) contains a `MULT`
block with **7 SHA-384 entries** (`reports/02_image_formats.md` §3,
`reports/reimpl/02_boot_images.md` §3.7). The SBL1 multi-image loader is meant
to validate the image set against them. The mapping hash → partition is
**unknown**, and the stock hashes match no whole file or simple slice.

Consequence: if that check is compiled in and enforced with secure boot off, a
reflashed `apps`/`qdsp` may fail it, and we cannot regenerate the block yet.
This is not a packaging defect — it is an open reverse-engineering item and a
hard prerequisite for a guaranteed boot. Resolve it (or prove the check is
inert with the fuse clear) before any flash.

## 6. RAM-only development paths (no NAND write)

These are the tested ways to run code **without** touching the flash. They
destroy the running firmware session and are terminated by a reset, so they are
for bring-up, not deployment.

1. **A7 code execution — ACE stub** (`a7-code-exec` skill).
   `+QGPSCFG="dss_conf"` overflows a fixed buffer, installs a 1 MB executable
   section alias of the DIAG page and jumps to shellcode carried in the same
   DIAG packet. That is arbitrary A7 code, RAM only, with the stock firmware
   still running.
   **Limit, stated plainly:** `apps` is linked at `0x81300000`, which is the
   stock `apps` image's own load address. Copying our image there overwrites
   the code that is executing, so the ACE stub cannot run the full image
   as-is. Use it to run **stubs and drivers linked at a free address** (MMIO
   smoke tests, UART, GIC, SMEM), or to stage a small loader.
2. **DSP PC control — MQTT config overflow** (`dsp-stack-overflow` skill).
   A 0x150-byte `/ufs/mqtt_auto_reg_en` overflows the MQTT config loader and
   gives a DSP call primitive (with the per-boot stack guard read via
   `AT+QNWCFG="acqdb"`, `dsp-guard` skill). Same address argument: the stock
   DSP occupies `0x80000000`, so this tests **DSP stubs**, not a replacement
   image. It is a call primitive, not an image loader.
3. **Data transport** — the SMEM window/ring (`smem-iq-ring` skill) is the
   only memory both cores see; `dsp-efs-exfil` gives a DSP→EFS byte channel if
   a stub's output must be moved without USB.
4. **Staging files** — `at-efs-nv` (`+QFOPEN/+QFWRITE/+QFREAD`) writes to
   `/ufs`, which is an EFS write (allowed as a stock command, but still a flash
   write: it is not "RAM-only"). Do not stage a boot image this way unless the
   owner has authorised flash writes.
5. **EDL/Sahara (out of scope here)** — a host-pushed Sahara programmer runs
   unauthenticated in DDR when secure boot is off
   (`reports/exploit/path_E_boot_edl.md`). It is the only RAM path that can
   place a full image with the stock firmware *not* running, but it is EDL,
   therefore forbidden on this bench and not implemented in this directory.

No RAM-only path produces a *persistent* image: a reset returns the stock
firmware. That is the point.

## 7. Checklist before any real flash

Every item must be true; if one is unknown, stop.

- [ ] **Owner authorisation** in writing for *this* module, with the exact
      partitions and image hashes named. The bench AGENTS.md ban is lifted only
      by that authorisation.
- [ ] `AT+QCFGEXT="dump"` returns `"dump",0` (an armed dump turns the next
      reset into the RAM-dump target).
- [ ] `AT+QSECBOOTSTAT?` measured. If `1`: unsigned images are out; stop.
- [ ] Full backup of at least `sbl`, `mibib`, `tz`, `rpm`, `multi_image`,
      `apps`, `qdsp`, `qdsp_paging`, `qdsp_tiny` (ideally all 25), stored
      off-device with SHA-256, and the restore procedure tested in principle.
- [ ] The MULT-manifest question (§5) resolved or explicitly accepted as a
      risk by the owner.
- [ ] `validate.py out/apps.mbn out/qdsp6sw.mbn` → PASS, and the SHA-256 in
      each manifest matches the files actually handed to the tool.
- [ ] Image sizes fit: `apps` ≤ 4 587 520 B, `qdsp` ≤ 12 058 624 B.
- [ ] A `devlock` lease is held for the whole session; no other agent on the
      USB ports; ports mapped by interface (never hard-coded `/dev/ttyUSBn`).
- [ ] EDL entry (USB_BOOT↔VDD_EXT strap) and the host tool are known to work
      **before** erasing anything; the stock package is on the host.
- [ ] Stable power; the hub is not going to re-enumerate or power-cycle
      mid-write.
- [ ] The rawprogram names only `apps` and `qdsp`; no `patch` step; `mibib`,
      `sbl`, `tz`, `rpm` are absent from the XML.
- [ ] Recovery decision: if the module does not boot, reflash the stock
      `apps.mbn` + `qdsp6sw.mbn` (same two partitions) and verify `AT`.

## 8. What is deliberately not here

* No EDL/Sahara entry script, no firehose client invocation, no `devlock`
  wrapper: those are device operations and this workstream owns only offline
  artifacts.
* No MIBIB rewrite, no `multi_image` regeneration, no partition resize.
* No attempt to re-sign: the SecTools private key is not in the package.
