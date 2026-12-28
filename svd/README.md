# svd/ — machine-readable register maps for the BG95-M3 (MDM9205)

Three CMSIS-SVD files, one per address space, generated from human-auditable YAML
fragments. Nothing here was taken from a datasheet that does not exist publicly:
the block maps come from tables the shipping firmware itself carries, and every
register carries an explicit confidence + evidence string.

This tree is the source of truth for the whole `custom_firmware/` build. It was
moved from the repository root on 2026-11-30; the root `./svd` path is a
compatibility symlink to `custom_firmware/svd`. There is exactly **one** PAC
crate built from it: `custom_firmware/pac/bg95-pac` (see `pac/README.md`).

| file | core | peripherals | registers | fields | interrupts |
|---|---|---|---|---|---|
| `apss_a7.svd` | Cortex-A7 (MP/apps) | 109 | 1271 | 727 | 107 |
| `mss_hexagon.svd` | Hexagon QDSP6v67 (modem PD) | 57 | 233 | 79 | 37 |
| `rpm.svd` | Cortex-M3 (RPM) | 12 | 61 | 71 | 17 |

The counts are the emitted SVD contents (one register entry per instance, so a
4-instance block counts four times). The A7 grew from the first-rung 27/112/73
as the per-peripheral fan-out landed (reports/17 §11); the MSS view grew on
2026-11-30 when the UART_DM and QTimer register sets were completed (§ "Coverage
changes" below).

Companion data:

| file | what |
|---|---|
| `maps.json` | the four raw block tables extracted from the images (A7 DAL BaseMap, QuRT DAL BaseMap, MSS HWIO table, APSS-view HWIO table) with their table addresses |
| `interrupts.csv` | 153-entry interrupt name→number table from `qdsp6sw_2.elf@0x801810A0` |
| `interrupts_over_255.csv` | A7 GIC ids > 255, kept out of the SVD because svd2rust encodes interrupt numbers as `u8` |
| `specs/{a7,mss,rpm}/*.yaml` | **the source of truth**, one file per block |
| `SPEC_SCHEMA.md` | the YAML schema and the rules |
| `build_svd.py` | YAML → SVD (validating) |
| `validate.py` | independent structural re-check of the emitted XML |
| `tools/` | extraction/discovery scripts (read-only w.r.t. the images) |

## Where the addresses come from

Not from guesswork, and not from the msm8909 reference tree (that tree is only
used for *IP-family register layouts*, and every such use is labelled):

1. **A7 DAL BaseMap** — `work/extract/apps.elf` vaddr `0x8164758C`, 47 entries
   `{name, phys, size, fixed_va, subregions}`. Consumed at runtime by
   `DalHWIO_map_region()` (`DalHWIO.c`). All 47 have `fixed_va == phys`, i.e. the
   A7 MMIO map is identity — so SVD `baseAddress` values are directly usable.
2. **QuRT DAL BaseMap** — `qdsp6sw_2.elf@0x80184798`, 30 entries; supplies the
   Hexagon fixed virtual addresses (`MSS_TOP 0x04000000 → 0xEC000000`).
3. **MSS HWIO block table** — `qdsp6sw.elf@0x803383E8`, 77 entries
   `{name, offset, size}`, offsets relative to `MSS_TOP`; absolute VA =
   `0xEC000000 + offset`. Cross-verified against code (`0xEC3700B4` in
   `rflm_rf_request.c`, `0xEC120000`/`0xEC100000` in `globals.c`).
4. **APSS-view HWIO table** — `qdsp6sw.elf@0x80338790` (56 entries) and the BIMC
   sub-block table at `0x803380B8` (22 entries); used as a consistency check
   against (1). The msm8909 `hwio.cmm` address list is the *IP-family* reference
   for register offsets (same block, same absolute address where the SoC reuses
   the layout); each such register says so in its evidence string.
5. **Interrupt numbers** — `qdsp6sw_2.elf@0x801810A0`, 153 × 16-byte entries
   `{number, attr, 0x800, name}`.

## Confidence model

* `high` — the address/offset is stated by a table or an access in the shipped
  images, or is architectural for the IP (GIC-400).
* `medium` — IP-family register layout carried over (DWC3 databook, UART_DM,
  QTimer, TLMM, GCC), the *block* exists here but the register has not been
  observed in this firmware. Or: an interrupt number is in the firmware table
  but the firmware never says it is the GIC SPI id.
* `low` — inferred by IP convention only, or a field whose semantic was guessed
  from a read-modify-write mask.

Current register-instance split:

| view | high | medium | low |
|---|---|---|---|
| `apss_a7.svd` | 417 | 785 | 69 |
| `mss_hexagon.svd` | 100 | 133 | 0 |
| `rpm.svd` | 59 | 2 | 0 |

The A7's `high` count is dominated by the architectural GIC-400 page and the
image-backed TLMM/USB-PHY/QFPROM/SPMI/GCC registers. The MSS view is `high` for
the registers actually addressed by `rflm_rf_request.c`/`rflm_ccs_msg.c` and
`medium` for the UART_DM/QTimer register sets carried over from the same IP.

## What is deliberately absent

* Any register that would have had to be invented. Blocks without a proven
  register layout still appear with base+size and **no fields**: the QDSP6SS
  CSR page (only the one offset the DSP image addresses), the L2VIC (only the
  four offsets QuRT touches), NAV, DEMBACK, TDEC, MTC windows, the NOC/wrapper
  leaves, PKA, and the BIMC leaves. Their extents are in `maps.json`.
* Register names that would imply knowledge we do not have: offsets read out of
  code are named `CH_CFG_014`, `WB_CFG_018`, `PHY_REG_074` — address-derived, not
  plausible-looking.
* The per-instance GCC `BLSP1_UARTn_APPS_CBCR`/`BLSP1_UARTn_BCR` registers from
  msm8909. No held image touches them and MDM9205 has four BLSP1 UARTs where
  msm8909 has two; the only proven BLSP1 branch is `GCC_BLSP1_AHB_CBCR`. The
  absence is stated in `specs/a7/gcc.yaml` next to that register.
* The BIMC_MPU/MPU1132 descriptor internals. The region array (32 × 0x80) is
  modelled because the arithmetic from the block size forces it; the header and
  the words inside a descriptor are TZ-owned and not recovered, so no fields.
* The SPMI arbiter channel *assignment* table (which slave/register is bound to
  which channel): it is programmed by SBL1 and only the resulting NVDE config
  survives in the app. The page arithmetic is documented as a comment
  (`base + owner<<12 + channel<<15`), not as fake registers.

## Regenerating

```bash
cd custom_firmware
python3 svd/tools/extract_maps.py     # images -> maps.json (offline, not needed day-to-day)
python3 svd/tools/extract_irqs.py     # images -> interrupts.csv
python3 svd/build_svd.py              # specs/ -> *.svd (validates + refuses bad input)
python3 svd/compose_blocks.py         # -> blocks/<core>/*.svd (one piece per peripheral)
python3 svd/validate.py               # re-reads the XML, independent checks
for f in svd/*.svd; do xmllint --noout "$f"; done
./pac/build.sh --check                # svd2rust 0.37.1 -> pac/bg95-pac + cargo check
```

`build_svd.py` fails the build if: a register has no `confidence`/`evidence`, an
offset+size leaves its block, an offset is misaligned, two peripherals overlap, a
register array lacks `dimIncrement`/`%s`, or a description is missing.
`validate.py` repeats the structural checks against the XML without reusing the
generator's model (it also prints the coverage table).

## Adding a block

1. Create `specs/<core>/<block>.yaml` following `SPEC_SCHEMA.md`.
2. Only add registers you can point at: an absolute address seen in a disassembly,
   a decompiled access (`file.c:line`), a DAL sub-region, or "IP-family layout,
   unverified" (then `confidence: medium` at most).
3. Run `python3 build_svd.py && python3 validate.py`, then `./pac/build.sh --check`.

## Known modelling notes

* Blocks that the firmware describes as *containers* (`MSS_PERPH`, `MTC_TOP`,
  `RXFE`, `DEMBACK_TOP`, `TDEC_TOP`, `TX_TOP`, `MSS_CRYPTO_TOP`) are **not**
  emitted as peripherals; only their leaves are, so the non-overlap invariant
  holds. Their extents are in `maps.json` and in `reports/17` §3.
* Parameterised blocks are emitted as one peripheral per instance (SVD has no
  peripheral-array-with-different-bases form): `UART0..3_DM`, `MSS_UART0/1_DM`,
  `QTMR_F0..F7`, `MSS_QTMR_F0..F2`, `TX*`, ... Interrupts are attached to
  exactly one instance per family (`interrupts_on:` in the YAML) to avoid
  implying that e.g. every QTimer frame owns the same three IRQs.
* `QDSP6V67SS_PRIVATE` (2 MB L2 memory, the DSP heap at `0xEC100000`) and
  `QDSP6V67SS_CSR` (the QDSP6 control/status registers, first 0xD000 of the same
  base address) cannot both be modelled — SVD forbids overlapping peripherals.
  Only `QDSP6V67SS_CSR` is emitted (0xEC100000, size 0xD000, with the single
  offset `0xC008` the image addresses); the 2 MB L2/private window behind it is
  listed in `maps.json` and in `reports/17` §3.3, not emitted.
* `svd2rust` does not emit a PAC type for a peripheral with zero registers.
 41 of the 109 A7 entries are block-only; use the SVD/maps base for those.

## Per-peripheral pieces and the PAC

`compose_blocks.py` emits **one SVD per peripheral** (the per-agent "piece") under
`svd/blocks/<core>/<PERIPH>.svd`, with an index in `svd/blocks/<core>/README.md`.
The per-core SVDs remain the validated union. `pac/build.sh` runs both builders and
then `svd2rust` 0.37.1 three times, installing the generated crate roots as the
module files of the single crate `pac/bg95-pac` (`src/a7.rs`, `src/dsp.rs`,
`src/rpm.rs`). The old sibling crates `pac/apss_a7`, `pac/mss_hexagon` and
`pac/rpm` were removed after that crate passed `cargo check`; their contents are
unchanged, only the crate boundary moved.

## Coverage changes — 2026-11-30

* **MSS UART_DM** (`specs/mss/serial.yaml`): 6 registers → the full 45-register
  UART_DM map, offset-for-offset identical to `specs/a7/uart_dm.yaml`
  (MR1/MR2/IPR/TFWR/RFWR/HCR/DMRX/DMEN/TF/RF/current SR/CR/IMR/ISR/…). Both
  instances get it: UIM0 `0xEC190000` (size 0x1C0) and CXM `0xEC1A0000`
  (size 0x200). Offsets are the msm8909 `hwio.cmm`
  `HWIO_MSS_UIM0_UART_DM_*` list (A:0x4190000..0x41901a0), which is the same
  block at the same address; the CXM copy is medium (same IP, no `0xEC1A`
  access in the held images).
* **MSS QTimer** (`specs/mss/qtmr.yaml`): 2 registers → the full 17-register
  v1 generic-timer frame (CNTPCT/CNTVCT, CNTP/CNTV CVAL/TVAL/CTL, CNTFRQ,
  CNTVOFF, CNTPL0ACR, VERSION). `0x000/0x004` stay high confidence (direct
  seqlock read in `rflm_ccs_rf_seq.c`); the rest is the same QTimer v1 IP as
  the A7 frame, medium. This also resolves the old "A7 says CNT 0x0/CMP 0x4"
  flag: both views have CNTPCT_LO/HI at 0x0/0x4, so they agree.
* **SPMI** (`specs/a7/spmi.yaml`): the description now states the channel-page
  arithmetic `base + owner<<12 + channel<<15` explicitly (a comment, not a
  register); the observed access evidence was renamed to match
  (owner/channel instead of the code's `ch`/`port`).
* **GCC** (`specs/a7/gcc.yaml`): a note next to `GCC_BLSP1_AHB_CBCR` records
  that the per-UART BLSP1 branch/BCR registers are deliberately absent (see
  "What is deliberately absent").
* No A7 register was added: the GIC-400, UART_DM and QTimer sets requested for
  bring-up were already complete in the per-peripheral specs (QGIC2 45
  registers incl. `GICC_IAR`/`EOIR`/`HPPIR`; UART_DM 45 incl. TF/RF/DMEN;
  QTimer 17). The TLMM global/fast-GPIO blocks were already present with the
  `hwio.cmm` evidence cited.
* Refused: any QDSP6SS CSR/L2VIC register beyond the offsets the DSP image
  actually addresses; any BIMC descriptor field; any GCC per-UART branch
  register. Reasons are in "What is deliberately absent" and in the spec
  descriptions.
