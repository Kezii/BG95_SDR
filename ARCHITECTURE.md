# custom_firmware — architecture and decisions

Status: **design + scaffold** (2026-11-30). Static/RE only; no device access, no
flash write. This directory is self-contained: it does not import code from the
rest of the repo, only evidence (reports, dumps, SVDs).

## 1. What this is

A from-scratch Rust firmware for the two programmable cores of the BG95-M3
(MDM9205): the **Cortex-A7 MP** (`apps`) and the **Hexagon QDSP6v67** (`qdsp`).
It is not a replacement for SBL1, TZ/QSEE or the RPM. Those stay; we replace the
two application images and keep the boot chain as the loader.

```
SBL1 (kept) ──> RPM (kept) ──> TZ/QSEE (kept)
             ├─> apps  = OUR Cortex-A7 image   @ 0x81300000
             └─> qdsp  = OUR Hexagon image     @ 0x80000000
```

The two images talk over the **SMEM window** (A7 VA `0x01980000` →
PA `0x81E52000`, DSP VA `0xEC500000`), which is the only memory both cores can
reach (the A7 cannot map the DSP DDR half `0x80000000–0x812FFFFF`).

## 2. The PAC decision: one crate, two views

**The physical MMIO space is single. The virtual view is per-core.**

Every peripheral in `svd/maps.json` is one physical block. What differs is the
aperture each core uses:

| block | A7 view (identity, PA = VA) | DSP view (vendor QuRT VA) | DSP **bare-metal PA** (what we use) |
|---|---|---|---|
| MSS_TOP (Hexagon world) | `0x04000000` | `0xEC000000` | `0x04000000` |
| BLSP1 UARTs | `0x078AF000`–`0x078B2000` | not mapped | — |
| DSP UART_DM (UIM/CXM) | `0x04190000`/`0x041A0000` | `0xEC190000`/`0xEC1A0000` | `0x04190000`/`0x041A0000` |
| GCC | `0x01800000` | `0xE1800000` | `0x01800000` |
| PMIC_ARB / SPMI | `0x02000000` | `0xE0200000` | `0x02000000` |
| APCS / GIC / QTMR | `0x0B000000` | (own QTMR `0xEC120000`) | `0x04120000` |
| DDR (own half) | `0x81300000` | `0x80000000` | `0x80000000` |
| SMEM | `0x01980000` (VA) | `0xEC500000` | `0x81E52000` (PA) |

**The `0xEC…` set is QuRT's virtual map, not the hardware.** The Q6 starts with
`SYSCFG.MMUEN = 0` (translation off, `docs/hexagon/isa-notes.md` §“TLB”); the
vendor map is installed by QuRT. Our DSP image is bare-metal and never sets
`MMUEN`, so it uses the physical column — in particular **SMEM at
`0x81E52000`**, not `0xEC500000`. The `0xEC500000` alias is correct only for a
DSP task running under QuRT's page table; it is what the `smem-iq-ring` skill
describes for the stock firmware. The QEMU `mdm9205` board models the physical
side too, so this is also what makes the host-side run work.

If a future DSP image wants the vendor VAs it must install a TLB entry
(`tlbw`; PTE format in `path_BH_qurt_page_tables_verified.md` §3) — an extra
risk with no benefit for our own image.

`svd2rust` bakes a `*const RegisterBlock` into every peripheral, so a single
flat PAC cannot serve both apertures. The honest form is:

```
custom_firmware/pac/bg95-pac      one crate
  src/a7.rs                       generated from svd/apss_a7.svd
  src/dsp.rs                      generated from svd/mss_hexagon.svd
  src/rpm.rs                      generated from svd/rpm.svd
  src/lib.rs                      pub mod a7; pub mod dsp; pub mod rpm;
```

One dependency, one version, one set of register definitions, three views. The
firmware selects the view at the use site (`bg95_pac::a7::…`,
`bg95_pac::dsp::…`). No cargo features, so the three modules can coexist in one
build and the RPM view stays available for introspection. Register blocks that
appear in both views (UART_DM, QTimer) are generated twice but carry the same
offsets; the shared HAL driver is generic over them (a small trait), so the
logic exists once.

Rejected alternatives:

* three sibling PAC crates — works, but three versions/three Cargo.lock entries
  and no single import; it also hides that the register definitions are shared;
* one PAC with runtime base addresses — `svd2rust` does not emit that, and
  hand-editing 80k generated lines is worse than two modules;
* one PAC from a merged SVD — the overlap rule (same PA in both views) and the
  different block sets make the merge lie.

## 3. Address / boot contract

| item | value | source |
|---|---|---|
| A7 image link base / entry | `0x81300000` / symbol `_start` | `apps` PHDRs, `reports/reimpl/02_boot_images.md` §3.3 |
| A7 image max | `apps` partition 4.375 MiB (`0x2540000`–`0x29A0000`) | `reports/01_partition_map.md` |
| DSP image link base / entry | `0x80000000` / `_start` | `qdsp6sw` `e_entry` |
| DSP image max | `qdsp` partition 11.5 MiB | `reports/01_partition_map.md` |
| DSP second PD | `qdsp_tiny` @ `0x80000000` (separate PD), untouched | `reports/14_firmware_internals.md` |
| A7 MMIO | identity, `0x00000000`–`0x0FFFFFFF` device | DAL BaseMap, 47/47 `fixed_va == phys` |
| A7 DDR | `0x80000000`–`0x81FFFFFF`, own half `0x81300000`+ | live L1 map, `path_CV` §0 |
| DSP MMIO (bare metal, MMU off) | `0x04000000` MSS_TOP, `0x01800000` GCC, `0x02000000` PMIC | physical; the `0xEC…` set is the QuRT VA map |
| DSP DDR | `0x80000000`–`0x812FFFFF` | image PHDRs |
| SMEM | PA `0x81E52000`; A7 VA `0x01980000`; DSP **PA** `0x81E52000` (`0xEC500000` only under QuRT) | `path_BZ`, `smem-iq-ring` |
| XO / `CNTFRQ` | 19.2 MHz | `path_CO` §1.1 |

The A7 image is **ARMv7-A, PL1, MMU off at entry**; our `_start` builds its own
L1 table, enables caches and the MMU, then enters Rust. The DSP image is entered
by the boot chain at `0x80000000` with the Q6 in its reset state; `_start` sets
the stack, clears BSS and enters Rust. Both images are `no_std`, no allocator,
`panic = "abort"`.

## 4. Embassy stack

```
app task code
   │  embassy-executor 0.10 (executor-thread + platform feature)
   │  embassy-time 0.5 (tick-hz-1_000_000)
   ▼
bg95-embassy / bg95-hal
   ├─ A7:  ARM generic timer CNTP (19.2 MHz) + GIC-400 PPI 30
   └─ DSP: QTMR frame 0 (0xEC121000) + L2VIC
```

* A7: `embassy-executor` feature `platform-cortex-ar` (uses `aarch32-cpu` for
  the critical section); the timer driver is a `embassy-time-driver::Driver`
  using `CNTPCT`/`CNTP_CVAL`, with the GIC PPI 30 handler draining the
  `embassy-time-queue-utils` queue.
* DSP: `embassy-executor` feature `platform-spin` (single hardware thread,
  no preemption); the timer driver uses QTMR F0 free-run + compare, L2VIC
  source `q6_qtimer_irq_0` (number 2, `[I]` that it is the L2VIC input).
* Both binaries call `embassy_time_driver::time_driver_impl!` exactly once with
  the HAL type. `37` is not used anywhere.

## 5. System setup, honestly scoped

| block | what we implement | grade |
|---|---|---|
| A7 MMU | short-descriptor L1 sections + L2 coarse tables, identity device map, DDR normal memory, SMEM window, W^X, caches | registers architectural |
| A7 GIC-400 | distributor + CPU interface, SPI/PPI enable, ack/eoi, PPI 30 | architectural layout, base from DAL |
| A7 GCC | branch vote enable/disable, block reset, `CLK_OFF` poll | IP-family layout, firmware-observed bits |
| A7 PMIC/SPMI | arbiter transaction primitive (channel page, CMD/status/OBS), PM8xxx byte read/write, rail-voltage helper | transaction shape proven in `apps.elf`; channel assignment not recovered |
| A7 BIMC/MPU | read/dump of the MPU1132 region descriptors, guarded raw write | descriptor layout **not** recovered; TZ-owned |
| A7 TLMM | per-pin CFG/IN_OUT, function/pull/drive, GPIO in/out | CFG/IN_OUT bits proven; board pin-mux table not recovered |
| A7 UART | UART_DM on UART4 `0x078B2000`, TX/RX, baud from 19.2 MHz, IRQ or poll | IP-family layout, no live output ever observed |
| DSP QDSP6SS | CSR/L2VIC/QTMR setup; no Clade, no `0xD4` | block bases proven |
| DSP UART | UART_DM on CXM `0xEC1A0000` | same driver as A7 |
| DSP SMEM | producer/consumer ring in the shared window | `smem-iq-ring` contract |

The RPM keeps GCC/PMIC ownership. The drivers above are enough to *enable a
branch we already own* and to *read/write a PMIC register*, not to replace the
RPM's rail sequence. The first bring-up inherits every clock SBL1 left on.

## 6. I/O and the XPU wall

The A7's stock page table maps only its own DDR half and a few device pages;
BLSP reads from an ACE payload fault. That is a **translation fault in the stock
map**, not proof of an XPU denial. Our MMU maps BLSP explicitly; whether the
NoC XPU admits an A7 access to `0x078xxxxx` is unmeasured and cannot be measured
without the bench. So:

* primary A7 console: **UART4** (`0x078B2000`, SoC GPIO12/13, module pins 42/43),
  with the pin-mux function exposed as a parameter because the board table is
  not recovered;
* guaranteed A7↔DSP path: **SMEM ring**; the DSP owns the wired UARTs and can
  relay. A `console` trait with `Uart` and `Ring` backends keeps the app code
  independent of which one is alive;
* DSP console: CXM UART_DM at **PA `0x041A0000`** (the `0xEC1A0000` VA only
  exists under QuRT's map), plus the SMEM ring at PA `0x81E52000`.

## 7. Packaging / deployment

`packaging/` builds vendor-style MBN images (`p_type = 1` load segments,
self-describing `ph[0]`, `ph[1]` header + one SHA-384 per segment, no signature
unless secure boot is on) from our ELFs, validates them against the SBL1 rules,
and emits the partition/offset plan for `apps` and `qdsp`.

**No flashing is performed here.** The bench rules (`AGENTS.md`) forbid raw
flash, EDL/Firehose, PMIC and boot-chain writes. The deliverable is the artifact
plus the exact procedure a future, explicitly authorised session would run.
The RAM-only development path (ACE stub / DSP stack overflow) is documented as
the way to test an image without touching NAND.

## 8. Non-goals

* replacing SBL1, TZ, RPM or the RPM's PMIC/GCC policy;
* the second DSP PD (`qdsp6sw_2`) and the Clade/paging engine (`0xD4`/`0xDC`);
* RF TX, calibration, IMEI/certificates;
* a bootable modem (no AT/DIAG/EFS/USB stack in this rung);
* any write to the device.
