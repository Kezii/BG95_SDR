# `bg95-a7` — design record

The Cortex-A7 (`apps`) image of the BG95-M3 / MDM9205, linked at
**`0x81300000`**, entered at the **reset vector**, `no_std`, `no_main`,
`panic = "abort"`, no allocator, no dynamic linking.

Build/run instructions live in `../README.md`; this file is the record of what
the image does, how well each part is supported, and what it proves.

Two artifacts, two target dirs, no collision: the **device** ELF
(`custom_firmware/target/armv7a-none-eabi/release/bg95-a7`) is produced only by
`./build.sh a7`, while `../run_sim.sh` builds the `--features sim` variant into
`custom_firmware/target/sim/`.  The sim variant is console-on-UART0 with no
GCC/PMIC/MPU/TLMM access and must never be the one that gets packaged.

Cross-crate contract: `custom_firmware/CONTRACT.md` §2.2/§2.3.
Evidence: `reports/reimpl/01_soc.md` §2.2/§3.2, `reports/reimpl/02_boot_images.md`
§3.3, `reports/17_rust_embassy_port.md` §3/§4/§6, `sim/a7/README.md`,
`svd/specs/a7/*.yaml`, the `smem-iq-ring` skill and `sdr_tools/smem_ring.py`.

## 1. Entry and vector state

* `.text` starts at `0x81300000` with the **8-entry ARM vector table**;
  `_start` *is* the table (`_start == __vectors == 0x81300000`), so `e_entry`
  and the hardware reset vector are the same address, and VBAR is loaded with
  the same value.
* Instruction state: the target `armv7a-none-eabi` does **not** set
  `+thumb-mode`, so Rust emits **A32** and every function symbol has bit 0 = 0.
  The table is therefore 8 ARM `b` instructions (±32 MiB, position-correct) and
  `_start` is entered in ARM state.  The jump into Rust uses
  `ldr r0, =rust_entry; blx r0`, which also honours bit 0 if the image is ever
  rebuilt as Thumb (`bl` would not).  `.arm` is asserted in the `.s`.
* Entry state assumed (and forced by `_start`): PL1, SVC mode, IRQ/FIQ masked,
  `SCTLR.M/C/I/Z/A/V` cleared, then one stack per mode (SVC 8 KiB, IRQ 16 KiB,
  FIQ/ABT/UND 8 KiB each, SYS 16 KiB) from `link.ld`.
* `CPACR` = CP10/CP11 full access, `FPEXC = 0x40000000` (VFP on, matching the
  stock entry), `.bss` zeroed, then `rust_entry`.
* IRQ/FIQ run on their **banked stacks**, save `r0-r3, r12, lr`, call
  `rust_irq_dispatch`/`rust_fiq_dispatch`, restore and return with
  `movs pc, lr`.  UND/SVC/PABT/DABT are fatal: `rust_fault(kind, far, fsr)`
  prints over the lock-free raw UART path and parks the core.

## 2. MMU map (short descriptor, 1 MiB sections + one L2 coarse table)

| VA | PA | type |
|---|---|---|
| `0x0000_0000-0x0FFF_FFFF` | identity | Device shared `TEX=0 C=0 B=1`, XN, PL1 RW (256 sections) |
| `0x0190_0000-0x0197_FFFF` | identity | Device, XN (L2 idx `0x00..0x7F`, CORE_TOP_CSR) |
| `0x0198_0000-0x019C_BFFF` | `0x81E5_2000-0x81E9_DFFF` | **SMEM**, 76 × 4 KiB Device, XN (idx `0x80..0xCB`) |
| `0x019C_C000-0x019E_CFFF` | — | **fault** — the measured SMEM `0x4c000` hole: an access resets the A7 |
| `0x019E_D000` | `0x81EB_F000` | SMEM + `0x6d000`, one page (idx `0xED`) |
| `0x019E_E000-0x019F_FFFF` | identity | Device, XN (idx `0xEE..0xFF`) |
| `0x8000_0000-0x816F_FFFF` | identity | Normal WB-WA `TEX=1 C=1 B=1`, executable |
| `0x8170_0000-0x81FF_FFFF` | identity | Normal WB-WA, XN |

`DACR = 0x5555_5555`, `TTBCR = 0`, `TTBR0 = __mmu_l1 | 0`, then `TLBIALL`,
`DSB`/`ISB`, `SCTLR = M|C|I|Z` (A cleared).  Before enabling, the D-cache is
cleaned+invalidated (geometry from `CCSIDR`), and the I-cache, branch predictor
and TLB are invalidated.

Why 0x4c000 and not 64 KiB: the ring's header is at SMEM+0x25d10 and its 64 KiB
data area at SMEM+0x25e10..0x35e10, which a 64 KiB window would not cover.  The
live A7 L2 maps exactly indices `0x80-0xCB` and `0xED`; `0xCC-0xEC` are fault
(`sdr_tools/smem_ring.py`, `smem-iq-ring`).  The hole is left faulting here too.

W^X is **not** achievable at 1 MiB granularity for an image with its stacks in
`.bss`: only `0x8170_0000` and above are XN.  A finer split needs a second L2
table over the image (deliberate non-goal of this rung).

## 3. Console and pin mux

* Hardware console: UART_DM at **`0x078B_2000`** — the BLSP1 instance the board
  calls **UART4** (module pins 42/43), which the SVD names `UART3_DM`
  (`svd/specs/a7/uart_dm.yaml`: the msm8909 table instantiates only two BLSP1
  UARTs and the DAL maps `UART3 +0x32000`; same block, different name).
  Pads: SoC GPIO12 (TX) / GPIO13 (RX).
* **Pin-mux confidence: unverified.**  The board pin-mux table is not
  recovered, so the function number is a parameter everywhere
  (`UART4_FUNC_UNVERIFIED = 2` is the msm8909-family value, nothing more):
  TX gets no pull, RX a pull-up, drive code 3.
* UART_DM register semantics are IP-family (the spec says no stock A7 output
  was ever observed on this port); baud comes from XO 19.2 MHz.
* `--features sim` selects **UART0_DM `0x078AF000`** (the only port the QEMU
  board attaches a chardev to) and `write_byte_nowait`, and skips the pin mux.

## 4. GCC / PMIC / MPU / QDSP6SS status

| block | what is implemented | grade |
|---|---|---|
| GCC `0x0180_0000` | APSS branch-vote RMW, CBCR enable + `CLK_OFF` poll, BCR reset, `enable_uart4()` (BLSP1 AHB + SLEEP vote) | offsets/bits `[P]` from the spec (SBL1/apps patterns); per-branch numbering is the IP-family layout `[U]`; **no rate change** (the RPM owns rates) |
| PMIC/SPMI `0x0200_0000` | arbiter transaction (channel page, CMD/status/OBS, `dir<<27|port<<26|addr<<4|len-1`), `pmic_read`/`pmic_write`/`pmic_ident` | transaction shape proven twice (apps.elf 0x81540520, rpm.elf 0x00205e18); **channel assignment, owner and the PM8xxx register map are `[U]`** (`slave == channel`, owner 0). `main` only reads the `REVISION` byte — **no rail is touched** |
| BIMC MPU1132 `0x0003_1000` | one-line dump of header + 32 region descriptors (read-only), `unsafe set_region_raw` (never called) | descriptor layout **TZ-owned and not recovered**; the writer is guarded by a `# Safety` contract |
| QDSP6SS `0x0408_0000`/`0x0410_0000` | `probe_pub_id`, `release_q6_experimental` | register layout `[U]` — the SVDs publish **no** offsets (no image touches 0xEC08xxxx); never called; the A7 may be XPU-denied at MSS_TOP |
| TLMM `0x0100_0000` | per-pin `GPIO_CFG`/`GPIO_IN_OUT`, fast-GPIO bank view, `uart4_pins()` | bit positions `[P]` from the stock driver; pull/function encodings `[U]` |

## 5. SMEM IQ-ring consumer

`src/smem_ring.rs` implements the `sdr_tools/smem_ring.py` contract: 12-word
`IQRN` header at SMEM+0x25d10, data at `base_off` (SMEM+0x25e10) with
`mask = size-1`; the producer owns `head`/`seq`/`overflow`, this consumer owns
`tail` only.  It re-reads the header on every poll, rejects a header whose data
area crosses `SMEM+0x4c000` (the trap), drains `[tail, head)` in bounded
chunks (byte loads, uncached), publishes `tail`, then `dmb`.  The banner prints
the header once; the heartbeat task polls every 50 ms (and immediately at task
start) and prints one line per producer advance.

## 5b. SMEM mailbox (the DSP REPL service)

`src/smem_mbox.rs` implements `docs/repl_demo.md` §2/§3/§5: request at
SMEM+0x36000 (PA 0x81E88000), response at SMEM+0x36100, 12-word header
(`magic` `D7RQ`/`D7RS`, `version`, `seq`, `ack`, `op`, `status`, `arg0`,
`arg1`, `len`, `data[64]`) and the producer/consumer ordering with `dmb ish`.
`Responder::poll()` answers one request per call: PING (`"a7-pong"`), INFO
(MIDR/CNTFRQ/build id), TIME (CNTPCT 64-bit in `arg0:arg1`), COUNTER (a
monotonic A7 counter), ECHO (payload copy), PMIC (one read-only PM8xxx byte,
`arg0 = (owner<<16)|channel`, `arg1 = register`).

The PMIC op is `[U]`: the arbiter channel assignment is not recovered (same
caveat as `soc::pmic`) and the **sim cannot reach the SPMI arbiter at all**, so
there it answers `status=-4` (not configured) instead of aborting.  No op
changes a rail.  No op touches UART3 or the IQRN ring.

The `mbox` embassy task polls every 10 ms (and once before its first await) and
prints exactly one line per request:

```
mbox: op=1 seq=1 status=0 arg0=0x00000000 arg1=0x00000000 len=7 data="a7-pong"
```

The A7 is the **service** side only: the DSP owns UART3 and drives the REPL;
the A7's contribution to the wire is the TLMM mux of GPIO8/9
(`tlmm::uart3_pins`, function 2 unverified) next to the BLSP1 AHB vote.

## 6. What the simulator proves (and what it cannot)

`../run_sim.sh` loads the ELF into `sim/a7`'s `mdm9205-a7` board (host-only, no
device).  Both modes print the full banner:

```
bg95-a7: Rust firmware for the MDM9205 Cortex-A7
  build      bg95-a7-0.1.0
  image      base 0x81300000  end 0x81318400  size 97 KiB  (entry _start)
  core       MIDR 0x410fc075  CNTFRQ 19200000 Hz (XO 19.2 MHz)
  mmu        L1 0x81314000  1MiB sections: dev 256  ddr 32  L2 smem pages 77
  smem       0x01980000->0x81e52000 ok  hole 0x019cc000 unmapped ok  0x019ed000->0x81ebf000 ok
  ring       no valid IQRN header at 0x019a5d10 (magic 0x00000000, head 0) - no producer
  console    UART0_DM 0x078af000  (sim: no pad mux)
  irq        GIC 0x0b000000  CNTP PPI 30 enabled
  tasks      heartbeat 500 ms + uart echo; executor running
```

`--smem-demo` preloads a valid header + 1 KiB ramp at PA 0x81e52000 (plain RAM
in the sim — a *fake* producer) and proves the mapping and the consumer:

```
  ring       IQRN v1 off 0x25d10 size 0x10000 head 1024 tail 0 seq 1 ovf 0 blk 1024 fmt 1/0/7680kHz
ring: head=1024 seq=1 bytes=1024 (checksum 0x0001fe00, total 1024)
```

The checksum is the predicted `4 * sum(0..=255)`.  After the banner the board's
inert GIC/QTMR mean the first `Timer::after` never completes: a `wfe` hang is
the expected result.

**Not proven by the sim:** anything on the device bus — GCC branch vote, SPLI
arbiter transaction, TLMM pad function, MPU readability, QDSP6SS access — and
any real UART output on UART4 (no pad mux recovered).  Those are graded by
§4 and must be measured on the bench; the sim's TLMM stub is 4 KiB, its GCC/MPU
are unassigned, and its GIC/QTMR are inert.

## 6b. SMEM mailbox (DSP REPL service)

Request block at SMEM+`0x36000` (PA `0x81E88000`), response at SMEM+`0x36100`,
0x100 bytes each, 12-word header (`magic` `D7RQ`/`D7RS`, `version`, `seq`,
`ack`, `op`, `status`, `arg0`, `arg1`, `len`, `data[64]`), producer/consumer
ordering separated by `dmb ish`.  `Responder::poll()` answers one request per
call:

| op | response |
|---|---|
| 1 `PING` | `data = "a7-pong"` |
| 2 `INFO` | `arg0 = MIDR`, `arg1 = CNTFRQ`, `data = build id` |
| 3 `TIME` | `arg0:arg1` = 64-bit `CNTPCT` (`mrrc`, no tearing) |
| 4 `COUNTER` | `arg0` = monotonic A7 counter |
| 5 `ECHO` | the request payload, copied |
| 6 `PMIC` | `arg0 = (owner<<16)|channel`, `arg1 = reg` → `arg0` = one byte |

The `PMIC` op is `[U]` (the arbiter channel assignment is not recovered) and is
**read-only** — it never changes a rail.  Under `feature = "sim"` it answers
`status = -4` (unconfigured) instead of taking an external abort, because the
sim has no SPMI model.  No op touches the DSP's UART3 or the IQRN ring.

`main` runs the responder as the `mbox` embassy task: a 10 ms `Timer`, plus one
poll *before* the first `await` (the sim has no timer interrupt, and the demo
needs the first answer).  One line per request:

```
mbox: op=1 seq=1 status=0 arg0=0x00000000 arg1=0x00000000 len=7 data="a7-pong"
```

On hardware the A7's only contribution to the main UART is the TLMM mux of
GPIO8/9 (`tlmm::uart3_pins`, function 2 unverified) next to the BLSP1 AHB vote;
the DSP owns the UART_DM block and drives the wire.

## 7. Size and layout (for the packaging workstream)

* Built by `./build.sh a7` into
  `custom_firmware/target/armv7a-none-eabi/release/bg95-a7`; the `sim` variant
  is built by `../run_sim.sh` into `custom_firmware/target/sim/...` and never
  overwrites it.
* `e_entry = 0x81300000`, `_start == __vectors` at the image base.
* Two `PT_LOAD`s: **RX** `.text`+`.rodata` (`0x1000` file offset, 4 KiB
  aligned), **RW** `.data`+`.bss` (currently `p_filesz = 0` because there is no
  initialised data; `p_memsz` carries the stacks + MMU tables).
* `__image_end` = end of `.bss` (currently `0x81318400`, ~97 KiB); the `apps`
  partition is 4.375 MiB, so there is ample room.
* Exported symbols: `_start`, `__vectors`, `__image_end`, `rust_entry`,
  `rust_irq_dispatch`, `rust_fiq_dispatch`, `rust_fault`.
