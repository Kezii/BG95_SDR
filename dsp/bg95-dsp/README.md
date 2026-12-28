# bg95-dsp — bare-metal Hexagon QDSP6v67 bring-up image

Status: **builds, links and runs** (2026-11-30). Static + QEMU only, no device
access. This is rung 1 of the DSP half of `custom_firmware/ARCHITECTURE.md`: no
QuRT, no Clade, no `0xD4`/`0xDC` paging, no RF, no AT/DIAG/EFS.

```
custom_firmware/dsp/bg95-dsp/
  link.ld        .text at 0x80000000, 64 KiB stack at 0x801E0000, __image_end
  build.rs       -T<link.ld> + --nmagic (absolute path, cwd-independent)
  src/start.rs   _start: SP/FP, IMASK=0, .bss clear, call rust_entry, __halt
  src/board.rs   VA<->PA address model (MMU off), SMEM/ring offsets
  src/ring.rs    producer side of the 'IQRN' SMEM ring + heartbeat record
  src/main.rs    UART banner, L2VIC, polled QTMR driver, executor, 2 tasks
```

## Build

```sh
# from this directory (or the workspace root with -p bg95-dsp):
cargo +nightly build --release
# NOTE: `cd custom_firmware/dsp && cargo build` does NOT build this bin — that
# directory has no Cargo.toml of its own, so cargo resolves the workspace root
# and builds `default-members` (bg95-pac + bg95-hal). This crate is deliberately
# not a default member (CONTRACT §1).
```

`.cargo/config.toml` (one level up) sets the target and `-Z build-std=core`.
`hexagon-unknown-none-elf` has no prebuilt `core`, hence nightly + build-std.

The artifact lands in `$CARGO_TARGET_DIR/hexagon-unknown-none-elf/release/bg95-dsp`.
The workspace pins `target-dir = "target"` in `custom_firmware/.cargo/config.toml`,
so by default that is
`custom_firmware/target/hexagon-unknown-none-elf/release/bg95-dsp` — this is the
file W5 packages. A sim build must **never** overwrite it (see `run_sim.sh`).

## Entry and ABI

`_start` is the first byte of `.text` at **0x80000000** (forced by
`KEEP(*(.text.start))` first in the script, and asserted:
`ASSERT(_start == 0x80000000)`). `e_entry = 0x80000000`.

| register | use |
|---|---|
| r29 | SP = `__stack_top` = `0x801F0000` (64 KiB region `0x801E0000..0x801F0000`, 8-byte aligned) |
| r30 | FP = r29 (frame-chain anchor for `allocframe`) |
| r31 | LR: undefined at entry; `call rust_entry` sets it, and `rust_entry` is `-> !` |
| r0..r2 | clobbered by the `.bss` clear |
| r28 | GP: **not used** — the target spec has `features: "-small-data"`, verified `grep -c gp` = 0 over the whole image |
| IMASK | 0 for the whole image (`imask = r0`), see “Interrupts” — `imask` is privileged, so the loader must release the core in supervisor mode (`SSR.UM = 0`, the Q6 reset state) |
| threads | only hardware thread 0 (SBL1 releases one; nothing touches `iassignw`/`swi`) |

No TLB is programmed: the core runs with `SYSCFG.MMUEN = 0`, so all MMIO is
addressed **physically** (see below).

## Addresses: VA vs PA

Everything in `reports/` and `svd/specs/**` is a fixed QuRT **virtual** address
(`0xEC……`). This image has no page table, so it passes **physical** bases.
`board.rs` writes both and picks one from `board::MMU_ON` (currently `false`):

| block | DSP VA (QuRT) | PA used here | where the PA comes from |
|---|---|---|---|
| L2VIC | `0xEC110000` | `0x04110000` | `MSS_TOP` = PA `0x04000000` + `0x110000` |
| QTMR frame 0 | `0xEC121000` | `0x04121000` | `+0x121000` |
| CXM `UART_DM` | `0xEC1A0000` | `0x041A0000` | `+0x1A0000` |
| SMEM window | `0xEC500000` | `0x81E52000` | `path_BH` §5 / `path_BZ` §1 |
| image/stack | — | `0x80000000` / `0x801F0000` | identity, MMU off |

`DspTimer::new_at()` is used, **not** `new()`: `new()` keeps the QuRT VA
(`0xEC121000`), which is a *different, unmapped* address with the MMU off.

## Interrupts: polled, and why

The Q6 event-vector (`EVB`) / `IMASK` sequence and the L2VIC enable/clear
semantics are **not recovered**:

* `svd/specs/mss/l2vic.yaml` publishes only `0x400` (write), `0x480` (write) and
  `0x500` (read) — QuRT scheduler/DMA words — and says explicitly that whether
  they are enable/status registers “is NOT settled”. No enable, clear, priority
  or vector register exists in evidence.
* `svd/specs/mss/qdsp6ss_pub.yaml` is empty (no register offset recovered at
  all), so `EVB` cannot be programmed from evidence.
* The only known EVB is the *stock* `0x800D8000` (`path_BB` §1), inside the
  image we do not run.

So the image keeps `IMASK = 0`, enables no L2VIC source (`L2Vic::init()` only
*reads* `+0x180`/`+0x500` as a liveness probe and writes nothing), and uses the
**polled** `DspTimer`:

```
loop { unsafe { executor.poll() }; DRIVER.poll(); }
```

`now()` reads the free-running 64-bit QTMR counter at `+0x000`/`+0x004` (the one
access pattern proven for this frame, `svd/specs/mss/qtmr.yaml`),
`schedule_wake()` only enqueues, `poll()` wakes due timers. No ISR, no fake
vector. `embassy-executor`'s `platform-spin` `Executor::run()` would starve the
timer poll, so the **raw** executor is driven explicitly.

The binary installs the `critical-section` implementation
(`restore-state-none`, no-op) because the HAL deliberately does not; that is
valid only while no interrupt handler touches the executor. If the QTMR IRQ is
ever wired, `acquire` must mask IMASK (or the handler must not call into
`critical_section`).

## SMEM ring (`smem-iq-ring` contract)

`sdr_tools/smem_ring.py` is the single definition; `src/ring.rs` mirrors it.
Header = 12 little-endian u32 at SMEM+`0x25D10`; data at SMEM+`0x25E10`, size
`0x10000`; reservation `0x10100`:

| field | value |
|---|---|
| magic | `0x4E524951` (the value `smem_ring.py`, `ringwin.h`, `a7ring_c.c` compare; as LE bytes it reads `QIRN`, so do not “fix” the byte order) |
| version | 1 |
| base_off | `0x25E10` |
| size | `0x10000` |
| head/tail/seq | producer/producer/producer, `tail` is consumer-only |
| format | `0` = sample format 0 (not 16SC), decimation 0, rate 0 kHz — an honest “not IQ” word for a heartbeat |
| overflow, block_bytes, crc16, reserved | `0`, `16`, `0`, `0` |

Producer order (implemented in `Ring::push`): write the block at
`(head & (size-1))` → **`barrier`** → `head += n` → **`barrier`** → `seq += 1`.
Drop-newest on overflow: if `(head - tail) + n > size`, increment `overflow`
and do not move `head`. `tail` is never written.

The barrier is the Hexagon **`barrier`** instruction
(`core::arch::asm!("barrier")`, slot-0/nopacket) — not `syncht`, which
synchronises hardware threads rather than memory.

Bring-up payload: a 16-byte record per 500 ms tick
(`magic 'HBIT' = 0x54494248`, `seq`, `uptime_ms`, `kind = 1`), pushed by the
`heartbeat` task; the `ring_report` task prints the header every 2 s. If the
header is already live (the A7 ran `RINGINIT`), it is **adopted** (head/tail/seq
preserved) instead of being re-initialised; otherwise the DSP self-initialises
it at the deterministic offset.

## Image size and packaging

```
text  0x80000000..0x80001CE0   (0x1CE0 = 7 392 B)
rw    0x80001CE0..0x80002590   (.rodata/.data/.bss; __image_end = 0x80002590)
size  __image_end = 9 616 B ≈ 9.4 KiB, ~1 250× below the 11.5 MiB qdsp partition
stack 0x801E0000..0x801F0000 (64 KiB, outside the load image)
```

What packaging (W5) must do:

* `e_machine = 164` (Qualcomm Hexagon) — already correct;
* `e_entry = 0x80000000`, `_start` at `0x80000000` — already correct;
* `e_flags`: rust-lld emits **`0x60`** (`EF_HEXAGON_MACH_V60`); the contract
  wants **`0x67`** → patch;
* `.hexagon.attributes` carries `Tag_arch = 60` (from `-mcpu=hexagonv60`);
  patch to 0x67 too if the loader validates attributes (the stock
  `qdsp6sw.elf` carries no attributes at all, so this is probably not checked);
* the two LOAD segments are `p_type = 1` (`PT_LOAD`) and must **stay** `1`.
  That is the vendor MBN convention, confirmed first-hand on the shipped
  `BG95M3LAR02A04_01.003.01.003/update/qdsp6sw.mbn`: `readelf -l` shows
  `LOAD` on every loadable segment. The `DYNAMIC` type in
  `work/extract/qdsp6sw.elf` (what `reports/02_image_formats.md` §1 and
  `sim/dsp/README.md` describe) is the **normalizer's** rewrite, not the
  vendor bytes; W5's byte-identical round-trip is the proof.
  Build `ph[0]`/`ph[1]` (one SHA-384 per segment) as usual.

`hexagon-llvm-objcopy -O binary` yields a flat **9 456-byte** image (text +
rodata + data; the final `0xA0` bytes up to `__image_end` are `.bss` and are not
in the file), starting with the `_start` bytes.

## Simulator proof: `run_sim.sh`

`custom_firmware/dsp/run_sim.sh` turns the board into an end-to-end proof that
the image **runs on the QDSP6 model**, not just that it loads:

1. it builds the image with `--features sim` into a **separate target dir**
   (`<workspace>/target/sim`, override with `SIM_TARGET_DIR`), prints the sim
   ELF and verifies the device ELF's mtime is unchanged — packaging keeps using
   `custom_firmware/target/hexagon-unknown-none-elf/release/bg95-dsp`;
2. boots `-M mdm9205 -m 32 -kernel <sim elf>`, lets the guest run 2 s, then
   snapshots the SMEM ring with the HMP monitor
   (`pmemsave 0x81E77D10 64 ring.bin`, `pmemsave 0x81E77E10 64 data.bin`) and
   parses it with `sdr_tools/smem_ring.py` (the frozen contract);
3. resolves the last translated PC from `-d in_asm` with
   `hexagon-addr2line`, which must land in an embassy task of this binary.

Last run (2026-11-30):

```
   sim ELF      : …/custom_firmware/target/sim/hexagon-unknown-none-elf/release/bg95-dsp (946128 B)
   device ELF   : UNCHANGED — packaging keeps using it
  IQRN header at SMEM PA 0x81E77D10, as written by the DSP image:
    magic = 1314015569 (0x4E524951)   version = 1   base_off = 155152 (0x25E10)
    size = 65536 (0x10000)  head = 80  tail = 0  seq = 5  format = 0
    overflow = 0  block_bytes = 16  valid = True
  first record: magic=0x54494248 seq=1 uptime=506ms kind=1
  RING PROOF: PASS
  last PC 0x80000500 -> embassy_executor::raw::TaskStorage<bg95_dsp::__ring_report_task…>::poll
  RESULT: PASS — _start -> rust_entry -> executor -> IQRN producer on the QDSP6 model
```

`--features sim` only replaces the console's bounded `SR.TX_READY` wait with
`UartDm::write_byte_nowait` (`put_str` in `src/main.rs`) and adds a
`build: SIM …` banner line. It changes no address, register write or ring byte,
and the marker string makes a sim ELF identifiable. **Never enable it for a
device build**: without the wait, bytes are dropped when the FIFO is full. The
default build is the hardware path.

Two HMP details that cost time, recorded for the next person: `pmemsave`'s size
is parsed as an *expression*, so it must be decimal (`64`, not `0x40`), and its
file argument is parsed by the same expression parser, so an absolute path's
leading `/` becomes a division and fails with `invalid char 't' in expression`
— run QEMU with cwd = the snapshot dir and use a plain filename.

Before `run_sim.sh` existed, the same board was used to show the image reaching
`rust_entry`: the first unimplemented MMIO write is
`0x04124000 + 0x7c0b0 = 0x041A00B0`, the CXM `UartDm::init` on the physical
base. With the default (non-sim) build the image then stalls in the per-byte TX
poll, which is exactly why the sim feature exists.

The ring logic is also verified on the host (a throwaway crate in `/tmp`, not
part of the deliverable): the 0x30-byte header emitted by `Ring::init` is
byte-identical to `sdr_tools/smem_ring.build_header(0x25D10, 0x10000, 0, 16)`,
`parse_header()` accepts it, and wrap/overflow/drop-newest are asserted against
the contract.

## Next rung (not in this image)

1. Q6 TLB bring-up (`tlbw` + `SYSCFG.MMUEN`) so the `0xEC……` VAs — including
   the `0xEC500000` SMEM alias the stock consumer documents — can be used
   unchanged; `board::MMU_ON` is the single switch.
2. The Q6 EVB/IMASK + L2VIC interrupt path, once those register layouts are
   recovered; then `DspTimer::poll()` becomes an ISR wake and the executor can
   sleep.
3. A real IQ producer (issue #26) with `format = 16SC / 7680 kHz` and
   `block_bytes` = one burst; the header/ordering code is already the final one.
