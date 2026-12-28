# `custom_firmware/a7` — Cortex-A7 (`apps`) image

The Rust firmware image for the MDM9205 application processor: entry + vectors,
MMU, console, GCC/PMIC/TLMM/MPU read paths, the SMEM IQ-ring consumer, and an
embassy executor with two tasks.  Link base / entry **`0x81300000`**.

Source of truth for the cross-crate API: `custom_firmware/CONTRACT.md` §2.2.
Evidence and grades per block: `reports/reimpl/01_soc.md`,
`reports/reimpl/02_boot_images.md` §3.3, `reports/17_rust_embassy_port.md`,
`custom_firmware/svd/specs/a7/*.yaml`, and the `smem-iq-ring` skill.

## Build

The crate is `a7/bg95-a7` and it is **not** a workspace default member, so the
build must name it or run from its own directory.  Note that `custom_firmware/a7`
itself has no `Cargo.toml`: `cargo build` there resolves upward to the
workspace root and builds only `bg95-pac` + `bg95-hal`.

```sh
cd custom_firmware/a7 && cargo build -p bg95-a7 --release
# or
cd custom_firmware/a7/bg95-a7 && cargo build --release
```

The target is pinned by `custom_firmware/a7/.cargo/config.toml`
(`armv7a-none-eabi`, linker `arm-none-eabi-gcc`, flags from `build.rs`).

The **device** ELF lands in `custom_firmware/target/armv7a-none-eabi/release/bg95-a7`
(the target dir is declared by `custom_firmware/.cargo/config.toml`,
`target-dir = "target"`).  `./build.sh a7` is the only producer of that file.

The **sim** build is deliberately kept in a separate target dir,
`custom_firmware/target/sim/armv7a-none-eabi/release/bg95-a7`
(`run_sim.sh` sets `CARGO_TARGET_DIR`, override with `SIM_TARGET_DIR`), so a
sim run can never overwrite the device artifact that packaging consumes.
Because both files have the same name, always take the path from the script's
`== elf …` line when packaging or debugging.

## Run in the simulator (host only, no device)

```sh
custom_firmware/a7/run_sim.sh                  # build --features sim + 10 s run
custom_firmware/a7/run_sim.sh --smem-demo      # + a synthetic IQRN producer
custom_firmware/a7/run_sim.sh --mbox-demo      # + one D7RQ request (PING)
custom_firmware/a7/run_sim.sh --mbox-demo --mbox-op all   # PING..ECHO, PASS/FAIL
```

`--features sim` selects the UART0 console (`0x078AF000`, the only port the
QEMU board attaches a chardev to), uses the non-blocking `write_byte_nowait`,
and skips GCC/TLMM/PMIC/MPU (unmodelled in `sim/a7`: those accesses would be
external aborts).  Expected result: the banner, then a `wfe` hang — the board's
GIC/QTMR are inert, so the first `Timer::after` never completes.

`--smem-demo` preloads a valid ring header plus 1 KiB of ramp data at
PA `0x81E52000` (plain RAM in the sim) so the corrected SMEM mapping and the
consumer are exercised end to end; it prints

```
ring: head=1024 seq=1 bytes=1024 (checksum 0x0001fe00, total 1024)
```

That is a **fake** producer: the real one is issue #26, and in the honest run
the banner says `ring ... no producer`.

`--mbox-demo` preloads one SMEM mailbox request at PA `0x81e88000`
(SMEM+0x36000) and checks the A7's `mbox:` line (`docs/repl_demo.md` §2/§3):

```
mbox: op=1 seq=1 status=0 arg0=0x00000000 arg1=0x00000000 len=7 data="a7-pong"
== mbox op 1: PASS
```

`--mbox-op all` runs PING, INFO, TIME, COUNTER and ECHO in turn and prints
PASS/FAIL per op.  PMIC is not in the sweep: the sim has no SPMI arbiter, so
that op would be an external abort (it is implemented and read-only on target).

See `bg95-a7/README.md` §6b for the mailbox implementation and the op table.

## What is in here

| file | what |
|---|---|
| `link.ld` | `.text` at `0x81300000` (vectors first), `.data`, `.bss` with the six per-mode stacks, 16 KiB-aligned `__mmu_l1`, 1 KiB `__mmu_l2`, `__image_end`; two PHDRs (RX / RW) |
| `src/start.rs` | 8-entry ARM vector table **at the image base** (`_start` *is* the reset vector), VBAR, per-mode stacks, CPACR/FPEXC, `.bss` clear, `blx rust_entry`; IRQ/FIQ stubs that save the caller-saved set and call Rust dispatchers |
| `src/mmu.rs` | short-descriptor L1 (1 MiB sections) + one L2 coarse table for the SMEM section; `map_smem()`, `translate()` |
| `src/console.rs` | `Console` over `bg95_hal::uart_dm::UartDm`, lock-free `raw_puts` for the fault path, `print!`/`println!` |
| `src/smem_ring.rs` | IQRN header + consumer (`head`/`tail`/`seq`, checksum, hole guard) |
| `src/smem_mbox.rs` | SMEM mailbox responder for the DSP REPL (`D7RQ`/`D7RS`, PING/INFO/TIME/COUNTER/ECHO/PMIC, 10 ms poll) |
| `src/soc/gcc.rs` | APSS branch vote, CBCR enable + `CLK_OFF` poll, BCR reset, `enable_uart4()` |
| `src/soc/pmic.rs` | SPMI arbiter transaction (per-channel page, CMD/status/OBS), `pmic_read`/`pmic_write`/`pmic_ident` |
| `src/soc/tlmm.rs` | per-pin `GPIO_CFG`/`GPIO_IN_OUT`, fast-GPIO bank view, `uart4_pins()` (A7 console) and `uart3_pins()` (pads for the DSP's main UART) |
| `src/soc/bimc_mpu.rs` | MPU1132 header + 32 region descriptors (read-only; guarded raw writer, never called) |
| `src/soc/qdsp6ss.rs` | experimental Q6 release helper, `[U]` layout, never called |
| `mk_smem_demo.py` | builds the fake IQRN image for `run_sim.sh --smem-demo` |
| `mk_mbox_req.py` | builds one synthetic `D7RQ` request for `run_sim.sh --mbox-demo` |

## The MMU map

| VA | PA | type |
|---|---|---|
| `0x0000_0000-0x0FFF_FFFF` | identity | Device shared (TEX=0,C=0,B=1), XN, PL1 RW — 256 sections |
| `0x0198_0000-0x019C_BFFF` | `0x81E5_2000` | SMEM, 76 x 4 KiB Device pages (L2 idx `0x80..0xCB`) |
| `0x019C_C000-0x019E_CFFF` | **unmapped** | the measured SMEM `0x4c000` hole: an access resets the A7 |
| `0x019E_D000` | `0x81EB_F000` | SMEM+`0x6d000`, one page (L2 idx `0xED`) |
| `0x0190_0000-0x0197_FFFF`, `0x019E_E000-0x019F_FFFF` | identity | Device (rest of that section; CORE_TOP_CSR) |
| `0x8000_0000-0x816F_FFFF` | identity | Normal WB-WA (TEX=1,C=1,B=1), executable |
| `0x8170_0000-0x81FF_FFFF` | identity | Normal WB-WA, XN |

`DACR = 0x5555_5555`, `TTBCR = 0`, `SCTLR = M|C|I|Z` (A cleared).
