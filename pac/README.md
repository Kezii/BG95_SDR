# pac/ — the one Rust PAC crate for the BG95-M3 (MDM9205)

`bg95-pac` is a single crate with **three always-present register views**,
generated from the three SVDs in `../svd/` by `svd2rust` 0.37.1. The design
rationale is `../ARCHITECTURE.md` §2: the physical MMIO space is one, the
virtual view is per-core, so the PAC is one dependency carrying three generated
modules.

| view | core | source SVD | generated file | target |
|---|---|---|---|---|
| `bg95_pac::a7` | Cortex-A7 (apps / MP) | `svd/apss_a7.svd` | `src/a7.rs` | `armv7a-none-eabi` |
| `bg95_pac::dsp` | Hexagon QDSP6v67 (modem PD) | `svd/mss_hexagon.svd` | `src/dsp.rs` | `hexagon-unknown-none-elf` |
| `bg95_pac::rpm` | Cortex-M3 (RPM) | `svd/rpm.svd` | `src/rpm.rs` | `thumbv7m-none-eabi` |

No cargo feature selects a view: `src/lib.rs` has `pub mod a7; pub mod dsp;
pub mod rpm;` unconditionally, so a host `cargo check` sees all three. The only
feature is `critical-section`, which enables the generated
`Peripherals::take()` guards.

## Regenerate

```sh
cd custom_firmware

./pac/build.sh            # specs -> SVDs -> blocks -> pac/bg95-pac/src/{a7,dsp,rpm}.rs
./pac/build.sh --check    # ... and cargo check -p bg95-pac (fails on error)
```

`build.sh` runs `svd/build_svd.py` and `svd/compose_blocks.py`, then invokes
`svd2rust -i <svd> --target none -o <tmp>` for the three views. It requires
`svd2rust` 0.37.1 and `rustfmt` (the output is formatted before it is embedded).

`bg95-pac/Cargo.toml` and `bg95-pac/src/lib.rs` are **hand-owned**: the script
regenerates only `a7.rs`, `dsp.rs`, `rpm.rs`. Do not hand-edit those three files;
change `svd/specs/**/*.yaml` and re-run the script. The generated files carry a
`// @generated` header.

### Why the generated files are post-processed

`svd2rust` emits a crate root. Embedding it as a module file needs three
mechanical rewrites, all done by `build.sh`:

* strip `#![no_std]`, `#![cfg_attr(docsrs, ...)]` and any `#![feature(...)]`
  (crate-only attributes are illegal inside a module);
* rewrite `crate::` to `crate::<view>::` — `svd2rust` spells some types
  (`crate::generic::Reg`, `crate::R`, `crate::Periph`, …) relative to the crate
  root, and inside a module they must resolve to that module's own `generic`;
* drop the `#[no_mangle]` on the module-local
  `static mut DEVICE_PERIPHERALS`. Three views are one crate, so three
  `#[no_mangle]` statics would be one symbol defined three times at object
  emission (this is invisible to `cargo check` and only appears at
  `cargo build`/link). Unmangled, each view keeps its own
  `Peripherals::take()` guard — which is correct: taking the DSP view must not
  invalidate the A7 view. Any other `#[no_mangle]` svd2rust might emit is a
  hard build error, not a silent duplicate.

`#![allow(...)]`, `#![doc = ...]` and `use generic::*;` are kept: they are legal
at the top of a module file and `generic` is emitted in the same file.

## What used to be here

Until 2026-11-30 `pac/` held three separate crates — `apss_a7`, `mss_hexagon`
and `rpm` — each with its own `Cargo.toml` and `Cargo.lock`. They were folded
into `bg95-pac` and removed; the register definitions are unchanged, only the
crate boundary moved. The SVDs and the generated module contents are the same.

## What the crate contains

* One `struct <Periph>` per SVD peripheral **that has at least one register**,
  with `PTR`/`ptr()`/`steal()`, register accessors, and the svd2rust 0.37
  `read`/`write`/`modify` API.
* `Peripherals::take()` in each view, behind `critical-section`.
* Block addresses for peripherals with no register model (41 of the 109 A7
  entries, e.g. the BIMC leaves and the NOC blocks) live in the SVD and in
  `svd/maps.json`; `svd2rust` does not emit a type for an empty peripheral.
  Use the raw base from `maps.json`/the reports for those.

Current SVD coverage (2026-11-30, after the MSS UART_DM and QTimer work):

| view | peripherals | registers | fields | interrupts emitted |
|---|---|---|---|---|
| `a7` | 109 | 1271 | 727 | 107 |
| `dsp` | 57 | 233 | 79 | 37 |
| `rpm` | 12 | 61 | 71 | 17 |

The A7 view is the only one whose registers are (partly) proven by accesses in
the shipped image; see `../svd/README.md` and `reports/17_rust_embassy_port.md`
§5. The DSP UART_DM map is the same IP as the A7 map (vendor HWIO list), and
the DSP QTimer frame is proven at 0x000/0x004 with the rest carried over from the
same IP. Nothing here is a live-verified register map: the first hardware
session still has to confirm the IP-family layouts.

## Safety note

The PAC exposes raw MMIO. `steal()` is `unsafe` for a reason: taking a
peripheral that the running firmware also uses will corrupt it. The first honest
targets are bring-up paths the vendor firmware leaves idle after boot (UART,
GPIO, timers), not the USB/DIAG/PMIC stack used by this project's tools.
