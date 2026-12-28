// `cfg_attr` only so that host `cargo test` gets `std` for the `libtest`
// harness; every real build (both firmware targets) is `no_std`. The
// alternative spelling is an unconditional `#![no_std]` plus
// `#[cfg(test)] extern crate std;`.
#![cfg_attr(not(test), no_std)]
//! Core drivers and `embassy-time` drivers for the BG95-M3 / MDM9205.
//!
//! See `custom_firmware/CONTRACT.md` §2.2 for the frozen public API and
//! `custom_firmware/ARCHITECTURE.md` §4–§5 for the design.
//!
//! # Shape of the crate
//!
//! * Every driver takes a **raw MMIO base address** (`usize`) — this crate does
//!   not depend on the `bg95-pac` register types, so the same driver serves the
//!   A7 aperture (`0x078B_2000`, `0x0B00_0000`, …) and the DSP aperture
//!   (`0xEC1A_0000`, `0xEC11_0000`, `0xEC12_1000`, …). The caller passes
//!   `bg95_pac::…::PTR as usize` or a literal for the singletons.
//! * Every register offset carries a `// svd/specs/...` comment naming the spec
//!   it comes from, and every bit meaning that is *not* backed by evidence in
//!   this repo is marked `[U]` in the comment that uses it.
//! * The arch-specific halves are `#[cfg(target_arch = "…")]`, so the crate
//!   compiles for `armv7a-none-eabi` (A7) and `hexagon-unknown-none-elf` (QDSP6)
//!   without feature flags.
//! * This crate deliberately does **not** install a `critical-section`
//!   implementation: it only *consumes* one. The binaries provide it
//!   (`embassy-executor`'s `platform-cortex-ar` pulls `aarch32-cpu`, which
//!   exposes it behind its own feature; the DSP image must provide its own
//!   single-thread implementation). Defining one here would collide.
//!
//! # Time
//!
//! Both timer drivers implement [`embassy_time_driver::Driver`]. The **binary**
//! registers the global driver exactly once:
//!
//! ```ignore
//! embassy_time_driver::time_driver_impl!(static DRIVER: bg95_hal::a7::timer::A7Timer
//!                                        = bg95_hal::a7::timer::A7Timer::new());
//! ```
//!
//! The A7 driver is interrupt-driven (GIC PPI 30); the DSP driver is **polled**
//! (the DSP interrupt vector/IMASK and L2VIC layouts are not recovered) — see
//! `bg95_hal::dsp::timer` for the main-loop shape it requires.

mod bits;
pub mod dwc3;
pub mod sdr105;
pub mod sdr_proto;
pub mod tick;
pub mod uart_dm;

pub use bg95_embassy_time as embassy_time;
pub use bg95_embassy_usb as embassy_usb;
pub use uart_dm::{UartDm, UartError};

/// Re-exported so consumers do not have to add `embassy-time-driver` to name the
/// trait they are implementing/using.
pub use embassy_time_driver::Driver;

/// 19.2 MHz crystal / `CNTFRQ` base clock of both programmable cores.
///
/// Source: `custom_firmware/ARCHITECTURE.md` §3 (`XO / CNTFRQ = 19.2 MHz`) and
/// `reports/reimpl/01_soc.md` §3.1 (`[P]` live: `CNTFRQ = 19200000`).
pub const XO_HZ: u32 = tick::XO_HZ;

/// Cortex-A7 MP (`apps`) drivers: GIC-400 and the ARM generic timer.
///
/// Gated on `target_arch = "arm"`; absent from a host build and from the
/// Hexagon build.
#[cfg(target_arch = "arm")]
pub mod a7;

/// Hexagon QDSP6v67 (`qdsp`) drivers: L2VIC and QTimer frame 0.
///
/// Gated on `target_arch = "hexagon"`; absent from a host build and from the
/// A7 build.
#[cfg(target_arch = "hexagon")]
pub mod dsp;
