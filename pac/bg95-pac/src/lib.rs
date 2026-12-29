#![no_std]
#![allow(non_camel_case_types)]
#![allow(non_snake_case)]
//! BG95-M3 / MDM9205 peripheral access crate.
//!
//! One crate, three generated views. See `custom_firmware/ARCHITECTURE.md` §2.
//! The modules are generated from `custom_firmware/svd/*.svd` by
//! `custom_firmware/pac/build.sh`; do not hand-edit `a7.rs`/`dsp.rs`/`rpm.rs`.

pub mod a7;
pub mod dsp;
pub mod offsets;
pub mod rpm;
pub mod silicon;

/// Fixed DSP virtual-to-physical delta for the `MSS_TOP` aperture
/// (`DSP VA 0xEC00_0000.. -> PA 0x0400_0000..`).
pub const MSS_VA_TO_PA_DELTA: usize = 0xE800_0000;

impl<RB, const A: usize> a7::generic::Periph<RB, A> {
    /// Peripheral base address as a const-eval-safe `usize` (extracted directly
    /// from the `svd2rust`-generated `Periph<RB, A>` const generic).
    pub const ADDR: usize = A;
}

impl<RB, const A: usize> dsp::generic::Periph<RB, A> {
    /// Peripheral base address in DSP QuRT virtual space (`0xECxx_xxxx`).
    pub const ADDR: usize = A;

    /// Peripheral base address in SoC physical space (`PA = VA - 0xE800_0000`),
    /// for bare-metal Hexagon DSP firmware (`SYSCFG.MMUEN = 0`) and A7 access.
    pub const PA_ADDR: usize = if A >= MSS_VA_TO_PA_DELTA {
        A - MSS_VA_TO_PA_DELTA
    } else {
        A
    };

    /// Typed `RegisterBlock` pointer at [`Self::PA_ADDR`] (physical aperture).
    pub const PA_PTR: *const RB = Self::PA_ADDR as *const RB;
}

impl<RB, const A: usize> rpm::generic::Periph<RB, A> {
    /// Peripheral base address as a const-eval-safe `usize` (extracted directly
    /// from the `svd2rust`-generated `Periph<RB, A>` const generic).
    pub const ADDR: usize = A;
}
