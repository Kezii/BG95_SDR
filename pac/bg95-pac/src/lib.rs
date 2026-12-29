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
pub mod rpm;
pub mod silicon;

impl<RB, const A: usize> a7::generic::Periph<RB, A> {
    /// Peripheral base address as a const-eval-safe `usize` (extracted directly
    /// from the `svd2rust`-generated `Periph<RB, A>` const generic).
    pub const ADDR: usize = A;
}

impl<RB, const A: usize> dsp::generic::Periph<RB, A> {
    /// Peripheral base address as a const-eval-safe `usize` (extracted directly
    /// from the `svd2rust`-generated `Periph<RB, A>` const generic).
    pub const ADDR: usize = A;
}

impl<RB, const A: usize> rpm::generic::Periph<RB, A> {
    /// Peripheral base address as a const-eval-safe `usize` (extracted directly
    /// from the `svd2rust`-generated `Periph<RB, A>` const generic).
    pub const ADDR: usize = A;
}
