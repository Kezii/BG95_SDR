//! Build script for `bg95-dsp`.
//!
//! Two jobs, both mechanical:
//!
//! 1. Pass `link.ld` to `rust-lld` for the final binary. The path is made
//!    absolute from `CARGO_MANIFEST_DIR` so the crate links the same way whether
//!    cargo is invoked from `custom_firmware/dsp` (the acceptance command) or
//!    from the workspace root with `-p bg95-dsp`.
//! 2. Pass `--nmagic` so the LOAD segments are packed instead of page-aligned
//!    to 64 KiB (rust-lld's default for this target pads a 1 KiB image to
//!    0x1024c). The image is not demand-paged: the boot chain copies it.
//!
//! No assembly step is needed: `core::arch::global_asm!` and `asm!` work for
//! `hexagon-unknown-none-elf` on nightly behind `#![feature(asm_experimental_arch)]`
//! (verified 2026-11-30: the assembler accepts `##imm32`, `imask = rN`,
//! `barrier`, `call`, `jump`, `memw`, `cmp.gtu`; see `src/start.rs`).

fn main() {
    let dir = std::env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR");
    let arch = std::env::var("CARGO_CFG_TARGET_ARCH").unwrap_or_default();
    println!("cargo:rerun-if-changed=link.ld");
    println!("cargo:rerun-if-changed=build.rs");
    if arch == "hexagon" {
        println!("cargo:rustc-link-arg=-T{dir}/link.ld");
        println!("cargo:rustc-link-arg=--nmagic");
    }
}
