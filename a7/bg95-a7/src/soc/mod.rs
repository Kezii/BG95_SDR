//! A7-side SoC blocks that the HAL does not cover.
//!
//! Every one of these is **A7-local**: it is reached through the identity
//! device aperture and only from this core, so it lives in the image crate
//! rather than in `bg95-hal`.  Each offset cites its `svd/specs/...` source;
//! anything that is IP-family rather than device-proven is marked `[U]` and
//! kept behind a parameter.
//!
//! | module | block | A7 phys base |
//! |---|---|---|
//! | [`gcc`] | GCC / CLK_CTL branch votes, resets | `0x0180_0000` |
//! | [`pmic`] | SPMI arbiter (PMIC_ARB) | `0x0200_0000` |
//! | [`tlmm`] | TLMM pin mux / GPIO | `0x0100_0000` |
//! | [`bimc_mpu`] | BIMC MPU1132 (32 regions) | `0x0003_1000` |
//! | [`qdsp6ss`] | QDSP6SS PUB/CSR (experimental) | `0x0408_0000` / `0x0410_0000` |
//!
//! # Build configurations
//!
//! Every module here is compiled in **both** builds so that the simulator keeps
//! them type-checked, but under `feature = "sim"` none of them is *called*: the
//! QEMU `mdm9205-a7` board models no GCC, no SPMI arbiter, no TLMM pin pages
//! past the first one and no MPU, so an access would be an external abort.
//! The dead-code allowance is scoped to this module tree (not the crate) and to
//! that configuration only.  The drivers are the bring-up surface: they are
//! kept, not deleted, and are exercised on the target.
#![allow(dead_code)]

// The four hardware-only blocks: kept compiled so every profile type-checks
// them, even when early boot skips UART/PMIC/BIMC MMIO to reach USB <50 ms.
pub mod bimc_mpu;
pub mod gcc;
pub mod pmic;
pub mod qdsp6ss;
pub mod tlmm;

/// Read a 32-bit MMIO register.
///
/// # Safety
/// `addr` must be a mapped, device-typed, 4-byte-aligned MMIO address.  The
/// caller is responsible for the block being clocked and out of reset; reads
/// of an unclocked block can hang the bus (no timeout on this NoC).
#[inline]
pub(crate) unsafe fn read32(addr: usize) -> u32 {
    // SAFETY: caller contract above.
    unsafe { core::ptr::read_volatile(addr as *const u32) }
}

/// Write a 32-bit MMIO register.
///
/// # Safety
/// Same contract as [`read32`]; additionally the value must be legal for the
/// register (this is raw MMIO, no masking is applied here).
#[inline]
pub(crate) unsafe fn write32(addr: usize, val: u32) {
    // SAFETY: caller contract above.
    unsafe { core::ptr::write_volatile(addr as *mut u32, val) }
}

/// Read-modify-write: `*addr = (*addr & clear_mask) | set_bits`.
///
/// # Safety
/// Same contract as [`read32`].  RMW on a register with write-1-to-clear bits
/// is *not* safe through this helper; use `write32` for those.
#[inline]
pub(crate) unsafe fn rmw32(addr: usize, clear_mask: u32, set_bits: u32) -> u32 {
    // SAFETY: caller contract above.
    unsafe {
        let old = read32(addr);
        write32(addr, (old & clear_mask) | set_bits);
        old
    }
}
