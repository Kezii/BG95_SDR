// Bring-up surface: the guarded raw writer and the second MPU instance are
// documented, never called (the layout is TZ-owned).
#![allow(dead_code)]

//! BIMC MPU1132 — the 32-region DDR/peripheral firewall, read-only by policy.
//!
//! Source of truth: `svd/specs/a7/mpu_32r.yaml`:
//!
//! * base `0x0003_1000`, size `0x1200` = `0x200` header + 32 × `0x80`;
//! * `apps.elf` DAL BaseMap entry 8 `BIMC_MPU_MPU1132_32_M31L10_AHB`;
//! * the sibling instance `PCNOC_SNOC_MPU` is at `0x0009_2000` with the same
//!   shape (not modelled here, same accessors work with [`BASE_PCNOC_SNOC`]).
//!
//! **The descriptor layout is not recovered.** It is TZ-owned: `tz.elf` names
//! `BIMC_DDR_MPU` / `BIMC_Q6_MPU` and programs them, and neither image
//! contains descriptor field offsets. So this module offers:
//!
//! * [`read_region_raw`] — dump any 0x80-byte region record as 32 words;
//! * [`dump`] — one-line summary for the boot banner;
//! * [`set_region_raw`] — an `unsafe`, explicitly-guarded raw writer that is
//!   **never** called: writing a descriptor with an unknown field layout can
//!   open or close the A7's own DDR window through the BIMC, which is a
//!   brick-grade operation from a RAM image.
//!
//! Reading is safe: the MPU register file is a normal device page.

use super::read32;

/// `BIMC_MPU` (DDR path) base.
pub const BASE: usize = 0x0003_1000;
/// `PCNOC_SNOC_MPU` (peripheral NoC path) base — same register file.
pub const BASE_PCNOC_SNOC: usize = 0x0009_2000;

/// Control/status header length.
pub const HEADER_LEN: usize = 0x200;
/// Number of region descriptors (the `_32` in MPU1132_32).
pub const REGIONS: usize = 32;
/// Descriptor stride.
pub const REGION_STRIDE: usize = 0x80;
/// Words per descriptor record.
pub const REGION_WORDS: usize = REGION_STRIDE / 4;

/// Read the 0x200-byte header word `i` (i < 0x80).
pub fn header(i: usize) -> u32 {
    debug_assert!(i < HEADER_LEN / 4);
    // SAFETY: the MPU register file is Device memory inside the device
    // aperture; the index is bounded by the assert.
    unsafe { read32(BASE + i * 4) }
}

/// Read one region descriptor as 32 raw words.
///
/// The *layout* of these words is TZ-owned and not recovered; this is a dump,
/// not an interpretation.
pub fn read_region_raw(index: usize) -> [u32; REGION_WORDS] {
    let mut out = [0u32; REGION_WORDS];
    if index >= REGIONS {
        return out;
    }
    let base = BASE + HEADER_LEN + index * REGION_STRIDE;
    for (i, w) in out.iter_mut().enumerate() {
        // SAFETY: `index < 32` and `i < 32` keep the address inside the 0x1200
        // block; Device memory.
        *w = unsafe { read32(base + i * 4) };
    }
    out
}

/// One-line summary for the banner: header word 0, and how many descriptors
/// have any non-zero word.  A descriptor "in use" reading is a guess — the
/// point of the line is to show whether the block is readable at all.
#[derive(Clone, Copy, Debug)]
pub struct Dump {
    pub header0: u32,
    pub header1: u32,
    pub non_zero_regions: u32,
    /// First non-zero word of region 0 (0 if region 0 is all zero).
    pub region0_word0: u32,
    pub region0_word1: u32,
}

/// Read the summary described by [`Dump`].
pub fn dump() -> Dump {
    let mut non_zero = 0u32;
    for i in 0..REGIONS {
        let r = read_region_raw(i);
        if r.iter().any(|w| *w != 0) {
            non_zero += 1;
        }
    }
    let r0 = read_region_raw(0);
    Dump {
        header0: header(0),
        header1: header(1),
        non_zero_regions: non_zero,
        region0_word0: r0[0],
        region0_word1: r0[1],
    }
}

/// Overwrite one region descriptor with 32 raw words.
///
/// # Safety
///
/// **Do not call this without a recovered descriptor layout.** The record's
/// field assignment (start/end address, per-EE read/write access vectors,
/// enable) belongs to TZ and is not documented for this part
/// (`svd/specs/a7/mpu_32r.yaml`: "Descriptor and header field layout are NOT
/// recovered (TZ-owned)"). A wrong word here can remove the APPS master's
/// access to its own DDR or open the DSP half to it; from a RAM image that is
/// not recoverable. The function exists so that a future, layout-aware caller
/// does not have to add raw MMIO, and it is deliberately not called anywhere.
pub unsafe fn set_region_raw(index: usize, words: &[u32; REGION_WORDS]) -> Result<(), &'static str> {
    if index >= REGIONS {
        return Err("region index out of range");
    }
    let base = BASE + HEADER_LEN + index * REGION_STRIDE;
    for (i, w) in words.iter().enumerate() {
        // SAFETY: as `read_region_raw`; the *semantic* safety is the caller's
        // (see the # Safety contract above).
        unsafe { super::write32(base + i * 4, *w) };
    }
    Ok(())
}
