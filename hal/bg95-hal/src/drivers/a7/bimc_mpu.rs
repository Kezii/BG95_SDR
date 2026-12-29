//! BIMC MPU1132 — 32-region DDR/peripheral firewall, anchored to
//! [`bg95_pac::a7::BimcMpu`].
//!
//! Source of truth: `svd/specs/a7/mpu_32r.yaml`.

use core::ptr;

use bg95_pac::a7::{BimcMpu, PcnocSnocMpu};

/// `BIMC_MPU` (DDR path) base (from `bg95-pac`).
pub const BASE: usize = BimcMpu::ADDR;
/// `PCNOC_SNOC_MPU` (peripheral NoC path) base (from `bg95-pac`).
pub const BASE_PCNOC_SNOC: usize = PcnocSnocMpu::ADDR;

pub const HEADER_LEN: usize = 0x200;
pub const REGIONS: usize = 32;
pub const REGION_STRIDE: usize = 0x80;
pub const REGION_WORDS: usize = REGION_STRIDE / 4;

/// Read the 0x200-byte header word `i` (`i < 0x80`).
pub fn header(i: usize) -> u32 {
    debug_assert!(i < HEADER_LEN / 4);
    unsafe { ptr::read_volatile((BASE + i * 4) as *const u32) }
}

/// Read one region descriptor as 32 raw words.
pub fn read_region_raw(index: usize) -> [u32; REGION_WORDS] {
    let mut out = [0u32; REGION_WORDS];
    if index >= REGIONS {
        return out;
    }
    let base = BASE + HEADER_LEN + index * REGION_STRIDE;
    for (i, w) in out.iter_mut().enumerate() {
        *w = unsafe { ptr::read_volatile((base + i * 4) as *const u32) };
    }
    out
}

#[derive(Clone, Copy, Debug)]
pub struct Dump {
    pub header0: u32,
    pub header1: u32,
    pub non_zero_regions: u32,
    pub region0_word0: u32,
    pub region0_word1: u32,
}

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
/// The descriptor layout is TZ-owned; writing invalid words can lock out DDR.
pub unsafe fn set_region_raw(index: usize, words: &[u32; REGION_WORDS]) -> Result<(), &'static str> {
    if index >= REGIONS {
        return Err("region index out of range");
    }
    let base = BASE + HEADER_LEN + index * REGION_STRIDE;
    for (i, w) in words.iter().enumerate() {
        unsafe { ptr::write_volatile((base + i * 4) as *mut u32, *w) };
    }
    Ok(())
}
