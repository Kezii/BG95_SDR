//! QDSP6SS (`MSS_QDSP6V67SS_PUB` / `MSS_QDSP6V67SS_CSR`) — A7-side raw accessors.
//!
//! Addresses: A7 physical `0x0408_0000` (PUB) and `0x0410_0000` (CSR); DSP
//! virtual `0xEC08_0000` / `0xEC10_0000` (`bg95_pac::dsp::Qdsp6v67ssCsr::PTR`).

use core::ptr;

/// A7 physical base of `MSS_QDSP6V67SS_PUB` (from `bg95-pac`).
pub const PUB_BASE_A7: usize = bg95_pac::dsp::Qdsp6ssPub::PA_ADDR;
/// A7 physical base of `MSS_QDSP6V67SS_CSR` (from `bg95-pac`).
pub const CSR_BASE_A7: usize = bg95_pac::dsp::Qdsp6v67ssCsr::PA_ADDR;
/// DSP virtual base of `MSS_QDSP6V67SS_PUB` (from `bg95-pac`).
pub const PUB_BASE_DSP_VA: usize = bg95_pac::dsp::Qdsp6ssPub::ADDR;
/// DSP virtual base of `MSS_QDSP6V67SS_CSR` (from `bg95-pac`).
pub const CSR_BASE_DSP_VA: usize = bg95_pac::dsp::Qdsp6v67ssCsr::ADDR;

/// Static firmware-referenced CSR offset (`qurt_irq.c:29`, from `bg95-pac`).
pub const CSR_C008: usize = bg95_pac::offsets::dsp::qdsp6v67ss_csr::CSR_C008;

#[derive(Clone, Copy, Debug)]
pub struct Q6Release {
    pub reset_evb: usize,
    pub reset: usize,
    pub ccr: usize,
    pub reset_run: u32,
    pub reset_halt: u32,
}

pub const Q6_LAYOUT_UNVERIFIED: Q6Release = Q6Release {
    reset_evb: 0x0000,
    reset: 0x0010,
    ccr: 0x0048,
    reset_run: 0x0000_0000,
    reset_halt: 0x0000_0003,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Denied,
}

/// Read one 32-bit word from the PUB window.
///
/// # Safety
/// `offset < 0x4040`; may XPU-abort if called from Non-Secure World.
pub unsafe fn pub_read(offset: usize) -> u32 {
    unsafe { ptr::read_volatile((PUB_BASE_A7 + offset) as *const u32) }
}

/// Read one 32-bit word from the CSR window.
///
/// # Safety
/// `offset < 0xD000`; may XPU-abort if called from Non-Secure World.
pub unsafe fn csr_read(offset: usize) -> u32 {
    unsafe { ptr::read_volatile((CSR_BASE_A7 + offset) as *const u32) }
}

/// Write one 32-bit word into the PUB window.
///
/// # Safety
/// Requires Secure World ownership and valid QDSP6SS PUB offset.
pub unsafe fn pub_write(offset: usize, value: u32) {
    unsafe { ptr::write_volatile((PUB_BASE_A7 + offset) as *mut u32, value) }
}

/// Probe Q6SS PUB word at offset 0.
///
/// # Safety
/// May XPU-abort from Non-Secure World.
pub unsafe fn probe_pub_id() -> Result<u32, Error> {
    Ok(unsafe { pub_read(0x0000) })
}

/// Experimental Q6 release using a caller-supplied register layout.
///
/// # Safety
/// Requires Secure World ownership and verified Q6SS reset sequencing.
pub unsafe fn release_q6_experimental(vector: u32, layout: &Q6Release) -> Result<u32, Error> {
    if vector & 0xFFF != 0 {
        return Err(Error::Denied);
    }
    unsafe {
        pub_write(layout.reset, layout.reset_halt);
        pub_write(layout.reset_evb, vector);
        pub_write(layout.ccr, 1);
        pub_write(layout.reset, layout.reset_run);
        Ok(pub_read(0x0000))
    }
}
