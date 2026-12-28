// Intentionally unused: experimental, `[U]`-layout API that `main` never calls.
#![allow(dead_code)]

// Intentionally unused: this is an experimental, `[U]`-layout API that `main`
// never calls (see the module docs).  Kept compiled so it cannot rot.
#![allow(dead_code)]

//! QDSP6SS (Q6 subsystem) — an **experimental** release helper. Not called.
//!
//! # Why this is experimental
//!
//! The register layout of the block is *not recovered*:
//!
//! * `svd/specs/mss/qdsp6ss_pub.yaml` deliberately publishes **no register
//!   offsets**: "neither DSP image contains a single 0xEC08xxxx access", and
//!   the code that programs the block is the DSP loader in SBL1, which has not
//!   been disassembled for this purpose (reports/17 §9.6);
//! * `svd/specs/mss/qdsp6ss_csr.yaml` carries exactly one referenced offset,
//!   `0xC008`, whose role is unknown.
//!
//! So every offset below that is not 0xC008 is labelled `[U]` and the whole
//! sequence is kept behind [`Q6Release`], which `main` never instantiates.
//!
//! # Why it may not be necessary (and may not be permitted)
//!
//! * The stock boot chain already releases the Q6 (it is the modem DSP: SBL1
//!   loads `qdsp6sw.mbn` and starts it), so a working modem has the Q6 running
//!   before any A7 application code executes;
//! * the A7's access to `0x0400_0000-0x047F_FFFF` (MSS_TOP) was **denied** in
//!   the only measured access to it (`0x0437_F040`, `path_CO` §3.3, modelled
//!   as a deny region by `sim/a7`). An access that is XPU-denied returns an
//!   external abort, not a value;
//! * writing an unknown reset register while the Q6 is running can reset the
//!   modem out from under the RPM's power sequencing.
//!
//! Addresses: A7 physical `0x0408_0000` (PUB, MSS_TOP +0x80000) and
//! `0x0410_0000` (CSR, MSS_TOP +0x100000); the DSP sees the same blocks at
//! `0xEC08_0000` / `0xEC10_0000` (`svd/specs/mss/qdsp6ss_*.yaml`, HWIO table
//! `qdsp6sw.elf @0x803383e8` entries 3 and 4).

use super::{read32, write32};

/// A7 physical base of `MSS_QDSP6V67SS_PUB`.
pub const PUB_BASE_A7: usize = 0x0408_0000;
/// A7 physical base of `MSS_QDSP6V67SS_CSR`.
pub const CSR_BASE_A7: usize = 0x0410_0000;
/// DSP virtual base of the same two blocks (for reference / DSP-side code).
pub const PUB_BASE_DSP_VA: usize = 0xEC08_0000;
pub const CSR_BASE_DSP_VA: usize = 0xEC10_0000;

/// The one CSR offset with a static reference in the firmware
/// (`qurt_irq.c:29`), role unknown.
pub const CSR_C008: usize = 0xC008;

/// Q6SS register offsets, **all `[U]`** except where noted.
///
/// The three values are the QDSP6-family layout that Qualcomm's QDSP6SS
/// blocks use (reset-vector / reset / core-clock-control). They are *not*
/// verified for this part: no image in the repository touches them, and the
/// SVD files that own this block publish no register offsets at all. Treat
/// them as a starting point for a future SBL1 disassembly, not as facts.
#[derive(Clone, Copy, Debug)]
pub struct Q6Release {
    /// `[U]` reset-vector register (boot address of the Q6, 4 KiB granular).
    pub reset_evb: usize,
    /// `[U]` reset control (release/assert the core and the AXI master).
    pub reset: usize,
    /// `[U]` Q6 core clock control.
    pub ccr: usize,
    /// `[U]` value written to `reset` to run the core.
    pub reset_run: u32,
    /// `[U]` value written to `reset` to hold the core.
    pub reset_halt: u32,
}

/// Unverified QDSP6-family defaults (see [`Q6Release`]).
pub const Q6_LAYOUT_UNVERIFIED: Q6Release = Q6Release {
    reset_evb: 0x0000,
    reset: 0x0010,
    ccr: 0x0048,
    // [U] QDSP6-family: bit0 = core reset, bit1 = AXI master reset; 0 releases.
    reset_run: 0x0000_0000,
    reset_halt: 0x0000_0003,
};

/// Result of the (unverified) probe / release.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The PUB read did not return (would be an external abort on hardware).
    Denied,
}

/// One raw read from the PUB window.
///
/// # Safety
/// `offset < 0x4040` (the block's declared size). On the live part this access
/// may be XPU-denied; a denied Device read is an external abort, which this
/// image turns into a printed fault line, not a panic.
pub unsafe fn pub_read(offset: usize) -> u32 {
    // SAFETY: caller contract above; Device memory in the device aperture.
    unsafe { read32(PUB_BASE_A7 + offset) }
}

/// One raw read from the CSR window.
///
/// # Safety
/// `offset < 0xD000`; same denial caveat as [`pub_read`].
pub unsafe fn csr_read(offset: usize) -> u32 {
    // SAFETY: caller contract above.
    unsafe { read32(CSR_BASE_A7 + offset) }
}

/// One raw write into the PUB window.
///
/// # Safety
/// The caller must know what the offset does; see the module docs. `main`
/// never calls this.
pub unsafe fn pub_write(offset: usize, value: u32) {
    // SAFETY: caller contract above.
    unsafe { write32(PUB_BASE_A7 + offset, value) }
}

/// Read the Q6SS PUB identification word at offset 0 (the first word of the
/// block, conventionally an ID/status register).
///
/// # Safety
/// May be XPU-denied on the live part (external abort).
pub unsafe fn probe_pub_id() -> Result<u32, Error> {
    // SAFETY: offset 0 is inside the 0x4040 block window.
    Ok(unsafe { pub_read(0x0000) })
}

/// **Experimental** Q6 release: write the reset vector, then release the core
/// and poll the PUB word at offset 0 back.
///
/// # Safety
///
/// * every offset in `layout` is `[U]` (see [`Q6Release`]);
/// * the stock boot chain has already started the Q6, so this is only
///   meaningful for a from-scratch boot where nothing else does;
/// * a denied access is an external abort and a fatal exception: on the live
///   part the A7 was measured to be denied at `0x0437_F040`, so a caller must
///   expect the fault path, not a return;
/// * never call this with the modem running under the RPM's sequencing.
///
/// `vector` must be 4 KiB aligned (the low 12 bits of the register are the
/// vector select on the family layout).
pub unsafe fn release_q6_experimental(vector: u32, layout: &Q6Release) -> Result<u32, Error> {
    if vector & 0xFFF != 0 {
        return Err(Error::Denied);
    }
    // SAFETY: the caller accepted the unverified layout contract above.
    unsafe {
        pub_write(layout.reset, layout.reset_halt);
        pub_write(layout.reset_evb, vector);
        pub_write(layout.ccr, 1);
        pub_write(layout.reset, layout.reset_run);
        Ok(pub_read(0x0000))
    }
}
