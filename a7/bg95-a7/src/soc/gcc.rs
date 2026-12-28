// Bring-up surface: not every accessor has a caller in rung 1 (the branch
// banks and BCRs beyond the UART vote are documented, not used).
#![allow(dead_code)]

//! GCC (Global Clock Controller, `CLK_CTL`) — branch votes, block reset and
//! the `CLK_OFF` poll.
//!
//! Source of truth: `svd/specs/a7/gcc.yaml` (base `0x0180_0000`, 0x80000
//! register file; the DAL sub-region is `GCC_CLK_CTL_REG +0x0`, reports/17
//! §3.2 #34).
//!
//! **Who owns what.** On this part the RPM owns the clock rates: the stock A7
//! never programs a root divider, it asks the RPM over NPA/NVDE
//! (`reports/17` §6). What a bare-metal A7 *can* do with MMIO is what the
//! boot chain itself does: set a **branch-enable vote bit** in one of the
//! per-EE vote banks and poll the branch's `CLK_OFF` status. Every offset and
//! bit below is one the firmware was observed to touch, per the spec's
//! `evidence:` lines; the ones that are only known from the msm8909
//! IP-family map are marked `[U]`.
//!
//! Nothing here is called unless the caller asks: `main` enables the BLSP1
//! (UART) branch only on the real target (`feature = "sim"` skips it, because
//! the sim has no GCC model).

use super::{read32, rmw32, write32};

/// GCC register-file base, A7 identity view.
pub const BASE: usize = 0x0180_0000;

// --- branch-enable vote banks ---------------------------------------------

/// `GCC_APCS_CLOCK_BRANCH_ENA_VOTE` — the APSS vote bank, i.e. **the one a
/// bare-metal A7 uses**.
/// svd/specs/a7/gcc.yaml offset 0x45004; apps.elf 0x081535D3A votes PRNG_AHB
/// here, SBL1 0x08C5AD30 votes BLSP1 AHB+SLEEP here.
pub const APCS_CLOCK_BRANCH_ENA_VOTE: usize = 0x45004;

/// `GCC_RPM_CLOCK_BRANCH_ENA_VOTE` — the RPM's own vote bank.
/// svd/specs/a7/gcc.yaml offset 0x36004.  Writable from the A7 but it is the
/// RPM's bank; only used to *read* what the RPM voted.
pub const RPM_CLOCK_BRANCH_ENA_VOTE: usize = 0x36004;

/// `GCC_SPARE_CLOCK_BRANCH_ENA_VOTE`, offset 0x00004 (spec: medium confidence,
/// same bit assignment as the APCS bank).
pub const SPARE_CLOCK_BRANCH_ENA_VOTE: usize = 0x00004;

// Branch bits — identical numbering in every `*_CLOCK_BRANCH_ENA_VOTE` bank
// (spec: "same bit assignment as GCC_RPM_CLOCK_BRANCH_ENA_VOTE", every bit
// the firmware sets matches the msm8909 layout).
/// BLSP1 AHB branch (UART/QUP instances hang off it). `[P]` SBL1 0x08C5AD30.
pub const BLSP1_AHB_CLK_ENA: u32 = 1 << 10;
/// BLSP1 sleep branch. `[P]` SBL1 0x08C5AD3C.
pub const BLSP1_SLEEP_CLK_ENA: u32 = 1 << 9;
/// TLMM branch. `[U]` bit position from the msm8909 layout.
pub const TLMM_CLK_ENA: u32 = 1 << 4;
/// TLMM AHB branch. `[U]`.
pub const TLMM_AHB_CLK_ENA: u32 = 1 << 5;
/// PRNG AHB branch. `[P]` apps.elf 0x081535D3A.
pub const PRNG_AHB_CLK_ENA: u32 = 1 << 8;

// --- branch clock control/status ------------------------------------------

/// `GCC_BLSP1_AHB_CBCR`, offset 0x01008 (high confidence: SBL1 polls bit31).
/// Layout: bit0 = CLK_ENABLE, bit31 = CLK_OFF (status, 1 = branch is off).
pub const BLSP1_AHB_CBCR: usize = 0x01008;

/// CBCR `CLK_OFF` status bit (1 = the branch is off). `[P]` SBL1 poll loop.
pub const CBCR_CLK_OFF: u32 = 1 << 31;
/// CBCR `CLK_ENABLE` bit. IP-family layout `[U]` for this part, `[P]` for the
/// sequence SBL1 uses ("read, AND 0xF0008000, OR 1, write").
pub const CBCR_CLK_ENABLE: u32 = 1 << 0;
/// CBCR bits the stock enable sequence clears (force-mem / handshake fields).
/// `[P]` SBL1 0x0860C322: `AND 0xF0008000` before the OR 1.
pub const CBCR_ENABLE_CLEAR_MASK: u32 = 0xF000_8000;

// --- resets ---------------------------------------------------------------

/// `GCC_USB_HS_BCR`, offset 0x41000: bit0 = `BLK_ARES` (hold in reset).
/// `[P]` SBL1 0x8130A454 read-modify-write with bit0.
pub const USB_HS_BCR: usize = 0x41000;
/// `GCC_QUSB2_PHY_BCR`, offset 0x4103C: bit0 = `BLK_ARES`.
/// `[P]` apps.elf 0x081348E8C.
pub const QUSB2_PHY_BCR: usize = 0x4103C;

/// Every `*_BCR` on this part uses bit 0 as the block reset (spec: "BCR bit0
/// is the block reset", corroborated on USB_HS, QUSB2_PHY and RESET_DEBUG).
pub const BCR_BLK_ARES: u32 = 1 << 0;

// --- API ------------------------------------------------------------------

/// Set branch-vote bits in the **APSS** bank (read-modify-write, so the RPM's
/// and SBL1's existing votes are preserved).
///
/// Returns the previous value of the bank.
pub fn vote_enable(bits: u32) -> u32 {
    // SAFETY: GCC is a mapped device page (MMU: 0x0180_0000 is inside the
    // device aperture) and the block is clocked by the boot chain: SBL1 leaves
    // GCC up (reports/17 §6).
    unsafe { rmw32(BASE + APCS_CLOCK_BRANCH_ENA_VOTE, !0, bits) }
}

/// Drop branch-vote bits in the APSS bank.
pub fn vote_disable(bits: u32) -> u32 {
    // SAFETY: as `vote_enable`.
    unsafe { rmw32(BASE + APCS_CLOCK_BRANCH_ENA_VOTE, !bits, 0) }
}

/// Read one of the vote banks (e.g. [`RPM_CLOCK_BRANCH_ENA_VOTE`]).
pub fn vote_read(bank_offset: usize) -> u32 {
    // SAFETY: as `vote_enable`.
    unsafe { read32(BASE + bank_offset) }
}

/// Read a CBCR.
pub fn cbcr_read(offset: usize) -> u32 {
    // SAFETY: as `vote_enable`.
    unsafe { read32(BASE + offset) }
}

/// Is the branch this CBCR describes running (`CLK_OFF == 0`)?
pub fn cbcr_is_on(offset: usize) -> bool {
    cbcr_read(offset) & CBCR_CLK_OFF == 0
}

/// Poll `CLK_OFF` until the branch runs or `spins` is exhausted.
///
/// The stock SBL1 uses an unbounded `cmp/blt` loop; a bounded loop is used
/// here because a stuck branch must not wedge the image.  Returns `true` when
/// the branch came up.
pub fn wait_clk_on(offset: usize, spins: u32) -> bool {
    for _ in 0..spins {
        if cbcr_is_on(offset) {
            return true;
        }
        core::hint::spin_loop();
    }
    cbcr_is_on(offset)
}

/// Enable a branch the IP-family way: read, clear the force-mem/handshake
/// bits, set `CLK_ENABLE`, write, then poll `CLK_OFF`.
///
/// This is exactly the sequence SBL1 uses (`read, AND 0xF0008000, OR 1,
/// write`), so it is `[P]` as a *sequence* even where the individual field
/// meanings are `[U]`.
pub fn cbcr_enable(offset: usize, spins: u32) -> bool {
    // SAFETY: as `vote_enable`.
    unsafe {
        let old = read32(BASE + offset);
        write32(
            BASE + offset,
            (old & CBCR_ENABLE_CLEAR_MASK) | CBCR_CLK_ENABLE,
        );
    }
    wait_clk_on(offset, spins)
}

/// Vote the BLSP1 AHB + SLEEP branches on in the APSS bank and wait for the
/// AHB branch to report running.
///
/// This is the clock side of "make UART4 usable".  It does **not** touch a
/// UART's own registers and it does not change any rate (the RPM owns rates).
///
/// Returns `(vote_bank_before, branch_is_on)`.
pub fn enable_uart4() -> (u32, bool) {
    // The spec names the branch `GCC_BLSP1_AHB_CBCR` ("This is the clock the
    // UART/QUP instances in BLSP1 hang off"), so "enable UART4" == BLSP1 AHB
    // (+ the sleep vote SBL1 also sets).
    let before = vote_enable(BLSP1_AHB_CLK_ENA | BLSP1_SLEEP_CLK_ENA);
    let on = wait_clk_on(BLSP1_AHB_CBCR, 10_000);
    (before, on)
}

/// Assert or release a block reset (`BCR` bit 0).
///
/// `assert_reset == true` holds the block in reset, `false` releases it. The
/// caller must be sure the block is not the one it is running from.
pub fn reset_block(bcr_offset: usize, assert_reset: bool) {
    // SAFETY: as `vote_enable`; the caller guarantees it is legal to reset the
    // block (nothing in `main` calls this).
    unsafe {
        rmw32(
            BASE + bcr_offset,
            !BCR_BLK_ARES,
            if assert_reset { BCR_BLK_ARES } else { 0 },
        )
    };
}
