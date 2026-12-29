//! GCC (Global Clock Controller, `CLK_CTL`) — branch votes, block reset and
//! the `CLK_OFF` poll, built on [`bg95_pac::a7::Gcc`].
//!
//! Source of truth: `svd/specs/a7/gcc.yaml` (base `0x0180_0000`).

use core::ptr;

use bg95_pac::a7::{gcc, Gcc};
use bg95_pac::offsets::a7::gcc as reg;

/// GCC register-file base, A7 identity view (from `bg95-pac`).
pub const BASE: usize = Gcc::ADDR;

// --- branch-enable vote banks ---------------------------------------------

pub const APCS_CLOCK_BRANCH_ENA_VOTE: usize = reg::GCC_APCS_CLOCK_BRANCH_ENA_VOTE;
pub const RPM_CLOCK_BRANCH_ENA_VOTE: usize = reg::GCC_RPM_CLOCK_BRANCH_ENA_VOTE;
pub const SPARE_CLOCK_BRANCH_ENA_VOTE: usize = reg::GCC_SPARE_CLOCK_BRANCH_ENA_VOTE;

// Branch bits — identical numbering in every `*_CLOCK_BRANCH_ENA_VOTE` bank.
/// BLSP1 AHB branch (UART/QUP instances hang off it). `[P]` SBL1 0x08C5AD30.
pub const BLSP1_AHB_CLK_ENA: u32 = 1 << 10;
/// BLSP1 sleep branch. `[P]` SBL1 0x08C5AD3C.
pub const BLSP1_SLEEP_CLK_ENA: u32 = 1 << 9;
/// TLMM branch. `[U]` msm8909 IP-family layout.
pub const TLMM_CLK_ENA: u32 = 1 << 4;
/// TLMM AHB branch. `[U]`.
pub const TLMM_AHB_CLK_ENA: u32 = 1 << 5;
/// RPM_MSG_RAM AHB branch. `[P]` apps.elf.
pub const MSG_RAM_AHB_CLK_ENA: u32 = 1 << 6;
/// PRNG AHB branch. `[P]` apps.elf 0x081535D3A.
pub const PRNG_AHB_CLK_ENA: u32 = 1 << 8;

// --- branch clock control/status ------------------------------------------

pub const BLSP1_AHB_CBCR: usize = reg::GCC_BLSP1_AHB_CBCR;
pub const CBCR_CLK_OFF: u32 = 1 << 31;
pub const CBCR_CLK_ENABLE: u32 = 1 << 0;
pub const CBCR_ENABLE_CLEAR_MASK: u32 = 0xF000_8000;

// --- resets ---------------------------------------------------------------

pub const USB_HS_BCR: usize = reg::GCC_USB_HS_BCR;
pub const QUSB2_PHY_BCR: usize = reg::GCC_QUSB2_PHY_BCR;
pub const BCR_BLK_ARES: u32 = 1 << 0;

#[inline]
pub(crate) fn regs() -> &'static gcc::RegisterBlock {
    // SAFETY: GCC is identity-mapped Device memory on A7 (`0x0180_0000`).
    unsafe { &*Gcc::PTR }
}

/// Set branch-vote bits in the **APSS** bank (`GCC_APCS_CLOCK_BRANCH_ENA_VOTE`),
/// returning the previous value of the bank.
pub fn vote_enable(bits: u32) -> u32 {
    let mut prev = 0;
    regs().gcc_apcs_clock_branch_ena_vote().modify(|r, w| {
        prev = r.bits();
        // SAFETY: preserving existing votes and setting caller-requested bits.
        unsafe { w.bits(prev | bits) }
    });
    prev
}

/// Drop branch-vote bits in the APSS bank, returning the previous value.
pub fn vote_disable(bits: u32) -> u32 {
    let mut prev = 0;
    regs().gcc_apcs_clock_branch_ena_vote().modify(|r, w| {
        prev = r.bits();
        // SAFETY: clearing only caller-requested bits.
        unsafe { w.bits(prev & !bits) }
    });
    prev
}

/// Read one of the vote banks (e.g. [`RPM_CLOCK_BRANCH_ENA_VOTE`]).
pub fn vote_read(bank_offset: usize) -> u32 {
    // SAFETY: caller supplies a valid GCC vote-bank offset inside Device memory.
    unsafe { ptr::read_volatile((BASE + bank_offset) as *const u32) }
}

/// Read a CBCR at `offset`.
pub fn cbcr_read(offset: usize) -> u32 {
    // SAFETY: GCC is identity-mapped Device memory.
    unsafe { ptr::read_volatile((BASE + offset) as *const u32) }
}

/// Is the branch this CBCR describes running (`CLK_OFF == 0`)?
pub fn cbcr_is_on(offset: usize) -> bool {
    cbcr_read(offset) & CBCR_CLK_OFF == 0
}

/// Poll `CLK_OFF` until the branch runs or `spins` is exhausted.
pub fn wait_clk_on(offset: usize, spins: u32) -> bool {
    for _ in 0..spins {
        if cbcr_is_on(offset) {
            return true;
        }
        core::hint::spin_loop();
    }
    cbcr_is_on(offset)
}

/// Enable a branch using the proven SBL1 sequence (`(old & 0xF0008000) | 1`) and
/// poll `CLK_OFF`.
pub fn cbcr_enable(offset: usize, spins: u32) -> bool {
    unsafe {
        let p = (BASE + offset) as *mut u32;
        let old = ptr::read_volatile(p);
        ptr::write_volatile(p, (old & CBCR_ENABLE_CLEAR_MASK) | CBCR_CLK_ENABLE);
    }
    wait_clk_on(offset, spins)
}

/// Vote the BLSP1 AHB + SLEEP branches on in the APSS bank and wait for
/// `GCC_BLSP1_AHB_CBCR` to report running.
pub fn enable_uart4() -> (u32, bool) {
    let before = vote_enable(BLSP1_AHB_CLK_ENA | BLSP1_SLEEP_CLK_ENA);
    let mut on = false;
    for _ in 0..10_000u32 {
        if (regs().gcc_blsp1_ahb_cbcr().read().bits() & CBCR_CLK_OFF) == 0 {
            on = true;
            break;
        }
        core::hint::spin_loop();
    }
    (before, on)
}

/// Assert or release a block reset (`BCR` bit 0).
pub fn reset_block(bcr_offset: usize, assert_reset: bool) {
    unsafe {
        let p = (BASE + bcr_offset) as *mut u32;
        let old = ptr::read_volatile(p);
        let new = if assert_reset {
            old | BCR_BLK_ARES
        } else {
            old & !BCR_BLK_ARES
        };
        ptr::write_volatile(p, new);
    }
}
