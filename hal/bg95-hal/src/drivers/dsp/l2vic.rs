//! QDSP6SS L2VIC — the Hexagon's own interrupt aggregator, in front of the GIC.
//!
//! Base `0xEC11_0000` (PA `0x0411_0000`), 4 KiB, 1024 sources into 8 outputs
//! (`reports/reimpl/01_soc.md` §3.2 item 2; `svd/specs/mss/l2vic.yaml`).
//!
//! # Read this before using `enable`/`ack`/`eoi`
//!
//! **The L2VIC register layout is not recovered.** That is stated twice in the
//! evidence: `reports/17_rust_embassy_port.md` §4.3 ("the L2VIC register layout
//! is **not** recovered") and §9 ("L2VIC layout unknown"), and the block's SVD
//! publishes only what the image actually addresses:
//!
//! | offset | access | what is proven |
//! |---|---|---|
//! | `0x180` | rw | referenced once by QuRT init, role unknown |
//! | `0x400` | w | written with a thread/context field on every QuRT context switch |
//! | `0x480` | w | written with a resource/channel id to wake/arm an entity |
//! | `0x500` | r | status word read back after the two writes; bits unknown |
//!
//! There is **no recovered enable-mask register, no ack register and no clear
//! register**, and the mapping from an L2VIC *source* to a *Q6 interrupt line*
//! (the `EVB`/`IMASK` pair that several sources share) is not recovered either.
//! Writing a plausible-looking value into a "guessed" offset on an interrupt
//! controller is exactly how a bring-up gets an interrupt storm or a silent
//! deadlock, so this driver **does not guess**:
//!
//! * [`L2Vic::enable`] records the request in a software shadow and does **no
//!   MMIO**. It is bookkeeping for the day the layout lands, not a hardware
//!   action.
//! * [`L2Vic::ack`] always returns [`L2VIC_NO_SOURCE`]; there is no status
//!   register to read.
//! * [`L2Vic::eoi`] does nothing.
//!
//! The three proven offsets are exposed as raw accessors
//! ([`L2Vic::write_dispatch`], [`L2Vic::write_wake`], [`L2Vic::status`]) so a
//! future session can drive them without another HAL change, and the frozen
//! name [`L2Vic`] stays in place for when a hardware session replaces the
//! bodies.
//!
//! Consequence for the rest of the crate: [`crate::dsp::timer`] runs **polled**,
//! not interrupt-driven.

use crate::bits::{bit_mask, word_index};

/// Default DSP virtual base of `QDSP6SS_L2VIC` (from `bg95-pac`).
pub const DEFAULT_VA_BASE: usize = bg95_pac::dsp::Qdsp6ssL2vic::ADDR;
/// Default DSP physical base of `QDSP6SS_L2VIC` (from `bg95-pac`).
pub const DEFAULT_PA_BASE: usize = bg95_pac::dsp::Qdsp6ssL2vic::PA_ADDR;

/// Value returned by [`L2Vic::ack`] when nothing can be acknowledged.
///
/// There is no architectural "spurious" value for this block in our evidence, so
/// this is a private sentinel chosen outside the 1024-source space rather than
/// an imitated hardware constant.
pub const L2VIC_NO_SOURCE: u16 = 0xFFFF;

/// Highest source number the block accepts (1024 sources, `reports/reimpl/
/// 01_soc.md` §3.2).
pub const L2VIC_MAX_SOURCES: u16 = 1024;

/// QDSP6SS L2VIC, addressed by its 4 KiB block base.
#[derive(Debug, Clone, Copy)]
pub struct L2Vic {
    base: usize,
    /// Software shadow of the requested sources: 1024 bits in 32 words.
    ///
    /// No hardware register backs this yet — see the module docs. 128 bytes, which
    /// we can afford on the DSP's stack or in `.bss`.
    enabled: [u32; 32],
}

impl L2Vic {
    /// Wrap the block base (`0xEC11_0000` with the MMU on, `0x0411_0000` with
    /// the MMU off).
    ///
    /// # Safety contract (not `unsafe`: no MMIO happens here)
    ///
    /// `base` must be the L2VIC page the calling core can reach; the accessors
    /// then do volatile 32-bit accesses at `base + offset` with the offsets in
    /// `svd/specs/mss/l2vic.yaml`.
    pub const fn new(base: usize) -> Self {
        Self {
            base,
            enabled: [0u32; 32],
        }
    }

    /// The base this instance was built with.
    pub const fn base(&self) -> usize {
        self.base
    }

    // -- typed PAC register view -------------------------------------------

    #[inline(always)]
    fn regs(&self) -> &bg95_pac::dsp::qdsp6ss_l2vic::RegisterBlock {
        // SAFETY: `self.base` is `Qdsp6ssL2vic::ADDR` (VA) or `Qdsp6ssL2vic::PA_ADDR` (PA).
        unsafe { &*(self.base as *const bg95_pac::dsp::qdsp6ss_l2vic::RegisterBlock) }
    }

    // -- contract API ------------------------------------------------------

    /// Read the block once so a bring-up log can show it answers.
    pub fn init(&mut self) {
        let _ = self.probes();
    }

    /// The two readable words this block is known to have, for a bring-up log:
    /// `(L2VIC_180, L2VIC_STATUS_500)`. No MMIO write.
    pub fn probes(&mut self) -> (u32, u32) {
        let r = self.regs();
        (r.l2vic_180().read().bits(), r.l2vic_status_500().read().bits())
    }

    /// Record that source `src` should be enabled.
    ///
    /// **Performs no MMIO** (the enable register offset is not recovered). The
    /// request is kept in a software shadow and can be read back with
    /// [`Self::is_enabled`]; no interrupt can arrive as a result of this call.
    pub fn enable(&mut self, src: u16) {
        if src >= L2VIC_MAX_SOURCES {
            return;
        }
        let w = word_index(src);
        self.enabled[w] |= bit_mask(src);
    }

    /// Drop a source from the software shadow (no MMIO, see [`Self::enable`]).
    pub fn disable(&mut self, src: u16) {
        if src >= L2VIC_MAX_SOURCES {
            return;
        }
        let w = word_index(src);
        self.enabled[w] &= !bit_mask(src);
    }

    /// Whether [`Self::enable`] recorded `src` (software shadow only).
    pub fn is_enabled(&self, src: u16) -> bool {
        if src >= L2VIC_MAX_SOURCES {
            return false;
        }
        self.enabled[word_index(src)] & bit_mask(src) != 0
    }

    /// Acknowledge the highest-priority pending source.
    ///
    /// Returns [`L2VIC_NO_SOURCE`]: the acknowledge register is not recovered.
    /// A caller must treat that value as "no interrupt" and must not complete it
    /// with [`Self::eoi`].
    pub fn ack(&mut self) -> u16 {
        L2VIC_NO_SOURCE
    }

    /// Complete the interrupt for `src`.
    ///
    /// **Does nothing**: neither the clear register nor the source→Q6 line
    /// mapping is recovered (see the module docs).
    pub fn eoi(&mut self, src: u16) {
        let _ = src;
    }

    // -- proven raw accesses ----------------------------------------------

    /// Write the `0x400` dispatch/context word.
    pub fn write_dispatch(&mut self, value: u32) {
        self.regs()
            .l2vic_dispatch_400()
            .write(|w| unsafe { w.bits(value) });
    }

    /// Write the `0x480` wake/arm word.
    pub fn write_wake(&mut self, value: u32) {
        self.regs()
            .l2vic_wake_480()
            .write(|w| unsafe { w.bits(value) });
    }

    /// Read the `0x500` status word.
    pub fn status(&mut self) -> u32 {
        self.regs().l2vic_status_500().read().bits()
    }

    /// Read the unknown-role `0x180` word.
    pub fn boot_word(&mut self) -> u32 {
        self.regs().l2vic_180().read().bits()
    }
}

// No `#[cfg(test)]` module: this file is `#[cfg(target_arch = "hexagon")]`, so a
// host `cargo test` never compiles it. The pure index arithmetic it uses
// (`crate::bits`) is unit-tested on the host instead.
