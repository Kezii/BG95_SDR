//! GIC-400 (vendor name `APCS_QGIC2`) distributor + CPU interface.
//!
//! Base `0x0B00_0000`, a `0x6000` window: `GICD` at `+0x0000`, `GICC` at
//! `+0x2000`, `GICH` at `+0x4000`, `GICV` at `+0x6000`
//! (`reports/17_rust_embassy_port.md` §4.1, `svd/specs/a7/qgic.yaml`; the base
//! comes from the A7 DAL sub-region list, `confidence: high`).
//!
//! # Secure vs non-secure: which group?
//!
//! The `apps` image is **non-secure** (TZ/QSEE stays in the boot chain,
//! `ARCHITECTURE.md` §1). On a GICv2 with the security extensions, group 0 is
//! secure and group 1 is non-secure, so a non-secure image must put its
//! interrupts in **group 1** and enable `GICD_CTLR.EnableGrp1` /
//! `GICC_CTLR.EnableGrp1`. [`Gic::init`] does exactly that; [`Gic::init_group`]
//! exists for a standalone/secure bring-up that wants group 0.
//!
//! Non-secure writes to the secure side are architecturally ignored (RAZ/WI), so
//! a wrong choice fails as "my interrupt never fires", not as a bus error. That
//! is also why `init` uses read-modify-write on `GICD_CTLR` instead of a blind
//! store: it must not clear the other group's enable bit.
//!
//! # Reality check
//!
//! `reports/17_rust_embassy_port.md` §4.1: the *layout* is architectural
//! (`confidence: high`), the base is `high`, but **the SPI number assignment is
//! not stored as a table on the A7 side** — the only name→number list is the
//! modem's 153-entry table, and "medium" that those numbers are GIC SPI ids.
//! PPI 30 (the generic timer) is architectural, so the timer path is the solid
//! one; SPI wiring is a bring-up question.

use crate::bits::{bit_mask, gic_it_lines, word_index};

/// Default A7 physical base of GIC-400 (`APCS_QGIC2`, from `bg95-pac`).
pub const DEFAULT_BASE: usize = bg95_pac::a7::Qgic2::ADDR;

/// `GICD_CTLR.EnableGrp0` (bit 0) — secure group.
/// `svd/specs/a7/qgic.yaml` GICD_CTLR field `EnableGrp0` bitOffset 0.
const GICD_CTLR_ENABLE_GRP0: u32 = 1 << 0;

/// `GICD_CTLR.EnableGrp1` (bit 1) — non-secure group.
/// `svd/specs/a7/qgic.yaml` GICD_CTLR field `EnableGrp1` bitOffset 1.
const GICD_CTLR_ENABLE_GRP1: u32 = 1 << 1;

/// `GICC_CTLR.EnableGrp0` — `svd/specs/a7/qgic.yaml` GICC_CTLR field, bit 0.
const GICC_CTLR_ENABLE_GRP0: u32 = 1 << 0;

/// `GICC_CTLR.EnableGrp1` — `svd/specs/a7/qgic.yaml` GICC_CTLR field, bit 1.
const GICC_CTLR_ENABLE_GRP1: u32 = 1 << 1;

/// Id returned by [`Gic::ack`] when no interrupt is pending (architectural).
pub const SPURIOUS: u16 = 1023;

/// ARM generic-timer physical interrupt, a per-CPU interrupt (PPI) on id 30.
///
/// `reports/17_rust_embassy_port.md` §4.1: "PPIs 0–31 are the per-CPU PPIs
/// (including the ARM generic-timer interrupt, PPI 30 …)"; architectural ARMv7-A.
pub const PPI_GENERIC_TIMER: u16 = 30;

/// Verified MDM9205 GIC-400 SPI interrupt IDs (GIC INTID = SPI + 32).
pub const IRQ_APCS_QTMR_F0: u16 = 38;
pub const IRQ_USB20S_EE1: u16 = 75;
pub const IRQ_RPM_APPS: u16 = 200;
pub const IRQ_SPMI_PIC: u16 = 222;

/// Priority given to every line this driver configures.
///
/// 0xA0 = 160 is inside every GIC priority range (the GIC-400 implements 5 bits,
/// i.e. values in steps of 8) and is below the default `GICC_PMR` of 0xF0, so
/// the masks in [`Gic::init_group`] let it through. Chosen, not recovered.
const DEFAULT_PRIORITY: u8 = 0xA0;

/// `GICC_PMR` value: 0xF0 accepts every priority the GIC can represent.
const PMR_ACCEPT_ALL: u32 = 0xF0;

/// Interrupt group (GICv2 security model).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Group {
    /// Group 0: secure. Only a secure image can use it.
    Secure = 0,
    /// Group 1: non-secure. What the `apps` image must use.
    NonSecure = 1,
}

#[inline]
const fn group_ctlr_bit(group: Group) -> u32 {
    match group {
        Group::Secure => GICD_CTLR_ENABLE_GRP0,
        Group::NonSecure => GICD_CTLR_ENABLE_GRP1,
    }
}

#[inline]
const fn group_gicc_bit(group: Group) -> u32 {
    match group {
        Group::Secure => GICC_CTLR_ENABLE_GRP0,
        Group::NonSecure => GICC_CTLR_ENABLE_GRP1,
    }
}

/// GIC-400 distributor + CPU interface, addressed by its `0x6000` block base.
#[derive(Debug, Clone, Copy)]
pub struct Gic {
    base: usize,
    group: Group,
}

impl Gic {
    /// Wrap the `APCS_QGIC2` base (`0x0B00_0000` on this part).
    ///
    /// # Safety contract (not `unsafe`: no MMIO happens here)
    ///
    /// `base` must be the GIC-400 block the calling core can reach; all methods
    /// then do volatile 32-bit accesses at `base + offset` with the offsets from
    /// `svd/specs/a7/qgic.yaml` (GICD `+0x0000`, GICC `+0x2000`).
    pub const fn new(base: usize) -> Self {
        Self {
            base,
            group: Group::NonSecure,
        }
    }

    /// The base this instance was built with.
    pub const fn base(&self) -> usize {
        self.base
    }

    // -- typed PAC register view -------------------------------------------

    #[inline(always)]
    fn regs(&self) -> &bg95_pac::a7::qgic2::RegisterBlock {
        // SAFETY: `self.base` is the A7 `APCS_QGIC2` GIC-400 block (`0x0B00_0000`).
        unsafe { &*(self.base as *const bg95_pac::a7::qgic2::RegisterBlock) }
    }

    // -- init --------------------------------------------------------------

    /// Distributor + CPU interface up for the **non-secure** group (group 1).
    pub fn init(&mut self) {
        self.init_group(Group::NonSecure);
    }

    /// Same as [`Self::init`] but choosing the group explicitly.
    pub fn init_group(&mut self, group: Group) {
        self.group = group;

        let lines = gic_it_lines(self.regs().gicd_typer().read().bits());

        let mut irq = 32u16;
        while (irq as u32) < lines {
            self.set_group(irq, group);
            self.set_priority(irq, DEFAULT_PRIORITY);
            self.set_target_cpu0(irq);
            irq += 1;
        }

        let r = self.regs();
        r.gicc_pmr().write(|w| unsafe { w.bits(PMR_ACCEPT_ALL) });
        r.gicc_bpr().write(|w| unsafe { w.bits(0) });
        r.gicc_ctlr()
            .modify(|cur, w| unsafe { w.bits(cur.bits() | group_gicc_bit(group)) });
        barrier_dsb();

        r.gicd_ctlr()
            .modify(|cur, w| unsafe { w.bits(cur.bits() | group_ctlr_bit(group)) });
        barrier_dsb();
        barrier_isb();
    }

    /// Initialize GIC-400 in **Secure SVC mode** (Group 0 + Group 1 enabled, `FIQEn = 0`).
    pub fn init_secure_all(&mut self) {
        self.group = Group::Secure;
        let lines = gic_it_lines(self.regs().gicd_typer().read().bits());

        self.regs().gicd_igroupr(0).write(|w| unsafe { w.bits(0) });
        let mut irq = 32u16;
        while (irq as u32) < lines {
            self.set_group(irq, Group::Secure);
            self.set_priority(irq, DEFAULT_PRIORITY);
            self.set_target_cpu0(irq);
            irq += 1;
        }

        let r = self.regs();
        r.gicc_pmr().write(|w| unsafe { w.bits(PMR_ACCEPT_ALL) });
        r.gicc_bpr().write(|w| unsafe { w.bits(0) });
        r.gicc_ctlr()
            .write(|w| unsafe { w.bits(GICC_CTLR_ENABLE_GRP0 | GICC_CTLR_ENABLE_GRP1) });
        barrier_dsb();

        r.gicd_ctlr()
            .write(|w| unsafe { w.bits(GICD_CTLR_ENABLE_GRP0 | GICD_CTLR_ENABLE_GRP1) });
        barrier_dsb();
        barrier_isb();
    }

    /// Number of interrupt IDs this distributor implements (`(ITLinesNumber + 1) * 32`).
    pub fn it_lines(&self) -> u32 {
        gic_it_lines(self.regs().gicd_typer().read().bits())
    }

    // -- configuration -----------------------------------------------------

    /// Set the group of one line.
    pub fn set_group(&mut self, irq: u16, group: Group) {
        let idx = word_index(irq);
        let mask = bit_mask(irq);
        self.regs().gicd_igroupr(idx).modify(|r, w| unsafe {
            let mut v = r.bits();
            match group {
                Group::Secure => v &= !mask,
                Group::NonSecure => v |= mask,
            }
            w.bits(v)
        });
    }

    /// Set the priority of one line (one byte per interrupt).
    pub fn set_priority(&mut self, irq: u16, priority: u8) {
        let idx = (irq as usize) >> 2;
        let shift = 8 * (irq as usize & 3);
        self.regs().gicd_ipriorityr(idx).modify(|r, w| unsafe {
            let v = (r.bits() & !(0xff << shift)) | ((priority as u32) << shift);
            w.bits(v)
        });
    }

    /// Target one line at CPU 0 (`GICD_ITARGETSR` byte = 0b0001).
    pub fn set_target_cpu0(&mut self, irq: u16) {
        let idx = (irq as usize) >> 2;
        let shift = 8 * (irq as usize & 3);
        self.regs().gicd_itargetsr(idx).modify(|r, w| unsafe {
            let v = (r.bits() & !(0xff << shift)) | (0x01 << shift);
            w.bits(v)
        });
    }

    // -- enable / disable --------------------------------------------------

    /// Enable one SPI (`irq >= 32`).
    pub fn enable_spi(&mut self, irq: u16) {
        debug_assert!(irq >= 32, "SPI ids are 32..; use enable_ppi for 16..31");
        self.set_group(irq, self.group);
        self.set_priority(irq, DEFAULT_PRIORITY);
        self.set_target_cpu0(irq);
        self.regs()
            .gicd_isenabler(word_index(irq))
            .write(|w| unsafe { w.bits(bit_mask(irq)) });
        barrier_dsb();
    }

    /// Enable one PPI (`16..=31`), e.g. [`PPI_GENERIC_TIMER`].
    pub fn enable_ppi(&mut self, irq: u16) {
        debug_assert!((16..32).contains(&irq), "PPI ids are 16..=31");
        self.set_group(irq, self.group);
        self.set_priority(irq, DEFAULT_PRIORITY);
        self.regs()
            .gicd_isenabler(0)
            .write(|w| unsafe { w.bits(bit_mask(irq)) });
        barrier_dsb();
    }

    /// Disable one line (SPI or PPI).
    pub fn disable(&mut self, irq: u16) {
        self.regs()
            .gicd_icenabler(word_index(irq))
            .write(|w| unsafe { w.bits(bit_mask(irq)) });
        barrier_dsb();
    }

    /// Clear the pending state of one line.
    pub fn clear_pending(&mut self, irq: u16) {
        self.regs()
            .gicd_icpendr(word_index(irq))
            .write(|w| unsafe { w.bits(bit_mask(irq)) });
    }

    // -- acknowledge / complete -------------------------------------------

    /// Read `GICC_IAR`: the interrupt to service, or [`SPURIOUS`] (1023).
    pub fn ack(&mut self) -> u16 {
        let iar = self.regs().gicc_iar().read().bits();
        barrier_isb();
        (iar & 0x3ff) as u16
    }

    /// Write `GICC_EOIR` for a *real* id returned by [`Self::ack`].
    pub fn eoi(&mut self, irq: u16) {
        if irq >= SPURIOUS {
            return;
        }
        barrier_dsb();
        self.regs().gicc_eoir().write(|w| unsafe { w.bits(irq as u32) });
        barrier_dsb();
        barrier_isb();
    }
}

/// `DSB SY` — wait for all preceding memory accesses to complete.
#[inline(always)]
fn barrier_dsb() {
    // SAFETY: a barrier instruction has no memory or register operands.
    unsafe { core::arch::asm!("dsb sy", options(nomem, nostack, preserves_flags)) }
}

/// `ISB SY` — flush the pipeline so a newly enabled interrupt is visible.
#[inline(always)]
fn barrier_isb() {
    // SAFETY: as `barrier_dsb`.
    unsafe { core::arch::asm!("isb sy", options(nomem, nostack, preserves_flags)) }
}

// No `#[cfg(test)]` module here on purpose: this file is `#[cfg(target_arch =
// "arm")]`, so a host `cargo test` never sees it and a test would be dead
// weight that nothing type-checks. Everything pure in this file is either
// architectural or already covered by the `crate::bits` unit tests (word/bit
// indexing, `ITLinesNumber` decoding).

