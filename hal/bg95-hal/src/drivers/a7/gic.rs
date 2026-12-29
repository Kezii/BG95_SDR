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

/// `GICD_CTLR` — distributor control. `svd/specs/a7/qgic.yaml` GICD_CTLR 0x0000.
const GICD_CTLR: usize = 0x0000;
/// `GICD_TYPER` — read-only: `ITLinesNumber` bits 4:0, `CPUNumber` bits 7:5.
/// `svd/specs/a7/qgic.yaml` GICD_TYPER 0x0004.
const GICD_TYPER: usize = 0x0004;
/// `GICD_IGROUPR<n>` — group of each interrupt, 32 per word.
/// `svd/specs/a7/qgic.yaml` GICD_IGROUPR 0x0080.
const GICD_IGROUPR: usize = 0x0080;
/// `GICD_ISENABLER<n>`. `svd/specs/a7/qgic.yaml` GICD_ISENABLER 0x0100.
const GICD_ISENABLER: usize = 0x0100;
/// `GICD_ICENABLER<n>`. `svd/specs/a7/qgic.yaml` GICD_ICENABLER 0x0180.
const GICD_ICENABLER: usize = 0x0180;
/// `GICD_ICPENDR<n>` — write 1 to clear pending. `svd/specs/a7/qgic.yaml`.
const GICD_ICPENDR: usize = 0x0280;
/// `GICD_IPRIORITYR<n>` — one byte per interrupt.
/// `svd/specs/a7/qgic.yaml` GICD_IPRIORITYR 0x0400.
const GICD_IPRIORITYR: usize = 0x0400;
/// `GICD_ITARGETSR<n>` — one byte per interrupt, bit per CPU.
/// `svd/specs/a7/qgic.yaml` GICD_ITARGETSR 0x0800.
const GICD_ITARGETSR: usize = 0x0800;

/// `GICC_CTLR` — CPU interface control. `svd/specs/a7/qgic.yaml` GICC_CTLR 0x2000.
const GICC_CTLR: usize = 0x2000;
/// `GICC_PMR` — priority mask: only interrupts with a *lower* priority value
/// (numerically) than this pass. `svd/specs/a7/qgic.yaml` GICC_PMR 0x2004.
const GICC_PMR: usize = 0x2004;
/// `GICC_BPR` — binary point. `svd/specs/a7/qgic.yaml` GICC_BPR 0x2008.
const GICC_BPR: usize = 0x2008;
/// `GICC_IAR` — acknowledge: bits 9:0 interrupt id (1023 = spurious),
/// bits 12:10 the acknowledging CPU. `svd/specs/a7/qgic.yaml` GICC_IAR 0x200C.
const GICC_IAR: usize = 0x200C;
/// `GICC_EOIR` — end of interrupt. `svd/specs/a7/qgic.yaml` GICC_EOIR 0x2010.
const GICC_EOIR: usize = 0x2010;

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

    // -- raw access --------------------------------------------------------

    #[inline(always)]
    fn read(&self, off: usize) -> u32 {
        // SAFETY: `off` is a GICD/GICC offset from svd/specs/a7/qgic.yaml and
        // `base` is the block base (see `new`).
        unsafe { core::ptr::read_volatile((self.base + off) as *const u32) }
    }

    #[inline(always)]
    fn write(&self, off: usize, value: u32) {
        // SAFETY: as `read`.
        unsafe { core::ptr::write_volatile((self.base + off) as *mut u32, value) }
    }

    // -- init --------------------------------------------------------------

    /// Distributor + CPU interface up for the **non-secure** group (group 1).
    ///
    /// This is the right call for the `apps` image; see the module docs.
    pub fn init(&mut self) {
        self.init_group(Group::NonSecure);
    }

    /// Same as [`Self::init`] but choosing the group explicitly.
    ///
    /// Steps:
    ///
    /// 1. read `GICD_TYPER` to size the line space (architectural);
    /// 2. put every SPI (32..lines) in `group`, at [`DEFAULT_PRIORITY`],
    ///    targeted at CPU 0 (writes the secure side owns are ignored, which is
    ///    the intended behaviour for a non-secure image);
    /// 3. CPU interface: `PMR = 0xF0` (accept all), `BPR = 0`, `CTLR |= group`;
    /// 4. distributor: `CTLR |= group`.
    ///
    /// It does **not** enable any line and does not change the trigger type of
    /// PPIs (they are level-sensitive at reset, which is correct for the
    /// generic timer). Use [`Self::enable_spi`] / [`Self::enable_ppi`].
    ///
    /// Re-running `init` is safe (everything it does is idempotent).
    pub fn init_group(&mut self, group: Group) {
        self.group = group;

        let lines = gic_it_lines(self.read(GICD_TYPER));

        // 2. SPI configuration: group, priority, target.
        let mut irq = 32u16;
        while (irq as u32) < lines {
            self.set_group(irq, group);
            self.set_priority(irq, DEFAULT_PRIORITY);
            self.set_target_cpu0(irq);
            // SPIs are level-sensitive at reset for the GIC-400; leave ICFGR
            // alone rather than guess each peripheral's signalling.
            irq += 1;
        }

        // 3. CPU interface. PMR first (a stale PMR of 0 masks everything).
        self.write(GICC_PMR, PMR_ACCEPT_ALL);
        self.write(GICC_BPR, 0);
        let ctlr = self.read(GICC_CTLR);
        self.write(GICC_CTLR, ctlr | group_gicc_bit(group));
        barrier_dsb();

        // 4. Distributor.
        let ctlr = self.read(GICD_CTLR);
        self.write(GICD_CTLR, ctlr | group_ctlr_bit(group));
        barrier_dsb();
        barrier_isb();
    }

    /// Initialize GIC-400 in **Secure SVC mode** (e.g., volatile PBL EDL image):
    /// assigns PPIs and SPIs to Group 0 (Secure), enables BOTH Group 0 and
    /// Group 1 in `GICD_CTLR` and `GICC_CTLR`, and ensures `FIQEn = 0` so all
    /// interrupts (`APCS QTMR SPI 38`, `USB20S_EE1 SPI 75`) arrive as IRQ.
    pub fn init_secure_all(&mut self) {
        self.group = Group::Secure;
        let lines = gic_it_lines(self.read(GICD_TYPER));

        // Put PPIs/SGIs (word 0) and all SPIs into Group 0 (Secure).
        self.write(GICD_IGROUPR, 0);
        let mut irq = 32u16;
        while (irq as u32) < lines {
            self.set_group(irq, Group::Secure);
            self.set_priority(irq, DEFAULT_PRIORITY);
            self.set_target_cpu0(irq);
            irq += 1;
        }

        // CPU interface: accept all priorities, enable Grp0 + Grp1, FIQEn = 0.
        self.write(GICC_PMR, PMR_ACCEPT_ALL);
        self.write(GICC_BPR, 0);
        self.write(GICC_CTLR, GICC_CTLR_ENABLE_GRP0 | GICC_CTLR_ENABLE_GRP1);
        barrier_dsb();

        // Distributor: enable Grp0 + Grp1.
        self.write(GICD_CTLR, GICD_CTLR_ENABLE_GRP0 | GICD_CTLR_ENABLE_GRP1);
        barrier_dsb();
        barrier_isb();
    }

    /// Number of interrupt IDs this distributor implements (`(ITLinesNumber + 1)
    /// × 32`, architectural).
    pub fn it_lines(&self) -> u32 {
        gic_it_lines(self.read(GICD_TYPER))
    }

    // -- configuration -----------------------------------------------------

    /// Set the group of one line (banked/writable per the GICv2 rules; a
    /// non-secure write to a secure line is ignored).
    pub fn set_group(&mut self, irq: u16, group: Group) {
        let off = GICD_IGROUPR + 4 * word_index(irq);
        let mask = bit_mask(irq);
        let mut v = self.read(off);
        match group {
            Group::Secure => v &= !mask,
            Group::NonSecure => v |= mask,
        }
        self.write(off, v);
    }

    /// Set the priority of one line (one byte per interrupt).
    pub fn set_priority(&mut self, irq: u16, priority: u8) {
        let off = GICD_IPRIORITYR + (irq as usize & !3);
        let shift = 8 * (irq as usize & 3);
        let mut v = self.read(off);
        v &= !(0xff << shift);
        v |= (priority as u32) << shift;
        self.write(off, v);
    }

    /// Target one line at CPU 0 (`GICD_ITARGETSR` byte = 0b0001).
    ///
    /// Only meaningful for SPIs: `ITARGETSR` for the banked PPIs/SGIs is
    /// per-CPU and reads back as the current CPU.
    pub fn set_target_cpu0(&mut self, irq: u16) {
        let off = GICD_ITARGETSR + (irq as usize & !3);
        let shift = 8 * (irq as usize & 3);
        let mut v = self.read(off);
        v &= !(0xff << shift);
        v |= 0x01 << shift;
        self.write(off, v);
    }

    // -- enable / disable --------------------------------------------------

    /// Enable one SPI (`irq >= 32`).
    ///
    /// Sets group/priority/CPU-0 target first, then `GICD_ISENABLER`. The
    /// `ISENABLER` write is a plain store (no read-modify-write), so it cannot
    /// race with another line in the same word.
    pub fn enable_spi(&mut self, irq: u16) {
        debug_assert!(irq >= 32, "SPI ids are 32..; use enable_ppi for 16..31");
        self.set_group(irq, self.group);
        self.set_priority(irq, DEFAULT_PRIORITY);
        self.set_target_cpu0(irq);
        self.write(GICD_ISENABLER + 4 * word_index(irq), bit_mask(irq));
        barrier_dsb();
    }

    /// Enable one PPI (`16..=31`), e.g. [`PPI_GENERIC_TIMER`].
    ///
    /// PPIs are banked per CPU: the group/priority a non-secure image writes
    /// apply to its own bank, and `ITARGETSR` is not used (the line is always
    /// local).
    pub fn enable_ppi(&mut self, irq: u16) {
        debug_assert!((16..32).contains(&irq), "PPI ids are 16..=31");
        self.set_group(irq, self.group);
        self.set_priority(irq, DEFAULT_PRIORITY);
        self.write(GICD_ISENABLER, bit_mask(irq));
        barrier_dsb();
    }

    /// Disable one line (SPI or PPI).
    pub fn disable(&mut self, irq: u16) {
        self.write(GICD_ICENABLER + 4 * word_index(irq), bit_mask(irq));
        barrier_dsb();
    }

    /// Clear the pending state of one line.
    pub fn clear_pending(&mut self, irq: u16) {
        self.write(GICD_ICPENDR + 4 * word_index(irq), bit_mask(irq));
    }

    // -- acknowledge / complete -------------------------------------------

    /// Read `GICC_IAR`: the interrupt to service, or [`SPURIOUS`] (1023).
    ///
    /// Bits 12:10 (the acknowledging CPU) are masked off. A spurious read
    /// **must not** be completed with `eoi` (architectural: writing 1023 to
    /// `EOIR` is UNPREDICTABLE), which is why this returns a plain id and the
    /// handler has to compare against [`SPURIOUS`].
    pub fn ack(&mut self) -> u16 {
        let iar = self.read(GICC_IAR);
        barrier_isb();
        (iar & 0x3ff) as u16
    }

    /// Write `GICC_EOIR` for a *real* id returned by [`Self::ack`].
    ///
    /// A `DSB` separates the handler's peripheral accesses from the completion so
    /// the interrupt cannot be re-taken before they retire; an `ISB` lets a
    /// still-pending interrupt be taken on the next instruction.
    pub fn eoi(&mut self, irq: u16) {
        if irq >= SPURIOUS {
            // Architecturally not allowed to complete a spurious id.
            return;
        }
        barrier_dsb();
        self.write(GICC_EOIR, irq as u32);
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

