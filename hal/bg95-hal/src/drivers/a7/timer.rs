//! ARMv7-A architectural generic timer (physical) as an
//! `embassy_time_driver::Driver`.
//!
//! # Why the generic timer and not the QTimer
//!
//! The stock A7 firmware uses the memory-mapped QTimer frame 0 at `0x0B02_1000`
//! (`svd/specs/a7/qtmr.yaml`, proven live through the `DalTimetick` device
//! struct), and the QTimer v1 frame *is* the ARM generic-timer register set
//! memory-mapped. But the **architectural** system-register interface
//! (`CNTFRQ`/`CNTPCT`/`CNTP_CVAL`/`CNTP_CTL`) needs **no MMIO and no SVD at
//! all**, only GIC PPI 30 (`reports/17_rust_embassy_port.md` §7.4: "the cheapest
//! path is the ARMv7 architected generic timer … it needs no MMIO and therefore
//! no SVD: only GIC PPI 30 has to be enabled"), so it is the lower-risk of the
//! two and does not collide with a still-running stock tick.
//!
//! # Which timer?
//!
//! `CNTP*` is the **non-secure physical** timer. `apps` runs non-secure
//! (`ARCHITECTURE.md` §1 keeps TZ), so `CNTP*` is exactly the bank available to
//! it; `CNTPS*` would be the secure one and `CNTHP*` the hypervisor one. The
//! values come from the 19.2 MHz crystal (`CNTFRQ = 19200000`, `[P]` live in
//! `reports/reimpl/01_soc.md` §3.1).
//!
//! # Interrupt plumbing (the binary's job)
//!
//! This module only arms `CNTP_CVAL` and unmasks PPI 30 in the GIC. The IRQ
//! vector entry must call [`A7Timer::on_interrupt`] and complete the interrupt
//! with `Gic::ack`/`Gic::eoi` around it; both are shown in the example below.
//!
//! ```ignore
//! // in the A7 image's IRQ vector:
//! let irq = gic.ack();
//! if irq == bg95_hal::a7::gic::PPI_GENERIC_TIMER {
//!     timer.on_interrupt();
//! }
//! gic.eoi(irq);
//! ```

use core::cell::RefCell;
use core::task::Waker;

use critical_section::Mutex;
use embassy_time_driver::Driver;
use embassy_time_queue_utils::Queue;

use super::gic::{Gic, PPI_GENERIC_TIMER};
use crate::tick;

/// `CNTP_CTL.ENABLE` — `svd/specs/a7/qtmr.yaml` CNTP_CTL field `ENABLE`
/// bitOffset 0 (architectural ARM generic-timer bit assignment).
const CNTP_CTL_ENABLE: u32 = 1 << 0;

/// `CNTP_CTL.IMASK` — `svd/specs/a7/qtmr.yaml` CNTP_CTL field `IMASK`
/// bitOffset 1 (1 = the interrupt is masked, the condition still updates
/// `ISTATUS`).
const CNTP_CTL_IMASK: u32 = 1 << 1;

/// `CNTP_CTL.ISTATUS` — read-only, "condition met".
/// `svd/specs/a7/qtmr.yaml` CNTP_CTL field `ISTATUS` bitOffset 2. Only used for
/// diagnostics.
const CNTP_CTL_ISTATUS: u32 = 1 << 2;

/// The single timer queue this driver owns.
///
/// One queue for the whole core, which is what the embassy docs' "simplest (but
/// suboptimal)" pattern prescribes and what the generic `Queue` API supports
/// (`next_expiration` dequeues every expired waker).
static QUEUE: Mutex<RefCell<Queue>> = Mutex::new(RefCell::new(Queue::new()));

/// ARMv7-A generic timer (physical, non-secure bank) — embassy time driver.
///
/// Zero-sized: the counter and the queue are already global, and `now()` must
/// work before [`Self::init`] (the `Driver` contract forbids failing when the
/// hardware is not initialised yet, and `CNTPCT` free-runs regardless).
#[derive(Debug, Clone, Copy, Default)]
pub struct A7Timer;

impl A7Timer {
    /// The driver value for `embassy_time_driver::time_driver_impl!`.
    pub const fn new() -> Self {
        Self
    }

    /// Unmask PPI 30 and start the timer.
    ///
    /// Order matters: the compare value is parked at `u64::MAX` *before* the
    /// timer is enabled, so enabling cannot take an interrupt for a stale
    /// deadline. After this returns, the first `schedule_wake` arms a real
    /// deadline; until then no timer interrupt can arrive.
    ///
    /// `gic` must already be up ([`Gic::init`]).
    pub fn init(&self, gic: &mut Gic) {
        // Disabled + masked while programming.
        write_cntp_ctl(CNTP_CTL_IMASK);
        // Park the compare far in the future (~30 ka at 19.2 MHz): the
        // condition cannot be met, so no interrupt until we arm one.
        write_cntp_cval(u64::MAX);
        isb();

        gic.enable_ppi(PPI_GENERIC_TIMER);

        // ENABLE = 1, IMASK = 0.
        write_cntp_ctl(CNTP_CTL_ENABLE);
        isb();
    }

    /// `CNTPCT` — the raw free-running 64-bit counter (19.2 MHz).
    pub fn counter(&self) -> u64 {
        read_cntpct()
    }

    /// `CNTFRQ` — the counter frequency the hardware reports.
    ///
    /// Expected `19_200_000`. Read it during bring-up and compare with
    /// [`crate::tick::XO_HZ`]: if they disagree, the conversion in
    /// [`Driver::now`] (which is compiled against the documented 19.2 MHz) is
    /// the thing to fix, not the crystal.
    pub fn counter_hz(&self) -> u32 {
        read_cntfrq()
    }

    /// `CNTP_CTL.ISTATUS` — `true` while `CNTPCT >= CNTP_CVAL`.
    pub fn condition_met(&self) -> bool {
        read_cntp_ctl() & CNTP_CTL_ISTATUS != 0
    }

    /// Drive the compare register to the deadline for embassy tick `at`.
    ///
    /// Always "succeeds" in the sense the embassy docs' `set_alarm` loop cares
    /// about: `CNTP_CVAL` is an absolute compare, so a past value fires
    /// immediately and the handler simply re-arms from the queue.
    ///
    /// `at == u64::MAX` is the queue's "nothing scheduled" value: the compare is
    /// parked at `u64::MAX` (≈30 ka away at 19.2 MHz) instead of being converted,
    /// which is also the state [`A7Timer::init`] leaves it in.
    fn set_alarm(&self, at: u64) {
        let counter = if at == u64::MAX {
            u64::MAX
        } else {
            tick::ticks_to_counter(at)
        };
        write_cntp_cval(counter);
        // The write must be visible before the interrupt is taken.
        isb();
    }

    /// IRQ-handler body: drain every expired waker, then re-arm.
    ///
    /// Call this from the PPI 30 vector entry, with interrupts already masked by
    /// the exception entry. The queue is protected by a critical section, so it
    /// is also safe if the caller has not masked anything.
    pub fn on_interrupt(&self) {
        critical_section::with(|cs| {
            // `next_expiration` wakes everything whose deadline has passed and
            // returns the next deadline (or u64::MAX when the queue is empty).
            let next = QUEUE.borrow(cs).borrow_mut().next_expiration(self.now());
            self.set_alarm(next);
        });
    }
}

impl Driver for A7Timer {
    /// Current time in embassy ticks, computed from `CNTPCT`.
    ///
    /// Monotonic because `CNTPCT` is; it "never overflows" in any relevant
    /// horizon (64 bits at 19.2 MHz is ~30 ka, and the 5/96 scaling makes the
    /// tick value smaller still).
    #[inline]
    fn now(&self) -> u64 {
        tick::counter_to_ticks(read_cntpct())
    }

    fn schedule_wake(&self, at: u64, waker: &Waker) {
        critical_section::with(|cs| {
            let mut queue = QUEUE.borrow(cs).borrow_mut();
            // `true` = the earliest deadline may have moved, so re-arm.
            if queue.schedule_wake(at, waker) {
                // Drains anything already due and yields the next deadline.
                let next = queue.next_expiration(self.now());
                self.set_alarm(next);
            }
        });
    }
}

// ---------------------------------------------------------------------------
// CP15 accesses.
//
// `svd/specs/a7/qtmr.yaml` models the *memory-mapped* mirror of the same
// registers; these are the architectural system-register encodings (ARMv7-A ARM,
// CNTFRQ c14/c0/0, CNTPCT c14 (MRRC opc1=0), CNTP_CTL c14/c2/1,
// CNTP_CVAL c14 (MCRR opc1=2)).
// ---------------------------------------------------------------------------

/// Read `CNTFRQ`.
#[inline]
fn read_cntfrq() -> u32 {
    let v: u32;
    // SAFETY: `mrc` from a PL1-readable CP15 register has no memory operand and
    // cannot fault at PL1 (the image runs at PL1, non-secure: CNTFRQ is
    // readable there).
    unsafe { core::arch::asm!("mrc p15, 0, {0}, c14, c0, 0", out(reg) v, options(nomem, nostack)) };
    v
}

/// Read the 64-bit `CNTPCT` (MRRC is a single, atomic 64-bit read).
#[inline]
fn read_cntpct() -> u64 {
    let lo: u32;
    let hi: u32;
    // SAFETY: as `read_cntfrq`; MRRC c14 with opc1=0 is CNTPCT, always readable
    // from PL1 and free-running (no enable bit).
    unsafe {
        core::arch::asm!("mrrc p15, 0, {0}, {1}, c14", out(reg) lo, out(reg) hi, options(nomem, nostack))
    };
    ((hi as u64) << 32) | (lo as u64)
}

/// Read `CNTP_CTL`.
#[inline]
fn read_cntp_ctl() -> u32 {
    let v: u32;
    // SAFETY: as above (c14/c2/1 = CNTP_CTL).
    unsafe { core::arch::asm!("mrc p15, 0, {0}, c14, c2, 1", out(reg) v, options(nomem, nostack)) };
    v
}

/// Write `CNTP_CTL` (ENABLE/IMASK; ISTATUS is read-only).
#[inline]
fn write_cntp_ctl(v: u32) {
    // SAFETY: as above; the value only carries ENABLE/IMASK.
    unsafe { core::arch::asm!("mcr p15, 0, {0}, c14, c2, 1", in(reg) v, options(nomem, nostack)) };
}

/// Write the 64-bit `CNTP_CVAL`.
#[inline]
fn write_cntp_cval(v: u64) {
    let lo = v as u32;
    let hi = (v >> 32) as u32;
    // SAFETY: as above; MCRR c14 with opc1=2 is CNTP_CVAL (write-only from the
    // driver's point of view).
    unsafe {
        core::arch::asm!("mcrr p15, 2, {0}, {1}, c14", in(reg) lo, in(reg) hi, options(nomem, nostack))
    };
}

/// `ISB SY` — make a just-written system register visible to the pipeline.
#[inline(always)]
fn isb() {
    // SAFETY: barrier instruction, no operands.
    unsafe { core::arch::asm!("isb sy", options(nomem, nostack, preserves_flags)) }
}
