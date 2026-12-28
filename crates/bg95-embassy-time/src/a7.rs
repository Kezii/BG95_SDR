//! ARMv7-A architectural physical generic timer (`CNTP*`, PPI 30) Embassy driver.

use core::cell::RefCell;
use core::task::Waker;

use critical_section::Mutex;
use embassy_time_driver::Driver;
use embassy_time_queue_utils::Queue;

use crate::tick;

/// Architectural ARM generic-timer physical interrupt (GIC PPI 30).
pub const PPI_GENERIC_TIMER: u16 = 30;

const CNTP_CTL_ENABLE: u32 = 1 << 0;
const CNTP_CTL_IMASK: u32 = 1 << 1;
const CNTP_CTL_ISTATUS: u32 = 1 << 2;

static QUEUE: Mutex<RefCell<Queue>> = Mutex::new(RefCell::new(Queue::new()));

/// ARMv7-A CP15 non-secure physical generic timer (`CNTP*`).
#[derive(Debug, Clone, Copy, Default)]
pub struct A7Timer;

impl A7Timer {
    /// Construct the zero-sized CP15 timer driver.
    pub const fn new() -> Self {
        Self
    }

    /// Park compare, unmask PPI 30 via the supplied callback, and enable CNTP.
    pub fn init_with_enable_ppi<F: FnOnce(u16)>(&self, enable_ppi: F) {
        write_cntp_ctl(CNTP_CTL_IMASK);
        write_cntp_cval(u64::MAX);
        isb();
        enable_ppi(PPI_GENERIC_TIMER);
        write_cntp_ctl(CNTP_CTL_ENABLE);
        isb();
    }

    /// Raw 64-bit `CNTPCT` (19.2 MHz).
    pub fn counter(&self) -> u64 {
        read_cntpct()
    }

    /// `CNTFRQ` frequency register (expected `19_200_000`).
    pub fn counter_hz(&self) -> u32 {
        read_cntfrq()
    }

    /// `CNTP_CTL.ISTATUS`.
    pub fn condition_met(&self) -> bool {
        read_cntp_ctl() & CNTP_CTL_ISTATUS != 0
    }

    fn set_alarm(&self, at: u64) {
        let counter = if at == u64::MAX {
            u64::MAX
        } else {
            tick::ticks_to_counter(at)
        };
        write_cntp_cval(counter);
        isb();
    }

    /// Drain expired wakers and re-arm `CNTP_CVAL` from the PPI 30 handler.
    pub fn on_interrupt(&self) {
        critical_section::with(|cs| {
            let next = QUEUE.borrow(cs).borrow_mut().next_expiration(self.now());
            self.set_alarm(next);
        });
    }
}

impl Driver for A7Timer {
    #[inline]
    fn now(&self) -> u64 {
        tick::counter_to_ticks(read_cntpct())
    }

    fn schedule_wake(&self, at: u64, waker: &Waker) {
        critical_section::with(|cs| {
            let mut queue = QUEUE.borrow(cs).borrow_mut();
            if queue.schedule_wake(at, waker) {
                let next = queue.next_expiration(self.now());
                self.set_alarm(next);
            }
        });
    }
}

#[inline]
fn read_cntfrq() -> u32 {
    let v: u32;
    // SAFETY: CP15 CNTFRQ read at PL1 has no memory operand.
    unsafe { core::arch::asm!("mrc p15, 0, {0}, c14, c0, 0", out(reg) v, options(nomem, nostack)) };
    v
}

#[inline]
fn read_cntpct() -> u64 {
    let lo: u32;
    let hi: u32;
    // SAFETY: CP15 CNTPCT atomic 64-bit read at PL1.
    unsafe {
        core::arch::asm!("mrrc p15, 0, {0}, {1}, c14", out(reg) lo, out(reg) hi, options(nomem, nostack))
    };
    ((hi as u64) << 32) | (lo as u64)
}

#[inline]
fn read_cntp_ctl() -> u32 {
    let v: u32;
    // SAFETY: CP15 CNTP_CTL read at PL1.
    unsafe { core::arch::asm!("mrc p15, 0, {0}, c14, c2, 1", out(reg) v, options(nomem, nostack)) };
    v
}

#[inline]
fn write_cntp_ctl(v: u32) {
    // SAFETY: CP15 CNTP_CTL write at PL1.
    unsafe { core::arch::asm!("mcr p15, 0, {0}, c14, c2, 1", in(reg) v, options(nomem, nostack)) };
}

#[inline]
fn write_cntp_cval(v: u64) {
    let lo = v as u32;
    let hi = (v >> 32) as u32;
    // SAFETY: CP15 CNTP_CVAL write at PL1.
    unsafe {
        core::arch::asm!("mcrr p15, 2, {0}, {1}, c14", in(reg) lo, in(reg) hi, options(nomem, nostack))
    };
}

#[inline(always)]
fn isb() {
    // SAFETY: instruction synchronization barrier.
    unsafe { core::arch::asm!("isb sy", options(nomem, nostack, preserves_flags)) }
}
