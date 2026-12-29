//! Memory-mapped Qualcomm QTimer Frame 0 Embassy time driver.
//!
//! Supports both:
//! - **IRQ mode** (APCS QTMR Frame 0 at PA `0x0B02_1000`, AC at `0x0B02_0000`,
//!   GIC INTID 38 / SPI 6): unlocks `CNTACR0 = 0x3F`, arms `CNTP_CVAL`
//!   (`+0x20/+0x24`) and `CNTP_CTL` (`+0x2C`), and drains expired wakers in
//!   [`QtmrDriver::on_interrupt`].
//! - **Polled mode** (MSS QTimer Frame 0 at PA `0x0412_1000` / QuRT VA
//!   `0xEC12_1000`): reads only the proven 64-bit seqlock counter
//!   (`CNTPCT_LO` `+0x000` / `CNTPCT_HI` `+0x004`) and drains expired wakers
//!   when [`QtmrDriver::poll`] is called from the main loop.

use core::cell::{Cell, RefCell};
use core::task::Waker;

use critical_section::Mutex;
use embassy_time_driver::Driver;
use embassy_time_queue_utils::Queue;

use crate::tick;

/// APCS QTimer access-control page physical base (A7, from `bg95-pac`).
pub const APCS_QTMR_AC_PA: usize = bg95_pac::a7::QtmrAc::ADDR;
/// APCS QTimer Frame 0 physical base (A7, wired to GIC INTID 38 in silicon & QEMU).
pub const APCS_QTMR_F0_PA: usize = bg95_pac::a7::QtmrF0::ADDR;
/// GIC interrupt ID for APCS QTimer Frame 0 (SPI 6 = INTID 38).
pub const APCS_QTMR_F0_GIC_IRQ: u16 = 38;

/// MSS QTimer Frame 0 physical base (DSP bare-metal, MMU off, from `bg95-pac`).
pub const MSS_QTMR_F0_PA: usize = bg95_pac::dsp::MssQtmrF0::PA_ADDR;
/// MSS QTimer Frame 0 virtual base (DSP under QuRT, from `bg95-pac`).
pub const MSS_QTMR_F0_VA: usize = bg95_pac::dsp::MssQtmrF0::ADDR;

/// RPM QTimer Frame 0 counter base (RPM core view, from `bg95-pac`).
pub const RPM_QTMR_F0_BASE: usize = bg95_pac::rpm::RpmQtmrF0::ADDR;
/// RPM QTimer Frame 1 compare/IRQ base (RPM core view, NVIC IRQ 51).
pub const RPM_QTMR_F1_BASE: usize = bg95_pac::rpm::RpmQtmrF1::ADDR;

/// `CNTACR0` register offset inside QTimer AC page (`0x3F` unlocks all F0 access).
pub const QTMR_AC_CNTACR0: usize = 0x040;
/// Full read/write unlock mask for Frame 0 in `CNTACR0`.
pub const QTMR_CNTACR_UNLOCK_ALL: u32 = 0x3F;

/// Frame register offsets (`svd/specs/a7/qtmr.yaml`, `svd/specs/mss/qtmr.yaml`).
pub const QTMR_CNTPCT_LO: usize = 0x000;
pub const QTMR_CNTPCT_HI: usize = 0x004;
pub const QTMR_CNTP_CVAL_LO: usize = 0x020;
pub const QTMR_CNTP_CVAL_HI: usize = 0x024;
pub const QTMR_CNTP_TVAL: usize = 0x028;
pub const QTMR_CNTP_CTL: usize = 0x02C;
pub const QTMR_CNTV_CVAL_LO: usize = 0x030;
pub const QTMR_CNTV_CVAL_HI: usize = 0x034;
pub const QTMR_CNTV_CTL: usize = 0x03C;

/// `CNTP_CTL` bits (architectural ARM generic-timer / QTimer v1 frame).
pub const QTMR_CTL_ENABLE: u32 = 1 << 0;
pub const QTMR_CTL_IMASK: u32 = 1 << 1;
pub const QTMR_CTL_ISTATUS: u32 = 1 << 2;

const SEQLOCK_RETRIES: u32 = 8;

static QUEUE: Mutex<RefCell<Queue>> = Mutex::new(RefCell::new(Queue::new()));
static NEXT_DEADLINE: Mutex<Cell<u64>> = Mutex::new(Cell::new(u64::MAX));

/// Memory-mapped Qualcomm QTimer Frame 0 Embassy time driver.
#[derive(Debug, Clone, Copy)]
pub struct QtmrDriver {
    frame_base: usize,
    ac_base: usize,
    irq_mode: bool,
}

impl QtmrDriver {
    /// Construct a polled-mode driver (reads `CNTPCT_LO/HI` only; writes nothing).
    pub const fn new_polled(frame_base: usize) -> Self {
        Self {
            frame_base,
            ac_base: 0,
            irq_mode: false,
        }
    }

    /// Construct an interrupt-driven driver (e.g. A7 APCS QTMR F0 `0x0B02_1000`,
    /// AC `0x0B02_0000`, GIC INTID 38).
    pub const fn new_irq(frame_base: usize, ac_base: usize) -> Self {
        Self {
            frame_base,
            ac_base,
            irq_mode: true,
        }
    }

    /// APCS QTimer Frame 0 preset for Cortex-A7 (`0x0B02_1000` / `0x0B02_0000`).
    pub const fn new_a7_apcs() -> Self {
        Self::new_irq(APCS_QTMR_F0_PA, APCS_QTMR_AC_PA)
    }

    /// MSS QTimer Frame 0 preset for bare-metal Hexagon DSP (`0x0412_1000`).
    pub const fn new_dsp_pa() -> Self {
        Self::new_polled(MSS_QTMR_F0_PA)
    }

    /// Frame MMIO base address.
    pub const fn frame_base(&self) -> usize {
        self.frame_base
    }

    /// Returns `true` if this driver programs `CNTP_CVAL`/`CNTP_CTL` for IRQs.
    pub const fn is_irq_mode(&self) -> bool {
        self.irq_mode
    }

    /// Initialise hardware in IRQ mode: unlock `CNTACR0 = 0x3F`, park
    /// `CNTP_CVAL` at `u64::MAX`, enable `CNTP_CTL = ENABLE`.
    ///
    /// In polled mode, performs a single `counter()` read to verify reachability.
    pub fn init(&self) {
        if !self.irq_mode {
            let _ = self.counter();
            return;
        }
        if self.ac_base != 0 {
            self.ac_regs()
                .cntacr(0)
                .write(|w| unsafe { w.bits(QTMR_CNTACR_UNLOCK_ALL) });
        }
        self.frame_regs()
            .cntp_ctl()
            .write(|w| unsafe { w.bits(QTMR_CTL_IMASK) });
        self.write_cval(u64::MAX);
        self.frame_regs()
            .cntp_ctl()
            .write(|w| unsafe { w.bits(QTMR_CTL_ENABLE) });
    }

    /// Seqlock-protected 64-bit read of the free-running 19.2 MHz counter.
    pub fn counter(&self) -> u64 {
        let r = self.frame_regs();
        let mut tries = 0u32;
        loop {
            let hi1 = r.cntpct_hi().read().bits();
            let lo = r.cntpct_lo().read().bits();
            let hi2 = r.cntpct_hi().read().bits();
            if hi1 == hi2 {
                return ((hi1 as u64) << 32) | (lo as u64);
            }
            tries += 1;
            if tries >= SEQLOCK_RETRIES {
                return ((hi2 as u64) << 32) | (lo as u64);
            }
        }
    }

    /// Returns `true` when `CNTP_CTL.ISTATUS` is asserted.
    pub fn condition_met(&self) -> bool {
        self.frame_regs().cntp_ctl().read().bits() & QTMR_CTL_ISTATUS != 0
    }

    /// Earliest scheduled deadline in embassy ticks, or `u64::MAX` if empty.
    pub fn next_deadline(&self) -> u64 {
        critical_section::with(|cs| NEXT_DEADLINE.borrow(cs).get())
    }

    /// Drain every expired waker and re-arm compare (in IRQ mode).
    pub fn poll(&self) {
        let now = tick::counter_to_ticks(self.counter());
        critical_section::with(|cs| {
            let next = QUEUE.borrow(cs).borrow_mut().next_expiration(now);
            NEXT_DEADLINE.borrow(cs).set(next);
            if self.irq_mode {
                self.set_alarm(next);
            }
        });
    }

    /// IRQ handler entry point (call from GIC INTID 38 handler on A7).
    pub fn on_interrupt(&self) {
        self.poll();
    }

    /// Program the hardware compare register for embassy tick deadline `at`
    /// (`u64::MAX` disarms/masks the interrupt).
    pub fn arm_deadline_ticks(&self, at: u64) {
        self.set_alarm(at);
    }

    fn set_alarm(&self, at: u64) {
        if at == u64::MAX {
            self.write_cval(u64::MAX);
            self.frame_regs()
                .cntp_ctl()
                .write(|w| unsafe { w.bits(QTMR_CTL_IMASK) });
        } else {
            let target = tick::ticks_to_counter(at);
            self.write_cval(target);
            self.frame_regs()
                .cntp_ctl()
                .write(|w| unsafe { w.bits(QTMR_CTL_ENABLE) });
        }
    }

    #[inline]
    fn write_cval(&self, counter: u64) {
        let r = self.frame_regs();
        r.cntp_cval_lo().write(|w| unsafe { w.bits(counter as u32) });
        r.cntp_cval_hi()
            .write(|w| unsafe { w.bits((counter >> 32) as u32) });
    }

    #[inline(always)]
    fn frame_regs(&self) -> &bg95_pac::a7::qtmr_f0::RegisterBlock {
        // SAFETY: `frame_base` points to a 4 KiB QTimer frame (A7, DSP VA/PA, or host mock).
        unsafe { &*(self.frame_base as *const bg95_pac::a7::qtmr_f0::RegisterBlock) }
    }

    #[inline(always)]
    fn ac_regs(&self) -> &bg95_pac::a7::qtmr_ac::RegisterBlock {
        // SAFETY: `ac_base` points to a 4 KiB QTimer AC page (A7, DSP, or host mock).
        unsafe { &*(self.ac_base as *const bg95_pac::a7::qtmr_ac::RegisterBlock) }
    }
}

impl Driver for QtmrDriver {
    #[inline]
    fn now(&self) -> u64 {
        tick::counter_to_ticks(self.counter())
    }

    fn schedule_wake(&self, at: u64, waker: &Waker) {
        critical_section::with(|cs| {
            let mut queue = QUEUE.borrow(cs).borrow_mut();
            if queue.schedule_wake(at, waker) {
                if self.irq_mode {
                    let next = queue.next_expiration(self.now());
                    NEXT_DEADLINE.borrow(cs).set(next);
                    self.set_alarm(next);
                } else {
                    let prev = NEXT_DEADLINE.borrow(cs).get();
                    if at < prev {
                        NEXT_DEADLINE.borrow(cs).set(at);
                    }
                }
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn qtmr_irq_mode_programs_cntacr_cval_and_ctl() {
        #[repr(align(64))]
        struct FakePages {
            ac: [u32; 1024],
            frame: [u32; 1024],
        }
        let mut pages = FakePages {
            ac: [0; 1024],
            frame: [0; 1024],
        };
        let drv = QtmrDriver::new_irq(
            pages.frame.as_mut_ptr() as usize,
            pages.ac.as_mut_ptr() as usize,
        );
        drv.init();
        assert_eq!(pages.ac[QTMR_AC_CNTACR0 / 4], QTMR_CNTACR_UNLOCK_ALL);
        assert_eq!(pages.frame[QTMR_CNTP_CTL / 4], QTMR_CTL_ENABLE);
        assert_eq!(pages.frame[QTMR_CNTP_CVAL_LO / 4], u32::MAX);
        assert_eq!(pages.frame[QTMR_CNTP_CVAL_HI / 4], u32::MAX);

        // Advance counter to 1920 ticks (100 us at 19.2 MHz).
        pages.frame[QTMR_CNTPCT_LO / 4] = 1920;
        assert_eq!(drv.now(), 100);
        assert!(!drv.condition_met());

        // Arm a deadline at t = 250 us -> counter >= 4800.
        drv.arm_deadline_ticks(250);
        let cval = (pages.frame[QTMR_CNTP_CVAL_LO / 4] as u64)
            | ((pages.frame[QTMR_CNTP_CVAL_HI / 4] as u64) << 32);
        assert_eq!(cval, 4800);
        assert_eq!(pages.frame[QTMR_CNTP_CTL / 4], QTMR_CTL_ENABLE);

        // Simulate hardware ISTATUS assertion and disarm on empty queue.
        pages.frame[QTMR_CNTP_CTL / 4] |= QTMR_CTL_ISTATUS;
        assert!(drv.condition_met());
        drv.arm_deadline_ticks(u64::MAX);
        assert_eq!(pages.frame[QTMR_CNTP_CTL / 4], QTMR_CTL_IMASK);
    }

    #[test]
    fn qtmr_polled_mode_reads_64bit_counter_without_writing_frame() {
        #[repr(align(64))]
        struct FakeFrame([u32; 1024]);
        let mut frame = FakeFrame([0; 1024]);
        frame.0[QTMR_CNTPCT_LO / 4] = 19_200_000;
        frame.0[QTMR_CNTPCT_HI / 4] = 0;
        let drv = QtmrDriver::new_polled(frame.0.as_ptr() as usize);
        drv.init();
        assert_eq!(drv.counter(), 19_200_000);
        assert_eq!(drv.now(), 1_000_000);
        assert_eq!(frame.0[QTMR_CNTP_CTL / 4], 0);
    }
}
