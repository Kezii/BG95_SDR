//! Hexagon QDSP6v67 QTimer Frame 0 Embassy time driver (polled mode).

use core::task::Waker;

use embassy_time_driver::Driver;

use crate::qtmr::{QtmrDriver, MSS_QTMR_F0_PA, MSS_QTMR_F0_VA};

/// Hexagon DSP QTimer Frame 0 driver (delegates to [`QtmrDriver`]).
#[derive(Debug, Clone, Copy)]
pub struct DspTimer(QtmrDriver);

impl DspTimer {
    /// Frame 0 in QuRT virtual address space (`0xEC12_1000`).
    pub const fn new() -> Self {
        Self(QtmrDriver::new_polled(MSS_QTMR_F0_VA))
    }

    /// Frame 0 in bare-metal physical address space (`0x0412_1000`).
    pub const fn new_pa() -> Self {
        Self(QtmrDriver::new_polled(MSS_QTMR_F0_PA))
    }

    /// Explicit base address.
    pub const fn new_at(base: usize) -> Self {
        Self(QtmrDriver::new_polled(base))
    }

    pub const fn base(&self) -> usize {
        self.0.frame_base()
    }

    pub fn counter(&self) -> u64 {
        self.0.counter()
    }

    pub fn poll(&self) {
        self.0.poll();
    }

    pub fn next_deadline(&self) -> u64 {
        self.0.next_deadline()
    }

    pub fn on_interrupt(&self) {
        self.0.on_interrupt();
    }
}

impl Default for DspTimer {
    fn default() -> Self {
        Self::new()
    }
}

impl Driver for DspTimer {
    #[inline]
    fn now(&self) -> u64 {
        self.0.now()
    }

    #[inline]
    fn schedule_wake(&self, at: u64, waker: &Waker) {
        self.0.schedule_wake(at, waker);
    }
}
