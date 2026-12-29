//! Shared MMIO bus abstraction for MDM9205 / BG95-M3 silicon drivers.
//!
//! Allows every modem, clock, ADC, RXFE, TX, DACC, and CCS MIPI RFFE driver in
//! `bg95-hal` to run with zero overhead on bare-metal Cortex-A7 / Hexagon DSP
//! ([`HardwareMmio`]) while remaining 100% unit-testable on host with a mock
//! [`Mmio`] implementation.

use core::ptr::{read_volatile, write_volatile};

/// Abstract 32-bit little-endian MMIO + barrier + microsecond delay bus.
pub trait Mmio {
    /// Read a 32-bit volatile register at `addr`.
    fn read32(&self, addr: usize) -> u32;
    /// Write a 32-bit volatile register at `addr`.
    fn write32(&self, addr: usize, val: u32);
    /// Busy-wait for at least `us` microseconds.
    fn delay_us(&self, _us: u32) {}
    /// Full memory/device ordering barrier (`dsb sy` on ARM, `syncht`/`barrier` on Hexagon).
    fn dmb(&self) {
        barrier();
    }

    /// Read-modify-write helper: `(read & !clear_mask) | set_mask`.
    #[inline]
    fn rmw32(&self, addr: usize, clear_mask: u32, set_mask: u32) -> u32 {
        let next = (self.read32(addr) & !clear_mask) | set_mask;
        self.write32(addr, next);
        next
    }
}

/// Architectural full device/memory synchronization barrier.
#[inline(always)]
pub fn barrier() {
    #[cfg(target_arch = "arm")]
    aarch32_cpu::asm::dsb();
    #[cfg(target_arch = "hexagon")]
    unsafe {
        core::arch::asm!("syncht", "barrier", options(nostack, preserves_flags));
    }
    #[cfg(not(any(target_arch = "arm", target_arch = "hexagon")))]
    core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
}

/// Direct volatile MMIO implementation for bare-metal Cortex-A7 and Hexagon DSP.
///
/// Uses the core's 19.2 MHz `QTMR_F0` counter for [`Mmio::delay_us`] (unless
/// `sim_no_delay` is set to `true` for fast simulator execution).
#[derive(Clone, Copy, Debug, Default)]
pub struct HardwareMmio {
    /// When `true`, [`Mmio::delay_us`] is a no-op (useful in software simulators).
    pub sim_no_delay: bool,
}

impl HardwareMmio {
    /// Real silicon bare-metal MMIO with 19.2 MHz QTMR hardware delays.
    pub const fn new() -> Self {
        Self { sim_no_delay: false }
    }

    /// Simulator MMIO with no-op microsecond delays.
    pub const fn new_sim() -> Self {
        Self { sim_no_delay: true }
    }
}

impl Mmio for HardwareMmio {
    #[inline(always)]
    fn read32(&self, addr: usize) -> u32 {
        // SAFETY: callers supply valid SoC MMIO addresses derived from `bg95-pac`.
        unsafe { read_volatile(addr as *const u32) }
    }

    #[inline(always)]
    fn write32(&self, addr: usize, val: u32) {
        // SAFETY: callers supply valid SoC MMIO addresses derived from `bg95-pac`.
        unsafe { write_volatile(addr as *mut u32, val) }
    }

    #[inline]
    fn delay_us(&self, us: u32) {
        if self.sim_no_delay || us == 0 {
            return;
        }
        crate::delay::busy_wait_us(us);
    }

    #[inline(always)]
    fn dmb(&self) {
        barrier();
    }
}

/// Adapter exposing `&M` (`bg95_hal::mmio::Mmio`) as `bg95_rf::rxfe_tx_silicon::MmioBus`.
pub struct RxfeBusAdapter<'a, M: Mmio>(pub &'a M);

impl<M: Mmio> bg95_rf::rxfe_tx_silicon::MmioBus for RxfeBusAdapter<'_, M> {
    #[inline(always)]
    fn read32(&self, addr: usize) -> u32 {
        self.0.read32(addr)
    }

    #[inline(always)]
    fn write32(&mut self, addr: usize, val: u32) {
        self.0.write32(addr, val);
    }
}

/// Adapter exposing `&M` (`bg95_hal::mmio::Mmio`) as `bg95_rf::pmic_rf_rails::MmioBus`.
pub struct PmicBusAdapter<'a, M: Mmio>(pub &'a M);

impl<M: Mmio> bg95_rf::pmic_rf_rails::MmioBus for PmicBusAdapter<'_, M> {
    #[inline(always)]
    fn read32(&mut self, addr: usize) -> u32 {
        self.0.read32(addr)
    }

    #[inline(always)]
    fn write32(&mut self, addr: usize, val: u32) {
        self.0.write32(addr, val);
    }

    #[inline(always)]
    fn dsb(&mut self) {
        self.0.dmb();
    }

    #[inline(always)]
    fn delay_us(&mut self, us: u32) {
        self.0.delay_us(us);
    }
}
