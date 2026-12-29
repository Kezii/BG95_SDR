//! Hardware 19.2 MHz `QTMR_F0` blocking delay implementing
//! [`embedded_hal::delay::DelayNs`] for both Cortex-A7 and Hexagon DSP.
//!
//! Uses `APCS_F0_QTMR_V1` (`bg95_pac::a7::QtmrF0::PTR`) on ARMv7-A and
//! `MSS_QTMR_F0` (`bg95_pac::dsp::MssQtmrF0::PA_PTR`) on bare-metal Hexagon.
//! Both counters are read-only, free-running at `XO_HZ = 19.2 MHz`, and safe
//! in Non-Secure World on Cortex-A7.

use embedded_hal::delay::DelayNs;

/// Convert microseconds to 19.2 MHz `QTMR` ticks, rounding up (`ceil(us * 19.2)`).
#[inline]
pub const fn us_to_qtmr_ticks(us: u32) -> u32 {
    // 19.2 ticks/us = (us * 192 + 9) / 10; saturates cleanly on huge delays.
    (us.saturating_mul(192).saturating_add(9)) / 10
}

/// Convert nanoseconds to 19.2 MHz `QTMR` ticks, rounding up (`ceil(ns * 19.2 / 1000)`).
#[inline]
pub const fn ns_to_qtmr_ticks(ns: u32) -> u32 {
    let num = (ns as u64).saturating_mul(192).saturating_add(9_999);
    let ticks = num / 10_000;
    if ticks > u32::MAX as u64 {
        u32::MAX
    } else {
        ticks as u32
    }
}

/// Read the low 32 bits of the active core's 19.2 MHz `QTMR_F0` `CNTPCT_LO`.
#[inline]
pub fn qtmr_cntpct_lo() -> u32 {
    #[cfg(target_arch = "arm")]
    {
        // SAFETY: `APCS_F0_QTMR_V1` (`0x0B02_1000`) is identity-mapped Device memory.
        unsafe { (*bg95_pac::a7::QtmrF0::PTR).cntpct_lo().read().bits() }
    }
    #[cfg(target_arch = "hexagon")]
    {
        // SAFETY: `MSS_QTMR_F0` (`PA 0x0412_1000`) is directly mapped in bare-metal DSP mode.
        unsafe { (*bg95_pac::dsp::MssQtmrF0::PA_PTR).cntpct_lo().read().bits() }
    }
    #[cfg(not(any(target_arch = "arm", target_arch = "hexagon")))]
    {
        0
    }
}

/// Busy-wait for at least `ticks` ticks of the 19.2 MHz `QTMR_F0` counter.
///
/// Splits long waits into `<= 100 ms` chunks so 32-bit wraparound (~223 s) can
/// never deadlock, and bounds each chunk with a spin guard in case a simulator
/// freezes `CNTPCT`.
#[allow(unused_mut)]
pub fn busy_wait_ticks(mut ticks: u32) {
    if ticks == 0 {
        return;
    }
    #[cfg(not(any(target_arch = "arm", target_arch = "hexagon")))]
    {
        let _ = ticks;
        return;
    }
    #[cfg(any(target_arch = "arm", target_arch = "hexagon"))]
    {
        const MAX_CHUNK: u32 = 1_920_000; // 100 ms at 19.2 MHz
        while ticks > 0 {
            let chunk = if ticks > MAX_CHUNK { MAX_CHUNK } else { ticks };
            let start = qtmr_cntpct_lo();
            let mut guard = 0u32;
            while qtmr_cntpct_lo().wrapping_sub(start) < chunk && guard < 20_000_000 {
                guard += 1;
                core::hint::spin_loop();
            }
            ticks -= chunk;
        }
    }
}

/// Busy-wait for at least `us` microseconds using the 19.2 MHz `QTMR_F0` counter.
#[inline]
pub fn busy_wait_us(mut us: u32) {
    // Chunk at 100 ms so `us * 192` never overflows `u32`.
    while us > 100_000 {
        busy_wait_ticks(us_to_qtmr_ticks(100_000));
        us -= 100_000;
    }
    if us > 0 {
        busy_wait_ticks(us_to_qtmr_ticks(us));
    }
}

/// Zero-sized `embedded_hal::delay::DelayNs` backed by the MDM9205 19.2 MHz `QTMR_F0`.
#[derive(Clone, Copy, Debug, Default)]
pub struct QtmrDelay;

impl DelayNs for QtmrDelay {
    #[inline]
    fn delay_ns(&mut self, ns: u32) {
        if ns == 0 {
            return;
        }
        busy_wait_ticks(ns_to_qtmr_ticks(ns));
    }

    #[inline]
    fn delay_us(&mut self, us: u32) {
        busy_wait_us(us);
    }

    #[inline]
    fn delay_ms(&mut self, mut ms: u32) {
        while ms > 0 {
            let step = if ms > 100 { 100 } else { ms };
            busy_wait_us(step * 1_000);
            ms -= step;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tick_conversions_round_up_at_19_2_mhz() {
        assert_eq!(us_to_qtmr_ticks(0), 0);
        assert_eq!(us_to_qtmr_ticks(1), 20); // ceil(19.2)
        assert_eq!(us_to_qtmr_ticks(5), 96); // exact 5 * 19.2
        assert_eq!(us_to_qtmr_ticks(10), 192);
        assert_eq!(us_to_qtmr_ticks(1_000), 19_200);
        assert_eq!(ns_to_qtmr_ticks(0), 0);
        assert_eq!(ns_to_qtmr_ticks(1), 1);
        assert_eq!(ns_to_qtmr_ticks(52), 1); // 1 tick = 52.083 ns
        assert_eq!(ns_to_qtmr_ticks(1_000), 20);
        assert_eq!(ns_to_qtmr_ticks(10_000), 192);
    }
}
