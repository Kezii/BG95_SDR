//! Counter <-> `embassy-time` tick conversion for the 19.2 MHz MDM9205 XO.

use embassy_time_driver::TICK_HZ;

/// 19.2 MHz crystal / `CNTFRQ` base clock.
pub const XO_HZ: u32 = 19_200_000;

const fn gcd(mut a: u64, mut b: u64) -> u64 {
    while b != 0 {
        let t = a % b;
        a = b;
        b = t;
    }
    a
}

const GCD: u64 = gcd(XO_HZ as u64, TICK_HZ);

/// Ticks produced by one unit of the reduced ratio (5 at 1 MHz tick rate).
pub const TICKS_PER_UNIT: u64 = TICK_HZ / GCD;

/// Counter counts per tick unit (96 at 1 MHz tick rate).
pub const COUNTS_PER_UNIT: u64 = XO_HZ as u64 / GCD;

/// Convert a free-running 19.2 MHz counter value to embassy ticks (floor).
#[inline]
pub const fn counter_to_ticks(counter: u64) -> u64 {
    let q = counter / COUNTS_PER_UNIT;
    let r = counter % COUNTS_PER_UNIT;
    q * TICKS_PER_UNIT + (r * TICKS_PER_UNIT) / COUNTS_PER_UNIT
}

/// Convert embassy ticks to a 19.2 MHz counter deadline (ceil, saturating).
#[inline]
pub const fn ticks_to_counter(ticks: u64) -> u64 {
    let num = ticks as u128 * COUNTS_PER_UNIT as u128;
    let den = TICKS_PER_UNIT as u128;
    let v = (num + den - 1) / den;
    if v > u64::MAX as u128 {
        u64::MAX
    } else {
        v as u64
    }
}

/// Convert a counter running at an arbitrary rate `hz` to embassy ticks.
#[inline]
pub fn counter_to_ticks_at(counter: u64, hz: u32) -> u64 {
    if hz == 0 {
        return 0;
    }
    ((counter as u128 * TICK_HZ as u128) / hz as u128) as u64
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ratio_and_known_values() {
        if TICK_HZ == 1_000_000 {
            assert_eq!((TICKS_PER_UNIT, COUNTS_PER_UNIT), (5, 96));
        }
        assert_eq!(counter_to_ticks(0), 0);
        assert_eq!(counter_to_ticks(96), 5);
        assert_eq!(counter_to_ticks(19_200_000), 1_000_000);
        assert_eq!(counter_to_ticks(19_200_000 * 60), 60_000_000);
    }

    #[test]
    fn ticks_to_counter_never_early_and_saturates() {
        for ticks in 0u64..1000 {
            let c = ticks_to_counter(ticks);
            assert!(counter_to_ticks(c) >= ticks);
            assert!(counter_to_ticks(c) <= ticks + 1);
        }
        assert_eq!(ticks_to_counter(u64::MAX), u64::MAX);
        assert_eq!(counter_to_ticks_at(19_200_000, 19_200_000), 1_000_000);
        assert_eq!(counter_to_ticks_at(123, 0), 0);
    }
}
