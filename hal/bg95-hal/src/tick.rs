//! Counter ⇄ `embassy-time` tick conversion.
//!
//! Both programmable cores count the 19.2 MHz crystal:
//!
//! * A7: architectural `CNTPCT` (`0x0B02_1000` QTimer frame 0 mirrors it too);
//! * DSP: the QTimer frame-0 free-running counter at `0xEC12_1000`.
//!
//! `architectures.md`/`ARCHITECTURE.md` §3 gives `CNTFRQ = 19_200_000` `[P]`
//! live, and `CONTRACT.md` §1 fixes the embassy tick rate at 1 MHz, so the
//! conversion is the exact reduction `19_200_000 : 1_000_000 → 96 : 5`.
//! [`TICK_HZ`] is read from `embassy-time-driver`, so the ratio follows a change
//! of the `tick-hz-*` feature instead of silently drifting; only the 19.2 MHz
//! counter side is hard-coded (it is the crystal, not a policy).

use embassy_time_driver::TICK_HZ;

/// 19.2 MHz crystal / `CNTFRQ`.
///
/// `custom_firmware/ARCHITECTURE.md` §3, `reports/reimpl/01_soc.md` §3.1 `[P]`.
pub const XO_HZ: u32 = 19_200_000;

/// Greatest common divisor of [`XO_HZ`] and [`TICK_HZ`].
const fn gcd(mut a: u64, mut b: u64) -> u64 {
    while b != 0 {
        let t = a % b;
        a = b;
        b = t;
    }
    a
}

const GCD: u64 = gcd(XO_HZ as u64, TICK_HZ);

/// Ticks produced by one unit of the reduced ratio (5 at the default 1 MHz).
pub const TICKS_PER_UNIT: u64 = TICK_HZ / GCD;

/// Counter counts per tick unit (96 at the default 1 MHz).
pub const COUNTS_PER_UNIT: u64 = XO_HZ as u64 / GCD;

/// Convert a free-running 19.2 MHz counter value to embassy ticks.
///
/// Rounded down (a monotonic counter converted monotonically). The division is
/// split so that `counter * TICKS_PER_UNIT` cannot overflow for any `u64`
/// counter: `(counter / 96) * 5` tops out at about `2^64 / 20`.
///
/// `const fn` so the ratio is folded at compile time in the timer drivers'
/// `now()` — on both cores this compiles to a multiply/shift, not a division
/// libcall.
#[inline]
pub const fn counter_to_ticks(counter: u64) -> u64 {
    let q = counter / COUNTS_PER_UNIT;
    let r = counter % COUNTS_PER_UNIT;
    q * TICKS_PER_UNIT + (r * TICKS_PER_UNIT) / COUNTS_PER_UNIT
}

/// Convert embassy ticks to a 19.2 MHz counter deadline.
///
/// Rounds **up** (never early) and saturates at `u64::MAX`, so the "no deadline"
/// value `u64::MAX` that `embassy-time-queue-utils` returns for an empty queue
/// maps to "park the compare at the end of time" instead of overflowing.
#[inline]
pub const fn ticks_to_counter(ticks: u64) -> u64 {
    // 128-bit intermediate: `ticks * COUNTS_PER_UNIT` would overflow for large
    // tick values, and an overflowing deadline in a timer driver is a panic in
    // debug / a wrapped (immediately firing) compare in release.
    let num = ticks as u128 * COUNTS_PER_UNIT as u128;
    let den = TICKS_PER_UNIT as u128;
    // `div_ceil` spelled out: keeps this a `const fn` on every toolchain the two
    // firmware targets use, and `num + den - 1` cannot overflow a u128 here.
    let v = (num + den - 1) / den;
    if v > u64::MAX as u128 {
        u64::MAX
    } else {
        v as u64
    }
}

/// Convert a counter running at an arbitrary rate `hz` to embassy ticks.
///
/// For a counter that is *not* the 19.2 MHz crystal (e.g. a QTimer frame fed
/// from a divided branch). Uses 128-bit intermediate arithmetic; keep the
/// const [`counter_to_ticks`] on the hot path.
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
    fn ratio_is_five_over_ninety_six() {
        // Guards the assumption the drivers document.
        if TICK_HZ == 1_000_000 {
            assert_eq!((TICKS_PER_UNIT, COUNTS_PER_UNIT), (5, 96));
        }
    }

    #[test]
    fn known_values() {
        assert_eq!(counter_to_ticks(0), 0);
        assert_eq!(counter_to_ticks(96), 5);
        assert_eq!(counter_to_ticks(19_200_000), 1_000_000);
        // 1 s of XO == 1 s of ticks.
        assert_eq!(counter_to_ticks(19_200_000 * 60), 60 * 1_000_000);
    }

    #[test]
    fn ticks_to_counter_never_early() {
        // A deadline expressed in ticks must map to a counter value that is at
        // or after that instant: firing late is allowed, firing early is not.
        for ticks in 0u64..2000 {
            let c = ticks_to_counter(ticks);
            assert!(counter_to_ticks(c) >= ticks, "fired early at {ticks}");
            // …and it must not round up more than one tick unit.
            assert!(counter_to_ticks(c) <= ticks + 1, "over-delayed at {ticks}");
        }
    }

    #[test]
    fn monotonic_over_a_sweep() {
        let mut last = 0;
        let mut c = 0u64;
        while c < 19_200_000 * 4 {
            let t = counter_to_ticks(c);
            assert!(t >= last, "not monotonic at {c}");
            last = t;
            c += 1_000_003;
        }
    }

    #[test]
    fn does_not_overflow_at_the_top_of_the_counter() {
        // The counter is 64-bit and free-running: 19.2 MHz wraps in ~30 ka.
        let _ = counter_to_ticks(u64::MAX);
        let _ = counter_to_ticks(u64::MAX / 2);
        assert_eq!(ticks_to_counter(0), 0);
        // `u64::MAX` is embassy's "no deadline" value: it must saturate, not
        // overflow (the A7 timer parks CNTP_CVAL there when the queue empties).
        assert_eq!(ticks_to_counter(u64::MAX), u64::MAX);
        assert!(ticks_to_counter(u64::MAX - 1) >= counter_to_ticks(u64::MAX / 2));
    }

    #[test]
    fn other_rates() {
        assert_eq!(counter_to_ticks_at(19_200_000, 19_200_000), 1_000_000);
        assert_eq!(counter_to_ticks_at(0, 19_200_000), 0);
        assert_eq!(counter_to_ticks_at(1234, 0), 0);
    }
}
