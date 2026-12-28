//! Small pure bit/index helpers shared by the GIC and the L2VIC.
//!
//! Private to the crate: they exist so the interrupt-controller code has one
//! place for the "register index / bit in register" arithmetic, and so that the
//! arithmetic can be unit-tested on the host (it touches no MMIO).

/// Index of the 32-bit register word that holds interrupt `irq`.
///
/// Both the GIC-400 distributor (`GICD_ISENABLER<n>` …) and the Hexagon L2VIC
/// bank interrupt sources 32 per word.
#[cfg_attr(not(any(target_arch = "arm", target_arch = "hexagon", test)), allow(dead_code))]
#[inline]
pub(crate) const fn word_index(irq: u16) -> usize {
    (irq as usize) / 32
}

/// Bit mask of interrupt `irq` inside its 32-bit word.
#[cfg_attr(not(any(target_arch = "arm", target_arch = "hexagon", test)), allow(dead_code))]
#[inline]
pub(crate) const fn bit_mask(irq: u16) -> u32 {
    1u32 << ((irq as u32) % 32)
}

/// Number of interrupt lines implied by a GIC `GICD_TYPER.ITLinesNumber` field.
///
/// Architectural (`svd/specs/a7/qgic.yaml` GICD_TYPER `ITLinesNumber` bits 4:0):
/// the field is `(max_SPI / 32) - 1`, i.e. `(field + 1) * 32` interrupt IDs
/// including the 32 banked per-CPU ones (0..31).
///
/// Only the A7 GIC decoder uses this, so the Hexagon build would otherwise warn.
#[cfg_attr(not(any(target_arch = "arm", test)), allow(dead_code))]
#[inline]
pub(crate) const fn gic_it_lines(itlines_number: u32) -> u32 {
    ((itlines_number & 0x1f) + 1) * 32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn word_and_bit() {
        assert_eq!(word_index(0), 0);
        assert_eq!(bit_mask(0), 1);
        assert_eq!(word_index(31), 0);
        assert_eq!(bit_mask(31), 1 << 31);
        assert_eq!(word_index(32), 1);
        assert_eq!(bit_mask(32), 1);
        // PPI 30 = the ARM generic timer on the A7.
        assert_eq!((word_index(30), bit_mask(30)), (0, 1 << 30));
        // The highest SPI the modem interrupt table names is 281.
        assert_eq!((word_index(281), bit_mask(281)), (8, 1 << 25));
    }

    #[test]
    fn it_lines() {
        // A GIC-400 with 224 SPIs reports ITLinesNumber = 6.
        assert_eq!(gic_it_lines(0), 32);
        assert_eq!(gic_it_lines(6), 224);
        // Don't let stray upper bits leak in.
        assert_eq!(gic_it_lines(0xffff_ffff), 32 * 32);
    }
}
