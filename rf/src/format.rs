//! The ring `format` word: `bits27:24` sample format, `bits23:16` decimation,
//! `bits15:0` delivered rate in kHz.
//!
//! Evidence: `path_BN` §3 and the single definition in
//! `sdr_tools/smem_ring.py` (`format_word()` / `parse_format()`), which the A7
//! consumer `path_CK` §2 writes as `0x01001E03` (16SC, no decimation,
//! 7683 kHz). The *nominal* constant is 7680 kHz; the *measured* rate is
//! 7683 kHz (`path_BJ`: 7.6833 MSa/s ± 0.005, quote 7.68 ± 0.01).
//!
//! The field is a **declaration**, not a measurement: a consumer must refuse to
//! treat `format = 0` (W4's bring-up heartbeat, `dsp/bg95-dsp/src/ring.rs`) as
//! samples, and must not infer continuity from it.

use crate::error::{RfError, RfResult};

/// Sample format 0: not IQ (the bring-up heartbeat declares this).
pub const FMT_NONE: u8 = 0;
/// Sample format 1: 16SC, `int16` I then `int16` Q, interleaved little-endian.
/// The `0x386` path delivers the same layout (`path_AK` §4).
pub const FMT_16SC: u8 = 1;
/// Sample format 3: 8-bit I/Q. `[I]`: `path_CX` §5 says "the A7 submits
/// `format=3`" for packed 8-bit; the ring contract only defines 1 = 16SC, so a
/// consumer must treat 3 as CS8 only if its own `format` table says so.
pub const FMT_CS8: u8 = 3;

/// Nominal 5 MHz-path rate, the constant `smem_ring.py` defaults to.
pub const RATE_KHZ_NOMINAL: u16 = 7680;
/// Measured rate for the 5 MHz path (`path_BJ`: 7.6833 MSa/s).
pub const RATE_KHZ_MEASURED: u16 = 7683;

/// A decoded/encoded `format` word.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FormatWord(
    /// The raw `bits27:24 | bits23:16 | bits15:0` word.
    pub u32,
);

impl FormatWord {
    /// Build a word from its three fields. Values are masked to their width.
    pub const fn new(sample_format: u8, decimation: u8, rate_khz: u16) -> Self {
        Self(
            ((sample_format as u32 & 0xF) << 24)
                | ((decimation as u32 & 0xFF) << 16)
                | (rate_khz as u32 & 0xFFFF),
        )
    }

    /// 16SC / 7683 kHz, no decimation (the fallback ring declaration).
    pub const fn iq_16sc_measured() -> Self {
        Self::new(FMT_16SC, 0, RATE_KHZ_MEASURED)
    }

    /// 16SC at `decim` dropped samples per kept sample.
    pub const fn iq_16sc_decimated(decim: u8) -> Self {
        let kept = (RATE_KHZ_MEASURED as u32) / ((decim as u32) + 1);
        Self::new(FMT_16SC, decim, kept as u16)
    }

    /// `bits27:24`.
    pub const fn sample_format(self) -> u8 {
        ((self.0 >> 24) & 0xF) as u8
    }
    /// `bits23:16`.
    pub const fn decimation(self) -> u8 {
        ((self.0 >> 16) & 0xFF) as u8
    }
    /// `bits15:0`.
    pub const fn rate_khz(self) -> u16 {
        (self.0 & 0xFFFF) as u16
    }
    /// Bytes per I/Q pair for a format this build knows, `None` for `FMT_NONE`.
    pub const fn bytes_per_pair(self) -> Option<u8> {
        match self.sample_format() {
            FMT_16SC => Some(4),
            FMT_CS8 => Some(2),
            _ => None,
        }
    }
    /// True only when the declaration is usable as samples.
    pub const fn is_iq(self) -> bool {
        self.bytes_per_pair().is_some() && self.rate_khz() != 0
    }
    /// The delivered rate in Hz (declared), or `None` for `FMT_NONE`.
    pub const fn rate_hz(self) -> Option<u32> {
        if self.rate_khz() == 0 {
            None
        } else {
            Some(self.rate_khz() as u32 * 1_000)
        }
    }
    /// Reject a word whose nibble is not a known format.
    pub fn validate(self) -> RfResult<Self> {
        if self.bytes_per_pair().is_some() {
            Ok(self)
        } else {
            Err(RfError::BadFormat)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_a7_live_word_is_16sc_7683_no_decimation() {
        // path_CK §2: the consumer wrote 0x01001E03 on the wire.
        let w = FormatWord(0x0100_1E03);
        assert_eq!(w.sample_format(), FMT_16SC);
        assert_eq!(w.decimation(), 0);
        assert_eq!(w.rate_khz(), 7683);
        assert_eq!(w.bytes_per_pair(), Some(4));
        assert_eq!(w.rate_hz(), Some(7_683_000));
        assert!(w.is_iq());
        assert_eq!(FormatWord::new(FMT_16SC, 0, RATE_KHZ_MEASURED), w);
        assert_eq!(FormatWord::iq_16sc_measured(), w);
        assert_eq!(w.0, 0x0100_1E03);
    }

    #[test]
    fn fields_are_masked_to_their_width() {
        let w = FormatWord::new(0xFF, 0xAB, 0x1234);
        assert_eq!(w.sample_format(), 0xF);
        assert_eq!(w.decimation(), 0xAB);
        assert_eq!(w.rate_khz(), 0x1234);
    }

    #[test]
    fn decimation_halves_the_declared_rate() {
        let w = FormatWord::iq_16sc_decimated(1);
        assert_eq!(w.sample_format(), FMT_16SC);
        assert_eq!(w.decimation(), 1);
        assert_eq!(w.rate_khz(), 3841); // 7683 / 2, integer division
        assert_eq!(FormatWord::new(FMT_16SC, 1, 3841).0, 0x0101_0F01);
    }

    #[test]
    fn format_zero_is_not_iq() {
        // W4's bring-up heartbeat: dsp/bg95-dsp/src/ring.rs FORMAT_BRINGUP.
        let w = FormatWord(0);
        assert_eq!(w.sample_format(), FMT_NONE);
        assert!(!w.is_iq());
        assert_eq!(w.bytes_per_pair(), None);
        assert_eq!(w.rate_hz(), None);
    }

    #[test]
    fn unknown_formats_are_refused() {
        assert_eq!(FormatWord::new(2, 0, 7683).validate(), Err(RfError::BadFormat));
        assert!(FormatWord::new(FMT_CS8, 0, 7683).validate().is_ok());
        assert!(!FormatWord::new(FMT_16SC, 0, 0).is_iq());
    }
}
