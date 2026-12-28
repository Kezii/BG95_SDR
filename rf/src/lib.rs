//! `bg95-rf` — the IQ-path contracts for the BG95-M3 (MDM9205) firmware.
//!
//! This crate is **pure logic**: no MMIO, no `unsafe`, no device access. It is
//! the executable form of the evidence in `reports/exploit/path_*` and the
//! skills `sdr105-access`, `dsp-iq-producer`, `smem-iq-ring` and
//! `iq-transport-ceiling`. Its job is to freeze the interfaces between the RF
//! source, the DSP producer, the A7 consumer and the host wire format so the
//! three firmware images cannot drift.
//!
//! # What is here
//!
//! | module | contract | evidence |
//! |---|---|---|
//! | [`smem`] | the one DSP↔A7 window and the ring offsets, in all three address views | `path_BN` §1/§3, `path_BZ` §1 |
//! | [`ring`] | the 12-word `IQRN` header, drop-newest, `seq`, `dmb` ordering | `sdr_tools/smem_ring.py`, `path_BN` §3 |
//! | [`format`] | the `format` word (sample format / decimation / delivered kHz) | `path_BN` §3, `path_CK` §2 |
//! | [`rxfe`] | the RXFE chain window and bridge offsets, the arm bit, the source-arm order | `svd/specs/mss/rxfe_nb.yaml`, `path_CD` §4/§5, `path_CM` §2.3 |
//! | [`sdr105`] | the CCS/MTC doors we hold and a script builder that refuses to invent the encoding | `path_BL` §2, `path_CM` §4 |
//! | [`sdr105_silicon`] | silicon-proven HWID `0x21B` MIPI RFFE master, SDR105/IOTFE/QM52042 tables, PLL math | `docs/SDR105_SILICON_RFFE_MAP.md` |
//! | [`pmic_rf_rails`] | PME9205 cold-EDL SPMI `PMIC_ARB v2` RF rail bring-up & `QDSP6v67` boot sequencer | `docs/EDL_COLD_RF_BRINGUP.md` |
//! | [`rxfe_tx_silicon`] | silicon `RXFE`/`MEMPOOL`/`TX_TOP` capture/playback datapath & `UNIV_STMR` sync | `docs/RXFE_TXTOP_IQ_CAPTURE_MAP.md` |
//! | [`iqb1`] | the 56-byte A7→host block header | `path_BY` §1.1, `path_CK` §2 |
//! | [`source`] | the [`IqSource`] trait a producer implements | design, this crate |
//!
//! # Address views are not interchangeable
//!
//! SMEM is `PA 0x81E5_2000`; the A7 sees it at `0x0198_0000`; a DSP task under
//! QuRT sees it at `0xEC50_0000`. The DSP aliases are *not* the physical
//! address: `0x81E5_2000` used as a DSP VA walks to an absent leaf and faults
//! (`path_BZ` §1, issue #57 b3). Our own DSP image runs with `MMUEN = 0`
//! (`custom_firmware/dsp/bg95-dsp/README.md`), so *its* addresses are physical;
//! see [`rxfe::AddrView`] and the `[U]` on the RXFE DMA destination.
//!
//! # What is deliberately not here
//!
//! * no register access, no PAC dependency, no `unsafe`;
//! * no SDR105 script **encoding** — the A2 program format is not in any held
//!   image (`path_CM` §4.3); [`sdr105::Sdr105Script::try_encode`] returns
//!   [`RfError::Unsupported`] on purpose;
//! * no A7/DSP runtime: W3's `a7/bg95-a7/src/smem_ring.rs` and W4's
//!   `dsp/bg95-dsp/src/ring.rs` are the runtime implementations. The test
//!   vectors in `tests/conformance.rs` are how they are checked against this
//!   crate.
#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

pub mod error;
pub mod format;
pub mod iqb1;
pub mod pmic_rf_rails;
pub mod ring;
pub mod rxfe;
pub mod rxfe_tx_silicon;
pub mod sdr105;
pub mod sdr105_silicon;
pub mod source;

pub use error::{RfError, RfResult};
pub use format::{
    FormatWord, FMT_CS8, FMT_16SC, FMT_NONE, RATE_KHZ_MEASURED, RATE_KHZ_NOMINAL,
};
pub use iqb1::{IqB1Header, IQB1_HDR_BYTES, IQB1_MAX_BLOCK, IQB1_MAGIC, IQB1_PAYLOAD_MAX};
pub use ring::{
    RingConsumer, RingHeader, RingMem, RingProducer, HEADER_BYTES, HEADER_PAGE, HEADER_WORDS,
    MAGIC, VERSION,
};
pub use rxfe::{
    AddrView, RxfeConfig, CAPTURE_ARM, CAPTURE_ARM_ALT, RXFE_BRDG_BASE_PA, RXFE_BRDG_BASE_VA,
    RXFE_NB_BASE_PA, RXFE_NB_BASE_VA, RXFE_NB_CHAINS, RXFE_NB_CHAIN_STRIDE,
};
pub use sdr105::{ScriptOp, Sdr105Script};
pub use source::IqSource;

/// The shared-memory window and the IQRN ring offsets, in all three views.
///
/// Evidence: `path_BN` §1/§3 (`SMEM PA 0x81E52000`, `0x6E000`; A7 VA
/// `0x01980000`), `path_BZ` §1/§3 (DSP VA `0xEC500000`, 76 × 4 KiB), and the
/// live `smem_alloc(0x1f0, 0x10100) -> SMEM+0x25d10` in `path_BN` §5.2.
pub mod smem {
    use crate::error::{RfError, RfResult};

    /// SMEM physical base (`path_BN` §1).
    pub const PA: usize = 0x81E5_2000;
    /// A7 virtual base (`path_BN` §1; L2 descriptors `0x81E52C53`, uncached).
    pub const A7_VA: usize = 0x0198_0000;
    /// DSP virtual base under QuRT (`path_BZ` §1/§3). NOT a physical address.
    pub const DSP_VA: usize = 0xEC50_0000;
    /// Window size (`0x6e000` = 440 KiB; `path_BN` §1).
    pub const SIZE: usize = 0x6E000;
    /// How much of the window the DSP alias covers (76 × 4 KiB = `0x4c000`).
    /// Above this offset the A7 VA is unmapped (`SMEM+0x4c000` resets the A7,
    /// `path_BZ` §1.2) and the DSP alias does not exist.
    pub const DSP_ALIAS_SIZE: usize = 0x4C_000;

    /// Ring header offset inside SMEM (live, deterministic 6/6 boots; locate by
    /// magic anyway — `path_BN` §5.2).
    pub const RING_OFF: usize = 0x25_D10;
    /// Data area offset from the header (`path_BN` §3).
    pub const DATA_OFF: usize = 0x100;
    /// Data area size: power of two, so the producer masks (`path_BN` §3).
    pub const DATA_SIZE: usize = 0x1_0000;
    /// Reservation size (`0x100` header page + `0x10000` data; `path_BN` §2.2).
    pub const REGION: usize = 0x100 + DATA_SIZE;
    /// SMEM offset one past the reservation = `0x35e10`.
    pub const RING_END: usize = RING_OFF + REGION;

    /// SMEM offset of the data area = `0x25e10`.
    pub const DATA_RING_OFF: usize = RING_OFF + DATA_OFF;

    /// Header PA = `0x81E77D10`.
    pub const fn header_pa() -> usize {
        PA + RING_OFF
    }
    /// Data PA = `0x81E77E10`.
    pub const fn data_pa() -> usize {
        PA + DATA_RING_OFF
    }
    /// Header A7 VA = `0x019A5D10`.
    pub const fn header_a7() -> usize {
        A7_VA + RING_OFF
    }
    /// Data A7 VA = `0x019A5E10` (not `0x019B3D10`: that value in issue #65 is
    /// an arithmetic slip, see `path_CD` §5 update).
    pub const fn data_a7() -> usize {
        A7_VA + DATA_RING_OFF
    }
    /// Header DSP VA under QuRT = `0xEC525D10`.
    pub const fn header_dsp() -> usize {
        DSP_VA + RING_OFF
    }
    /// Data DSP VA under QuRT = `0xEC525E10` (the value the RXFE bridge
    /// accepts; `CURRENT_STATE` 2026-11-29 11:35).
    pub const fn data_dsp() -> usize {
        DSP_VA + DATA_RING_OFF
    }

    /// Reject a ring placement that leaves the DSP alias.
    ///
    /// The DSP only maps `0x00000..0x4bfff`; a DMA or a store above it is an
    /// absent leaf (`path_BZ` §1) and the A7-side `+0x4c000` is the reset trap
    /// (`path_BN` §5.4).
    pub fn check_dsp_alias(ring_off: usize, data_size: usize) -> RfResult<()> {
        let end = ring_off
            .checked_add(DATA_OFF)
            .and_then(|v| v.checked_add(data_size))
            .ok_or(RfError::BadArgument)?;
        if end > DSP_ALIAS_SIZE {
            return Err(RfError::BadArgument);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::smem;

    #[test]
    fn addresses_match_the_contract() {
        // path_BN §1/§3, path_BZ §1, path_CD §5 update, CURRENT_STATE 11:35.
        assert_eq!(smem::header_pa(), 0x81E7_7D10);
        assert_eq!(smem::data_pa(), 0x81E7_7E10);
        assert_eq!(smem::header_a7(), 0x019A_5D10);
        assert_eq!(smem::data_a7(), 0x019A_5E10);
        assert_eq!(smem::header_dsp(), 0xEC52_5D10);
        assert_eq!(smem::data_dsp(), 0xEC52_5E10);
        assert_eq!(smem::DATA_RING_OFF, 0x25_E10);
        assert_eq!(smem::REGION, 0x10_100);
        assert_eq!(smem::RING_END, 0x35_E10);
    }

    #[test]
    fn the_ring_fits_the_dsp_alias() {
        assert!(smem::check_dsp_alias(smem::RING_OFF, smem::DATA_SIZE).is_ok());
        // 96 KiB at 0x35e10 would cross 0x4c000 (path_BN, smem-iq-ring).
        assert!(smem::check_dsp_alias(0x35_E10, 0x1_8000).is_err());
        // The 0x4c000 hole is exactly where the alias ends.
        assert_eq!(smem::DSP_ALIAS_SIZE, 0x4C_000);
    }
}
