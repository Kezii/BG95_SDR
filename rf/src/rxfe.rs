//! The RXFE narrowband chain window and the capture bridge.
//!
//! Two register groups with one job (`path_CD` §4/§5, `path_CM` §2, and the
//! register map `svd/specs/mss/rxfe_nb.yaml` + `rxfe_brdg.yaml`):
//!
//! ```text
//! chain  base + chain*0x1000      only NB0 (chain 0) and NB1 (chain 1) exist
//!   +0x014 CH_CFG      RMW bits 11/12; bit 27 tested after power-up
//!   +0x018 CH_MODE     written 8 (or 4 in the short branch): 8- vs 4-word
//!   +0x020 CH_BUF_CFG  written only in the 4-word branch
//!   +0x028 CH_POWER    [28:0] = descriptor address; 0 on teardown
//!   +0x030 CH_STATUS   read-only, never written
//!   +0x034 CH_CTRL     RMW bits 5/7/10 (power-update flag)
//!   +0x0B4 CH_CAPTURE  0x10 arms the IQ chains, 0x11 on the alternate path
//!   +0x0D4 CH_STATUS2  read-only; [15:0] forwarded in an IPC message
//!
//! bridge base + 0x000/0x008  count p0/p1 (complex pairs)
//!            + 0x004/0x00C  dma p0/p1
//!            + 0x040        enable/hold bitmap (level; live 0x03)
//!            + 0x048        busy bitmap (live 0x00 when idle)
//! ```
//!
//! The submit body (`0xD400D208`, resident) is 328 bytes: read `0xF040`, hold
//! `old & ~mask`, poll `0xF048`, write `count`/`dma` per path, then arm
//! `old | (bitmap & mask)`. Three stores are enough when the chain is idle; the
//! body-identical form is four stores plus one poll (`path_CD` §5.1/§5.2).
//!
//! **The arm alone zero-fills.** The RXFE DMA only carries samples when the
//! *source* (the RF request's sample path) is live; the builder writes
//! `0x0B4` and the descriptors, but the caller `0x80071384` writes the source
//! afterwards ([`sample_path_arm`]). Every measured "arm only" boot wrote zeros
//! (`path_CF` 3.3/3.11, `path_CM` §11.6).
//!
//! **The DMA destination is a DSP VA in the stock context** (`0xEC525E10`
//! accepted, `0x81E77E10` rejected synchronously: `CURRENT_STATE` 2026-11-29
//! 11:35, `reports/live/direct_smem_20261129/`). Our own DSP image runs with
//! `MMUEN = 0`, where the same numeric value is a physical address; whether the
//! bridge master accepts a physical address with translation off is **[U]**
//! (see [`AddrView`] and the `iq_path.md` §3.3).

use bg95_pac::offsets::dsp::{rxfe_brdg as brdg_reg, rxfe_nb_nb0 as nb0_reg, rxfe_nb_nb1 as nb1_reg, rxfe_wb_wb0 as wb_reg};

use crate::error::{RfError, RfResult};

/// QuRT virtual base of the RXFE narrowband chain window (`path_BL` §3.2, from `bg95-pac`).
pub const RXFE_NB_BASE_VA: usize = nb0_reg::BASE;
/// Physical base of the same window (`svd/specs/mss/rxfe_nb.yaml`).
pub const RXFE_NB_BASE_PA: usize = nb0_reg::PA_BASE;
/// Chain slots are 4 KiB apart; only NB0/NB1 are implemented.
pub const RXFE_NB_CHAIN_STRIDE: usize = nb1_reg::PA_BASE - nb0_reg::PA_BASE;
/// Implemented chains (`0xEC372000+` is not in the HWIO map).
pub const RXFE_NB_CHAINS: usize = 2;
/// QuRT virtual base of the RXFE bridge (`path_CD` §4, from `bg95-pac`).
pub const RXFE_BRDG_BASE_VA: usize = brdg_reg::BASE;
/// Physical base of the RXFE bridge.
pub const RXFE_BRDG_BASE_PA: usize = brdg_reg::PA_BASE;
/// QuRT virtual base of the wideband block that carries the sample-path
/// start/stop command (`path_CM` §2.3, `0xEC36403C`, from `bg95-pac`).
pub const RXFE_WB_BASE_VA: usize = wb_reg::BASE;
/// Physical base of the wideband block.
pub const RXFE_WB_BASE_PA: usize = wb_reg::PA_BASE;

/// `CH_CAPTURE_0B4 |= 0x10` arms the IQ chains (`path_CF` b4_arm: `0x04` →
/// `0x14`; builder `0x80071AAC` writes it before the submit).
pub const CAPTURE_ARM: u32 = 0x10;
/// `0x11` is the alternate ("normal RF path") variant (`rxfe_nb.yaml`).
pub const CAPTURE_ARM_ALT: u32 = 0x11;

/// Per-chain register offsets, from `bg95-pac` (`svd/specs/mss/rxfe_nb.yaml`).
pub mod ch {
    use bg95_pac::offsets::dsp::rxfe_nb_nb0 as reg;

    /// Channel configuration / status. RMW bits 11 and 12; bit 27 tested.
    pub const CH_CFG_014: usize = reg::CH_CFG_014;
    /// 8-word (or 4-word) transfer selector.
    pub const CH_MODE_018: usize = reg::CH_MODE_018;
    /// Buffer/length word used only in the 4-word branch.
    pub const CH_BUF_CFG_020: usize = reg::CH_BUF_CFG_020;
    /// `[28:0]` = descriptor address; 0 on teardown.
    pub const CH_POWER_028: usize = reg::CH_POWER_028;
    /// Read-only status.
    pub const CH_STATUS_030: usize = reg::CH_STATUS_030;
    /// RMW control bits 5/7/10.
    pub const CH_CTRL_034: usize = reg::CH_CTRL_034;
    /// IQ capture arm: `0x10` (or `0x11`).
    pub const CH_CAPTURE_0B4: usize = reg::CH_CAPTURE_0B4;
    /// Read-only per-chain status; `[15:0]` is what L1 forwards.
    pub const CH_STATUS_0D4: usize = reg::CH_STATUS_0D4;
}

/// Bridge register offsets (`path_CD` §4, `bg95-pac` `svd/specs/mss/rxfe_brdg.yaml`).
pub mod brdg {
    use bg95_pac::offsets::dsp::rxfe_brdg as reg;

    /// `count` for path 0; add `8*path`.
    pub const COUNT: usize = reg::BRDG_PATH_COUNT;
    /// `dma` for path 0; add `8*path`.
    pub const DMA: usize = reg::BRDG_PATH_DMA;
    /// Enable/hold bitmap, one bit per path (level; live `0x03`).
    pub const HOLD_ENABLE_040: usize = reg::BRDG_CTRL_040;
    /// Busy bitmap, one bit per path (live `0x00` when idle).
    pub const BUSY_048: usize = reg::BRDG_STATUS_048;
    /// Telemetry-only words (`path_CD` §4).
    pub const STATUS_044: usize = reg::BRDG_STATUS_044;
    /// Telemetry-only words.
    pub const STATUS_04C: usize = reg::BRDG_HALT_04C;
}

/// Wideband sample-path command registers (`path_CM` §2.3, `bg95-pac` `rxfe_wb.yaml`).
pub mod wb {
    use bg95_pac::offsets::dsp::rxfe_wb_wb0 as reg;

    /// Enable/valid written `1` around the start/stop command.
    pub const ENABLE_040: usize = reg::WB_CFG_040;
    /// Argument written `0xA01` on start.
    pub const ARG_044: usize = reg::WB_CFG_044;
    /// Command: `0x45` = start, `0x44` = stop.
    pub const CMD_03C: usize = reg::WB_CMD_03C;
    /// Start command.
    pub const START: u32 = 0x45;
    /// Stop command.
    pub const STOP: u32 = 0x44;
    /// Argument on start.
    pub const ARG_START: u32 = 0xA01;
}

/// Which address convention a config's bases use.
///
/// The A7's device map is identity, so it uses [`AddrView::Physical`] — but the
/// A7 is **denied** at `0x0437F040` post-MMU (`path_CO` §0), so this crate never
/// assumes an A7 caller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AddrView {
    /// Physical addresses: the DSP image with `MMUEN = 0`.
    Physical,
    /// QuRT virtual addresses: a DSP task under the stock page table.
    DspVirtual,
}

impl AddrView {
    /// Base of chain 0.
    pub const fn chain_base(self) -> usize {
        match self {
            Self::Physical => RXFE_NB_BASE_PA,
            Self::DspVirtual => RXFE_NB_BASE_VA,
        }
    }
    /// Base of the bridge.
    pub const fn bridge_base(self) -> usize {
        match self {
            Self::Physical => RXFE_BRDG_BASE_PA,
            Self::DspVirtual => RXFE_BRDG_BASE_VA,
        }
    }
    /// Base of the wideband command block.
    pub const fn wb_base(self) -> usize {
        match self {
            Self::Physical => RXFE_WB_BASE_PA,
            Self::DspVirtual => RXFE_WB_BASE_VA,
        }
    }
}

/// A configured RXFE capture: which chain/path, how many pairs, where the DMA
/// writes, and the chain-window values the stock code programs.
///
/// The `0x030` field is the only read-only one: it is carried so a caller can
/// log the last observed status next to the config it used, and is never
/// written by any helper here.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RxfeConfig {
    /// Address convention for all bases.
    pub view: AddrView,
    /// NB chain (0 or 1; only those two exist).
    pub chain: u8,
    /// Bridge/descriptor path (0 or 1).
    pub path: u8,
    /// Complex pairs; the proven values are `0x300` (one descriptor) and
    /// `0x1000` (the FTM hard cap).
    pub count_pairs: u16,
    /// DMA destination in `view`'s convention.
    pub dma: u32,
    /// `+0x014` value (the stock RMW clears bits 11/12).
    pub ch_cfg_014: u32,
    /// `+0x018`: 8 (or 4 in the short branch).
    pub ch_mode_018: u16,
    /// `+0x020` (4-word branch only; 0 in the 8-word branch).
    pub ch_buf_cfg_020: u32,
    /// `+0x028`, the descriptor address the caller writes after the builder.
    pub ch_power_028: u32,
    /// `+0x030`, read-only snapshot (never written).
    pub ch_status_030: u32,
    /// `+0x034` RMW control.
    pub ch_ctrl_034: u32,
    /// `+0x0B4`: [`CAPTURE_ARM`] (or [`CAPTURE_ARM_ALT`]).
    pub capture_0b4: u32,
}

impl RxfeConfig {
    /// The 1 MiB FTM hard cap in pairs (`path_BM` §7.1: `RFLTE_IQ_MAX_SAMPLES`).
    pub const MAX_PAIRS: u16 = 0x1000;

    /// Base of this config's chain.
    pub const fn chain_base(&self) -> usize {
        self.view.chain_base() + self.chain as usize * RXFE_NB_CHAIN_STRIDE
    }
    /// Base of the bridge.
    pub const fn bridge_base(&self) -> usize {
        self.view.bridge_base()
    }
    /// `0xF000 + 8*path`.
    pub const fn count_addr(&self) -> usize {
        self.bridge_base() + brdg::COUNT + 8 * self.path as usize
    }
    /// `0xF004 + 8*path`.
    pub const fn dma_addr(&self) -> usize {
        self.bridge_base() + brdg::DMA + 8 * self.path as usize
    }
    /// `0xF040`.
    pub const fn hold_enable_addr(&self) -> usize {
        self.bridge_base() + brdg::HOLD_ENABLE_040
    }
    /// `0xF048`.
    pub const fn busy_addr(&self) -> usize {
        self.bridge_base() + brdg::BUSY_048
    }
    /// `chain_base + 0x0B4`.
    pub const fn capture_addr(&self) -> usize {
        self.chain_base() + ch::CH_CAPTURE_0B4
    }
    /// The path's bit in the bridge bitmap.
    pub const fn path_bit(&self) -> u32 {
        1 << self.path
    }

    /// Is this destination inside a range the stock bridge accepted as a VA?
    ///
    /// Measured policy (`sim/radio/registers.json`, `direct_smem` b1/b4):
    /// identity DDR `0x80000000..=0x812FFFFF` and the SMEM alias
    /// `0xEC500000..=0xEC54BFFF` are accepted; `0x81E77E10` (a PA used as a VA)
    /// is rejected synchronously. With [`AddrView::Physical`] there is no
    /// measured rule (MMU off) and this returns `true`.
    pub fn dma_is_accepted(&self) -> bool {
        match self.view {
            AddrView::Physical => true,
            AddrView::DspVirtual => {
                matches!(self.dma, 0x8000_0000..=0x812F_FFFF | 0xEC50_0000..=0xEC54_BFFF)
            }
        }
    }

    /// Validate the frozen parts of the config.
    pub fn validate(&self) -> RfResult<()> {
        if self.chain as usize >= RXFE_NB_CHAINS || self.path > 1 {
            return Err(RfError::BadArgument);
        }
        if self.count_pairs == 0 || self.count_pairs > Self::MAX_PAIRS {
            return Err(RfError::BadArgument);
        }
        if self.dma == 0 || self.dma % 4 != 0 {
            return Err(RfError::BadArgument);
        }
        if self.ch_mode_018 != 4 && self.ch_mode_018 != 8 {
            return Err(RfError::BadArgument);
        }
        if self.capture_0b4 & CAPTURE_ARM == 0 {
            return Err(RfError::BadArgument);
        }
        if !self.dma_is_accepted() {
            return Err(RfError::BadArgument);
        }
        Ok(())
    }

    /// The 16-byte descriptor the stock submit body consumes: `{u8 flag, u8
    /// path, u16 pad, u32 count, u32 dma, u32 pad2}` (`path_CD` §3/§5.3).
    pub fn descriptor(&self) -> [u8; 16] {
        let mut d = [0u8; 16];
        d[0] = 1;
        d[1] = self.path;
        d[4..8].copy_from_slice(&(self.count_pairs as u32).to_le_bytes());
        d[8..12].copy_from_slice(&self.dma.to_le_bytes());
        d
    }
}

/// One store in the source-arm sequence.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ArmStep {
    /// Which block the offset is relative to.
    pub base: RegBase,
    /// Register offset.
    pub offset: usize,
    /// What to do.
    pub op: ArmOp,
}

/// Which block an [`ArmStep`] targets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RegBase {
    /// The selected RXFE NB chain window.
    Chain,
    /// The wideband sample-path command block (`0xEC364000`).
    Wideband,
}

/// The operation of one [`ArmStep`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ArmOp {
    /// Write the word.
    Write(u32),
    /// Read-modify-write: clear these bits.
    ClearBits(u32),
}

/// The stock **source-arm** order: what `0x80071384` writes *after* the builder
/// returns, i.e. what the b2–b11 payloads omitted when they zero-filled.
///
/// Evidence: `path_CM` §2.3 (the three-branch disassembly). The order matters:
/// the stock code arms `0x0B4` before it writes `0x028`, so the first arm is
/// predicted to zero-fill and a second one to carry samples (`CURRENT_STATE`
/// 2026-10-25, `path_CM` §11.6). `dma` is the same destination word that goes
/// into the bridge.
pub const fn sample_path_arm(dma: u32) -> [ArmStep; 7] {
    [
        ArmStep {
            base: RegBase::Chain,
            offset: ch::CH_CFG_014,
            op: ArmOp::ClearBits(0x1000),
        },
        ArmStep {
            base: RegBase::Chain,
            offset: ch::CH_POWER_028,
            op: ArmOp::Write(dma),
        },
        ArmStep {
            base: RegBase::Chain,
            offset: ch::CH_CFG_014,
            op: ArmOp::ClearBits(0x0800),
        },
        ArmStep {
            base: RegBase::Chain,
            offset: ch::CH_MODE_018,
            op: ArmOp::Write(8),
        },
        ArmStep {
            base: RegBase::Wideband,
            offset: wb::ENABLE_040,
            op: ArmOp::Write(1),
        },
        ArmStep {
            base: RegBase::Wideband,
            offset: wb::ARG_044,
            op: ArmOp::Write(wb::ARG_START),
        },
        ArmStep {
            base: RegBase::Wideband,
            offset: wb::CMD_03C,
            op: ArmOp::Write(wb::START),
        },
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg(view: AddrView) -> RxfeConfig {
        RxfeConfig {
            view,
            chain: 0,
            path: 0,
            count_pairs: 0x300,
            dma: 0xEC52_5E10,
            ch_cfg_014: 0,
            ch_mode_018: 8,
            ch_buf_cfg_020: 0,
            ch_power_028: 0xEC52_5E10,
            ch_status_030: 0,
            ch_ctrl_034: 0,
            capture_0b4: CAPTURE_ARM,
        }
    }

    #[test]
    fn the_register_offsets_are_the_ones_in_the_map() {
        assert_eq!(ch::CH_CFG_014, 0x014);
        assert_eq!(ch::CH_MODE_018, 0x018);
        assert_eq!(ch::CH_POWER_028, 0x028);
        assert_eq!(ch::CH_STATUS_030, 0x030);
        assert_eq!(ch::CH_CTRL_034, 0x034);
        assert_eq!(ch::CH_CAPTURE_0B4, 0x0B4);
        assert_eq!(brdg::HOLD_ENABLE_040, 0x040);
        assert_eq!(brdg::BUSY_048, 0x048);
        assert_eq!(RXFE_NB_BASE_VA, 0xEC37_0000);
        assert_eq!(RXFE_NB_BASE_PA, 0x0437_0000);
        assert_eq!(RXFE_BRDG_BASE_VA, 0xEC37_F000);
        assert_eq!(RXFE_BRDG_BASE_PA, 0x0437_F000);
        assert_eq!(RXFE_NB_CHAIN_STRIDE, 0x1000);
    }

    #[test]
    fn a_view_does_not_shift_the_offsets() {
        let va = cfg(AddrView::DspVirtual);
        let pa = cfg(AddrView::Physical);
        assert_eq!(va.chain_base(), 0xEC37_0000);
        assert_eq!(pa.chain_base(), 0x0437_0000);
        assert_eq!(va.capture_addr(), 0xEC37_00B4);
        assert_eq!(pa.capture_addr(), 0x0437_00B4);
        assert_eq!(va.count_addr(), 0xEC37_F000);
        assert_eq!(va.dma_addr(), 0xEC37_F004);
        let cfg1 = RxfeConfig { chain: 1, path: 1, ..va };
        assert_eq!(cfg1.chain_base(), 0xEC37_1000);
        assert_eq!(cfg1.count_addr(), 0xEC37_F008);
        assert_eq!(cfg1.dma_addr(), 0xEC37_F00C);
        assert_eq!(cfg1.path_bit(), 2);
    }

    #[test]
    fn the_arm_bit_and_the_source_order_are_frozen() {
        // b4_arm: 0xEC3700B4 read 0x04, wrote 0x14 (path_CF §3.3).
        assert_eq!(0x04 | CAPTURE_ARM, 0x14);
        let s = sample_path_arm(0xEC52_5E10);
        assert_eq!(s.len(), 7);
        assert_eq!(s[0].offset, ch::CH_CFG_014);
        assert_eq!(s[0].op, ArmOp::ClearBits(0x1000));
        assert_eq!(s[1].offset, ch::CH_POWER_028);
        assert_eq!(s[1].op, ArmOp::Write(0xEC52_5E10));
        assert_eq!(s[2].op, ArmOp::ClearBits(0x0800));
        assert_eq!(s[3].op, ArmOp::Write(8));
        assert_eq!(s[4].base, RegBase::Wideband);
        assert_eq!(s[4].offset, wb::ENABLE_040);
        assert_eq!(s[4].op, ArmOp::Write(1));
        assert_eq!(s[5].op, ArmOp::Write(0xA01));
        assert_eq!(s[6].offset, wb::CMD_03C);
        assert_eq!(s[6].op, ArmOp::Write(0x45));
    }

    #[test]
    fn validation_rejects_the_known_mistakes() {
        let ok = cfg(AddrView::DspVirtual);
        assert_eq!(ok.validate(), Ok(()));
        assert_eq!(RxfeConfig { chain: 2, ..ok }.validate(), Err(RfError::BadArgument));
        assert_eq!(RxfeConfig { path: 2, ..ok }.validate(), Err(RfError::BadArgument));
        assert_eq!(RxfeConfig { count_pairs: 0, ..ok }.validate(), Err(RfError::BadArgument));
        assert_eq!(
            RxfeConfig { count_pairs: 0x1001, ..ok }.validate(),
            Err(RfError::BadArgument)
        );
        assert_eq!(RxfeConfig { ch_mode_018: 5, ..ok }.validate(), Err(RfError::BadArgument));
        assert_eq!(RxfeConfig { capture_0b4: 0, ..ok }.validate(), Err(RfError::BadArgument));
        assert_eq!(RxfeConfig { dma: 0, ..ok }.validate(), Err(RfError::BadArgument));
        assert_eq!(RxfeConfig { dma: 0xEC52_5E11, ..ok }.validate(), Err(RfError::BadArgument));
    }

    #[test]
    fn the_dma_policy_encodes_the_measured_reject() {
        let va = cfg(AddrView::DspVirtual);
        // Accepted: identity DDR and the SMEM alias.
        assert!(RxfeConfig { dma: 0x8055_34B0, ..va }.dma_is_accepted());
        assert!(va.dma_is_accepted());
        // Rejected: a PA used as a VA (direct_smem b1_direct).
        assert!(!RxfeConfig { dma: 0x81E7_7E10, ..va }.dma_is_accepted());
        assert_eq!(
            RxfeConfig { dma: 0x81E7_7E10, ..va }.validate(),
            Err(RfError::BadArgument)
        );
        // With MMU off there is no measured rule; the config must not pretend.
        assert!(RxfeConfig { dma: 0x81E7_7E10, ..cfg(AddrView::Physical) }.dma_is_accepted());
    }

    #[test]
    fn the_descriptor_bytes_are_the_stock_layout() {
        // path_CD §3: {u8 flag, u8 path, u16 pad, u32 count, u32 dma, u32 pad2}
        let d = cfg(AddrView::DspVirtual).descriptor();
        assert_eq!(
            d,
            [
                0x01, 0x00, 0x00, 0x00, // flag, path, pad
                0x00, 0x03, 0x00, 0x00, // count 0x300
                0x10, 0x5E, 0x52, 0xEC, // dma 0xEC525E10
                0x00, 0x00, 0x00, 0x00, // pad2
            ]
        );
        assert_eq!(d.len(), 0x10);
    }
}
