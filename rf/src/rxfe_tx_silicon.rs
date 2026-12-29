//! Silicon baseband I/Q datapath register definitions, format unpackers,
//! `RXFE` capture controller, `MEMPOOL` reader, `TX_TOP` fail-safe burst
//! writer, and `UNIV_STMR` / `VSTMR` timestamp synchronization for the
//! Qualcomm MDM9205 (Quectel BG95-M3).
//!
//! # Design & Provenance
//!
//! * **`no_std`, zero allocation, zero `unsafe`**, fully self-contained so it
//!   can be compiled and unit-tested standalone via:
//!   `rustc --crate-type lib --edition 2021 --test rf/src/rxfe_tx_silicon.rs`
//! * Every register address and bitfield is backed by the ground-truth audit in
//!   `bg95-sdr-fw/docs/RXFE_TXTOP_IQ_CAPTURE_MAP.md` (`[P]` proven from
//!   `qdsp6sw.elf` / `d4_clade.elf` / live silicon / live QEMU `AT+CFUN=1`
//!   ONLINE trace; `[S]` sibling/SVD; `[I]` QEMU/BG95SDR accelerator model).
//! * **Fail-safe TX interlock:** `TX_TOP` and `DACC` remain muted and PA bias
//!   stays OFF unless explicitly armed via [`tx_top::TxSafetyInterlock`].
//! * **Silicon hazard guard:** `RXFE_NBn +0x080` resets live silicon if probed
//!   outside a cold RXLM init sequence (`path_BL` §5); [`rxfe_nb`] refuses
//!   writes to `+0x080` unless `allow_cold_init_080` is explicitly set.

#![forbid(unsafe_code)]
#![deny(missing_docs)]

/// Constant offset from physical address to QuRT DSP virtual address across
/// `MSS_TOP` (`qdsp6sw.elf` BaseMap row 24 `0x80338BE0`, `[P]`, from `bg95-pac`).
pub const MSS_TOP_PA_TO_VA: usize = bg95_pac::MSS_VA_TO_PA_DELTA;

/// Physical base of `GCC` (`CLK_CTL`, `[P]`, from `bg95-pac`).
pub const GCC_BASE_PA: usize = bg95_pac::offsets::a7::gcc::BASE;
/// Physical base of `QTMR_F0_0` (19.2 MHz 56-bit timer, `[P]`, from `bg95-pac`).
pub const QTMR_F0_BASE_PA: usize = bg95_pac::offsets::dsp::mss_qtmr_f0::PA_BASE;
/// Physical base of `MSS_PERPH` (`MCPM` + `MSS_MODEM_CLK`, `[P]`, from `bg95-pac`).
pub const MSS_PERPH_BASE_PA: usize = bg95_pac::offsets::dsp::mss_perph::PA_BASE;
/// Physical base of `MANTICORE_ADC` (RX ADC interface, `[P]`, from `bg95-pac`).
pub const MANTICORE_ADC_BASE_PA: usize = bg95_pac::offsets::dsp::mss_adc::PA_BASE;
/// Physical base of `MSS_TXDAC_COMP` (`DACC`, `[P]`, from `bg95-pac`).
pub const DACC_BASE_PA: usize = bg95_pac::offsets::dsp::mss_vstmr_dacc::PA_BASE;
/// Physical base of `UNIV_STMR` (`VSTMR` 19.2 MHz HW timer, BaseMap row 76, `[P]`, from `bg95-pac`).
pub const UNIV_STMR_BASE_PA: usize = bg95_pac::offsets::dsp::univ_stmr::PA_BASE;
/// Physical base of `MEMPOOL_PHY` sample-RAM aperture (`[I]`, from `bg95-pac`).
pub const MEMPOOL_PHY_BASE_PA: usize = bg95_pac::offsets::dsp::mempool_phy::PA_BASE;
/// Physical base of `RXFE` top container (128 KiB, `[P]`, from `bg95-pac`).
pub const RXFE_BASE_PA: usize = bg95_pac::offsets::dsp::rxfe_top_cfg::PA_BASE;
/// Physical base of `TX_TOP` container (64 KiB, `[P]`, from `bg95-pac`).
pub const TX_TOP_BASE_PA: usize = bg95_pac::offsets::dsp::tx::PA_BASE;

/// Errors returned by silicon baseband datapath operations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SiliconError {
    /// Invalid chain, bank, alignment, length, or register parameter.
    BadArgument,
    /// DMA destination violates the address-view / window policy.
    RejectedDmaDest,
    /// Hardware engine remained busy after bounded poll iterations.
    BusyTimeout,
    /// Attempted to access the live-silicon reset hazard `RXFE_NBn +0x080`.
    HazardOffset080,
    /// TX operation refused because the TX safety interlock is muted.
    TxMuted,
    /// PA bias enable refused because PA bias was not explicitly authorized.
    PaBiasLocked,
    /// Output slice too small to hold the unpacked/packed samples.
    BufferTooSmall,
    /// Sample ring has no unread samples available.
    Empty,
}

/// Result alias for silicon baseband operations.
pub type SiliconResult<T> = Result<T, SiliconError>;

/// Address space convention for MMIO bases and DMA destinations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SiliconAddrView {
    /// Physical addresses (`SYSCFG.MMUEN = 0`, bare-metal DSP image).
    Physical,
    /// QuRT virtual addresses (`VA = PA + 0xE8000000` for `MSS_TOP`).
    DspVirtual,
}

impl SiliconAddrView {
    /// Translate a physical address in `MSS_TOP` (`0x04000000..0x047FFFFF`)
    /// into this view's address.
    pub const fn mss_addr(self, pa: usize) -> usize {
        match self {
            Self::Physical => pa,
            Self::DspVirtual => pa.wrapping_add(MSS_TOP_PA_TO_VA),
        }
    }

    /// Translate a physical address in `GCC` (`0x01800000..0x018FFFFF`)
    /// into this view's address (`VA = 0xE1800000` under QuRT `[P]`).
    pub const fn gcc_addr(self, pa: usize) -> usize {
        match self {
            Self::Physical => pa,
            Self::DspVirtual => pa.wrapping_add(0xE000_0000),
        }
    }

    /// Check whether a 32-bit DMA destination is accepted by `RXFE_BRDG`.
    ///
    /// Under QuRT (`DspVirtual`), silicon accepts DSP DDR
    /// `0x80000000..=0x812FFFFF` and the SMEM alias `0xEC500000..=0xEC54BFFF`,
    /// synchronously rejecting SMEM PA `0x81E00000..=0x81FFFFFF` (`[P]`).
    /// Under `Physical` (`MMUEN = 0`), DSP DDR and SMEM PA
    /// `0x81E52000..=0x81E9DFFF` (76-page alias extent) are valid `[I]`.
    pub const fn brdg_dma_accepted(self, dma: u32) -> bool {
        if dma == 0 || (dma & 3) != 0 {
            return false;
        }
        match self {
            Self::DspVirtual => {
                matches!(dma, 0x8000_0000..=0x812F_FFFF | 0xEC50_0000..=0xEC54_BFFF)
            }
            Self::Physical => {
                matches!(dma, 0x8000_0000..=0x812F_FFFF | 0x81E5_2000..=0x81E9_DFFF)
            }
        }
    }

    /// Check whether a 32-bit DMA destination fits `NBn_CH_POWER_028[28:0]`.
    ///
    /// Because the field is 29 bits and reconstructs `0x80000000 | field`,
    /// only DSP DDR `0x80000000..=0x812FFFFF` is expressible (`[P]`).
    pub const fn nb_ch_dma_accepted(self, dma: u32) -> bool {
        let _ = self;
        (dma & 3) == 0 && matches!(dma, 0x8000_0000..=0x812F_FFFF)
    }
}

/// Abstract 32-bit little-endian MMIO register bus (enables pure `no_std`
/// hardware abstraction and deterministic host unit testing without `unsafe`).
pub trait MmioBus {
    /// Read one 32-bit word at `addr`.
    fn read32(&self, addr: usize) -> u32;
    /// Write one 32-bit word `val` to `addr`.
    fn write32(&mut self, addr: usize, val: u32);

    /// Read-modify-write helper: `(read & !clear_mask) | set_mask`.
    fn rmw32(&mut self, addr: usize, clear_mask: u32, set_mask: u32) -> u32 {
        let old = self.read32(addr);
        let next = (old & !clear_mask) | set_mask;
        self.write32(addr, next);
        next
    }
}

/// Proven L2VIC interrupt numbers from `qdsp6sw.elf` `0x80333844` (`[P]`).
pub mod irq {
    /// `rxfe_wbpwr0_irq` — Wideband chain 0 power ready.
    pub const RXFE_WBPWR0: u16 = 24;
    /// `ccs_swi_irq_ch0` — CCS Cortex-M3 channel 0 IPC.
    pub const CCS_SWI_CH0: u16 = 27;
    /// `ccs_swi_irq_ch1` — CCS Cortex-M3 TQ0 completion.
    pub const CCS_SWI_CH1: u16 = 28;
    /// `vfr_irq_mux_out0` — Virtual Frame Reference 0.
    pub const VFR0: u16 = 60;
    /// `vfr_irq_mux_out1` — Virtual Frame Reference 1.
    pub const VFR1: u16 = 61;
    /// `rxfe_wrt_trig0_irq` — NB0 sample-capture DMA write trigger.
    pub const RXFE_WRT_TRIG0: u16 = 140;
    /// `rxfe_wrt_trig1_irq` — NB1 sample-capture DMA write trigger.
    pub const RXFE_WRT_TRIG1: u16 = 146;
    /// `rxfe_nbpwr0_irq` — NB0 power/RSSI measurement ready.
    pub const RXFE_NBPWR0: u16 = 147;
    /// `rxfe_nbpwr1_irq` — NB1 power/RSSI measurement ready.
    pub const RXFE_NBPWR1: u16 = 153;
    /// `tx_error_irq` — TX pipeline error.
    pub const TX_ERROR: u16 = 156;
    /// `tx_axi_wr_done_irq` — TX AXI burst-write done.
    pub const TX_AXI_WR_DONE: u16 = 157;
    /// `tx_debug_irq` — TX debug event.
    pub const TX_DEBUG: u16 = 158;
    /// `tx_ahb_err_irq` — TX AHB bus error.
    pub const TX_AHB_ERR: u16 = 159;
    /// `tx_axi_reader_0_done_irq` — TX AXI reader channel 0 complete.
    pub const TX_AXI_READER_0_DONE: u16 = 163;
    /// `demback_cchp_engine_done_evt` — CCHP K=7 Viterbi done.
    pub const DEMBACK_CCHP_DONE: u16 = 188;
    /// `tdec_evt_irq` — TDEC Turbo/CRC done.
    pub const TDEC_EVT: u16 = 192;
}

/// RXFE / TXDAC clock and reset registers (`GCC`, `MCPM`, `MSS_MODEM_CLK`,
/// `MANTICORE_ADC`, `[P]` from `d4_clade.elf` `0xD4344DC4`, `0xD43456E4`,
/// `0xD400D670`).
pub mod rxfe_clk {
    use bg95_pac::offsets::a7::gcc as gcc_reg;
    use bg95_pac::offsets::dsp::{mss_adc as adc_reg, mss_perph as perph_reg};

    use super::{MmioBus, SiliconAddrView, SiliconError, SiliconResult, GCC_BASE_PA, MANTICORE_ADC_BASE_PA, MSS_PERPH_BASE_PA};

    /// `GCC_MSS_GPLL_ENA_VOTE` offset from `GCC_BASE_PA`.
    pub const GCC_MSS_GPLL_ENA_VOTE: usize = gcc_reg::GCC_MSS_GPLL_ENA_VOTE;
    /// `GCC_MSS_CLOCK_BRANCH_ENA_VOTE` offset from `GCC_BASE_PA`.
    pub const GCC_MSS_CLOCK_BRANCH_ENA_VOTE: usize = gcc_reg::GCC_MSS_CLOCK_BRANCH_ENA_VOTE;
    /// `GCC_MSS_CFG_AHB_CBCR` offset from `GCC_BASE_PA`.
    pub const GCC_MSS_CFG_AHB_CBCR: usize = gcc_reg::GCC_MSS_CFG_AHB_CBCR;
    /// `GCC_MSS_Q6_BIMC_AXI_CBCR` offset from `GCC_BASE_PA`.
    pub const GCC_MSS_Q6_BIMC_AXI_CBCR: usize = gcc_reg::GCC_MSS_Q6_BIMC_AXI_CBCR;

    /// `MCPM_CTRL` offset from `MSS_PERPH_BASE_PA`.
    pub const MCPM_CTRL: usize = perph_reg::MCPM_ENABLE;
    /// `MCPM_ACK` offset from `MSS_PERPH_BASE_PA` (write `1`, poll `bit 16`).
    pub const MCPM_ACK: usize = perph_reg::MSS_POWER;
    /// `MCPM_ACK` completion bit (`1 << 16`).
    pub const MCPM_ACK_DONE: u32 = 1 << 16;

    /// `MSS_MODEM_CLK` RXFE branch CBCR 0 (`0x041811C4`, `bit 0` EN, `bit 31` OFF).
    pub const MODEM_RXFE_CBCR0: usize = perph_reg::CLK_ADC_BCR;
    /// `MSS_MODEM_CLK` RXFE branch CBCR 1 (`0x041811C8`, written by `0xD4344DE4`).
    pub const MODEM_RXFE_CBCR1: usize = perph_reg::CLK_ADC_CBCR;
    /// `MSS_MODEM_CLK` TX clock config (`0x041811F4`, RMW in `0xD4345744`).
    pub const MODEM_TX_CLK_CFG: usize = perph_reg::MODEM_TX_CLK_CFG;
    /// `MSS_MODEM_CLK` TXDAC clock enable (`0x041811F8`, written `1` in `0xD4345C38`).
    pub const MODEM_TXDAC_CLK_EN: usize = perph_reg::MODEM_TXDAC_CLK_EN;
    /// `MSS_MODEM_CLK` RXFE root clock command (`0x04181250`, `bit 0` UPDATE).
    pub const MODEM_RXFE_CMD_RCGR: usize = perph_reg::CLK_ADC_CMD_RCGR;
    /// `MSS_MODEM_CLK` RXFE root clock config (`0x04181254`, `mask 0x71F`).
    pub const MODEM_RXFE_CFG_RCGR: usize = perph_reg::CLK_ADC_CFG_RCGR;

    /// `MANTICORE_ADC` control/config offsets (`0x041A1000`, `0xD4344DF0`).
    pub const ADC_CTRL_00: usize = adc_reg::ADC_CTRL_00;
    /// `MANTICORE_ADC` config 1 (`+0x04`).
    pub const ADC_CFG_04: usize = adc_reg::ADC_CFG_04;
    /// `MANTICORE_ADC` config 2 (`+0x08`).
    pub const ADC_CFG_08: usize = adc_reg::ADC_CFG_08;
    /// `MANTICORE_ADC` status (`+0x14`, read in `0xD400D714`).
    pub const ADC_STATUS_14: usize = adc_reg::ADC_PWR_ON_14;
    /// `MANTICORE_ADC` timing 0 (`+0x34`).
    pub const ADC_TIMING_34: usize = adc_reg::ADC_CAL_DITHER_34;
    /// `MANTICORE_ADC` timing 1 (`+0x38`).
    pub const ADC_TIMING_38: usize = adc_reg::ADC_TIMING_38;

    /// Build a `CFG_RCGR` word (`SRC_SEL[10:8]`, `SRC_DIV[4:0]`, mask `0x71F`).
    pub const fn build_cfg_rcgr(src_sel: u8, src_div: u8) -> u32 {
        (((src_sel as u32) & 0x7) << 8) | ((src_div as u32) & 0x1F)
    }

    /// Enable the RXFE root and branch clocks (`MCPM_ACK` -> `CFG_RCGR` ->
    /// `CMD_RCGR` -> `CBCR0/1` -> `GCC_MSS_CFG_AHB_CBCR`).
    pub fn enable_rxfe_clocks<B: MmioBus>(
        bus: &mut B,
        view: SiliconAddrView,
        src_sel: u8,
        src_div: u8,
        poll_limit: u32,
    ) -> SiliconResult<()> {
        let perph = view.mss_addr(MSS_PERPH_BASE_PA);
        let gcc = view.gcc_addr(GCC_BASE_PA);

        // 1. Ensure MSS AHB fabric branch is enabled.
        bus.rmw32(gcc + GCC_MSS_CFG_AHB_CBCR, 0, 1);

        // 2. Handshake MCPM_ACK (0x0418009C write 1, poll bit 16).
        bus.write32(perph + MCPM_ACK, 1);
        let mut acked = false;
        for _ in 0..poll_limit {
            if (bus.read32(perph + MCPM_ACK) & MCPM_ACK_DONE) != 0 {
                acked = true;
                break;
            }
        }
        if !acked {
            return Err(SiliconError::BusyTimeout);
        }

        // 3. Configure RXFE RCGR, de-assert clk_adc BCR reset (0x041811C4 bit 0 = 0!),
        //    and enable clk_adc CBCR (0x041811C8 bit 0 = 1) (d4_clade 0xD434553C..5B4).
        bus.write32(perph + MODEM_RXFE_CFG_RCGR, build_cfg_rcgr(src_sel, src_div));
        let cmd = bus.read32(perph + MODEM_RXFE_CMD_RCGR);
        bus.write32(perph + MODEM_RXFE_CMD_RCGR, (cmd & 0x8000_0000) | 0x3); // ROOT_EN | UPDATE
        for _ in 0..poll_limit {
            if (bus.read32(perph + MODEM_RXFE_CMD_RCGR) & 1) == 0 {
                break;
            }
        }
        // 0x041811C4 is clk_adc BCR (Block Reset): CLEAR bit 0 to release reset!
        let bcr = bus.read32(perph + MODEM_RXFE_CBCR0);
        bus.write32(perph + MODEM_RXFE_CBCR0, bcr & 0x8000_0000);
        // 0x041811C8 is clk_adc CBCR: SET bit 0 to enable clock branch!
        let cbcr = bus.read32(perph + MODEM_RXFE_CBCR1);
        bus.write32(perph + MODEM_RXFE_CBCR1, (cbcr & 0x8000_0000) | 1);
        for _ in 0..poll_limit {
            if (bus.read32(perph + MODEM_RXFE_CBCR1) & 0x8000_0000) == 0 {
                break;
            }
        }

        // 4. Touch ADC base status to ensure interface responds.
        let _ = bus.read32(view.mss_addr(MANTICORE_ADC_BASE_PA) + ADC_STATUS_14);
        Ok(())
    }
}

/// `RXFE_TOP_CFG` (`PA 0x04360000`, DSP VA `0xEC360000`, 4 KiB) registers (`[P]`).
pub mod rxfe_top {
    use bg95_pac::offsets::dsp::rxfe_top_cfg as reg;

    /// Offset of `RXFE_TOP_CFG` inside `RXFE`.
    pub const SUBBLOCK_OFF: usize = 0;
    /// Global RXFE enable (`bit 0 = 1`; live `W:0x1`).
    pub const TOP_EN_000: usize = reg::TOP_EN_000;
    /// ADC-to-WB0 input enable/mux (`+0x004 + 4*adc_idx`; live `W:0x1`).
    pub const ADC_MUX_004: usize = reg::ADC_MUX_004;
    /// Per-WB top state/reset (`+0x018 + 4*wb_idx`; live `W:0x0`).
    pub const TOP_WB_STATE_018: usize = reg::TOP_STATE_CTRL_018;
    /// Per-NB / per-bit clear array (`+0x02C + 4*n`; live `W:0x0`).
    pub const TOP_NB_CLEAR_02C: usize = reg::TOP_CLEAR_02C;
    /// Top status register (`mask 0x187`, `0xD400D764`).
    pub const TOP_STATUS_04C: usize = reg::TOP_STATUS_04C;
    /// Shifted ADC routing word (`live W:0x0`).
    pub const TOP_ADC_SEL_050: usize = reg::TOP_ADC_SEL_050;
    /// Top 32-bit status word (`0xD400D770`).
    pub const TOP_STATUS_084: usize = reg::TOP_STATUS_084;
    /// Top config 0 (`mask 0x61`, live `W:0x0`).
    pub const TOP_CFG_090: usize = reg::TOP_CFG_090;
    /// Top config 1 (`mask 0x3C7`, live `W:0x0`).
    pub const TOP_CFG_094: usize = reg::TOP_CFG_094;
    /// Top config 2 (live `W:0x0`).
    pub const TOP_CFG_098: usize = reg::TOP_CFG_098;
    /// Top clock/rate mode (`[10:0]`, RMW mask `0x60E`, live `0x60C` for LTE / `0x406` GSM).
    pub const TOP_CLK_MODE_09C: usize = reg::TOP_CLK_MODE_09C;

    /// RMW update mask for `TOP_CLK_MODE_09C` (`0xD4344C84`).
    pub const TOP_CLK_MODE_UPDATE_MASK: u32 = 0x0000_060E;
    /// Preserved mask for `TOP_CLK_MODE_09C` (`0xD4344C7C`).
    pub const TOP_CLK_MODE_KEEP_MASK: u32 = 0x0000_01F1;
    /// Proven LTE / 5 MHz `TOP_CLK_MODE_09C` value (RXLM Entry 3 & live `AT+CFUN=1`).
    pub const TOP_CLK_MODE_LTE_5MHZ: u32 = 0x0000_060C;
    /// Proven GSM / narrowband `TOP_CLK_MODE_09C` value (RXLM Entries 0, 5..13).
    pub const TOP_CLK_MODE_GSM: u32 = 0x0000_0406;

    /// Compute the RMW result for `TOP_CLK_MODE_09C` matching `0xD4344C78..C88`.
    pub const fn rmw_top_clk_mode(old: u32, desired: u32) -> u32 {
        (old & TOP_CLK_MODE_KEEP_MASK) | (desired & TOP_CLK_MODE_UPDATE_MASK)
    }
}

/// `RXFE_WB_WB0` (`PA 0x04364000`, DSP VA `0xEC364000`, 4 KiB) registers (`[P]`).
pub mod rxfe_wb {
    use bg95_pac::offsets::dsp::{rxfe_top_cfg as top_reg, rxfe_wb_wb0 as reg};

    /// Offset of `RXFE_WB_WB0` inside `RXFE`.
    pub const SUBBLOCK_OFF: usize = reg::PA_BASE - top_reg::PA_BASE;
    /// WB0 control, soft-reset, enable & mailbox doorbell (`1 -> 3 -> 1 -> 0x8D`).
    pub const WB_CTRL_000: usize = reg::WB_MBOX_CTRL_000;
    /// WB0 mode (`0` init, `2` RF request).
    pub const WB_MODE_004: usize = reg::WB_MBOX_004;
    /// WB0 status (`bit 2` = PORT_BUSY, `[2:0]` status).
    pub const WB_STATUS_008: usize = reg::WB_STATUS_008;
    /// WB0 context base offset.
    pub const WB_CTX_BASE_00C: usize = reg::WB_STATUS_00C;
    /// WB0 status word (`mask 0x07007FFF`).
    pub const WB_STAT_010: usize = reg::WB_STAT_010;
    /// WBDC / ADC front-end config (`bit 0` EN, `bit 1` mode, `[4:2]` preserved).
    pub const WB_DCOC_CFG_018: usize = reg::WB_CFG_018;
    /// WBDC gain/step.
    pub const WB_DCOC_GAIN_01C: usize = reg::WB_CFG_01C;
    /// WBDC I accumulator / mask (`0x7FF` RF path).
    pub const WB_DCOC_EST_I_020: usize = reg::WB_CFG_020;
    /// WBDC Q accumulator / mask (`0xFFF` RF path).
    pub const WB_DCOC_EST_Q_024: usize = reg::WB_CFG_024;
    /// WB0 power / threshold (`0` init; QEMU measured mean power `[I]`).
    pub const WB_POWER_028: usize = reg::WB_POWER_028;
    /// WB0 status read 4x per submit.
    pub const WB_STATUS_02C: usize = reg::WB_STATUS_02C;
    /// WB0 measurement base value.
    pub const WB_MEAS_034: usize = reg::WB_MEAS_034;
    /// WB0 decimation & WBDC config (live `0x1345` LTE, `0x0891` GSM).
    pub const WB_DECIM_CFG_038: usize = reg::WB_DECIM_CFG_038;
    /// WB0 command (`0x80` init, `0x45` START, `0x44` STOP).
    pub const WB_CMD_03C: usize = reg::WB_CMD_03C;
    /// Sample-path command enable (`1` around `0x45`/`0x44`).
    pub const WB_CMD_EN_040: usize = reg::WB_CFG_040;
    /// Sample-path command argument (`0xA01` on START, `0` on STOP).
    pub const WB_CMD_ARG_044: usize = reg::WB_CFG_044;
    /// WBDC / IQMC initial words (`+0x048..+0x054`).
    pub const WB_DCOC_VAL_048: usize = reg::WB_DCOC_VAL_048;
    /// WBDC word 1 (`+0x04C`).
    pub const WB_DCOC_VAL_04C: usize = reg::WB_DCOC_VAL_04C;
    /// WBDC word 2 (`+0x050`).
    pub const WB_DCOC_VAL_050: usize = reg::WB_DCOC_VAL_050;
    /// WBDC word 3 (`+0x054`).
    pub const WB_DCOC_VAL_054: usize = reg::WB_DCOC_VAL_054;
    /// Measurement address snapshot low (`+0x058`).
    pub const WB_MEAS_ADDR_LO_058: usize = reg::WB_MEAS_ADDR_LO_058;
    /// Measurement address snapshot high (`+0x05C`).
    pub const WB_MEAS_ADDR_HI_05C: usize = reg::WB_MEAS_ADDR_HI_05C;
    /// Filter/gain word 0 (`+0x068`).
    pub const WB_FILT_068: usize = reg::WB_FILT_068;
    /// Filter/gain word 1 (`+0x06C`).
    pub const WB_FILT_06C: usize = reg::WB_FILT_06C;
    /// Measurement component A (`+0x070`).
    pub const WB_MEAS_A_070: usize = reg::WB_MEAS_A_070;
    /// Measurement component B (`+0x074`).
    pub const WB_MEAS_B_074: usize = reg::WB_MEAS_B_074;
    /// IQMC / filter param 0 (`+0x080`).
    pub const WB_IQMC_080: usize = reg::WB_IQMC_080;
    /// IQMC / filter param 1 (`+0x084`).
    pub const WB_IQMC_084: usize = reg::WB_IQMC_084;
    /// Parameter index / resampler rate control (`[20:14]` 7-bit index; live `0x00134000`).
    pub const WB_PARAM_CTRL_088: usize = reg::WB_PARAM_CTRL_088;
    /// Parameter value / resampler phase step (live `0xA95A95A9`).
    pub const WB_PARAM_VALUE_08C: usize = reg::WB_PARAM_VALUE_08C;
    /// Parameter commit / read-gate command (`1`=extra, `2`=commit, `0x10`=pre-poll gate).
    pub const WB_PARAM_CMD_090: usize = reg::WB_PARAM_CMD_090;
    /// Optional extra parameter word (`+0x098`).
    pub const WB_PARAM_EXTRA_098: usize = reg::WB_PARAM_EXTRA_098;
    /// Descriptor flags (`[6:0]`, `+0x09C`).
    pub const WB_DESC_FLAGS_09C: usize = reg::WB_DESC_FLAGS_09C;
    /// Descriptor word 1 (`+0x0A0`).
    pub const WB_DESC_WORD1_0A0: usize = reg::WB_DESC_WORD1_0A0;
    /// Mailbox payload word (precedes `WB_CTRL_000 |= 0x20`, `+0x0A4`).
    pub const WB_MBOX_DATA_0A4: usize = reg::WB_MBOX_DATA_0A4;
    /// DCOC bandwidth / status mask (live `0x0002FFFF`, `+0x0A8`).
    pub const WB_DCOC_BW_0A8: usize = reg::WB_STATUS_0A8;
    /// WB rotator / DCOC config (live `0x35`, `+0x0B4`).
    pub const WB_ROT_CFG_0B4: usize = reg::WB_ROT_CFG_0B4;
    /// WB power/notch window length (live `0x0C00`, `+0x0B8`).
    pub const WB_WBPWR_LEN_0B8: usize = reg::WB_WBPWR_LEN_0B8;
    /// WB power/notch dual 13-bit config (live `0x03000000`, `+0x0BC`).
    pub const WB_WBPWR_CFG_0BC: usize = reg::WB_WBPWR_CFG_0BC;
    /// WB power/notch commit command (live `0x2`, `+0x0C4`).
    pub const WB_WBPWR_CMD_0C4: usize = reg::WB_WBPWR_CMD_0C4;
    /// WB power/notch extra word (`+0x0C8`).
    pub const WB_WBPWR_EXTRA_0C8: usize = reg::WB_WBPWR_EXTRA_0C8;
    /// Power-index table word 0 (`+0x0CC`).
    pub const WB_PWR_TBL_0CC: usize = reg::WB_CFG_0CC;
    /// Power-index table word 1 (`+0x0D0`).
    pub const WB_PWR_TBL_0D0: usize = reg::WB_CFG_0D0;
    /// Power-index table word 2 (`+0x0E4`).
    pub const WB_PWR_TBL_0E4: usize = reg::WB_CFG_0E4;

    /// `WB_CTRL_000` clock enable bit (`bit 0`).
    pub const CTRL_CLK_EN: u32 = 1 << 0;
    /// `WB_CTRL_000` soft-reset bit (`bit 1`).
    pub const CTRL_SW_RESET: u32 = 1 << 1;
    /// `WB_CTRL_000` wideband enable bit (`bit 2`).
    pub const CTRL_WB_EN: u32 = 1 << 2;
    /// `WB_CTRL_000` WBDC enable bit (`bit 3`).
    pub const CTRL_WBDC_EN: u32 = 1 << 3;
    /// `WB_CTRL_000` mailbox doorbell bit (`bit 5`).
    pub const CTRL_MBOX_DOORBELL: u32 = 1 << 5;
    /// `WB_CTRL_000` active run value observed in live `AT+CFUN=1` (`0x8D`).
    pub const CTRL_RUN_LIVE: u32 = 0x0000_008D;

    /// `WB_CMD_03C` sample-path init command (`0x80`).
    pub const CMD_INIT: u32 = 0x80;
    /// `WB_CMD_03C` sample-path start command (`0x45`).
    pub const CMD_START: u32 = 0x45;
    /// `WB_CMD_03C` sample-path stop command (`0x44`).
    pub const CMD_STOP: u32 = 0x44;
    /// `WB_CMD_ARG_044` start argument (`0xA01`).
    pub const ARG_START: u32 = 0x0A01;

    /// Build `WB_PARAM_CTRL_088` via the exact RMW mask from `sample_path.c:136`:
    /// `(old & 0x203FFF) | ((index & 0x7F) << 14)`.
    pub const fn build_param_ctrl(old: u32, param_index: u8) -> u32 {
        (old & 0x0020_3FFF) | (((param_index as u32) & 0x7F) << 14)
    }

    /// Build `WB_DECIM_CFG_038` matching `d4_clade.elf @ 0xD400C1D4..C1FC` (`[P]`).
    pub const fn build_decim_cfg(
        old: u32,
        flag_b3: bool,
        decim_shift_4b: u8,
        stage_4b: u8,
        sel_b13: bool,
        coeff_12b: u16,
    ) -> u32 {
        let mut v = old & 0x0000_0014;
        v |= 1; // bit 0 always set at 0xD400C1F4
        v |= (flag_b3 as u32) << 3;
        v |= ((decim_shift_4b as u32) & 0xF) << 5;
        v |= ((stage_4b as u32) & 0xF) << 9;
        v |= (sel_b13 as u32) << 13;
        v |= ((coeff_12b as u32) & 0xFFF) << 14;
        v
    }

    /// Build `WB_WBPWR_CFG_0BC` dual 13-bit fields matching `0xD400C318..C324` (`[P]`).
    pub const fn build_wbpwr_cfg(lo_13b: u16, hi_13b: u16) -> u32 {
        (((hi_13b as u32) & 0x1FFF) << 13) | ((lo_13b as u32) & 0x1FFF)
    }
}

/// `RXFE_NB_NB0` (`PA 0x04370000`) & `RXFE_NB_NB1` (`PA 0x04371000`) registers (`[P]`).
pub mod rxfe_nb {
    use bg95_pac::offsets::dsp::{rxfe_nb_nb0 as reg, rxfe_nb_nb1 as nb1_reg, rxfe_top_cfg as top_reg};

    use super::{MmioBus, SiliconAddrView, SiliconError, SiliconResult, RXFE_BASE_PA};

    /// Offset of `RXFE_NB_NB0` inside `RXFE`.
    pub const SUBBLOCK_OFF: usize = reg::PA_BASE - top_reg::PA_BASE;
    /// Stride between NB0 and NB1 (`4 KiB`).
    pub const CHAIN_STRIDE: usize = nb1_reg::PA_BASE - reg::PA_BASE;
    /// Number of implemented NB chains (`NB0`, `NB1`).
    pub const NUM_CHAINS: u8 = 2;

    /// NB clock/reset/enable (`1 -> 3 -> 1 -> 5`).
    pub const NB_CTRL_000: usize = reg::NB_CTRL_000;
    /// NB input source mux (`2` = WB0).
    pub const NB_SRC_SEL_004: usize = reg::NB_SRC_SEL_004;
    /// NB chain status low 3 bits (`& 7`).
    pub const NB_STATUS_008: usize = reg::NB_STATUS_008;
    /// NB auxiliary config.
    pub const NB_CFG_00C: usize = reg::NB_CFG_00C;
    /// Channel config (`[9:0]`, bit 10 update, bit 11/12 RMW, bit 27 status; live `0x1C00`).
    pub const NB_CH_CFG_014: usize = reg::CH_CFG_014;
    /// Transfer mode (`4` = short, `8` = standard RF capture).
    pub const NB_CH_MODE_018: usize = reg::CH_MODE_018;
    /// Auxiliary sample-path word (`+0x01C`).
    pub const NB_CH_EXTRA_01C: usize = reg::NB_CH_EXTRA_01C;
    /// Short-form buffer cfg (`+0x020`).
    pub const NB_CH_BUF_CFG_020: usize = reg::CH_BUF_CFG_020;
    /// Sample-path cfg (`+0x024`).
    pub const NB_CH_CFG_024: usize = reg::NB_CH_CFG_024;
    /// 29-bit `[28:0]` capture DMA descriptor address / scaled power (`+0x028`).
    pub const NB_CH_POWER_028: usize = reg::CH_POWER_028;
    /// Model mean I/Q power (`+0x02C`, `[I]`).
    pub const NB_CH_RSSI_PWR_02C: usize = reg::CH_RSSI_PWR_02C;
    /// Read-only channel status (`+0x030`).
    pub const NB_CH_STATUS_030: usize = reg::CH_STATUS_030;
    /// RMW filter/decim & power-update control (`live 0x0001983B`, `+0x034`).
    pub const NB_CH_CTRL_034: usize = reg::CH_CTRL_034;
    /// Model RSSI dBFS*10 & peak (`+0x038`, `[I]`).
    pub const NB_CH_RSSI_DBFS_038: usize = reg::CH_RSSI_DBFS_038;
    /// Base of 11-word NB channel FIR coefficient bank (`+0x03C..+0x064`).
    pub const NB_FIR_COEFF_BASE_03C: usize = reg::CH_DC_EST_03C;
    /// Number of 32-bit words in the NB channel FIR bank (`loop0(#0xB)` at `0xD4344EE4`).
    pub const NB_FIR_COEFF_COUNT: usize = 11;
    /// Rotator / DCOC word 0 (`+0x06C`).
    pub const NB_ROT_DCOC_06C: usize = reg::NB_ROT_DCOC_06C;
    /// Rotator / DCOC word 1 (`+0x070`).
    pub const NB_ROT_DCOC_070: usize = reg::NB_ROT_DCOC_070;
    /// Rotator / DCOC enable & mode (`+0x074`).
    pub const NB_ROT_DCOC_074: usize = reg::NB_ROT_DCOC_074;
    /// Rotator / DCOC word 3 (`+0x078`).
    pub const NB_ROT_DCOC_078: usize = reg::NB_ROT_DCOC_078;
    /// Rotator / DCOC word 4 (`+0x07C`).
    pub const NB_ROT_DCOC_07C: usize = reg::NB_ROT_DCOC_07C;
    /// **SILICON HAZARD OFFSET (`+0x080`)**: live probing resets the modem
    /// (`path_BL` §5); only written `0` during cold RXLM init (`0xD4344FA0`).
    pub const NB_HAZARD_080: usize = reg::NB_HAZARD_080;
    /// Rotator config (`+0x084`).
    pub const NB_ROT_CFG_084: usize = reg::NB_ROT_CFG_084;
    /// NB sample/decim scaling (live `0x9`, `+0x0AC`).
    pub const NB_SAMP_CFG_0AC: usize = reg::NB_SAMP_CFG_0AC;
    /// Capture pre-config (`+0x0B0`).
    pub const NB_CAP_CFG_0B0: usize = reg::NB_CAP_CFG_0B0;
    /// Capture arm (`0x10` IQ 768 pairs, `0x11` RF 1536 pairs; live reset `0x04`).
    pub const NB_CH_CAPTURE_0B4: usize = reg::CH_CAPTURE_0B4;
    /// Capture window registers (`+0x0B8..+0x0C8`).
    pub const NB_CAP_WIN_0B8: usize = reg::NB_CAP_WIN_0B8;
    /// Capture window word 1 (`+0x0BC`).
    pub const NB_CAP_WIN_0BC: usize = reg::NB_CAP_WIN_0BC;
    /// Capture window word 2 (`+0x0C0`).
    pub const NB_CAP_WIN_0C0: usize = reg::NB_CAP_WIN_0C0;
    /// Capture window word 3 (`+0x0C4`).
    pub const NB_CAP_WIN_0C4: usize = reg::NB_CAP_WIN_0C4;
    /// Capture window word 4 (`+0x0C8`).
    pub const NB_CAP_WIN_0C8: usize = reg::NB_CAP_WIN_0C8;
    /// Per-TTI completion counter (`[15:0]`, `+0x0D4`).
    pub const NB_CH_STATUS_0D4: usize = reg::CH_STATUS_0D4;
    /// Capture extra config (`+0x0DC`).
    pub const NB_CAP_EXTRA_0DC: usize = reg::NB_CAP_EXTRA_0DC;

    /// 29-bit descriptor mask for `NB_CH_POWER_028` (`[P]`).
    pub const CH_POWER_DESC_MASK: u32 = 0x1FFF_FFFF;
    /// `NB_CH_CAPTURE_0B4` IQ capture arm (`0x300` pairs / 3 KiB, `[P]`).
    pub const CAPTURE_ARM_IQ_768: u32 = 0x10;
    /// `NB_CH_CAPTURE_0B4` RF path capture arm (`0x600` pairs / 6 KiB, `[P]`).
    pub const CAPTURE_ARM_RF_1536: u32 = 0x11;

    /// Compute the base address of NB chain `0` or `1`.
    pub const fn chain_base(view: SiliconAddrView, chain: u8) -> SiliconResult<usize> {
        if chain >= NUM_CHAINS {
            return Err(SiliconError::BadArgument);
        }
        Ok(view.mss_addr(RXFE_BASE_PA + SUBBLOCK_OFF + (chain as usize) * CHAIN_STRIDE))
    }

    /// Safe register write helper that refuses `NB_HAZARD_080` unless
    /// `allow_cold_init_080` is explicitly true.
    pub fn write_nb_reg<B: MmioBus>(
        bus: &mut B,
        view: SiliconAddrView,
        chain: u8,
        offset: usize,
        val: u32,
        allow_cold_init_080: bool,
    ) -> SiliconResult<()> {
        if offset == NB_HAZARD_080 && !allow_cold_init_080 {
            return Err(SiliconError::HazardOffset080);
        }
        let base = chain_base(view, chain)?;
        bus.write32(base + offset, val);
        Ok(())
    }

    /// Apply the 3-step `NB_CH_CTRL_034` RMW sequence proven at `0xD4344F24..F78`.
    pub const fn rmw_nb_ctrl_034(old: u32, lo_word: u32, mid_word: u32, hi_word: u32) -> u32 {
        let s1 = (old & 0x0007_FC00) | (lo_word & 0x0000_00FB);
        let s2 = (s1 & 0x0004_00FB) | (mid_word & 0x0003_FC00);
        (s2 & 0x0003_FCFB) | (hi_word & 0x0004_0000)
    }

    /// Proven LTE 5 MHz RXLM Entry 3 (`VA 0x80328A10`) 11-tap NB FIR bank (`[P]`).
    pub const LTE_5MHZ_FIR_COEFFS: [u32; NB_FIR_COEFF_COUNT] = [
        0x3DD, 0x146, 0x3DD, 0, 0, 0, 0, 0, 0, 0, 0,
    ];
}

/// `RXFE_BRDG` (`PA 0x0437F000`, DSP VA `0xEC37F000`, 256 B) capture DMA bridge (`[P]`).
pub mod rxfe_brdg {
    use bg95_pac::offsets::dsp::{rxfe_brdg as reg, rxfe_top_cfg as top_reg};

    use super::{MmioBus, SiliconAddrView, SiliconError, SiliconResult, RXFE_BASE_PA};

    /// Offset of `RXFE_BRDG` inside `RXFE`.
    pub const SUBBLOCK_OFF: usize = reg::PA_BASE - top_reg::PA_BASE;
    /// Complex sample pair count for path `p` (`+0x000 + 8*p`).
    pub const fn count_off(path: u8) -> usize {
        reg::BRDG_PATH_COUNT + (path as usize) * reg::BRDG_PATH_COUNT_STRIDE
    }
    /// DMA destination address for path `p` (`+0x004 + 8*p`).
    pub const fn dma_off(path: u8) -> usize {
        reg::BRDG_PATH_DMA + (path as usize) * reg::BRDG_PATH_DMA_STRIDE
    }
    /// Enable/hold bitmap (`bit 0`=path 0, `bit 1`=path 1; reset `0x03`, auto-clears).
    pub const HOLD_ENABLE_040: usize = reg::BRDG_CTRL_040;
    /// Telemetry status (`mask 0xF`).
    pub const STATUS_044: usize = reg::BRDG_STATUS_044;
    /// Busy bitmap (`bits [1:0]`, `bits [17:16]`).
    pub const BUSY_048: usize = reg::BRDG_STATUS_048;
    /// Bridge halt/ack handshake (`0 -> 1 -> 0` in live `AT+CFUN=1`).
    pub const HALT_04C: usize = reg::BRDG_HALT_04C;

    /// Maximum single-descriptor complex pairs (`0x1000` = 4096 pairs = 16 KiB).
    pub const MAX_FTM_PAIRS: u16 = 0x1000;

    /// One 16-byte software descriptor consumed by the stock submit body
    /// `0xD400D208` (`[P]`, `path_CD` §3).
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct RxfeBridgeDesc {
        /// Arm flag (`1` = enable path on release, `0` = leave held).
        pub flag: u8,
        /// Bridge path index (`0` or `1`).
        pub path: u8,
        /// Number of complex `CS16` pairs (4 bytes each).
        pub count_pairs: u16,
        /// Destination address in `view`'s convention.
        pub dma_addr: u32,
    }

    impl RxfeBridgeDesc {
        /// Serialize into the exact 16-byte little-endian layout `{u8 flag,
        /// u8 path, u16 pad, u32 count, u32 dma, u32 pad2}`.
        pub const fn to_bytes(self) -> [u8; 16] {
            let c = (self.count_pairs as u32).to_le_bytes();
            let d = self.dma_addr.to_le_bytes();
            [
                self.flag, self.path, 0, 0, c[0], c[1], c[2], c[3], d[0], d[1], d[2], d[3], 0, 0,
                0, 0,
            ]
        }
    }

    /// Execute the exact 328-byte `RXFE_BRDG` submit sequence (`0xD400D208`):
    /// hold `mask & 3` -> poll `BUSY_048` -> program `{count, dma}` -> arm.
    pub fn submit_rxfe_bridge<B: MmioBus>(
        bus: &mut B,
        view: SiliconAddrView,
        mask: u32,
        descs: &[RxfeBridgeDesc],
        poll_limit: u32,
    ) -> SiliconResult<u32> {
        let m = mask & 0x3;
        if m == 0 || descs.is_empty() {
            return Err(SiliconError::BadArgument);
        }
        // Validate every descriptor before touching hardware.
        for d in descs {
            if d.path > 1 || d.count_pairs == 0 || (m & (1 << d.path)) == 0 {
                return Err(SiliconError::BadArgument);
            }
            if !view.brdg_dma_accepted(d.dma_addr) {
                return Err(SiliconError::RejectedDmaDest);
            }
        }

        let base = view.mss_addr(RXFE_BASE_PA + SUBBLOCK_OFF);

        // 1. Hold selected paths.
        let held = bus.read32(base + HOLD_ENABLE_040) & !m;
        bus.write32(base + HOLD_ENABLE_040, held);

        // 2. Poll BUSY_048 until selected paths go idle.
        let mut idle = false;
        for _ in 0..poll_limit {
            if (bus.read32(base + BUSY_048) & m) == 0 {
                idle = true;
                break;
            }
        }
        if !idle {
            return Err(SiliconError::BusyTimeout);
        }

        // 3. Program {count, dma} for each descriptor and accumulate arm bitmap.
        let mut bitmap = 0u32;
        for d in descs {
            bus.write32(base + count_off(d.path), d.count_pairs as u32);
            bus.write32(base + dma_off(d.path), d.dma_addr);
            bitmap |= ((d.flag & 1) as u32) << d.path;
        }

        // 4. Arm selected paths.
        let armed = held | (bitmap & m);
        bus.write32(base + HOLD_ENABLE_040, armed);
        Ok(armed)
    }
}

/// Complete live-proven RXLM Entry 3 (`VA 0x80328A10`) cold initialization of
/// `RXFE_TOP_CFG`, `RXFE_WB_WB0`, and `RXFE_NB_NB0` (`[P]` from live
/// `AT+CFUN=1` trace & `d4_clade.elf @ 0xD4344BE4`).
pub struct RxfeSiliconProfile {
    /// `TOP_CLK_MODE_09C` value (`0x60C` LTE 5 MHz, `0x406` GSM).
    pub top_clk_mode_09c: u32,
    /// `WB_DECIM_CFG_038` value (`0x1345` LTE 5 MHz, `0x0891` GSM).
    pub wb_decim_cfg_038: u32,
    /// `WB_PARAM_CTRL_088` resampler/rate index (`0x00134000` Entry 3).
    pub wb_param_ctrl_088: u32,
    /// `WB_PARAM_VALUE_08C` resampler phase step (`0xA95A95A9` Entry 3).
    pub wb_param_value_08c: u32,
    /// `WB_DCOC_BW_0A8` (`0x0002FFFF`).
    pub wb_dcoc_bw_0a8: u32,
    /// `WB_ROT_CFG_0B4` (`0x35`).
    pub wb_rot_cfg_0b4: u32,
    /// `WB_WBPWR_LEN_0B8` (`0x0C00`).
    pub wb_wbpwr_len_0b8: u32,
    /// `WB_WBPWR_CFG_0BC` (`0x03000000`).
    pub wb_wbpwr_cfg_0bc: u32,
    /// `NB_CH_CFG_014` (`0x1C00` LTE, `0x1400` GSM).
    pub nb_ch_cfg_014: u32,
    /// `NB_CH_CTRL_034` low word (`0x3B`).
    pub nb_ctrl_034_lo: u32,
    /// `NB_CH_CTRL_034` mid word (`0x00019800`).
    pub nb_ctrl_034_mid: u32,
    /// 11-tap NB channel FIR filter coefficients (`+0x03C..+0x064`).
    pub nb_fir_coeffs: [u32; rxfe_nb::NB_FIR_COEFF_COUNT],
    /// `NB_SAMP_CFG_0AC` (`0x9`).
    pub nb_samp_cfg_0ac: u32,
    /// `NB_CH_CAPTURE_0B4` initial arm (`0x10` IQ, `0x11` RF).
    pub nb_capture_0b4: u32,
}

impl RxfeSiliconProfile {
    /// Exact RXLM Entry 3 (`VA 0x80328A10`) observed live during `AT+CFUN=1` (`[P]`).
    pub const LTE_5MHZ_LIVE: Self = Self {
        top_clk_mode_09c: rxfe_top::TOP_CLK_MODE_LTE_5MHZ,
        wb_decim_cfg_038: 0x0000_1345,
        wb_param_ctrl_088: 0x0013_4000,
        wb_param_value_08c: 0xA95A_95A9,
        wb_dcoc_bw_0a8: 0x0002_FFFF,
        wb_rot_cfg_0b4: 0x0000_0035,
        wb_wbpwr_len_0b8: 0x0000_0C00,
        wb_wbpwr_cfg_0bc: 0x0300_0000,
        nb_ch_cfg_014: 0x0000_1C00,
        nb_ctrl_034_lo: 0x0000_003B,
        nb_ctrl_034_mid: 0x0001_9800,
        nb_fir_coeffs: rxfe_nb::LTE_5MHZ_FIR_COEFFS,
        nb_samp_cfg_0ac: 0x0000_0009,
        nb_capture_0b4: rxfe_nb::CAPTURE_ARM_IQ_768,
    };

    /// Program `RXFE_TOP_CFG`, `RXFE_WB_WB0`, and `RXFE_NB_NBn` in the exact
    /// reset-release order observed in `rxlm_program_rxfe` (`0xD4344BE4`) and
    /// live `AT+CFUN=1`. Does NOT write `NB +0x080` unless `cold_clear_080` is
    /// explicitly enabled.
    pub fn apply_rxfe_chain<B: MmioBus>(
        &self,
        bus: &mut B,
        view: SiliconAddrView,
        nb_chain: u8,
        cold_clear_080: bool,
    ) -> SiliconResult<()> {
        let top = view.mss_addr(RXFE_BASE_PA + rxfe_top::SUBBLOCK_OFF);
        let wb = view.mss_addr(RXFE_BASE_PA + rxfe_wb::SUBBLOCK_OFF);
        let nb = rxfe_nb::chain_base(view, nb_chain)?;

        // 1. RXFE_TOP_CFG enable & clock mode (steps 12..18 of live trace).
        bus.write32(top + rxfe_top::TOP_EN_000, 1);
        bus.write32(top + rxfe_top::TOP_CFG_090, 0);
        bus.write32(top + rxfe_top::TOP_CFG_094, 0);
        bus.write32(top + rxfe_top::TOP_CFG_098, 0);
        let old_9c = bus.read32(top + rxfe_top::TOP_CLK_MODE_09C);
        bus.write32(
            top + rxfe_top::TOP_CLK_MODE_09C,
            rxfe_top::rmw_top_clk_mode(old_9c, self.top_clk_mode_09c),
        );
        bus.write32(top + rxfe_top::TOP_ADC_SEL_050, 0);

        // 2. WB0 clock + soft-reset pulse (1 -> 3 -> 1) + enable (0x8D).
        bus.write32(wb + rxfe_wb::WB_DCOC_CFG_018, 0);
        bus.write32(wb + rxfe_wb::WB_CTRL_000, rxfe_wb::CTRL_CLK_EN);
        bus.write32(
            wb + rxfe_wb::WB_CTRL_000,
            rxfe_wb::CTRL_CLK_EN | rxfe_wb::CTRL_SW_RESET,
        );
        bus.write32(wb + rxfe_wb::WB_CTRL_000, rxfe_wb::CTRL_CLK_EN);
        bus.write32(top + rxfe_top::TOP_WB_STATE_018, 0);
        bus.write32(wb + rxfe_wb::WB_CTRL_000, rxfe_wb::CTRL_RUN_LIVE);

        // 3. WB0 decimation, command init, resampler/rotator, power window.
        bus.write32(wb + rxfe_wb::WB_DECIM_CFG_038, self.wb_decim_cfg_038);
        bus.write32(wb + rxfe_wb::WB_CMD_03C, rxfe_wb::CMD_INIT);
        bus.write32(wb + rxfe_wb::WB_PARAM_CTRL_088, self.wb_param_ctrl_088);
        bus.write32(wb + rxfe_wb::WB_PARAM_VALUE_08C, self.wb_param_value_08c);
        bus.write32(wb + rxfe_wb::WB_PARAM_CMD_090, 2);
        bus.write32(wb + rxfe_wb::WB_DCOC_BW_0A8, self.wb_dcoc_bw_0a8);
        bus.write32(wb + rxfe_wb::WB_ROT_CFG_0B4, self.wb_rot_cfg_0b4);
        bus.write32(top + rxfe_top::ADC_MUX_004, 1);
        bus.write32(wb + rxfe_wb::WB_WBPWR_CFG_0BC, self.wb_wbpwr_cfg_0bc);
        bus.write32(wb + rxfe_wb::WB_WBPWR_LEN_0B8, self.wb_wbpwr_len_0b8);
        bus.write32(wb + rxfe_wb::WB_WBPWR_CMD_0C4, 2);

        // 4. NB chain clock + soft-reset pulse (1 -> 3 -> 1 -> 5).
        bus.write32(top + rxfe_top::TOP_NB_CLEAR_02C + (nb_chain as usize) * 4, 0);
        bus.write32(nb + rxfe_nb::NB_ROT_DCOC_074, 0);
        bus.write32(nb + rxfe_nb::NB_CTRL_000, 1);
        bus.write32(nb + rxfe_nb::NB_CTRL_000, 3);
        bus.write32(nb + rxfe_nb::NB_CTRL_000, 1);
        bus.write32(nb + rxfe_nb::NB_CTRL_000, 5);
        bus.write32(nb + rxfe_nb::NB_CFG_00C, 0);
        bus.write32(nb + rxfe_nb::NB_SRC_SEL_004, 2);

        // 5. NB control RMW & 11-tap channel FIR bank (+0x03C..+0x064).
        let old_34 = bus.read32(nb + rxfe_nb::NB_CH_CTRL_034);
        let new_34 = rxfe_nb::rmw_nb_ctrl_034(
            old_34,
            self.nb_ctrl_034_lo,
            self.nb_ctrl_034_mid,
            0,
        );
        bus.write32(nb + rxfe_nb::NB_CH_CTRL_034, new_34);
        for (i, &coeff) in self.nb_fir_coeffs.iter().enumerate() {
            bus.write32(nb + rxfe_nb::NB_FIR_COEFF_BASE_03C + i * 4, coeff);
        }
        if cold_clear_080 {
            rxfe_nb::write_nb_reg(bus, view, nb_chain, rxfe_nb::NB_HAZARD_080, 0, true)?;
        }

        // 6. Sample-path scaling, channel config, and capture arm.
        bus.write32(nb + rxfe_nb::NB_SAMP_CFG_0AC, self.nb_samp_cfg_0ac);
        bus.write32(nb + rxfe_nb::NB_CH_CFG_014, self.nb_ch_cfg_014);
        bus.write32(nb + rxfe_nb::NB_CH_CAPTURE_0B4, self.nb_capture_0b4);
        Ok(())
    }
}

/// `MEMPOOL_PHY` (`PA 0x04330000..0x0433BFFF`, `[I]`) sample reader & exact
/// sample-word format unpacker to SoapySDR `CS16` (`(i16 I, i16 Q)`).
pub mod mempool {
    use bg95_pac::offsets::dsp::mempool_phy as reg;

    use super::{MmioBus, SiliconAddrView, SiliconError, SiliconResult, MEMPOOL_PHY_BASE_PA};

    /// `PHY_ID_VER` (`0x92050100`).
    pub const PHY_ID_VER: usize = reg::PHY_ID_VER;
    /// `VSTMR_XO_LO` snapshot.
    pub const VSTMR_XO_LO: usize = reg::VSTMR_XO_LO;
    /// `VSTMR_XO_HI` snapshot.
    pub const VSTMR_XO_HI: usize = reg::VSTMR_XO_HI;
    /// `VSTMR_SFN_SF` snapshot.
    pub const VSTMR_SFN_SF: usize = reg::VSTMR_SFN_SF;
    /// `VSTMR_SUB_TS` snapshot.
    pub const VSTMR_SUB_TS: usize = reg::VSTMR_SUB_TS;

    /// `MP_CTRL` (`bit 0` RST_RX, `bit 1` RST_TX, `bit 2` LOOPBACK).
    pub const MP_CTRL: usize = reg::MP_CTRL;
    /// `MP_BANK_SEL` (`0` = NB0/RX0, `1` = NB1/RX1).
    pub const MP_BANK_SEL: usize = reg::MP_BANK_SEL;
    /// `MP_SAMPLE_RATE` in Hz.
    pub const MP_SAMPLE_RATE: usize = reg::MP_SAMPLE_RATE;
    /// `MP_RX0_WR_PTR`.
    pub const MP_RX0_WR_PTR: usize = reg::MP_RX0_WR_PTR;
    /// `MP_RX0_RD_PTR`.
    pub const MP_RX0_RD_PTR: usize = reg::MP_RX0_RD_PTR;
    /// `MP_RX0_LEVEL` (unread pairs).
    pub const MP_RX0_LEVEL: usize = reg::MP_RX0_LEVEL;
    /// `MP_RX1_WR_PTR`.
    pub const MP_RX1_WR_PTR: usize = reg::MP_RX1_WR_PTR;
    /// `MP_RX1_RD_PTR`.
    pub const MP_RX1_RD_PTR: usize = reg::MP_RX1_RD_PTR;
    /// `MP_RX1_LEVEL` (unread pairs).
    pub const MP_RX1_LEVEL: usize = reg::MP_RX1_LEVEL;
    /// `MP_TX_WR_PTR`.
    pub const MP_TX_WR_PTR: usize = reg::MP_TX_WR_PTR;
    /// `MP_TX_RD_PTR`.
    pub const MP_TX_RD_PTR: usize = reg::MP_TX_RD_PTR;
    /// `MP_TX_LEVEL`.
    pub const MP_TX_LEVEL: usize = reg::MP_TX_LEVEL;
    /// `MP_RSSI_DBFS_X10`.
    pub const MP_RSSI_DBFS_X10: usize = reg::MP_RSSI_DBFS_X10;
    /// `MP_RSSI_DBM_X10`.
    pub const MP_RSSI_DBM_X10: usize = reg::MP_RSSI_DBM_X10;
    /// `MP_RX_OVERFLOW`.
    pub const MP_RX_OVERFLOW: usize = reg::MP_RX_OVERFLOW;
    /// `MP_TX_UNDERFLOW`.
    pub const MP_TX_UNDERFLOW: usize = reg::MP_TX_UNDERFLOW;
    /// `MP_RX_DATA_PORT` (pop packed `Q[31:16] | I[15:0]`).
    pub const MP_RX_DATA_PORT: usize = reg::MP_RX_DATA_PORT;
    /// `MP_TX_DATA_PORT` (push packed `Q[31:16] | I[15:0]`).
    pub const MP_TX_DATA_PORT: usize = reg::MP_TX_DATA_PORT;
    /// `MP_ALIGN_SFN` (`0..1023`).
    pub const MP_ALIGN_SFN: usize = reg::MP_ALIGN_SFN;
    /// `MP_ALIGN_SF` (`0..9`).
    pub const MP_ALIGN_SF: usize = reg::MP_ALIGN_SF;

    /// `MP_CTRL` reset RX rings bit.
    pub const CTRL_RST_RX: u32 = 1 << 0;
    /// `MP_CTRL` reset TX ring bit.
    pub const CTRL_RST_TX: u32 = 1 << 1;
    /// `MP_CTRL` digital TX->RX loopback bit.
    pub const CTRL_LOOPBACK: u32 = 1 << 2;
    /// Capacity of each `MEMPOOL_PHY` bank in complex pairs (`32,768` = 128 KiB).
    pub const BANK_CAPACITY_PAIRS: u32 = 32_768;

    /// Raw sample word format read from `RXFE` DMA or `MEMPOOL`.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum MempoolSampleFormat {
        /// Proven native silicon `16SC` / `CS16`: `u32 = Q[31:16] | I[15:0]` LE (`[P]`).
        Cs16IqLe,
        /// Swapped `Q|I` (`iq_swap_flag = 1`, `rflm_capture.c:235`, `[P]`): `I[31:16] | Q[15:0]`.
        Cs16QiSwapped,
        /// Packed 8-bit wire `CS8` (`path_DC_cs8`, `[P]`): 2 pairs per u32 `[I0, Q0, I1, Q1]`.
        Cs8IqPacked,
        /// Packed 20-bit complex (`SC10`, `[I]`): signed 10-bit `Q[19:10] | I[9:0]`.
        Packed20BitSc10,
        /// Packed 24-bit complex (`SC12`, `[I]`): signed 12-bit `Q[23:12] | I[11:0]`.
        Packed24BitSc12,
    }

    /// Sign-extend an N-bit two's-complement integer (`n_bits <= 16`) to `i16`.
    const fn sign_extend_i16(raw: u32, n_bits: u32) -> i16 {
        let shift = 16 - n_bits;
        ((raw as u16) << shift) as i16 >> shift
    }

    /// Pack one SoapySDR `CS16` `(I, Q)` pair into native silicon `Q[31:16] | I[15:0]`.
    pub const fn pack_cs16_word(i: i16, q: i16) -> u32 {
        (((q as u16) as u32) << 16) | ((i as u16) as u32)
    }

    /// Unpack one native silicon `CS16` word `Q[31:16] | I[15:0]` into `(I, Q)`.
    pub const fn unpack_cs16_word(word: u32) -> (i16, i16) {
        ((word & 0xFFFF) as u16 as i16, (word >> 16) as u16 as i16)
    }

    /// Unpack raw 32-bit `RXFE`/`MEMPOOL` sample words into interleaved SoapySDR
    /// `CS16` (`[I0, Q0, I1, Q1, ...]`). Returns the number of complex pairs written.
    pub fn unpack_mempool_to_cs16(
        raw_words: &[u32],
        fmt: MempoolSampleFormat,
        out_iq: &mut [i16],
    ) -> SiliconResult<usize> {
        let pairs_needed = match fmt {
            MempoolSampleFormat::Cs8IqPacked => raw_words.len().checked_mul(2).ok_or(SiliconError::BadArgument)?,
            _ => raw_words.len(),
        };
        let i16s_needed = pairs_needed.checked_mul(2).ok_or(SiliconError::BadArgument)?;
        if out_iq.len() < i16s_needed {
            return Err(SiliconError::BufferTooSmall);
        }

        let mut dst = 0usize;
        match fmt {
            MempoolSampleFormat::Cs16IqLe => {
                for &w in raw_words {
                    let (i, q) = unpack_cs16_word(w);
                    out_iq[dst] = i;
                    out_iq[dst + 1] = q;
                    dst += 2;
                }
            }
            MempoolSampleFormat::Cs16QiSwapped => {
                for &w in raw_words {
                    let (q, i) = unpack_cs16_word(w);
                    out_iq[dst] = i;
                    out_iq[dst + 1] = q;
                    dst += 2;
                }
            }
            MempoolSampleFormat::Cs8IqPacked => {
                // path_DC_cs8 §0: host unpacks with (q as i16) << 8, never * 257.
                for &w in raw_words {
                    let b = w.to_le_bytes();
                    out_iq[dst] = ((b[0] as i8) as i16) << 8;
                    out_iq[dst + 1] = ((b[1] as i8) as i16) << 8;
                    out_iq[dst + 2] = ((b[2] as i8) as i16) << 8;
                    out_iq[dst + 3] = ((b[3] as i8) as i16) << 8;
                    dst += 4;
                }
            }
            MempoolSampleFormat::Packed20BitSc10 => {
                for &w in raw_words {
                    let i10 = sign_extend_i16(w & 0x3FF, 10);
                    let q10 = sign_extend_i16((w >> 10) & 0x3FF, 10);
                    out_iq[dst] = i10 << 6;
                    out_iq[dst + 1] = q10 << 6;
                    dst += 2;
                }
            }
            MempoolSampleFormat::Packed24BitSc12 => {
                for &w in raw_words {
                    let i12 = sign_extend_i16(w & 0xFFF, 12);
                    let q12 = sign_extend_i16((w >> 12) & 0xFFF, 12);
                    out_iq[dst] = i12 << 4;
                    out_iq[dst + 1] = q12 << 4;
                    dst += 2;
                }
            }
        }
        Ok(pairs_needed)
    }

    /// Pack interleaved SoapySDR `CS16` (`[I0, Q0, ...]`) into native silicon
    /// 32-bit `Q[31:16] | I[15:0]` words. Returns number of words written.
    pub fn pack_cs16_to_words(in_iq: &[i16], out_words: &mut [u32]) -> SiliconResult<usize> {
        if (in_iq.len() & 1) != 0 {
            return Err(SiliconError::BadArgument);
        }
        let pairs = in_iq.len() / 2;
        if out_words.len() < pairs {
            return Err(SiliconError::BufferTooSmall);
        }
        for k in 0..pairs {
            out_words[k] = pack_cs16_word(in_iq[2 * k], in_iq[2 * k + 1]);
        }
        Ok(pairs)
    }

    /// Snapshot of a `MEMPOOL_PHY` read operation with VSTMR frame alignment.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct MempoolReadStats {
        /// Complex pairs read into the caller buffer.
        pub pairs_read: usize,
        /// Remaining unread pairs in the selected bank.
        pub remaining_level: u32,
        /// Cumulative hardware overflow counter.
        pub overflow_count: u32,
        /// VSTMR System Frame Number (`0..1023`).
        pub align_sfn: u32,
        /// VSTMR subframe index (`0..9`).
        pub align_subframe: u32,
    }

    /// Stateful reader for `MEMPOOL_PHY` RX Bank 0/1 (`PA 0x04330100`).
    #[derive(Clone, Copy, Debug)]
    pub struct MempoolReader {
        view: SiliconAddrView,
        bank: u8,
        fmt: MempoolSampleFormat,
    }

    impl MempoolReader {
        /// Create a reader bound to RX bank `0` (NB0) or `1` (NB1).
        pub const fn new(
            view: SiliconAddrView,
            bank: u8,
            fmt: MempoolSampleFormat,
        ) -> SiliconResult<Self> {
            if bank > 1 {
                return Err(SiliconError::BadArgument);
            }
            Ok(Self { view, bank, fmt })
        }

        /// Reset the RX banks and select `self.bank`.
        pub fn reset_and_select<B: MmioBus>(&self, bus: &mut B) {
            let base = self.view.mss_addr(MEMPOOL_PHY_BASE_PA);
            bus.write32(base + MP_CTRL, CTRL_RST_RX);
            bus.write32(base + MP_BANK_SEL, self.bank as u32);
        }

        /// Query unread complex pair count in this bank.
        pub fn level<B: MmioBus>(&self, bus: &B) -> u32 {
            let base = self.view.mss_addr(MEMPOOL_PHY_BASE_PA);
            let off = if self.bank == 0 { MP_RX0_LEVEL } else { MP_RX1_LEVEL };
            bus.read32(base + off)
        }

        /// Drain up to `max_pairs` from `MP_RX_DATA_PORT` and unpack directly
        /// into interleaved SoapySDR `CS16` (`[I0, Q0, ...]`).
        pub fn read_cs16<B: MmioBus>(
            &self,
            bus: &mut B,
            out_iq: &mut [i16],
        ) -> SiliconResult<MempoolReadStats> {
            if (out_iq.len() & 1) != 0 {
                return Err(SiliconError::BadArgument);
            }
            let max_pairs = out_iq.len() / 2;
            let base = self.view.mss_addr(MEMPOOL_PHY_BASE_PA);
            bus.write32(base + MP_BANK_SEL, self.bank as u32);
            let avail = self.level(bus) as usize;
            if avail == 0 {
                return Err(SiliconError::Empty);
            }
            let take = if avail < max_pairs { avail } else { max_pairs };
            // For Cs8IqPacked, 1 word yields 2 pairs; enforce even pair count.
            let words_to_pop = match self.fmt {
                MempoolSampleFormat::Cs8IqPacked => take / 2,
                _ => take,
            };
            if words_to_pop == 0 {
                return Err(SiliconError::BufferTooSmall);
            }
            let mut pairs_written = 0usize;
            for _ in 0..words_to_pop {
                let w = bus.read32(base + MP_RX_DATA_PORT);
                let step = unpack_mempool_to_cs16(
                    &[w],
                    self.fmt,
                    &mut out_iq[pairs_written * 2..],
                )?;
                pairs_written += step;
            }
            Ok(MempoolReadStats {
                pairs_read: pairs_written,
                remaining_level: self.level(bus),
                overflow_count: bus.read32(base + MP_RX_OVERFLOW),
                align_sfn: bus.read32(base + MP_ALIGN_SFN),
                align_subframe: bus.read32(base + MP_ALIGN_SF),
            })
        }
    }
}

/// `TX_TOP` (`PA 0x04380000`, 64 KiB) & `DACC` (`PA 0x041B2000`) fail-safe TX
/// playback path (`[P]` from `d4_clade.elf` `0xD4339A6C`, `0xD43456BC`,
/// `0xD4000930..A08`, `0xD4345C28`).
pub mod tx_top {
    use bg95_pac::offsets::dsp::{
        mss_vstmr_dacc as dacc_reg, tx as tx_reg, tx_brdg as brdg_reg, tx_mem, txc_a0 as txc_reg,
        txc_mem, txr_a0 as txr_reg,
    };

    use super::{
        mempool::pack_cs16_word, rxfe_clk, MmioBus, SiliconAddrView, SiliconError, SiliconResult,
        DACC_BASE_PA, MSS_PERPH_BASE_PA, TX_TOP_BASE_PA,
    };

    const TX_BRDG_OFF: usize = brdg_reg::PA_BASE - tx_reg::PA_BASE;
    const TXC_A0_OFF: usize = txc_reg::PA_BASE - tx_reg::PA_BASE;
    const TXR_A0_OFF: usize = txr_reg::PA_BASE - tx_reg::PA_BASE;

    /// `TX` global enable (`bit 0 = 1`, `+0x0000`).
    pub const TX_TOP_EN_000: usize = tx_reg::TX_TOP_EN_000;
    /// `TX` active channel attribute `[7:0]` (`+0x0010`).
    pub const TX_ACTIVE_CH_ATTR_010: usize = tx_reg::TX_ACTIVE_CH_ATTR_010;
    /// `TX` `TXC_MEM` CPU-access gate (`bits [1:0] = 3` open, mask `0x18`, `+0x0030`).
    pub const TX_MEM_ACCESS_030: usize = tx_reg::TX_MEM_ACCESS_030;
    /// `TX` publish run/idle (`9` = run, `0` = mute/idle, `+0x00C8`).
    pub const TX_CTRL_0C8: usize = tx_reg::TX_CTRL_0C8;

    /// `TX_MEM` 4 KiB sample window base (`1024` words, `+0x2000`).
    pub const TX_MEM_BASE: usize = tx_mem::PA_BASE - tx_reg::PA_BASE;
    /// Maximum 32-bit sample words in `TX_MEM`.
    pub const TX_MEM_MAX_WORDS: usize = 1024;

    /// `TX_BRDG` descriptor buffer ID (`+0x3000 + 8*slot`, `[17:0]`).
    pub const fn tx_brdg_buf_id(slot: u8) -> usize {
        TX_BRDG_OFF + brdg_reg::TXD_BUFFER_ID_000 + (slot as usize) * brdg_reg::TXD_BUFFER_ID_000_STRIDE
    }
    /// `TX_BRDG` descriptor bus address (`+0x3004 + 8*slot`).
    pub const fn tx_brdg_bus_addr(slot: u8) -> usize {
        TX_BRDG_OFF + brdg_reg::TXD_BUS_ADDR_004 + (slot as usize) * brdg_reg::TXD_BUS_ADDR_004_STRIDE
    }
    /// `TX_BRDG` descriptor valid/status (`+0x3010 + 4*slot`).
    pub const fn tx_brdg_status_slot(slot: u8) -> usize {
        TX_BRDG_OFF + brdg_reg::TXD_STATUS_010 + (slot as usize) * brdg_reg::TXD_STATUS_010_STRIDE
    }
    /// `TX_BRDG` cfg (`+0x3020`, live `AT+CFUN=1`).
    pub const TX_BRDG_CFG_020: usize = TX_BRDG_OFF + brdg_reg::BRDG_CFG_020;
    /// `TX_BRDG` completion status `[2:0]` (`+0x3028`, live `AT+CFUN=1`).
    pub const TX_BRDG_STATUS_028: usize = TX_BRDG_OFF + brdg_reg::BRDG_STATUS_028;
    /// `TX_BRDG` halt/ack latch (`0 -> 7 -> 0`, `+0x302C`, live `AT+CFUN=1`).
    pub const TX_BRDG_ACK_02C: usize = TX_BRDG_OFF + brdg_reg::BRDG_ACK_02C;
    /// `TX_BRDG` descriptor length (`+0x3034 + 4*slot`, `[17:0]`).
    pub const fn tx_brdg_len(slot: u8) -> usize {
        TX_BRDG_OFF + brdg_reg::TXD_LENGTH_034 + (slot as usize) * brdg_reg::TXD_LENGTH_034_STRIDE
    }

    /// `TXC_A0` control (`+0x4000`).
    pub const TXC_CTRL_000: usize = TXC_A0_OFF + txc_reg::TXC_CTRL_000;
    /// `TXC_A0` current slot (`+0x4004`).
    pub const TXC_SLOT_004: usize = TXC_A0_OFF + txc_reg::TXC_SLOT_004;
    /// `TXC_A0` config words (`+0x4088`, `+0x40A0`, `+0x41A0`).
    pub const TXC_CFG_088: usize = TXC_A0_OFF + txc_reg::TXC_CFG_088;
    /// `TXC_A0` per-subframe config (`+0x40A0`).
    pub const TXC_CFG_0A0: usize = TXC_A0_OFF + txc_reg::TXC_CFG_0A0;
    /// `TXC_A0` aux config (`+0x41A0`).
    pub const TXC_CFG_1A0: usize = TXC_A0_OFF + txc_reg::TXC_CFG_1A0;
    /// `TXC_A0` 20-bit `[19:0]` completion status (`+0x41B4`, `0xD40009C0`).
    pub const TXC_STAT_1B4: usize = TXC_A0_OFF + txc_reg::TXC_STAT_1B4;
    /// `TXC_A0` burst trigger (`1` = fire, `0` = mute, `+0x41C0`, `0xD4000944`).
    pub const TXC_TRIG_1C0: usize = TXC_A0_OFF + txc_reg::TXC_TRIG_1C0;
    /// `TXC_A0` burst descriptor word 1 (`+0x41C8`, `0xD400093C`).
    pub const TXC_DESC_1C8: usize = TXC_A0_OFF + txc_reg::TXC_DESC_1C8;
    /// `TXC_A0` burst descriptor word 2 (`+0x41CC`, `0xD4000944`).
    pub const TXC_DESC_1CC: usize = TXC_A0_OFF + txc_reg::TXC_DESC_1CC;
    /// `TXC_A0` burst done poll (`bit 0` polled at `0xD40009A8`, `+0x41D0`).
    pub const TXC_DONE_1D0: usize = TXC_A0_OFF + txc_reg::TXC_DONE_1D0;
    /// `TXC_A0` entity ID (`[3:0] = 6` for TXC_A0, `+0x41F0`).
    pub const TXC_ENTITY_1F0: usize = TXC_A0_OFF + txc_reg::TXC_ENTITY_1F0;
    /// `TXC_A0` entity enable (`bit 0 = 1`, `+0x41F4`).
    pub const TXC_ENABLE_1F4: usize = TXC_A0_OFF + txc_reg::TXC_ENABLE_1F4;

    /// `TXR_A0` base (`+0x5000`).
    pub const TXR_CTRL_000: usize = TXR_A0_OFF + txr_reg::TXR_CTRL_000;
    /// `TXR_A0` status (`+0x500C`).
    pub const TXR_STATUS_00C: usize = TXR_A0_OFF + txr_reg::TXR_STATUS_00C;
    /// `TXR_A0` mode RMW (`[3:2]`, `+0x5040`).
    pub const TXR_MODE_040: usize = TXR_A0_OFF + txr_reg::TXR_MODE_040;

    /// `TXC_MEM` 7.5 KiB waveform / PRACH sample RAM (`+0x8000`).
    pub const TXC_MEM_BASE: usize = txc_mem::PA_BASE - tx_reg::PA_BASE;
    /// `TXC_MEM` per-bank stride (`1 KiB` = `256` words, `asl(bank, #10)` in `0xD4339AA8`).
    pub const TXC_MEM_BANK_STRIDE: usize = 0x400;
    /// Maximum words per `TXC_MEM` bank (`cmp.gtu(r2, #0x100)` in `0xD4339A98`).
    pub const TXC_MEM_MAX_BANK_WORDS: usize = 256;
    /// Total valid `TXC_MEM` size (`0x1E00` bytes = `7.5` banks).
    pub const TXC_MEM_SIZE_BYTES: usize = 0x1E00;

    /// `DACC` control (`PA 0x041B2000 + 0x000`, RMW `(old & 0xC00D) | (val & 0x8E0)`).
    pub const DACC_CTRL_000: usize = dacc_reg::DACC_CTRL_000;
    /// `DACC` status (`+0x004`, `bit 0`).
    pub const DACC_STATUS_004: usize = dacc_reg::DACC_STATUS_004;
    /// `DACC` config (`+0x00C`).
    pub const DACC_CFG_00C: usize = dacc_reg::DACC_CFG_00C;
    /// `DACC` calibration words (`+0x010`, `+0x014`, `+0x018`).
    pub const DACC_CAL_010: usize = dacc_reg::DACC_CAL_010;
    /// `DACC` calibration word 1 (`+0x014`).
    pub const DACC_CAL_014: usize = dacc_reg::DACC_CAL_014;
    /// `DACC` calibration word 2 (`+0x018`).
    pub const DACC_CAL_018: usize = dacc_reg::DACC_CAL_018;

    /// `TXC_A0` entity ID value proven in `rflm_ccs_slot.c:7366` (`6`).
    pub const TXC_A0_ENTITY_ID: u32 = 6;
    /// Explicit confirmation magic required to unmute TX in software.
    pub const TX_ARM_CONFIRM_MAGIC: u32 = 0x5458_4152; // "TXAR"

    /// Fail-safe TX interlock state: **muted and PA bias OFF by default**.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct TxSafetyInterlock {
        tx_armed: bool,
        pa_bias_authorized: bool,
    }

    impl Default for TxSafetyInterlock {
        fn default() -> Self {
            Self::new_muted()
        }
    }

    impl TxSafetyInterlock {
        /// Construct a muted interlock (TX disabled, PA bias OFF).
        pub const fn new_muted() -> Self {
            Self {
                tx_armed: false,
                pa_bias_authorized: false,
            }
        }

        /// True if digital TX bursts are currently armed.
        pub const fn is_tx_armed(&self) -> bool {
            self.tx_armed
        }

        /// True if external RF PA bias (QFE/FEM) was explicitly authorized.
        pub const fn is_pa_bias_authorized(&self) -> bool {
            self.pa_bias_authorized
        }

        /// Explicitly arm TX playback (requires [`TX_ARM_CONFIRM_MAGIC`]).
        /// `pa_bias_allowed` defaults to `false` for dummy-load / digital-only bring-up.
        pub fn arm_tx(&mut self, confirm_magic: u32, pa_bias_allowed: bool) -> SiliconResult<()> {
            if confirm_magic != TX_ARM_CONFIRM_MAGIC {
                return Err(SiliconError::TxMuted);
            }
            self.tx_armed = true;
            self.pa_bias_authorized = pa_bias_allowed;
            Ok(())
        }

        /// Immediately disarm TX and revoke PA bias authorization.
        pub fn disarm(&mut self) {
            self.tx_armed = false;
            self.pa_bias_authorized = false;
        }

        /// Guard helper for digital TX operations.
        pub const fn require_tx_armed(&self) -> SiliconResult<()> {
            if self.tx_armed {
                Ok(())
            } else {
                Err(SiliconError::TxMuted)
            }
        }

        /// Guard helper for PA bias / high-power FEM operations.
        pub const fn require_pa_bias(&self) -> SiliconResult<()> {
            if !self.tx_armed {
                return Err(SiliconError::TxMuted);
            }
            if !self.pa_bias_authorized {
                return Err(SiliconError::PaBiasLocked);
            }
            Ok(())
        }
    }

    /// Build `DACC_CTRL_000` using the exact RMW mask proven at `0xD4345818..828`.
    pub const fn rmw_dacc_ctrl(old: u32, val: u32) -> u32 {
        (old & 0x0000_C00D) | (val & 0x0000_08E0)
    }

    /// Write 32-bit sample/waveform words into a `TXC_MEM` 1 KiB bank using the
    /// exact CPU-access gate sequence proven at `d4_clade.elf @ 0xD4339A6C` (`[P]`).
    pub fn write_txc_mem_bank<B: MmioBus>(
        bus: &mut B,
        view: SiliconAddrView,
        bank: u8,
        word_offset: usize,
        words: &[u32],
    ) -> SiliconResult<()> {
        if words.is_empty() {
            return Err(SiliconError::BadArgument);
        }
        let end_words = word_offset
            .checked_add(words.len())
            .ok_or(SiliconError::BadArgument)?;
        if end_words > TXC_MEM_MAX_BANK_WORDS {
            return Err(SiliconError::BadArgument);
        }
        let bank_byte_off = (bank as usize) * TXC_MEM_BANK_STRIDE;
        let end_byte = bank_byte_off + end_words * 4;
        if end_byte > TXC_MEM_SIZE_BYTES {
            return Err(SiliconError::BadArgument);
        }

        let tx_base = view.mss_addr(TX_TOP_BASE_PA);

        // 1. Temporarily enable TX_TOP_EN_000 if off (0xD4339A7C..A90).
        let was_off = (bus.read32(tx_base + TX_TOP_EN_000) & 1) == 0;
        if was_off {
            bus.write32(tx_base + TX_TOP_EN_000, 1);
            let _ = bus.read32(tx_base + TX_TOP_EN_000);
        }

        // 2. Open TXC_MEM CPU write gate: save bits [1:0], set (old & 0x18) | 3.
        let saved_30_lo = bus.read32(tx_base + TX_MEM_ACCESS_030) & 0x3;
        let cur_30 = bus.read32(tx_base + TX_MEM_ACCESS_030);
        bus.write32(tx_base + TX_MEM_ACCESS_030, (cur_30 & 0x18) | 0x3);

        // 3. Copy words into TXC_MEM + bank*0x400 + word_offset*4.
        let dst_base = tx_base + TXC_MEM_BASE + bank_byte_off + word_offset * 4;
        for (i, &w) in words.iter().enumerate() {
            bus.write32(dst_base + i * 4, w);
        }

        // 4. Restore TX_MEM_ACCESS_030 bits [1:0] and TX_TOP_EN_000.
        let cur_30_end = bus.read32(tx_base + TX_MEM_ACCESS_030);
        bus.write32(tx_base + TX_MEM_ACCESS_030, (cur_30_end & 0x18) | saved_30_lo);
        if was_off {
            bus.write32(tx_base + TX_TOP_EN_000, 0);
            let _ = bus.read32(tx_base + TX_TOP_EN_000);
        }
        Ok(())
    }

    /// Fail-safe `TX_TOP` burst writer enforcing [`TxSafetyInterlock`].
    #[derive(Clone, Copy, Debug)]
    pub struct TxBurstWriter {
        view: SiliconAddrView,
        interlock: TxSafetyInterlock,
    }

    impl TxBurstWriter {
        /// Create a TX burst writer in the **muted** default state.
        pub const fn new_muted(view: SiliconAddrView) -> Self {
            Self {
                view,
                interlock: TxSafetyInterlock::new_muted(),
            }
        }

        /// Access the safety interlock.
        pub const fn interlock(&self) -> &TxSafetyInterlock {
            &self.interlock
        }

        /// Mutable access to arm/disarm the safety interlock.
        pub fn interlock_mut(&mut self) -> &mut TxSafetyInterlock {
            &mut self.interlock
        }

        /// Immediately mute `TX_TOP`, `TXC_A0`, `DACC`, and `TXDAC_CLK_EN`,
        /// and disarm the software interlock.
        pub fn emergency_mute<B: MmioBus>(&mut self, bus: &mut B) {
            self.interlock.disarm();
            let tx = self.view.mss_addr(TX_TOP_BASE_PA);
            let dacc = self.view.mss_addr(DACC_BASE_PA);
            let perph = self.view.mss_addr(MSS_PERPH_BASE_PA);

            bus.write32(tx + TXC_TRIG_1C0, 0);
            bus.write32(tx + TXC_ENABLE_1F4, 0);
            bus.write32(tx + TXC_ENTITY_1F0, 0);
            bus.write32(tx + TX_CTRL_0C8, 0);
            bus.write32(tx + TX_TOP_EN_000, 0);
            bus.write32(dacc + DACC_CTRL_000, 0);
            bus.write32(perph + rxfe_clk::MODEM_TXDAC_CLK_EN, 0);
        }

        /// Enable TXDAC clock and write `DACC_CTRL_000` (requires TX armed;
        /// optionally checks PA bias if `enable_rf_pa_path` is true).
        pub fn enable_txdac<B: MmioBus>(
            &self,
            bus: &mut B,
            dacc_ctrl_val: u32,
            enable_rf_pa_path: bool,
        ) -> SiliconResult<()> {
            if enable_rf_pa_path {
                self.interlock.require_pa_bias()?;
            } else {
                self.interlock.require_tx_armed()?;
            }
            let perph = self.view.mss_addr(MSS_PERPH_BASE_PA);
            let dacc = self.view.mss_addr(DACC_BASE_PA);
            bus.write32(perph + rxfe_clk::MODEM_TXDAC_CLK_EN, 1);
            bus.write32(dacc + DACC_STATUS_004, 0);
            let old = bus.read32(dacc + DACC_CTRL_000);
            bus.write32(dacc + DACC_CTRL_000, rmw_dacc_ctrl(old, dacc_ctrl_val));
            Ok(())
        }

        /// Stage interleaved `CS16` (`[I0, Q0, ...]`) into `TX_MEM` (`+0x2000`)
        /// and trigger `TXC_A0` (`+0x41C8/+0x41CC/+0x41C0=1`), polling
        /// `TXC_DONE_1D0` bit 0 (`0xD40009A8`). Returns `TXC_STAT_1B4[19:0]`.
        pub fn transmit_cs16_burst_tx_mem<B: MmioBus>(
            &self,
            bus: &mut B,
            iq_samples: &[i16],
            desc_w1: u32,
            desc_w2: u32,
            poll_limit: u32,
        ) -> SiliconResult<u32> {
            self.interlock.require_tx_armed()?;
            if iq_samples.is_empty() || (iq_samples.len() & 1) != 0 {
                return Err(SiliconError::BadArgument);
            }
            let pairs = iq_samples.len() / 2;
            if pairs > TX_MEM_MAX_WORDS {
                return Err(SiliconError::BadArgument);
            }

            let tx = self.view.mss_addr(TX_TOP_BASE_PA);

            // 1. Enable TX top & TXC_A0 entity 6 (rflm_ccs_slot.c:7366).
            bus.write32(tx + TX_TOP_EN_000, 1);
            let ent = (bus.read32(tx + TXC_ENTITY_1F0) & 0xF0) | TXC_A0_ENTITY_ID;
            bus.write32(tx + TXC_ENTITY_1F0, ent);
            bus.write32(tx + TXC_ENABLE_1F4, 1);

            // 2. Write packed CS16 (Q[31:16] | I[15:0]) words into TX_MEM.
            for k in 0..pairs {
                let w = pack_cs16_word(iq_samples[2 * k], iq_samples[2 * k + 1]);
                bus.write32(tx + TX_MEM_BASE + k * 4, w);
            }

            // 3. Program TXC descriptor & fire TXC_TRIG_1C0 = 1 (0xD4000930..944).
            bus.write32(tx + TXC_DESC_1C8, desc_w1);
            bus.write32(tx + TXC_DESC_1CC, desc_w2);
            bus.write32(tx + TXC_TRIG_1C0, 1);

            // 4. Poll TXC_DONE_1D0 bit 0 (0xD40009A8..9B0).
            for _ in 0..poll_limit {
                if (bus.read32(tx + TXC_DONE_1D0) & 1) != 0 {
                    return Ok(bus.read32(tx + TXC_STAT_1B4) & 0x000F_FFFF);
                }
            }
            Err(SiliconError::BusyTimeout)
        }
    }
}

/// `UNIV_STMR` (`PA 0x04328800`), `QTMR_F0_0` (`PA 0x04121000`), and `VSTMR`
/// LTE/NB-IoT/SoapySDR timestamp synchronization (`[P]`/`[I]`).
pub mod vstmr {
    use bg95_pac::offsets::dsp::{mss_qtmr_f0 as qtmr_reg, univ_stmr as stmr_reg};

    use super::{MmioBus, SiliconAddrView, SiliconError, SiliconResult, QTMR_F0_BASE_PA, UNIV_STMR_BASE_PA};

    /// `UNIV_STMR` 27-bit counter `[26:0]` (`+0x008`).
    pub const STMR_CNT27_008: usize = stmr_reg::STMR_008;
    /// `UNIV_STMR` per-channel valid array (`+0x088`).
    pub const STMR_CH_VALID_088: usize = stmr_reg::STMR_CH_VALID_088;
    /// `UNIV_STMR` per-channel 22-bit code (`+0x090`).
    pub const STMR_CH_CODE_090: usize = stmr_reg::STMR_CH_CODE_090;
    /// `UNIV_STMR` per-cell 22-bit counter (`+0x0D0`).
    pub const STMR_CH_CNT_0D0: usize = stmr_reg::STMR_CH_CNT_0D0;
    /// `UNIV_STMR` 32-bit 19.2 MHz timestamp (`+0x180`).
    pub const STMR_TIME32_180: usize = stmr_reg::STMR_TIME_180;
    /// `UNIV_STMR` per-cell subframe mode word (`+0x1A0`).
    pub const STMR_MODE_1A0: usize = stmr_reg::STMR_1A0;
    /// `UNIV_STMR` 24-bit `[23:0]` packed sample timestamp (`+0x300`).
    pub const STMR_PACK24_300: usize = stmr_reg::STMR_TIME_300;
    /// `UNIV_STMR` 32-word per-source status file (`+0x304 + 4*id`).
    pub const STMR_SRC_304: usize = stmr_reg::STMR_STAT_304;

    /// `QTMR_F0_0` `CNTPCT_LO` (`+0x000`).
    pub const QTMR_CNTPCT_LO: usize = qtmr_reg::CNTPCT_LO;
    /// `QTMR_F0_0` `CNTPCT_HI` (`+0x004`, `[23:0]`).
    pub const QTMR_CNTPCT_HI: usize = qtmr_reg::CNTPCT_HI;

    /// Nominal XO reference clock frequency (19.2 MHz).
    pub const XO_HZ: u64 = 19_200_000;
    /// XO ticks per 1 ms LTE/NB-IoT subframe (TTI).
    pub const XO_TICKS_PER_SUBFRAME: u64 = 19_200;
    /// XO ticks per 10 ms LTE radio frame.
    pub const XO_TICKS_PER_FRAME: u64 = 192_000;
    /// 30.72 MHz LTE $T_s$ ticks per 1 ms subframe.
    pub const LTE_TS_PER_SUBFRAME: u32 = 30_720;
    /// 24-bit mask for `STMR_PACK24_300`.
    pub const PACK24_MASK: u32 = 0x00FF_FFFF;

    /// LTE / Cat-M1 / NB-IoT timing grid derived from 19.2 MHz XO ticks.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct VstmrLteGrid {
        /// Free-running 19.2 MHz XO tick count.
        pub xo_ticks: u64,
        /// Monotonic 1 ms TTI index.
        pub tti_total: u64,
        /// Hyper-SFN (`0..1023`).
        pub hsfn: u16,
        /// System Frame Number (`0..1023`).
        pub sfn: u16,
        /// Subframe index (`0..9`).
        pub subframe: u8,
        /// Slot index (`0..19`).
        pub slot: u8,
        /// 30.72 MHz $T_s$ ticks within subframe (`0..30719`).
        pub sub_ts: u16,
        /// 19.2 MHz XO ticks within subframe (`0..19199`).
        pub sub_xo: u16,
    }

    /// Convert free-running 19.2 MHz XO ticks into the LTE/NB-IoT frame grid.
    pub const fn xo_ticks_to_lte_grid(xo_ticks: u64) -> VstmrLteGrid {
        let tti_total = xo_ticks / XO_TICKS_PER_SUBFRAME;
        let sub_xo = (xo_ticks % XO_TICKS_PER_SUBFRAME) as u32;
        let sub_ts = ((sub_xo as u64 * LTE_TS_PER_SUBFRAME as u64) / XO_TICKS_PER_SUBFRAME) as u32;
        let subframe = (tti_total % 10) as u8;
        let sfn = ((tti_total / 10) % 1024) as u16;
        let hsfn = ((tti_total / 10_240) % 1024) as u16;
        let slot = subframe * 2 + if sub_ts >= 15_360 { 1 } else { 0 };
        VstmrLteGrid {
            xo_ticks,
            tti_total,
            hsfn,
            sfn,
            subframe,
            slot,
            sub_ts: sub_ts as u16,
            sub_xo: sub_xo as u16,
        }
    }

    /// Convert 19.2 MHz XO ticks to nanoseconds (SoapySDR `timeNs`) without
    /// intermediate 64-bit overflow.
    pub const fn xo_ticks_to_time_ns(xo_ticks: u64) -> u64 {
        let secs = xo_ticks / XO_HZ;
        let rem = xo_ticks % XO_HZ;
        secs * 1_000_000_000 + (rem * 1_000_000_000) / XO_HZ
    }

    /// Compute the exact 19.2 MHz XO tick span for `n_pairs` at `sample_rate_hz`
    /// (e.g., 768 pairs @ 7.68 MHz = 1920 XO ticks = 100 µs).
    pub const fn sample_span_xo_ticks(n_pairs: u64, sample_rate_hz: u64) -> Option<u64> {
        if sample_rate_hz == 0 {
            return None;
        }
        Some((n_pairs * XO_HZ) / sample_rate_hz)
    }

    /// Wrap-safe 24-bit unsigned delta between two `STMR_PACK24_300` reads.
    pub const fn stmr_pack24_delta(earlier: u32, later: u32) -> u32 {
        (later.wrapping_sub(earlier)) & PACK24_MASK
    }

    /// Read the 24-bit `UNIV_STMR` packed timestamp (`PA 0x04328B00`, `[P]`).
    pub fn read_stmr_pack24<B: MmioBus>(bus: &B, view: SiliconAddrView) -> u32 {
        let base = view.mss_addr(UNIV_STMR_BASE_PA);
        bus.read32(base + STMR_PACK24_300) & PACK24_MASK
    }

    /// Read the 56-bit `QTMR_F0_0` counter atomically using the exact retry
    /// loop proven at `qdsp6sw.elf @ 0x80059A30..0x80059A4C` (`[P]`).
    pub fn read_qtmr_56bit_atomic<B: MmioBus>(
        bus: &B,
        view: SiliconAddrView,
        max_retries: u32,
    ) -> SiliconResult<u64> {
        let base = view.mss_addr(QTMR_F0_BASE_PA);
        for _ in 0..max_retries {
            let hi1 = bus.read32(base + QTMR_CNTPCT_HI) & PACK24_MASK;
            let lo = bus.read32(base + QTMR_CNTPCT_LO);
            let hi2 = bus.read32(base + QTMR_CNTPCT_HI) & PACK24_MASK;
            if hi1 == hi2 {
                return Ok(((hi1 as u64) << 32) | (lo as u64));
            }
        }
        Err(SiliconError::BusyTimeout)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    extern crate std;
    use std::collections::BTreeMap;
    use std::vec::Vec;

    struct MockBus {
        regs: BTreeMap<usize, u32>,
        log: Vec<(bool, usize, u32)>, // (is_write, addr, val)
        fifo_rx: Vec<u32>,
        fifo_idx: usize,
        qtmr_hi_seq: Vec<u32>,
        qtmr_hi_idx: usize,
    }

    impl MockBus {
        fn new() -> Self {
            Self {
                regs: BTreeMap::new(),
                log: Vec::new(),
                fifo_rx: Vec::new(),
                fifo_idx: 0,
                qtmr_hi_seq: Vec::new(),
                qtmr_hi_idx: 0,
            }
        }

        fn set(&mut self, addr: usize, val: u32) {
            self.regs.insert(addr, val);
        }

        fn get(&self, addr: usize) -> u32 {
            *self.regs.get(&addr).unwrap_or(&0)
        }
    }

    impl MmioBus for MockBus {
        fn read32(&self, addr: usize) -> u32 {
            if addr == MEMPOOL_PHY_BASE_PA + mempool::MP_RX_DATA_PORT
                || addr == (MEMPOOL_PHY_BASE_PA + MSS_TOP_PA_TO_VA) + mempool::MP_RX_DATA_PORT
            {
                return *self.fifo_rx.get(self.fifo_idx).unwrap_or(&0);
            }
            if addr == QTMR_F0_BASE_PA + vstmr::QTMR_CNTPCT_HI
                && !self.qtmr_hi_seq.is_empty()
            {
                let idx = self.qtmr_hi_idx.min(self.qtmr_hi_seq.len() - 1);
                return self.qtmr_hi_seq[idx];
            }
            *self.regs.get(&addr).unwrap_or(&0)
        }

        fn write32(&mut self, addr: usize, val: u32) {
            self.log.push((true, addr, val));
            // Model MCPM_ACK bit 16 setting automatically when bit 0 written.
            if addr == MSS_PERPH_BASE_PA + rxfe_clk::MCPM_ACK
                || addr == (MSS_PERPH_BASE_PA + MSS_TOP_PA_TO_VA) + rxfe_clk::MCPM_ACK
            {
                let next = if (val & 1) != 0 {
                    val | rxfe_clk::MCPM_ACK_DONE
                } else {
                    0
                };
                self.regs.insert(addr, next);
                return;
            }
            // Model TXC_TRIG_1C0 setting TXC_DONE_1D0 bit 0.
            if addr == TX_TOP_BASE_PA + tx_top::TXC_TRIG_1C0 && (val & 1) != 0 {
                self.regs.insert(TX_TOP_BASE_PA + tx_top::TXC_DONE_1D0, 1);
                self.regs.insert(TX_TOP_BASE_PA + tx_top::TXC_STAT_1B4, 0x000A_BCDE);
            }
            self.regs.insert(addr, val);
        }
    }

    // Stateful reader bus using Cell for interior mutability on read32.
    struct CellFifoBus {
        regs: std::cell::RefCell<BTreeMap<usize, u32>>,
        fifo: Vec<u32>,
        pos: std::cell::Cell<usize>,
        qtmr_hi_seq: Vec<u32>,
        qtmr_hi_pos: std::cell::Cell<usize>,
    }

    impl CellFifoBus {
        fn new(fifo: Vec<u32>) -> Self {
            Self {
                regs: std::cell::RefCell::new(BTreeMap::new()),
                fifo,
                pos: std::cell::Cell::new(0),
                qtmr_hi_seq: Vec::new(),
                qtmr_hi_pos: std::cell::Cell::new(0),
            }
        }
        fn set(&self, addr: usize, val: u32) {
            self.regs.borrow_mut().insert(addr, val);
        }
    }

    impl MmioBus for CellFifoBus {
        fn read32(&self, addr: usize) -> u32 {
            if addr == MEMPOOL_PHY_BASE_PA + mempool::MP_RX_DATA_PORT {
                let p = self.pos.get();
                let w = *self.fifo.get(p).unwrap_or(&0);
                if p < self.fifo.len() {
                    self.pos.set(p + 1);
                }
                let rem = (self.fifo.len() - self.pos.get()) as u32;
                self.regs
                    .borrow_mut()
                    .insert(MEMPOOL_PHY_BASE_PA + mempool::MP_RX0_LEVEL, rem);
                return w;
            }
            if addr == QTMR_F0_BASE_PA + vstmr::QTMR_CNTPCT_HI && !self.qtmr_hi_seq.is_empty() {
                let p = self.qtmr_hi_pos.get();
                let w = self.qtmr_hi_seq[p.min(self.qtmr_hi_seq.len() - 1)];
                self.qtmr_hi_pos.set(p + 1);
                return w;
            }
            *self.regs.borrow().get(&addr).unwrap_or(&0)
        }

        fn write32(&mut self, addr: usize, val: u32) {
            self.regs.borrow_mut().insert(addr, val);
        }
    }

    #[test]
    fn base_addresses_and_views_match_basemap() {
        assert_eq!(SiliconAddrView::DspVirtual.mss_addr(RXFE_BASE_PA), 0xEC36_0000);
        assert_eq!(SiliconAddrView::DspVirtual.mss_addr(TX_TOP_BASE_PA), 0xEC38_0000);
        assert_eq!(SiliconAddrView::DspVirtual.mss_addr(DACC_BASE_PA), 0xEC1B_2000);
        assert_eq!(SiliconAddrView::DspVirtual.mss_addr(UNIV_STMR_BASE_PA), 0xEC32_8800);
        assert_eq!(SiliconAddrView::DspVirtual.mss_addr(MEMPOOL_PHY_BASE_PA), 0xEC33_0000);
        assert_eq!(SiliconAddrView::DspVirtual.gcc_addr(GCC_BASE_PA), 0xE180_0000);
        assert_eq!(rxfe_nb::chain_base(SiliconAddrView::Physical, 0), Ok(0x0437_0000));
        assert_eq!(rxfe_nb::chain_base(SiliconAddrView::DspVirtual, 1), Ok(0xEC37_1000));
        assert_eq!(rxfe_nb::chain_base(SiliconAddrView::Physical, 2), Err(SiliconError::BadArgument));
    }

    #[test]
    fn rxfe_bitfield_builders_match_d4_disassembly() {
        // TOP_CLK_MODE_09C: (old & 0x1F1) | (desired & 0x60E)
        assert_eq!(rxfe_top::rmw_top_clk_mode(0x0000_0000, 0x060C), 0x060C);
        assert_eq!(rxfe_top::rmw_top_clk_mode(0x0000_01F1, 0x060C), 0x07FD);

        // WB_PARAM_CTRL_088: (old & 0x203FFF) | ((idx & 0x7F) << 14)
        assert_eq!(rxfe_wb::build_param_ctrl(0xFFFF_FFFF, 0x4D), 0x0033_7FFF);
        assert_eq!(rxfe_wb::build_param_ctrl(0x0000_0000, 0x4D), 0x0013_4000);

        // WB_DECIM_CFG_038 & WB_WBPWR_CFG_0BC
        assert_eq!(rxfe_wb::build_decim_cfg(0, false, 2, 9, false, 0), 0x0000_1241);
        assert_eq!(rxfe_wb::build_wbpwr_cfg(0x1234, 0x0005), (5 << 13) | 0x1234);

        // NB_CH_CTRL_034: matches live AT+CFUN=1 sequence 0 -> 0x3B -> 0x1983B
        assert_eq!(rxfe_nb::rmw_nb_ctrl_034(0, 0x3B, 0x19800, 0), 0x0001_983B);
        assert_eq!(rxfe_nb::rmw_nb_ctrl_034(0, 0xFF, 0xFFFF_FFFF, 0xFFFF_FFFF), 0x0007_FCFB);
    }

    #[test]
    fn rxfe_hazard_080_is_blocked_unless_cold_init_explicit() {
        let mut bus = MockBus::new();
        assert_eq!(
            rxfe_nb::write_nb_reg(&mut bus, SiliconAddrView::Physical, 0, rxfe_nb::NB_HAZARD_080, 0, false),
            Err(SiliconError::HazardOffset080)
        );
        assert_eq!(
            rxfe_nb::write_nb_reg(&mut bus, SiliconAddrView::Physical, 0, rxfe_nb::NB_HAZARD_080, 0, true),
            Ok(())
        );
    }

    #[test]
    fn rxfe_profile_apply_reproduces_live_cfun1_sequence() {
        let mut bus = MockBus::new();
        RxfeSiliconProfile::LTE_5MHZ_LIVE
            .apply_rxfe_chain(&mut bus, SiliconAddrView::DspVirtual, 0, false)
            .unwrap();

        assert_eq!(bus.get(0xEC36_0000), 1);
        assert_eq!(bus.get(0xEC36_009C), 0x060C);
        assert_eq!(bus.get(0xEC36_4000), 0x8D);
        assert_eq!(bus.get(0xEC36_4038), 0x1345);
        assert_eq!(bus.get(0xEC36_403C), 0x80);
        assert_eq!(bus.get(0xEC36_4088), 0x0013_4000);
        assert_eq!(bus.get(0xEC36_408C), 0xA95A_95A9);
        assert_eq!(bus.get(0xEC36_40A8), 0x0002_FFFF);
        assert_eq!(bus.get(0xEC37_0000), 5);
        assert_eq!(bus.get(0xEC37_0034), 0x0001_983B);
        assert_eq!(bus.get(0xEC37_003C), 0x03DD);
        assert_eq!(bus.get(0xEC37_0040), 0x0146);
        assert_eq!(bus.get(0xEC37_0044), 0x03DD);
        assert_eq!(bus.get(0xEC37_0014), 0x1C00);
        assert_eq!(bus.get(0xEC37_00B4), 0x10);
        // Verify NB +0x080 was NOT written when cold_clear_080 == false.
        assert!(!bus.log.iter().any(|&(_, a, _)| a == 0xEC37_0080));
    }

    #[test]
    fn rxfe_clock_enable_shakes_mcpm_and_rcgr() {
        let mut bus = MockBus::new();
        rxfe_clk::enable_rxfe_clocks(&mut bus, SiliconAddrView::Physical, 2, 3, 16).unwrap();
        assert_eq!(bus.get(GCC_BASE_PA + rxfe_clk::GCC_MSS_CFG_AHB_CBCR), 1);
        assert_eq!(bus.get(MSS_PERPH_BASE_PA + rxfe_clk::MODEM_RXFE_CFG_RCGR), 0x203);
        assert_eq!(bus.get(MSS_PERPH_BASE_PA + rxfe_clk::MODEM_RXFE_CMD_RCGR), 3);
        // 0x0418_11C4 is clk_adc BCR (bit 0 = 0 releases reset); 0x0418_11C8 is CBCR (bit 0 = 1 enables).
        assert_eq!(bus.get(MSS_PERPH_BASE_PA + rxfe_clk::MODEM_RXFE_CBCR0), 0);
        assert_eq!(bus.get(MSS_PERPH_BASE_PA + rxfe_clk::MODEM_RXFE_CBCR1), 1);
    }

    #[test]
    fn rxfe_bridge_submit_matches_d400d208_and_enforces_dma_policy() {
        let mut bus = MockBus::new();
        bus.set(0xEC37_F040, 0x03);
        bus.set(0xEC37_F048, 0x00);

        // QuRT VA rejects PA 0x81E77E10 synchronously.
        let bad = [rxfe_brdg::RxfeBridgeDesc {
            flag: 1,
            path: 0,
            count_pairs: 0x300,
            dma_addr: 0x81E7_7E10,
        }];
        assert_eq!(
            rxfe_brdg::submit_rxfe_bridge(&mut bus, SiliconAddrView::DspVirtual, 1, &bad, 19),
            Err(SiliconError::RejectedDmaDest)
        );

        // QuRT VA accepts SMEM alias 0xEC525E10.
        let good = [rxfe_brdg::RxfeBridgeDesc {
            flag: 1,
            path: 0,
            count_pairs: 0x300,
            dma_addr: 0xEC52_5E10,
        }];
        assert_eq!(
            good[0].to_bytes(),
            [1, 0, 0, 0, 0x00, 0x03, 0, 0, 0x10, 0x5E, 0x52, 0xEC, 0, 0, 0, 0]
        );
        let armed = rxfe_brdg::submit_rxfe_bridge(&mut bus, SiliconAddrView::DspVirtual, 1, &good, 19).unwrap();
        assert_eq!(armed, 0x03); // path 1 preserved, path 0 re-armed
        assert_eq!(bus.get(0xEC37_F000), 0x300);
        assert_eq!(bus.get(0xEC37_F004), 0xEC52_5E10);

        // Physical (MMUEN=0) accepts SMEM PA 0x81E77E10.
        bus.set(0x0437_F040, 0x00);
        bus.set(0x0437_F048, 0x00);
        let phys_ok = rxfe_brdg::submit_rxfe_bridge(&mut bus, SiliconAddrView::Physical, 1, &bad, 19).unwrap();
        assert_eq!(phys_ok, 0x01);
    }

    #[test]
    fn mempool_unpack_cs16_matches_live_silicon_b29_and_all_formats() {
        // Live silicon b29 vector (path_CF §3.15): 0xFF44FEF1 -> I = -271, Q = -188.
        let mut out = [0i16; 8];
        let n = mempool::unpack_mempool_to_cs16(
            &[0xFF44_FEF1],
            mempool::MempoolSampleFormat::Cs16IqLe,
            &mut out,
        )
        .unwrap();
        assert_eq!(n, 1);
        assert_eq!((out[0], out[1]), (-271, -188));
        assert_eq!(mempool::pack_cs16_word(-271, -188), 0xFF44_FEF1);

        // Swapped Q|I format.
        let n_sw = mempool::unpack_mempool_to_cs16(
            &[0xFF44_FEF1],
            mempool::MempoolSampleFormat::Cs16QiSwapped,
            &mut out,
        )
        .unwrap();
        assert_eq!(n_sw, 1);
        assert_eq!((out[0], out[1]), (-188, -271));

        // CS8 packed: [0x80 (-128), 0x7F (+127), 0x01 (+1), 0xFF (-1)] -> << 8.
        let cs8_word = u32::from_le_bytes([0x80, 0x7F, 0x01, 0xFF]);
        let n_cs8 = mempool::unpack_mempool_to_cs16(
            &[cs8_word],
            mempool::MempoolSampleFormat::Cs8IqPacked,
            &mut out,
        )
        .unwrap();
        assert_eq!(n_cs8, 2);
        assert_eq!(&out[..4], &[-32768, 32512, 256, -256]);

        // Packed 20-bit SC10: I = -1 (0x3FF), Q = +1 (0x001) -> (-64, +64).
        let sc10 = (0x001u32 << 10) | 0x3FFu32;
        mempool::unpack_mempool_to_cs16(
            &[sc10],
            mempool::MempoolSampleFormat::Packed20BitSc10,
            &mut out,
        )
        .unwrap();
        assert_eq!((out[0], out[1]), (-64, 64));

        // Packed 24-bit SC12: I = -2048 (0x800), Q = +2047 (0x7FF) -> (-32768, 32752).
        let sc12 = (0x7FFu32 << 12) | 0x800u32;
        mempool::unpack_mempool_to_cs16(
            &[sc12],
            mempool::MempoolSampleFormat::Packed24BitSc12,
            &mut out,
        )
        .unwrap();
        assert_eq!((out[0], out[1]), (-32768, 32752));
    }

    #[test]
    fn mempool_reader_drains_fifo_with_vstmr_alignment() {
        let mut bus = CellFifoBus::new(std::vec![
            mempool::pack_cs16_word(100, -200),
            mempool::pack_cs16_word(-300, 400),
        ]);
        bus.set(MEMPOOL_PHY_BASE_PA + mempool::MP_RX0_LEVEL, 2);
        bus.set(MEMPOOL_PHY_BASE_PA + mempool::MP_ALIGN_SFN, 512);
        bus.set(MEMPOOL_PHY_BASE_PA + mempool::MP_ALIGN_SF, 5);

        let reader = mempool::MempoolReader::new(
            SiliconAddrView::Physical,
            0,
            mempool::MempoolSampleFormat::Cs16IqLe,
        )
        .unwrap();
        let mut iq = [0i16; 4];
        let st = reader.read_cs16(&mut bus, &mut iq).unwrap();
        assert_eq!(st.pairs_read, 2);
        assert_eq!(st.remaining_level, 0);
        assert_eq!(st.align_sfn, 512);
        assert_eq!(st.align_subframe, 5);
        assert_eq!(iq, [100, -200, -300, 400]);
        assert_eq!(reader.read_cs16(&mut bus, &mut iq), Err(SiliconError::Empty));
    }

    #[test]
    fn tx_safety_interlock_mutes_by_default_and_guards_pa_bias() {
        let mut bus = MockBus::new();
        let mut tx = tx_top::TxBurstWriter::new_muted(SiliconAddrView::Physical);
        let burst = [1000i16, -1000, 2000, -2000];

        // Muted by default: TX burst and TXDAC enable are refused.
        assert!(!tx.interlock().is_tx_armed());
        assert!(!tx.interlock().is_pa_bias_authorized());
        assert_eq!(
            tx.transmit_cs16_burst_tx_mem(&mut bus, &burst, 0, 0, 10),
            Err(SiliconError::TxMuted)
        );
        assert_eq!(tx.enable_txdac(&mut bus, 0x8E0, false), Err(SiliconError::TxMuted));

        // Wrong magic refuses arming.
        assert_eq!(tx.interlock_mut().arm_tx(0xDEAD_BEEF, false), Err(SiliconError::TxMuted));

        // Arm digital TX only (PA bias stays OFF).
        tx.interlock_mut()
            .arm_tx(tx_top::TX_ARM_CONFIRM_MAGIC, false)
            .unwrap();
        assert_eq!(tx.enable_txdac(&mut bus, 0x8E0, true), Err(SiliconError::PaBiasLocked));
        tx.enable_txdac(&mut bus, 0x8E0, false).unwrap();
        assert_eq!(bus.get(MSS_PERPH_BASE_PA + rxfe_clk::MODEM_TXDAC_CLK_EN), 1);
        assert_eq!(bus.get(DACC_BASE_PA + tx_top::DACC_CTRL_000), 0x8E0);

        // Transmit CS16 burst into TX_MEM and verify completion status.
        let stat = tx
            .transmit_cs16_burst_tx_mem(&mut bus, &burst, 0x11, 0x22, 10)
            .unwrap();
        assert_eq!(stat, 0x000A_BCDE);
        assert_eq!(bus.get(TX_TOP_BASE_PA + tx_top::TX_MEM_BASE), mempool::pack_cs16_word(1000, -1000));
        assert_eq!(bus.get(TX_TOP_BASE_PA + tx_top::TX_MEM_BASE + 4), mempool::pack_cs16_word(2000, -2000));
        assert_eq!(bus.get(TX_TOP_BASE_PA + tx_top::TXC_ENTITY_1F0), 6);
        assert_eq!(bus.get(TX_TOP_BASE_PA + tx_top::TXC_TRIG_1C0), 1);

        // Emergency mute clears all TX/DACC enable bits and disarms interlock.
        tx.emergency_mute(&mut bus);
        assert!(!tx.interlock().is_tx_armed());
        assert_eq!(bus.get(TX_TOP_BASE_PA + tx_top::TXC_TRIG_1C0), 0);
        assert_eq!(bus.get(TX_TOP_BASE_PA + tx_top::TXC_ENABLE_1F4), 0);
        assert_eq!(bus.get(TX_TOP_BASE_PA + tx_top::TX_TOP_EN_000), 0);
        assert_eq!(bus.get(DACC_BASE_PA + tx_top::DACC_CTRL_000), 0);
        assert_eq!(bus.get(MSS_PERPH_BASE_PA + rxfe_clk::MODEM_TXDAC_CLK_EN), 0);
    }

    #[test]
    fn txc_mem_bank_write_matches_d4339a6c_gate_sequence() {
        let mut bus = MockBus::new();
        bus.set(TX_TOP_BASE_PA + tx_top::TX_TOP_EN_000, 0);
        bus.set(TX_TOP_BASE_PA + tx_top::TX_MEM_ACCESS_030, 0x19); // bits [4:3]=0x18, [1:0]=1

        let words = [0x1122_3344u32, 0x5566_7788u32];
        tx_top::write_txc_mem_bank(&mut bus, SiliconAddrView::Physical, 2, 4, &words).unwrap();

        // Data landed at TXC_MEM + 2*0x400 + 4*4 = 0x04388810.
        assert_eq!(bus.get(0x0438_8810), 0x1122_3344);
        assert_eq!(bus.get(0x0438_8814), 0x5566_7788);
        // Gate bits [1:0] restored to 1 (with [4:3] = 0x18 preserved) and TX_TOP_EN_000 restored to 0.
        assert_eq!(bus.get(TX_TOP_BASE_PA + tx_top::TX_MEM_ACCESS_030), 0x19);
        assert_eq!(bus.get(TX_TOP_BASE_PA + tx_top::TX_TOP_EN_000), 0);
        // Overflow past 256 words/bank or 7.5 KiB rejected.
        assert_eq!(
            tx_top::write_txc_mem_bank(&mut bus, SiliconAddrView::Physical, 0, 255, &words),
            Err(SiliconError::BadArgument)
        );
        assert_eq!(
            tx_top::write_txc_mem_bank(&mut bus, SiliconAddrView::Physical, 7, 128, &words),
            Err(SiliconError::BadArgument)
        );
    }

    #[test]
    fn vstmr_grid_time_ns_and_qtmr_56bit_retry_are_exact() {
        // 192,000 XO ticks = 10 ms = SFN 1, subframe 0, slot 0, sub_ts 0.
        let g = vstmr::xo_ticks_to_lte_grid(192_000 + 5 * 19_200 + 9_600);
        assert_eq!(g.sfn, 1);
        assert_eq!(g.subframe, 5);
        assert_eq!(g.slot, 11); // second half of subframe 5 (sub_ts = 15360)
        assert_eq!(g.sub_ts, 15_360);
        assert_eq!(vstmr::xo_ticks_to_time_ns(19_200_000), 1_000_000_000);
        assert_eq!(vstmr::xo_ticks_to_time_ns(19_200), 1_000_000);
        assert_eq!(vstmr::sample_span_xo_ticks(768, 7_680_000), Some(1_920));
        assert_eq!(vstmr::sample_span_xo_ticks(1_920, 1_920_000), Some(19_200));

        // 24-bit wrap-around delta across 0xFFFFFF -> 0x000010.
        assert_eq!(vstmr::stmr_pack24_delta(0x00FF_FFF0, 0x0000_0010), 0x20);

        // QTMR 56-bit atomic retry handles high-word rollover cleanly.
        let bus = CellFifoBus {
            regs: std::cell::RefCell::new(BTreeMap::from([(
                QTMR_F0_BASE_PA + vstmr::QTMR_CNTPCT_LO,
                0x0000_0042,
            )])),
            fifo: Vec::new(),
            pos: std::cell::Cell::new(0),
            qtmr_hi_seq: std::vec![0x12, 0x13, 0x13, 0x13],
            qtmr_hi_pos: std::cell::Cell::new(0),
        };
        let t56 = vstmr::read_qtmr_56bit_atomic(&bus, SiliconAddrView::Physical, 8).unwrap();
        assert_eq!(t56, (0x13u64 << 32) | 0x42u64);
    }

    #[test]
    fn pack_roundtrip_and_error_paths_are_enforced() {
        let iq = [0i16, 0, i16::MIN, i16::MAX, -271, -188];
        let mut words = [0u32; 3];
        assert_eq!(mempool::pack_cs16_to_words(&iq, &mut words), Ok(3));
        assert_eq!(words[2], 0xFF44_FEF1);

        let mut rt = [0i16; 6];
        assert_eq!(
            mempool::unpack_mempool_to_cs16(&words, mempool::MempoolSampleFormat::Cs16IqLe, &mut rt),
            Ok(3)
        );
        assert_eq!(rt, iq);

        // BufferTooSmall and odd-length guards.
        let mut small = [0i16; 4];
        assert_eq!(
            mempool::unpack_mempool_to_cs16(&words, mempool::MempoolSampleFormat::Cs16IqLe, &mut small),
            Err(SiliconError::BufferTooSmall)
        );
        assert_eq!(
            mempool::pack_cs16_to_words(&[1, 2, 3], &mut words),
            Err(SiliconError::BadArgument)
        );

        // NBn 29-bit CH_POWER_028 accepts DDR only, never SMEM PA/VA.
        assert!(SiliconAddrView::DspVirtual.nb_ch_dma_accepted(0x8053_8A10));
        assert!(!SiliconAddrView::DspVirtual.nb_ch_dma_accepted(0xEC52_5E10));
        assert!(!SiliconAddrView::Physical.nb_ch_dma_accepted(0x81E7_7E10));

        // BusyTimeout when RXFE_BRDG BUSY_048 never clears.
        let mut bus = MockBus::new();
        bus.set(0xEC37_F048, 0x01);
        let d = [rxfe_brdg::RxfeBridgeDesc {
            flag: 1,
            path: 0,
            count_pairs: 0x300,
            dma_addr: 0xEC52_5E10,
        }];
        assert_eq!(
            rxfe_brdg::submit_rxfe_bridge(&mut bus, SiliconAddrView::DspVirtual, 1, &d, 5),
            Err(SiliconError::BusyTimeout)
        );
    }
}
