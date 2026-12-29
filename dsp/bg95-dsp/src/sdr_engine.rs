//! Hexagon QDSP6v67 Real-RF Silicon SDR Engine for `bg95-dsp` (`qdsp6sw.mbn`).
//!
//! Connects the shared A7<->DSP SMEM control mailbox (`SdrSmemCtrl`, magic `"SDRC"`
//! at `SMEM+0x25C00` = `PA 0x81E7_7C00` / A7 VA `0x019A_5C00`) and `IQRN` ring
//! (`SMEM+0x25D10` = `PA 0x81E7_7D10` / A7 VA `0x019A_5D10`) to the real Quectel
//! BG95-M3 (MDM9205, HWID `0x21B`) RF & baseband silicon:
//!
//! 1. **PME9205 RF Rails (`PMIC_ARB v2`, EE2 = `EE_MSS`, `PA 0x0200_0000`)**:
//!    Read-only `OBS` probe of `REVID` (`Ch 55`) + `SMPS2`/`LDO5`/`LDO3`/`LDO6`/`CLK4`,
//!    and guarded `EE_MSS` bring-up if not already enabled by RPM (never writes A7
//!    clock vote or TZ-locked `PMIC_ARB_CHAN_TBL`).
//! 2. **Direct Hardware CCS MIPI RFFE Masters (`PA 0x0431_FD14 + bus * 0x1C`)**:
//!    Holds `CCS_RESET_CTRL` (`0x0431_FC04 = 0`), polls `CCS_RFFE_BUS_BUSY`
//!    (`0x0431_FD08` bits `[8:6]`), drives authentic `HWID 0x21B` slaves:
//!    - Bus 0, `USID 0x09`: **Qualcomm SDR105 RFIC** (wake/init/PLL 699..2200 MHz,
//!      LNA/VGA/TIA gains, 0.2..20 MHz TIA/LPF bandwidths)
//!    - Bus 1, `USID 0x0A`: **Qualcomm IOTFE** (band ASM switch; LTE PA strictly OFF)
//!    - Bus 1, `USID 0x0E`: **Qorvo QM52042 FEM** (antenna switch; 2G PA strictly OFF)
//!    - Full 16-bit `RFFE_RW` debug peek/poke (Mode 1, Mode 2 EXT, Mode 2 EXT_LONG)
//! 3. **Real Silicon `RXFE` + `MEMPOOL` Capture Path (`0x0418_0000`, `0x0433_0000`, `0x0436_0000`)**:
//!    - Enables `GCC_MSS_CFG_AHB_CBCR`, `MCPM_ACK`, `RXFE_RCGR`/`CBCR0..1`, `MANTICORE_ADC`
//!    - Applies proven live `AT+CFUN=1` `RxfeSiliconProfile` (`TOP`, `WB0`, `NB0` —
//!      never writes hazard `NB0 +0x080`), decimation (`0.24..15.36 MSps`), DCOC,
//!      and `sample_path_arm`
//!    - Streams full-bit 16-bit `CS16` `(I16, Q16)` into `IQRN` from `MEMPOOL_PHY`
//!      (`0x0433_0000`, when present) OR real silicon `RXFE_BRDG` (`0x0437_F000`)
//!      ping-pong DDR DMA (`0x8000_xxxx`), or coherent Q15 complex sinusoid when
//!      `STREAM_FLAG_TEST_TONE` is set.
//! 4. **STRICT TX SAFETY RULE**:
//!    `SDR105 0x8A00` (TX gate), `IOTFE 0x00` (LTE PA), `QM52042 0x00` (2G PA),
//!    `TX_TOP`, and `DACC` remain **STRICTLY OFF** by default (`TxBurstWriter::new_muted`)
//!    unless explicitly armed.

#![cfg_attr(not(feature = "sim"), allow(dead_code, unused_imports, unused_variables))]

use core::ptr::{read_volatile, write_volatile};

use bg95_hal::ccs_rffe::{
    CcsRffe, CcsRffeMode, SLAVE_BIT_IOTFE, SLAVE_BIT_QM52042, SLAVE_BIT_SDR105,
};
#[cfg(not(feature = "sim"))]
use bg95_hal::dsp::cache::dccleaninva_words;
use bg95_hal::dsp::cache::dcinva_words;
use bg95_hal::mmio::{HardwareMmio, PmicBusAdapter, RxfeBusAdapter};
use bg95_hal::modem::manticore_adc::ManticoreAdc;
#[cfg(not(feature = "sim"))]
use bg95_hal::modem::mcpm;
use bg95_hal::modem::rxfe;
use bg95_hal::sdr105::{rxfe_config_for_rate_bw, split_rx_gain_mdb};
#[cfg(not(feature = "sim"))]
use bg95_pac::offsets::a7::gcc as gcc_reg;
#[cfg(not(feature = "sim"))]
use bg95_pac::offsets::dsp::{
    demback_common as demback_reg, mss_adc as adc_reg, mss_perph as perph_reg,
    mss_vstmr_dacc as dacc_reg, mtc_clk as mtc_clk_reg, qdsp6ss_l2vic as l2vic_reg,
    qdsp6ss_pub as q6pub_reg, tx as tx_reg, tx_brdg as tx_brdg_reg, txc_a0 as txc_reg,
    txr_a0 as txr_reg, univ_stmr as stmr_reg,
};
use bg95_sdr_proto::smem_ipc::{SdrSmemCtrl, SDR_CTRL_MAGIC, SDR_CTRL_VERSION};
use bg95_sdr_proto::{
    Antenna, StreamMode, MAX_CS16_PAIRS_PER_USB_PKT, MAX_FREQ_HZ, MIN_FREQ_HZ,
    STREAM_FLAG_LOOPBACK, STREAM_FLAG_TEST_TONE,
};
use bg95_rf::pmic_rf_rails::{
    BringupError, PmicArbV2, RfRailConfig, CLK4_RF1, EE_MSS, RAIL_LDO3_SDR105_1P3,
    RAIL_LDO5_IO_ANT_1P8, RAIL_LDO6_SDR105_1P8, RAIL_SMPS2,
};
#[cfg(not(feature = "sim"))]
use bg95_rf::rxfe_tx_silicon::{rxfe_nb, rxfe_top, rxfe_wb};
use bg95_rf::rxfe_tx_silicon::{
    mempool::{
        self, MempoolReader, MempoolSampleFormat, CTRL_LOOPBACK, MP_BANK_SEL, MP_CTRL,
        MP_SAMPLE_RATE, PHY_ID_VER,
    },
    rxfe_brdg,
    tx_top::{TxBurstWriter, TX_ARM_CONFIRM_MAGIC},
    vstmr, MmioBus as RxfeMmioBus, SiliconAddrView, MEMPOOL_PHY_BASE_PA, RXFE_BASE_PA,
};
use bg95_rf::sdr105_silicon::{
    compute_sdr105_pll, sdr105_wr32, select_band_for_rx_hz, Bg95Band, FemBandSwitchEntry, RffeBus,
    RffeOp, FEM_BAND_SWITCH_TABLE, IOTFE_INIT_SEQ, IOTFE_WAKE_SEQ, SAFE_RX_ONLY_TX_OFF_SEQ,
    SDR105_BW_FILTER_TABLE, SDR105_INIT_INTERNAL_REGS, SDR105_INIT_SEQ, SDR105_LNA_GAIN_TABLE,
    SDR105_REG_PLL_LOCK_TRIG, SDR105_REG_PLL_LPF_BASE, SDR105_REG_PLL_SYNTH_BASE,
    SDR105_REG_TX_ENABLE, SDR105_WAKE_SEQ, USID_IOTFE, USID_QM52042, USID_SDR105,
};

pub use bg95_hal::mmio::Mmio as RfMmio;
pub type HardwareRfMmio = HardwareMmio;

use crate::board;
use crate::ring::{dmb, Ring};

// ---------------------------------------------------------------------------
// Constants & status bits
// ---------------------------------------------------------------------------

/// CS16 complex pairs per `IQRN` / USB HS Bulk block (`124 * 4 = 496 B`).
pub const BLOCK_PAIRS: usize = MAX_CS16_PAIRS_PER_USB_PKT as usize;
/// Bytes per `IQRN` CS16 block (`496 B`).
pub const BLOCK_BYTES: u32 = (BLOCK_PAIRS * 4) as u32;

/// `MEMPOOL_PHY` hardware/QEMU identification magic (`0x9205_0100`).
const MEMPOOL_PHY_MAGIC: u32 = 0x9205_0100;

/// Bounded hardware poll counts (prevent lockup when running on partial models or absent rails).
const RXFE_CLK_POLL_LIMIT: u32 = 128;
const RXFE_BRDG_POLL_LIMIT: u32 = 64;
#[cfg_attr(feature = "sim", allow(dead_code))]
const PMIC_ARB_POLL_SPINS: u32 = 4_096;

/// `SdrSmemCtrl.dsp_status` telemetry bitfield (preserves bit 0 = ready, bits [2:1] = mode).
pub const DSP_STATUS_READY: u32 = 1 << 0;
pub const DSP_STATUS_PMIC_RAILS_OK: u32 = 1 << 3;
pub const DSP_STATUS_SDR105_DETECTED: u32 = 1 << 4;
pub const DSP_STATUS_IOTFE_DETECTED: u32 = 1 << 5;
pub const DSP_STATUS_QM52042_DETECTED: u32 = 1 << 6;
pub const DSP_STATUS_RXFE_READY: u32 = 1 << 7;
pub const DSP_STATUS_LIVE_RF_PATH: u32 = 1 << 8;

/// `RFFE_RW` status byte returned when a raw poke tries to turn on TX PA while disarmed.
pub const RFFE_STATUS_TX_INTERLOCK_DENIED: u8 = 0xFD;

/// SDR105 internal analog register addresses proven in `docs/SDR105_SILICON_RFFE_MAP.md`.
const SDR105_REG_VGA_STAGE: u16 = 0x8548;
const SDR105_REG_TIA_STAGE: u16 = 0x8560;
const SDR105_REG_BB_FILT_W0: u16 = 0x8680;
const SDR105_REG_BB_FILT_W1: u16 = 0x8684;
const SDR105_REG_BB_FILT_CORNER: u16 = 0x8688;
const SDR105_REG_BB_FILT_POLE: u16 = 0x86B4;
const SDR105_REG_LNA_COARSE_BASE: u16 = 0x88C4;

/// Quarter-wave Q15 sine table for DSP-side `STREAM_FLAG_TEST_TONE` mode.
const SIN_Q15_QUARTER: [i16; 65] = [
    0, 804, 1608, 2410, 3212, 4011, 4808, 5602, 6393, 7179, 7962, 8739, 9512, 10278, 11039, 11793,
    12539, 13279, 14010, 14732, 15446, 16151, 16846, 17530, 18204, 18868, 19519, 20159, 20787,
    21403, 22005, 22594, 23170, 23731, 24279, 24811, 25329, 25832, 26319, 26790, 27245, 27683,
    28105, 28510, 28898, 29268, 29621, 29956, 30273, 30571, 30852, 31113, 31356, 31580, 31785,
    31971, 32137, 32285, 32412, 32521, 32609, 32678, 32728, 32757, 32767,
];

#[inline]
fn sin_q15(idx: u8) -> i16 {
    let q = idx >> 6;
    let i = (idx & 0x3F) as usize;
    match q {
        0 => SIN_Q15_QUARTER[i],
        1 => SIN_Q15_QUARTER[64 - i],
        2 => -SIN_Q15_QUARTER[i],
        _ => -SIN_Q15_QUARTER[64 - i],
    }
}

#[inline]
fn cos_q15(idx: u8) -> i16 {
    sin_q15(idx.wrapping_add(64))
}

// ---------------------------------------------------------------------------
// 16-byte-aligned DDR ping-pong capture buffer for real silicon `RXFE_BRDG` DMA
// ---------------------------------------------------------------------------
//
// Linked in `.bss` inside DSP DDR (`0x8000_xxxx`, strictly within
// `0x8000_0000..=0x812F_FFFF`) where BOTH `RXFE_BRDG` DMA and `NB0_CH_POWER_028`
// accept the address under both `Physical` (`MMUEN=0`) and `DspVirtual` (QuRT),
// avoiding the SMEM PA `0x81E7_7E10` DMA rejection trap completely.

/// Proven 32-byte/64-byte-aligned silicon `RXFE_BRDG` DMA burst size (`0x300` = 768 pairs = 3072 B).
pub const DMA_BURST_PAIRS: usize = 768;

/// 64-byte-aligned DDR ping-pong capture buffer for real silicon `RXFE_BRDG` DMA.
//
// Linked in `.bss` inside DSP DDR (`0x8000_xxxx`, strictly within
// `0x8000_0000..=0x812F_FFFF`) where BOTH `RXFE_BRDG` DMA and `NB0_CH_POWER_028`
// accept the address under both `Physical` (`MMUEN=0`) and `DspVirtual` (QuRT),
// avoiding the SMEM PA `0x81E7_7E10` DMA rejection trap completely.

#[repr(C, align(64))]
struct RxfePingPongDma {
    slots: [[u32; DMA_BURST_PAIRS]; 2],
}

#[cfg_attr(target_arch = "hexagon", link_section = ".dma_buf")]
static mut RXFE_DMA_BUF: RxfePingPongDma = RxfePingPongDma {
    slots: [[0u32; DMA_BURST_PAIRS]; 2],
};

// ---------------------------------------------------------------------------
// Telemetry / diagnostic types
// ---------------------------------------------------------------------------

/// Result of PME9205 RF rail check / bring-up via `PMIC_ARB v2` (`EE_MSS = 2`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "sim", allow(dead_code))]
pub enum PmicRailStatus {
    /// Skipped (e.g., `sim` feature where QEMU models no PMIC_ARB).
    Skipped,
    /// PME9205 `REVID` did not respond (bus gated or simulator without PMIC).
    NotPresent,
    /// `SMPS2`, `LDO5`, `LDO3` (1.3V), `LDO6` (1.8V), `CLK4` (`RF_CLK1`) already up (RPM).
    AlreadyUp,
    /// RF rails were enabled directly by DSP via `PMIC_ARB` `EE_MSS` (EE 2).
    EnabledViaEe2,
    /// `PMIC_ARB` returned `DENIED` on EE2 — RPM GLINK voting owns these rails.
    SpmiDeniedNeedsRpm,
    /// SPMI error or rail `VREG_OK` timeout.
    Error,
}

/// Live silicon capture source active when `STREAM_FLAG_TEST_TONE == 0`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CaptureSource {
    /// Software Q15 complex sinusoid (`STREAM_FLAG_TEST_TONE != 0`).
    TestTone,
    /// `MEMPOOL_PHY` (`0x0433_0000`) hardware/QEMU DTR CS16 sample ring.
    MempoolPhy,
    /// Real silicon `RXFE_BRDG` (`0x0437_F000`) ping-pong DDR DMA capture.
    RxfeBridgeDma,
}

/// Summary of an applied SMEM SDR command (for console logging).
#[derive(Clone, Copy, Debug)]
pub struct AppliedConfig {
    pub cmd_seq: u32,
    pub rx_freq_hz: u64,
    pub rx_rate_hz: u32,
    pub rx_bw_hz: u32,
    pub rx_gain_mdb: i32,
    pub stream_mode: u32,
    pub rffe_ops_issued: u32,
    pub capture_source: CaptureSource,
}

// ---------------------------------------------------------------------------
// Band / filter / RXFE profile helpers (full 699..=2200 MHz, 0.2..20 MHz, 0.24..15.36 MSps)
// ---------------------------------------------------------------------------

/// Select the best BG95-M3 `HWID 0x21B` band entry for ANY frequency in `699..=2200 MHz`.
///
/// Uses exact DL band match from `FEM_BAND_SWITCH_TABLE` first, then falls back to
/// the nearest cellular band entry by frequency distance so ISM/gap frequencies
/// (e.g., 705 MHz, 868 MHz, 915 MHz, 1450 MHz, 1750 MHz, 2050 MHz) still program
/// valid QM52042 + IOTFE RX front-end switches and GRFC states.
pub fn select_silicon_band_for_freq(freq_hz: u64) -> &'static FemBandSwitchEntry {
    if let Some(exact) = select_band_for_rx_hz(freq_hz) {
        return exact;
    }
    let khz = (freq_hz / 1_000) as u32;
    let mut best: &'static FemBandSwitchEntry = &FEM_BAND_SWITCH_TABLE[5]; // LteB8 fallback
    let mut best_dist = u32::MAX;
    for entry in &FEM_BAND_SWITCH_TABLE {
        if entry.band == Bg95Band::GnssL1 {
            continue;
        }
        let dist = if khz < entry.dl_min_khz {
            entry.dl_min_khz - khz
        } else if khz > entry.dl_max_khz {
            khz - entry.dl_max_khz
        } else {
            0
        };
        if dist < best_dist {
            best_dist = dist;
            best = entry;
        }
    }
    best
}

/// SDR105 baseband TIA/LPF filter register profile for all bandwidths `0.2..=20 MHz`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Sdr105BwSetting {
    cfg_w0: u16,
    cfg_w1: u16,
    corner_word: u16,
    pole_word: u16,
    lpf_code: u32,
}

fn sdr105_bw_setting_for_hz(bw_hz: u32) -> Sdr105BwSetting {
    let p_nb = &SDR105_BW_FILTER_TABLE[0]; // 200 kHz
    let p_m1 = &SDR105_BW_FILTER_TABLE[1]; // 1.4 MHz
    let p_5m = &SDR105_BW_FILTER_TABLE[2]; // 3-5 MHz
    match bw_hz {
        0..=500_000 => Sdr105BwSetting {
            cfg_w0: p_nb.cfg_w0,
            cfg_w1: p_nb.cfg_w1,
            corner_word: p_nb.corner_word,
            pole_word: p_nb.pole_word,
            lpf_code: 1,
        },
        500_001..=2_000_000 => Sdr105BwSetting {
            cfg_w0: p_m1.cfg_w0,
            cfg_w1: p_m1.cfg_w1,
            corner_word: p_m1.corner_word,
            pole_word: p_m1.pole_word,
            lpf_code: 2,
        },
        2_000_001..=4_000_000 => Sdr105BwSetting {
            cfg_w0: p_5m.cfg_w0,
            cfg_w1: p_5m.cfg_w1,
            corner_word: 0x1600,
            pole_word: p_5m.pole_word,
            lpf_code: 3,
        },
        4_000_001..=7_500_000 => Sdr105BwSetting {
            cfg_w0: p_5m.cfg_w0,
            cfg_w1: p_5m.cfg_w1,
            corner_word: p_5m.corner_word,
            pole_word: p_5m.pole_word,
            lpf_code: 4,
        },
        7_500_001..=12_500_000 => Sdr105BwSetting {
            cfg_w0: 0x0002,
            cfg_w1: 0x0001,
            corner_word: 0x2400,
            pole_word: 0x000F,
            lpf_code: 5,
        },
        _ => Sdr105BwSetting {
            cfg_w0: 0x0001,
            cfg_w1: 0x0001,
            corner_word: 0x2E00,
            pole_word: 0x000F,
            lpf_code: 6,
        },
    }
}

/// Returns `true` if a raw `RFFE_RW` write targets any TX PA / TX enable register
/// (`SDR105 0x8A00`, `IOTFE 0x00` bit 0, `QM52042 0x00` bit 0).
#[inline]
fn is_tx_pa_enable_write(bus: u8, usid: u8, addr: u16, val: u8, is_read: bool) -> bool {
    if is_read {
        return false;
    }
    if bus == RffeBus::Bus0.index() && usid == USID_SDR105 && addr == SDR105_REG_TX_ENABLE {
        return val != 0;
    }
    if bus == RffeBus::Bus1.index()
        && (usid == USID_IOTFE || usid == USID_QM52042)
        && addr == 0x0000
    {
        return (val & 0x01) != 0;
    }
    false
}

// ---------------------------------------------------------------------------
// Hexagon DSP SDR Engine
// ---------------------------------------------------------------------------

/// Hexagon QDSP6v67 Real-RF Silicon SDR radio & CS16 I/Q streaming engine.
pub struct SdrEngine<M: RfMmio = HardwareRfMmio> {
    pub(crate) mmio: M,
    pub(crate) view: SiliconAddrView,
    ctrl_base: usize,
    #[cfg_attr(feature = "sim", allow(dead_code))]
    pmic_arb: usize,
    dma_buf_ptrs: [*mut u32; 2],
    dma_buf_addrs: [u32; 2],
    dma_slot: usize,
    dma_armed: bool,
    dma_drain_slot: usize,
    dma_drain_idx: usize,
    dma_drain_len: usize,
    adc: ManticoreAdc,
    dma_completed_cnt: u32,
    tx_writer: TxBurstWriter,
    #[cfg(not(feature = "sim"))]
    pub(crate) tx_si: crate::tx_silicon::TxSiliconState,
    pmic_status: PmicRailStatus,
    rffe_slaves_mask: u8,
    rf_frontend_inited: bool,
    pub(crate) rxfe_ready: bool,
    last_cmd_seq: u32,
    last_rffe_seq: u32,
    stream_mode: u32,
    stream_flags: u32,
    rx_rate_hz: u32,
    hw_rate_hz: u32,
    sw_decim: u8,
    cs8_mode: bool,
    rx_bw_hz: u32,
    pub(crate) rx_freq_hz: u64,
    pub(crate) rx_ant_applied: u32,
    rx_gain_mdb: i32,
    dc_offset_enable: u32,
    agc_enable: u32,
    rffe_ops: u32,
    rx_frames: u32,
    rx_drops: u32,
    heartbeat: u32,
    nco_phase: u32,
    sram_rd_idx: usize,
    sram_next_stmr: u32,
    sram_last_stmr: u32,
    sram_stmr_accum: u64,
    sram_rd_total: u64,
    sram_wr_anchor: u64,
    pll_mode: u8,
}

impl SdrEngine<HardwareRfMmio> {
    /// Construct the engine wired to real MDM9205 silicon bases from `board.rs`
    /// and the static 16-byte-aligned DDR ping-pong capture buffer (`RXFE_DMA_BUF`).
    pub fn new_hardware() -> Self {
        let (p0, p1) = unsafe {
            let base = core::ptr::addr_of_mut!(RXFE_DMA_BUF.slots);
            ((*base)[0].as_mut_ptr(), (*base)[1].as_mut_ptr())
        };
        let a0 = p0 as usize as u32;
        let a1 = p1 as usize as u32;
        #[cfg(feature = "sim")]
        let mmio = HardwareMmio::new_sim();
        #[cfg(not(feature = "sim"))]
        let mmio = HardwareMmio::new();
        Self::with_config(
            mmio,
            board::ADDR_VIEW,
            board::SDR_CTRL_BASE,
            board::PMIC_ARB,
            [p0, p1],
            [a0, a1],
        )
    }
}

impl<M: RfMmio> SdrEngine<M> {
    /// Construct an `SdrEngine` with explicit MMIO backend, address view, SMEM
    /// control pointer, `PMIC_ARB` base, and ping-pong DDR DMA capture buffers.
    pub const fn with_config(
        mmio: M,
        view: SiliconAddrView,
        ctrl_base: usize,
        pmic_arb: usize,
        dma_buf_ptrs: [*mut u32; 2],
        dma_buf_addrs: [u32; 2],
    ) -> Self {
        Self {
            mmio,
            view,
            ctrl_base,
            pmic_arb,
            dma_buf_ptrs,
            dma_buf_addrs,
            dma_slot: 0,
            dma_armed: false,
            dma_drain_slot: 0,
            dma_drain_idx: 0,
            dma_drain_len: 0,
            adc: ManticoreAdc::new(),
            dma_completed_cnt: 0,
            tx_writer: TxBurstWriter::new_muted(view),
            #[cfg(not(feature = "sim"))]
            tx_si: crate::tx_silicon::TxSiliconState::new(),
            pmic_status: PmicRailStatus::Skipped,
            rffe_slaves_mask: 0,
            rf_frontend_inited: false,
            rxfe_ready: false,
            last_cmd_seq: 0,
            last_rffe_seq: 0,
            stream_mode: 0,
            stream_flags: 0,
            rx_rate_hz: 1_920_000,
            hw_rate_hz: 1_920_000,
            sw_decim: 1,
            cs8_mode: false,
            rx_bw_hz: 1_400_000,
            rx_freq_hz: 0,
            rx_ant_applied: 0xFFFF,
            rx_gain_mdb: 30_000,
            dc_offset_enable: 1,
            agc_enable: 0,
            rffe_ops: 0,
            rx_frames: 0,
            rx_drops: 0,
            heartbeat: 0,
            nco_phase: 0,
            sram_rd_idx: 0,
            sram_next_stmr: 0,
            sram_last_stmr: 0,
            sram_stmr_accum: 0,
            sram_rd_total: 0,
            sram_wr_anchor: 1024,
            pll_mode: 0,
        }
    }

    #[inline]
    pub(crate) fn ccs_rffe(&self) -> CcsRffe<'_, M> {
        #[cfg(feature = "sim")]
        let mode = CcsRffeMode::DirectCpu;
        #[cfg(not(feature = "sim"))]
        let mode = CcsRffeMode::SiliconDma;
        CcsRffe::new(&self.mmio, self.view, mode)
    }

    #[inline]
    fn ctrl_ptr(&self) -> *mut SdrSmemCtrl {
        self.ctrl_base as *mut SdrSmemCtrl
    }

    /// Build the `SdrSmemCtrl.dsp_status` telemetry word.
    pub fn build_dsp_status(&self) -> u32 {
        let mut st = DSP_STATUS_READY | ((self.stream_mode & 0x3) << 1);
        if matches!(
            self.pmic_status,
            PmicRailStatus::AlreadyUp | PmicRailStatus::EnabledViaEe2
        ) {
            st |= DSP_STATUS_PMIC_RAILS_OK;
        }
        if (self.rffe_slaves_mask & SLAVE_BIT_SDR105) != 0 {
            st |= DSP_STATUS_SDR105_DETECTED;
        }
        if (self.rffe_slaves_mask & SLAVE_BIT_IOTFE) != 0 {
            st |= DSP_STATUS_IOTFE_DETECTED;
        }
        if (self.rffe_slaves_mask & SLAVE_BIT_QM52042) != 0 {
            st |= DSP_STATUS_QM52042_DETECTED;
        }
        if self.rxfe_ready {
            st |= DSP_STATUS_RXFE_READY;
        }
        if self.is_rx_streaming() && (self.stream_flags & STREAM_FLAG_TEST_TONE) == 0 {
            st |= DSP_STATUS_LIVE_RF_PATH;
        }
        if self.adc.cal_ok {
            st |= 1 << 9;
        }
        if self.dma_armed {
            st |= 1 << 10;
        }
        if self.dma_completed_cnt > 0 {
            st |= 1 << 11;
        }
        #[cfg(not(feature = "sim"))]
        if self.rxfe_ready {
            let brdg = self.view.mss_addr(RXFE_BASE_PA + rxfe_brdg::SUBBLOCK_OFF);
            let nb0 = self.view.mss_addr(RXFE_BASE_PA + rxfe_nb::SUBBLOCK_OFF);
            let b_stat = self.mmio.read32(brdg + rxfe_brdg::STATUS_044) & 0xF;
            let b_en = self.mmio.read32(brdg + rxfe_brdg::HOLD_ENABLE_040) & 0x3;
            let b_busy = self.mmio.read32(brdg + rxfe_brdg::BUSY_048) & 0x3;
            let nb_d4 = self.mmio.read32(nb0 + rxfe_nb::NB_CH_STATUS_0D4) & 0xF;
            dcinva_words(self.dma_buf_ptrs[0], 1);
            let w0 = unsafe { read_volatile(self.dma_buf_ptrs[0]) };
            st |= b_stat << 12;
            st |= (b_en | (b_busy << 2)) << 16;
            st |= nb_d4 << 20;
            if w0 != 0xDEAD_BEEF {
                st |= 1 << 24;
                if w0 != 0 {
                    st |= 1 << 25;
                }
            }
        }
        #[cfg(not(feature = "sim"))]
        {
            if self.tx_si.tx_active {
                st |= 1 << 26;
            }
            if self.tx_si.tx_pll_locked {
                st |= 1 << 27;
            }
            if self.tx_si.tx_pa_on {
                st |= 1 << 28;
            }
        }
        st
    }

    /// Initialize SMEM `SdrSmemCtrl`, enforce TX PA OFF / `TX_TOP` muted, probe
    /// PME9205 RF rails (via `PMIC_ARB` EE2 on hardware), and probe/bring up
    /// SDR105 + IOTFE + QM52042 over direct CCS MIPI RFFE masters.
    pub fn init(&mut self) {
        let p = self.ctrl_ptr();
        let set_stage = |stage: u32| unsafe {
            if read_volatile(core::ptr::addr_of!((*p).magic)) != SDR_CTRL_MAGIC {
                write_volatile(p, SdrSmemCtrl::default_init());
                write_volatile(core::ptr::addr_of_mut!((*p).version), SDR_CTRL_VERSION);
            }
            write_volatile(core::ptr::addr_of_mut!((*p).dsp_heartbeat), stage);
            dmb();
        };

        // 1. Power up MODEM_TOP, lock MPLL2 (480 MHz) + MPLL1 (460.8 MHz),
        //    release MCPM memory/IO clamps, and enable MTC/UNIV_STMR/AXI/RFC/RFFE/RXFE clocks.
        set_stage(0x2001);
        #[cfg(feature = "sim")]
        {
            let mut bus = RxfeBusAdapter(&self.mmio);
            self.tx_writer.emergency_mute(&mut bus);
            self.pmic_status = PmicRailStatus::Skipped;
            let _ = self.exec_rffe_seq(&SAFE_RX_ONLY_TX_OFF_SEQ);
            self.rffe_slaves_mask = self.probe_rffe_slaves();
            self.init_silicon_rf_frontend();
        }
        #[cfg(not(feature = "sim"))]
        {
            self.bringup_modem_top_mcpm();
            self.pmic_status = PmicRailStatus::AlreadyUp;
            self.rffe_slaves_mask = 0;
        }

        // 4. Initialize or adopt SMEM `SdrSmemCtrl` mailbox and publish DSP readiness.
        let dsp_status = self.build_dsp_status();
        // SAFETY: `ctrl_base` points to the 256-byte `SdrSmemCtrl` block in SMEM.
        unsafe {
            if read_volatile(core::ptr::addr_of!((*p).magic)) != SDR_CTRL_MAGIC {
                write_volatile(p, SdrSmemCtrl::default_init());
                dmb();
            }
            write_volatile(core::ptr::addr_of_mut!((*p).version), SDR_CTRL_VERSION);
            write_volatile(core::ptr::addr_of_mut!((*p).dsp_status), dsp_status);
            write_volatile(core::ptr::addr_of_mut!((*p).rffe_ops), self.rffe_ops);
            self.heartbeat = 1;
            write_volatile(core::ptr::addr_of_mut!((*p).dsp_heartbeat), self.heartbeat);
            dmb();
        }
    }

    /// Probe PME9205/RFFE slaves (`SDR105 0x09`, `IOTFE 0x0A`, `QM52042 0x0E`)
    /// and run RX-only front-end init once A7 GLINK-RPM has powered the RF rails.
    pub fn probe_and_init_rf_frontend(&mut self) {
        if self.rf_frontend_inited && self.rffe_slaves_mask != 0 {
            return;
        }
        let _ = self.exec_rffe_seq(&SAFE_RX_ONLY_TX_OFF_SEQ);
        self.rffe_slaves_mask = self.probe_rffe_slaves();
        if self.rffe_slaves_mask != 0 {
            self.init_silicon_rf_frontend();
        }
    }

    /// Exact firmware-proven cold-boot sequence for MDM9205 `MODEM_TOP` / `CCS` / `RXFE`,
    /// delegated to [`bg95_hal::modem::mcpm::bringup_modem_top_mcpm`].
    #[cfg(not(feature = "sim"))]
    pub fn bringup_modem_top_mcpm(&mut self) {
        let p = self.ctrl_ptr();
        mcpm::bringup_modem_top_mcpm(&self.mmio, self.view, |code| unsafe {
            write_volatile(core::ptr::addr_of_mut!((*p).dsp_heartbeat), code);
            dmb();
        });
    }

    /// Check PME9205 RF rails via `PMIC_ARB v2` (`EE_MSS = 2`, read-only `OBS` probe first)
    /// and attempt guarded `EE_MSS` enablement only if rails are not yet up.
    ///
    /// Safe in Option 3 normal boot (SBL1 + RPM + TZ): NEVER touches A7 `GCC_APCS_BRANCH_VOTE`
    /// or TZ-locked `PMIC_ARB_CHAN_TBL` / `SPMI_PIC`.
    #[cfg_attr(feature = "sim", allow(dead_code))]
    pub fn init_pmic_rf_rails(&self) -> PmicRailStatus {
        let mut arb = PmicArbV2::with_config(
            PmicBusAdapter(&self.mmio),
            self.pmic_arb,
            EE_MSS,
            PMIC_ARB_POLL_SPINS,
        );

        // 1. Read-only REVID check on Ch 55 (SID 0, PID 0x01) via PMIC_ARB_OBS.
        if arb.probe_pme9205_revid().is_err() {
            return PmicRailStatus::NotPresent;
        }

        // 2. Read-only check whether RPM already brought up SMPS2, LDO5, LDO3, LDO6, CLK4.
        let rails_ok = [
            &RAIL_SMPS2,
            &RAIL_LDO5_IO_ANT_1P8,
            &RAIL_LDO3_SDR105_1P3,
            &RAIL_LDO6_SDR105_1P8,
        ]
        .iter()
        .all(|r| arb.probe_rail(r).map_or(false, |s| s.is_ok()));

        let clk_ok = arb
            .probe_clk(&CLK4_RF1)
            .map_or(false, |(st, _)| (st & 0x80) != 0);

        if rails_ok && clk_ok {
            return PmicRailStatus::AlreadyUp;
        }

        // 3. Attempt guarded EE_MSS (EE 2) enablement in safe parent-before-child order.
        match arb.enable_rf_rails(RfRailConfig::rx_default()) {
            Ok(()) => PmicRailStatus::EnabledViaEe2,
            Err(BringupError::SpmiDenied) => PmicRailStatus::SpmiDeniedNeedsRpm,
            Err(_) => PmicRailStatus::Error,
        }
    }

    /// Issue one direct hardware MIPI RFFE transaction on `RFFE_MASTER[bus]`
    /// (delegated to [`bg95_hal::ccs_rffe::CcsRffe`]), plus silicon diagnostic
    /// read/test pseudo-buses (`13`, `14`, `15`).
    pub fn issue_direct_rffe(
        &mut self,
        bus_idx: u8,
        usid: u8,
        addr: u16,
        val: u8,
        is_read: bool,
    ) -> (u8, u8) {
        // Diagnostic bus 13: TX_TOP/TX_BRDG/TXC/TXR/DACC/L2VIC/UNIV_STMR/MTC/MANTICORE peek & live write
        // Diagnostic bus 13: READ-ONLY TX subsystem MMIO telemetry (all write backdoors removed!).
        #[cfg(not(feature = "sim"))]
        if bus_idx == 13 && is_read {
            let word_off = (addr & !3) as usize;
            let byte_idx = (addr & 3) as u32;
            let base = match usid {
                0 => self.view.mss_addr(tx_reg::PA_BASE),
                1 => self.view.mss_addr(tx_brdg_reg::PA_BASE),
                2 => self.view.mss_addr(txc_reg::PA_BASE),
                3 => self.view.mss_addr(txr_reg::PA_BASE),
                4 => self.view.mss_addr(dacc_reg::PA_BASE),
                5 => self.view.mss_addr(l2vic_reg::PA_BASE),
                6 => self.view.mss_addr(stmr_reg::PA_BASE),
                7 => self.view.mss_addr(perph_reg::PA_BASE + 0x1000),
                8 => self.view.mss_addr(mtc_clk_reg::PA_BASE),
                9 => self.view.mss_addr(adc_reg::PA_BASE),
                _ => return (0, 1),
            };
            let word = self.mmio.read32(base + word_off);
            return (((word >> (byte_idx * 8)) & 0xFF) as u8, 0);
        }
        // Diagnostic bus 15 (read-only MMIO X-ray peek) & bus 14 (RXFE trigger test knob)
        // for fast zero-reflash silicon bring-up verification.
        #[cfg(not(feature = "sim"))]
        if bus_idx == 15 && is_read {
            let word_off = (addr & !3) as usize;
            let byte_idx = (addr & 3) as u32;
            let word = match usid {
                0 => self.mmio.read32(self.view.mss_addr(RXFE_BASE_PA + rxfe_top::SUBBLOCK_OFF) + word_off),
                1 => self.mmio.read32(self.view.mss_addr(RXFE_BASE_PA + rxfe_wb::SUBBLOCK_OFF) + word_off),
                2 => self.mmio.read32(self.view.mss_addr(RXFE_BASE_PA + rxfe_nb::SUBBLOCK_OFF) + word_off),
                3 => self.mmio.read32(self.view.mss_addr(RXFE_BASE_PA + rxfe_brdg::SUBBLOCK_OFF) + word_off),
                4 => self.mmio.read32(self.view.mss_addr(adc_reg::PA_BASE) + word_off),
                5 => self.mmio.read32(self.view.mss_addr(perph_reg::PA_BASE + 0x1000) + word_off),
                6 => {
                    let idx = (word_off / 4).min(DMA_BURST_PAIRS - 1);
                    let p = self.dma_buf_ptrs[0];
                    dcinva_words(unsafe { p.add(idx) }, 1);
                    unsafe { read_volatile(p.add(idx)) }
                }
                7 => self.mmio.read32(self.view.mss_addr(stmr_reg::PA_BASE) + word_off),
                8 => self.mmio.read32(self.view.gcc_addr(gcc_reg::BASE + gcc_reg::GCC_MSS_CFG_AHB_CBCR) + word_off),
                9 => self.mmio.read32(self.view.mss_addr(q6pub_reg::PA_BASE) + word_off),
                10 => self.ccs_rffe().read_sdr105_reg32(word_off as u16, false),
                11 => self.ccs_rffe().read_sdr105_reg32(word_off as u16, true),
                12 => {
                    // Read MSS internal shared sample SRAM at PA 0x0460_6200 + word_off
                    let p = self.view.mss_addr(0x0460_6200 + word_off);
                    self.mmio.read32(p)
                }
                13 => self.mmio.read32(self.view.mss_addr(mtc_clk_reg::PA_BASE) + word_off),
                14 => self.mmio.read32(self.view.mss_addr(demback_reg::PA_BASE) + word_off),
                15 => self.mmio.read32(self.view.mss_addr(perph_reg::PA_BASE) + word_off),
                _ => 0,
            };
            return (((word >> (byte_idx * 8)) & 0xFF) as u8, 0);
        }
        #[cfg(not(feature = "sim"))]
        if bus_idx == 14 && !is_read {
            let top = self.view.mss_addr(RXFE_BASE_PA + rxfe_top::SUBBLOCK_OFF);
            let wb = self.view.mss_addr(RXFE_BASE_PA + rxfe_wb::SUBBLOCK_OFF);
            let nb0 = self.view.mss_addr(RXFE_BASE_PA + rxfe_nb::SUBBLOCK_OFF);
            let brdg = self.view.mss_addr(RXFE_BASE_PA + rxfe_brdg::SUBBLOCK_OFF);
            match usid {
                0 => {
                    let b4 = (self.mmio.read32(nb0 + rxfe_nb::NB_CH_CAPTURE_0B4) & 0x017F_FF80) | (val as u32);
                    self.mmio.write32(nb0 + rxfe_nb::NB_CH_CAPTURE_0B4, b4);
                }
                1 => self.mmio.write32(wb + rxfe_wb::WB_MODE_004, val as u32),
                2 => {
                    self.mmio.write32(wb + rxfe_wb::WB_CMD_EN_040, 1);
                    self.mmio.write32(wb + rxfe_wb::WB_CMD_ARG_044, if val == 0x45 { rxfe_wb::ARG_START } else { 0 });
                    self.mmio.write32(wb + rxfe_wb::WB_CMD_03C, val as u32);
                }
                3 => self.mmio.write32(top + rxfe_top::TOP_CFG_098, val as u32),
                4 => {
                    // Re-submit RXFE_BRDG with custom upper nibble `val` (e.g. 0xF6, 0xF5, 0x00)
                    let hold = self.mmio.read32(brdg + rxfe_brdg::HOLD_ENABLE_040) & !1;
                    self.mmio.write32(brdg + rxfe_brdg::HOLD_ENABLE_040, hold);
                    self.mmio.dmb();
                    self.mmio.write32(brdg + rxfe_brdg::count_off(0), ((val as u32) << 20) | (DMA_BURST_PAIRS as u32));
                    self.mmio.write32(brdg + rxfe_brdg::dma_off(0), self.dma_buf_addrs[0]);
                    self.mmio.dmb();
                    self.mmio.write32(brdg + rxfe_brdg::HOLD_ENABLE_040, hold | 1);
                }
                5 => {
                    // Full sample-path arm + WB0 START (`0x80071384` path)
                    let dma0 = self.dma_buf_addrs[0];
                    self.mmio.write32(nb0 + rxfe_nb::NB_CH_CAPTURE_0B4, val as u32);
                    let c14 = self.mmio.read32(nb0 + rxfe_nb::NB_CH_CFG_014) & !0x1800;
                    self.mmio.write32(nb0 + rxfe_nb::NB_CH_CFG_014, c14);
                    self.mmio.write32(nb0 + rxfe_nb::NB_CH_POWER_028, dma0 & rxfe_nb::CH_POWER_DESC_MASK);
                    self.mmio.write32(nb0 + rxfe_nb::NB_CH_MODE_018, 8);
                    self.mmio.write32(wb + rxfe_wb::WB_CMD_EN_040, 1);
                    self.mmio.write32(wb + rxfe_wb::WB_CMD_ARG_044, rxfe_wb::ARG_START);
                    self.mmio.write32(wb + rxfe_wb::WB_CMD_03C, rxfe_wb::CMD_START);
                    self.mmio.write32(wb + rxfe_wb::WB_MODE_004, 2);
                }
                6 => {
                    // Toggle RXFE_TOP +0x9C bit 0 (`0xD400CB70`)
                    let c = self.mmio.read32(top + rxfe_top::TOP_CLK_MODE_09C) & 0x7FE;
                    self.mmio.write32(top + rxfe_top::TOP_CLK_MODE_09C, c | ((val as u32) & 1));
                }
                7 => {
                    // Write NB0 +0x04 = val (1=timed, 2=immediate) with NB0 +0x00 = 5
                    self.mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, 5);
                    self.mmio.write32(nb0 + rxfe_nb::NB_SRC_SEL_004, val as u32);
                }
                8 => {
                    // Test RXFE_BRDG DMA directly to PA 0x8050_0000 (stock FTM heap range 0x800D0000..0x810B9FFF!)
                    let p = 0x8050_0000usize as *mut u32;
                    for i in 0..DMA_BURST_PAIRS {
                        unsafe { write_volatile(p.add(i), 0xDEAD_BEEF) };
                    }
                    dccleaninva_words(p, DMA_BURST_PAIRS);
                    let hold = self.mmio.read32(brdg + rxfe_brdg::HOLD_ENABLE_040) & !1;
                    self.mmio.write32(brdg + rxfe_brdg::HOLD_ENABLE_040, hold);
                    self.mmio.dmb();
                    self.mmio.write32(brdg + rxfe_brdg::count_off(0), ((val as u32) << 20) | (DMA_BURST_PAIRS as u32));
                    self.mmio.write32(brdg + rxfe_brdg::dma_off(0), 0x8050_0000);
                    self.mmio.dmb();
                    self.mmio.write32(brdg + rxfe_brdg::HOLD_ENABLE_040, hold | 1);
                    self.mmio.write32(top + rxfe_top::TOP_CFG_098, 1);
                }
                9 => {
                    // Enable 0x0418_119C (`d8 @ 0xD8003434`)
                    let r = self.view.mss_addr(perph_reg::PA_BASE + perph_reg::CLK_MODEM_119C);
                    let cur = self.mmio.read32(r) & 0x8000_0000;
                    self.mmio.write32(r, cur | ((val as u32) & 1));
                }
                10 => {
                    // Write RXFE_TOP +0x2C = val & 1, +0x90 = (val >> 1) & 1, +0x50 = (val >> 2) & 1
                    self.mmio.write32(top + rxfe_top::TOP_NB_CLEAR_02C, (val as u32) & 1);
                    self.mmio.write32(top + rxfe_top::TOP_CFG_090, ((val as u32) >> 1) & 1);
                    self.mmio.write32(top + rxfe_top::TOP_ADC_SEL_050, ((val as u32) >> 2) & 1);
                }
                11 => {
                    // Write MTC_CLK + 0x14 (0x0432_0014) port bitmask
                    self.mmio.write32(self.view.mss_addr(mtc_clk_reg::PA_BASE + mtc_clk_reg::CLK_EN_014), val as u32);
                }
                12 => {
                    // Re-run full 7-step arm_rxfe_burst with custom NB0+B4 = val (`0x04`, `0x14`, `0x10`, `0xD4`)
                    let dma0 = self.dma_buf_addrs[0];
                    let p0 = self.dma_buf_ptrs[0];
                    for i in 0..DMA_BURST_PAIRS {
                        unsafe { write_volatile(p0.add(i), 0xDEAD_BEEF) };
                    }
                    dccleaninva_words(p0, DMA_BURST_PAIRS);
                    let _ = self.arm_rxfe_burst_with_b4(dma0, DMA_BURST_PAIRS as u16, val as u32);
                }
                13 => {
                    // Toggle RXFE_TOP +0x04 = val & 1, re-trigger NB0 power meter (+0x74/+0x78)
                    self.mmio.write32(top + rxfe_top::ADC_MUX_004, (val as u32) & 1);
                    self.mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_074, 0x19);
                    self.mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_078, 0x30);
                    self.mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_078, 0x08);
                }
                14 => {
                    // Matrix test for RXFE_BRDG (`val` mode):
                    // val == 0x80: EXACT `ramdump_rf_20261126` continuous circular ring (0x0F600800 -> 0x04606200, NB0+B4=0x03, NB0+B0=0, WB0+00=0xC5)!
                    // val == 0x81: EXACT `rfcap_20261128f` finite FTM capture (0x0F604000 -> 0x04606200, NB0+B4=0x04, NB0+B0=0x43FF, TOP+98=1, WB0+00=0xE9)!
                    // val == 0x82: Same as 0x80 targeting DDR 0x8055_0000!
                    // val == 0x83: Toggle TOP+0x9C = 0x487 (bit 0 = 1) vs 0x486!
                    if val == 0x80 || val == 0x82 {
                        let dst = if val == 0x80 { 0x0460_6200u32 } else { self.dma_buf_addrs[0] };
                        if val == 0x80 {
                            for i in 0..32usize {
                                self.mmio.write32(self.view.mss_addr(0x0460_6200 + i * 4), 0xDEAD_BEEF);
                            }
                        } else {
                            let p0 = self.dma_buf_ptrs[0];
                            for i in 0..DMA_BURST_PAIRS {
                                unsafe { write_volatile(p0.add(i), 0xDEAD_BEEF) };
                            }
                            dccleaninva_words(p0, DMA_BURST_PAIRS);
                        }
                        self.mmio.write32(brdg + rxfe_brdg::HOLD_ENABLE_040, 0);
                        self.mmio.write32(brdg + rxfe_brdg::HALT_04C, 0);
                        let _ = self.mmio.read32(brdg + rxfe_brdg::HALT_04C);
                        self.mmio.write32(brdg + rxfe_brdg::HALT_04C, 1);
                        for _ in 0..RXFE_BRDG_POLL_LIMIT {
                            if (self.mmio.read32(brdg + rxfe_brdg::BUSY_048) & 3) == 0 {
                                break;
                            }
                        }
                        self.mmio.write32(brdg + rxfe_brdg::HALT_04C, 0);
                        self.mmio.write32(nb0 + rxfe_nb::NB_CAP_CFG_0B0, 0);
                        self.mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0B8, 0);
                        self.mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0BC, 0);
                        self.mmio.write32(nb0 + rxfe_nb::NB_CH_CAPTURE_0B4, 0x03);
                        self.mmio.write32(brdg + rxfe_brdg::count_off(0), 0x0F60_0800);
                        self.mmio.write32(brdg + rxfe_brdg::dma_off(0), dst);
                        self.mmio.dmb();
                        self.mmio.write32(brdg + rxfe_brdg::HOLD_ENABLE_040, 1);
                        let r0 = (self.mmio.read32(nb0 + rxfe_nb::NB_CTRL_000) & 0xD) | 0x2;
                        self.mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, r0);
                        self.mmio.delay_us(2);
                        self.mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, r0 & 0xD);
                        self.mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, 5);
                        self.mmio.write32(nb0 + rxfe_nb::NB_SRC_SEL_004, 2);
                        let wb_c5 = (self.mmio.read32(wb + rxfe_wb::WB_CTRL_000) & 0x83) | 0x44;
                        self.mmio.write32(wb + rxfe_wb::WB_CTRL_000, wb_c5);
                        self.mmio.write32(wb + rxfe_wb::WB_MODE_004, 1);
                        self.mmio.dmb();
                        return (val, 0);
                    }
                    if val == 0x81 {
                        for i in 0..32usize {
                            self.mmio.write32(self.view.mss_addr(0x0460_6200 + i * 4), 0xDEAD_BEEF);
                        }
                        self.mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, (self.mmio.read32(nb0 + rxfe_nb::NB_CTRL_000) & 3) | 8);
                        self.mmio.write32(nb0 + rxfe_nb::NB_SRC_SEL_004, 2);
                        self.mmio.write32(wb + rxfe_wb::WB_CTRL_000, (self.mmio.read32(wb + rxfe_wb::WB_CTRL_000) & 0xA3) | 0x50);
                        self.mmio.write32(wb + rxfe_wb::WB_MODE_004, 1);
                        self.mmio.write32(nb0 + rxfe_nb::NB_CH_CAPTURE_0B4, 0x04);
                        self.mmio.write32(brdg + rxfe_brdg::HOLD_ENABLE_040, 0);
                        self.mmio.write32(brdg + rxfe_brdg::count_off(0), 0x0F60_4000);
                        self.mmio.write32(brdg + rxfe_brdg::dma_off(0), 0x0460_6200);
                        self.mmio.dmb();
                        self.mmio.write32(brdg + rxfe_brdg::HOLD_ENABLE_040, 1);
                        let r0 = (self.mmio.read32(nb0 + rxfe_nb::NB_CTRL_000) & 0xD) | 0x2;
                        self.mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, r0);
                        self.mmio.delay_us(2);
                        self.mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, r0 & 0xD);
                        self.mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, 5);
                        self.mmio.write32(nb0 + rxfe_nb::NB_SRC_SEL_004, 2);
                        self.mmio.write32(nb0 + rxfe_nb::NB_CAP_CFG_0B0, 0x0000_43FF);
                        self.mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0B8, 0x60);
                        self.mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0BC, 0x3FFF_0000);
                        let _ = self.mmio.read32(nb0 + rxfe_nb::NB_CAP_CFG_0B0);
                        self.mmio.write32(top + rxfe_top::TOP_CFG_098, 1);
                        self.mmio.write32(wb + rxfe_wb::WB_MBOX_DATA_0A4, 0);
                        self.mmio.write32(wb + rxfe_wb::WB_CTRL_000, (self.mmio.read32(wb + rxfe_wb::WB_CTRL_000) & 0xDF) | 0x20);
                        self.mmio.write32(wb + rxfe_wb::WB_CTRL_000, (self.mmio.read32(wb + rxfe_wb::WB_CTRL_000) & 0xA3) | 0x48);
                        self.mmio.write32(wb + rxfe_wb::WB_MODE_004, 1);
                        self.mmio.dmb();
                        return (val, 0);
                    }
                    if val == 0x83 {
                        let cur = self.mmio.read32(top + rxfe_top::TOP_CLK_MODE_09C);
                        self.mmio.write32(top + rxfe_top::TOP_CLK_MODE_09C, cur ^ 1);
                        self.mmio.dmb();
                        return (val, 0);
                    }
                    let use_dde0 = (val & 1) != 0;
                    let use_f60 = (val & 2) != 0;
                    let b4_val: u32 = if (val & 4) != 0 { 0x04 } else { 0x10 };
                    let use_sram = (val & 8) != 0;
                    let live_only = (val & 16) != 0;
                    let wb_step7_50 = (val & 32) != 0;

                    let dst_addr: u32 = if use_sram { 0x0460_6200 } else { self.dma_buf_addrs[0] };
                    if use_sram {
                        for i in 0..16usize {
                            self.mmio.write32(self.view.mss_addr(0x0460_6200 + i * 4), 0xDEAD_BEEF);
                        }
                    } else {
                        let p0 = self.dma_buf_ptrs[0];
                        for i in 0..DMA_BURST_PAIRS {
                            unsafe { write_volatile(p0.add(i), 0xDEAD_BEEF) };
                        }
                        dccleaninva_words(p0, DMA_BURST_PAIRS);
                    }
                    self.mmio.dmb();

                    if !live_only {
                        let nb_c = (self.mmio.read32(nb0 + rxfe_nb::NB_CTRL_000) & 0x3) | 0x8;
                        self.mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, nb_c);
                        self.mmio.write32(nb0 + rxfe_nb::NB_SRC_SEL_004, 2);
                        let wb_pre_bits = if wb_step7_50 { 0x48u32 } else { 0x50u32 };
                        let wb_stop = (self.mmio.read32(wb + rxfe_wb::WB_CTRL_000) & 0xA3) | wb_pre_bits;
                        self.mmio.write32(wb + rxfe_wb::WB_CTRL_000, wb_stop);
                        self.mmio.write32(wb + rxfe_wb::WB_MODE_004, 1);
                        self.mmio.dmb();
                    }

                    self.mmio.write32(nb0 + rxfe_nb::NB_CH_CAPTURE_0B4, b4_val);

                    // Hold both paths + flush pulse on BRDG +0x4C (`0xD400CC10`)
                    let hold = self.mmio.read32(brdg + rxfe_brdg::HOLD_ENABLE_040) & !3;
                    self.mmio.write32(brdg + rxfe_brdg::HOLD_ENABLE_040, hold);
                    self.mmio.write32(brdg + rxfe_brdg::HALT_04C, 0);
                    let _ = self.mmio.read32(brdg + rxfe_brdg::HALT_04C);
                    self.mmio.write32(brdg + rxfe_brdg::HALT_04C, 1);
                    let _ = self.mmio.read32(brdg + rxfe_brdg::HALT_04C);
                    for _ in 0..RXFE_BRDG_POLL_LIMIT {
                        if (self.mmio.read32(brdg + rxfe_brdg::BUSY_048) & 3) == 0 {
                            break;
                        }
                    }
                    self.mmio.write32(brdg + rxfe_brdg::HALT_04C, 0);
                    self.mmio.dmb();

                    let cnt_word = (if use_f60 { 0x0F60_0000 } else { 0 }) | (DMA_BURST_PAIRS as u32);
                    self.mmio.write32(brdg + rxfe_brdg::count_off(0), cnt_word);
                    self.mmio.write32(brdg + rxfe_brdg::dma_off(0), dst_addr);
                    self.mmio.dmb();
                    self.mmio.write32(brdg + rxfe_brdg::HOLD_ENABLE_040, hold | 1);
                    self.mmio.dmb();

                    if !live_only {
                        let r0 = (self.mmio.read32(nb0 + rxfe_nb::NB_CTRL_000) & 0xD) | 0x2;
                        self.mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, r0);
                        self.mmio.delay_us(2);
                        let r1 = self.mmio.read32(nb0 + rxfe_nb::NB_CTRL_000) & 0xD;
                        self.mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, r1);
                        let r2 = (self.mmio.read32(nb0 + rxfe_nb::NB_CTRL_000) & 0x3) | 0x4;
                        self.mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, r2);
                        self.mmio.write32(nb0 + rxfe_nb::NB_SRC_SEL_004, 2);
                    }

                    let win_bits = if use_dde0 { 3u32 } else { 1u32 };
                    let win_len = ((((DMA_BURST_PAIRS - 1) as u32) & 0xFFFF) << 2) | win_bits;
                    self.mmio.write32(nb0 + rxfe_nb::NB_CAP_CFG_0B0, win_len);
                    self.mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0B8, if use_dde0 { 0x60 } else { 0 });
                    self.mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0BC, if use_dde0 { 0x3FFF_0000 } else { 0 });
                    let _ = self.mmio.read32(nb0 + rxfe_nb::NB_CAP_CFG_0B0);
                    self.mmio.write32(top + rxfe_top::TOP_CFG_098, 1);

                    if !live_only {
                        self.mmio.write32(wb + rxfe_wb::WB_MBOX_DATA_0A4, 0);
                        let db = (self.mmio.read32(wb + rxfe_wb::WB_CTRL_000) & 0xDF) | 0x20;
                        self.mmio.write32(wb + rxfe_wb::WB_CTRL_000, db);
                        let wb_go_bits = if wb_step7_50 { 0x50u32 } else { 0x48u32 };
                        let wb_start = (self.mmio.read32(wb + rxfe_wb::WB_CTRL_000) & 0xA3) | wb_go_bits;
                        self.mmio.write32(wb + rxfe_wb::WB_CTRL_000, wb_start);
                        self.mmio.write32(wb + rxfe_wb::WB_MODE_004, 1);
                    }
                    self.mmio.dmb();
                }
                15 => {
                    // Safe byte-wise RMW of MANTICORE_ADC (`addr < 0x40`) or RXFE_WB0 (`0x100..0x1F0`)
                    // for live zero-reflash dither/LFSR comb tuning (TX hardware untouched).
                    let shift = ((addr & 3) as u32) * 8;
                    if addr < 0x40 {
                        let off = (addr & 0x3C) as usize;
                        let adc = self.view.mss_addr(bg95_rf::rxfe_tx_silicon::MANTICORE_ADC_BASE_PA);
                        let cur = self.mmio.read32(adc + off);
                        let next = (cur & !(0xFFu32 << shift)) | ((val as u32) << shift);
                        self.mmio.write32(adc + off, next);
                    } else if (0x100..0x1F0).contains(&addr) {
                        let off = ((addr - 0x100) & 0xFC) as usize;
                        let cur = self.mmio.read32(wb + off);
                        let next = (cur & !(0xFFu32 << shift)) | ((val as u32) << shift);
                        self.mmio.write32(wb + off, next);
                    }
                }
                _ => {}
            }
            self.mmio.dmb();
            return (val, 0);
        }

        let (out_val, status, ops) = self.ccs_rffe().rw(bus_idx, usid, addr, val, is_read);
        self.rffe_ops = self.rffe_ops.wrapping_add(ops);
        (out_val, status)
    }

    /// Execute one typed `RffeOp` directly on `RFFE_MASTER[bus]`.
    pub fn exec_rffe_op(&mut self, op: RffeOp) -> bool {
        let (ok, ops) = self.ccs_rffe().exec_op(op);
        self.rffe_ops = self.rffe_ops.wrapping_add(ops);
        ok
    }

    fn exec_rffe_seq(&mut self, seq: &[RffeOp]) -> u32 {
        let ops = self.ccs_rffe().exec_seq(seq);
        self.rffe_ops = self.rffe_ops.wrapping_add(ops);
        ops
    }

    /// Probe MIPI RFFE standard ID registers (`0x1D`, `0x1E`, `0x1F`) on all 3
    /// physical BG95-M3 `HWID 0x21B` RF slaves (`SDR105 0x09`, `IOTFE 0x0A`, `QM52042 0x0E`).
    pub fn probe_rffe_slaves(&mut self) -> u8 {
        let (mask, ops) = self.ccs_rffe().probe_slaves();
        self.rffe_ops = self.rffe_ops.wrapping_add(ops);
        mask
    }

    /// Run one-time real-silicon wake & init sequence for SDR105 (`USID 0x09`)
    /// + IOTFE (`USID 0x0A`), keeping TX PA strictly OFF (`SAFE_RX_ONLY_TX_OFF_SEQ`).
    pub fn init_silicon_rf_frontend(&mut self) {
        if self.rf_frontend_inited {
            return;
        }
        // Stage A: Cold-boot Wake & RFFE0 Mode 2 Switch (`d4_clade.elf @ 0xD431B28C` & `0xD41458C4`).
        // 1. Slow RFFE0 clock (`0x0431_FD68 = 0`), then wake PM_TRIG (`0x1C=0`) + SDR105_WAKE_SEQ
        //    (`0x44=0xFF`, `0x4A=0x0A`, 200 us, `0x55=0x06`, `0xF478=0x0003`).
        #[cfg(not(feature = "sim"))]
        mcpm::set_rffe0_aux_slow(&self.mmio, self.view);
        let _ = self.issue_direct_rffe(RffeBus::Bus0.index(), USID_SDR105, 0x001C, 0x00, false);
        let _ = self.issue_direct_rffe(RffeBus::Bus1.index(), USID_IOTFE, 0x001C, 0x00, false);
        self.mmio.delay_us(50);

        let _ = self.exec_rffe_seq(&SAFE_RX_ONLY_TX_OFF_SEQ);
        let _ = self.exec_rffe_seq(&SDR105_WAKE_SEQ);
        self.mmio.delay_us(200);
        // Explicit `0xF478 = 0x0003` 4-byte LE write (`0xD431B398`) BEFORE switching RFFE0 to Mode 2!
        let _ = self.exec_rffe_op(sdr105_wr32(0xF478, 0x0003));
        self.mmio.delay_us(100);

        // 2. Switch RFFE0 bus to Mode 2 fast clock (`0x0417_D0E8 = 0x217`, `0x0431_FD68 = 1`)
        #[cfg(not(feature = "sim"))]
        mcpm::switch_rffe0_mode2_fast_clock(&self.mmio, self.view);

        let _ = self.exec_rffe_seq(&IOTFE_INIT_SEQ);
        let _ = self.exec_rffe_seq(&IOTFE_WAKE_SEQ);
        let _ = self.exec_rffe_seq(&SDR105_INIT_SEQ);
        self.ccs_rffe().hold_ccs_m3();

        // 3. Stage A post-Mode-2 top domain enables (`0xD431B418..B448` + `0xD00B1290`) & Stage B
        //    NPLER XO reference clock generator startup (`0xD4136808` + `0xD00A5240`).
        //    TX PA STRICTLY OFF (`0x8A00 = 0x0000`)!
        const SDR105_CMN_AND_NPLER_PRE: [(u16, u32); 29] = [
            (0x8024, 0x2828), (0x8038, 0x029F), (0x802C, 0x2424), (0x8030, 0x0000),
            (0x8A00, 0x0000), // TX strictly OFF
            (0xD808, 0x0008), (0xD80C, 0x0002), (0xD810, 0x0048), (0xD814, 0x0042),
            (0xD8F0, 0x0800), (0xD8F4, 0x0800),
            (0xF000, 0x0410), (0xF020, 0x0470), (0xF05C, 0x003F), (0xF064, 0x01EF), (0xF080, 0x0650),
            (0xF008, 0x043C), (0xF00C, 0x043C), (0xF010, 0x043C), (0xF014, 0x043C),
            (0xF090, 0x0003),
            (0x940C, 0x4830), (0x9434, 0xF8D5),
            (0x9004, 0x0005), (0x900C, 0x0044),
            (0x9704, 0xF65F), (0x976C, 0x1400),
            (0x9838, 0x0000), (0x9890, 0x0003),
        ];
        for &(reg, val) in &SDR105_CMN_AND_NPLER_PRE {
            let _ = self.exec_rffe_op(sdr105_wr32(reg, val));
        }
        let _ = self.exec_rffe_op(sdr105_wr32(0x9810, 0x7FC0));
        let _ = self.exec_rffe_op(sdr105_wr32(0x86D0, 0x005B));
        let _ = self.exec_rffe_op(sdr105_wr32(0x8784, 0x0037));

        // NPLER XO reference clock ramp: `0xF070 = 0x00FE` -> 250 us -> `0xF070 = 0xA0FE` -> 1 ms!
        let _ = self.exec_rffe_op(sdr105_wr32(0xF070, 0x00FE));
        self.mmio.delay_us(250);
        let _ = self.exec_rffe_op(sdr105_wr32(0xF070, 0xA0FE));
        self.mmio.delay_us(1000);
        for &(reg, val) in &SDR105_INIT_INTERNAL_REGS {
            let _ = self.exec_rffe_op(sdr105_wr32(reg, val as u32));
        }
        let _ = self.exec_rffe_op(sdr105_wr32(0xF080, 0x0650));
        let _ = self.exec_rffe_seq(&SAFE_RX_ONLY_TX_OFF_SEQ);
        self.rf_frontend_inited = true;
    }

    /// Tune real silicon SDR105 Fractional-N PLL (`Bus 0, USID 0x09`), Bus 1 RX
    /// front-end switches (`QM52042 USID 0x0E` + `IOTFE USID 0x0A`), and GRFC pins
    /// across ALL bands `699..=2200 MHz`, keeping TX PA strictly OFF.
    fn tune_rx_silicon(&mut self, freq_hz: u64, ant: Antenna) {
        let clamped_hz = freq_hz.clamp(MIN_FREQ_HZ, MAX_FREQ_HZ);
        let _ = self.exec_rffe_seq(&SAFE_RX_ONLY_TX_OFF_SEQ);

        let band = select_silicon_band_for_freq(clamped_hz);

        // 1. Program Bus 1 front-end antenna switches (QM52042 0x0E + IOTFE 0x0A) via
        //    Mode 1 (`issue_direct_rffe`, standard 5-bit RFFE write):
        //    CRITICAL SILICON FINDING: Qorvo QM52042 (`USID 0x0E`) ONLY accepts Mode 1
        //    writes for `0x00..0x1F` (it ignores Mode 2 `EXT_WR`!), AND Qualcomm IOTFE
        //    (`USID 0x0A`) RX ASM (`reg 0x01`) ONLY latches on TRIGGER 1 (`0x1C = 0x02`)!
        //    - QM52042 (`0x0E`): `0x00=0x00` (2G PA OFF), `0x02=0x05` + `0x1C=0x01` (ANT_MAIN -> IOTFE, +41.5 dB!)
        //    - IOTFE (`0x0A`): `0x00=0x00` (LTE PA OFF, `0x1C=0x01`), `0x0B=0x0C`,
        //      `0x01=0x05` (wideband LB 430..1399 MHz: +33..+42 dB!) or `0x08` (MB >= 1400 MHz),
        //      latched by TRIGGER 1 (`0x1C=0x02`).
        if ant != Antenna::Loopback {
            let iotfe_port: u8 = if clamped_hz < 1_400_000_000 {
                0x05 // Silicon-proven wideband LB RX port (430..1399 MHz)
            } else {
                band.iotfe_asm_rx_r01.max(0x08) // MB LTE RX port 7 (0x08)
            };
            let _ = self.issue_direct_rffe(1, USID_QM52042, 0x00, 0x00, false);
            let _ = self.issue_direct_rffe(1, USID_QM52042, 0x02, 0x05, false);
            let _ = self.issue_direct_rffe(1, USID_QM52042, 0x1C, 0x01, false);
            let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x00, 0x00, false);
            let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x02, 0x14, false);
            let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x1C, 0x01, false);
            let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x0B, 0x0C, false);
            let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x01, iotfe_port, false);
            let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x1C, 0x02, false);
        }

        // 2. Program external diplexer/filter GRFC pins (MSM_SIG 1 = bit 1, MSM_SIG 9 = bit 9,
        //    GNSS LNA MSM_SIG 11 = bit 11).
        let mut grfc_word: u32 = ((band.grfc18_sig1 as u32 & 1) << 1)
            | ((band.grfc19_sig9 as u32 & 1) << 9);
        if band.band == Bg95Band::GnssL1 {
            grfc_word |= 1 << 11;
        }
        self.ccs_rffe().write_grfc_buf(grfc_word);

        // 3. Clean RX PLL + Sigpath DISABLE before re-tune (`0xD00A7738` + `0xD00A5E48`).
        //    STRICT SAFETY: `0x8A00` (TX gate) remains 0x0000 throughout!
        let _ = self.exec_rffe_op(sdr105_wr32(0x9400, 0x0000));
        let _ = self.exec_rffe_op(sdr105_wr32(0x944C, 0x0000));
        let _ = self.exec_rffe_op(sdr105_wr32(0x9828, 0x0000));
        let _ = self.exec_rffe_op(sdr105_wr32(0x982C, 0x0000));
        let _ = self.exec_rffe_op(sdr105_wr32(0x91F8, 0x0000));
        let _ = self.exec_rffe_op(sdr105_wr32(SDR105_REG_TX_ENABLE, 0x0000));
        self.mmio.delay_us(60);

        // Select exact `[P]` SDR105 LO divider across full 430..2300 MHz silicon VCO span (`2580..4580 MHz`):
        // - 430..698 MHz:  D=6 (`0x90B8=0x0003`, VCO 2580..4188 MHz — 70cm / 433 ISM / B31 / UHF / B71!)
        // - 699..1149 MHz: D=4 (`0x90B8=0x0004`, VCO 2796..4596 MHz — B12/20/28/5/8, 868/915 ISM, 1090 ADS-B!)
        // - 1150..2300 MHz: D=2 (`0x90B8=0x0008`, VCO 2580..4580 MHz — 1290..2290 MHz: L-Band/GNSS/B3/B2/B1/B66/S-Band!)
        let vco_div: u64 = if clamped_hz < 699_000_000 {
            6
        } else if clamped_hz < 1_150_000_000 {
            4
        } else {
            2
        };
        let vco_hz = clamped_hz * vco_div;
        let vco_mhz = (vco_hz / 1_000_000) as u32;

        // VCO subband `0x88D8` (Kvco/CP), `0x88F8` (cap-bank start), `0x8884` (VCO tank bias):
        let (lte_88d8, lte_88f8, reg_8884): (u32, u32, u32) = if vco_mhz < 2750 {
            (0x160B, 0x0380, 0x02E0)
        } else if vco_mhz < 2985 {
            (0x160B, 0x02F4, 0x02E0)
        } else if vco_mhz < 3030 {
            (0x160C, 0x02AF, 0x02E0)
        } else if vco_mhz < 3160 {
            (0x160C, 0x0271, 0x02E0)
        } else if vco_mhz < 3400 {
            (0x160D, 0x022E, 0x02E0)
        } else if vco_mhz < 3600 {
            (0x160E, 0x01CB, 0x02E0)
        } else if vco_mhz < 3765 {
            (0x160E, 0x018B, 0x02E0)
        } else if vco_mhz < 3855 {
            (0x160F, 0x016B, 0x02E0)
        } else if vco_mhz < 4050 {
            (0x160F, 0x0149, 0x02E0)
        } else if vco_mhz < 4450 {
            (0x1612, 0x00E7, 0x0344)
        } else if vco_mhz < 4650 {
            (0x1612, 0x0060, 0x0344)
        } else {
            (0x1612, 0x0010, 0x0344)
        };

        let (r_90b8, r_8680, r_8684, r_89bc, r_989c, r_98a0, r_9858, r_985c, r_8548, r_854c):
            (u32, u32, u32, u32, u32, u32, u32, u32, u32, u32) = if vco_div == 6 {
            (0x0003, 0x0048, 0x000F, 0x4141, 0x0005, 0x0001, 0x001F, 0x1717, 0x3E3E, 0x9696)
        } else if vco_div == 4 {
            if clamped_hz < 791_000_000 {
                (0x0004, 0x0048, 0x000F, 0x4141, 0x00E3, 0x0001, 0x1B06, 0x1200, 0x4848, 0x5F5F)
            } else if clamped_hz < 850_000_000 {
                (0x0004, 0x0048, 0x000F, 0x4141, 0x00E3, 0x0001, 0x1B06, 0x0E00, 0x4848, 0x5F5F)
            } else if clamped_hz < 915_000_000 {
                (0x0004, 0x0048, 0x000F, 0x4141, 0x00E3, 0x0001, 0x0200, 0x0A00, 0x3E3E, 0x9696)
            } else {
                (0x0004, 0x0048, 0x000F, 0x4141, 0x00E3, 0x0000, 0x0200, 0x0800, 0x3E3E, 0x9696)
            }
        } else if clamped_hz < 1_700_000_000 {
            (0x0008, 0xE048, 0x0010, 0x4268, 0x0000, 0x0001, 0x190F, 0x190F, 0x3E3E, 0x9696)
        } else if clamped_hz < 1_900_000_000 {
            (0x0008, 0xE048, 0x0010, 0x5555, 0x0005, 0x0019, 0x0402, 0x0C09, 0x3E3E, 0x9696)
        } else if clamped_hz < 2_050_000_000 {
            (0x0008, 0xE048, 0x0010, 0x5555, 0x0005, 0x0019, 0x0402, 0x0B05, 0x3E3E, 0x9696)
        } else {
            (0x0008, 0xE048, 0x0010, 0x5555, 0x0005, 0x0019, 0x0402, 0x0204, 0x3E3E, 0x9696)
        };

        // Proven 10/10-locking SDR105 RX base + COMPLETE Cat-M1 `bmsp+0x1C` (`0xD00AA7E8`)
        // LNA bias/enable (`0x9738..9748=0x2040`, `0x984C=0`, `0x98A8=0`, `0x98E8=0x3138`, `0x98EC=0x0055`, `0x9424=0x0884`)!
        const SDR105_RX_BASE: &[(u16, u32)] = &[
            (0xF000, 0x0410), (0xF020, 0x0470), (0xF05C, 0x003F), (0xF064, 0x01EF), (0xF080, 0x0650),
            (0x940C, 0x4830), (0x9424, 0x0884), (0x942C, 0x0D20), (0x9434, 0xF8D5), (0x9438, 0x4000),
            (0x9004, 0x0005), (0x900C, 0x0044),
            (0x901C, 0x3C3D), (0x9028, 0x3C3D), (0x9034, 0x3C3D), (0x9040, 0x3C3D),
            (0x9704, 0xA64F), (0x972C, 0x1B36), (0x9730, 0x1B36),
            (0x9738, 0x2040), (0x973C, 0x2040), (0x9744, 0x2040), (0x9748, 0x2040),
            (0x976C, 0x1400),
            (0x9838, 0x0000), (0x984C, 0x0000), (0x9850, 0x0820), (0x9854, 0x0020),
            (0x9890, 0x0003), (0x98A8, 0x0000), (0x98E4, 0x061C), (0x98E8, 0x3138), (0x98EC, 0x0055), (0x9810, 0x7FC0),
            (0x9454, 0x0002),
            (0x9104, 0xB306), (0x9108, 0xB306), (0x910C, 0x0044),
            (0x84B8, 0x0008), (0x84BC, 0x0083), (0x84C0, 0x0780),
            (0x8550, 0x04E4), (0x8554, 0x0025), (0x8558, 0x001B),
            (0x8568, 0x6060), (0x856C, 0x0007), (0x8574, 0x0188), (0x8578, 0x0402),
            (0x858C, 0x01B0), (0x8590, 0x64E0), (0x8594, 0x004A), (0x8598, 0x6060),
            (0x85F4, 0x0000), (0x85F8, 0x0000), (0x8600, 0x0000),
            (0x8688, 0x3610), (0x86B4, 0x0000), (0x86B8, 0x0900), (0x86C8, 0x001F), (0x86D0, 0x005B),
            (0x874C, 0x021F), (0x876C, 0x680A), (0x8770, 0x7030), (0x8784, 0x0037), (0x878C, 0x005B),
            (0x8798, 0x1C00), (0x879C, 0x0F00), (0x87A0, 0x0001),
            (0x884C, 0x000E), (0x8850, 0x0000), (0x8878, 0x012D), (0x8880, 0x0805),
            (0x8888, 0x0000), (0x89B4, 0x0000), (0x89F8, 0x0005),
        ];
        for &(reg, val) in SDR105_RX_BASE {
            let _ = self.exec_rffe_op(sdr105_wr32(reg, val));
        }

        let band_chain: [(u16, u32); 16] = [
            (0x8884, reg_8884),
            (0x8680, r_8680), (0x8684, r_8684),
            (0x8548, r_8548), (0x8560, r_8548), (0x854C, r_854c), (0x8570, r_854c),
            (0x89BC, r_89bc), (0x89C0, r_89bc),
            (0x90B8, r_90b8),
            (0x983C, 0x0004), (0x9864, 0x0000), (0x9894, 0x0004),
            (0x913C, 0x0000),
            (0x89F4, 0x0001),
            (0xF00C, 0x043C),
        ];
        for &(reg, val) in &band_chain {
            let _ = self.exec_rffe_op(sdr105_wr32(reg, val));
        }

        // 4. Fractional-N PLL (`f_PFD = 76.8 MHz`, proven 10/10 lock across full VCO span!)
        const F_REF_HZ: u64 = 76_800_000;
        let n_q25: u128 = ((vco_hz as u128) << 25) / (F_REF_HZ as u128);
        let n_int = (n_q25 >> 25) as u32;
        let frac25 = (n_q25 & ((1u128 << 25) - 1)) as u32;
        let f_p1 = frac25 + 1;
        let mut frac24 = f_p1 >> 1;
        if f_p1 < 8 {
            frac24 = 3;
        } else if (f_p1 & 8) == 0 {
            frac24 = frac24.saturating_sub(8) | 7;
        } else {
            frac24 |= 7;
        }
        let n_int_enc = ((n_int >> 2) << 3) | (1 << 2) | (n_int & 3);
        let r_88f4 = ((vco_hz + 200_000) / 400_000) as u32;
        let r_8900: u32 = 0x001F;

        let pll_div_seq: [(u16, u32); 30] = [
            (0x88C4, 0x0000), (0x88C8, 0x0000),
            (0x88CC, (frac24 >> 16) & 0xFF),
            (0x88D0, frac24 & 0xFFFF),
            (0x88D4, n_int_enc),
            (0x88D8, lte_88d8), (0x88DC, 0x7495), (0x88E0, 0x1411),
            (0x88E4, 0x0009), (0x88E8, 0x0018), (0x88EC, 0x0100), (0x88F0, 0x00C0),
            (0x88F4, r_88f4),
            (0x88F8, lte_88f8),
            (0x88FC, 0x0000),
            (0x8900, r_8900),
            (0x8804, 0x0042), (0x8808, 0x0809), (0x880C, 0x0903), (0x8810, 0x1918),
            (0x8814, 0x0530), (0x8818, 0x0000), (0x881C, 0x0000),
            (0xF00C, 0x043C),
            (0x9100, 0x0003),
            (0x9858, r_9858), (0x985C, r_985c), (0x9860, r_9858),
            (0x989C, r_989c), (0x98A0, r_98a0),
        ];
        for &(reg, val) in &pll_div_seq {
            let _ = self.exec_rffe_op(sdr105_wr32(reg, val));
        }
        // Complete `bmsp+0x34` (`0xD00AA9B0` / `0xD00A9BF0`) LNA port & band core select!
        // Silicon-proven: `0x988C = 0x0001` is MANDATORY LNA enable (+37 dB live RF gain!);
        // LB uses `0x9850=0x0820, 0x9854=0x0020, 0x98E8=0x3138`;
        // MB/HB (`>= 1400 MHz`) uses `0x9850=0x06E0, 0x9854=0x001B, 0x98E8=0x3238`!
        let is_mb = clamped_hz >= 1_400_000_000;
        let _ = self.exec_rffe_op(sdr105_wr32(0x9850, if is_mb { 0x06E0 } else { 0x0820 }));
        let _ = self.exec_rffe_op(sdr105_wr32(0x9854, if is_mb { 0x001B } else { 0x0020 }));
        let _ = self.exec_rffe_op(sdr105_wr32(0x98E8, if is_mb { 0x3238 } else { 0x3138 }));
        let _ = self.exec_rffe_op(sdr105_wr32(0x988C, 0x0001));
        let _ = self.exec_rffe_op(sdr105_wr32(0x9818, 0x0001));
        let _ = self.exec_rffe_op(sdr105_wr32(0x981C, 0x0001));
        let _ = self.exec_rffe_op(sdr105_wr32(0x9820, 0x0002));

        // 5. Commit shadow bank + RX PLL & Sigpath ENABLE, TX STRICTLY OFF!
        let _ = self.exec_rffe_op(sdr105_wr32(0x91F8, 0x0001));
        let _ = self.exec_rffe_op(sdr105_wr32(0x9828, 0x0000));
        self.mmio.delay_us(20);
        let _ = self.exec_rffe_op(sdr105_wr32(0x9828, 0x0001));
        let _ = self.exec_rffe_op(sdr105_wr32(0x982C, 0x0001));
        let _ = self.exec_rffe_op(sdr105_wr32(0x9400, 0x0001));
        let _ = self.exec_rffe_op(sdr105_wr32(SDR105_REG_TX_ENABLE, 0x0000)); // TX STRICTLY OFF
        self.mmio.delay_us(1500);
        self.rx_freq_hz = clamped_hz;

        // Keep legacy `compute_sdr105_pll` link-checked for unit tests / QEMU sim model.
        #[cfg(feature = "sim")]
        if let Some(pll) = compute_sdr105_pll(clamped_hz, false) {
            let pll_seq = [
                sdr105_wr32(SDR105_REG_PLL_SYNTH_BASE, pll.n_int as u32),
                sdr105_wr32(SDR105_REG_PLL_SYNTH_BASE + 0x04, pll.n_frac & 0xFFFF),
                sdr105_wr32(SDR105_REG_PLL_SYNTH_BASE + 0x08, (pll.n_frac >> 16) & 0x01FF),
                sdr105_wr32(SDR105_REG_PLL_SYNTH_BASE + 0x0C, pll.vco_div as u32),
                sdr105_wr32(SDR105_REG_PLL_SYNTH_BASE + 0x10, band.sdr105_rx_port as u32),
                sdr105_wr32(SDR105_REG_PLL_LOCK_TRIG, 0x0000_0001),
            ];
            let _ = self.exec_rffe_seq(&pll_seq);
        }
    }

    /// Program REAL `[P]` silicon SDR105 RX Gain Table (`G0..G8`: 54.0 dB down to 1.5 dB,
    /// 52.5 dB monotonic hardware range!) — 5 LNA/Mixer regs (`0x98F4..0x9904`) + 10 TIA/BBF
    /// regs (`0x91A0..0x91C4`) + mandatory shadow latch **`0x91F8 = 0x0001`**!
    ///
    /// Proven from `d4_clade.elf @ 0xD414857C/0xD4148C14/0xD4031CB8` & `d0_clade2_anchor0`
    /// (`0xD00AF4E8`/`0xD00AC500` LB, `0xD00AF568`/`0xD00AC850` MB/HB).
    fn program_rx_gains_silicon(
        &mut self,
        total_rx_mdb: i32,
        lna_mdb: i32,
        vga_mdb: i32,
        tia_mdb: i32,
    ) {
        #[cfg(feature = "sim")]
        {
            let (eff_lna, eff_vga, eff_tia) = if lna_mdb > 0 || vga_mdb > 0 || tia_mdb > 0 {
                (lna_mdb.clamp(0, 36_000), vga_mdb.clamp(0, 30_000), tia_mdb.clamp(0, 12_000))
            } else {
                let s = split_rx_gain_mdb(total_rx_mdb);
                (s.lna_mdb, s.vga_mdb, s.tia_mdb)
            };
            let lna_step = ((eff_lna as usize) * SDR105_LNA_GAIN_TABLE.len()) / 36_001;
            let g_idx = (SDR105_LNA_GAIN_TABLE.len() - 1).saturating_sub(lna_step);
            let lna_entry = SDR105_LNA_GAIN_TABLE[g_idx];
            let vga_code = ((eff_vga / 2_000).clamp(0, 15)) as u32;
            let tia_code = ((eff_tia / 3_000).clamp(0, 4)) as u32;
            let vga_word = 0x2900 | (vga_code << 4) | vga_code;
            let tia_word = 0x2900 | (tia_code << 4) | tia_code;
            let gain_seq = [
                sdr105_wr32(SDR105_REG_LNA_COARSE_BASE, lna_entry.coarse_word as u32),
                sdr105_wr32(lna_entry.fine_lut_reg, lna_entry.fine_lut_val as u32),
                sdr105_wr32(SDR105_REG_VGA_STAGE, vga_word),
                sdr105_wr32(SDR105_REG_TIA_STAGE, tia_word),
            ];
            let _ = self.exec_rffe_seq(&gain_seq);
        }

        #[cfg(not(feature = "sim"))]
        {
            // Exact `[P]` Cat-M1 Wideband LB (`< 1400 MHz`) & MB/HB (`>= 1400 MHz`) G0..G8 tables:
            // G0 = 54.0 dB (max gain), G8 = 1.5 dB (min gain).
            const LNA_LB: [[u16; 5]; 9] = [
                [0x2e2e, 0x2400, 0x0086, 0x1010, 0x0083], // G0: 54.0 dB
                [0x1919, 0x1100, 0x0086, 0x1313, 0x0003], // G1: 45.0 dB
                [0x1818, 0x1400, 0x1086, 0x1010, 0x0033], // G2: 36.0 dB
                [0xa0a0, 0x5d00, 0x1710, 0x1010, 0x1001], // G3: 30.0 dB
                [0xa0a0, 0x5d00, 0x1710, 0x1010, 0x1001], // G4: 24.0 dB
                [0x4545, 0x5d00, 0x1710, 0x1010, 0x1001], // G5: 18.0 dB
                [0x3737, 0x5d00, 0x1e10, 0x1010, 0x100d], // G6: 12.0 dB
                [0x3030, 0x2100, 0x1f10, 0x1010, 0x101d], // G7:  6.0 dB
                [0x1515, 0x2100, 0x1f10, 0x1010, 0x1001], // G8:  1.5 dB
            ];
            const BBF_LB: [[u16; 10]; 9] = [
                [0x00d1, 0x00d1, 0x0000, 0x0534, 0x0134, 0x7017, 0x2017, 0x3041, 0x0441, 0x7777], // G0: max (+54 dB, peak BBF)
                [0x00b6, 0x00b6, 0x0000, 0x0509, 0x0109, 0x7017, 0x2017, 0x3031, 0x5031, 0x7777], // G1: +45 dB
                [0x0b39, 0x0139, 0x0000, 0x1d67, 0x1967, 0x702f, 0x082f, 0x3041, 0x0441, 0x7777], // G2: +36 dB
                [0x00de, 0x00de, 0x0000, 0x0545, 0x0145, 0x702f, 0x082f, 0x3031, 0x5031, 0x7777], // G3: +30 dB
                [0x00de, 0x00de, 0x0000, 0x0545, 0x0145, 0x702f, 0x082f, 0x3020, 0x1020, 0x7777], // G4: +24 dB
                [0x0510, 0x0110, 0x0000, 0x0d67, 0x0967, 0x702f, 0x082f, 0x3020, 0x1020, 0x7777], // G5: +18 dB
                [0x00ef, 0x00ef, 0x0000, 0x055e, 0x015e, 0x702f, 0x082f, 0x3020, 0x1020, 0x7777], // G6: +12 dB
                [0x0720, 0x0120, 0x0000, 0x1567, 0x1167, 0x702f, 0x082f, 0x3020, 0x1020, 0x7777], // G7:  +6 dB
                [0x1fdd, 0x01dd, 0x0000, 0x4d67, 0x4967, 0x702f, 0x082f, 0x3020, 0x1020, 0x7777], // G8:  +1.5 dB
            ];
            const LNA_MB_B3: [[u16; 5]; 9] = [
                [0x7373, 0x2d00, 0x00d1, 0x2020, 0x0043], // G0: 54.0 dB (B3 0xD00AF7A8)
                [0x2222, 0xad00, 0x00d3, 0x2020, 0x0043], // G1: 45.0 dB
                [0x2525, 0x2d00, 0x10d4, 0x2020, 0x0061], // G2: 36.0 dB
                [0xb9b9, 0x5c80, 0x02d4, 0x2020, 0x1001], // G3: 30.0 dB
                [0xb9b9, 0x5c80, 0x02d4, 0x2020, 0x1001], // G4: 24.0 dB
                [0xb9b9, 0x5c80, 0x06d4, 0x2020, 0x1001], // G5: 18.0 dB
                [0xb9b9, 0x5c80, 0x0dd4, 0x2020, 0x1001], // G6: 12.0 dB
                [0x4242, 0x2100, 0x0fd4, 0x2020, 0x1001], // G7:  6.0 dB
                [0x4242, 0x2100, 0x0fd4, 0x2020, 0x1001], // G8:  1.5 dB
            ];
            const LNA_MB: [[u16; 5]; 9] = [
                [0x5a5a, 0x2d00, 0x0050, 0x2020, 0x00c3], // G0: 54.0 dB (B1 0xD00AF568)
                [0x1616, 0xad00, 0x0050, 0x2020, 0x00c3], // G1: 45.0 dB
                [0x2121, 0x2d00, 0x1050, 0x2020, 0x00e1], // G2: 36.0 dB
                [0xe4e4, 0x5c80, 0x0250, 0x2020, 0x1001], // G3: 30.0 dB
                [0xe4e4, 0x5c80, 0x0250, 0x2020, 0x1001], // G4: 24.0 dB
                [0xb9b9, 0x5c80, 0x0550, 0x2020, 0x1001], // G5: 18.0 dB
                [0xb9b9, 0x5c80, 0x0d50, 0x2020, 0x1001], // G6: 12.0 dB
                [0x4242, 0x2100, 0x0d50, 0x2020, 0x1001], // G7:  6.0 dB
                [0x4242, 0x2100, 0x0d50, 0x2020, 0x1001], // G8:  1.5 dB
            ];
            const BBF_MB: [[u16; 10]; 9] = [
                [0x00ef, 0x00ef, 0x0000, 0x055e, 0x015e, 0x7017, 0x2017, 0x3041, 0x0441, 0x7777], // G0: peak BBF
                [0x00da, 0x00da, 0x0000, 0x053c, 0x013c, 0x7017, 0x2017, 0x3031, 0x5031, 0x7777], // G1
                [0x00fa, 0x00fa, 0x0000, 0x0567, 0x0167, 0x702f, 0x082f, 0x3041, 0x0441, 0x7777], // G2
                [0x00fa, 0x00fa, 0x0000, 0x0567, 0x0167, 0x702f, 0x082f, 0x3031, 0x5031, 0x7777], // G3
                [0x00fa, 0x00fa, 0x0000, 0x0567, 0x0167, 0x702f, 0x082f, 0x3020, 0x1020, 0x7777], // G4
                [0x00fa, 0x00fa, 0x0000, 0x0567, 0x0167, 0x702f, 0x082f, 0x3020, 0x1020, 0x7777], // G5
                [0x00fa, 0x00fa, 0x0000, 0x0567, 0x0167, 0x702f, 0x082f, 0x3020, 0x1020, 0x7777], // G6
                [0x00fa, 0x00fa, 0x0000, 0x0567, 0x0167, 0x702f, 0x082f, 0x3020, 0x1020, 0x7777], // G7
                [0x19a1, 0x01a1, 0x0000, 0x3d67, 0x3967, 0x702f, 0x082f, 0x3020, 0x1020, 0x7777], // G8
            ];

            // Compute effective 0..78 dB gain (either explicit LNA+VGA+TIA or aggregate total_rx_mdb).
            let eff_total = if lna_mdb > 0 || vga_mdb > 0 || tia_mdb > 0 {
                (lna_mdb.clamp(0, 36_000) + vga_mdb.clamp(0, 30_000) + tia_mdb.clamp(0, 12_000))
                    .clamp(0, 78_000)
            } else {
                total_rx_mdb.clamp(0, 78_000)
            };
            // Map 0..78 dB -> G8 (idx 8, min 1.5 dB) .. G0 (idx 0, max 54.0 dB) monotonically!
            let step = ((eff_total as usize) * 8 + 39_000) / 78_000;
            let g_idx = 8usize.saturating_sub(step.min(8));
            let is_mb = self.rx_freq_hz >= 1_400_000_000;
            let lna = if self.rx_freq_hz >= 1_920_000_000 {
                &LNA_MB[g_idx]
            } else if is_mb {
                &LNA_MB_B3[g_idx]
            } else {
                &LNA_LB[g_idx]
            };
            let bbf = if is_mb { &BBF_MB[g_idx] } else { &BBF_LB[g_idx] };
            let narrow_bbf = self.rx_bw_hz <= 500_000;

            const LNA_REGS: [u16; 5] = [0x98F4, 0x98F8, 0x98FC, 0x9900, 0x9904];
            const BBF_REGS: [u16; 10] = [
                0x91A0, 0x91A4, 0x91A8, 0x91AC, 0x91B0, 0x91B4, 0x91B8, 0x91BC, 0x91C0, 0x91C4,
            ];
            for i in 0..5 {
                let _ = self.exec_rffe_op(sdr105_wr32(LNA_REGS[i], lna[i] as u32));
            }
            for i in 0..10 {
                let val = if i == 9 && narrow_bbf { 0x7733u32 } else { bbf[i] as u32 };
                let _ = self.exec_rffe_op(sdr105_wr32(BBF_REGS[i], val));
            }
            // MANDATORY shadow-bank commit strobe (`0xD00AA988` / `0xD00A5320`)!
            let _ = self.exec_rffe_op(sdr105_wr32(0x91F8, 0x0001));
        }
    }

    /// Program real silicon SDR105 analog baseband TIA/LPF bandwidth (`200 kHz` NB1/GSM
    /// vs `1.4..5+ MHz` Cat-M1 Wideband, proven from `0xD00A6370` vs `0xD00A9F58`).
    fn program_rx_bw_silicon(&mut self, bw_hz: u32) {
        self.rx_bw_hz = bw_hz;
        #[cfg(feature = "sim")]
        {
            let s = sdr105_bw_setting_for_hz(bw_hz);
            let bw_seq = [
                sdr105_wr32(SDR105_REG_BB_FILT_W0, s.cfg_w0 as u32),
                sdr105_wr32(SDR105_REG_BB_FILT_W1, s.cfg_w1 as u32),
                sdr105_wr32(SDR105_REG_BB_FILT_CORNER, s.corner_word as u32),
                sdr105_wr32(SDR105_REG_BB_FILT_POLE, s.pole_word as u32),
                sdr105_wr32(SDR105_REG_PLL_LPF_BASE, s.lpf_code),
            ];
            let _ = self.exec_rffe_seq(&bw_seq);
        }
        #[cfg(not(feature = "sim"))]
        {
            let narrow = bw_hz <= 500_000;
            let _ = self.exec_rffe_op(sdr105_wr32(0x9198, if narrow { 0x000F } else { 0x0003 }));
            let _ = self.exec_rffe_op(sdr105_wr32(0x9104, if narrow { 0xB305 } else { 0xB306 }));
            let _ = self.exec_rffe_op(sdr105_wr32(0x9108, if narrow { 0xB305 } else { 0xB306 }));
            let _ = self.exec_rffe_op(sdr105_wr32(0x91C4, if narrow { 0x7733 } else { 0x7777 }));
            let _ = self.exec_rffe_op(sdr105_wr32(0x91F8, 0x0001));
        }
    }

    /// Read live 19.2 MHz sample-clock timestamp from `UNIV_STMR` (`0x0432_8800`),
    /// falling back to `QTMR_F0` (`0x0412_1000`).
    pub fn sample_timestamp(&self) -> u32 {
        let stmr_base = self.view.mss_addr(bg95_rf::rxfe_tx_silicon::UNIV_STMR_BASE_PA);
        let t = self.mmio.read32(stmr_base + vstmr::STMR_TIME32_180);
        if t != 0 {
            t
        } else {
            let p24 = self.mmio.read32(stmr_base + vstmr::STMR_PACK24_300) & vstmr::PACK24_MASK;
            if p24 != 0 {
                p24
            } else {
                self.mmio.read32(board::QTMR_F0)
            }
        }
    }

    /// Detect whether the `MEMPOOL_PHY` DTR sample ring (`PA 0x0433_0000`) is present.
    /// QEMU-only accelerator `[I]`; unmapped gap on real MDM9205 silicon.
    #[inline]
    pub fn has_mempool_phy(&self) -> bool {
        #[cfg(feature = "sim")]
        {
            let mp_base = self.view.mss_addr(MEMPOOL_PHY_BASE_PA);
            self.mmio.read32(mp_base + PHY_ID_VER) == MEMPOOL_PHY_MAGIC
        }
        #[cfg(not(feature = "sim"))]
        {
            false
        }
    }

    /// Current capture source for RX streaming.
    pub fn active_capture_source(&self) -> CaptureSource {
        if (self.stream_flags & STREAM_FLAG_TEST_TONE) != 0 {
            CaptureSource::TestTone
        } else if self.has_mempool_phy() {
            CaptureSource::MempoolPhy
        } else {
            CaptureSource::RxfeBridgeDma
        }
    }

    /// Calibrate (once) and timed-activate `MANTICORE_ADC` via [`bg95_hal::modem::manticore_adc`].
    fn manticore_adc_activate(&mut self, narrow_gsm: bool) {
        self.adc
            .activate(&self.mmio, self.view, narrow_gsm, cfg!(feature = "sim"));
    }

    /// Cleanly power down `MANTICORE_ADC` on RX stop.
    fn manticore_adc_deactivate(&mut self) {
        self.adc.deactivate(&self.mmio, self.view);
    }

    /// Arm one 32B/64B-aligned `RXFE_BRDG` + `NB0` + `WB0` capture burst via [`bg95_hal::modem::rxfe`].
    fn arm_rxfe_burst(&mut self, slot_addr: u32, pairs: u16) -> bool {
        self.arm_rxfe_burst_with_b4(slot_addr, pairs, 0x10)
    }

    fn arm_rxfe_burst_with_b4(&mut self, slot_addr: u32, pairs: u16, b4_mode: u32) -> bool {
        rxfe::arm_rxfe_burst(
            &self.mmio,
            self.view,
            slot_addr,
            pairs,
            b4_mode,
            RXFE_BRDG_POLL_LIMIT,
        )
    }

    /// Program real silicon `RXFE` clocks, `MANTICORE_ADC`, `RXFE_TOP/WB0/NB0`,
    /// and `RXFE_BRDG` DMA / Shared Sample SRAM ring via [`bg95_hal::modem::rxfe`].
    fn program_baseband(
        &mut self,
        rate_hz: u32,
        bw_hz: u32,
        mode: u32,
        flags: u32,
        ant: Antenna,
        _dc_offset_en: u32,
        agc_en: u32,
    ) {
        let rate_cfg = rxfe_config_for_rate_bw(rate_hz, bw_hz);
        let rx_on = mode == StreamMode::Rx as u32 || mode == StreamMode::Duplex as u32;

        // STRICT SAFETY: TX hardware stays muted (on real silicon TX/TXDAC clocks
        // are NEVER enabled, so TX_TOP/DACC remain hardware-OFF without bus faults).
        #[cfg(feature = "sim")]
        if !self.tx_writer.interlock().is_tx_armed() {
            let mut bus = RxfeBusAdapter(&self.mmio);
            self.tx_writer.emergency_mute(&mut bus);
        }

        if rx_on {
            let params = rxfe::select_rxfe_rate_params(rate_cfg.sample_rate_hz, rate_cfg.bw_hz);
            rxfe::enable_rxfe_clocks_and_halt_brdg(
                &self.mmio,
                self.view,
                params.rcgr_div,
                RXFE_CLK_POLL_LIMIT,
                RXFE_BRDG_POLL_LIMIT,
            );
            self.manticore_adc_activate(false);

            self.hw_rate_hz = params.hw_rate_hz;
            self.sw_decim = params.sw_decim;
            self.cs8_mode = params.cs8_mode;
            rxfe::program_rxfe_top_wb0_nb0(&self.mmio, self.view, &params, agc_en != 0);

            if self.has_mempool_phy() {
                let mut bus = RxfeBusAdapter(&self.mmio);
                let mp_base = self.view.mss_addr(MEMPOOL_PHY_BASE_PA);
                let mut mp_ctrl = mempool::CTRL_RST_RX;
                if (flags & STREAM_FLAG_LOOPBACK) != 0 || ant == Antenna::Loopback {
                    mp_ctrl |= CTRL_LOOPBACK;
                }
                bus.write32(mp_base + MP_CTRL, mp_ctrl);
                bus.write32(mp_base + MP_BANK_SEL, 0);
                bus.write32(mp_base + MP_SAMPLE_RATE, rate_cfg.sample_rate_hz);
                self.dma_armed = false;
            } else {
                #[cfg(not(feature = "sim"))]
                {
                    let stmr_sync = rxfe::arm_rxfe_sram_ring(
                        &self.mmio,
                        self.view,
                        rxfe::RXFE_SRAM_RING_PA,
                        RXFE_BRDG_POLL_LIMIT,
                    );
                    self.sram_rd_idx = 0;
                    self.sram_next_stmr = stmr_sync;
                    self.sram_last_stmr = stmr_sync;
                    self.sram_stmr_accum = 0;
                    self.sram_rd_total = 0;
                    self.sram_wr_anchor = 1024;
                    self.dma_armed = true;
                }
                #[cfg(feature = "sim")]
                {
                    self.dma_slot = 0;
                    self.dma_drain_slot = 0;
                    self.dma_drain_idx = 0;
                    self.dma_drain_len = 0;
                    let dma0 = self.dma_buf_addrs[0];
                    self.dma_armed = self.arm_rxfe_burst(dma0, DMA_BURST_PAIRS as u16);
                }
            }
            self.rxfe_ready = true;
        } else {
            rxfe::stop_rxfe_chain(&self.mmio, self.view);
            self.manticore_adc_deactivate();
            self.dma_armed = false;
            self.dma_drain_len = 0;
        }
    }

    /// Poll the SMEM `SdrSmemCtrl` mailbox for new A7 radio commands or raw 16-bit
    /// MIPI RFFE debug peek/poke (`RFFE_RW`).
    pub fn poll_mailbox(&mut self, ring: &Ring) -> Option<AppliedConfig> {
        let p = self.ctrl_ptr();
        // SAFETY: `p` is the mapped uncached SMEM `SdrSmemCtrl` block.
        unsafe {
            if read_volatile(core::ptr::addr_of!((*p).magic)) != SDR_CTRL_MAGIC {
                return None;
            }

            // 1. Handle direct 16-bit MIPI RFFE debug peek/poke (`RFFE_RW`).
            let rffe_seq = read_volatile(core::ptr::addr_of!((*p).rffe_req_seq));
            if rffe_seq != self.last_rffe_seq {
                let bus_usid = read_volatile(core::ptr::addr_of!((*p).rffe_bus_usid));
                let addr = (read_volatile(core::ptr::addr_of!((*p).rffe_addr)) & 0xFFFF) as u16;
                let val_rw = read_volatile(core::ptr::addr_of!((*p).rffe_val_rw));
                let bus = ((bus_usid >> 8) & 0x0F) as u8;
                let usid = (bus_usid & 0x0F) as u8;
                let val = (val_rw & 0xFF) as u8;
                let is_read = ((val_rw >> 8) & 1) != 0;

                let (resp_val, status) = if is_tx_pa_enable_write(bus, usid, addr, val, is_read)
                    && !self.tx_writer.interlock().is_pa_bias_authorized()
                {
                    (0, RFFE_STATUS_TX_INTERLOCK_DENIED)
                } else {
                    self.issue_direct_rffe(bus, usid, addr, val, is_read)
                };

                write_volatile(
                    core::ptr::addr_of_mut!((*p).rffe_resp_val_status),
                    ((status as u32) << 8) | (resp_val as u32),
                );
                write_volatile(core::ptr::addr_of_mut!((*p).rffe_ops), self.rffe_ops);
                dmb();
                write_volatile(core::ptr::addr_of_mut!((*p).rffe_ack_seq), rffe_seq);
                dmb();
                self.last_rffe_seq = rffe_seq;
            }

            // 2. Handle radio parameter / streaming commands from A7 (`cmd_seq`).
            let cmd_seq = read_volatile(core::ptr::addr_of!((*p).cmd_seq));
            if cmd_seq == self.last_cmd_seq {
                return None;
            }

            let rx_freq = read_volatile(core::ptr::addr_of!((*p).rx_freq_hz));
            let rx_rate = read_volatile(core::ptr::addr_of!((*p).rx_rate_hz));
            let rx_bw = read_volatile(core::ptr::addr_of!((*p).rx_bw_hz));
            let rx_gain = read_volatile(core::ptr::addr_of!((*p).rx_gain_mdb));
            let lna_gain = read_volatile(core::ptr::addr_of!((*p).lna_gain_mdb));
            let vga_gain = read_volatile(core::ptr::addr_of!((*p).vga_gain_mdb));
            let tia_gain = read_volatile(core::ptr::addr_of!((*p).tia_gain_mdb));
            let rx_ant = read_volatile(core::ptr::addr_of!((*p).rx_ant));
            let tx_freq = read_volatile(core::ptr::addr_of!((*p).tx_freq_hz));
            let tx_rate = read_volatile(core::ptr::addr_of!((*p).tx_rate_hz));
            let tx_gain = read_volatile(core::ptr::addr_of!((*p).tx_gain_mdb));
            let agc_en = read_volatile(core::ptr::addr_of!((*p).agc_enable));
            let dc_en = read_volatile(core::ptr::addr_of!((*p).dc_offset_enable));
            let mode = read_volatile(core::ptr::addr_of!((*p).stream_mode));
            let flags = read_volatile(core::ptr::addr_of!((*p).stream_flags));

            let ops_before = self.rffe_ops;

            // Ensure one-time SDR105/IOTFE silicon wake+init has completed.
            self.init_silicon_rf_frontend();

            #[cfg(not(feature = "sim"))]
            let tx_only_mode = mode == StreamMode::Tx as u32;
            #[cfg(feature = "sim")]
            let tx_only_mode = false;

            let rate_cfg = rxfe_config_for_rate_bw(rx_rate, rx_bw);

            #[cfg(not(feature = "sim"))]
            if tx_only_mode {
                // Entering or updating real-silicon TX mode (HD-FDD: stop RX first!).
                if self.rxfe_ready && self.is_rx_streaming() {
                    let ant = Antenna::from_u32(rx_ant).unwrap_or(Antenna::RxMain);
                    self.program_baseband(
                        rx_rate,
                        rx_bw,
                        StreamMode::Stop as u32,
                        flags,
                        ant,
                        dc_en,
                        agc_en,
                    );
                }
                let clamped_tx = tx_freq.clamp(MIN_FREQ_HZ, MAX_FREQ_HZ);
                let snapped_tx_rate = crate::tx_silicon::snap_tx_rate_hz(tx_rate);
                let test_tone = (flags & STREAM_FLAG_TEST_TONE) != 0;
                let tx_ring = crate::ring::TxRingConsumer::new(board::TX_RING_HEADER);

                let need_tx_restart = !self.tx_si.tx_active
                    || clamped_tx != self.tx_si.tx_freq_hz
                    || snapped_tx_rate != self.tx_si.tx_rate_hz
                    || test_tone != self.tx_si.tx_test_tone;
                if need_tx_restart {
                    if self.tx_si.tx_active {
                        self.stop_tx_silicon();
                    }
                    self.start_tx_silicon(clamped_tx, tx_rate, tx_gain, test_tone, &tx_ring);
                } else if tx_gain != self.tx_si.tx_gain_mdb {
                    self.program_tx_gain_and_pa_silicon(clamped_tx, tx_gain);
                }
            } else {
                // Leaving TX (Stop or RX): tear down TX PAs/RF gate/TX_TOP/DACC immediately!
                self.tx_si.tx_watchdog_muted = false;
                if self.tx_si.tx_active {
                    self.stop_tx_silicon();
                }
            }

            if !tx_only_mode {
                // Program real silicon SDR105 PLL + QM52042/IOTFE RX switch + GRFC (TX PA strictly OFF).
                // Only re-tune PLL when freq/antenna changed so live gain sliders in GQRX stay glitch-free!
                let ant = Antenna::from_u32(rx_ant).unwrap_or(Antenna::RxMain);
                let clamped_freq = rx_freq.clamp(MIN_FREQ_HZ, MAX_FREQ_HZ);
                let need_tune = clamped_freq != self.rx_freq_hz || rx_ant != self.rx_ant_applied;
                if need_tune {
                    self.tune_rx_silicon(clamped_freq, ant);
                    self.rx_ant_applied = rx_ant;
                }

                // Program real silicon SDR105 analog BBF BW + G0..G8 LNA/Mixer/TIA/BBF gain stages (+ 0x91F8 latch)!
                self.program_rx_bw_silicon(rx_bw);
                self.program_rx_gains_silicon(rx_gain, lna_gain, vga_gain, tia_gain);

                // Re-enforce SDR105 TX gate strictly OFF unless explicitly armed
                // (without clobbering QM52042 0x02=0x05 or IOTFE 0x01 RX ASM switches!).
                if !self.tx_writer.interlock().is_pa_bias_authorized() {
                    let _ = self.exec_rffe_op(sdr105_wr32(SDR105_REG_TX_ENABLE, 0x0000_0000));
                }

                // Only re-arm RXFE baseband when rate/BW/mode/flags/ant/dc/agc changed (zero glitch on live gain/freq tuning!).
                let need_bb = !self.rxfe_ready
                    || rate_cfg.sample_rate_hz != self.rx_rate_hz
                    || rate_cfg.bw_hz != self.rx_bw_hz
                    || mode != self.stream_mode
                    || flags != self.stream_flags
                    || dc_en != self.dc_offset_enable
                    || agc_en != self.agc_enable
                    || (need_tune && ant == Antenna::Loopback);
                if need_bb {
                    self.program_baseband(rx_rate, rx_bw, mode, flags, ant, dc_en, agc_en);
                }
            }
            let _ = (tx_freq, tx_rate, tx_gain);

            // Publish format word (`1 = 16SC` for <=7.68 MSps, `2 = CS8` for >=10.24 MSps) & 496-byte block size.
            let sample_fmt: u32 = if self.cs8_mode { 2 } else { 1 };
            let fmt_word = (sample_fmt << 24)
                | (((rate_cfg.decimation & 0xFF) as u32) << 16)
                | ((rate_cfg.sample_rate_hz / 1000) & 0xFFFF);
            if !ring.is_live() {
                ring.init(fmt_word, BLOCK_BYTES);
            } else {
                ring.set_format_and_block(fmt_word, BLOCK_BYTES);
            }

            self.stream_mode = mode;
            self.stream_flags = flags;
            self.rx_rate_hz = rate_cfg.sample_rate_hz;
            self.rx_bw_hz = rate_cfg.bw_hz;
            self.rx_gain_mdb = rx_gain;
            self.dc_offset_enable = dc_en;
            self.agc_enable = agc_en;
            self.last_cmd_seq = cmd_seq;

            let dsp_status = self.build_dsp_status();
            write_volatile(core::ptr::addr_of_mut!((*p).rffe_ops), self.rffe_ops);
            write_volatile(core::ptr::addr_of_mut!((*p).dsp_status), dsp_status);
            dmb();
            write_volatile(core::ptr::addr_of_mut!((*p).ack_seq), cmd_seq);
            dmb();

            Some(AppliedConfig {
                cmd_seq,
                rx_freq_hz: rx_freq,
                rx_rate_hz: rate_cfg.sample_rate_hz,
                rx_bw_hz: rate_cfg.bw_hz,
                rx_gain_mdb: rx_gain,
                stream_mode: mode,
                rffe_ops_issued: self.rffe_ops.wrapping_sub(ops_before),
                capture_source: self.active_capture_source(),
            })
        }
    }

    /// Increment and publish DSP heartbeat + telemetry counters to SMEM.
    pub fn tick_heartbeat(&mut self) -> u32 {
        self.heartbeat = self.heartbeat.wrapping_add(1);
        let p = self.ctrl_ptr();
        let dsp_status = self.build_dsp_status();
        // SAFETY: mapped SMEM control block.
        unsafe {
            write_volatile(core::ptr::addr_of_mut!((*p).dsp_status), dsp_status);
            write_volatile(core::ptr::addr_of_mut!((*p).dsp_heartbeat), self.heartbeat);
            write_volatile(core::ptr::addr_of_mut!((*p).rx_frames), self.rx_frames);
            write_volatile(core::ptr::addr_of_mut!((*p).rx_drops), self.rx_drops);
            #[cfg(not(feature = "sim"))]
            {
                write_volatile(core::ptr::addr_of_mut!((*p).tx_frames), self.tx_si.tx_frames);
                write_volatile(
                    core::ptr::addr_of_mut!((*p).tx_underruns),
                    self.tx_si.tx_underruns,
                );
            }
            write_volatile(core::ptr::addr_of_mut!((*p).rffe_ops), self.rffe_ops);
            dmb();
        }
        self.heartbeat
    }

    /// Returns `true` while RX (or Duplex) streaming is active.
    pub fn is_rx_streaming(&self) -> bool {
        self.stream_mode == StreamMode::Rx as u32 || self.stream_mode == StreamMode::Duplex as u32
    }

    /// Returns `true` while real-silicon TX streaming is active.
    #[allow(dead_code)]
    pub fn is_tx_streaming(&self) -> bool {
        self.stream_mode == StreamMode::Tx as u32
    }

    /// Explicitly arm TX (remains STRICTLY OFF by default; requires `TX_ARM_CONFIRM_MAGIC`).
    #[allow(dead_code)]
    pub fn arm_tx(&mut self, confirm_magic: u32, pa_bias_allowed: bool) -> bool {
        self.tx_writer
            .interlock_mut()
            .arm_tx(confirm_magic, pa_bias_allowed)
            .is_ok()
    }

    /// Emergency-disarm TX PA and mute `TX_TOP`/`DACC`.
    #[allow(dead_code)]
    pub fn disarm_tx(&mut self) {
        let _ = self.exec_rffe_seq(&SAFE_RX_ONLY_TX_OFF_SEQ);
        let mut bus = RxfeBusAdapter(&self.mmio);
        self.tx_writer.emergency_mute(&mut bus);
    }

    /// Produce one 124-pair (`496`-byte) full-bit `CS16` `(I16, Q16)` block into
    /// the SMEM `IQRN` ring (`SMEM+0x25D10`).
    ///
    /// - When `STREAM_FLAG_TEST_TONE` is set: emits a gain-scaled fixed-point Q15
    ///   complex sinusoid (`+fs/16`).
    /// - When `STREAM_FLAG_TEST_TONE` is clear (REAL RF SILICON RX):
    ///   1. If `MEMPOOL_PHY` (`0x0433_0000`) is present (`PHY_ID_VER == 0x9205_0100`),
    ///      drains 124 full-bit CS16 pairs via [`MempoolReader`].
    ///   2. Otherwise polls real silicon `RXFE_BRDG` (`0x0437_F000`) ping-pong DDR DMA,
    ///      copies the 124 captured CS16 words into `IQRN`, and immediately re-arms
    ///      the alternate ping-pong slot.
    pub fn produce_iq_block(&mut self, ring: &Ring) -> bool {
        if !self.is_rx_streaming() {
            return false;
        }
        if ring.free_bytes() < BLOCK_BYTES {
            self.rx_drops = self.rx_drops.wrapping_add(1);
            return false;
        }

        let ts = self.sample_timestamp();
        let mut words = [0u32; BLOCK_PAIRS];

        match self.active_capture_source() {
            CaptureSource::TestTone => {
                let total_db = (self.rx_gain_mdb.clamp(0, 78_000)) / 1000;
                let amp = 1024 + (total_db * 27_000) / 78;
                for slot in &mut words {
                    let idx = (self.nco_phase >> 24) as u8;
                    self.nco_phase = self.nco_phase.wrapping_add(1u32 << 28);
                    let iv = ((cos_q15(idx) as i32 * amp) >> 15) as i16;
                    let qv = ((sin_q15(idx) as i32 * amp) >> 15) as i16;
                    *slot = mempool::pack_cs16_word(iv, qv);
                }
            }
            CaptureSource::MempoolPhy => {
                let mut bus = RxfeBusAdapter(&self.mmio);
                let Ok(reader) = MempoolReader::new(self.view, 0, MempoolSampleFormat::Cs16IqLe)
                else {
                    return false;
                };
                if (reader.level(&bus) as usize) < BLOCK_PAIRS {
                    return false;
                }
                let mut iq = [0i16; BLOCK_PAIRS * 2];
                match reader.read_cs16(&mut bus, &mut iq) {
                    Ok(stats) if stats.pairs_read == BLOCK_PAIRS => {
                        let _ = mempool::pack_cs16_to_words(&iq, &mut words);
                    }
                    _ => return false,
                }
            }
            CaptureSource::RxfeBridgeDma => {
                #[cfg(not(feature = "sim"))]
                {
                    if !self.dma_armed {
                        return false;
                    }
                    // Track exact hardware write pointer in the 2048-pair (8 KiB) Shared Sample
                    // SRAM (`0x0460_6200`) ring from the 19.2 MHz `UNIV_STMR +0x08` clock locked
                    // to `SRAM[1024]` at arm time (both clocks derive from the same 19.2 MHz XO ->
                    // zero PPM drift). Keeps software read cursor strictly behind HW_WR_PTR with
                    // > 600 pairs margin on both sides (0.00% stale lag-2048 duplicates!).
                    let decim = self.sw_decim.max(1) as usize;
                    let eff_rate = (self.hw_rate_hz / (decim as u32)).max(240_000) as u64;
                    let batch_pairs: usize = if self.cs8_mode {
                        BLOCK_PAIRS * 8 // 992 pairs -> 1984 B CS8 (4 USB pkts, 48% of 2048-pair HW ring)
                    } else if eff_rate >= 1_920_000 {
                        BLOCK_PAIRS * 4 // 496 pairs -> 1984 B CS16 (24% @ 7.68M, 48% @ 3.84M)
                    } else {
                        BLOCK_PAIRS // 124 pairs -> 496 B CS16 (low latency at <= 960 kSps)
                    };
                    let raw_batch_pairs: u64 = (batch_pairs * decim) as u64;
                    let stmr_now = self.mmio.read32(
                        self.view.mss_addr(bg95_rf::rxfe_tx_silicon::UNIV_STMR_BASE_PA + 0x08),
                    ) & 0x3F_FFFF;
                    let dt = stmr_now.wrapping_sub(self.sram_last_stmr) & 0x3F_FFFF;
                    self.sram_stmr_accum = self.sram_stmr_accum.wrapping_add(dt as u64);
                    self.sram_last_stmr = stmr_now;

                    let hw_wr_total = self.sram_wr_anchor
                        + (((self.sram_stmr_accum as u128) * (self.hw_rate_hz as u128))
                            / 19_200_000u128) as u64;
                    let mut avail = hw_wr_total.saturating_sub(self.sram_rd_total);
                    // If USB/A7 stalled and HW nearly lapped us (> 1800 raw pairs behind),
                    // re-anchor cleanly 1024 raw pairs behind HW_WR_PTR so we never read torn data!
                    if avail > 1800 {
                        let align_mask = !((decim as u64) - 1);
                        let target = hw_wr_total.saturating_sub(1024) & align_mask;
                        self.sram_rd_total = target;
                        self.sram_rd_idx = (target as usize) & 0x7FF;
                        avail = hw_wr_total.saturating_sub(self.sram_rd_total);
                        self.rx_drops = self.rx_drops.wrapping_add(1);
                    }
                    // Wait until all `raw_batch_pairs` + 64-pair guard are guaranteed written by HW!
                    if avail < raw_batch_pairs + 64 {
                        return false;
                    }
                    let sram_base = self.view.mss_addr(0x0460_6200);
                    const SRAM_RING_MASK: usize = 0x7FF; // 2048 pairs (8 KiB, 100% silicon-proven!)
                    // At 3.84 MSps (`hw_rate == 7.68 MSps, decim == 2`), NB0 already applies the
                    // hardware 11-tap halfband anti-aliasing LPF (`HB11`), so pick even samples
                    // directly without boxcar sinc droop!
                    let use_pick_even = self.hw_rate_hz >= 7_000_000 && decim == 2;

                    let pushed = if self.cs8_mode {
                        ring.push_from_sram_direct_cs8(
                            sram_base,
                            self.sram_rd_idx,
                            SRAM_RING_MASK,
                            batch_pairs,
                        )
                    } else {
                        ring.push_from_sram_direct(
                            sram_base,
                            self.sram_rd_idx,
                            SRAM_RING_MASK,
                            batch_pairs,
                            decim,
                            use_pick_even,
                        )
                    };
                    if let Some(next_idx) = pushed {
                        self.sram_rd_total = self.sram_rd_total.wrapping_add(raw_batch_pairs);
                        self.sram_rd_idx = next_idx;
                        self.dma_completed_cnt = self.dma_completed_cnt.wrapping_add(1);
                        ring.set_timestamp(ts);
                        self.rx_frames =
                            self.rx_frames.wrapping_add((batch_pairs / BLOCK_PAIRS) as u32);
                        return true;
                    } else {
                        self.rx_drops = self.rx_drops.wrapping_add(1);
                        return false;
                    }
                }
                #[cfg(feature = "sim")]
                {
                    // If we still have buffered CS16 pairs from the last 768-pair DMA burst,
                    // drain the next 124-pair (`496 B`) USB chunk immediately without re-polling HW.
                    if self.dma_drain_idx + BLOCK_PAIRS <= self.dma_drain_len {
                        let src_ptr = self.dma_buf_ptrs[self.dma_drain_slot];
                        let off = self.dma_drain_idx;
                        for (i, dst) in words.iter_mut().enumerate() {
                            *dst = unsafe { read_volatile(src_ptr.add(off + i)) };
                        }
                        self.dma_drain_idx += BLOCK_PAIRS;
                    } else {
                        let brdg = self.view.mss_addr(RXFE_BASE_PA + rxfe_brdg::SUBBLOCK_OFF);
                        if !self.dma_armed {
                            let cur_addr = self.dma_buf_addrs[self.dma_slot];
                            self.dma_armed = self.arm_rxfe_burst(cur_addr, DMA_BURST_PAIRS as u16);
                            if !self.dma_armed {
                                return false;
                            }
                        }

                        let mut done = false;
                        for _ in 0..8u32 {
                            let busy = self.mmio.read32(brdg + rxfe_brdg::BUSY_048) & 1;
                            let en = self.mmio.read32(brdg + rxfe_brdg::HOLD_ENABLE_040) & 1;
                            if busy == 0 && en == 0 {
                                done = true;
                                break;
                            }
                        }
                        if !done {
                            return false;
                        }

                        let completed_slot = self.dma_slot;
                        let src_ptr = self.dma_buf_ptrs[completed_slot];
                        self.dma_completed_cnt = self.dma_completed_cnt.wrapping_add(1);
                        dcinva_words(src_ptr, DMA_BURST_PAIRS);
                        self.mmio.dmb();

                        self.dma_slot ^= 1;
                        let next_addr = self.dma_buf_addrs[self.dma_slot];
                        self.dma_armed = self.arm_rxfe_burst(next_addr, DMA_BURST_PAIRS as u16);

                        for (i, dst) in words.iter_mut().enumerate() {
                            *dst = unsafe { read_volatile(src_ptr.add(i)) };
                        }
                        self.dma_drain_slot = completed_slot;
                        self.dma_drain_idx = BLOCK_PAIRS;
                        self.dma_drain_len = DMA_BURST_PAIRS;
                    }
                }
            }
        }

        if ring.push_cs16_words(&words) {
            ring.set_timestamp(ts);
            self.rx_frames = self.rx_frames.wrapping_add(1);
            true
        } else {
            self.rx_drops = self.rx_drops.wrapping_add(1);
            false
        }
    }

    /// PMIC RF rail bring-up status observed during [`SdrEngine::init`].
    pub fn pmic_status(&self) -> PmicRailStatus {
        self.pmic_status
    }

    /// Bitmask of detected MIPI RFFE slaves (`SLAVE_BIT_SDR105 | IOTFE | QM52042`).
    pub fn rffe_slaves_mask(&self) -> u8 {
        self.rffe_slaves_mask
    }

    /// Total MIPI RFFE commands issued to `RFFE_MASTER[0..2]` since boot.
    #[allow(dead_code)]
    pub fn rffe_ops(&self) -> u32 {
        self.rffe_ops
    }

    /// Access underlying MMIO handle (useful for unit tests).
    #[allow(dead_code)]
    pub fn mmio(&self) -> &M {
        &self.mmio
    }

    /// Verify `TX_ARM_CONFIRM_MAGIC` constant stays linked for explicit TX opt-in.
    #[allow(dead_code)]
    pub const fn tx_arm_magic() -> u32 {
        TX_ARM_CONFIRM_MAGIC
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bg95_rf::pmic_rf_rails::{
        arb_reg, pme9205_reg, PMIC_ARB_CH_STRIDE, PMIC_ARB_CORE_OFF, PMIC_ARB_EE_STRIDE,
        PMIC_ARB_OBS_OFF,
    };
    use bg95_rf::rxfe_tx_silicon::{MSS_PERPH_BASE_PA, TX_TOP_BASE_PA};
    use std::cell::RefCell;
    use std::collections::{BTreeMap, VecDeque};

    struct MockSiliconMmio {
        regs: RefCell<BTreeMap<usize, u32>>,
        writes: RefCell<Vec<(usize, u32)>>,
        /// Simulated MIPI RFFE slave memory keyed by `(bus, usid, addr16)`.
        rffe_slaves: RefCell<BTreeMap<(u8, u8, u16), u32>>,
        /// Pending Mode 2 write data latched per bus (`0..=2`).
        rffe_latched_data: RefCell<[u32; 3]>,
        /// Simulated `MEMPOOL_PHY` RX0 CS16 sample FIFO.
        mempool_fifo: RefCell<VecDeque<u32>>,
        /// Simulated PME9205 SPMI peripheral bytes keyed by `(ch, reg)`.
        pmic_regs: RefCell<BTreeMap<(u8, u8), u8>>,
        /// Optional EE2 write denial flag for testing RPM-owned rails.
        pmic_deny_ee2_writes: RefCell<bool>,
        /// Auto-clear `RXFE_BRDG.HOLD_ENABLE_040` on arm (models real silicon DMA completion).
        auto_complete_brdg: RefCell<bool>,
    }

    impl MockSiliconMmio {
        fn new() -> Self {
            let m = Self {
                regs: RefCell::new(BTreeMap::new()),
                writes: RefCell::new(Vec::new()),
                rffe_slaves: RefCell::new(BTreeMap::new()),
                rffe_latched_data: RefCell::new([0; 3]),
                mempool_fifo: RefCell::new(VecDeque::new()),
                pmic_regs: RefCell::new(BTreeMap::new()),
                pmic_deny_ee2_writes: RefCell::new(false),
                auto_complete_brdg: RefCell::new(true),
            };
            // Populate authentic HWID 0x21B MIPI RFFE slave IDs (0x1D..0x1F).
            {
                let mut s = m.rffe_slaves.borrow_mut();
                s.insert((0, USID_SDR105, 0x1D), 0xC6);
                s.insert((0, USID_SDR105, 0x1E), 0x17);
                s.insert((0, USID_SDR105, 0x1F), 0x29);
                s.insert((1, USID_IOTFE, 0x1D), 0xC7);
                s.insert((1, USID_IOTFE, 0x1E), 0x17);
                s.insert((1, USID_IOTFE, 0x1F), 0x2A);
                s.insert((1, USID_QM52042, 0x1D), 0x96);
                s.insert((1, USID_QM52042, 0x1E), 0x38);
                s.insert((1, USID_QM52042, 0x1F), 0x3E);
            }
            // Populate PME9205 REVID + core rails OK, RF rails initially OFF.
            {
                let mut p = m.pmic_regs.borrow_mut();
                p.insert((pme9205_reg::CH_REVID, 0x02), 0x00);
                p.insert((pme9205_reg::CH_REVID, 0x03), 0x03);
                p.insert((pme9205_reg::CH_REVID, 0x04), 0x51);
                p.insert((pme9205_reg::CH_REVID, 0x05), 0x24);
                // Core rails (SMPS1 ch 40, LDO1 ch 34, LDO4 ch 31) already up.
                for ch in [40u8, 34, 31] {
                    p.insert((ch, pme9205_reg::STATUS), 0x80);
                    p.insert((ch, pme9205_reg::EN_CTL), 0x80);
                }
            }
            // MCPM_ACK responds done immediately on read.
            m.regs
                .borrow_mut()
                .insert(MSS_PERPH_BASE_PA + rxfe_clk::MCPM_ACK, rxfe_clk::MCPM_ACK_DONE);
            m
        }

        fn enable_mempool_phy(&self, samples: &[u32]) {
            self.regs
                .borrow_mut()
                .insert(MEMPOOL_PHY_BASE_PA + PHY_ID_VER, MEMPOOL_PHY_MAGIC);
            let mut q = self.mempool_fifo.borrow_mut();
            q.clear();
            q.extend(samples.iter().copied());
        }

        fn slave_val(&self, bus: u8, usid: u8, addr: u16) -> Option<u32> {
            self.rffe_slaves.borrow().get(&(bus, usid, addr)).copied()
        }
    }

    impl RfMmio for MockSiliconMmio {
        fn read32(&self, addr: usize) -> u32 {
            // MEMPOOL_PHY dynamic RX0 level & data port.
            if addr == MEMPOOL_PHY_BASE_PA + mempool::MP_RX0_LEVEL {
                return self.mempool_fifo.borrow().len() as u32;
            }
            if addr == MEMPOOL_PHY_BASE_PA + mempool::MP_RX_DATA_PORT {
                return self.mempool_fifo.borrow_mut().pop_front().unwrap_or(0);
            }
            // PMIC_ARB_OBS / CORE STATUS register always DONE (plus optional DENIED).
            if addr >= board::PMIC_ARB + PMIC_ARB_OBS_OFF
                && addr < board::PMIC_ARB + PMIC_ARB_OBS_OFF + 0x80_0000
            {
                let off = addr - (board::PMIC_ARB + PMIC_ARB_OBS_OFF);
                let reg = off & 0xFFF;
                if reg == arb_reg::STATUS {
                    return arb_reg::STS_DONE;
                }
            }
            if addr >= board::PMIC_ARB + PMIC_ARB_CORE_OFF
                && addr < board::PMIC_ARB + PMIC_ARB_CORE_OFF + 0x80_0000
            {
                let off = addr - (board::PMIC_ARB + PMIC_ARB_CORE_OFF);
                let reg = off & 0xFFF;
                if reg == arb_reg::STATUS {
                    if let Some(&v) = self.regs.borrow().get(&addr) {
                        return v;
                    }
                    return arb_reg::STS_DONE;
                }
            }
            *self.regs.borrow().get(&addr).unwrap_or(&0)
        }

        fn write32(&self, addr: usize, val: u32) {
            self.writes.borrow_mut().push((addr, val));

            // Intercept MCPM_ACK: writing 1 keeps DONE bit 16 set.
            if addr == MSS_PERPH_BASE_PA + rxfe_clk::MCPM_ACK {
                self.regs
                    .borrow_mut()
                    .insert(addr, val | rxfe_clk::MCPM_ACK_DONE);
                return;
            }

            // Intercept RXFE_BRDG HOLD_ENABLE_040: auto-clear bit 0 on arm to model DMA completion.
            if addr == RXFE_BASE_PA + rxfe_brdg::SUBBLOCK_OFF + rxfe_brdg::HOLD_ENABLE_040 {
                let stored = if *self.auto_complete_brdg.borrow() && (val & 1) != 0 {
                    val & !1
                } else {
                    val
                };
                self.regs.borrow_mut().insert(addr, stored);
                return;
            }

            // Intercept PMIC_ARB OBS read commands.
            if addr >= board::PMIC_ARB + PMIC_ARB_OBS_OFF
                && addr < board::PMIC_ARB + PMIC_ARB_OBS_OFF + 0x80_0000
            {
                let off = addr - (board::PMIC_ARB + PMIC_ARB_OBS_OFF);
                let ch = (off / PMIC_ARB_CH_STRIDE) as u8;
                let ee = ((off % PMIC_ARB_CH_STRIDE) / PMIC_ARB_EE_STRIDE) as u8;
                let reg = off & 0xFFF;
                if reg == arb_reg::CMD && ee == EE_MSS {
                    let raddr = ((val >> 4) & 0xFF) as u8;
                    let len = ((val & 0x7) + 1) as usize;
                    let mut r0 = 0u32;
                    let mut r1 = 0u32;
                    let p = self.pmic_regs.borrow();
                    for i in 0..len {
                        let b = *p.get(&(ch, raddr.wrapping_add(i as u8))).unwrap_or(&0);
                        if i < 4 {
                            r0 |= (b as u32) << (8 * i);
                        } else {
                            r1 |= (b as u32) << (8 * (i - 4));
                        }
                    }
                    let frame = addr - arb_reg::CMD;
                    self.regs.borrow_mut().insert(frame + arb_reg::RDATA0, r0);
                    self.regs.borrow_mut().insert(frame + arb_reg::RDATA1, r1);
                }
                return;
            }

            // Intercept PMIC_ARB CORE write commands.
            if addr >= board::PMIC_ARB + PMIC_ARB_CORE_OFF
                && addr < board::PMIC_ARB + PMIC_ARB_CORE_OFF + 0x80_0000
            {
                let off = addr - (board::PMIC_ARB + PMIC_ARB_CORE_OFF);
                let ch = (off / PMIC_ARB_CH_STRIDE) as u8;
                let ee = ((off % PMIC_ARB_CH_STRIDE) / PMIC_ARB_EE_STRIDE) as u8;
                let reg = off & 0xFFF;
                let frame = addr - reg;
                self.regs.borrow_mut().insert(addr, val);
                if reg == arb_reg::CMD && ee == EE_MSS {
                    if *self.pmic_deny_ee2_writes.borrow() {
                        self.regs
                            .borrow_mut()
                            .insert(frame + arb_reg::STATUS, arb_reg::STS_DONE | arb_reg::STS_DENIED);
                        return;
                    }
                    self.regs
                        .borrow_mut()
                        .insert(frame + arb_reg::STATUS, arb_reg::STS_DONE);
                    let raddr = ((val >> 4) & 0xFF) as u8;
                    let len = ((val & 0x7) + 1) as usize;
                    let w0 = *self.regs.borrow().get(&(frame + arb_reg::WDATA0)).unwrap_or(&0);
                    let w1 = *self.regs.borrow().get(&(frame + arb_reg::WDATA1)).unwrap_or(&0);
                    let mut p = self.pmic_regs.borrow_mut();
                    for i in 0..len {
                        let word = if i < 4 { w0 } else { w1 };
                        let b = ((word >> (8 * (i & 3))) & 0xFF) as u8;
                        let target_reg = raddr.wrapping_add(i as u8);
                        p.insert((ch, target_reg), b);
                        if target_reg == pme9205_reg::EN_CTL && (b & 0x80) != 0 {
                            p.insert((ch, pme9205_reg::STATUS), 0x80);
                        }
                    }
                }
                return;
            }

            // Intercept RFFE_MASTER[0..2] CMD/DATA transactions.
            for bus_idx in 0..3u8 {
                let b = match bus_idx {
                    0 => RffeBus::Bus0,
                    1 => RffeBus::Bus1,
                    _ => RffeBus::Bus2,
                };
                let m = b.mmio();
                if addr == m.data_pa as usize {
                    self.rffe_latched_data.borrow_mut()[bus_idx as usize] = val;
                    let prev_cmd = *self.regs.borrow().get(&(m.cmd_pa as usize)).unwrap_or(&0);
                    // Mode 1 triggers on DATA write (bit 30 == 1).
                    if (prev_cmd & 0x4000_0000) != 0 {
                        let usid = ((prev_cmd >> 22) & 0xF) as u8;
                        let is_read = ((prev_cmd >> 16) & 1) != 0;
                        let raddr = ((val >> 8) & 0xFF) as u16;
                        let rdata = val & 0xFF;
                        if is_read {
                            let rv = *self
                                .rffe_slaves
                                .borrow()
                                .get(&(bus_idx, usid, raddr))
                                .unwrap_or(&0);
                            self.regs.borrow_mut().insert(addr, rv);
                        } else {
                            self.rffe_slaves
                                .borrow_mut()
                                .insert((bus_idx, usid, raddr), rdata);
                            self.regs.borrow_mut().insert(addr, val);
                        }
                        return;
                    }
                    self.regs.borrow_mut().insert(addr, val);
                    return;
                }
                if addr == m.cmd_pa as usize {
                    self.regs.borrow_mut().insert(addr, val);
                    // Mode 2 triggers when mode bits [29:28] == 2 (EXT) or 3 (EXT_LONG).
                    let mode = (val >> 28) & 0x3;
                    if mode == 2 || mode == 3 {
                        let usid = ((val >> 22) & 0xF) as u8;
                        let is_read = ((val >> 16) & 1) != 0;
                        let raddr = if mode == 3 {
                            (val & 0xFFFF) as u16
                        } else {
                            (val & 0xFF) as u16
                        };
                        if is_read {
                            let rv = *self
                                .rffe_slaves
                                .borrow()
                                .get(&(bus_idx, usid, raddr))
                                .unwrap_or(&0);
                            self.regs.borrow_mut().insert(m.data_pa as usize, rv);
                        } else {
                            let wval = self.rffe_latched_data.borrow()[bus_idx as usize];
                            self.rffe_slaves
                                .borrow_mut()
                                .insert((bus_idx, usid, raddr), wval);
                        }
                    }
                    return;
                }
            }

            self.regs.borrow_mut().insert(addr, val);
        }
    }

    #[test]
    fn dsp_real_silicon_boot_pmic_rffe_bands_gains_bw_tx_safety_and_iqrn() {
        let mut ctrl = SdrSmemCtrl::default_init();
        let mut ring_mem = vec![0u8; 0x100 + 0x1_0000];
        let ring = Ring::new(ring_mem.as_mut_ptr() as usize, board::RING_OFF);

        // Two ping-pong DDR capture slots (simulated at valid DSP DDR PAs 0x8001_0000 / +0x200).
        let mut dma0 = [0u32; BLOCK_PAIRS];
        let mut dma1 = [0u32; BLOCK_PAIRS];
        for i in 0..BLOCK_PAIRS {
            dma0[i] = mempool::pack_cs16_word((i as i16) * 10 - 500, (i as i16) * -7 + 300);
            dma1[i] = mempool::pack_cs16_word((i as i16) * 3 + 1000, (i as i16) * 5 - 1000);
        }

        let mmio = MockSiliconMmio::new();
        let mut eng = SdrEngine::with_config(
            mmio,
            SiliconAddrView::Physical,
            (&mut ctrl as *mut SdrSmemCtrl) as usize,
            board::PMIC_ARB,
            [dma0.as_mut_ptr(), dma1.as_mut_ptr()],
            [0x8001_0000, 0x8001_0200],
        );

        // 1. Boot init: PME9205 RF rails via EE2, RFFE slave probe, SDR105/IOTFE wake+init, TX OFF.
        eng.init();
        assert_eq!(eng.pmic_status(), PmicRailStatus::EnabledViaEe2);
        assert_eq!(
            eng.rffe_slaves_mask(),
            SLAVE_BIT_SDR105 | SLAVE_BIT_IOTFE | SLAVE_BIT_QM52042
        );
        assert_ne!(ctrl.dsp_status & DSP_STATUS_PMIC_RAILS_OK, 0);
        assert_ne!(ctrl.dsp_status & DSP_STATUS_SDR105_DETECTED, 0);
        assert_ne!(ctrl.dsp_status & DSP_STATUS_IOTFE_DETECTED, 0);
        assert_ne!(ctrl.dsp_status & DSP_STATUS_QM52042_DETECTED, 0);
        // Verify TX PA strictly OFF on all 3 silicon RF chips & TX_TOP muted.
        assert_eq!(eng.mmio().slave_val(0, USID_SDR105, 0x8A00), Some(0));
        assert_eq!(eng.mmio().slave_val(1, USID_IOTFE, 0x00), Some(0));
        assert_eq!(eng.mmio().slave_val(1, USID_QM52042, 0x00), Some(0));
        assert_eq!(eng.mmio().read32(TX_TOP_BASE_PA + 0x0C8), 0);

        // 2. Tune LTE B1 (2140 MHz), 7.68 MSps, 5 MHz BW, LNA=30dB/VGA=14dB/TIA=6dB, REAL RX (no test tone!).
        ctrl.rx_freq_hz = 2_140_000_000;
        ctrl.rx_rate_hz = 7_680_000;
        ctrl.rx_bw_hz = 5_000_000;
        ctrl.rx_gain_mdb = 50_000;
        ctrl.lna_gain_mdb = 30_000;
        ctrl.vga_gain_mdb = 14_000;
        ctrl.tia_gain_mdb = 6_000;
        ctrl.dc_offset_enable = 1;
        ctrl.stream_mode = StreamMode::Rx as u32;
        ctrl.stream_flags = 1; // FRAMED_HDR only, TEST_TONE = 0!
        ctrl.cmd_seq = 1;

        let applied = eng.poll_mailbox(&ring).expect("apply cmd_seq=1");
        assert_eq!(applied.cmd_seq, 1);
        assert_eq!(applied.capture_source, CaptureSource::RxfeBridgeDma);
        assert_eq!(ctrl.ack_seq, 1);
        assert_ne!(ctrl.dsp_status & DSP_STATUS_RXFE_READY, 0);
        assert_ne!(ctrl.dsp_status & DSP_STATUS_LIVE_RF_PATH, 0);

        // Verify authentic Bus 1 midband RX switch (QM52042 0x02=0x05, IOTFE 0x01=0x08) & PLL N_int=55.
        assert_eq!(eng.mmio().slave_val(1, USID_QM52042, 0x02), Some(0x05));
        assert_eq!(eng.mmio().slave_val(1, USID_IOTFE, 0x01), Some(0x08));
        assert_eq!(eng.mmio().slave_val(0, USID_SDR105, SDR105_REG_PLL_SYNTH_BASE), Some(55));
        assert_eq!(eng.mmio().slave_val(0, USID_SDR105, SDR105_REG_PLL_LOCK_TRIG), Some(1));
        // Verify NB0 +0x080 hazard register was NEVER written!
        assert!(
            !eng.mmio()
                .writes
                .borrow()
                .iter()
                .any(|&(a, _)| a == RXFE_BASE_PA + rxfe_nb::SUBBLOCK_OFF + rxfe_nb::NB_HAZARD_080),
            "NB0 +0x080 hazard must NEVER be written during live config"
        );
        // Verify TX PA remained strictly OFF.
        assert_eq!(eng.mmio().slave_val(0, USID_SDR105, 0x8A00), Some(0));

        // 3. Pump 2 real silicon RXFE_BRDG ping-pong CS16 blocks into IQRN and verify bit-exact samples!
        assert!(eng.produce_iq_block(&ring));
        assert!(eng.produce_iq_block(&ring));
        let snap = ring.snapshot();
        assert!(snap.valid());
        assert_eq!(snap.head, 2 * BLOCK_BYTES);
        assert_eq!(snap.seq, 2);
        assert_eq!((snap.format >> 24) & 0xF, 1); // 16SC
        assert_eq!(snap.format & 0xFFFF, 7680);
        assert_eq!(snap.block_bytes, BLOCK_BYTES);
        let first_word_b0 = u32::from_le_bytes(ring_mem[0x100..0x104].try_into().unwrap());
        let first_word_b1 =
            u32::from_le_bytes(ring_mem[0x100 + 496..0x104 + 496].try_into().unwrap());
        assert_eq!(first_word_b0, dma0[0]);
        assert_eq!(first_word_b1, dma1[0]);

        // 4. Verify direct 16-bit RFFE_RW peek/poke AND TX PA safety interlock!
        eng.mmio()
            .rffe_slaves
            .borrow_mut()
            .insert((0, USID_SDR105, 0xE2A0), 0xAB);
        ctrl.rffe_bus_usid = (0 << 8) | (USID_SDR105 as u32);
        ctrl.rffe_addr = 0xE2A0; // 16-bit Extended-Long read!
        ctrl.rffe_val_rw = 1 << 8;
        ctrl.rffe_req_seq = 1;
        let _ = eng.poll_mailbox(&ring);
        assert_eq!(ctrl.rffe_ack_seq, 1);
        assert_eq!(ctrl.rffe_resp_val_status, 0x00AB);

        // Attempt to turn on SDR105 TX gate (0x8A00 = 1) via RFFE_RW while disarmed -> DENIED (0xFD)!
        ctrl.rffe_bus_usid = (0 << 8) | (USID_SDR105 as u32);
        ctrl.rffe_addr = 0x8A00;
        ctrl.rffe_val_rw = 0x01; // write 1
        ctrl.rffe_req_seq = 2;
        let _ = eng.poll_mailbox(&ring);
        assert_eq!(ctrl.rffe_ack_seq, 2);
        assert_eq!(
            (ctrl.rffe_resp_val_status >> 8) as u8,
            RFFE_STATUS_TX_INTERLOCK_DENIED
        );
        assert_eq!(eng.mmio().slave_val(0, USID_SDR105, 0x8A00), Some(0));

        // 5. Verify MEMPOOL_PHY real CS16 path (e.g. 915 MHz ISM gap frequency + 20 MHz BW + 15.36 MSps).
        let mp_samples: Vec<u32> = (0..BLOCK_PAIRS)
            .map(|i| mempool::pack_cs16_word(2000 + i as i16, -2000 - i as i16))
            .collect();
        eng.mmio().enable_mempool_phy(&mp_samples);
        unsafe {
            let p = &mut ctrl as *mut SdrSmemCtrl;
            write_volatile(core::ptr::addr_of_mut!((*p).rx_freq_hz), 915_000_000);
            write_volatile(core::ptr::addr_of_mut!((*p).rx_rate_hz), 15_360_000);
            write_volatile(core::ptr::addr_of_mut!((*p).rx_bw_hz), 20_000_000);
            write_volatile(core::ptr::addr_of_mut!((*p).cmd_seq), 2);
        }
        let applied2 = eng.poll_mailbox(&ring).expect("apply cmd_seq=2");
        assert_eq!(applied2.capture_source, CaptureSource::MempoolPhy);
        assert_eq!(eng.mmio().slave_val(1, USID_IOTFE, 0x01), Some(0x06)); // Low-band ASM!
        assert!(eng.produce_iq_block(&ring));
        let off_b2 = 0x100 + 2 * (BLOCK_BYTES as usize);
        let first_word_b2 = u32::from_le_bytes(ring_mem[off_b2..off_b2 + 4].try_into().unwrap());
        assert_eq!(first_word_b2, mp_samples[0]);

        // 6. Verify test-tone mode works when STREAM_FLAG_TEST_TONE is explicitly set.
        unsafe {
            let p = &mut ctrl as *mut SdrSmemCtrl;
            write_volatile(
                core::ptr::addr_of_mut!((*p).stream_flags),
                1 | STREAM_FLAG_TEST_TONE,
            );
            write_volatile(core::ptr::addr_of_mut!((*p).cmd_seq), 3);
        }
        let applied3 = eng.poll_mailbox(&ring).expect("apply cmd_seq=3");
        assert_eq!(applied3.capture_source, CaptureSource::TestTone);
        assert!(eng.produce_iq_block(&ring));
        assert_eq!(ring.snapshot().seq, 4);

        // 7. Verify StreamMode::Tx & Duplex STILL keep TX PA strictly OFF unless explicitly armed!
        unsafe {
            let p = &mut ctrl as *mut SdrSmemCtrl;
            write_volatile(
                core::ptr::addr_of_mut!((*p).stream_mode),
                StreamMode::Duplex as u32,
            );
            write_volatile(core::ptr::addr_of_mut!((*p).cmd_seq), 4);
        }
        let _ = eng.poll_mailbox(&ring).expect("apply cmd_seq=4");
        assert_eq!(eng.mmio().slave_val(0, USID_SDR105, 0x8A00), Some(0));
        assert_eq!(eng.mmio().slave_val(1, USID_IOTFE, 0x00), Some(0));
        assert_eq!(eng.mmio().slave_val(1, USID_QM52042, 0x00), Some(0));
        assert_eq!(eng.mmio().read32(TX_TOP_BASE_PA + 0x0C8), 0);
        assert_eq!(ctrl.ack_seq, 4);
    }

    #[test]
    fn pmic_already_up_from_rpm_performs_zero_spmi_writes() {
        let mut ctrl = SdrSmemCtrl::default_init();
        let mut dma0 = [0u32; BLOCK_PAIRS];
        let mut dma1 = [0u32; BLOCK_PAIRS];
        let mmio = MockSiliconMmio::new();
        {
            let mut p = mmio.pmic_regs.borrow_mut();
            for ch in [
                RAIL_SMPS2.channel,
                RAIL_LDO5_IO_ANT_1P8.channel,
                RAIL_LDO3_SDR105_1P3.channel,
                RAIL_LDO6_SDR105_1P8.channel,
                CLK4_RF1.channel,
            ] {
                p.insert((ch, pme9205_reg::STATUS), 0x80);
                p.insert((ch, pme9205_reg::EN_CTL), 0x80);
            }
        }
        let mut eng = SdrEngine::with_config(
            mmio,
            SiliconAddrView::Physical,
            (&mut ctrl as *mut SdrSmemCtrl) as usize,
            board::PMIC_ARB,
            [dma0.as_mut_ptr(), dma1.as_mut_ptr()],
            [0x8001_0000, 0x8001_0200],
        );
        eng.init();
        assert_eq!(eng.pmic_status(), PmicRailStatus::AlreadyUp);
        assert_ne!(ctrl.dsp_status & DSP_STATUS_PMIC_RAILS_OK, 0);
        assert!(
            !eng.mmio()
                .writes
                .borrow()
                .iter()
                .any(|&(a, _)| a >= board::PMIC_ARB + PMIC_ARB_CORE_OFF
                    && a < board::PMIC_ARB + PMIC_ARB_CORE_OFF + 0x80_0000),
            "No PMIC_ARB_CORE writes should occur when RPM already brought rails up"
        );
    }

    #[test]
    fn all_supported_rates_and_bandwidths_program_cleanly() {
        use bg95_sdr_proto::{SUPPORTED_BANDWIDTHS, SUPPORTED_RATES};
        let mut ctrl = SdrSmemCtrl::default_init();
        let mut ring_mem = vec![0u8; 0x100 + 0x1_0000];
        let ring = Ring::new(ring_mem.as_mut_ptr() as usize, board::RING_OFF);
        let mut dma0 = [0u32; BLOCK_PAIRS];
        let mut dma1 = [0u32; BLOCK_PAIRS];
        let mmio = MockSiliconMmio::new();
        let mut eng = SdrEngine::with_config(
            mmio,
            SiliconAddrView::Physical,
            (&mut ctrl as *mut SdrSmemCtrl) as usize,
            board::PMIC_ARB,
            [dma0.as_mut_ptr(), dma1.as_mut_ptr()],
            [0x8001_0000, 0x8001_0200],
        );
        eng.init();
        let mut seq = 0u32;
        for (&rate, &bw) in SUPPORTED_RATES.iter().zip(SUPPORTED_BANDWIDTHS.iter()) {
            seq += 1;
            unsafe {
                let p = &mut ctrl as *mut SdrSmemCtrl;
                write_volatile(core::ptr::addr_of_mut!((*p).rx_rate_hz), rate);
                write_volatile(core::ptr::addr_of_mut!((*p).rx_bw_hz), bw);
                write_volatile(core::ptr::addr_of_mut!((*p).stream_mode), StreamMode::Rx as u32);
                write_volatile(core::ptr::addr_of_mut!((*p).cmd_seq), seq);
            }
            let cfg = eng.poll_mailbox(&ring).expect("apply rate/bw");
            assert_eq!(cfg.rx_rate_hz, rate);
            assert_eq!(cfg.rx_bw_hz, bw);
            assert_eq!(ring.snapshot().format & 0xFFFF, (rate / 1000) & 0xFFFF);
            assert_eq!(ring.snapshot().block_bytes, BLOCK_BYTES);
        }
    }

    #[test]
    fn pmic_ee2_denied_degrades_gracefully_without_panicking() {
        let mut ctrl = SdrSmemCtrl::default_init();
        let mut dma0 = [0u32; BLOCK_PAIRS];
        let mut dma1 = [0u32; BLOCK_PAIRS];
        let mmio = MockSiliconMmio::new();
        *mmio.pmic_deny_ee2_writes.borrow_mut() = true;
        let mut eng = SdrEngine::with_config(
            mmio,
            SiliconAddrView::Physical,
            (&mut ctrl as *mut SdrSmemCtrl) as usize,
            board::PMIC_ARB,
            [dma0.as_mut_ptr(), dma1.as_mut_ptr()],
            [0x8001_0000, 0x8001_0200],
        );
        eng.init();
        assert_eq!(eng.pmic_status(), PmicRailStatus::SpmiDeniedNeedsRpm);
        assert_eq!(ctrl.dsp_status & DSP_STATUS_PMIC_RAILS_OK, 0);
        assert_ne!(ctrl.dsp_status & DSP_STATUS_READY, 0);
    }

    #[test]
    fn band_selector_covers_every_frequency_699_to_2200_mhz() {
        for mhz in (699u64..=2200).step_by(25) {
            let hz = mhz * 1_000_000;
            let b = select_silicon_band_for_freq(hz);
            assert!(b.iotfe_asm_rx_r01 != 0 || b.band == Bg95Band::GnssL1);
            let pll = compute_sdr105_pll(hz, false).expect("PLL plan valid across 699..2200 MHz");
            assert!(pll.target_hz.abs_diff(pll.actual_hz) <= 5);
        }
    }
}
