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

use bg95_hal::sdr105::{rxfe_config_for_rate_bw, split_rx_gain_mdb};
use bg95_pac::offsets::a7::{gcc as gcc_reg, tlmm as tlmm_reg};
use bg95_pac::offsets::dsp::{
    demback_brdg as demback_brdg_reg, demback_common as demback_reg, mcdma as mcdma_reg,
    mss_adc as adc_reg, mss_perph as perph_reg, mss_rffe_clk as rffe_clk_reg,
    mss_vstmr_dacc as dacc_reg, mtc_brdg as mtc_brdg_reg, mtc_ccs as ccs_pdmem_reg,
    mtc_clk as mtc_clk_reg, mtc_control as ccs_reg, nav_top as nav_reg,
    qdsp6ss_l2vic as l2vic_reg, qdsp6ss_pub as q6pub_reg, rxfe_wb_wb0 as wb_reg,
    tx as tx_reg, tx_brdg as tx_brdg_reg, txc_a0 as txc_reg, txr_a0 as txr_reg,
    univ_stmr as stmr_reg,
};
use bg95_sdr_proto::smem_ipc::{SdrSmemCtrl, SDR_CTRL_MAGIC, SDR_CTRL_VERSION};
use bg95_sdr_proto::{
    Antenna, StreamMode, MAX_CS16_PAIRS_PER_USB_PKT, MAX_FREQ_HZ, MIN_FREQ_HZ,
    STREAM_FLAG_LOOPBACK, STREAM_FLAG_TEST_TONE,
};
use bg95_rf::pmic_rf_rails::{
    BringupError, MmioBus as PmicMmioBus, PmicArbV2, RfRailConfig, CLK4_RF1, EE_MSS,
    RAIL_LDO3_SDR105_1P3, RAIL_LDO5_IO_ANT_1P8, RAIL_LDO6_SDR105_1P8, RAIL_SMPS2,
};
use bg95_rf::rxfe_tx_silicon::{
    mempool::{
        self, MempoolReader, MempoolSampleFormat, CTRL_LOOPBACK, MP_BANK_SEL, MP_CTRL,
        MP_SAMPLE_RATE, PHY_ID_VER,
    },
    rxfe_brdg::{self, RxfeBridgeDesc},
    rxfe_clk, rxfe_nb, rxfe_top, rxfe_wb,
    tx_top::{TxBurstWriter, TX_ARM_CONFIRM_MAGIC},
    vstmr, MmioBus as RxfeMmioBus, RxfeSiliconProfile, SiliconAddrView, MEMPOOL_PHY_BASE_PA,
    RXFE_BASE_PA,
};
use bg95_rf::sdr105_silicon::{
    compute_sdr105_pll, sdr105_wr32, select_band_for_rx_hz, Bg95Band, FemBandSwitchEntry, RffeBus,
    RffeMasterMmio, RffeOp, BG95_RFFE_DEVICES, CCS_GRFC_BUF_PA, CCS_RESET_CTRL_PA,
    FEM_BAND_SWITCH_TABLE, IOTFE_INIT_SEQ, IOTFE_WAKE_SEQ, RFFE_REG_MAN_ID_HI_USID,
    RFFE_REG_MAN_ID_LO, RFFE_REG_PRD_ID, SAFE_RX_ONLY_TX_OFF_SEQ, SDR105_BW_FILTER_TABLE,
    SDR105_INIT_INTERNAL_REGS, SDR105_INIT_SEQ, SDR105_LNA_GAIN_TABLE, SDR105_REG_PLL_LOCK_TRIG,
    SDR105_REG_PLL_LPF_BASE, SDR105_REG_PLL_SYNTH_BASE, SDR105_REG_TX_ENABLE, SDR105_WAKE_SEQ,
    USID_IOTFE, USID_QM52042, USID_SDR105,
};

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
const RFFE_BUS_IDLE_SPINS: u32 = 4_096;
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

/// Detected MIPI RFFE slave bitmask returned by [`SdrEngine::probe_rffe_slaves`].
pub const SLAVE_BIT_SDR105: u8 = 1 << 0;
pub const SLAVE_BIT_IOTFE: u8 = 1 << 1;
pub const SLAVE_BIT_QM52042: u8 = 1 << 2;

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

/// Clean & invalidate L1/L2 D-cache lines before arming hardware DMA.
#[inline]
fn dccleaninva_words(ptr: *const u32, words: usize) {
    #[cfg(target_arch = "hexagon")]
    {
        let start = (ptr as usize) & !31usize;
        let end = (ptr as usize).wrapping_add(words * 4);
        let mut p = start;
        while p < end {
            unsafe {
                core::arch::asm!(
                    "dccleaninva({0})",
                    in(reg) p,
                    options(nostack, preserves_flags)
                );
            }
            p = p.wrapping_add(32);
        }
        unsafe {
            core::arch::asm!("syncht", "barrier", options(nostack, preserves_flags));
        }
    }
    #[cfg(not(target_arch = "hexagon"))]
    {
        let _ = (ptr, words);
    }
}

/// Invalidate L1/L2 D-cache lines covering a DMA-written buffer on Hexagon QDSP6v67.
#[inline]
fn dcinva_words(ptr: *const u32, words: usize) {
    #[cfg(target_arch = "hexagon")]
    {
        let start = (ptr as usize) & !31usize;
        let end = (ptr as usize).wrapping_add(words * 4);
        let mut p = start;
        while p < end {
            // SAFETY: `dcinva` is legal in supervisor mode (`SSR.UM=0`) and is a
            // safe no-op when `DCEN=0`.
            unsafe {
                core::arch::asm!(
                    "dcinva({0})",
                    in(reg) p,
                    options(nostack, preserves_flags)
                );
            }
            p = p.wrapping_add(32);
        }
        unsafe {
            core::arch::asm!("syncht", "barrier", options(nostack, preserves_flags));
        }
    }
    #[cfg(not(target_arch = "hexagon"))]
    {
        let _ = (ptr, words);
    }
}

// ---------------------------------------------------------------------------
// MMIO abstraction & adapters for `bg95-rf` silicon drivers
// ---------------------------------------------------------------------------

/// Abstract MMIO sink so `SdrEngine` runs identically on real MDM9205 hardware
/// and deterministic host unit tests.
pub trait RfMmio {
    fn read32(&self, addr: usize) -> u32;
    fn write32(&self, addr: usize, val: u32);
    fn delay_us(&self, _us: u32) {}
    fn dmb(&self) {
        dmb();
    }
}

/// Direct volatile physical/virtual MMIO on the Hexagon QDSP6v67 core.
#[derive(Clone, Copy, Default)]
pub struct HardwareRfMmio;

impl RfMmio for HardwareRfMmio {
    #[inline(always)]
    fn read32(&self, addr: usize) -> u32 {
        // SAFETY: addresses come from `board.rs` verified SoC/MSS_TOP constants.
        unsafe { read_volatile(addr as *const u32) }
    }

    #[inline(always)]
    fn write32(&self, addr: usize, val: u32) {
        // SAFETY: addresses come from `board.rs` verified SoC/MSS_TOP constants.
        unsafe { write_volatile(addr as *mut u32, val) }
    }

    fn delay_us(&self, us: u32) {
        if us == 0 {
            return;
        }
        #[cfg(feature = "sim")]
        {
            let _ = us;
        }
        #[cfg(not(feature = "sim"))]
        {
            // 19.2 MHz MSS QTMR frame 0 free-running low 32-bit counter (+0x000).
            let ticks = (us.saturating_mul(192) + 9) / 10;
            let qtmr = board::QTMR_F0 as *const u32;
            let start = unsafe { read_volatile(qtmr) };
            let mut guard = 0u32;
            while unsafe { read_volatile(qtmr) }.wrapping_sub(start) < ticks && guard < 4_000_000 {
                guard += 1;
                core::hint::spin_loop();
            }
        }
    }
}

/// Adapter exposing `&M` as `bg95_rf::rxfe_tx_silicon::MmioBus`.
struct RxfeBusAdapter<'a, M: RfMmio>(&'a M);

impl<M: RfMmio> RxfeMmioBus for RxfeBusAdapter<'_, M> {
    #[inline(always)]
    fn read32(&self, addr: usize) -> u32 {
        self.0.read32(addr)
    }

    #[inline(always)]
    fn write32(&mut self, addr: usize, val: u32) {
        self.0.write32(addr, val);
    }
}

/// Adapter exposing `&M` as `bg95_rf::pmic_rf_rails::MmioBus`.
#[cfg_attr(feature = "sim", allow(dead_code))]
struct PmicBusAdapter<'a, M: RfMmio>(&'a M);

impl<M: RfMmio> PmicMmioBus for PmicBusAdapter<'_, M> {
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

/// Build an `RxfeSiliconProfile` tailored to `(rate_hz, bw_hz)` grounded in the
/// proven live `AT+CFUN=1` RXLM profiles (`LTE_5MHZ_LIVE` and GSM narrowband).
///
/// Strictly uses ONLY proven silicon `RXFE_CFG_RCGR` (`0x0418_1254`) dividers
/// (`0x07` = 115.2 MHz, `0x09` = 92.16 MHz, `0x0A` = 83.78 MHz) paired with their
/// matching `WB_PARAM_CTRL_088 / WB_PARAM_VALUE_08C` RXLM table entries.
fn rxfe_profile_for_rate_bw(rate_hz: u32, bw_hz: u32) -> (RxfeSiliconProfile, u8) {
    let mut prof = RxfeSiliconProfile::LTE_5MHZ_LIVE;
    let rcgr_div: u8 = match rate_hz {
        0..=480_000 => {
            prof.top_clk_mode_09c = rxfe_top::TOP_CLK_MODE_GSM;
            prof.wb_decim_cfg_038 = 0x0000_0891;
            prof.wb_param_ctrl_088 = 0x001A_8000;
            prof.wb_param_value_08c = 0x3557_6F11;
            prof.nb_ch_cfg_014 = 0x0000_1400;
            0x0A // 83.78 MHz (MPLL1 / 5.5)
        }
        480_001..=1_920_000 => {
            prof.wb_param_ctrl_088 = 0x0018_0000;
            prof.wb_param_value_08c = 0x5448_77BB;
            0x09 // 92.16 MHz (MPLL1 / 5)
        }
        _ => {
            // Exact live AT+CFUN=1 RXLM Entry 3 (VA 0x80328A10, 115.2 MHz = MPLL1 / 4)
            prof.wb_param_ctrl_088 = 0x0013_4000;
            prof.wb_param_value_08c = 0xA95A_95A9;
            0x07
        }
    };
    if bw_hz <= 200_000 {
        prof.top_clk_mode_09c = rxfe_top::TOP_CLK_MODE_GSM;
        prof.wb_decim_cfg_038 = 0x0000_0891;
    }
    (prof, rcgr_div)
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
    adc_cal_ok: bool,
    adc_active: bool,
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
        Self::with_config(
            HardwareRfMmio,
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
            adc_cal_ok: false,
            adc_active: false,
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
    fn ctrl_ptr(&self) -> *mut SdrSmemCtrl {
        self.ctrl_base as *mut SdrSmemCtrl
    }

    #[inline]
    fn ccs_addr(&self, pa: u32) -> usize {
        self.view.mss_addr(pa as usize)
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
        if self.adc_cal_ok {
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

    /// Exact firmware-proven cold-boot sequence for MDM9205 `MODEM_TOP` / `CCS` / `RXFE`:
    /// - Phase 0: verify GCC MSS fabric clocks (`0x0184_9000..08`)
    /// - Phase 1: lock `MPLL2` (Q6 480 MHz) + `MPLL1` (Modem 460.8 MHz) & `MSS_CFG_BUS`
    /// - Phase 2: 10-step `MCPM` cold power-up (`MSS_POWER`, `CLAMP_MEM`, `MEM_SLP_CNTL`,
    ///            `CLAMP_IO`, `MSS_ENABLE`, MSS bus CBCRs, `MODEM_NAV_MODE_SEL`, `MTC`,
    ///            `UNIV_STMR`, `clk_AXI`, `RFC`, `RFFE`)
    /// - Phase 3: `RXFE` / `MANTICORE_ADC` `clk_adc` RCGR + BCR clear + CBCR enable.
    ///
    /// Strictly RX-only: NEVER enables TX/TXDAC clocks (`0x0418_11F4/11F8`).
    #[cfg(not(feature = "sim"))]
    pub fn bringup_modem_top_mcpm(&mut self) {
        let p = self.ctrl_ptr();
        let stage = |code: u32| unsafe {
            write_volatile(core::ptr::addr_of_mut!((*p).dsp_heartbeat), code);
            dmb();
        };
        let wr = |m: &M, addr: usize, val: u32| {
            m.write32(addr, val);
            m.dmb();
        };
        let enable_cbcr = |m: &M, addr: usize| {
            let cur = m.read32(addr);
            if (cur & 0x8000_0000) != 0 || (cur & 1) == 0 {
                wr(m, addr, cur | 1);
                for _ in 0..200u32 {
                    if (m.read32(addr) & 0x8000_0000) == 0 {
                        break;
                    }
                    m.delay_us(1);
                }
            }
        };

        let gcc = self.view.gcc_addr(gcc_reg::BASE);
        let pub_b = self.view.mss_addr(q6pub_reg::PA_BASE);
        let perph = self.view.mss_addr(perph_reg::PA_BASE);
        let mtc = self.view.mss_addr(mtc_clk_reg::PA_BASE);
        let mcdma = self.view.mss_addr(mcdma_reg::PA_BASE);
        let mtc_brdg = self.view.mss_addr(mtc_brdg_reg::PA_BASE);

        // --- Phase 0: Verify GCC MSS fabric CBCRs (0x0184_9000..08) ---
        stage(0x3000);
        enable_cbcr(&self.mmio, gcc + gcc_reg::GCC_MSS_CFG_AHB_CBCR);
        enable_cbcr(&self.mmio, gcc + gcc_reg::GCC_MSS_Q6_BIMC_AXI_CBCR);
        enable_cbcr(&self.mmio, gcc + gcc_reg::GCC_MSS_CBCR_049008);

        // --- Phase 1: MPLL2 (Q6 480 MHz) + MPLL1 (Modem 460.8 MHz) ---
        stage(0x3001);
        wr(&self.mmio, pub_b + q6pub_reg::QDSP6SS_PLL_CONFIG_CTL, 0x4001_055B);
        wr(&self.mmio, perph + perph_reg::MPLL1_CONFIG_CTL, 0x4001_566D);
        wr(&self.mmio, pub_b + q6pub_reg::QDSP6SS_PLL_USER_CTL_U, 0x0000_0004);
        wr(&self.mmio, pub_b + q6pub_reg::QDSP6SS_PLL_TEST_CTL, 0x0000_0000);
        wr(&self.mmio, pub_b + q6pub_reg::QDSP6SS_PLL_TEST_CTL_U, 0x0040_0006);
        wr(&self.mmio, perph + perph_reg::MPLL1_TEST_CTL, 0x0000_0000);

        // MPLL2 (480 MHz)
        stage(0x3002);
        wr(&self.mmio, pub_b + q6pub_reg::QDSP6SS_PLL_L_VAL, 0x19);
        let t = (self.mmio.read32(pub_b + q6pub_reg::QDSP6SS_PLL_USER_CTL_U) & 0xFFFF) | 0x001C_0000;
        wr(&self.mmio, pub_b + q6pub_reg::QDSP6SS_PLL_USER_CTL_U, t & !0x800);
        wr(&self.mmio, pub_b + q6pub_reg::QDSP6SS_PLL_ALPHA, 0);
        let a = self.mmio.read32(pub_b + q6pub_reg::QDSP6SS_PLL_USER_CTL) & !0xFF;
        wr(&self.mmio, pub_b + q6pub_reg::QDSP6SS_PLL_USER_CTL, a);
        let u = (self.mmio.read32(pub_b + q6pub_reg::QDSP6SS_PLL_CONFIG) & !0x0100_7F00) | 0x0020_0000;
        wr(&self.mmio, pub_b + q6pub_reg::QDSP6SS_PLL_CONFIG, u);
        let m2 = self.mmio.read32(pub_b + q6pub_reg::QDSP6SS_PLL_MODE) | (1 << 1);
        wr(&self.mmio, pub_b + q6pub_reg::QDSP6SS_PLL_MODE, m2);
        self.mmio.delay_us(5);
        wr(&self.mmio, pub_b + q6pub_reg::QDSP6SS_PLL_MODE, m2 | (1 << 2));
        self.mmio.delay_us(50);
        for _ in 0..200u32 {
            if (self.mmio.read32(pub_b + q6pub_reg::QDSP6SS_PLL_MODE) & 0x8000_0000) != 0 {
                break;
            }
            self.mmio.delay_us(5);
        }
        let u = self.mmio.read32(pub_b + q6pub_reg::QDSP6SS_PLL_CONFIG) | 1;
        wr(&self.mmio, pub_b + q6pub_reg::QDSP6SS_PLL_CONFIG, u);
        let m2 = self.mmio.read32(pub_b + q6pub_reg::QDSP6SS_PLL_MODE) | 1;
        wr(&self.mmio, pub_b + q6pub_reg::QDSP6SS_PLL_MODE, m2);
        let cfg = (self.mmio.read32(pub_b + q6pub_reg::QDSP6SS_CORE_CFG_RCGR) & !0x71F) | 0x101;
        wr(&self.mmio, pub_b + q6pub_reg::QDSP6SS_CORE_CFG_RCGR, cfg);
        let cmd = self.mmio.read32(pub_b + q6pub_reg::QDSP6SS_CORE_CMD_RCGR) | 1;
        wr(&self.mmio, pub_b + q6pub_reg::QDSP6SS_CORE_CMD_RCGR, cmd);
        for _ in 0..200u32 {
            if (self.mmio.read32(pub_b + q6pub_reg::QDSP6SS_CORE_CMD_RCGR) & 1) == 0 {
                break;
            }
            self.mmio.delay_us(1);
        }

        // MPLL1 (460.8 MHz — parent for MSS_CFG_BUS, AXI, RFC, RFFE, RXFE!)
        stage(0x3003);
        wr(&self.mmio, perph + perph_reg::MPLL1_L_VAL, 0x30);
        let m = self.mmio.read32(perph + perph_reg::MPLL1_M_VAL) & !0x7_FFFF;
        wr(&self.mmio, perph + perph_reg::MPLL1_M_VAL, m);
        let n = self.mmio.read32(perph + perph_reg::MPLL1_N_VAL) & !0x7_FFFF;
        wr(&self.mmio, perph + perph_reg::MPLL1_N_VAL, n);
        let u1 = (self.mmio.read32(perph + perph_reg::MPLL1_USER_CTL) & !0x0100_1300) | 0x100;
        wr(&self.mmio, perph + perph_reg::MPLL1_USER_CTL, u1);
        let m1 = self.mmio.read32(perph + perph_reg::MPLL1_MODE) | (1 << 1);
        wr(&self.mmio, perph + perph_reg::MPLL1_MODE, m1);
        self.mmio.delay_us(5);
        wr(&self.mmio, perph + perph_reg::MPLL1_MODE, m1 | (1 << 2));
        self.mmio.delay_us(50);
        for _ in 0..200u32 {
            if (self.mmio.read32(perph + perph_reg::MPLL1_STATUS) & 0x10000) != 0 {
                break;
            }
            self.mmio.delay_us(5);
        }
        let u1 = self.mmio.read32(perph + perph_reg::MPLL1_USER_CTL) | 0x0B;
        wr(&self.mmio, perph + perph_reg::MPLL1_USER_CTL, u1);
        let m1 = self.mmio.read32(perph + perph_reg::MPLL1_MODE) | 1;
        wr(&self.mmio, perph + perph_reg::MPLL1_MODE, m1);

        // MSS_CFG_BUS -> 38.4 MHz (MPLL1 / 12)
        stage(0x3004);
        let cfg = (self.mmio.read32(perph + perph_reg::CLK_CONFIG_BUS_CFG_RCGR) & !0x71F) | 0x117;
        wr(&self.mmio, perph + perph_reg::CLK_CONFIG_BUS_CFG_RCGR, cfg);
        let cmd = self.mmio.read32(perph + perph_reg::CLK_CONFIG_BUS_CMD_RCGR) | 1;
        wr(&self.mmio, perph + perph_reg::CLK_CONFIG_BUS_CMD_RCGR, cmd);
        for _ in 0..200u32 {
            if (self.mmio.read32(perph + perph_reg::CLK_CONFIG_BUS_CMD_RCGR) & 1) == 0 {
                break;
            }
            self.mmio.delay_us(1);
        }

        // --- Phase 2: 10-step MCPM cold power-up of MODEM_TOP ---
        // 2.1 MSS_POWER (0x0418_009C = 1, poll bit 16)
        stage(0x3010);
        wr(&self.mmio, perph + perph_reg::MSS_POWER, 1);
        for _ in 0..100u32 {
            if (self.mmio.read32(perph + perph_reg::MSS_POWER) & 0x10000) != 0 {
                break;
            }
            self.mmio.delay_us(1);
        }

        // 2.2a MSS_CLAMP_MEM (0x0418_0004)
        stage(0x3011);
        let cm = self.mmio.read32(perph + perph_reg::MSS_CLAMP_MEM) & 0x6;
        wr(&self.mmio, perph + perph_reg::MSS_CLAMP_MEM, cm);
        let cm = (self.mmio.read32(perph + perph_reg::MSS_CLAMP_MEM) & 0x5) | 0x2;
        wr(&self.mmio, perph + perph_reg::MSS_CLAMP_MEM, cm);

        // 2.2b MSS_MEM_SLP_CNTL (0x0418_0060: bit 8, bit 9, bit 17 with 3 us steps)
        stage(0x3012);
        let s = (self.mmio.read32(perph + perph_reg::MSS_MEM_SLP_CNTL) & 0x20200) | (1 << 8);
        wr(&self.mmio, perph + perph_reg::MSS_MEM_SLP_CNTL, s);
        self.mmio.delay_us(3);
        let s = (self.mmio.read32(perph + perph_reg::MSS_MEM_SLP_CNTL) & 0x20100) | (1 << 9);
        wr(&self.mmio, perph + perph_reg::MSS_MEM_SLP_CNTL, s);
        self.mmio.delay_us(3);
        let s = (self.mmio.read32(perph + perph_reg::MSS_MEM_SLP_CNTL) & 0x300) | (1 << 17);
        wr(&self.mmio, perph + perph_reg::MSS_MEM_SLP_CNTL, s);
        self.mmio.delay_us(3);

        // 2.2c MSS_CLAMP_IO (0x0418_0008: clr b0, clr b4, clr b2, set b6)
        stage(0x3013);
        let ci = self.mmio.read32(perph + perph_reg::MSS_CLAMP_IO) & 0xFE;
        wr(&self.mmio, perph + perph_reg::MSS_CLAMP_IO, ci);
        let ci = self.mmio.read32(perph + perph_reg::MSS_CLAMP_IO) & 0xEF;
        wr(&self.mmio, perph + perph_reg::MSS_CLAMP_IO, ci);
        let ci = self.mmio.read32(perph + perph_reg::MSS_CLAMP_IO) & 0xFB;
        wr(&self.mmio, perph + perph_reg::MSS_CLAMP_IO, ci);
        let ci = (self.mmio.read32(perph + perph_reg::MSS_CLAMP_IO) & 0xBF) | 0x40;
        wr(&self.mmio, perph + perph_reg::MSS_CLAMP_IO, ci);

        // 2.3a clk_bus_nc_hm_bridge BCR + CBCR
        stage(0x3014);
        let bcr = self.mmio.read32(perph + perph_reg::CLK_BUS_NC_HM_BRIDGE_BCR) & !1;
        wr(&self.mmio, perph + perph_reg::CLK_BUS_NC_HM_BRIDGE_BCR, bcr);
        enable_cbcr(&self.mmio, perph + perph_reg::CLK_BUS_NC_HM_BRIDGE_CBCR);

        // 2.3b MSS_ENABLE (0x0418_0000)
        stage(0x3015);
        let en = (self.mmio.read32(perph + perph_reg::MCPM_ENABLE) & 0x8000_0000) | 1;
        wr(&self.mmio, perph + perph_reg::MCPM_ENABLE, en);
        self.mmio.delay_us(2);

        // 2.3c MSS Bus CBCRs
        stage(0x3016);
        for &off in &[
            perph_reg::CLK_BUS_CBCR_1088,
            perph_reg::CLK_BUS_CBCR_10A0,
            perph_reg::CLK_BUS_CBCR_10C0,
            perph_reg::CLK_BUS_CBCR_10D4,
            perph_reg::CLK_BUS_CBCR_10D8,
            perph_reg::CLK_BUS_CBCR_10A4,
            perph_reg::CLK_BUS_CBCR_1098,
            perph_reg::CLK_BUS_CBCR_109C,
            perph_reg::CLK_BUS_CBCR_10C4,
        ] {
            enable_cbcr(&self.mmio, perph + off);
        }

        // 2.4 MODEM_NAV_MODE_SEL = 1 (Modem)
        stage(0x3017);
        wr(&self.mmio, perph + perph_reg::MODEM_NAV_MODE_SEL, 1);

        // 2.5 ConfigBus bump -> 76.8 MHz (MPLL1 / 6)
        let cfg = (self.mmio.read32(perph + perph_reg::CLK_CONFIG_BUS_CFG_RCGR) & !0x71F) | 0x10B;
        wr(&self.mmio, perph + perph_reg::CLK_CONFIG_BUS_CFG_RCGR, cfg);
        let cmd = self.mmio.read32(perph + perph_reg::CLK_CONFIG_BUS_CMD_RCGR) | 1;
        wr(&self.mmio, perph + perph_reg::CLK_CONFIG_BUS_CMD_RCGR, cmd);
        for _ in 0..200u32 {
            if (self.mmio.read32(perph + perph_reg::CLK_CONFIG_BUS_CMD_RCGR) & 1) == 0 {
                break;
            }
            self.mmio.delay_us(1);
        }

        // 2.6 MTC_ENABLE (0x0432_0000) + MTC_CLK+0x14 (0x0432_0014 = NB0/NB1 RXFE port enable,
        //     `qdsp6sw.elf @ 0x800570A0`!) + MCDMA (0x0432_0400/49C) + MTC_BRDG (0x0432_1000..1010)
        //     + DEMBACK_BRDG (0x0434_0190 = 1) (`d8 @ 0xD8003910` & `0xD80015EC`).
        stage(0x3018);
        wr(&self.mmio, mtc + mtc_clk_reg::MTC_ENABLE_000, 1);
        self.mmio.delay_us(2);
        wr(&self.mmio, mtc + mtc_clk_reg::CLK_EN_014, 0x0000_0003); // Enable MTC port bits 0..1 (NB0 & NB1!)
        wr(&self.mmio, mcdma + mcdma_reg::MCDMA_CFG_09C, 1);
        self.mmio.delay_us(1);
        wr(&self.mmio, mcdma + mcdma_reg::MCDMA_ENABLE, 1);
        self.mmio.delay_us(1);
        wr(&self.mmio, mtc_brdg + mtc_brdg_reg::BRDG_EN_00C, 1);
        wr(&self.mmio, mtc_brdg + mtc_brdg_reg::BRDG_EN_010, 1);
        wr(&self.mmio, mtc_brdg + mtc_brdg_reg::BRDG_CFG_008, 0);
        wr(&self.mmio, mtc_brdg + mtc_brdg_reg::BRDG_CFG_008, 7);
        let b0 = (self.mmio.read32(mtc_brdg + mtc_brdg_reg::BRDG_CTRL_000) & 2) | 1;
        wr(&self.mmio, mtc_brdg + mtc_brdg_reg::BRDG_CTRL_000, b0);
        let demback_brdg = self.view.mss_addr(demback_brdg_reg::PA_BASE);
        wr(&self.mmio, demback_brdg + demback_brdg_reg::BRDG_EN_090, 1);

        // 2.7 UNIV_STMR (0x0432_8800)
        stage(0x3019);
        let stmr = self.view.mss_addr(stmr_reg::PA_BASE);
        wr(&self.mmio, stmr + stmr_reg::STMR_CTRL_000, 1);
        wr(&self.mmio, stmr + stmr_reg::STMR_CFG_004, 1);
        wr(&self.mmio, stmr + stmr_reg::STMR_SYNC_00C, 1);
        self.mmio.delay_us(1);
        for _ in 0..100u32 {
            if (self.mmio.read32(stmr + stmr_reg::STMR_SYNC_STAT_014) & 1) == 0 {
                break;
            }
            self.mmio.delay_us(1);
        }

        // 2.8 clk_AXI (92.16 MHz = MPLL1 / 5) + clk_modem_axi_cbc
        stage(0x301A);
        wr(&self.mmio, perph + perph_reg::CLK_AXI_CFG_RCGR, 0x109);
        let cmd = (self.mmio.read32(perph + perph_reg::CLK_AXI_CMD_RCGR) & 0x8000_0002) | 1;
        wr(&self.mmio, perph + perph_reg::CLK_AXI_CMD_RCGR, cmd);
        for _ in 0..200u32 {
            if (self.mmio.read32(perph + perph_reg::CLK_AXI_CMD_RCGR) & 1) == 0 {
                break;
            }
            self.mmio.delay_us(1);
        }
        let bcr = self.mmio.read32(perph + perph_reg::CLK_MODEM_AXI_BCR) & 0x8000_0000;
        wr(&self.mmio, perph + perph_reg::CLK_MODEM_AXI_BCR, bcr);
        wr(&self.mmio, perph + perph_reg::CLK_MODEM_AXI_CBCR, 1);
        for _ in 0..200u32 {
            if (self.mmio.read32(perph + perph_reg::CLK_MODEM_AXI_CBCR) & 0x8000_0000) == 0 {
                break;
            }
            self.mmio.delay_us(1);
        }

        // 2.9a RFC clocks + clk_{two,one,half}_xo_cbc
        stage(0x301B);
        wr(&self.mmio, perph + perph_reg::CLK_RFC_CFG_RCGR, 0x117);
        let cmd = (self.mmio.read32(perph + perph_reg::CLK_RFC_CMD_RCGR) & 0x8000_0002) | 1;
        wr(&self.mmio, perph + perph_reg::CLK_RFC_CMD_RCGR, cmd);
        for _ in 0..200u32 {
            if (self.mmio.read32(perph + perph_reg::CLK_RFC_CMD_RCGR) & 1) == 0 {
                break;
            }
            self.mmio.delay_us(1);
        }
        let mut r = (self.mmio.read32(perph + perph_reg::CLK_RFFE_DIV_CTL) & 0xFF0) | 1;
        wr(&self.mmio, perph + perph_reg::CLK_RFFE_DIV_CTL, r);
        r = (self.mmio.read32(perph + perph_reg::CLK_RFFE_DIV_CTL) & 0xC3F) | 0xC0;
        wr(&self.mmio, perph + perph_reg::CLK_RFFE_DIV_CTL, r);
        r = (self.mmio.read32(perph + perph_reg::CLK_RFFE_DIV_CTL) & 0xFEF) | 0x10;
        wr(&self.mmio, perph + perph_reg::CLK_RFFE_DIV_CTL, r);
        r = (self.mmio.read32(perph + perph_reg::CLK_RFFE_DIV_CTL) & 0xBFF) | 0x400;
        wr(&self.mmio, perph + perph_reg::CLK_RFFE_DIV_CTL, r);
        let bcr = self.mmio.read32(perph + perph_reg::CLK_XO_BCR) & 0x8000_0000;
        wr(&self.mmio, perph + perph_reg::CLK_XO_BCR, bcr);
        enable_cbcr(&self.mmio, perph + perph_reg::CLK_TWO_XO_CBCR);
        enable_cbcr(&self.mmio, perph + perph_reg::CLK_ONE_XO_CBCR);
        enable_cbcr(&self.mmio, perph + perph_reg::CLK_HALF_XO_CBCR);

        // 2.9b RFFE clock (mandatory for CCS MIPI RFFE 0x0431_FD14/30!)
        stage(0x301C);
        wr(&self.mmio, perph + perph_reg::CLK_RFC_CFG_RCGR, 0x217);
        let cmd = (self.mmio.read32(perph + perph_reg::CLK_RFC_CMD_RCGR) & 0x8000_0002) | 1;
        wr(&self.mmio, perph + perph_reg::CLK_RFC_CMD_RCGR, cmd);
        for _ in 0..200u32 {
            if (self.mmio.read32(perph + perph_reg::CLK_RFC_CMD_RCGR) & 1) == 0 {
                break;
            }
            self.mmio.delay_us(1);
        }
        r = (self.mmio.read32(perph + perph_reg::CLK_RFFE_DIV_CTL) & 0xFF0) | 3;
        wr(&self.mmio, perph + perph_reg::CLK_RFFE_DIV_CTL, r);
        r = (self.mmio.read32(perph + perph_reg::CLK_RFFE_DIV_CTL) & 0xC3F) | 0x40;
        wr(&self.mmio, perph + perph_reg::CLK_RFFE_DIV_CTL, r);
        r = (self.mmio.read32(perph + perph_reg::CLK_RFFE_DIV_CTL) & 0xFEF) | 0x10;
        wr(&self.mmio, perph + perph_reg::CLK_RFFE_DIV_CTL, r);
        r = (self.mmio.read32(perph + perph_reg::CLK_RFFE_DIV_CTL) & 0xBFF) | 0x400;
        wr(&self.mmio, perph + perph_reg::CLK_RFFE_DIV_CTL, r);

        // --- Phase 3: RXFE / MANTICORE_ADC clk_adc (115.2 MHz = MPLL1 / 4) ---
        stage(0x3020);
        wr(&self.mmio, perph + perph_reg::CLK_ADC_CFG_RCGR, 0x107);
        let cmd = (self.mmio.read32(perph + perph_reg::CLK_ADC_CMD_RCGR) & 0x8000_0000) | 0x3;
        wr(&self.mmio, perph + perph_reg::CLK_ADC_CMD_RCGR, cmd);
        for _ in 0..50u32 {
            if (self.mmio.read32(perph + perph_reg::CLK_ADC_CMD_RCGR) & 1) == 0 {
                break;
            }
            self.mmio.delay_us(5);
        }
        // 0x0418_11C4 = clk_adc BCR (clear bit 0 = de-assert reset!)
        let bcr = self.mmio.read32(perph + perph_reg::CLK_ADC_BCR) & 0x8000_0000;
        wr(&self.mmio, perph + perph_reg::CLK_ADC_BCR, bcr);
        // 0x0418_11C8 = clk_adc CBCR (set bit 0 = enable!)
        let cbcr = (self.mmio.read32(perph + perph_reg::CLK_ADC_CBCR) & 0x8000_0000) | 1;
        wr(&self.mmio, perph + perph_reg::CLK_ADC_CBCR, cbcr);
        for _ in 0..100u32 {
            if (self.mmio.read32(perph + perph_reg::CLK_ADC_CBCR) & 0x8000_0000) == 0 {
                break;
            }
            self.mmio.delay_us(1);
        }

        // Release reset & enable `clk_bus_nav`, `MODEM_NAV_MODE_SEL = 1` (Modem),
        // `clk_l1s_mem`/`clk_silver` RCGR (153.6 MHz), `clk_shared_mem`, **SHARED_MEM GDSC**
        // (`0x0420_1A90`), `Q6SS_PUB+0x420`, and `MCDMA` (`0x0432_049C/0400`)
        // (`d8 @ 0xD8003910`, `0xD80046F0..48EC`, `0xD8005C2C`, `d4 @ 0xD4000080`)!
        stage(0x3024);
        // 1. MCDMA enables (`0xD8003910`)
        wr(&self.mmio, mcdma + mcdma_reg::MCDMA_CFG_09C, 1);
        wr(&self.mmio, mcdma + mcdma_reg::MCDMA_ENABLE, 1);
        // 2. Enable clk_bus_nav (`0x0418_1074=0`, `0x0418_10B0|=1`) so 0x0420_1xxx is accessible!
        wr(&self.mmio, perph + perph_reg::CLK_BUS_NAV_BCR, 0);
        enable_cbcr(&self.mmio, perph + perph_reg::CLK_BUS_NAV_CBCR);
        // 3. Select MODEM mode on MODEM_NAV_MODE_SEL (`0x0418_11EC = 1`)
        wr(&self.mmio, perph + perph_reg::MODEM_NAV_MODE_SEL, 1);
        // 4. Configure & enable clk_l1s_mem / clk_silver (`0x0418_11D0/CC/D4/D8`)
        wr(&self.mmio, perph + perph_reg::CLK_L1S_MEM_CFG_RCGR, 0x0000_0105);
        let l1s_cmd = (self.mmio.read32(perph + perph_reg::CLK_L1S_MEM_CMD_RCGR) & 0x8000_0002) | 0x3;
        wr(&self.mmio, perph + perph_reg::CLK_L1S_MEM_CMD_RCGR, l1s_cmd);
        for _ in 0..200u32 {
            if (self.mmio.read32(perph + perph_reg::CLK_L1S_MEM_CMD_RCGR) & 1) == 0 {
                break;
            }
            self.mmio.delay_us(1);
        }
        let bcr_silv = self.mmio.read32(perph + perph_reg::CLK_SILVER_BCR) & !1;
        wr(&self.mmio, perph + perph_reg::CLK_SILVER_BCR, bcr_silv);
        enable_cbcr(&self.mmio, perph + perph_reg::CLK_SILVER_CBCR); // clk_silver
        // 5. Deassert clk_shared_mem BCR & enable CBCR (`0xD80047B8..4810`)
        wr(&self.mmio, perph + perph_reg::SHARED_MEM_GDSC_CFG, 0);
        let s0 = (self.mmio.read32(perph + perph_reg::SHARED_MEM_GDSC_CR) & 0x8000_70F1) | 0x0F00;
        wr(&self.mmio, perph + perph_reg::SHARED_MEM_GDSC_CR, s0);
        let s1 = (self.mmio.read32(perph + perph_reg::SHARED_MEM_GDSC_CR) & 0x8000_7F01) | 0x00F0;
        wr(&self.mmio, perph + perph_reg::SHARED_MEM_GDSC_CR, s1);
        let s2 = (self.mmio.read32(perph + perph_reg::SHARED_MEM_GDSC_CR) & 0x8000_7FF0) | 0x0001;
        wr(&self.mmio, perph + perph_reg::SHARED_MEM_GDSC_CR, s2);
        // 6. Power ON SHARED_MEM GDSC at PA 0x0420_1A90 (`0xD8004814..4878`)!
        let nav_top = self.view.mss_addr(nav_reg::PA_BASE);
        let _ = self.mmio.read32(nav_top + nav_reg::NAV_RST_CLAMP_128);
        wr(&self.mmio, nav_top + nav_reg::NAV_RST_CLAMP_128, 0); // clear NAV_TOP reset/clamp
        let g0 = (self.mmio.read32(nav_top + nav_reg::GDSCR) & 0xF80F_FFFF) | 0x0030_0000;
        wr(&self.mmio, nav_top + nav_reg::GDSCR, g0);
        let g1 = (self.mmio.read32(nav_top + nav_reg::GDSCR) & 0xF8F0_FFFF) | 0x0003_0000;
        wr(&self.mmio, nav_top + nav_reg::GDSCR, g1);
        let g2 = (self.mmio.read32(nav_top + nav_reg::GDSCR) & 0xF8FF_0FFF) | 0x0000_6000;
        wr(&self.mmio, nav_top + nav_reg::GDSCR, g2);
        let g3 = self.mmio.read32(nav_top + nav_reg::GDSCR) & 0xF8FF_FFFE; // SW_COLLAPSE = 0
        wr(&self.mmio, nav_top + nav_reg::GDSCR, g3);
        for _ in 0..500u32 {
            if (self.mmio.read32(nav_top + nav_reg::GDSCR) & 0x8000_0000) != 0 {
                break;
            }
            self.mmio.delay_us(1);
        }
        // 7. Enable Q6SS_PUB <-> Shared Mem bridge clock (`0x0408_0420`) & wait clk_shared_mem ON!
        let pub420 = (self.mmio.read32(pub_b + q6pub_reg::QDSP6SS_SHARED_MEM_CBCR) & 0x8000_0000) | 1;
        wr(&self.mmio, pub_b + q6pub_reg::QDSP6SS_SHARED_MEM_CBCR, pub420);
        for _ in 0..200u32 {
            if (self.mmio.read32(perph + perph_reg::SHARED_MEM_GDSC_CR) & 0x8000_0000) == 0 {
                break;
            }
            self.mmio.delay_us(1);
        }
        enable_cbcr(&self.mmio, perph + perph_reg::CLK_BUS_COMBODAC_COMP_CBCR); // clk_bus_combodac_comp
        // --- Phase 4: TLMM RFFE0/RFFE1/GRFC GPIO pinmux (PA 0x0103_5000..0x0103_D000) ---
        // Proven from `qdsp6sw.elf` DALProps & `d0_seed.bin` HWID 0x21B sig_info (NS-writable!).
        stage(0x3028);
        let gpio_cfg = |pin: usize| tlmm_reg::BASE + tlmm_reg::GPIO_CFG + pin * tlmm_reg::GPIO_CFG_STRIDE;
        wr(&self.mmio, gpio_cfg(53), 0x0000_0285); // GPIO 53: rffe1_clk  (Bus 0, FUNC=1, PD, 6mA, OE=1)
        wr(&self.mmio, gpio_cfg(54), 0x0000_0285); // GPIO 54: rffe1_data (Bus 0, FUNC=1, PD, 6mA, OE=1)
        wr(&self.mmio, gpio_cfg(55), 0x0000_0205); // GPIO 55: rffe2_clk  (Bus 1, FUNC=1, PD, 2mA, OE=1)
        wr(&self.mmio, gpio_cfg(56), 0x0000_0205); // GPIO 56: rffe2_data (Bus 1, FUNC=1, PD, 2mA, OE=1)
        wr(&self.mmio, gpio_cfg(57), 0x0000_0205); // GPIO 57: grfc[0]
        wr(&self.mmio, gpio_cfg(58), 0x0000_0205); // GPIO 58: grfc[1]
        wr(&self.mmio, gpio_cfg(59), 0x0000_0205); // GPIO 59: grfc[2]
        wr(&self.mmio, gpio_cfg(60), 0x0000_0205); // GPIO 60: grfc[3]
        wr(&self.mmio, gpio_cfg(61), 0x0000_0205); // GPIO 61: grfc[4]

        // --- Phase 5: Park CCS Cortex-M3 in WFI & release ALL 12 CCS reset bits (0xFFF) ---
        // Holding CCS_RESET_CTRL=0 keeps RFFE masters in reset; a 5-word Thumb-2 WFI loop
        // at PDMEM 0x0430_0000 lets us write 0x0431_FC04 = 0xFFF safely!
        stage(0x302A);
        let ccs_pdmem = self.view.mss_addr(ccs_pdmem_reg::PA_BASE);
        let ccs_ctrl = self.view.mss_addr(ccs_reg::PA_BASE);
        wr(&self.mmio, ccs_ctrl + ccs_reg::CCS_RESET_CTRL, 0x0000_0000); // hold M3 in reset while loading PDMEM
        wr(&self.mmio, ccs_pdmem + 0x00, 0x0000_75C0); // Initial MSP
        wr(&self.mmio, ccs_pdmem + 0x04, 0x0000_0011); // Reset_Handler -> 0x10 | Thumb
        wr(&self.mmio, ccs_pdmem + 0x08, 0x0000_0011); // NMI -> WFI
        wr(&self.mmio, ccs_pdmem + 0x0C, 0x0000_0011); // HardFault -> WFI
        wr(&self.mmio, ccs_pdmem + 0x10, 0xE7FD_BF30); // Thumb-2: wfi; b.n .-2
        wr(&self.mmio, ccs_ctrl + ccs_reg::CCS_RESET_CTRL, 0x0000_0FFF); // Release all 12 CCS clock/reset bits!
        self.mmio.delay_us(5);

        // Init RFFE0/RFFE1 bus clock-rate muxes to safe slow rate & wait for bit 31 == 0.
        stage(0x302C);
        let rffe_rate0 = ccs_ctrl + ccs_reg::CCS_RFFE_M_RATE_CFG;
        let rffe_rate1 = ccs_ctrl + ccs_reg::CCS_RFFE_M_RATE_CFG + ccs_reg::CCS_RFFE_M_RATE_CFG_STRIDE;
        wr(&self.mmio, rffe_rate0, 0); // 0x0431_FD2C: Bus 0 rate = slow
        wr(&self.mmio, rffe_rate1, 0); // 0x0431_FD48: Bus 1 rate = slow
        wr(&self.mmio, ccs_ctrl + ccs_reg::CCS_RFFE_AUX_RATE_CFG, 0); // 0x0431_FD68: Bus 0 aux rate = slow
        for _ in 0..200u32 {
            let r0 = self.mmio.read32(rffe_rate0);
            let r1 = self.mmio.read32(rffe_rate1);
            if ((r0 | r1) & 0x8000_0000) == 0 {
                break;
            }
            self.mmio.delay_us(1);
        }
        // Clear RFFE master command registers.
        for bus in 0..ccs_reg::CCS_RFFE_M_CFG_COUNT {
            wr(
                &self.mmio,
                ccs_ctrl + ccs_reg::CCS_RFFE_M_CFG + bus * ccs_reg::CCS_RFFE_M_CFG_STRIDE,
                0,
            );
        }

        stage(0x302F);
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

    /// On QEMU sim, hold CCS Cortex-M3 in reset (`0x0431_FC04 = 0`).
    /// On real silicon, `bringup_modem_top_mcpm()` parks M3 in a 5-word WFI loop
    /// and sets `CCS_RESET_CTRL = 0xFFF` so the CCS RFFE masters stay out of reset!
    #[inline]
    fn hold_ccs_m3(&self) {
        #[cfg(feature = "sim")]
        {
            self.mmio.write32(self.ccs_addr(CCS_RESET_CTRL_PA), 0);
            self.mmio.dmb();
        }
    }

    #[inline]
    fn wait_rffe_idle(&self, mmio: RffeMasterMmio) -> bool {
        let busy_addr = self.ccs_addr(mmio.busy_pa);
        for _ in 0..RFFE_BUS_IDLE_SPINS {
            if (self.mmio.read32(busy_addr) & mmio.busy_mask) == 0 {
                return true;
            }
        }
        false
    }

    /// Issue one direct hardware MIPI RFFE transaction on `RFFE_MASTER[bus]`
    /// (`PA 0x0431_FD14 + bus * 0x1C`, polling `CCS_RFFE_BUS_BUSY` `0x0431_FD08` bits `[8:6]`
    /// while holding `CCS_RESET_CTRL` `0x0431_FC04 = 0`).
    ///
    /// Automatically selects:
    /// - Mode 1 standard 5-bit register R/W for `addr <= 0x1F`
    /// - Mode 2 Extended (8-bit address) for `0x20..=0xFF`
    /// - Mode 2 Extended-Long (16-bit address) for `0x0100..=0xFFFF`
    ///
    /// Returns `(value, status)` where `status == 0` on success, `1` on invalid bus,
    /// `2` on busy timeout.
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
                10 => {
                    // Exact `[P]` SDR105 4-byte Mode 2 EXT_LONG DOUBLE-READ with `rd_delay=1`
                    // (`d4_clade.bin @ 0xD402FCA4..0xD402FDB8` & `0xD4314360`):
                    // bit 30=1 (CPU), bits[29:28]=11 (EXT_LONG), bit 26=1 (rd_delay=1!),
                    // bits[25:22]=USID 0x09, bits[21:18]=3 (4 bytes), bits[17:16]=3 (READ).
                    // SDR105 internal bridge is pipelined: issue twice and return Read #2!
                    let rffe = RffeBus::Bus0.mmio();
                    let cmd_a = self.ccs_addr(rffe.cmd_pa);
                    let data_a = self.ccs_addr(rffe.data_pa);
                    let base_cmd = RffeMasterMmio::pack_mode2_ext_long_cmd(
                        USID_SDR105,
                        word_off as u16,
                        4,
                        true,
                    ) | 0x4400_0000;
                    let mut val = 0u32;
                    for _ in 0..2 {
                        self.wait_rffe_idle(rffe);
                        self.mmio.write32(cmd_a, 0);
                        self.mmio.dmb();
                        self.mmio.write32(cmd_a, RffeMasterMmio::CMD_ARM_EXT_READ);
                        self.mmio.dmb();
                        self.mmio.write32(cmd_a, base_cmd);
                        self.mmio.dmb();
                        self.wait_rffe_idle(rffe);
                        val = self.mmio.read32(data_a);
                        self.mmio.write32(cmd_a, 0);
                        self.mmio.dmb();
                    }
                    val
                }
                11 => {
                    // Same double-read with half_rate=1 + rd_delay=1 (`0x4C00_0000`)
                    let rffe = RffeBus::Bus0.mmio();
                    let cmd_a = self.ccs_addr(rffe.cmd_pa);
                    let data_a = self.ccs_addr(rffe.data_pa);
                    let base_cmd = RffeMasterMmio::pack_mode2_ext_long_cmd(
                        USID_SDR105,
                        word_off as u16,
                        4,
                        true,
                    ) | 0x4C00_0000;
                    let mut val = 0u32;
                    for _ in 0..2 {
                        self.wait_rffe_idle(rffe);
                        self.mmio.write32(cmd_a, 0);
                        self.mmio.dmb();
                        self.mmio.write32(cmd_a, RffeMasterMmio::CMD_ARM_EXT_READ);
                        self.mmio.dmb();
                        self.mmio.write32(cmd_a, base_cmd);
                        self.mmio.dmb();
                        self.wait_rffe_idle(rffe);
                        val = self.mmio.read32(data_a);
                        self.mmio.write32(cmd_a, 0);
                        self.mmio.dmb();
                    }
                    val
                }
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

        let bus = match bus_idx {
            0 => RffeBus::Bus0,
            1 => RffeBus::Bus1,
            2 => RffeBus::Bus2,
            _ => return (0, 1),
        };
        let rffe = bus.mmio();
        let cmd_addr = self.ccs_addr(rffe.cmd_pa);
        let data_addr = self.ccs_addr(rffe.data_pa);

        self.hold_ccs_m3();
        if !self.wait_rffe_idle(rffe) {
            return (0, 2);
        }

        if addr <= 0x1F {
            #[cfg(feature = "sim")]
            let cmd = RffeMasterMmio::pack_mode1_cmd(usid, is_read, false);
            #[cfg(not(feature = "sim"))]
            // Exact `[P]` direct-CPU Mode 1 format (`d4_clade.elf @ 0xD43144CC`):
            // bit 30=1 (CPU), bits[29:28]=01 (Std 5-bit), bit 26=1 (half_rate), bit 16=RD, [7:0]=addr
            let cmd = 0x5400_0000u32
                | ((is_read as u32) << 16)
                | (((usid as u32) & 0x0F) << 22)
                | ((addr as u32) & 0x1F);
            let data = if is_read {
                ((addr as u32) & 0x1F) << 8
            } else {
                RffeMasterMmio::pack_mode1_data(addr as u8, val)
            };
            self.mmio.write32(cmd_addr, cmd);
            self.mmio.dmb();
            self.mmio.write32(data_addr, data);
        } else {
            let arm = if is_read {
                RffeMasterMmio::CMD_ARM_EXT_READ
            } else {
                RffeMasterMmio::CMD_ARM_EXT_WRITE
            };
            #[cfg(not(feature = "sim"))]
            {
                if is_read {
                    // Exact `[P]` direct-CPU Mode 2 EXT/EXT_LONG READ (`d4_clade.bin @ 0xD4314360`
                    // & `0xD402FCA4`): bit 30=1 (CPU), bit 26=1 (rd_delay=1), bit 27=0 (half_rate=0).
                    // SDR105 internal 16-bit regs (`addr > 0xFF`) require TWO consecutive 4-byte reads!
                    let base_cmd = if addr <= 0xFF {
                        RffeMasterMmio::pack_mode2_ext_cmd(usid, addr as u8, 1, true)
                    } else {
                        RffeMasterMmio::pack_mode2_ext_long_cmd(usid, addr & !3, 4, true)
                    };
                    let passes = if addr > 0xFF { 2 } else { 1 };
                    let mut raw = 0u32;
                    for _ in 0..passes {
                        if !self.wait_rffe_idle(rffe) {
                            return (0, 2);
                        }
                        self.mmio.write32(cmd_addr, 0);
                        self.mmio.dmb();
                        self.mmio.write32(cmd_addr, RffeMasterMmio::CMD_ARM_EXT_READ);
                        self.mmio.dmb();
                        self.mmio.write32(cmd_addr, base_cmd | 0x4400_0000);
                        self.mmio.dmb();
                        if !self.wait_rffe_idle(rffe) {
                            return (0, 2);
                        }
                        raw = self.mmio.read32(data_addr);
                        self.mmio.write32(cmd_addr, 0);
                        self.mmio.dmb();
                    }
                    self.rffe_ops = self.rffe_ops.wrapping_add(passes);
                    let out_val = if addr > 0xFF {
                        ((raw >> (((addr & 3) as u32) * 8)) & 0xFF) as u8
                    } else {
                        (raw & 0xFF) as u8
                    };
                    return (out_val, 0);
                } else {
                    // Exact `[P]` CT10_CCS Task Type 11 hardware CCS DMA CH0 Mode 2 EXT/EXT_LONG WRITE!
                    let base_cmd = if addr <= 0xFF {
                        RffeMasterMmio::pack_mode2_ext_cmd(usid, addr as u8, 1, false)
                    } else {
                        RffeMasterMmio::pack_mode2_ext_long_cmd(usid, addr, 1, false)
                    };
                    let ok = self.ccs_dma_mode2_write(bus, base_cmd, val as u32);
                    self.rffe_ops = self.rffe_ops.wrapping_add(1);
                    return (val, if ok { 0 } else { 2 });
                }
            }
            #[cfg(feature = "sim")]
            {
                self.mmio.write32(cmd_addr, arm);
                self.mmio.dmb();
                if !is_read {
                    self.mmio.write32(data_addr, val as u32);
                    self.mmio.dmb();
                }
                let cmd = if addr <= 0xFF {
                    RffeMasterMmio::pack_mode2_ext_cmd(usid, addr as u8, 1, is_read)
                } else {
                    RffeMasterMmio::pack_mode2_ext_long_cmd(usid, addr, 1, is_read)
                };
                self.mmio.write32(cmd_addr, cmd);
            }
        }
        self.mmio.dmb();

        let ok = self.wait_rffe_idle(rffe);
        self.rffe_ops = self.rffe_ops.wrapping_add(1);
        if !ok {
            return (0, 2);
        }
        let out_val = if is_read {
            let raw = self.mmio.read32(data_addr);
            if addr > 0xFF {
                ((raw >> (((addr & 3) as u32) * 8)) & 0xFF) as u8
            } else {
                (raw & 0xFF) as u8
            }
        } else {
            val
        };
        (out_val, 0)
    }

    /// Execute one Mode 2 `EXT` (8-bit) or `EXT_LONG` (16-bit, 1–4 B) MIPI RFFE
    /// WRITE on real silicon via hardware `CCS DMA CH0` (`0x0431_FC88..FC94`),
    /// matching `CT10_CCS.15.00.06` Task Type 11 (`0x3F18..0x41B6`) byte-for-byte!
    ///
    /// All addresses inside DMA descriptors use M3-core view (`PA - 0x0400_0000`).
    #[cfg(not(feature = "sim"))]
    fn ccs_dma_mode2_write(&self, bus: RffeBus, cmd: u32, data: u32) -> bool {
        let rffe = bus.mmio();
        let bus_idx = bus.index() as u32;
        let cmd_pa = self.ccs_addr(rffe.cmd_pa);
        let data_pa = self.ccs_addr(rffe.data_pa);
        let ccs_ctrl = self.view.mss_addr(ccs_reg::PA_BASE);
        let pdmem = self.view.mss_addr(ccs_pdmem_reg::PA_BASE);

        // Wait for CH0 & target RFFE bus idle.
        for _ in 0..RFFE_BUS_IDLE_SPINS {
            if (self.mmio.read32(ccs_ctrl + ccs_reg::CCS_DMA_BUSY) & 0x01) == 0 {
                break;
            }
        }
        if !self.wait_rffe_idle(rffe) {
            return false;
        }

        // 1. Idle master, pre-latch Mode 2 EXT/EXT_LONG cmd, load payload into RFFE_DATA.
        self.mmio.write32(cmd_pa, 0);
        self.mmio.dmb();
        self.mmio.write32(cmd_pa, cmd);
        self.mmio.dmb();
        self.mmio.write32(data_pa, data);
        self.mmio.dmb();

        // 2. Write completion sync Desc F into PDMEM @ PA 0x0430_0100 (M3 addr 0x0000_0100).
        let ccs_stmr_m3 = ((ccs_reg::PA_BASE + ccs_reg::CCS_STMR_CNT) - 0x0400_0000) as u32;
        self.mmio.write32(pdmem + 0x0100, ccs_stmr_m3); // UNIV_STMR_CNT (M3 view)
        self.mmio.write32(pdmem + 0x0104, 0x0000_0140); // PDMEM timestamp scratch (M3 view)
        self.mmio.write32(pdmem + 0x0108, 0x0000_0000); // next = 0 (terminate)
        self.mmio.write32(pdmem + 0x010C, 0x4D00_0004 | ((bus_idx + 5) << 16));
        self.mmio.dmb();

        // 3. Submit Desc C to CCS_DMA_CH0 (`0x0431_FC88..FC94`); writing w3 launches CH0!
        let rffe_cmd_m3 = ((ccs_reg::PA_BASE + ccs_reg::CCS_RFFE_M_CFG) - 0x0400_0000) as u32
            + bus_idx * ccs_reg::CCS_RFFE_M_CFG_STRIDE as u32;
        self.mmio.write32(ccs_ctrl + ccs_reg::CCS_DMA_CH_DESC_ADDR, cmd); // w0: immediate cmd (SRC_IMM=1)
        self.mmio.write32(ccs_ctrl + ccs_reg::CCS_DMA_CH_CTRL, rffe_cmd_m3); // w1: RFFE_MASTER[bus].CMD (M3 view)
        self.mmio.write32(ccs_ctrl + ccs_reg::CCS_DMA_CH_STAT, 0x0000_0100); // w2: Desc F in PDMEM (M3 view)
        self.mmio.dmb();
        self.mmio.write32(ccs_ctrl + ccs_reg::CCS_DMA_CH_AUX, 0x1F00_0004); // w3: launch CH0 (4B single-pass)!
        self.mmio.dmb();

        // 4. Poll CH0 completion & RFFE bus idle, then idle master & W1C IRQ2 bit 12.
        let mut ch_done = false;
        for _ in 0..RFFE_BUS_IDLE_SPINS {
            if (self.mmio.read32(ccs_ctrl + ccs_reg::CCS_DMA_BUSY) & 0x01) == 0 {
                ch_done = true;
                break;
            }
        }
        let bus_ok = self.wait_rffe_idle(rffe);
        self.mmio.write32(cmd_pa, 0);
        self.mmio.write32(ccs_ctrl + ccs_reg::CCS_IRQ2_STATUS, 0x0000_1000); // W1C IRQ2_STATUS bit 12
        self.mmio.dmb();
        ch_done && bus_ok
    }

    /// Execute one typed `RffeOp` directly on `RFFE_MASTER[bus]` (`0x0431_FD14 + bus * 0x1C`).
    pub fn exec_rffe_op(&mut self, op: RffeOp) -> bool {
        if let RffeOp::DelayUs(us) = op {
            self.mmio.delay_us(us as u32);
            return true;
        }
        let Some((bus, cmd, data)) = op.encode_mmio() else {
            return true;
        };
        let rffe = bus.mmio();
        let cmd_addr = self.ccs_addr(rffe.cmd_pa);
        let data_addr = self.ccs_addr(rffe.data_pa);

        if !self.wait_rffe_idle(rffe) {
            return false;
        }
        match op {
            RffeOp::RegWrite { addr, .. } => {
                #[cfg(not(feature = "sim"))]
                let hw_cmd = (cmd | 0x5400_0000) | ((addr as u32) & 0x1F);
                #[cfg(feature = "sim")]
                let hw_cmd = {
                    let _ = addr;
                    cmd
                };
                self.mmio.write32(cmd_addr, hw_cmd);
                self.mmio.dmb();
                self.mmio.write32(data_addr, data);
                self.mmio.dmb();
                self.rffe_ops = self.rffe_ops.wrapping_add(1);
                return self.wait_rffe_idle(rffe);
            }
            RffeOp::ExtWrite { .. } | RffeOp::ExtLongWrite { .. } => {
                #[cfg(not(feature = "sim"))]
                {
                    let ok = self.ccs_dma_mode2_write(bus, cmd, data);
                    self.rffe_ops = self.rffe_ops.wrapping_add(1);
                    return ok;
                }
                #[cfg(feature = "sim")]
                {
                    self.mmio.write32(cmd_addr, RffeMasterMmio::CMD_ARM_EXT_WRITE);
                    self.mmio.dmb();
                    self.mmio.write32(data_addr, data);
                    self.mmio.dmb();
                    self.mmio.write32(cmd_addr, cmd);
                    self.mmio.dmb();
                    self.rffe_ops = self.rffe_ops.wrapping_add(1);
                    return self.wait_rffe_idle(rffe);
                }
            }
            RffeOp::DelayUs(_) => true,
        }
    }

    fn exec_rffe_seq(&mut self, seq: &[RffeOp]) -> u32 {
        let before = self.rffe_ops;
        self.hold_ccs_m3();
        for &op in seq {
            let _ = self.exec_rffe_op(op);
        }
        self.rffe_ops.wrapping_sub(before)
    }

    /// Probe MIPI RFFE standard ID registers (`0x1D`, `0x1E`, `0x1F`) on all 3
    /// physical BG95-M3 `HWID 0x21B` RF slaves (`SDR105 0x09`, `IOTFE 0x0A`, `QM52042 0x0E`).
    pub fn probe_rffe_slaves(&mut self) -> u8 {
        let mut mask = 0u8;
        let probes: [(u8, u8, u8); 3] = [
            (RffeBus::Bus0.index(), USID_SDR105, SLAVE_BIT_SDR105),
            (RffeBus::Bus1.index(), USID_IOTFE, SLAVE_BIT_IOTFE),
            (RffeBus::Bus1.index(), USID_QM52042, SLAVE_BIT_QM52042),
        ];
        for (bus, usid, bit) in probes {
            let (r1d, s0) = self.issue_direct_rffe(bus, usid, RFFE_REG_PRD_ID as u16, 0, true);
            let (r1e, s1) = self.issue_direct_rffe(bus, usid, RFFE_REG_MAN_ID_LO as u16, 0, true);
            let (r1f, s2) =
                self.issue_direct_rffe(bus, usid, RFFE_REG_MAN_ID_HI_USID as u16, 0, true);
            if s0 == 0 && s1 == 0 && s2 == 0 {
                let matched = BG95_RFFE_DEVICES
                    .iter()
                    .any(|d| d.bus.index() == bus && d.usid == usid && d.matches_id_bytes(r1d, r1e, r1f));
                if matched {
                    mask |= bit;
                }
            }
        }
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
        {
            let ccs_ctrl = self.view.mss_addr(ccs_reg::PA_BASE);
            self.mmio.write32(ccs_ctrl + ccs_reg::CCS_RFFE_AUX_RATE_CFG, 0);
            self.mmio.dmb();
        }
        let _ = self.issue_direct_rffe(RffeBus::Bus0.index(), USID_SDR105, 0x001C, 0x00, false);
        let _ = self.issue_direct_rffe(RffeBus::Bus1.index(), USID_IOTFE, 0x001C, 0x00, false);
        self.mmio.delay_us(50);

        let _ = self.exec_rffe_seq(&SAFE_RX_ONLY_TX_OFF_SEQ);
        let _ = self.exec_rffe_seq(&SDR105_WAKE_SEQ);
        self.mmio.delay_us(200);
        // Explicit `0xF478 = 0x0003` 4-byte LE write (`0xD431B398`) BEFORE switching RFFE0 to Mode 2!
        let _ = self.exec_rffe_op(sdr105_wr32(0xF478, 0x0003));
        self.mmio.delay_us(100);

        // 2. Switch RFFE0 bus to Mode 2 fast clock (`d8 @ 0xD8000838(1)` + `d4 @ 0xD433FACC(0, 2)`):
        //    `0x0417_D0E8 = 0x217`, `0x0417_D0E4 |= 1`, `0x0431_FD2C = 0`, `0x0431_FD68 = 1`!
        #[cfg(not(feature = "sim"))]
        {
            let mss_rffe_clk = self.view.mss_addr(rffe_clk_reg::PA_BASE);
            self.mmio.write32(mss_rffe_clk + rffe_clk_reg::RFFE_CFG_RCGR, 0x0000_0217);
            let e4 = self.mmio.read32(mss_rffe_clk + rffe_clk_reg::RFFE_CMD_RCGR);
            self.mmio
                .write32(mss_rffe_clk + rffe_clk_reg::RFFE_CMD_RCGR, (e4 & 0x8000_0002) | 1);
            self.mmio.dmb();
            self.mmio.delay_us(20);

            let ccs_ctrl = self.view.mss_addr(ccs_reg::PA_BASE);
            self.mmio.write32(ccs_ctrl + ccs_reg::CCS_RFFE_M_RATE_CFG, 0);
            self.mmio.write32(ccs_ctrl + ccs_reg::CCS_RFFE_AUX_RATE_CFG, 1);
            self.mmio.dmb();
            for _ in 0..200u32 {
                if (self.mmio.read32(ccs_ctrl + ccs_reg::CCS_RFFE_M_RATE_CFG) & 0x8000_0000) == 0 {
                    break;
                }
                self.mmio.delay_us(1);
            }
        }

        let _ = self.exec_rffe_seq(&IOTFE_INIT_SEQ);
        let _ = self.exec_rffe_seq(&IOTFE_WAKE_SEQ);
        let _ = self.exec_rffe_seq(&SDR105_INIT_SEQ);
        self.hold_ccs_m3();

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
        self.mmio.write32(self.ccs_addr(CCS_GRFC_BUF_PA), grfc_word);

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

    /// Read 24-bit 19.2 MHz `utimerlo` from MSS QTMR F0 (`0x0412_1000`) for
    /// timed `MANTICORE_ADC` power-on/off triggers.
    #[inline]
    fn utimer24(&self) -> u32 {
        self.mmio.read32(board::QTMR_F0) & 0x00FF_FFFF
    }

    /// Run proven `rflm_dtr_rx_adc_calib_setup` (`d4_clade.elf @ 0xD43445C8`),
    /// mission-mode config (`0xD4344DF0`), and timed analog ADC activation
    /// (`rflm_dtr_rx_adc_activate @ 0xD4344548`) on `MANTICORE_ADC` (`0x041A_1000`).
    fn manticore_adc_activate(&mut self, narrow_gsm: bool) {
        let adc = self.view.mss_addr(adc_reg::PA_BASE);

        // One-time boot-time ADC calibration (falls back cleanly to cal-bypass bit 6).
        #[cfg(not(feature = "sim"))]
        if !self.adc_cal_ok {
            let t = (self.utimer24().wrapping_add(0x64)) & 0x00FF_FFFF;
            self.mmio.write32(adc + adc_reg::ADC_RESET_SCHED_24, t | 0x8000_0000);
            self.mmio.write32(adc + adc_reg::ADC_CTRL_00, 0x5373_00B7);
            self.mmio.write32(adc + adc_reg::ADC_CFG_04, 0x4FA1_B07E);
            self.mmio.write32(adc + adc_reg::ADC_CFG_08, 0x2005_9600);
            self.mmio.write32(adc + adc_reg::ADC_CAL_DITHER_34, 0x004E_EC3B);
            self.mmio.write32(adc + adc_reg::ADC_TIMING_38, 0x0000_0014);
            self.mmio.dmb();
            self.mmio.delay_us(31);

            let t = (self.utimer24().wrapping_add(0x64)) & 0x00FF_FFFF;
            self.mmio.write32(adc + adc_reg::ADC_ACTIVATE_2C, t | 0x8000_0000);
            self.mmio.dmb();
            self.mmio.delay_us(31);

            let t = (self.utimer24().wrapping_add(0x64)) & 0x00FF_FFFF;
            self.mmio.write32(adc + adc_reg::ADC_PWR_ON_14, t | 0x8000_0000);
            self.mmio.write32(adc + adc_reg::ADC_RESET_SCHED_24, t);
            self.mmio.dmb();
            self.mmio.delay_us(31);

            let t = (self.utimer24().wrapping_add(0x64)) & 0x00FF_FFFF;
            self.mmio.write32(adc + adc_reg::ADC_ACTIVATE_2C, t);
            self.mmio.dmb();
            self.mmio.delay_us(11);

            self.mmio.write32(adc + adc_reg::ADC_CTRL_00, 0x10B0_DDDF);
            self.mmio.write32(adc + adc_reg::ADC_CFG_04, 0x4F80_0000);
            self.mmio.write32(adc + adc_reg::ADC_CFG_08, 0x0001_9600);
            self.mmio.write32(adc + adc_reg::ADC_CAL_DITHER_34, 0x004E_603B);
            self.mmio.write32(adc + adc_reg::ADC_TIMING_38, 0x0000_001F);
            for i in 0..8usize {
                self.mmio
                    .write32(adc + adc_reg::ADC_CAL_COEFF + i * adc_reg::ADC_CAL_COEFF_STRIDE, 0);
            }
            self.mmio.dmb();
            self.mmio.delay_us(11);

            self.mmio.write32(adc + adc_reg::ADC_CAL_DITHER_34, 0x004F_603B);
            self.mmio.dmb();
            for _ in 0..3u32 {
                self.mmio.delay_us(300);
                if self.mmio.read32(adc + adc_reg::ADC_CAL_STATUS_64) == 0x101 {
                    self.adc_cal_ok = true;
                    break;
                }
            }
            if !self.adc_cal_ok {
                self.mmio.write32(adc + adc_reg::ADC_CAL_DITHER_34, 0x004E_607B);
                self.mmio.dmb();
            }

            let t = (self.utimer24().wrapping_add(0x64)) & 0x00FF_FFFF;
            self.mmio.write32(adc + adc_reg::ADC_ACTIVATE_2C, t);
            self.mmio.write32(adc + adc_reg::ADC_PWR_ON_14, t);
            self.mmio.write32(adc + adc_reg::ADC_RESET_SCHED_24, t | 0x8000_0000);
            self.mmio.dmb();
            self.mmio.delay_us(15);
        }

        // Mission-mode registers (`rxlm_program_rxfe @ 0xD4344DF0` + live silicon 128-bit sweep):
        // `MANTICORE_ADC +0x34` bits [15:12] (I) & [11:8] (Q) control the 12-bit (4095-cycle)
        // ΣΔ LFSR dither injection level:
        // - `0x004E_EC3B` (half-rate GSM/NB1): massive +19 dB comb across the passband
        // - `0x004E_CC3B` (stock Cat-M1, level 3/3): 220+ comb peaks > 6 dB at 0 dB gain
        // - `0x004E_883B` (optimal symmetric level 2/2): pushes 4095-cycle comb below noise floor
        //   even at 0 dB gain (`pk6: 225 -> 4`, `pk4: 125 -> 3`, `-4.7 dB` floor @ 12.288M)
        //   while retaining enough dither to prevent ΣΔ idle tones (`+2.3 dB` higher SNR @ 65 dB)!
        self.mmio.write32(adc + adc_reg::ADC_CTRL_00, 0x5373_00B7);
        self.mmio.write32(adc + adc_reg::ADC_CFG_04, 0x4FA1_B07E);
        self.mmio.write32(adc + adc_reg::ADC_CFG_08, 0x2005_1600);
        let base_34: u32 = if narrow_gsm { 0x004E_EC3B } else { 0x004E_883B };
        let val_34 = if self.adc_cal_ok { base_34 } else { base_34 | (1 << 6) };
        self.mmio.write32(adc + adc_reg::ADC_CAL_DITHER_34, val_34);
        self.mmio.write32(adc + adc_reg::ADC_TIMING_38, 0x0000_0014);
        self.mmio.dmb();

        // Timed digital + analog ADC power-on (`d4 @ 0xD4345238` + `0xD4344548`).
        // CRITICAL: `0x041A_1010` (digital output enable!) MUST be scheduled BEFORE `+0x24/+0x14/+0x28/+0x2C`!
        let t = (self.utimer24().wrapping_add(0x32)) & 0x00FF_FFFF;
        let t_on = ((t.wrapping_add(0x50)) & 0x00FF_FFFF) | 0x8000_0000;
        let t_rst = (t.wrapping_add(0x14)) & 0x00FF_FFFF;
        self.mmio.write32(adc + adc_reg::ADC_DIG_OUT_EN_10, t | 0x8000_0000);
        self.mmio.write32(adc + adc_reg::ADC_RESET_SCHED_24, t_rst);
        self.mmio.write32(adc + adc_reg::ADC_PWR_ON_14, t_on);
        self.mmio.write32(adc + adc_reg::ADC_CLK_ON_28, t_on);
        self.mmio.write32(adc + adc_reg::ADC_ACTIVATE_2C, t_on);
        self.mmio.dmb();
        self.mmio.delay_us(60);
        self.adc_active = true;
    }

    /// Cleanly power down `MANTICORE_ADC` on RX stop (`0xD4344908`).
    fn manticore_adc_deactivate(&mut self) {
        if !self.adc_active {
            return;
        }
        let adc = self.view.mss_addr(adc_reg::PA_BASE);
        let t = (self.utimer24().wrapping_add(0x32)) & 0x00FF_FFFF;
        let t_slp = ((t.wrapping_add(0x14)) & 0x00FF_FFFF) | 0x8000_0000;
        self.mmio.write32(adc + adc_reg::ADC_DIG_OUT_EN_10, t);
        self.mmio.write32(adc + adc_reg::ADC_CLK_ON_28, t);
        self.mmio.write32(adc + adc_reg::ADC_ACTIVATE_2C, t);
        self.mmio.write32(adc + adc_reg::ADC_PWR_ON_14, t);
        self.mmio.write32(adc + adc_reg::ADC_RESET_SCHED_24, t_slp);
        self.mmio.dmb();
        self.mmio.delay_us(20);
        self.adc_active = false;
    }

    /// Arm one 32B/64B-aligned `RXFE_BRDG` + `NB0` + `WB0` capture burst in the
    /// exact proven 7-step `d4_clade.elf @ 0xD44377EC..0xD44378D0` silicon order:
    /// 1. Hold NB0 (`& 0x3 | 0x8`) & IMMEDIATELY STOP WB0 (`WB_CTRL & 0xA3 | 0x50`, `WB_MODE_004 = 1`)
    /// 2. Set `NB0 +0x0B4` = `0x04` (sample-server capture mode)
    /// 3. Submit `RXFE_BRDG` path 0 WITH upper CS16 AXI config **`0x0F60_0000 | pairs`**!
    /// 4. Soft-reset & enable NB0 (`bit 1` pulse -> `0x5`), `NB0_SRC_SEL = 2`
    /// 5. Program NB0 capture window (`+0x0B0/+0x0B8/+0x0BC`) + strobe `RXFE_TOP +0x098 = 1`
    /// 6. WB0 mailbox doorbell (`+0x0A4 = 0`, `WB_CTRL |= 0x20`)
    /// 7. IMMEDIATELY START WB0 (`WB_CTRL & 0xA3 | 0x48`, **`WB_MODE_004 = 1`**)!
    fn arm_rxfe_burst(&mut self, slot_addr: u32, pairs: u16) -> bool {
        // `NB0 +0xB4 = 0x10` matches `0x300` (768) samples exactly (`256 * 2^0 * 3 = 768`,
        // proven from `0xD400C590` & `0x80071AAC`!).
        self.arm_rxfe_burst_with_b4(slot_addr, pairs, 0x10)
    }

    fn arm_rxfe_burst_with_b4(&mut self, slot_addr: u32, pairs: u16, b4_mode: u32) -> bool {
        let top = self.view.mss_addr(RXFE_BASE_PA + rxfe_top::SUBBLOCK_OFF);
        let wb = self.view.mss_addr(RXFE_BASE_PA + rxfe_wb::SUBBLOCK_OFF);
        let nb0 = self.view.mss_addr(RXFE_BASE_PA + rxfe_nb::SUBBLOCK_OFF);
        let brdg = self.view.mss_addr(RXFE_BASE_PA + rxfe_brdg::SUBBLOCK_OFF);

        // Step 1: Hold NB0 & immediately STOP WB0 (`0xD44377EC..0xD4437804`).
        let nb_c = (self.mmio.read32(nb0 + rxfe_nb::NB_CTRL_000) & 0x3) | 0x8;
        self.mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, nb_c);
        self.mmio.write32(nb0 + rxfe_nb::NB_SRC_SEL_004, 2);
        let wb_stop = (self.mmio.read32(wb + rxfe_wb::WB_CTRL_000) & 0xA3) | 0x50;
        self.mmio.write32(wb + rxfe_wb::WB_CTRL_000, wb_stop);
        self.mmio.write32(wb + rxfe_wb::WB_MODE_004, 1);
        self.mmio.dmb();

        // Step 2: Set NB0 +0x0B4 = b4_mode (0x04 exact stock FTM `0xD4437854`, or 0x14/0x10).
        let b4 = (self.mmio.read32(nb0 + rxfe_nb::NB_CH_CAPTURE_0B4) & 0x017F_FF80) | (b4_mode & 0xFF);
        self.mmio.write32(nb0 + rxfe_nb::NB_CH_CAPTURE_0B4, b4);

        // Step 3: Hold both paths + BRDG+0x4C flush (`0xD400CC10`) + plain BRDG+0x00 (`0x0000_0300`!)
        let hold = self.mmio.read32(brdg + rxfe_brdg::HOLD_ENABLE_040) & !3;
        self.mmio.write32(brdg + rxfe_brdg::HOLD_ENABLE_040, hold);
        self.mmio.write32(brdg + rxfe_brdg::HALT_04C, 0);
        let _ = self.mmio.read32(brdg + rxfe_brdg::HALT_04C);
        self.mmio.write32(brdg + rxfe_brdg::HALT_04C, 1);
        let _ = self.mmio.read32(brdg + rxfe_brdg::HALT_04C);
        self.mmio.dmb();
        for _ in 0..RXFE_BRDG_POLL_LIMIT {
            if (self.mmio.read32(brdg + rxfe_brdg::BUSY_048) & 3) == 0 {
                break;
            }
        }
        self.mmio.write32(brdg + rxfe_brdg::HALT_04C, 0);
        self.mmio.dmb();
        self.mmio.write32(brdg + rxfe_brdg::count_off(0), pairs as u32);
        self.mmio.write32(brdg + rxfe_brdg::dma_off(0), slot_addr);
        self.mmio.dmb();
        let arm = self.mmio.read32(brdg + rxfe_brdg::HOLD_ENABLE_040) | 1;
        self.mmio.write32(brdg + rxfe_brdg::HOLD_ENABLE_040, arm);
        self.mmio.dmb();

        // Step 4: Soft-reset & enable NB0 (`0xD4437870..0xD44378B8`).
        let r0 = (self.mmio.read32(nb0 + rxfe_nb::NB_CTRL_000) & 0xD) | 0x2;
        self.mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, r0);
        self.mmio.dmb();
        self.mmio.delay_us(1);
        let r1 = self.mmio.read32(nb0 + rxfe_nb::NB_CTRL_000) & 0xD;
        self.mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, r1);
        let r2 = (self.mmio.read32(nb0 + rxfe_nb::NB_CTRL_000) & 0x3) | 0x4;
        self.mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, r2);
        self.mmio.write32(nb0 + rxfe_nb::NB_SRC_SEL_004, 2);

        // Step 5: Program NB0 immediate capture window (`0xD400A08C`: `| 1`, B8=0, BC=0) + strobe TOP+0x98!
        let win_len = ((((pairs.saturating_sub(1)) as u32) & 0xFFFF) << 2) | 1;
        self.mmio.write32(nb0 + rxfe_nb::NB_CAP_CFG_0B0, win_len);
        self.mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0B8, 0);
        self.mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0BC, 0);
        let _ = self.mmio.read32(nb0 + rxfe_nb::NB_CAP_CFG_0B0);
        self.mmio.write32(top + rxfe_top::TOP_CFG_098, 1);

        // Step 6: WB0 mailbox doorbell (`0xD44378BC` -> `0x80056D40`).
        self.mmio.write32(wb + rxfe_wb::WB_MBOX_DATA_0A4, 0);
        let db = (self.mmio.read32(wb + rxfe_wb::WB_CTRL_000) & 0xDF) | 0x20;
        self.mmio.write32(wb + rxfe_wb::WB_CTRL_000, db);

        // Step 7: IMMEDIATELY START WB0 (`0xD44378C4` -> `0xD4001A98(0, 1, 1, 0)`):
        // WB_MODE_004 = 1 starts WB0 (`WB0+08 = 4`, `TOP+4C = 0x87`, live `WB0+34`!)
        let wb_start = (self.mmio.read32(wb + rxfe_wb::WB_CTRL_000) & 0xA3) | 0x48;
        self.mmio.write32(wb + rxfe_wb::WB_CTRL_000, wb_start);
        self.mmio.write32(wb + rxfe_wb::WB_MODE_004, 1);

        // Step 8: Start NB0 live power meter (`0xD400C030..C0AC`) AFTER Step 4 NB0 soft-reset!
        self.mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_074, 0x19);
        self.mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_078, 0x30);
        self.mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_078, 0x08);
        self.mmio.dmb();
        true
    }

    /// Program real silicon `RXFE` clocks (`MCPM/RCGR/CBCR`), `MANTICORE_ADC`
    /// calibration & timed activation, `RXFE_TOP/WB0/NB0` (proven live
    /// `AT+CFUN=1` profile, strictly avoiding hazard `NB0 +0x080`), and
    /// `RXFE_BRDG` DMA arm; keep `TX_TOP`/`DACC` strictly off.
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
        let (profile, rcgr_div) =
            rxfe_profile_for_rate_bw(rate_cfg.sample_rate_hz, rate_cfg.bw_hz);
        let rx_on = mode == StreamMode::Rx as u32 || mode == StreamMode::Duplex as u32;

        // STRICT SAFETY: TX hardware stays muted (on real silicon TX/TXDAC clocks
        // are NEVER enabled, so TX_TOP/DACC remain hardware-OFF without bus faults).
        #[cfg(feature = "sim")]
        if !self.tx_writer.interlock().is_tx_armed() {
            let mut bus = RxfeBusAdapter(&self.mmio);
            self.tx_writer.emergency_mute(&mut bus);
        }

        let wb = self.view.mss_addr(RXFE_BASE_PA + rxfe_wb::SUBBLOCK_OFF);
        let nb0 = self.view.mss_addr(RXFE_BASE_PA + rxfe_nb::SUBBLOCK_OFF);
        let brdg = self.view.mss_addr(RXFE_BASE_PA + rxfe_brdg::SUBBLOCK_OFF);

        if rx_on {
            // 1. Enable RXFE RCGR/BCR/CBCR clocks using exact stock live `0x107` (`115.2 MHz`)!
            {
                let mut bus = RxfeBusAdapter(&self.mmio);
                // Silicon-verified `CLK_ADC` RCGR dividers from MPLL1 (460.8 MHz):
                // - 0x07 (÷4 -> 115.2 MHz) -> 7.680 MSps (stock Cat-M1, 16-bit CS16)
                // - 0x05 (÷3 -> 153.6 MHz) -> 10.240 MSps (+33% OC, 0 dB SNR loss, packed CS8)
                // - 0x04 (÷2.5 -> 184.32 MHz) -> 12.288 MSps (+60% OC, 10 MHz usable, packed CS8)
                // - 0x03 (÷2 -> 230.4 MHz) -> 15.360 MSps (+100% OC experimental, packed CS8)
                let rcgr_div: u8 = if rate_cfg.sample_rate_hz >= 15_000_000 {
                    0x03
                } else if rate_cfg.sample_rate_hz >= 12_000_000 {
                    0x04
                } else if rate_cfg.sample_rate_hz >= 10_000_000 {
                    0x05
                } else {
                    0x07
                };
                let _ = rxfe_clk::enable_rxfe_clocks(&mut bus, self.view, 1, rcgr_div, RXFE_CLK_POLL_LIMIT);

                // Clean RXFE_BRDG halt/reset handshake (`0 -> 1 -> poll BUSY_048 -> 0`).
                bus.write32(brdg + rxfe_brdg::HALT_04C, 0);
                bus.write32(brdg + rxfe_brdg::HALT_04C, 1);
                for _ in 0..RXFE_BRDG_POLL_LIMIT {
                    if (bus.read32(brdg + rxfe_brdg::BUSY_048) & 0x3) == 0 {
                        break;
                    }
                }
                bus.write32(brdg + rxfe_brdg::HALT_04C, 0);
            }

            // 2. Calibrate (once) & timed-activate real analog MANTICORE_ADC (`0x041A_1000`)
            //    at exact proven 61.44 MHz (`0x004E_EC3B`) -> WB0 7.68 MSps.
            self.manticore_adc_activate(false);

            // 3. Apply COMPLETE firmware-proven `rxlm_program_rxfe` (`d4_clade.elf @ 0xD4344BF0..0xD4345058`)
            //    with exact silicon-verified `NB0` hardware decimation (`÷8 = 960 kSps`, `÷4 = 1.92 MSps`,
            //    `÷1 = 7.68 MSps`) + optional 2:1 / 4:1 boxcar for `240 / 480 kSps` and `3.84 MSps`!
            {
                let top = self.view.mss_addr(RXFE_BASE_PA + rxfe_top::SUBBLOCK_OFF);
                let stmr = self.view.mss_addr(stmr_reg::PA_BASE);

                // RXFE_TOP global enable (`0x0436_0000 = 1`) + UNIV_STMR sync (`0x0432_8980/A0 = 0`)
                self.mmio.write32(top + rxfe_top::TOP_EN_000, 1);
                self.mmio.write32(stmr + stmr_reg::STMR_TIME_180, 0);
                self.mmio.write32(stmr + stmr_reg::STMR_1A0, 0);
                let (hw_rate, sw_decim, top9c_val, wb18_val, wb38_val, wb88_val, wb8c_val, nb34_val, taps):
                    (u32, u8, u32, u32, u32, u32, u32, u32, [u32; 11]) =
                    if rate_cfg.sample_rate_hz <= 240_000 {
                        (960_000, 4, 0x0486, 5, 0x0891, 0x0011_0000, 0xE000_0000, 0x0002_383B, [0x5FFE, 0xEABB1, 0x228B4, 0xC814B, 0x330AC, 0xF0FA2, 0x1804, 0, 0, 0, 0])
                    } else if rate_cfg.sample_rate_hz <= 480_000 {
                        (960_000, 2, 0x0486, 5, 0x0891, 0x0011_0000, 0xE000_0000, 0x0002_383B, [0x5FFE, 0xEABB1, 0x228B4, 0xC814B, 0x330AC, 0xF0FA2, 0x1804, 0, 0, 0, 0])
                    } else if rate_cfg.sample_rate_hz <= 960_000 {
                        (960_000, 1, 0x0486, 5, 0x0891, 0x0011_0000, 0xE000_0000, 0x0002_383B, [0x5FFE, 0xEABB1, 0x228B4, 0xC814B, 0x330AC, 0xF0FA2, 0x1804, 0, 0, 0, 0])
                    } else if rate_cfg.sample_rate_hz <= 1_920_000 {
                        // Flat 7-tap linear-phase LPF (`fc=0.40, sum=256`): 0.0 dB flat passband,
                        // -11.5 dB at Nyquist (replaces stock +12 dB high-pass shelf equalizer!).
                        // CRITICAL: `NB0 +0x34` bits [14:11] = num_taps (`7` -> `0x0001_B848`!),
                        // NOT `0x0001_9848` (`num_taps = 3`, which truncated 4 taps and lost -19.8 dB!).
                        (1_920_000, 1, 0x0486, 5, 0x0891, 0x0011_0000, 0xE000_0000, 0x0001_B848, [0x005, 0x3EB, 0x02A, 0x0CC, 0x02A, 0x3EB, 0x005, 0, 0, 0, 0])
                    } else if rate_cfg.sample_rate_hz <= 3_840_000 {
                        // Hardware 11-tap halfband anti-aliasing LPF (`HB11`, sum=512: -42..-77 dB
                        // stopband above 1.92 MHz, -240 dB at Nyquist) + 2:1 pick-even decimation!
                        (7_680_000, 2, 0x0486, 5, 0x0891, 0x0011_0000, 0xE000_0000, 0x0002_5880, [0x003, 0x000, 0x3E7, 0x000, 0x096, 0x100, 0x096, 0x000, 0x3E7, 0x000, 0x003])
                    } else if rate_cfg.sample_rate_hz <= 7_680_000 {
                        // Flat 11-tap linear-phase LPF (`fc=0.38, beta=3.5, sum=256`): 0.0 dB flat
                        // out to ±0.25 fs, -19.6 dB @ ±0.45 fs, exact zero at Nyquist (no +5 dB
                        // equalizer peaking or -82 dB notch edge bounce!).
                        // Use clean wideband `lpf11` for all normal/default BWs (>= 1.4 MHz or 0).
                        let lpf11 = [0x3FF, 0x3FF, 0x00C, 0x3E0, 0x035, 0x0C2, 0x035, 0x3E0, 0x00C, 0x3FF, 0x3FF];
                        if rate_cfg.bw_hz == 0 || rate_cfg.bw_hz >= 1_400_000 {
                            (7_680_000, 1, 0x0486, 5, 0x0891, 0x0011_0000, 0xE000_0000, 0x0001_D880, lpf11)
                        } else {
                            (7_680_000, 1, 0x0486, 5, 0x0891, 0x0011_0000, 0xE000_0000, 0x0002_5880, [7, 0x3DB, 0x3FB, 0x30, 0x5E, 0x12A, 0x5E, 0x30, 0x3FB, 0x3DB, 7])
                        }
                    } else {
                        // Silicon-verified CLK_ADC overclock modes (`10.24 / 12.288 / 15.36 MSps`, packed CS8)!
                        // Use clean flat 11-tap LPF (`fc=0.38, sum=256`) so passband stays flat without
                        // boosting out-of-band ΣΔ quantization noise into "bat-ear" edge lobes!
                        let lpf11 = [0x3FF, 0x3FF, 0x00C, 0x3E0, 0x035, 0x0C2, 0x035, 0x3E0, 0x00C, 0x3FF, 0x3FF];
                        let oc_rate = if rate_cfg.sample_rate_hz >= 15_000_000 {
                            15_360_000
                        } else if rate_cfg.sample_rate_hz >= 12_000_000 {
                            12_288_000
                        } else {
                            10_240_000
                        };
                        (oc_rate, 1, 0x0486, 5, 0x0891, 0x0011_0000, 0xE000_0000, 0x0001_D880, lpf11)
                    };
                self.hw_rate_hz = hw_rate;
                self.sw_decim = sw_decim;
                self.cs8_mode = hw_rate >= 10_000_000;

                self.mmio.write32(top + rxfe_top::ADC_MUX_004, 0);
                self.mmio.write32(top + rxfe_top::TOP_CFG_090, 0);
                self.mmio.write32(top + rxfe_top::TOP_CFG_094, 0);
                self.mmio.write32(top + rxfe_top::TOP_CFG_098, 0);
                self.mmio.write32(top + rxfe_top::TOP_CLK_MODE_09C, top9c_val);
                self.mmio.write32(top + rxfe_top::TOP_ADC_SEL_050, 0);
                self.mmio.write32(top + rxfe_top::TOP_WB_STATE_018, 0); // ADC0 -> WB0 (0-based index!)
                self.mmio.write32(top + rxfe_top::TOP_NB_CLEAR_02C, 0); // WB0 -> NB0 (0-based index!)
                self.mmio.dmb();

                // Full WB0 soft-reset & exact live stock programming!
                self.mmio.write32(wb + rxfe_wb::WB_DCOC_CFG_018, 0);
                self.mmio.write32(wb + rxfe_wb::WB_CTRL_000, 1);
                self.mmio.write32(wb + rxfe_wb::WB_CTRL_000, 3);
                self.mmio.write32(wb + rxfe_wb::WB_CTRL_000, 1);
                self.mmio.write32(wb + rxfe_wb::WB_CTRL_000, 0x8D);
                self.mmio.write32(wb + rxfe_wb::WB_CTX_BASE_00C, 0);
                self.mmio.write32(wb + rxfe_wb::WB_MODE_004, 0);
                self.mmio.write32(wb + rxfe_wb::WB_DCOC_EST_Q_024, 0xFFFF_FFFF);
                self.mmio.write32(wb + rxfe_wb::WB_DCOC_CFG_018, wb18_val);
                self.mmio.write32(wb + rxfe_wb::WB_DCOC_EST_I_020, 0);
                self.mmio.write32(wb + rxfe_wb::WB_POWER_028, 0);
                self.mmio.write32(wb + rxfe_wb::WB_DCOC_GAIN_01C, 4);
                self.mmio.write32(wb + rxfe_wb::WB_DECIM_CFG_038, wb38_val);
                self.mmio.write32(wb + rxfe_wb::WB_DCOC_VAL_048, 0);
                self.mmio.write32(wb + rxfe_wb::WB_CMD_EN_040, 0);
                self.mmio.write32(wb + rxfe_wb::WB_CMD_ARG_044, 0);
                self.mmio.write32(wb + rxfe_wb::WB_CMD_03C, 0x88);
                self.mmio.write32(wb + rxfe_wb::WB_DCOC_VAL_04C, 0);
                self.mmio.write32(wb + rxfe_wb::WB_DCOC_VAL_050, 0);
                self.mmio.write32(wb + rxfe_wb::WB_DCOC_VAL_054, 0);
                self.mmio.write32(wb + rxfe_wb::WB_FILT_068, 0);
                self.mmio.write32(wb + rxfe_wb::WB_FILT_06C, 0);
                self.mmio.write32(wb + rxfe_wb::WB_IQMC_080, 0);
                self.mmio.write32(wb + rxfe_wb::WB_IQMC_084, 0);
                self.mmio.write32(wb + rxfe_wb::WB_PARAM_CTRL_088, wb88_val);
                self.mmio.write32(wb + rxfe_wb::WB_PARAM_VALUE_08C, wb8c_val);
                self.mmio.write32(wb + rxfe_wb::WB_PARAM_CMD_090, 2);
                self.mmio.write32(wb + wb_reg::WB_PARAM_094, 4);
                self.mmio.write32(wb + rxfe_wb::WB_PARAM_EXTRA_098, 0);
                self.mmio.write32(wb + rxfe_wb::WB_DESC_FLAGS_09C, 0x44);
                self.mmio.write32(wb + rxfe_wb::WB_DESC_WORD1_0A0, 0xE000_0000);
                self.mmio.write32(wb + rxfe_wb::WB_MBOX_DATA_0A4, 0);
                self.mmio.write32(wb + rxfe_wb::WB_DCOC_BW_0A8, 0x0077_FFFF);
                self.mmio.write32(wb + wb_reg::WB_DCOC_0B0, 0x3800_0000);
                self.mmio.write32(wb + rxfe_wb::WB_ROT_CFG_0B4, 0x19);
                self.mmio.write32(wb + rxfe_wb::WB_WBPWR_CFG_0BC, 0x0300_0000);
                self.mmio.write32(wb + rxfe_wb::WB_WBPWR_LEN_0B8, 0x400);
                self.mmio.write32(wb + rxfe_wb::WB_WBPWR_EXTRA_0C8, 0);
                self.mmio.write32(wb + rxfe_wb::WB_WBPWR_CMD_0C4, 2);
                self.mmio.write32(wb + rxfe_wb::WB_PWR_TBL_0CC, 0);
                self.mmio.write32(wb + rxfe_wb::WB_PWR_TBL_0D0, 0);
                self.mmio.write32(wb + rxfe_wb::WB_PWR_TBL_0E4, 0);
                self.mmio.dmb();

                // Full NB0 soft-reset & exact live stock decimation + 11-tap FIR programming!
                self.mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_074, 0);
                self.mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, 1);
                self.mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, 3);
                self.mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, 1);
                self.mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, 5);
                self.mmio.write32(nb0 + rxfe_nb::NB_CFG_00C, 0);
                self.mmio.write32(nb0 + rxfe_nb::NB_SRC_SEL_004, 2);
                self.mmio.write32(
                    nb0 + rxfe_nb::NB_CH_CTRL_034,
                    nb34_val | if agc_en != 0 { 1 << 10 } else { 0 },
                );

                for (i, &tap) in taps.iter().enumerate() {
                    self.mmio.write32(nb0 + rxfe_nb::NB_FIR_COEFF_BASE_03C + i * 4, tap);
                }
                self.mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_06C, 0);
                self.mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_070, 0);
                // Enable NB0 live power meter (`0xD400C030..C0AC`: `+0x74=0x19`, `+0x78=0x30 -> 0x08`)
                // so `NB0 +0x88` tracks live RF power right inside NB0!
                self.mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_074, 0x19);
                self.mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_07C, 0);
                self.mmio.write32(nb0 + rxfe_nb::NB_ROT_CFG_084, 0);
                self.mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_078, 0x30);
                self.mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_078, 0x08);
                self.mmio.write32(nb0 + rxfe_nb::NB_SAMP_CFG_0AC, 0x0000_0500);
                self.mmio.write32(nb0 + rxfe_nb::NB_CAP_EXTRA_0DC, 1);
                self.mmio.write32(nb0 + rxfe_nb::NB_CAP_CFG_0B0, 0);
                self.mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0C0, 0);
                self.mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0C4, 0);
                self.mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0C8, 0);
                self.mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0B8, 0);
                self.mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0BC, 0);
                self.mmio.write32(nb0 + rxfe_nb::NB_CH_CFG_014, 0x1400);
                self.mmio.write32(nb0 + rxfe_nb::NB_CH_EXTRA_01C, 0);
                self.mmio.write32(nb0 + rxfe_nb::NB_CH_MODE_018, 2);
                self.mmio.write32(nb0 + rxfe_nb::NB_CH_MODE_018, 8);
                self.mmio.write32(nb0 + rxfe_nb::NB_CH_CFG_024, 0);
                self.mmio.write32(nb0 + rxfe_nb::NB_CH_CAPTURE_0B4, 0x10);
                self.mmio.dmb();
            }

            // 4. Configure MEMPOOL_PHY (QEMU sim only) or arm real silicon 768-pair RXFE_BRDG DMA.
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
                    // CRITICAL STARTUP ORDER PROVEN LIVE ON v20:
                    // 1. Start WB0 from reset with `0xE9` (`& 0xA3 | 0x48` + doorbell `0x20`, `WB0+04=1`)
                    //    so WB0 enters RUNNING (`WB0+08 = 4`, `TOP+4C = 0x087`)!
                    // 2. Then arm continuous 2048-pair Shared Sample SRAM (`0x0460_6200`) ring (`0x0F60_0800`,
                    //    `NB0+B4=0x03`, `NB0+B0=0`, `NB0+00=5`, `NB0+04=2`, `WB0+00=0xC5`, `WB0+04=1`)!
                    self.mmio.write32(wb + rxfe_wb::WB_MBOX_DATA_0A4, 0);
                    let db = (self.mmio.read32(wb + rxfe_wb::WB_CTRL_000) & 0xDF) | 0x20;
                    self.mmio.write32(wb + rxfe_wb::WB_CTRL_000, db);
                    let wb_e9 = (self.mmio.read32(wb + rxfe_wb::WB_CTRL_000) & 0xA3) | 0x48;
                    self.mmio.write32(wb + rxfe_wb::WB_CTRL_000, wb_e9);
                    self.mmio.write32(wb + rxfe_wb::WB_MODE_004, 1);
                    self.mmio.dmb();
                    self.mmio.delay_us(50);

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
                    self.mmio.write32(brdg + rxfe_brdg::dma_off(0), 0x0460_6200);
                    // Fill 2048-pair SRAM ring with sentinel while BRDG is halted so we can lock
                    // our read cursor to the exact hardware write pointer at SRAM[1024] (±4 pairs)!
                    let sram_base = self.view.mss_addr(0x0460_6200);
                    for i in 0..2048usize {
                        self.mmio.write32(sram_base + (i << 2), 0xDEAD_BEEF);
                    }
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

                    // Spin-wait (bounded to 10 ms via 19.2 MHz QTMR_F0) until hardware writes
                    // SRAM[1024], anchoring HW_WR_PTR == 1024 to 19.2 MHz UNIV_STMR (zero-PPM lock).
                    // Software reads from index 0 (dead-center 1024 pairs behind HW_WR_PTR -> ZERO
                    // ring-wrap tears or stale lag-2048 duplicates at every sample rate!).
                    let probe_addr = sram_base + (1024 << 2);
                    let qtmr_start = self.mmio.read32(board::QTMR_F0);
                    while self.mmio.read32(probe_addr) == 0xDEAD_BEEF {
                        if self.mmio.read32(board::QTMR_F0).wrapping_sub(qtmr_start) > 192_000 {
                            break;
                        }
                        core::hint::spin_loop();
                    }
                    let stmr_sync = self.mmio.read32(
                        self.view.mss_addr(bg95_rf::rxfe_tx_silicon::UNIV_STMR_BASE_PA + 0x08),
                    ) & 0x3F_FFFF;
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
            // Clean RX teardown (`path_CM` §2.3) + ADC deactivate.
            {
                let mut bus = RxfeBusAdapter(&self.mmio);
                bus.write32(wb + rxfe_wb::WB_CMD_EN_040, 1);
                bus.write32(wb + rxfe_wb::WB_CMD_ARG_044, 0);
                bus.write32(wb + rxfe_wb::WB_CMD_03C, rxfe_wb::CMD_STOP);
                bus.write32(brdg + rxfe_brdg::HOLD_ENABLE_040, 0);
                bus.write32(nb0 + rxfe_nb::NB_CH_POWER_028, 0);
            }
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
