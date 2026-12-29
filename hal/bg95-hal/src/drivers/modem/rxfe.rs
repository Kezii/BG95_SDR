//! MDM9205 `RXFE_TOP` / `RXFE_WB0` / `RXFE_NB0` / `RXFE_BRDG` receive baseband
//! datapath driver (`PA 0x0436_0000..0x0437_FFFF`).
//!
//! Strictly avoids the `NB0 +0x080` hardware hazard register and preserves the
//! exact silicon-verified FIR tables, `CLK_ADC` RCGR dividers (`0.24..15.36 MSps`),
//! `RXFE_BRDG` flush/arm handshakes, and continuous Shared Sample SRAM ring mode.

use bg95_pac::offsets::dsp::{
    mss_qtmr_f0 as qtmr_reg, rxfe_wb_wb0 as wb_reg, univ_stmr as stmr_reg,
};
use bg95_rf::rxfe_tx_silicon::{
    rxfe_brdg, rxfe_clk, rxfe_nb, rxfe_top, rxfe_wb, MmioBus as _, SiliconAddrView, RXFE_BASE_PA,
    UNIV_STMR_BASE_PA,
};

use crate::mmio::{Mmio, RxfeBusAdapter};

/// Proven `MSS_SHARED_MEM` continuous 2048-pair RX sample ring base (`PA 0x0460_6200`).
pub const RXFE_SRAM_RING_PA: usize = 0x0460_6200;

/// Silicon-verified `RXFE` clock, decimation, and 11-tap FIR configuration for a
/// requested `(sample_rate_hz, bw_hz)` pair.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RxfeRateParams {
    /// Actual hardware NB0 output sample rate in Hz.
    pub hw_rate_hz: u32,
    /// Optional software decimation factor (`1`, `2`, or `4`).
    pub sw_decim: u8,
    /// `true` for overclocked `>= 10.24 MSps` modes packed as CS8.
    pub cs8_mode: bool,
    /// `CLK_ADC_CFG_RCGR` divider code (`0x07` = 115.2 MHz, `0x05` = 153.6 MHz,
    /// `0x04` = 184.32 MHz, `0x03` = 230.4 MHz).
    pub rcgr_div: u8,
    pub top9c_val: u32,
    pub wb18_val: u32,
    pub wb38_val: u32,
    pub wb88_val: u32,
    pub wb8c_val: u32,
    pub nb34_val: u32,
    pub taps: [u32; 11],
}

/// Compute the silicon-verified [`RxfeRateParams`] for `(sample_rate_hz, bw_hz)`.
pub fn select_rxfe_rate_params(sample_rate_hz: u32, bw_hz: u32) -> RxfeRateParams {
    let rcgr_div: u8 = if sample_rate_hz >= 15_000_000 {
        0x03 // ÷2   -> 230.40 MHz -> 15.360 MSps
    } else if sample_rate_hz >= 12_000_000 {
        0x04 // ÷2.5 -> 184.32 MHz -> 12.288 MSps
    } else if sample_rate_hz >= 10_000_000 {
        0x05 // ÷3   -> 153.60 MHz -> 10.240 MSps
    } else {
        0x07 // ÷4   -> 115.20 MHz ->  7.680 MSps (stock Cat-M1)
    };

    let (hw_rate_hz, sw_decim, top9c_val, wb18_val, wb38_val, wb88_val, wb8c_val, nb34_val, taps) =
        if sample_rate_hz <= 240_000 {
            (
                960_000,
                4,
                0x0486,
                5,
                0x0891,
                0x0011_0000,
                0xE000_0000,
                0x0002_383B,
                [
                    0x5FFE, 0xEABB1, 0x228B4, 0xC814B, 0x330AC, 0xF0FA2, 0x1804, 0, 0, 0, 0,
                ],
            )
        } else if sample_rate_hz <= 480_000 {
            (
                960_000,
                2,
                0x0486,
                5,
                0x0891,
                0x0011_0000,
                0xE000_0000,
                0x0002_383B,
                [
                    0x5FFE, 0xEABB1, 0x228B4, 0xC814B, 0x330AC, 0xF0FA2, 0x1804, 0, 0, 0, 0,
                ],
            )
        } else if sample_rate_hz <= 960_000 {
            (
                960_000,
                1,
                0x0486,
                5,
                0x0891,
                0x0011_0000,
                0xE000_0000,
                0x0002_383B,
                [
                    0x5FFE, 0xEABB1, 0x228B4, 0xC814B, 0x330AC, 0xF0FA2, 0x1804, 0, 0, 0, 0,
                ],
            )
        } else if sample_rate_hz <= 1_920_000 {
            // Flat 7-tap linear-phase LPF (`fc=0.40, sum=256`, `NB0+0x34` bits [14:11] = 7).
            (
                1_920_000,
                1,
                0x0486,
                5,
                0x0891,
                0x0011_0000,
                0xE000_0000,
                0x0001_B848,
                [0x005, 0x3EB, 0x02A, 0x0CC, 0x02A, 0x3EB, 0x005, 0, 0, 0, 0],
            )
        } else if sample_rate_hz <= 3_840_000 {
            // Hardware 11-tap halfband anti-aliasing LPF (`HB11`, sum=512) + 2:1 pick-even.
            (
                7_680_000,
                2,
                0x0486,
                5,
                0x0891,
                0x0011_0000,
                0xE000_0000,
                0x0002_5880,
                [
                    0x003, 0x000, 0x3E7, 0x000, 0x096, 0x100, 0x096, 0x000, 0x3E7, 0x000, 0x003,
                ],
            )
        } else if sample_rate_hz <= 7_680_000 {
            let lpf11 = [
                0x3FF, 0x3FF, 0x00C, 0x3E0, 0x035, 0x0C2, 0x035, 0x3E0, 0x00C, 0x3FF, 0x3FF,
            ];
            if bw_hz == 0 || bw_hz >= 1_400_000 {
                (
                    7_680_000,
                    1,
                    0x0486,
                    5,
                    0x0891,
                    0x0011_0000,
                    0xE000_0000,
                    0x0001_D880,
                    lpf11,
                )
            } else {
                (
                    7_680_000,
                    1,
                    0x0486,
                    5,
                    0x0891,
                    0x0011_0000,
                    0xE000_0000,
                    0x0002_5880,
                    [
                        7, 0x3DB, 0x3FB, 0x30, 0x5E, 0x12A, 0x5E, 0x30, 0x3FB, 0x3DB, 7,
                    ],
                )
            }
        } else {
            let lpf11 = [
                0x3FF, 0x3FF, 0x00C, 0x3E0, 0x035, 0x0C2, 0x035, 0x3E0, 0x00C, 0x3FF, 0x3FF,
            ];
            let oc_rate = if sample_rate_hz >= 15_000_000 {
                15_360_000
            } else if sample_rate_hz >= 12_000_000 {
                12_288_000
            } else {
                10_240_000
            };
            (
                oc_rate,
                1,
                0x0486,
                5,
                0x0891,
                0x0011_0000,
                0xE000_0000,
                0x0001_D880,
                lpf11,
            )
        };

    RxfeRateParams {
        hw_rate_hz,
        sw_decim,
        cs8_mode: hw_rate_hz >= 10_000_000,
        rcgr_div,
        top9c_val,
        wb18_val,
        wb38_val,
        wb88_val,
        wb8c_val,
        nb34_val,
        taps,
    }
}

/// Enable `RXFE` RCGR/BCR/CBCR clocks for `rcgr_div` and execute the clean
/// `RXFE_BRDG` halt/reset handshake (`0 -> 1 -> poll BUSY_048 -> 0`).
pub fn enable_rxfe_clocks_and_halt_brdg<M: Mmio>(
    mmio: &M,
    view: SiliconAddrView,
    rcgr_div: u8,
    rcgr_poll_limit: u32,
    brdg_poll_limit: u32,
) {
    let brdg = view.mss_addr(RXFE_BASE_PA + rxfe_brdg::SUBBLOCK_OFF);
    let mut bus = RxfeBusAdapter(mmio);
    let _ = rxfe_clk::enable_rxfe_clocks(&mut bus, view, 1, rcgr_div, rcgr_poll_limit);

    bus.write32(brdg + rxfe_brdg::HALT_04C, 0);
    bus.write32(brdg + rxfe_brdg::HALT_04C, 1);
    for _ in 0..brdg_poll_limit {
        if (bus.read32(brdg + rxfe_brdg::BUSY_048) & 0x3) == 0 {
            break;
        }
    }
    bus.write32(brdg + rxfe_brdg::HALT_04C, 0);
}

/// Program `RXFE_TOP`, `RXFE_WB0`, and `RXFE_NB0` using the complete silicon-proven
/// `rxlm_program_rxfe` register sequence for `params` (never touches hazard `NB0 +0x080`).
pub fn program_rxfe_top_wb0_nb0<M: Mmio>(
    mmio: &M,
    view: SiliconAddrView,
    params: &RxfeRateParams,
    agc_enable: bool,
) {
    let top = view.mss_addr(RXFE_BASE_PA + rxfe_top::SUBBLOCK_OFF);
    let wb = view.mss_addr(RXFE_BASE_PA + rxfe_wb::SUBBLOCK_OFF);
    let nb0 = view.mss_addr(RXFE_BASE_PA + rxfe_nb::SUBBLOCK_OFF);
    let stmr = view.mss_addr(stmr_reg::PA_BASE);

    // RXFE_TOP global enable + UNIV_STMR sync
    mmio.write32(top + rxfe_top::TOP_EN_000, 1);
    mmio.write32(stmr + stmr_reg::STMR_TIME_180, 0);
    mmio.write32(stmr + stmr_reg::STMR_1A0, 0);

    mmio.write32(top + rxfe_top::ADC_MUX_004, 0);
    mmio.write32(top + rxfe_top::TOP_CFG_090, 0);
    mmio.write32(top + rxfe_top::TOP_CFG_094, 0);
    mmio.write32(top + rxfe_top::TOP_CFG_098, 0);
    mmio.write32(top + rxfe_top::TOP_CLK_MODE_09C, params.top9c_val);
    mmio.write32(top + rxfe_top::TOP_ADC_SEL_050, 0);
    mmio.write32(top + rxfe_top::TOP_WB_STATE_018, 0); // ADC0 -> WB0
    mmio.write32(top + rxfe_top::TOP_NB_CLEAR_02C, 0); // WB0 -> NB0
    mmio.dmb();

    // WB0 soft-reset & stock programming
    mmio.write32(wb + rxfe_wb::WB_DCOC_CFG_018, 0);
    mmio.write32(wb + rxfe_wb::WB_CTRL_000, 1);
    mmio.write32(wb + rxfe_wb::WB_CTRL_000, 3);
    mmio.write32(wb + rxfe_wb::WB_CTRL_000, 1);
    mmio.write32(wb + rxfe_wb::WB_CTRL_000, 0x8D);
    mmio.write32(wb + rxfe_wb::WB_CTX_BASE_00C, 0);
    mmio.write32(wb + rxfe_wb::WB_MODE_004, 0);
    mmio.write32(wb + rxfe_wb::WB_DCOC_EST_Q_024, 0xFFFF_FFFF);
    mmio.write32(wb + rxfe_wb::WB_DCOC_CFG_018, params.wb18_val);
    mmio.write32(wb + rxfe_wb::WB_DCOC_EST_I_020, 0);
    mmio.write32(wb + rxfe_wb::WB_POWER_028, 0);
    mmio.write32(wb + rxfe_wb::WB_DCOC_GAIN_01C, 4);
    mmio.write32(wb + rxfe_wb::WB_DECIM_CFG_038, params.wb38_val);
    mmio.write32(wb + rxfe_wb::WB_DCOC_VAL_048, 0);
    mmio.write32(wb + rxfe_wb::WB_CMD_EN_040, 0);
    mmio.write32(wb + rxfe_wb::WB_CMD_ARG_044, 0);
    mmio.write32(wb + rxfe_wb::WB_CMD_03C, 0x88);
    mmio.write32(wb + rxfe_wb::WB_DCOC_VAL_04C, 0);
    mmio.write32(wb + rxfe_wb::WB_DCOC_VAL_050, 0);
    mmio.write32(wb + rxfe_wb::WB_DCOC_VAL_054, 0);
    mmio.write32(wb + rxfe_wb::WB_FILT_068, 0);
    mmio.write32(wb + rxfe_wb::WB_FILT_06C, 0);
    mmio.write32(wb + rxfe_wb::WB_IQMC_080, 0);
    mmio.write32(wb + rxfe_wb::WB_IQMC_084, 0);
    mmio.write32(wb + rxfe_wb::WB_PARAM_CTRL_088, params.wb88_val);
    mmio.write32(wb + rxfe_wb::WB_PARAM_VALUE_08C, params.wb8c_val);
    mmio.write32(wb + rxfe_wb::WB_PARAM_CMD_090, 2);
    mmio.write32(wb + wb_reg::WB_PARAM_094, 4);
    mmio.write32(wb + rxfe_wb::WB_PARAM_EXTRA_098, 0);
    mmio.write32(wb + rxfe_wb::WB_DESC_FLAGS_09C, 0x44);
    mmio.write32(wb + rxfe_wb::WB_DESC_WORD1_0A0, 0xE000_0000);
    mmio.write32(wb + rxfe_wb::WB_MBOX_DATA_0A4, 0);
    mmio.write32(wb + rxfe_wb::WB_DCOC_BW_0A8, 0x0077_FFFF);
    mmio.write32(wb + wb_reg::WB_DCOC_0B0, 0x3800_0000);
    mmio.write32(wb + rxfe_wb::WB_ROT_CFG_0B4, 0x19);
    mmio.write32(wb + rxfe_wb::WB_WBPWR_CFG_0BC, 0x0300_0000);
    mmio.write32(wb + rxfe_wb::WB_WBPWR_LEN_0B8, 0x400);
    mmio.write32(wb + rxfe_wb::WB_WBPWR_EXTRA_0C8, 0);
    mmio.write32(wb + rxfe_wb::WB_WBPWR_CMD_0C4, 2);
    mmio.write32(wb + rxfe_wb::WB_PWR_TBL_0CC, 0);
    mmio.write32(wb + rxfe_wb::WB_PWR_TBL_0D0, 0);
    mmio.write32(wb + rxfe_wb::WB_PWR_TBL_0E4, 0);
    mmio.dmb();

    // NB0 soft-reset & decimation + 11-tap FIR programming (NEVER writes NB0 +0x080!)
    mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_074, 0);
    mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, 1);
    mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, 3);
    mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, 1);
    mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, 5);
    mmio.write32(nb0 + rxfe_nb::NB_CFG_00C, 0);
    mmio.write32(nb0 + rxfe_nb::NB_SRC_SEL_004, 2);
    mmio.write32(
        nb0 + rxfe_nb::NB_CH_CTRL_034,
        params.nb34_val | if agc_enable { 1 << 10 } else { 0 },
    );

    for (i, &tap) in params.taps.iter().enumerate() {
        mmio.write32(nb0 + rxfe_nb::NB_FIR_COEFF_BASE_03C + i * 4, tap);
    }
    mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_06C, 0);
    mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_070, 0);
    // Live NB0 power meter (`NB0 +0x88`)
    mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_074, 0x19);
    mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_07C, 0);
    mmio.write32(nb0 + rxfe_nb::NB_ROT_CFG_084, 0);
    mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_078, 0x30);
    mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_078, 0x08);
    mmio.write32(nb0 + rxfe_nb::NB_SAMP_CFG_0AC, 0x0000_0500);
    mmio.write32(nb0 + rxfe_nb::NB_CAP_EXTRA_0DC, 1);
    mmio.write32(nb0 + rxfe_nb::NB_CAP_CFG_0B0, 0);
    mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0C0, 0);
    mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0C4, 0);
    mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0C8, 0);
    mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0B8, 0);
    mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0BC, 0);
    mmio.write32(nb0 + rxfe_nb::NB_CH_CFG_014, 0x1400);
    mmio.write32(nb0 + rxfe_nb::NB_CH_EXTRA_01C, 0);
    mmio.write32(nb0 + rxfe_nb::NB_CH_MODE_018, 2);
    mmio.write32(nb0 + rxfe_nb::NB_CH_MODE_018, 8);
    mmio.write32(nb0 + rxfe_nb::NB_CH_CFG_024, 0);
    mmio.write32(nb0 + rxfe_nb::NB_CH_CAPTURE_0B4, 0x10);
    mmio.dmb();
}

/// Arm one finite 32B/64B-aligned `RXFE_BRDG` + `NB0` + `WB0` capture burst in the
/// silicon-proven 8-step `0xD44377EC` order.
pub fn arm_rxfe_burst<M: Mmio>(
    mmio: &M,
    view: SiliconAddrView,
    slot_addr: u32,
    pairs: u16,
    b4_mode: u32,
    brdg_poll_limit: u32,
) -> bool {
    let top = view.mss_addr(RXFE_BASE_PA + rxfe_top::SUBBLOCK_OFF);
    let wb = view.mss_addr(RXFE_BASE_PA + rxfe_wb::SUBBLOCK_OFF);
    let nb0 = view.mss_addr(RXFE_BASE_PA + rxfe_nb::SUBBLOCK_OFF);
    let brdg = view.mss_addr(RXFE_BASE_PA + rxfe_brdg::SUBBLOCK_OFF);

    // Step 1: Hold NB0 & immediately STOP WB0.
    let nb_c = (mmio.read32(nb0 + rxfe_nb::NB_CTRL_000) & 0x3) | 0x8;
    mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, nb_c);
    mmio.write32(nb0 + rxfe_nb::NB_SRC_SEL_004, 2);
    let wb_stop = (mmio.read32(wb + rxfe_wb::WB_CTRL_000) & 0xA3) | 0x50;
    mmio.write32(wb + rxfe_wb::WB_CTRL_000, wb_stop);
    mmio.write32(wb + rxfe_wb::WB_MODE_004, 1);
    mmio.dmb();

    // Step 2: Set NB0 +0x0B4 capture mode.
    let b4 = (mmio.read32(nb0 + rxfe_nb::NB_CH_CAPTURE_0B4) & 0x017F_FF80) | (b4_mode & 0xFF);
    mmio.write32(nb0 + rxfe_nb::NB_CH_CAPTURE_0B4, b4);

    // Step 3: Hold both paths + BRDG+0x4C flush + arm path 0.
    let hold = mmio.read32(brdg + rxfe_brdg::HOLD_ENABLE_040) & !3;
    mmio.write32(brdg + rxfe_brdg::HOLD_ENABLE_040, hold);
    mmio.write32(brdg + rxfe_brdg::HALT_04C, 0);
    let _ = mmio.read32(brdg + rxfe_brdg::HALT_04C);
    mmio.write32(brdg + rxfe_brdg::HALT_04C, 1);
    let _ = mmio.read32(brdg + rxfe_brdg::HALT_04C);
    mmio.dmb();
    for _ in 0..brdg_poll_limit {
        if (mmio.read32(brdg + rxfe_brdg::BUSY_048) & 3) == 0 {
            break;
        }
    }
    mmio.write32(brdg + rxfe_brdg::HALT_04C, 0);
    mmio.dmb();
    mmio.write32(brdg + rxfe_brdg::count_off(0), pairs as u32);
    mmio.write32(brdg + rxfe_brdg::dma_off(0), slot_addr);
    mmio.dmb();
    let arm = mmio.read32(brdg + rxfe_brdg::HOLD_ENABLE_040) | 1;
    mmio.write32(brdg + rxfe_brdg::HOLD_ENABLE_040, arm);
    mmio.dmb();

    // Step 4: Soft-reset & enable NB0.
    let r0 = (mmio.read32(nb0 + rxfe_nb::NB_CTRL_000) & 0xD) | 0x2;
    mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, r0);
    mmio.dmb();
    mmio.delay_us(1);
    let r1 = mmio.read32(nb0 + rxfe_nb::NB_CTRL_000) & 0xD;
    mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, r1);
    let r2 = (mmio.read32(nb0 + rxfe_nb::NB_CTRL_000) & 0x3) | 0x4;
    mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, r2);
    mmio.write32(nb0 + rxfe_nb::NB_SRC_SEL_004, 2);

    // Step 5: Program NB0 immediate capture window + strobe TOP+0x98.
    let win_len = ((((pairs.saturating_sub(1)) as u32) & 0xFFFF) << 2) | 1;
    mmio.write32(nb0 + rxfe_nb::NB_CAP_CFG_0B0, win_len);
    mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0B8, 0);
    mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0BC, 0);
    let _ = mmio.read32(nb0 + rxfe_nb::NB_CAP_CFG_0B0);
    mmio.write32(top + rxfe_top::TOP_CFG_098, 1);

    // Step 6: WB0 mailbox doorbell.
    mmio.write32(wb + rxfe_wb::WB_MBOX_DATA_0A4, 0);
    let db = (mmio.read32(wb + rxfe_wb::WB_CTRL_000) & 0xDF) | 0x20;
    mmio.write32(wb + rxfe_wb::WB_CTRL_000, db);

    // Step 7: Immediately START WB0.
    let wb_start = (mmio.read32(wb + rxfe_wb::WB_CTRL_000) & 0xA3) | 0x48;
    mmio.write32(wb + rxfe_wb::WB_CTRL_000, wb_start);
    mmio.write32(wb + rxfe_wb::WB_MODE_004, 1);

    // Step 8: Start NB0 live power meter AFTER Step 4 NB0 soft-reset.
    mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_074, 0x19);
    mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_078, 0x30);
    mmio.write32(nb0 + rxfe_nb::NB_ROT_DCOC_078, 0x08);
    mmio.dmb();
    true
}

/// Start WB0 and arm the continuous 2048-pair (8 KiB) `MSS_SHARED_MEM` circular
/// `RXFE_BRDG` ring at `sram_pa` (normally [`RXFE_SRAM_RING_PA`] = `0x0460_6200`),
/// spin-waiting (bounded to 10 ms via `QTMR_F0`) for hardware to write `SRAM[1024]`
/// to anchor the software cursor to 19.2 MHz `UNIV_STMR`.
///
/// Returns the 22-bit `UNIV_STMR +0x08` timestamp at anchor time.
pub fn arm_rxfe_sram_ring<M: Mmio>(
    mmio: &M,
    view: SiliconAddrView,
    sram_pa: usize,
    brdg_poll_limit: u32,
) -> u32 {
    let wb = view.mss_addr(RXFE_BASE_PA + rxfe_wb::SUBBLOCK_OFF);
    let nb0 = view.mss_addr(RXFE_BASE_PA + rxfe_nb::SUBBLOCK_OFF);
    let brdg = view.mss_addr(RXFE_BASE_PA + rxfe_brdg::SUBBLOCK_OFF);
    let sram_base = view.mss_addr(sram_pa);
    let qtmr_lo = view.mss_addr(qtmr_reg::PA_BASE + qtmr_reg::CNTPCT_LO);

    // 1. Start WB0 from reset with `0xE9` so WB0 enters RUNNING.
    mmio.write32(wb + rxfe_wb::WB_MBOX_DATA_0A4, 0);
    let db = (mmio.read32(wb + rxfe_wb::WB_CTRL_000) & 0xDF) | 0x20;
    mmio.write32(wb + rxfe_wb::WB_CTRL_000, db);
    let wb_e9 = (mmio.read32(wb + rxfe_wb::WB_CTRL_000) & 0xA3) | 0x48;
    mmio.write32(wb + rxfe_wb::WB_CTRL_000, wb_e9);
    mmio.write32(wb + rxfe_wb::WB_MODE_004, 1);
    mmio.dmb();
    mmio.delay_us(50);

    // 2. Halt BRDG, configure continuous 2048-pair ring (`0x0F60_0800`), sentinel-fill SRAM.
    mmio.write32(brdg + rxfe_brdg::HOLD_ENABLE_040, 0);
    mmio.write32(brdg + rxfe_brdg::HALT_04C, 0);
    let _ = mmio.read32(brdg + rxfe_brdg::HALT_04C);
    mmio.write32(brdg + rxfe_brdg::HALT_04C, 1);
    for _ in 0..brdg_poll_limit {
        if (mmio.read32(brdg + rxfe_brdg::BUSY_048) & 3) == 0 {
            break;
        }
    }
    mmio.write32(brdg + rxfe_brdg::HALT_04C, 0);
    mmio.write32(nb0 + rxfe_nb::NB_CAP_CFG_0B0, 0);
    mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0B8, 0);
    mmio.write32(nb0 + rxfe_nb::NB_CAP_WIN_0BC, 0);
    mmio.write32(nb0 + rxfe_nb::NB_CH_CAPTURE_0B4, 0x03);
    mmio.write32(brdg + rxfe_brdg::count_off(0), 0x0F60_0800);
    mmio.write32(brdg + rxfe_brdg::dma_off(0), sram_pa as u32);
    for i in 0..2048usize {
        mmio.write32(sram_base + (i << 2), 0xDEAD_BEEF);
    }
    mmio.dmb();

    // 3. Enable BRDG, soft-reset + start NB0, switch WB0 to continuous `0xC5`.
    mmio.write32(brdg + rxfe_brdg::HOLD_ENABLE_040, 1);
    let r0 = (mmio.read32(nb0 + rxfe_nb::NB_CTRL_000) & 0xD) | 0x2;
    mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, r0);
    mmio.delay_us(2);
    mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, r0 & 0xD);
    mmio.write32(nb0 + rxfe_nb::NB_CTRL_000, 5);
    mmio.write32(nb0 + rxfe_nb::NB_SRC_SEL_004, 2);
    let wb_c5 = (mmio.read32(wb + rxfe_wb::WB_CTRL_000) & 0x83) | 0x44;
    mmio.write32(wb + rxfe_wb::WB_CTRL_000, wb_c5);
    mmio.write32(wb + rxfe_wb::WB_MODE_004, 1);
    mmio.dmb();

    // 4. Spin-wait (bounded to 10 ms via 19.2 MHz QTMR_F0) until hardware writes SRAM[1024].
    let probe_addr = sram_base + (1024 << 2);
    let qtmr_start = mmio.read32(qtmr_lo);
    let mut guard = 0u32;
    while mmio.read32(probe_addr) == 0xDEAD_BEEF && guard < 2_000_000 {
        if mmio.read32(qtmr_lo).wrapping_sub(qtmr_start) > 192_000 {
            break;
        }
        guard += 1;
        core::hint::spin_loop();
    }
    mmio.read32(view.mss_addr(UNIV_STMR_BASE_PA + 0x08)) & 0x3F_FFFF
}

/// Cleanly stop `RXFE_WB0`, `RXFE_BRDG`, and `RXFE_NB0`.
pub fn stop_rxfe_chain<M: Mmio>(mmio: &M, view: SiliconAddrView) {
    let wb = view.mss_addr(RXFE_BASE_PA + rxfe_wb::SUBBLOCK_OFF);
    let nb0 = view.mss_addr(RXFE_BASE_PA + rxfe_nb::SUBBLOCK_OFF);
    let brdg = view.mss_addr(RXFE_BASE_PA + rxfe_brdg::SUBBLOCK_OFF);
    let mut bus = RxfeBusAdapter(mmio);
    bus.write32(wb + rxfe_wb::WB_CMD_EN_040, 1);
    bus.write32(wb + rxfe_wb::WB_CMD_ARG_044, 0);
    bus.write32(wb + rxfe_wb::WB_CMD_03C, rxfe_wb::CMD_STOP);
    bus.write32(brdg + rxfe_brdg::HOLD_ENABLE_040, 0);
    bus.write32(nb0 + rxfe_nb::NB_CH_POWER_028, 0);
}
