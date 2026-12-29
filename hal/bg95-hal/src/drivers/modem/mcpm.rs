//! MDM9205 `MODEM_TOP` / `MCPM` cold power-up, PLLs (`MPLL2` 480 MHz, `MPLL1`
//! 460.8 MHz), clock branches, `SHARED_MEM` GDSC, TLMM RFFE/GRFC pinmux, and
//! CCS Cortex-M3 WFI parking.
//!
//! 100% silicon-proven cold-boot bring-up sequence, generic over [`Mmio`] so it
//! runs on Hexagon bare-metal and can be unit-tested on host.

use bg95_pac::offsets::a7::{gcc as gcc_reg, tlmm as tlmm_reg};
use bg95_pac::offsets::dsp::{
    demback_brdg as demback_brdg_reg, mcdma as mcdma_reg, mss_perph as perph_reg,
    mss_rffe_clk as rffe_clk_reg, mtc_brdg as mtc_brdg_reg, mtc_ccs as ccs_pdmem_reg,
    mtc_clk as mtc_clk_reg, mtc_control as ccs_reg, nav_top as nav_reg,
    qdsp6ss_pub as q6pub_reg, univ_stmr as stmr_reg,
};
use bg95_rf::rxfe_tx_silicon::SiliconAddrView;

use crate::mmio::Mmio;

#[inline]
fn wr<M: Mmio>(m: &M, addr: usize, val: u32) {
    m.write32(addr, val);
    m.dmb();
}

#[inline]
fn enable_cbcr<M: Mmio>(m: &M, addr: usize) {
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
}

/// Execute the silicon-proven MDM9205 `MODEM_TOP` / `MCPM` cold power-up sequence:
///
/// * **Phase 0**: verify GCC MSS fabric clocks (`0x0184_9000..08`)
/// * **Phase 1**: lock `MPLL2` (Q6 480 MHz) + `MPLL1` (Modem 460.8 MHz) & `MSS_CFG_BUS`
/// * **Phase 2**: 10-step `MCPM` cold power-up (`MSS_POWER`, `CLAMP_MEM`, `MEM_SLP_CNTL`,
///   `CLAMP_IO`, `MSS_ENABLE`, MSS bus CBCRs, `MODEM_NAV_MODE_SEL`, `MTC`, `MCDMA`,
///   `MTC_BRDG`, `DEMBACK_BRDG`, `UNIV_STMR`, `clk_AXI`, `RFC`, `RFFE`)
/// * **Phase 3**: `clk_adc` (115.2 MHz), `clk_bus_nav`, `clk_l1s_mem`/`clk_silver` (153.6 MHz),
///   `SHARED_MEM` GDSC (`0x0420_1A90`), `Q6SS_PUB+0x420`, and `clk_bus_combodac_comp`
/// * **Phase 4**: TLMM RFFE0/RFFE1/GRFC pinmux (GPIO 53..61)
/// * **Phase 5**: Park CCS Cortex-M3 in a 5-word Thumb-2 WFI loop at `PDMEM 0x0430_0000`,
///   release all 12 CCS reset bits (`0x0431_FC04 = 0xFFF`), and initialize RFFE rate muxes.
///
/// `on_stage` is called with monotonic stage codes (`0x3000..=0x302F`) for
/// boot-progress telemetry (pass `|_| {}` if unused).
///
/// Strictly RX-safe: NEVER enables TX/TXDAC clocks (`0x0418_11F4/11F8`).
pub fn bringup_modem_top_mcpm<M: Mmio, F: FnMut(u32)>(
    mmio: &M,
    view: SiliconAddrView,
    mut on_stage: F,
) {
    let gcc = view.gcc_addr(gcc_reg::BASE);
    let pub_b = view.mss_addr(q6pub_reg::PA_BASE);
    let perph = view.mss_addr(perph_reg::PA_BASE);
    let mtc = view.mss_addr(mtc_clk_reg::PA_BASE);
    let mcdma = view.mss_addr(mcdma_reg::PA_BASE);
    let mtc_brdg = view.mss_addr(mtc_brdg_reg::PA_BASE);

    // --- Phase 0: Verify GCC MSS fabric CBCRs (0x0184_9000..08) ---
    on_stage(0x3000);
    enable_cbcr(mmio, gcc + gcc_reg::GCC_MSS_CFG_AHB_CBCR);
    enable_cbcr(mmio, gcc + gcc_reg::GCC_MSS_Q6_BIMC_AXI_CBCR);
    enable_cbcr(mmio, gcc + gcc_reg::GCC_MSS_CBCR_049008);

    // --- Phase 1: MPLL2 (Q6 480 MHz) + MPLL1 (Modem 460.8 MHz) ---
    on_stage(0x3001);
    wr(mmio, pub_b + q6pub_reg::QDSP6SS_PLL_CONFIG_CTL, 0x4001_055B);
    wr(mmio, perph + perph_reg::MPLL1_CONFIG_CTL, 0x4001_566D);
    wr(mmio, pub_b + q6pub_reg::QDSP6SS_PLL_USER_CTL_U, 0x0000_0004);
    wr(mmio, pub_b + q6pub_reg::QDSP6SS_PLL_TEST_CTL, 0x0000_0000);
    wr(mmio, pub_b + q6pub_reg::QDSP6SS_PLL_TEST_CTL_U, 0x0040_0006);
    wr(mmio, perph + perph_reg::MPLL1_TEST_CTL, 0x0000_0000);

    // MPLL2 (480 MHz)
    on_stage(0x3002);
    wr(mmio, pub_b + q6pub_reg::QDSP6SS_PLL_L_VAL, 0x19);
    let t = (mmio.read32(pub_b + q6pub_reg::QDSP6SS_PLL_USER_CTL_U) & 0xFFFF) | 0x001C_0000;
    wr(mmio, pub_b + q6pub_reg::QDSP6SS_PLL_USER_CTL_U, t & !0x800);
    wr(mmio, pub_b + q6pub_reg::QDSP6SS_PLL_ALPHA, 0);
    let a = mmio.read32(pub_b + q6pub_reg::QDSP6SS_PLL_USER_CTL) & !0xFF;
    wr(mmio, pub_b + q6pub_reg::QDSP6SS_PLL_USER_CTL, a);
    let u = (mmio.read32(pub_b + q6pub_reg::QDSP6SS_PLL_CONFIG) & !0x0100_7F00) | 0x0020_0000;
    wr(mmio, pub_b + q6pub_reg::QDSP6SS_PLL_CONFIG, u);
    let m2 = mmio.read32(pub_b + q6pub_reg::QDSP6SS_PLL_MODE) | (1 << 1);
    wr(mmio, pub_b + q6pub_reg::QDSP6SS_PLL_MODE, m2);
    mmio.delay_us(5);
    wr(mmio, pub_b + q6pub_reg::QDSP6SS_PLL_MODE, m2 | (1 << 2));
    mmio.delay_us(50);
    for _ in 0..200u32 {
        if (mmio.read32(pub_b + q6pub_reg::QDSP6SS_PLL_MODE) & 0x8000_0000) != 0 {
            break;
        }
        mmio.delay_us(5);
    }
    let u = mmio.read32(pub_b + q6pub_reg::QDSP6SS_PLL_CONFIG) | 1;
    wr(mmio, pub_b + q6pub_reg::QDSP6SS_PLL_CONFIG, u);
    let m2 = mmio.read32(pub_b + q6pub_reg::QDSP6SS_PLL_MODE) | 1;
    wr(mmio, pub_b + q6pub_reg::QDSP6SS_PLL_MODE, m2);
    let cfg = (mmio.read32(pub_b + q6pub_reg::QDSP6SS_CORE_CFG_RCGR) & !0x71F) | 0x101;
    wr(mmio, pub_b + q6pub_reg::QDSP6SS_CORE_CFG_RCGR, cfg);
    let cmd = mmio.read32(pub_b + q6pub_reg::QDSP6SS_CORE_CMD_RCGR) | 1;
    wr(mmio, pub_b + q6pub_reg::QDSP6SS_CORE_CMD_RCGR, cmd);
    for _ in 0..200u32 {
        if (mmio.read32(pub_b + q6pub_reg::QDSP6SS_CORE_CMD_RCGR) & 1) == 0 {
            break;
        }
        mmio.delay_us(1);
    }

    // MPLL1 (460.8 MHz — parent for MSS_CFG_BUS, AXI, RFC, RFFE, RXFE)
    on_stage(0x3003);
    wr(mmio, perph + perph_reg::MPLL1_L_VAL, 0x30);
    let m = mmio.read32(perph + perph_reg::MPLL1_M_VAL) & !0x7_FFFF;
    wr(mmio, perph + perph_reg::MPLL1_M_VAL, m);
    let n = mmio.read32(perph + perph_reg::MPLL1_N_VAL) & !0x7_FFFF;
    wr(mmio, perph + perph_reg::MPLL1_N_VAL, n);
    let u1 = (mmio.read32(perph + perph_reg::MPLL1_USER_CTL) & !0x0100_1300) | 0x100;
    wr(mmio, perph + perph_reg::MPLL1_USER_CTL, u1);
    let m1 = mmio.read32(perph + perph_reg::MPLL1_MODE) | (1 << 1);
    wr(mmio, perph + perph_reg::MPLL1_MODE, m1);
    mmio.delay_us(5);
    wr(mmio, perph + perph_reg::MPLL1_MODE, m1 | (1 << 2));
    mmio.delay_us(50);
    for _ in 0..200u32 {
        if (mmio.read32(perph + perph_reg::MPLL1_STATUS) & 0x10000) != 0 {
            break;
        }
        mmio.delay_us(5);
    }
    let u1 = mmio.read32(perph + perph_reg::MPLL1_USER_CTL) | 0x0B;
    wr(mmio, perph + perph_reg::MPLL1_USER_CTL, u1);
    let m1 = mmio.read32(perph + perph_reg::MPLL1_MODE) | 1;
    wr(mmio, perph + perph_reg::MPLL1_MODE, m1);

    // MSS_CFG_BUS -> 38.4 MHz (MPLL1 / 12)
    on_stage(0x3004);
    let cfg = (mmio.read32(perph + perph_reg::CLK_CONFIG_BUS_CFG_RCGR) & !0x71F) | 0x117;
    wr(mmio, perph + perph_reg::CLK_CONFIG_BUS_CFG_RCGR, cfg);
    let cmd = mmio.read32(perph + perph_reg::CLK_CONFIG_BUS_CMD_RCGR) | 1;
    wr(mmio, perph + perph_reg::CLK_CONFIG_BUS_CMD_RCGR, cmd);
    for _ in 0..200u32 {
        if (mmio.read32(perph + perph_reg::CLK_CONFIG_BUS_CMD_RCGR) & 1) == 0 {
            break;
        }
        mmio.delay_us(1);
    }

    // --- Phase 2: 10-step MCPM cold power-up of MODEM_TOP ---
    on_stage(0x3010);
    wr(mmio, perph + perph_reg::MSS_POWER, 1);
    for _ in 0..100u32 {
        if (mmio.read32(perph + perph_reg::MSS_POWER) & 0x10000) != 0 {
            break;
        }
        mmio.delay_us(1);
    }

    on_stage(0x3011);
    let cm = mmio.read32(perph + perph_reg::MSS_CLAMP_MEM) & 0x6;
    wr(mmio, perph + perph_reg::MSS_CLAMP_MEM, cm);
    let cm = (mmio.read32(perph + perph_reg::MSS_CLAMP_MEM) & 0x5) | 0x2;
    wr(mmio, perph + perph_reg::MSS_CLAMP_MEM, cm);

    on_stage(0x3012);
    let s = (mmio.read32(perph + perph_reg::MSS_MEM_SLP_CNTL) & 0x20200) | (1 << 8);
    wr(mmio, perph + perph_reg::MSS_MEM_SLP_CNTL, s);
    mmio.delay_us(3);
    let s = (mmio.read32(perph + perph_reg::MSS_MEM_SLP_CNTL) & 0x20100) | (1 << 9);
    wr(mmio, perph + perph_reg::MSS_MEM_SLP_CNTL, s);
    mmio.delay_us(3);
    let s = (mmio.read32(perph + perph_reg::MSS_MEM_SLP_CNTL) & 0x300) | (1 << 17);
    wr(mmio, perph + perph_reg::MSS_MEM_SLP_CNTL, s);
    mmio.delay_us(3);

    on_stage(0x3013);
    let ci = mmio.read32(perph + perph_reg::MSS_CLAMP_IO) & 0xFE;
    wr(mmio, perph + perph_reg::MSS_CLAMP_IO, ci);
    let ci = mmio.read32(perph + perph_reg::MSS_CLAMP_IO) & 0xEF;
    wr(mmio, perph + perph_reg::MSS_CLAMP_IO, ci);
    let ci = mmio.read32(perph + perph_reg::MSS_CLAMP_IO) & 0xFB;
    wr(mmio, perph + perph_reg::MSS_CLAMP_IO, ci);
    let ci = (mmio.read32(perph + perph_reg::MSS_CLAMP_IO) & 0xBF) | 0x40;
    wr(mmio, perph + perph_reg::MSS_CLAMP_IO, ci);

    on_stage(0x3014);
    let bcr = mmio.read32(perph + perph_reg::CLK_BUS_NC_HM_BRIDGE_BCR) & !1;
    wr(mmio, perph + perph_reg::CLK_BUS_NC_HM_BRIDGE_BCR, bcr);
    enable_cbcr(mmio, perph + perph_reg::CLK_BUS_NC_HM_BRIDGE_CBCR);

    on_stage(0x3015);
    let en = (mmio.read32(perph + perph_reg::MCPM_ENABLE) & 0x8000_0000) | 1;
    wr(mmio, perph + perph_reg::MCPM_ENABLE, en);
    mmio.delay_us(2);

    on_stage(0x3016);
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
        enable_cbcr(mmio, perph + off);
    }

    on_stage(0x3017);
    wr(mmio, perph + perph_reg::MODEM_NAV_MODE_SEL, 1);

    // ConfigBus bump -> 76.8 MHz (MPLL1 / 6)
    let cfg = (mmio.read32(perph + perph_reg::CLK_CONFIG_BUS_CFG_RCGR) & !0x71F) | 0x10B;
    wr(mmio, perph + perph_reg::CLK_CONFIG_BUS_CFG_RCGR, cfg);
    let cmd = mmio.read32(perph + perph_reg::CLK_CONFIG_BUS_CMD_RCGR) | 1;
    wr(mmio, perph + perph_reg::CLK_CONFIG_BUS_CMD_RCGR, cmd);
    for _ in 0..200u32 {
        if (mmio.read32(perph + perph_reg::CLK_CONFIG_BUS_CMD_RCGR) & 1) == 0 {
            break;
        }
        mmio.delay_us(1);
    }

    // MTC + MCDMA + MTC_BRDG + DEMBACK_BRDG
    on_stage(0x3018);
    wr(mmio, mtc + mtc_clk_reg::MTC_ENABLE_000, 1);
    mmio.delay_us(2);
    wr(mmio, mtc + mtc_clk_reg::CLK_EN_014, 0x0000_0003);
    wr(mmio, mcdma + mcdma_reg::MCDMA_CFG_09C, 1);
    mmio.delay_us(1);
    wr(mmio, mcdma + mcdma_reg::MCDMA_ENABLE, 1);
    mmio.delay_us(1);
    wr(mmio, mtc_brdg + mtc_brdg_reg::BRDG_EN_00C, 1);
    wr(mmio, mtc_brdg + mtc_brdg_reg::BRDG_EN_010, 1);
    wr(mmio, mtc_brdg + mtc_brdg_reg::BRDG_CFG_008, 0);
    wr(mmio, mtc_brdg + mtc_brdg_reg::BRDG_CFG_008, 7);
    let b0 = (mmio.read32(mtc_brdg + mtc_brdg_reg::BRDG_CTRL_000) & 2) | 1;
    wr(mmio, mtc_brdg + mtc_brdg_reg::BRDG_CTRL_000, b0);
    let demback_brdg = view.mss_addr(demback_brdg_reg::PA_BASE);
    wr(mmio, demback_brdg + demback_brdg_reg::BRDG_EN_090, 1);

    // UNIV_STMR
    on_stage(0x3019);
    let stmr = view.mss_addr(stmr_reg::PA_BASE);
    wr(mmio, stmr + stmr_reg::STMR_CTRL_000, 1);
    wr(mmio, stmr + stmr_reg::STMR_CFG_004, 1);
    wr(mmio, stmr + stmr_reg::STMR_SYNC_00C, 1);
    mmio.delay_us(1);
    for _ in 0..100u32 {
        if (mmio.read32(stmr + stmr_reg::STMR_SYNC_STAT_014) & 1) == 0 {
            break;
        }
        mmio.delay_us(1);
    }

    // clk_AXI (92.16 MHz = MPLL1 / 5) + clk_modem_axi_cbc
    on_stage(0x301A);
    wr(mmio, perph + perph_reg::CLK_AXI_CFG_RCGR, 0x109);
    let cmd = (mmio.read32(perph + perph_reg::CLK_AXI_CMD_RCGR) & 0x8000_0002) | 1;
    wr(mmio, perph + perph_reg::CLK_AXI_CMD_RCGR, cmd);
    for _ in 0..200u32 {
        if (mmio.read32(perph + perph_reg::CLK_AXI_CMD_RCGR) & 1) == 0 {
            break;
        }
        mmio.delay_us(1);
    }
    let bcr = mmio.read32(perph + perph_reg::CLK_MODEM_AXI_BCR) & 0x8000_0000;
    wr(mmio, perph + perph_reg::CLK_MODEM_AXI_BCR, bcr);
    wr(mmio, perph + perph_reg::CLK_MODEM_AXI_CBCR, 1);
    for _ in 0..200u32 {
        if (mmio.read32(perph + perph_reg::CLK_MODEM_AXI_CBCR) & 0x8000_0000) == 0 {
            break;
        }
        mmio.delay_us(1);
    }

    // RFC clocks + clk_{two,one,half}_xo_cbc
    on_stage(0x301B);
    wr(mmio, perph + perph_reg::CLK_RFC_CFG_RCGR, 0x117);
    let cmd = (mmio.read32(perph + perph_reg::CLK_RFC_CMD_RCGR) & 0x8000_0002) | 1;
    wr(mmio, perph + perph_reg::CLK_RFC_CMD_RCGR, cmd);
    for _ in 0..200u32 {
        if (mmio.read32(perph + perph_reg::CLK_RFC_CMD_RCGR) & 1) == 0 {
            break;
        }
        mmio.delay_us(1);
    }
    let mut r = (mmio.read32(perph + perph_reg::CLK_RFFE_DIV_CTL) & 0xFF0) | 1;
    wr(mmio, perph + perph_reg::CLK_RFFE_DIV_CTL, r);
    r = (mmio.read32(perph + perph_reg::CLK_RFFE_DIV_CTL) & 0xC3F) | 0xC0;
    wr(mmio, perph + perph_reg::CLK_RFFE_DIV_CTL, r);
    r = (mmio.read32(perph + perph_reg::CLK_RFFE_DIV_CTL) & 0xFEF) | 0x10;
    wr(mmio, perph + perph_reg::CLK_RFFE_DIV_CTL, r);
    r = (mmio.read32(perph + perph_reg::CLK_RFFE_DIV_CTL) & 0xBFF) | 0x400;
    wr(mmio, perph + perph_reg::CLK_RFFE_DIV_CTL, r);
    let bcr = mmio.read32(perph + perph_reg::CLK_XO_BCR) & 0x8000_0000;
    wr(mmio, perph + perph_reg::CLK_XO_BCR, bcr);
    enable_cbcr(mmio, perph + perph_reg::CLK_TWO_XO_CBCR);
    enable_cbcr(mmio, perph + perph_reg::CLK_ONE_XO_CBCR);
    enable_cbcr(mmio, perph + perph_reg::CLK_HALF_XO_CBCR);

    // RFFE clock
    on_stage(0x301C);
    wr(mmio, perph + perph_reg::CLK_RFC_CFG_RCGR, 0x217);
    let cmd = (mmio.read32(perph + perph_reg::CLK_RFC_CMD_RCGR) & 0x8000_0002) | 1;
    wr(mmio, perph + perph_reg::CLK_RFC_CMD_RCGR, cmd);
    for _ in 0..200u32 {
        if (mmio.read32(perph + perph_reg::CLK_RFC_CMD_RCGR) & 1) == 0 {
            break;
        }
        mmio.delay_us(1);
    }
    r = (mmio.read32(perph + perph_reg::CLK_RFFE_DIV_CTL) & 0xFF0) | 3;
    wr(mmio, perph + perph_reg::CLK_RFFE_DIV_CTL, r);
    r = (mmio.read32(perph + perph_reg::CLK_RFFE_DIV_CTL) & 0xC3F) | 0x40;
    wr(mmio, perph + perph_reg::CLK_RFFE_DIV_CTL, r);
    r = (mmio.read32(perph + perph_reg::CLK_RFFE_DIV_CTL) & 0xFEF) | 0x10;
    wr(mmio, perph + perph_reg::CLK_RFFE_DIV_CTL, r);
    r = (mmio.read32(perph + perph_reg::CLK_RFFE_DIV_CTL) & 0xBFF) | 0x400;
    wr(mmio, perph + perph_reg::CLK_RFFE_DIV_CTL, r);

    // --- Phase 3: RXFE / MANTICORE_ADC clk_adc (115.2 MHz = MPLL1 / 4) ---
    on_stage(0x3020);
    wr(mmio, perph + perph_reg::CLK_ADC_CFG_RCGR, 0x107);
    let cmd = (mmio.read32(perph + perph_reg::CLK_ADC_CMD_RCGR) & 0x8000_0000) | 0x3;
    wr(mmio, perph + perph_reg::CLK_ADC_CMD_RCGR, cmd);
    for _ in 0..50u32 {
        if (mmio.read32(perph + perph_reg::CLK_ADC_CMD_RCGR) & 1) == 0 {
            break;
        }
        mmio.delay_us(5);
    }
    let bcr = mmio.read32(perph + perph_reg::CLK_ADC_BCR) & 0x8000_0000;
    wr(mmio, perph + perph_reg::CLK_ADC_BCR, bcr);
    let cbcr = (mmio.read32(perph + perph_reg::CLK_ADC_CBCR) & 0x8000_0000) | 1;
    wr(mmio, perph + perph_reg::CLK_ADC_CBCR, cbcr);
    for _ in 0..100u32 {
        if (mmio.read32(perph + perph_reg::CLK_ADC_CBCR) & 0x8000_0000) == 0 {
            break;
        }
        mmio.delay_us(1);
    }

    // clk_bus_nav + clk_l1s_mem/clk_silver + SHARED_MEM GDSC + Q6SS_PUB+0x420 + combodac_comp
    on_stage(0x3024);
    wr(mmio, mcdma + mcdma_reg::MCDMA_CFG_09C, 1);
    wr(mmio, mcdma + mcdma_reg::MCDMA_ENABLE, 1);
    wr(mmio, perph + perph_reg::CLK_BUS_NAV_BCR, 0);
    enable_cbcr(mmio, perph + perph_reg::CLK_BUS_NAV_CBCR);
    wr(mmio, perph + perph_reg::MODEM_NAV_MODE_SEL, 1);
    wr(mmio, perph + perph_reg::CLK_L1S_MEM_CFG_RCGR, 0x0000_0105);
    let l1s_cmd = (mmio.read32(perph + perph_reg::CLK_L1S_MEM_CMD_RCGR) & 0x8000_0002) | 0x3;
    wr(mmio, perph + perph_reg::CLK_L1S_MEM_CMD_RCGR, l1s_cmd);
    for _ in 0..200u32 {
        if (mmio.read32(perph + perph_reg::CLK_L1S_MEM_CMD_RCGR) & 1) == 0 {
            break;
        }
        mmio.delay_us(1);
    }
    let bcr_silv = mmio.read32(perph + perph_reg::CLK_SILVER_BCR) & !1;
    wr(mmio, perph + perph_reg::CLK_SILVER_BCR, bcr_silv);
    enable_cbcr(mmio, perph + perph_reg::CLK_SILVER_CBCR);

    wr(mmio, perph + perph_reg::SHARED_MEM_GDSC_CFG, 0);
    let s0 = (mmio.read32(perph + perph_reg::SHARED_MEM_GDSC_CR) & 0x8000_70F1) | 0x0F00;
    wr(mmio, perph + perph_reg::SHARED_MEM_GDSC_CR, s0);
    let s1 = (mmio.read32(perph + perph_reg::SHARED_MEM_GDSC_CR) & 0x8000_7F01) | 0x00F0;
    wr(mmio, perph + perph_reg::SHARED_MEM_GDSC_CR, s1);
    let s2 = (mmio.read32(perph + perph_reg::SHARED_MEM_GDSC_CR) & 0x8000_7FF0) | 0x0001;
    wr(mmio, perph + perph_reg::SHARED_MEM_GDSC_CR, s2);

    let nav_top = view.mss_addr(nav_reg::PA_BASE);
    let _ = mmio.read32(nav_top + nav_reg::NAV_RST_CLAMP_128);
    wr(mmio, nav_top + nav_reg::NAV_RST_CLAMP_128, 0);
    let g0 = (mmio.read32(nav_top + nav_reg::GDSCR) & 0xF80F_FFFF) | 0x0030_0000;
    wr(mmio, nav_top + nav_reg::GDSCR, g0);
    let g1 = (mmio.read32(nav_top + nav_reg::GDSCR) & 0xF8F0_FFFF) | 0x0003_0000;
    wr(mmio, nav_top + nav_reg::GDSCR, g1);
    let g2 = (mmio.read32(nav_top + nav_reg::GDSCR) & 0xF8FF_0FFF) | 0x0000_6000;
    wr(mmio, nav_top + nav_reg::GDSCR, g2);
    let g3 = mmio.read32(nav_top + nav_reg::GDSCR) & 0xF8FF_FFFE;
    wr(mmio, nav_top + nav_reg::GDSCR, g3);
    for _ in 0..500u32 {
        if (mmio.read32(nav_top + nav_reg::GDSCR) & 0x8000_0000) != 0 {
            break;
        }
        mmio.delay_us(1);
    }

    let pub420 = (mmio.read32(pub_b + q6pub_reg::QDSP6SS_SHARED_MEM_CBCR) & 0x8000_0000) | 1;
    wr(mmio, pub_b + q6pub_reg::QDSP6SS_SHARED_MEM_CBCR, pub420);
    for _ in 0..200u32 {
        if (mmio.read32(perph + perph_reg::SHARED_MEM_GDSC_CR) & 0x8000_0000) == 0 {
            break;
        }
        mmio.delay_us(1);
    }
    enable_cbcr(mmio, perph + perph_reg::CLK_BUS_COMBODAC_COMP_CBCR);

    // --- Phase 4: TLMM RFFE0/RFFE1/GRFC GPIO pinmux (GPIO 53..61) ---
    on_stage(0x3028);
    let gpio_cfg =
        |pin: usize| tlmm_reg::BASE + tlmm_reg::GPIO_CFG + pin * tlmm_reg::GPIO_CFG_STRIDE;
    wr(mmio, gpio_cfg(53), 0x0000_0285); // rffe1_clk  (Bus 0, FUNC=1, PD, 6mA, OE=1)
    wr(mmio, gpio_cfg(54), 0x0000_0285); // rffe1_data (Bus 0, FUNC=1, PD, 6mA, OE=1)
    wr(mmio, gpio_cfg(55), 0x0000_0205); // rffe2_clk  (Bus 1, FUNC=1, PD, 2mA, OE=1)
    wr(mmio, gpio_cfg(56), 0x0000_0205); // rffe2_data (Bus 1, FUNC=1, PD, 2mA, OE=1)
    wr(mmio, gpio_cfg(57), 0x0000_0205); // grfc[0]
    wr(mmio, gpio_cfg(58), 0x0000_0205); // grfc[1]
    wr(mmio, gpio_cfg(59), 0x0000_0205); // grfc[2]
    wr(mmio, gpio_cfg(60), 0x0000_0205); // grfc[3]
    wr(mmio, gpio_cfg(61), 0x0000_0205); // grfc[4]

    // --- Phase 5: Park CCS Cortex-M3 in WFI & release all 12 CCS reset bits (0xFFF) ---
    on_stage(0x302A);
    let ccs_pdmem = view.mss_addr(ccs_pdmem_reg::PA_BASE);
    let ccs_ctrl = view.mss_addr(ccs_reg::PA_BASE);
    wr(mmio, ccs_ctrl + ccs_reg::CCS_RESET_CTRL, 0x0000_0000);
    wr(mmio, ccs_pdmem + 0x00, 0x0000_75C0); // Initial MSP
    wr(mmio, ccs_pdmem + 0x04, 0x0000_0011); // Reset_Handler -> 0x10 | Thumb
    wr(mmio, ccs_pdmem + 0x08, 0x0000_0011); // NMI -> WFI
    wr(mmio, ccs_pdmem + 0x0C, 0x0000_0011); // HardFault -> WFI
    wr(mmio, ccs_pdmem + 0x10, 0xE7FD_BF30); // Thumb-2: wfi; b.n .-2
    wr(mmio, ccs_ctrl + ccs_reg::CCS_RESET_CTRL, 0x0000_0FFF);
    mmio.delay_us(5);

    // Init RFFE0/RFFE1 bus clock-rate muxes to safe slow rate & wait for bit 31 == 0.
    on_stage(0x302C);
    let rffe_rate0 = ccs_ctrl + ccs_reg::CCS_RFFE_M_RATE_CFG;
    let rffe_rate1 = ccs_ctrl + ccs_reg::CCS_RFFE_M_RATE_CFG + ccs_reg::CCS_RFFE_M_RATE_CFG_STRIDE;
    wr(mmio, rffe_rate0, 0);
    wr(mmio, rffe_rate1, 0);
    wr(mmio, ccs_ctrl + ccs_reg::CCS_RFFE_AUX_RATE_CFG, 0);
    for _ in 0..200u32 {
        let r0 = mmio.read32(rffe_rate0);
        let r1 = mmio.read32(rffe_rate1);
        if ((r0 | r1) & 0x8000_0000) == 0 {
            break;
        }
        mmio.delay_us(1);
    }
    for bus in 0..ccs_reg::CCS_RFFE_M_CFG_COUNT {
        wr(
            mmio,
            ccs_ctrl + ccs_reg::CCS_RFFE_M_CFG + bus * ccs_reg::CCS_RFFE_M_CFG_STRIDE,
            0,
        );
    }

    on_stage(0x302F);
}

/// Set `CCS_RFFE_AUX_RATE_CFG` (`0x0431_FD68`) back to slow rate (`0`) before cold SDR105 wake.
pub fn set_rffe0_aux_slow<M: Mmio>(mmio: &M, view: SiliconAddrView) {
    let ccs_ctrl = view.mss_addr(ccs_reg::PA_BASE);
    wr(mmio, ccs_ctrl + ccs_reg::CCS_RFFE_AUX_RATE_CFG, 0);
}

/// Switch `RFFE0` (`Bus 0`) to Mode 2 fast clock after SDR105 `0xF478 = 0x0003` wake:
/// programs `MSS_RFFE_CLK` (`0x0417_D0E8 = 0x217`, `0x0417_D0E4 |= 1`) and
/// `CCS_RFFE_M_RATE_CFG = 0`, `CCS_RFFE_AUX_RATE_CFG = 1`.
pub fn switch_rffe0_mode2_fast_clock<M: Mmio>(mmio: &M, view: SiliconAddrView) {
    let mss_rffe_clk = view.mss_addr(rffe_clk_reg::PA_BASE);
    mmio.write32(mss_rffe_clk + rffe_clk_reg::RFFE_CFG_RCGR, 0x0000_0217);
    let e4 = mmio.read32(mss_rffe_clk + rffe_clk_reg::RFFE_CMD_RCGR);
    mmio.write32(
        mss_rffe_clk + rffe_clk_reg::RFFE_CMD_RCGR,
        (e4 & 0x8000_0002) | 1,
    );
    mmio.dmb();
    mmio.delay_us(20);

    let ccs_ctrl = view.mss_addr(ccs_reg::PA_BASE);
    mmio.write32(ccs_ctrl + ccs_reg::CCS_RFFE_M_RATE_CFG, 0);
    mmio.write32(ccs_ctrl + ccs_reg::CCS_RFFE_AUX_RATE_CFG, 1);
    mmio.dmb();
    for _ in 0..200u32 {
        if (mmio.read32(ccs_ctrl + ccs_reg::CCS_RFFE_M_RATE_CFG) & 0x8000_0000) == 0 {
            break;
        }
        mmio.delay_us(1);
    }
}
