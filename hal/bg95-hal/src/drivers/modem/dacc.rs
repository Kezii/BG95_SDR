//! `MSS_TXDAC_COMP` (`DACC`, `PA 0x041B_2000`) Chiltepin ComboDAC driver:
//! one-time cold 2-phase hardware calibration, 6-bit element averaging,
//! 88-code mission-mode loading with QFPROM trim (`0x000A_4254`), and
//! `UNIV_STMR` TXDAC/IREF activation & deactivation.

use bg95_pac::offsets::a7::security_control_core as qfprom_reg;
use bg95_pac::offsets::dsp::{
    mss_adc as adc_reg, mss_perph as perph_reg, mss_vstmr_dacc as dacc_reg, univ_stmr as stmr_reg,
};
use bg95_rf::rxfe_tx_silicon::{
    SiliconAddrView, DACC_BASE_PA, MANTICORE_ADC_BASE_PA, MSS_PERPH_BASE_PA, UNIV_STMR_BASE_PA,
};

use crate::mmio::Mmio;

/// QFPROM ECC-corrected TXDAC trim register (`PA 0x000A_4254`).
const QFPROM_TXDAC_TRIM_PA: usize = qfprom_reg::BASE + qfprom_reg::QFPROM_CORR_TXDAC_TRIM;
/// QFPROM IREF variant selector (`PA 0x000A_01DC`).
const QFPROM_IREF_SEL_PA: usize = qfprom_reg::BASE + qfprom_reg::QFPROM_RAW_IREF_SEL;

/// Stateful driver for MDM9205's Chiltepin TX ComboDAC (`DACC`, `PA 0x041B_2000`).
#[derive(Clone, Copy, Debug)]
pub struct ChiltepinDacc {
    /// `true` once one-time cold 2-phase hardware calibration has completed.
    pub calibrated: bool,
    /// Cached 37 x 24-bit calibration words read from `DAC_REGARRAY_0[1..37]`.
    pub cal: [u32; 37],
}

impl Default for ChiltepinDacc {
    fn default() -> Self {
        Self::new()
    }
}

impl ChiltepinDacc {
    /// Construct an uncalibrated `ChiltepinDacc` instance.
    pub const fn new() -> Self {
        Self {
            calibrated: false,
            cal: [0u32; 37],
        }
    }

    /// Perform one-time cold 2-phase hardware calibration of `MSS_TXDAC_COMP`
    /// (`DACC`, `PA 0x041B_2000`), capturing and patching the 37 calibration words.
    pub fn cold_calibrate_once<M: Mmio>(&mut self, mmio: &M, view: SiliconAddrView) {
        if self.calibrated {
            return;
        }
        let perph = view.mss_addr(MSS_PERPH_BASE_PA);
        let dacc = view.mss_addr(DACC_BASE_PA);
        let manticore = view.mss_addr(MANTICORE_ADC_BASE_PA);

        // Enable `clk_bus_combodac_comp` (`PA 0x0418_10CC`)
        let cbcr = mmio.read32(perph + perph_reg::CLK_BUS_COMBODAC_COMP_CBCR);
        mmio.write32(perph + perph_reg::CLK_BUS_COMBODAC_COMP_CBCR, cbcr | 1);
        mmio.dmb();
        for _ in 0..1024 {
            if (mmio.read32(perph + perph_reg::CLK_BUS_COMBODAC_COMP_CBCR) & 0x8000_0000) == 0 {
                break;
            }
        }

        // Step A: Cold wake & cal clock mode
        mmio.write32(perph + perph_reg::MODEM_TXDAC_CLK_EN, 1);
        mmio.write32(perph + perph_reg::MCPM_TX_CFG, 3);
        mmio.dmb();
        let c0 = (mmio.read32(perph + perph_reg::MODEM_TX_CLK_CFG) & 0x0005_A03D) | 0x0000_4000;
        mmio.write32(perph + perph_reg::MODEM_TX_CLK_CFG, c0);
        mmio.dmb();
        mmio.delay_us(15);
        let c1 = (mmio.read32(perph + perph_reg::MODEM_TX_CLK_CFG) & 0x0005_A03D) | 0x0010_4000;
        mmio.write32(perph + perph_reg::MODEM_TX_CLK_CFG, c1);
        mmio.dmb();

        // MANTICORE PLL/analog rail init (never touches RX ADC `+0x34`)
        mmio.write32(manticore + adc_reg::ADC_CTRL_00, 0x5373_00B7);
        mmio.write32(manticore + adc_reg::ADC_CFG_08, 0x2005_1600);
        mmio.dmb();

        // Cold-calibration DACC control words
        mmio.write32(dacc + dacc_reg::DACC_STATUS_004, 0x0000_0001);
        mmio.write32(dacc + dacc_reg::DACC_CFG_00C, 0x4085_0000);
        mmio.write32(dacc + dacc_reg::DACC_CAL_010, 0xC001_8F0A);
        mmio.write32(dacc + dacc_reg::DACC_CAL_014, 0xF000_8278);
        mmio.write32(dacc + dacc_reg::DACC_CAL_018, 0x0010_2886);
        let d0 = (mmio.read32(dacc + dacc_reg::DACC_CTRL_000) & 0x0000_C00C) | 0x0000_0821;
        mmio.write32(dacc + dacc_reg::DACC_CTRL_000, d0);
        mmio.dmb();

        let c2 = (mmio.read32(perph + perph_reg::MODEM_TX_CLK_CFG) & 0x0005_A03D) | 0x0010_4000;
        mmio.write32(perph + perph_reg::MODEM_TX_CLK_CFG, c2);
        mmio.dmb();

        // Nominal cold-cal trim; QFPROM trim is applied in mission mode
        mmio.write32(dacc + dacc_reg::DACC_CFG_008, 0x0000_0080);

        // Cold-cal reset pulse (`|= 0x8000` -> 15 us -> `&= !0x8000`)
        let r0 = (mmio.read32(dacc + dacc_reg::DACC_CTRL_000) & 0x0000_400C) | 0x0000_8821;
        mmio.write32(dacc + dacc_reg::DACC_CTRL_000, r0);
        mmio.dmb();
        mmio.delay_us(15);
        let r1 = (mmio.read32(dacc + dacc_reg::DACC_CTRL_000) & 0x0000_400C) | 0x0000_0821;
        mmio.write32(dacc + dacc_reg::DACC_CTRL_000, r1);
        mmio.dmb();

        // Step B: 2-phase hardware calibration FSM
        mmio.write32(dacc + dacc_reg::DACC_REGARRAY_DATA_030, 0x10);
        mmio.dmb();
        for _ in 0..3 {
            mmio.delay_us(1000);
            let st = mmio.read32(dacc + dacc_reg::DACC_REGARRAY_CTL_01C);
            let r34 =
                (mmio.read32(dacc + dacc_reg::DACC_REGARRAY_STAT_034) & 0x003F_FFFD) | 0x2;
            mmio.write32(dacc + dacc_reg::DACC_REGARRAY_STAT_034, r34);
            mmio.dmb();
            if (st & 0x1) != 0 {
                break;
            }
        }

        mmio.write32(dacc + dacc_reg::DACC_REGARRAY_DATA_030, 0x04);
        mmio.dmb();
        for _ in 0..3 {
            mmio.delay_us(50);
            if (mmio.read32(dacc + dacc_reg::DACC_REGARRAY_CTL_01C) & 0x0002_0000) != 0 {
                break;
            }
        }

        // Read 37 24-bit words from `DAC_REGARRAY_0[1..37]`
        for i in 0..dacc_reg::DAC_REGARRAY_0_COUNT {
            self.cal[i] =
                mmio.read32(dacc + dacc_reg::DAC_REGARRAY_0 + i * dacc_reg::DAC_REGARRAY_0_STRIDE)
                    & 0x00FF_FFFF;
        }

        // Exact 6-bit element average patch for `cal[10]` (I) & `cal[28]` (Q)
        let mut sum_i: u32 = 0;
        for i in 0..10usize {
            let w = self.cal[i];
            sum_i += (w & 0x3F) + ((w >> 6) & 0x3F) + ((w >> 12) & 0x3F) + ((w >> 18) & 0x3F);
        }
        {
            let w = self.cal[10];
            sum_i += (w & 0x3F) + ((w >> 6) & 0x3F) + ((w >> 12) & 0x3F);
            let avg_i = ((sum_i + 21) / 43) & 0x3F;
            self.cal[10] = (w & 0x0003_FFFF) | (avg_i << 18);
        }

        let mut sum_q: u32 = (self.cal[17] >> 18) & 0x3F;
        for i in 18..28usize {
            let w = self.cal[i];
            sum_q += (w & 0x3F) + ((w >> 6) & 0x3F) + ((w >> 12) & 0x3F) + ((w >> 18) & 0x3F);
        }
        {
            let w = self.cal[28];
            sum_q += (w & 0x3F) + ((w >> 6) & 0x3F);
            let avg_q = ((sum_q + 21) / 43) & 0x3F;
            self.cal[28] = (w & !0x0003_F000) | (avg_q << 12);
        }

        // Cal cleanup
        let cc = mmio.read32(perph + perph_reg::MODEM_TX_CLK_CFG) & 0x0005_A03D;
        mmio.write32(perph + perph_reg::MODEM_TX_CLK_CFG, cc);
        mmio.write32(dacc + dacc_reg::DACC_REGARRAY_DATA_030, 0x200);
        mmio.write32(dacc + dacc_reg::DACC_REGARRAY_DATA_030, 0x400);
        mmio.dmb();

        self.calibrated = true;
    }

    /// Load the 88 calibrated 6-bit I/Q codes, apply QFPROM TXDAC trim, and switch
    /// DACC clocks to 115.2 MHz mission mode.
    ///
    /// Call BEFORE `tx_top::program_txlm_and_tx_top`, then follow with
    /// [`Self::activate_iref_stmr`] once `UNIV_STMR+0x080 = 1` is active.
    pub fn enter_mission_and_activate<M: Mmio>(&mut self, mmio: &M, view: SiliconAddrView) {
        self.cold_calibrate_once(mmio, view);

        let perph = view.mss_addr(MSS_PERPH_BASE_PA);
        let dacc = view.mss_addr(DACC_BASE_PA);
        let manticore = view.mss_addr(MANTICORE_ADC_BASE_PA);

        // Unpack 44 I codes + 44 Q codes
        let mut codes = [0u8; 88];
        let mut k = 0usize;
        for i in 0..11usize {
            let w = self.cal[i];
            for s in 0..4u32 {
                if k < 44 {
                    codes[k] = ((w >> (s * 6)) & 0x3F) as u8;
                    k += 1;
                }
            }
        }
        codes[44] = ((self.cal[17] >> 18) & 0x3F) as u8;
        let mut qk = 45usize;
        for i in 18..28usize {
            let w = self.cal[i];
            for s in 0..4u32 {
                if qk < 88 {
                    codes[qk] = ((w >> (s * 6)) & 0x3F) as u8;
                    qk += 1;
                }
            }
        }
        {
            let w = self.cal[28];
            codes[85] = (w & 0x3F) as u8;
            codes[86] = ((w >> 6) & 0x3F) as u8;
            codes[87] = ((w >> 12) & 0x3F) as u8;
        }

        // Re-enable DACC cal clock & mission-load mode BEFORE writing the 88 codes
        mmio.write32(perph + perph_reg::MODEM_TXDAC_CLK_EN, 1);
        mmio.write32(perph + perph_reg::MCPM_TX_CFG, 3);
        mmio.dmb();
        let mc0 = (mmio.read32(perph + perph_reg::MODEM_TX_CLK_CFG) & 0x0005_A03D) | 0x0000_4000;
        mmio.write32(perph + perph_reg::MODEM_TX_CLK_CFG, mc0);
        mmio.dmb();
        mmio.delay_us(15);
        let mc1 = (mmio.read32(perph + perph_reg::MODEM_TX_CLK_CFG) & 0x0005_A03D) | 0x0010_4000;
        mmio.write32(perph + perph_reg::MODEM_TX_CLK_CFG, mc1);
        mmio.dmb();

        mmio.write32(manticore + adc_reg::ADC_CTRL_00, 0x5373_00B7);
        mmio.write32(manticore + adc_reg::ADC_CFG_08, 0x2005_1600);
        mmio.dmb();

        mmio.write32(dacc + dacc_reg::DACC_STATUS_004, 0x0000_0001);
        mmio.write32(dacc + dacc_reg::DACC_CFG_00C, 0x4085_0000);
        mmio.write32(dacc + dacc_reg::DACC_CAL_010, 0xC001_8F0A);
        mmio.write32(dacc + dacc_reg::DACC_CAL_014, 0xF000_8279);
        mmio.write32(dacc + dacc_reg::DACC_CAL_018, 0x0010_2886);
        let d0 = (mmio.read32(dacc + dacc_reg::DACC_CTRL_000) & 0x0000_C00C) | 0x0000_0840;
        mmio.write32(dacc + dacc_reg::DACC_CTRL_000, d0);
        let ef = mmio.read32(QFPROM_TXDAC_TRIM_PA);
        let trim = if (ef & (1 << 18)) != 0 {
            ef & 0xFF
        } else {
            0x80
        };
        mmio.write32(dacc + dacc_reg::DACC_CFG_008, trim);
        mmio.dmb();

        // Mission-load reset pulse (`0x8840 -> 15 us -> 0x0840`)
        let mr0 = (mmio.read32(dacc + dacc_reg::DACC_CTRL_000) & 0x0000_400C) | 0x0000_8840;
        mmio.write32(dacc + dacc_reg::DACC_CTRL_000, mr0);
        mmio.dmb();
        mmio.delay_us(15);
        let mr1 = (mmio.read32(dacc + dacc_reg::DACC_CTRL_000) & 0x0000_400C) | 0x0000_0840;
        mmio.write32(dacc + dacc_reg::DACC_CTRL_000, mr1);
        mmio.dmb();

        // Load 88 codes into DACC+0x034 while cal clock is live
        mmio.write32(dacc + dacc_reg::DACC_REGARRAY_STAT_034, 0x0020_0002);
        mmio.write32(dacc + dacc_reg::DACC_REGARRAY_STAT_034, 0x0020_0003);
        let mut idx = 0usize;
        for bank_base in [0x0020_0003u32, 0x0028_0003u32] {
            let skip_addr = bank_base + 0x9000;
            let mut slot = bank_base;
            for _ in 0..45usize {
                if slot != skip_addr && idx < 88 {
                    let c = (codes[idx] as u32) & 0x3F;
                    idx += 1;
                    mmio.write32(dacc + dacc_reg::DACC_REGARRAY_STAT_034, slot);
                    let w = (slot & !0x1F8) | (c << 3);
                    mmio.write32(dacc + dacc_reg::DACC_REGARRAY_STAT_034, w);
                    mmio.write32(dacc + dacc_reg::DACC_REGARRAY_STAT_034, w & 0x7FFF_FFFD);
                    mmio.write32(dacc + dacc_reg::DACC_REGARRAY_STAT_034, w);
                }
                slot = slot.wrapping_add(0x1000);
            }
        }
        mmio.write32(dacc + dacc_reg::DACC_REGARRAY_STAT_034, 0x0020_0000);

        let d0m = (mmio.read32(dacc + dacc_reg::DACC_CTRL_000) & 0x0000_C00C) | 0x0000_0840;
        mmio.write32(dacc + dacc_reg::DACC_CTRL_000, d0m);
        mmio.write32(dacc + dacc_reg::DACC_REGARRAY_DATA_030, 0x10);
        mmio.dmb();
        for _ in 0..5 {
            mmio.delay_us(400);
            if (mmio.read32(dacc + dacc_reg::DACC_REGARRAY_CTL_01C) & 1) != 0 {
                break;
            }
        }

        // Mission-mode DACC registers (strip 0x180 TXDAC mute/PDN bits)
        mmio.write32(dacc + dacc_reg::DACC_CFG_00C, 0x0085_0000);
        mmio.write32(dacc + dacc_reg::DACC_CAL_010, 0xC001_8F0B);
        mmio.write32(dacc + dacc_reg::DACC_CAL_014, 0xF000_8000);
        mmio.write32(dacc + dacc_reg::DACC_CAL_018, 0x0010_2882);
        mmio.dmb();

        // Mission-mode kick while cal clock is still active
        mmio.write32(dacc + dacc_reg::DACC_REGARRAY_DATA_030, 0x40);
        mmio.write32(dacc + dacc_reg::DACC_REGARRAY_DATA_030, 0x80);
        mmio.dmb();
        mmio.delay_us(60);

        // Switch clocks to 115.2 MHz mission mode & clear `+0x004`
        let cbcr = mmio.read32(perph + perph_reg::CLK_BUS_COMBODAC_COMP_CBCR);
        mmio.write32(perph + perph_reg::CLK_BUS_COMBODAC_COMP_CBCR, cbcr | 1);
        mmio.write32(perph + perph_reg::MODEM_TX_CLK_CFG, 0x0004_400D);
        mmio.write32(perph + perph_reg::MODEM_TXDAC_CLK_EN, 0x0000_0001);
        mmio.write32(dacc + dacc_reg::DACC_STATUS_004, 0x0000_0000);
        mmio.dmb();
    }

    /// Program nominal DACC `IREF` and fire `UNIV_STMR` TXDAC activate + IREF strobes.
    ///
    /// Must be called AFTER `tx_top::program_txlm_and_tx_top` has enabled `UNIV_STMR+0x080 = 1`.
    pub fn activate_iref_stmr<M: Mmio>(&self, mmio: &M, view: SiliconAddrView) {
        let perph = view.mss_addr(MSS_PERPH_BASE_PA);
        let dacc = view.mss_addr(DACC_BASE_PA);
        let stmr = view.mss_addr(UNIV_STMR_BASE_PA);

        let _ = mmio.read32(QFPROM_IREF_SEL_PA);
        let r10 = (mmio.read32(dacc + dacc_reg::DACC_CAL_010) & !0x380) | 0x280;
        let r14 = (mmio.read32(dacc + dacc_reg::DACC_CAL_014) & !0xF000_0000) | 0x2000_0180;
        let r18 = mmio.read32(dacc + dacc_reg::DACC_CAL_018) & !1;
        mmio.write32(dacc + dacc_reg::DACC_CAL_010, r10);
        mmio.write32(dacc + dacc_reg::DACC_CAL_014, r14);
        mmio.write32(dacc + dacc_reg::DACC_CAL_018, r18);
        mmio.dmb();

        // Exact stock order: TXDAC activate (`+0x138/+0x130`) FIRST, then IREF (`+0x110/+0x108`, `11FC=0x86`, `+0x120/+0x118`) SECOND.
        let now1 = mmio.read32(stmr + stmr_reg::STMR_TIME_300) & 0x003F_FFFF;
        mmio.write32(
            stmr + stmr_reg::STMR_TXDAC_ACT_138,
            now1.wrapping_add(100) & 0x003F_FFFF,
        );
        mmio.write32(stmr + stmr_reg::STMR_TXDAC_ACT_130, 1);
        mmio.dmb();
        mmio.delay_us(20);

        let now2 = mmio.read32(stmr + stmr_reg::STMR_TIME_300) & 0x003F_FFFF;
        mmio.write32(
            stmr + stmr_reg::STMR_TX_ACT_110,
            now2.wrapping_add(100) & 0x003F_FFFF,
        );
        mmio.write32(stmr + stmr_reg::STMR_TX_ACT_108, 1);
        mmio.write32(perph + perph_reg::MODEM_TXDAC_CLK_11FC, 0x86);
        mmio.write32(
            stmr + stmr_reg::STMR_TX_ACT_120,
            now2.wrapping_add(200) & 0x003F_FFFF,
        );
        mmio.write32(stmr + stmr_reg::STMR_TX_ACT_118, 1);
        mmio.dmb();
        mmio.delay_us(20);
    }

    /// Cleanly deactivate `TXDAC` (`TXDAC_I_EN | TXDAC_Q_EN` off, `UNIV_STMR` deactivate
    /// strobe, `DACC_CTRL_000 = 0`, `MODEM_TXDAC_CLK_EN = 0`).
    pub fn deactivate<M: Mmio>(&self, mmio: &M, view: SiliconAddrView) {
        let perph = view.mss_addr(MSS_PERPH_BASE_PA);
        let dacc = view.mss_addr(DACC_BASE_PA);
        let stmr = view.mss_addr(UNIV_STMR_BASE_PA);

        let r14 = mmio.read32(dacc + dacc_reg::DACC_CAL_014) & !0x180;
        mmio.write32(dacc + dacc_reg::DACC_CAL_014, r14);
        let now22 = mmio.read32(stmr + stmr_reg::STMR_TIME_300) & 0x003F_FFFF;
        mmio.write32(
            stmr + stmr_reg::STMR_TX_ACT_148,
            now22.wrapping_add(100) & 0x003F_FFFF,
        );
        mmio.write32(stmr + stmr_reg::STMR_TX_ACT_140, 1);
        mmio.dmb();
        mmio.delay_us(20);
        mmio.write32(dacc + dacc_reg::DACC_CTRL_000, 0);
        mmio.write32(perph + perph_reg::MODEM_TXDAC_CLK_EN, 0);
        mmio.dmb();
    }
}
