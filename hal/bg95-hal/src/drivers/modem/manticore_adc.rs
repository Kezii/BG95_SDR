//! `MANTICORE_ADC` (`PA 0x041A_1000`) RX sigma-delta ADC cold calibration,
//! mission-mode dither configuration, and timed `utimer24` activation/deactivation.

use bg95_pac::offsets::dsp::{mss_adc as adc_reg, mss_qtmr_f0 as qtmr_reg};
use bg95_rf::rxfe_tx_silicon::SiliconAddrView;

use crate::mmio::Mmio;

/// Stateful driver for the MDM9205 `MANTICORE_ADC` (`PA 0x041A_1000`) RX ADC.
#[derive(Clone, Copy, Debug, Default)]
pub struct ManticoreAdc {
    /// `true` once one-time cold hardware calibration succeeded (`ADC_CAL_STATUS_64 == 0x101`).
    pub cal_ok: bool,
    /// `true` while the analog/digital ADC is powered on and delivering samples to `RXFE_TOP`.
    pub active: bool,
}

impl ManticoreAdc {
    /// Construct an idle, uncalibrated `ManticoreAdc` driver instance.
    pub const fn new() -> Self {
        Self {
            cal_ok: false,
            active: false,
        }
    }

    #[inline]
    fn utimer24<M: Mmio>(mmio: &M, view: SiliconAddrView) -> u32 {
        mmio.read32(view.mss_addr(qtmr_reg::PA_BASE + qtmr_reg::CNTPCT_LO)) & 0x00FF_FFFF
    }

    /// Run one-time cold hardware calibration (unless `skip_cal` is `true`, e.g. in
    /// simulators), program mission-mode ΣΔ dither registers, and execute the timed
    /// digital + analog ADC power-on sequence.
    ///
    /// * `narrow_gsm = false`: optimal symmetric level 2/2 dither (`0x004E_883B`)
    ///   for Cat-M1 / wideband SDR reception.
    /// * `narrow_gsm = true`: half-rate GSM/NB1 dither (`0x004E_EC3B`).
    pub fn activate<M: Mmio>(
        &mut self,
        mmio: &M,
        view: SiliconAddrView,
        narrow_gsm: bool,
        skip_cal: bool,
    ) {
        let adc = view.mss_addr(adc_reg::PA_BASE);

        if !skip_cal && !self.cal_ok {
            let t = (Self::utimer24(mmio, view).wrapping_add(0x64)) & 0x00FF_FFFF;
            mmio.write32(adc + adc_reg::ADC_RESET_SCHED_24, t | 0x8000_0000);
            mmio.write32(adc + adc_reg::ADC_CTRL_00, 0x5373_00B7);
            mmio.write32(adc + adc_reg::ADC_CFG_04, 0x4FA1_B07E);
            mmio.write32(adc + adc_reg::ADC_CFG_08, 0x2005_9600);
            mmio.write32(adc + adc_reg::ADC_CAL_DITHER_34, 0x004E_EC3B);
            mmio.write32(adc + adc_reg::ADC_TIMING_38, 0x0000_0014);
            mmio.dmb();
            mmio.delay_us(31);

            let t = (Self::utimer24(mmio, view).wrapping_add(0x64)) & 0x00FF_FFFF;
            mmio.write32(adc + adc_reg::ADC_ACTIVATE_2C, t | 0x8000_0000);
            mmio.dmb();
            mmio.delay_us(31);

            let t = (Self::utimer24(mmio, view).wrapping_add(0x64)) & 0x00FF_FFFF;
            mmio.write32(adc + adc_reg::ADC_PWR_ON_14, t | 0x8000_0000);
            mmio.write32(adc + adc_reg::ADC_RESET_SCHED_24, t);
            mmio.dmb();
            mmio.delay_us(31);

            let t = (Self::utimer24(mmio, view).wrapping_add(0x64)) & 0x00FF_FFFF;
            mmio.write32(adc + adc_reg::ADC_ACTIVATE_2C, t);
            mmio.dmb();
            mmio.delay_us(11);

            mmio.write32(adc + adc_reg::ADC_CTRL_00, 0x10B0_DDDF);
            mmio.write32(adc + adc_reg::ADC_CFG_04, 0x4F80_0000);
            mmio.write32(adc + adc_reg::ADC_CFG_08, 0x0001_9600);
            mmio.write32(adc + adc_reg::ADC_CAL_DITHER_34, 0x004E_603B);
            mmio.write32(adc + adc_reg::ADC_TIMING_38, 0x0000_001F);
            for i in 0..8usize {
                mmio.write32(adc + adc_reg::ADC_CAL_COEFF + i * adc_reg::ADC_CAL_COEFF_STRIDE, 0);
            }
            mmio.dmb();
            mmio.delay_us(11);

            mmio.write32(adc + adc_reg::ADC_CAL_DITHER_34, 0x004F_603B);
            mmio.dmb();
            for _ in 0..3u32 {
                mmio.delay_us(300);
                if mmio.read32(adc + adc_reg::ADC_CAL_STATUS_64) == 0x101 {
                    self.cal_ok = true;
                    break;
                }
            }
            if !self.cal_ok {
                mmio.write32(adc + adc_reg::ADC_CAL_DITHER_34, 0x004E_607B);
                mmio.dmb();
            }

            let t = (Self::utimer24(mmio, view).wrapping_add(0x64)) & 0x00FF_FFFF;
            mmio.write32(adc + adc_reg::ADC_ACTIVATE_2C, t);
            mmio.write32(adc + adc_reg::ADC_PWR_ON_14, t);
            mmio.write32(adc + adc_reg::ADC_RESET_SCHED_24, t | 0x8000_0000);
            mmio.dmb();
            mmio.delay_us(15);
        }

        // Mission-mode registers: optimal symmetric level 2/2 dither (0x004E_883B)
        // or half-rate GSM/NB1 (0x004E_EC3B), setting cal-bypass bit 6 if uncalibrated.
        mmio.write32(adc + adc_reg::ADC_CTRL_00, 0x5373_00B7);
        mmio.write32(adc + adc_reg::ADC_CFG_04, 0x4FA1_B07E);
        mmio.write32(adc + adc_reg::ADC_CFG_08, 0x2005_1600);
        let base_34: u32 = if narrow_gsm { 0x004E_EC3B } else { 0x004E_883B };
        let val_34 = if self.cal_ok {
            base_34
        } else {
            base_34 | (1 << 6)
        };
        mmio.write32(adc + adc_reg::ADC_CAL_DITHER_34, val_34);
        mmio.write32(adc + adc_reg::ADC_TIMING_38, 0x0000_0014);
        mmio.dmb();

        // Timed digital + analog power-on (`ADC_DIG_OUT_EN_10` MUST precede `+0x24/+0x14/+0x28/+0x2C`).
        let t = (Self::utimer24(mmio, view).wrapping_add(0x32)) & 0x00FF_FFFF;
        let t_on = ((t.wrapping_add(0x50)) & 0x00FF_FFFF) | 0x8000_0000;
        let t_rst = (t.wrapping_add(0x14)) & 0x00FF_FFFF;
        mmio.write32(adc + adc_reg::ADC_DIG_OUT_EN_10, t | 0x8000_0000);
        mmio.write32(adc + adc_reg::ADC_RESET_SCHED_24, t_rst);
        mmio.write32(adc + adc_reg::ADC_PWR_ON_14, t_on);
        mmio.write32(adc + adc_reg::ADC_CLK_ON_28, t_on);
        mmio.write32(adc + adc_reg::ADC_ACTIVATE_2C, t_on);
        mmio.dmb();
        mmio.delay_us(60);
        self.active = true;
    }

    /// Cleanly power down `MANTICORE_ADC` via timed `utimer24` deactivation.
    pub fn deactivate<M: Mmio>(&mut self, mmio: &M, view: SiliconAddrView) {
        if !self.active {
            return;
        }
        let adc = view.mss_addr(adc_reg::PA_BASE);
        let t = (Self::utimer24(mmio, view).wrapping_add(0x32)) & 0x00FF_FFFF;
        let t_slp = ((t.wrapping_add(0x14)) & 0x00FF_FFFF) | 0x8000_0000;
        mmio.write32(adc + adc_reg::ADC_DIG_OUT_EN_10, t);
        mmio.write32(adc + adc_reg::ADC_CLK_ON_28, t);
        mmio.write32(adc + adc_reg::ADC_ACTIVATE_2C, t);
        mmio.write32(adc + adc_reg::ADC_PWR_ON_14, t);
        mmio.write32(adc + adc_reg::ADC_RESET_SCHED_24, t_slp);
        mmio.dmb();
        mmio.delay_us(20);
        self.active = false;
    }
}
