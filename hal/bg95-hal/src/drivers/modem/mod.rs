//! MDM9205 `MSS_TOP` modem subsystem drivers, generic over [`crate::mmio::Mmio`].
//!
//! All modules here compile on Hexagon QDSP6v67, Cortex-A7, and x86_64 host
//! (for deterministic mock-MMIO unit testing):
//!
//! * [`mcpm`] — `MODEM_TOP` cold power-up, `MPLL2`/`MPLL1`, bus CBCRs, `SHARED_MEM` GDSC,
//!   TLMM RFFE/GRFC pinmux, and CCS Cortex-M3 WFI park.
//! * [`manticore_adc`] — `MANTICORE_ADC` RX ΣΔ ADC calibration, dither, and timed activation.
//! * [`rxfe`] — `RXFE_TOP`/`WB0`/`NB0`/`RXFE_BRDG` receive baseband chain & burst/SRAM ring arming.
//! * [`dacc`] — `MSS_TXDAC_COMP` Chiltepin ComboDAC cold 2-phase calibration, 88-code mission load,
//!   and `UNIV_STMR` IREF activation.
//! * [`tx_top`] — `TX_TOP`/`TX_BRDG`/`TXC_A0`/`TXR_A0` transmit digital pipeline & circular ring.

pub mod dacc;
pub mod manticore_adc;
pub mod mcpm;
pub mod rxfe;
pub mod tx_top;

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::mmio::Mmio;
    use bg95_pac::offsets::dsp::{
        mss_adc as adc_reg, mss_perph as perph_reg, mss_vstmr_dacc as dacc_reg,
        mtc_control as ccs_reg, tx as tx_reg, tx_brdg as tx_brdg_reg,
    };
    use bg95_rf::rxfe_tx_silicon::{
        rxfe_nb, SiliconAddrView, DACC_BASE_PA, MSS_PERPH_BASE_PA, RXFE_BASE_PA, TX_TOP_BASE_PA,
    };
    use std::cell::RefCell;
    use std::collections::BTreeMap;
    use std::vec::Vec;

    struct MockModemMmio {
        regs: RefCell<BTreeMap<usize, u32>>,
        writes: RefCell<Vec<(usize, u32)>>,
    }

    impl MockModemMmio {
        fn new() -> Self {
            Self {
                regs: RefCell::new(BTreeMap::new()),
                writes: RefCell::new(Vec::new()),
            }
        }
    }

    impl Mmio for MockModemMmio {
        fn read32(&self, addr: usize) -> u32 {
            // Let PLL/GDSC/ADC cal/DACC cal polls complete cleanly on host.
            if addr == MSS_PERPH_BASE_PA + perph_reg::MPLL1_STATUS
                || addr == MSS_PERPH_BASE_PA + perph_reg::MSS_POWER
            {
                return 0x1_0000;
            }
            if addr == bg95_pac::offsets::dsp::qdsp6ss_pub::PA_BASE
                + bg95_pac::offsets::dsp::qdsp6ss_pub::QDSP6SS_PLL_MODE
                || addr
                    == bg95_pac::offsets::dsp::nav_top::PA_BASE
                        + bg95_pac::offsets::dsp::nav_top::GDSCR
            {
                return 0x8000_0000;
            }
            if addr == adc_reg::PA_BASE + adc_reg::ADC_CAL_STATUS_64 {
                return 0x101;
            }
            if addr == DACC_BASE_PA + dacc_reg::DACC_REGARRAY_CTL_01C {
                return 0x0002_0001;
            }
            *self.regs.borrow().get(&addr).unwrap_or(&0)
        }

        fn write32(&self, addr: usize, val: u32) {
            self.writes.borrow_mut().push((addr, val));
            self.regs.borrow_mut().insert(addr, val);
        }
    }

    #[test]
    fn mcpm_cold_bringup_parks_ccs_m3_and_keeps_tx_clocks_off() {
        let mmio = MockModemMmio::new();
        let mut stages = Vec::new();
        mcpm::bringup_modem_top_mcpm(&mmio, SiliconAddrView::Physical, |s| stages.push(s));

        assert_eq!(stages.first().copied(), Some(0x3000));
        assert_eq!(stages.last().copied(), Some(0x302F));
        let writes = mmio.writes.borrow();
        // Verify CCS M3 WFI loop parked and CCS_RESET_CTRL released to 0xFFF.
        assert!(writes
            .iter()
            .any(|&(a, v)| a == ccs_reg::PA_BASE + ccs_reg::CCS_RESET_CTRL && v == 0xFFF));
        // Strictly RX-safe: TXDAC clock enable must NOT be written during cold MCPM bring-up.
        assert!(!writes
            .iter()
            .any(|&(a, _)| a == MSS_PERPH_BASE_PA + perph_reg::MODEM_TXDAC_CLK_EN));
    }

    #[test]
    fn manticore_adc_calibrates_activates_and_deactivates() {
        let mmio = MockModemMmio::new();
        let mut adc = manticore_adc::ManticoreAdc::new();
        adc.activate(&mmio, SiliconAddrView::Physical, false, false);
        assert!(adc.cal_ok);
        assert!(adc.active);
        // Verify optimal symmetric level 2/2 dither written without cal-bypass bit 6.
        assert_eq!(
            mmio.read32(adc_reg::PA_BASE + adc_reg::ADC_CAL_DITHER_34),
            0x004E_883B
        );
        adc.deactivate(&mmio, SiliconAddrView::Physical);
        assert!(!adc.active);
    }

    #[test]
    fn rxfe_programming_never_touches_nb0_hazard_080() {
        let mmio = MockModemMmio::new();
        let params = rxfe::select_rxfe_rate_params(7_680_000, 5_000_000);
        assert_eq!(params.hw_rate_hz, 7_680_000);
        assert_eq!(params.rcgr_div, 0x07);
        assert!(!params.cs8_mode);

        rxfe::program_rxfe_top_wb0_nb0(&mmio, SiliconAddrView::Physical, &params, false);
        let hazard = RXFE_BASE_PA + rxfe_nb::SUBBLOCK_OFF + rxfe_nb::NB_HAZARD_080;
        assert!(
            !mmio.writes.borrow().iter().any(|&(a, _)| a == hazard),
            "NB0 +0x080 hazard must never be written"
        );
    }

    #[test]
    fn dacc_and_tx_top_bringup_and_clean_stop() {
        let mmio = MockModemMmio::new();
        let mut dacc = dacc::ChiltepinDacc::new();
        dacc.enter_mission_and_activate(&mmio, SiliconAddrView::Physical);
        assert!(dacc.calibrated);

        let snapped = tx_top::program_txlm_and_tx_top(&mmio, SiliconAddrView::Physical, 3_840_000, 1024);
        assert_eq!(snapped, 3_840_000);
        dacc.activate_iref_stmr(&mmio, SiliconAddrView::Physical);
        let _stmr = tx_top::start_tx_pipeline(
            &mmio,
            SiliconAddrView::Physical,
            tx_top::TX_SRAM_RING_PA,
            1024,
            2048,
        );
        assert_eq!(
            mmio.read32(tx_brdg_reg::PA_BASE + tx_brdg_reg::TXD_BUS_ADDR_004),
            tx_top::TX_SRAM_RING_PA as u32
        );

        tx_top::stop_tx_pipeline(&mmio, SiliconAddrView::Physical);
        dacc.deactivate(&mmio, SiliconAddrView::Physical);
        assert_eq!(mmio.read32(TX_TOP_BASE_PA + tx_reg::TX_TOP_EN_000), 0);
        assert_eq!(mmio.read32(MSS_PERPH_BASE_PA + perph_reg::MODEM_TXDAC_CLK_EN), 0);
    }
}
