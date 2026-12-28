//! Newly proven MDM9205 silicon register bases & offsets across A7, MSS, and RPM.
//!
//! Mirrors the upgraded CMSIS-SVD files (`svd/apss_a7.svd`, `svd/mss_hexagon.svd`,
//! `svd/rpm.svd`) so callers have typed, zero-drift addresses even when `svd2rust`
//! is not invoked during offline builds.

/// Cortex-A7 physical MMIO bases (`svd/apss_a7.svd`).
pub mod a7 {
    pub const RPM_MSG_RAM_BASE: usize = 0x0006_0000;
    pub const TLMM_BASE: usize = 0x0100_0000;
    pub const TLMM_NUM_GPIOS: usize = 80;
    pub const TLMM_DIR_CONN_INTR_APSS_OFF: usize = 0x0010_2000;
    pub const TCSR_BASE: usize = 0x0190_0000;
    pub const TCSR_MUTEX_BASE: usize = 0x0190_5000;
    pub const DWC3_BASE: usize = 0x01A0_0000;
    pub const QSCRATCH_BASE: usize = 0x01AF_8800;
    pub const QSCRATCH_HS_PHY_CTRL: usize = 0x01AF_8810;
    pub const SPMI_PMIC_ARB_BASE: usize = 0x0200_0000;
    pub const SPMI_CHAN_TBL_BASE: usize = 0x0200_F800;
    pub const SPMI_PIC_BASE: usize = 0x0380_0000;
    pub const SPMI_PIC_OWNER_ACC_BASE: usize = 0x0390_0000;
    pub const APCS_QGIC2_BASE: usize = 0x0B00_0000;
    pub const APCS_QTMR_AC_BASE: usize = 0x0B02_0000;
    pub const APCS_QTMR_F0_BASE: usize = 0x0B02_1000;

    /// Verified GIC-400 interrupt IDs on MDM9205 A7.
    pub const GIC_IRQ_QTMR_F0: u16 = 38;
    pub const GIC_IRQ_USB20S_EE1: u16 = 75;
    pub const GIC_IRQ_RPM_APPS: u16 = 200;
    pub const GIC_IRQ_SPMI_PIC: u16 = 222;
}

/// Hexagon DSP physical MMIO bases (`PA`, add `0xE800_0000` for QuRT VA in `svd/mss_hexagon.svd`).
pub mod mss {
    pub const PA_TO_VA: usize = 0xE800_0000;
    pub const VSTMR_DACC_PA: usize = 0x041B_2000;
    pub const MSS_CE_PA: usize = 0x041F_A000;
    pub const MSS_CE_AUTH_BYTECNT0_OFF: usize = 0x0390;
    pub const MSS_CE_AUTH_BYTECNT1_OFF: usize = 0x0394;
    pub const MSS_NAV_SS_PA: usize = 0x0420_0000;
    pub const MSS_NAV_GDSCR_PA: usize = 0x0420_1A90;
    pub const CCS_PA: usize = 0x0430_0000;
    pub const CCS_CTRL_PA: usize = 0x0431_FC00;
    pub const A2_PA: usize = 0x0432_0000;
    pub const UNIV_STMR_PA: usize = 0x0432_8800;
    pub const MEMPOOL_PHY_PA: usize = 0x0433_0000;
    pub const TDEC_PA: usize = 0x0433_C000;
    pub const DEMBACK_PA: usize = 0x0434_0000;
    pub const RXFE_PA: usize = 0x0436_0000;
    pub const TX_TOP_PA: usize = 0x0438_0000;
}

/// RPM Cortex-M3 core-view MMIO bases (`svd/rpm.svd`).
pub mod rpm {
    pub const RPM_DEC_BASE: usize = 0x0008_0000;
    pub const RPM_IPC: usize = 0x0008_000C;
    pub const RPM_QTMR_AC: usize = 0x0008_2000;
    pub const RPM_QTMR_F0: usize = 0x0008_3000;
    pub const RPM_QTMR_F1: usize = 0x0008_4000;
    pub const RPM_MSG_RAM_BASE: usize = 0x6006_0000;
    pub const RPM_GCC_BASE: usize = 0x6180_0000;
    pub const GCC_RPM_GPLL_ENA_VOTE: usize = 0x6183_6000;
    pub const GCC_RPM_CLOCK_BRANCH_ENA_VOTE: usize = 0x6183_6004;
    pub const RPM_PMIC_ARB_BASE: usize = 0x6200_0000;
}
