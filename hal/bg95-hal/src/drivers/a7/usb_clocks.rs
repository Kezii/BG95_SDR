//! Real-silicon USB HS clock, regulator, TLMM GPIO 29, QUSB2PHY, and QSCRATCH
//! bring-up for `apps.mbn`, built on [`bg95_pac::a7`].
//!
//! Strictly NS-safe under TrustZone: NEVER touches `0x0049_F010` or any
//! Secure-only MPM2/TZ/XPU register.

use core::ptr;

use aarch32_cpu::asm::dsb;
use bg95_pac::a7::{Gcc, QtmrF0, Tlmm, Usb2Phy, UsbDwc3};
use bg95_pac::offsets::a7::usb2_phy as phy_reg;

use super::{gcc, glink_rpm};

/// Exact `apps.elf` `FUN_8136bc1a(0x2007_C1D0)` encoding for TLMM GPIO 29:
/// `PULL=3 (UP) | FUNC_SEL=0 (GPIO) | DRV_STRENGTH=3 (8 mA) | GPIO_OE=1`.
const TLMM_GPIO29_CFG_VAL: u32 = 0x0000_02C3;

/// Exact `apps.elf` `FUN_813aa030(0)` masks to clear `ENBLSLPM` (bit 8)
/// and `SUSPENDUSB20` (bit 6) in `GUSB2PHYCFG0`.
const GUSB2PHYCFG0_CLR_ENBLSLPM_MASK: u32 = 0xFDFE_BEFF;
const GUSB2PHYCFG0_CLR_SUSPEND_MASK: u32 = 0xFDFE_BFBF;

/// Proven 20-entry ordered byte init table (`sbl1_main.elf @0x08c1d9c0` and
/// `apps.elf @0x815c28b8`, offsets from `bg95_pac::offsets::a7::usb2_phy`).
const USB2_PHY_INIT_SEQ: [(usize, u8); 20] = [
    (phy_reg::PHY_REG_0C4, 0x05),
    (phy_reg::PHY_REG_074, 0x12),
    (phy_reg::PHY_REG_0E8, 0x0D),
    (phy_reg::PHY_REG_078, 0x88),
    (phy_reg::PHY_REG_07C, 0xDB),
    (phy_reg::PHY_REG_08C, 0x23),
    (phy_reg::PHY_REG_090, 0x60),
    (phy_reg::PHY_REG_098, 0x63),
    (phy_reg::PHY_REG_09C, 0x03),
    (phy_reg::PHY_REG_0A0, 0x1D),
    (phy_reg::PHY_REG_0A4, 0x03),
    (phy_reg::PHY_REG_080, 0x61),
    (phy_reg::PHY_REG_074, 0x12),
    (phy_reg::PHY_REG_0B0, 0x00),
    (phy_reg::PHY_REG_078, 0x89),
    (phy_reg::PHY_REG_0AC, 0x00),
    (phy_reg::PHY_REG_090, 0xE0),
    (phy_reg::PHY_REG_060, 0x02),
    (phy_reg::PHY_REG_074, 0x10),
    (phy_reg::PHY_REG_090, 0x60),
];

const POLL_LIMIT: u32 = 100_000;

/// Bounded microsecond delay using NS-readable 19.2 MHz `APCS_QTMR_F0` (`0x0B02_1000`).
fn delay_us_qtmr(us: u32) {
    let ticks = (us.saturating_mul(192) + 9) / 10;
    let qtmr = unsafe { &*QtmrF0::PTR };
    let start = qtmr.cntpct_lo().read().bits();
    let mut guard = 0u32;
    while qtmr.cntpct_lo().read().bits().wrapping_sub(start) < ticks && guard < 4_000_000 {
        guard += 1;
        core::hint::spin_loop();
    }
}

/// Bring up RPM USB/RF rails, TLMM GPIO 29, GPLL0, USB HS GCC clocks/resets,
/// and QUSB2PHY before any DWC3 (`0x01A0_0000`) register access in `apps.mbn`.
///
/// Returns `(usb_acks, rf_acks)` from [`glink_rpm::vote_usb_and_rf_rails`].
pub fn init_usb_hs_clocks_and_phy() -> (u32, u32) {
    let gcc_regs = unsafe { &*Gcc::PTR };
    let tlmm_regs = unsafe { &*Tlmm::PTR };
    let dwc3_regs = unsafe { &*UsbDwc3::PTR };

    // 1. Ensure TLMM and RPM_MSG_RAM AHB clocks are voted on in APCS bank.
    let _ = gcc::vote_enable(
        gcc::TLMM_CLK_ENA | gcc::TLMM_AHB_CLK_ENA | gcc::MSG_RAM_AHB_CLK_ENA,
    );
    dsb();

    // 2. Vote PME9205 USB HS1 rails, CXO/PCNOC/BIMC clocks, and SDR105 RF rails.
    let (usb_acks, rf_acks) = glink_rpm::vote_usb_and_rf_rails();
    delay_us_qtmr(1_000);

    // 3. Drive TLMM GPIO 29 HIGH to enable the external BG95-M3 USB 3.3 V PHY supply.
    tlmm_regs
        .gpio_in_out(29)
        .modify(|r, w| unsafe { w.bits((r.bits() & 0x3) | 0x2) });
    dsb();
    tlmm_regs
        .gpio_cfg(29)
        .write(|w| unsafe { w.bits(TLMM_GPIO29_CFG_VAL) });
    dsb();
    tlmm_regs
        .gpio_in_out(29)
        .modify(|r, w| unsafe { w.bits((r.bits() & 0x3) | 0x2) });
    dsb();
    delay_us_qtmr(1_000);

    // 4. Vote GPLL0 in APCS bank and wait for PLL active/lock (bits [31:30]).
    gcc_regs
        .gcc_apcs_gpll_ena_vote()
        .modify(|r, w| unsafe { w.bits(r.bits() | 1) });
    dsb();
    for _ in 0..POLL_LIMIT {
        if (gcc_regs.gcc_gpll0_mode().read().bits() & 0xC000_0000) != 0 {
            break;
        }
        core::hint::spin_loop();
    }

    // 5. Program USB HS system root clock (GPLL0 / 6 = 133.33 MHz: `0x10B`).
    gcc_regs
        .gcc_usb_hs_system_cfg_rcgr()
        .write(|w| unsafe { w.bits(0x10B) });
    dsb();
    gcc_regs
        .gcc_usb_hs_system_cmd_rcgr()
        .write(|w| unsafe { w.bits(1) });
    dsb();
    for _ in 0..POLL_LIMIT {
        if gcc_regs.gcc_usb_hs_system_cmd_rcgr().read().update().bit_is_clear() {
            break;
        }
        core::hint::spin_loop();
    }

    // 6. Exact `apps.elf` `hsu_init_snps_usb` clock/reset cycle.
    macro_rules! enable_cbcr {
        ($reg:ident) => {{
            gcc_regs.$reg().modify(|r, w| unsafe { w.bits(r.bits() | 1) });
            dsb();
            for _ in 0..POLL_LIMIT {
                if (gcc_regs.$reg().read().bits() & (1 << 31)) == 0 {
                    break;
                }
                core::hint::spin_loop();
            }
        }};
    }
    macro_rules! disable_cbcr {
        ($reg:ident) => {{
            gcc_regs.$reg().modify(|r, w| unsafe { w.bits(r.bits() & !1) });
            dsb();
        }};
    }

    enable_cbcr!(gcc_usb_hs_phy_cfg_ahb_cbcr);
    enable_cbcr!(gcc_usb_hs_system_cbcr);
    enable_cbcr!(gcc_usb_hs_inactivity_timers_cbcr);
    enable_cbcr!(gcc_pcnoc_usb_hs_cbcr);
    enable_cbcr!(gcc_usb2a_phy_sleep_cbcr);
    delay_us_qtmr(200);

    disable_cbcr!(gcc_usb_hs_system_cbcr);
    disable_cbcr!(gcc_usb_hs_phy_cfg_ahb_cbcr);
    disable_cbcr!(gcc_usb_hs_inactivity_timers_cbcr);
    disable_cbcr!(gcc_pcnoc_usb_hs_cbcr);

    gcc_regs
        .gcc_usb_hs_bcr()
        .modify(|r, w| unsafe { w.bits(r.bits() | 1) });
    dsb();
    delay_us_qtmr(200);
    gcc_regs
        .gcc_usb_hs_bcr()
        .modify(|r, w| unsafe { w.bits(r.bits() & !1) });
    dsb();

    gcc_regs
        .gcc_qusb2_phy_bcr()
        .modify(|r, w| unsafe { w.bits(r.bits() | 1) });
    dsb();
    delay_us_qtmr(200);
    gcc_regs
        .gcc_qusb2_phy_bcr()
        .modify(|r, w| unsafe { w.bits(r.bits() & !1) });
    dsb();
    delay_us_qtmr(200);

    enable_cbcr!(gcc_usb_hs_phy_cfg_ahb_cbcr);
    enable_cbcr!(gcc_usb_hs_system_cbcr);
    enable_cbcr!(gcc_usb_hs_inactivity_timers_cbcr);
    enable_cbcr!(gcc_pcnoc_usb_hs_cbcr);
    enable_cbcr!(gcc_usb2a_phy_sleep_cbcr);

    // 7. Select UTMI+ PHY clock in QSCRATCH_GENERAL_CFG (`+0xF8808`).
    dwc3_regs
        .qscratch_008()
        .modify(|r, w| unsafe { w.bits(r.bits() | 0x100) });
    dsb();
    delay_us_qtmr(100);
    dwc3_regs
        .qscratch_008()
        .modify(|r, w| unsafe { w.bits(r.bits() | 0x001) });
    dsb();
    delay_us_qtmr(100);
    dwc3_regs
        .qscratch_008()
        .modify(|r, w| unsafe { w.bits(r.bits() | 0x008) });
    dsb();
    delay_us_qtmr(100);
    dwc3_regs
        .qscratch_008()
        .modify(|r, w| unsafe { w.bits(r.bits() & !0x100) });
    dsb();

    // 8. Apply the proven 20-entry QUSB2PHY byte-write init sequence.
    let phy_base = Usb2Phy::ADDR;
    for &(off, val) in &USB2_PHY_INIT_SEQ {
        unsafe {
            ptr::write_volatile((phy_base + off) as *mut u8, val);
        }
    }
    dsb();
    delay_us_qtmr(200);

    // 9. Clear `ENBLSLPM` (bit 8) and `SUSPENDUSB20` (bit 6) in `GUSB2PHYCFG0`,
    //    W1C `QSCRATCH_PWR_EVNT_IRQ_STAT`, enable bits 4 & 5 in `IRQ_MASK`,
    //    and clear `QSCRATCH_RAM1_REG`.
    let mut cfg = dwc3_regs.gusb2phycfg0().read().bits();
    if (cfg & (1 << 8)) != 0 {
        cfg &= GUSB2PHYCFG0_CLR_ENBLSLPM_MASK;
        dwc3_regs.gusb2phycfg0().write(|w| unsafe { w.bits(cfg) });
    }
    if (cfg & (1 << 6)) != 0 {
        cfg &= GUSB2PHYCFG0_CLR_SUSPEND_MASK;
        dwc3_regs.gusb2phycfg0().write(|w| unsafe { w.bits(cfg) });
    }
    let st = dwc3_regs.qscratch_058().read().bits();
    dwc3_regs.qscratch_058().write(|w| unsafe { w.bits(st) });
    dwc3_regs.qscratch_05c().write(|w| unsafe { w.bits(0) });
    dwc3_regs.qscratch_05c().write(|w| unsafe { w.bits(0x10) });
    dwc3_regs.qscratch_05c().write(|w| unsafe { w.bits(0x30) });
    dwc3_regs.qscratch_00c().write(|w| unsafe { w.bits(0) });
    dsb();
    delay_us_qtmr(100);

    (usb_acks, rf_acks)
}
