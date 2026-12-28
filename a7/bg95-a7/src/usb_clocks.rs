//! Real-silicon USB HS clock, regulator, TLMM GPIO 29, and QUSB2PHY bring-up
//! for `apps.mbn`.
//!
//! SBL1 tears down USB HS clocks and drops the external USB 3.3 V supply enable
//! before jumping to TZ/`apps.mbn`. This module runs the exact stock `apps.elf`
//! sequence proven from disassembly (`hsu_vregmgr_npa.c` `FUN_81394b28`,
//! `hsu_os_abstract_bus.c` `FUN_8142fa9e`, `hsu_clkmgr.c` `FUN_813a9634`/
//! `FUN_813a97ec`, `hsu_init_snps_usb` `FUN_8134fece`, `hsu_lpm_snps.c`
//! `FUN_813a9d88`/`FUN_813aa030`, and `firehose.elf` `FUN_08c552a4`):
//!
//! 1. Vote `TLMM_CLK_ENA | TLMM_AHB_CLK_ENA | MSG_RAM_AHB_CLK_ENA` in
//!    `GCC_APCS_CLOCK_BRANCH_ENA_VOTE` (`0x0184_5004`).
//! 2. Vote PME9205 USB HS1 rails (`LDO2` 1.2 V, `LDO5` 1.8 V), `CXO` (`clk0`),
//!    `PCNOC` (`clk1`), `BIMC` (`clk2`), and SDR105 RF rails (`SMPS2`, `LDO3`,
//!    `LDO6`, `CLK4`) via GLINK-RPM (`RPM_MSG_RAM` `0x0006_0000`).
//! 3. Configure **TLMM GPIO 29** (`0x0101_D000`) as GPIO Output HIGH
//!    (`GPIO_CFG = 0x0000_02C3`, `GPIO_IN_OUT = 0x2`), matching `apps.elf`
//!    `0x2007_C1D0` and `firehose.elf` `0x2006_41D0` (enables the external
//!    BG95-M3 USB 3.3 V PHY supply / switch).
//! 4. Vote `GPLL0`, program `GCC_USB_HS_SYSTEM_CFG_RCGR = 0x10B` (133.33 MHz),
//!    enable the exact `apps.elf` ClockBSP branches, cleanly gate before pulsing
//!    `GCC_USB_HS_BCR` (`0x0184_1000`) then `GCC_QUSB2_PHY_BCR` (`0x0184_103C`),
//!    and re-enable the USB branches.
//! 5. Select UTMI+ PHY clock in `QSCRATCH_GENERAL_CFG` (`0x01AF_8808`).
//! 6. Apply the 20-entry ordered byte `QUSB2PHY` init table (`0x0006_C000`).
//! 7. Clear `GUSB2PHYCFG0.{ENBLSLPM, SUSPENDUSB20}` (`FUN_813aa030(0)` — NEVER
//!    assert RUMI/VIRTIO-only `GUSB2PHYCFG0.PHYSOFTRST` after PHY init!) and
//!    clear `QSCRATCH` power event IRQs & `RAM1_REG`.
//!
//! Strictly NS-safe under TrustZone: NEVER touches `0x0049_F010` or any
//! Secure-only MPM2/TZ/XPU register.

use core::ptr;

use aarch32_cpu::asm::dsb;
use bg95_embassy_time::qtmr::APCS_QTMR_F0_PA;

use crate::glink_rpm;
use crate::println;

// ---------------------------------------------------------------------------
// GCC USB HS clock & reset registers (exact `apps.elf` ClockBSP offsets)
// ---------------------------------------------------------------------------

const GCC_APCS_GPLL_ENA_VOTE: usize = 0x0184_5000;
const GCC_APCS_CLOCK_BRANCH_ENA_VOTE: usize = 0x0184_5004;
const GCC_GPLL0_MODE: usize = 0x0182_1000;
/// `gcc_pcnoc_usb_clk` (`apps.elf @0x8165fa4c`: `0x27034`).
/// NOTE: NEVER touch `GCC_PCNOC_CFG_CBCR` (`0x0182_701C`): 0 hits in `apps.bin`,
/// 2 hits in `tz.bin` — Secure/RPM XPU-protected!
const GCC_PCNOC_USB_HS_CBCR: usize = 0x0182_7034;

/// `GCC_USB_HS_BCR` (`0x0184_1000`, `apps.elf @0x8165fa68`).
const GCC_USB_HS_BCR: usize = 0x0184_1000;
/// `gcc_usb_hs_system_clk` (`0x0184_1004`, `apps.elf @0x8165fa68`).
const GCC_USB_HS_SYSTEM_CBCR: usize = 0x0184_1004;
/// `gcc_usb_hs_inactivity_timers_clk` (`0x0184_100C`, `apps.elf @0x8165f770`).
const GCC_USB_HS_INACTIVITY_TIMERS_CBCR: usize = 0x0184_100C;
/// `GCC_USB_HS_SYSTEM_CMD_RCGR` (`0x0184_1010`).
const GCC_USB_HS_SYSTEM_CMD_RCGR: usize = 0x0184_1010;
/// `GCC_USB_HS_SYSTEM_CFG_RCGR` (`0x0184_1014`, `0x10B` = GPLL0 / 6 = 133.33 MHz).
const GCC_USB_HS_SYSTEM_CFG_RCGR: usize = 0x0184_1014;
/// `gcc_usb2a_phy_sleep_clk` (`0x0184_102C`, `apps.elf @0x8165f754`).
const GCC_USB2A_PHY_SLEEP_CBCR: usize = 0x0184_102C;
/// `gcc_usb_hs_phy_cfg_ahb_clk` (`0x0184_1030`, `apps.elf @0x8165f95c`).
const GCC_USB_HS_PHY_CFG_AHB_CBCR: usize = 0x0184_1030;
/// `GCC_QUSB2_PHY_BCR` (`0x0184_103C`, `apps.elf @0x813a9b64`).
const GCC_QUSB2_PHY_BCR: usize = 0x0184_103C;

/// `GCC_APCS_CLOCK_BRANCH_ENA_VOTE` bits for TLMM + RPM_MSG_RAM.
const GCC_VOTE_TLMM_AND_MSGRAM: u32 = (1 << 4) | (1 << 5) | (1 << 6);

// ---------------------------------------------------------------------------
// TLMM GPIO 29 — external BG95-M3 USB 3.3 V PHY supply / switch enable
// (`apps.elf` `hsu_vregmgr_npa.c` `FUN_81394b28` `0x2007_C1D0`,
//  `firehose.elf` `FUN_08c552a4` `0x2006_41D0`)
// ---------------------------------------------------------------------------

const TLMM_GPIO29_CFG: usize = 0x0100_0000 + 29 * 0x1000;
const TLMM_GPIO29_IN_OUT: usize = TLMM_GPIO29_CFG + 0x0004;
/// Exact `apps.elf` `FUN_8136bc1a(0x2007_C1D0)` encoding:
/// `PULL=3 (UP) | FUNC_SEL=0 (GPIO) | DRV_STRENGTH=3 (8 mA) | GPIO_OE=1`.
const TLMM_GPIO29_CFG_VAL: u32 = 0x0000_02C3;

// ---------------------------------------------------------------------------
// QUSB2 UTMI+ PHY & DWC3 / QSCRATCH registers
// ---------------------------------------------------------------------------

/// QUSB2 UTMI+ PHY CM/DWC_USB2_SW block (`svd/specs/a7/usb2_phy.yaml`).
const USB2_PHY_BASE: usize = 0x0006_C000;

/// Synopsys DWC3 & QSCRATCH registers touched during `apps.elf` `hsu_init_snps_usb`.
const DWC3_GUSB2PHYCFG0: usize = 0x01A0_C200;
const QSCRATCH_GENERAL_CFG: usize = 0x01AF_8808;
const QSCRATCH_RAM1_REG: usize = 0x01AF_880C;
const QSCRATCH_PWR_EVNT_IRQ_STAT: usize = 0x01AF_8858;
const QSCRATCH_PWR_EVNT_IRQ_MASK: usize = 0x01AF_885C;

/// Exact `apps.elf` `FUN_813aa030(0)` masks for clearing `ENBLSLPM` (bit 8)
/// and `SUSPENDUSB20` (bit 6) in `GUSB2PHYCFG0` (`DAT_813aa42c` / `DAT_813aa458`).
const GUSB2PHYCFG0_CLR_ENBLSLPM_MASK: u32 = 0xFDFE_BEFF;
const GUSB2PHYCFG0_CLR_SUSPEND_MASK: u32 = 0xFDFE_BFBF;

/// Proven 20-entry ordered byte init table (`sbl1_main.elf @0x08c1d9c0` and
/// `apps.elf @0x815c28b8`, `svd/specs/a7/usb2_phy.yaml`).
const USB2_PHY_INIT_SEQ: [(usize, u8); 20] = [
    (0x0C4, 0x05),
    (0x074, 0x12),
    (0x0E8, 0x0D),
    (0x078, 0x88),
    (0x07C, 0xDB),
    (0x08C, 0x23),
    (0x090, 0x60),
    (0x098, 0x63),
    (0x09C, 0x03),
    (0x0A0, 0x1D),
    (0x0A4, 0x03),
    (0x080, 0x61),
    (0x074, 0x12),
    (0x0B0, 0x00),
    (0x078, 0x89),
    (0x0AC, 0x00),
    (0x090, 0xE0),
    (0x060, 0x02),
    (0x074, 0x10),
    (0x090, 0x60),
];

const POLL_LIMIT: u32 = 100_000;

#[inline]
unsafe fn read32(addr: usize) -> u32 {
    unsafe { ptr::read_volatile(addr as *const u32) }
}

#[inline]
unsafe fn write32(addr: usize, val: u32) {
    unsafe { ptr::write_volatile(addr as *mut u32, val) }
}

/// Bounded microsecond delay using NS-readable 19.2 MHz `APCS_QTMR_F0` (`0x0B02_1000`).
fn delay_us_qtmr(us: u32) {
    let ticks = (us.saturating_mul(192) + 9) / 10;
    let qtmr = APCS_QTMR_F0_PA as *const u32;
    let start = unsafe { ptr::read_volatile(qtmr) };
    let mut guard = 0u32;
    while unsafe { ptr::read_volatile(qtmr) }.wrapping_sub(start) < ticks && guard < 4_000_000 {
        guard += 1;
        core::hint::spin_loop();
    }
}

fn enable_cbcr(addr: usize) {
    unsafe {
        write32(addr, read32(addr) | 1);
    }
    dsb();
    for _ in 0..POLL_LIMIT {
        if (unsafe { read32(addr) } & (1 << 31)) == 0 {
            break;
        }
        core::hint::spin_loop();
    }
}

fn disable_cbcr(addr: usize) {
    unsafe {
        write32(addr, read32(addr) & !1);
    }
    dsb();
}

/// Bring up RPM USB/RF rails, TLMM GPIO 29, GPLL0, USB HS GCC clocks/resets,
/// and QUSB2PHY before any DWC3 (`0x01A0_0000`) register access in `apps.mbn`.
pub fn init_usb_hs_clocks_and_phy() {
    // 1. Ensure TLMM and RPM_MSG_RAM AHB clocks are voted on in APCS bank.
    unsafe {
        let vote = read32(GCC_APCS_CLOCK_BRANCH_ENA_VOTE) | GCC_VOTE_TLMM_AND_MSGRAM;
        write32(GCC_APCS_CLOCK_BRANCH_ENA_VOTE, vote);
    }
    dsb();

    // 2. Vote PME9205 USB HS1 rails (LDO2 1.2V + LDO5 1.8V), CXO (clk0),
    //    PCNOC (clk1), BIMC (clk2), and SDR105 RX RF rails (SMPS2/LDO3/LDO6/CLK4)
    //    via GLINK-RPM (`RPM_MSG_RAM` `0x0006_0000`).
    let (usb_acks, rf_acks) = glink_rpm::vote_usb_and_rf_rails();
    println!(
        "  rpm        GLINK-RPM votes: usb_clk={}/5  rf_rails={}/4",
        usb_acks, rf_acks
    );
    delay_us_qtmr(1_000);

    // 3. Drive TLMM GPIO 29 HIGH (`apps.elf` `hsu_vregmgr_npa.c` `FUN_81394b28`
    //    `0x2007_C1D0` & `firehose.elf` `FUN_08c552a4` `0x2006_41D0`) to enable
    //    the external BG95-M3 USB 3.3 V PHY supply / switch.
    unsafe {
        let io = (read32(TLMM_GPIO29_IN_OUT) & 0x3) | 0x2;
        write32(TLMM_GPIO29_IN_OUT, io);
        dsb();
        write32(TLMM_GPIO29_CFG, TLMM_GPIO29_CFG_VAL);
        dsb();
        write32(TLMM_GPIO29_IN_OUT, (read32(TLMM_GPIO29_IN_OUT) & 0x3) | 0x2);
    }
    dsb();
    delay_us_qtmr(1_000);

    // 4. Vote GPLL0 in APCS bank and wait for PLL active/lock (bits [31:30]).
    unsafe {
        let vote = read32(GCC_APCS_GPLL_ENA_VOTE) | 1;
        write32(GCC_APCS_GPLL_ENA_VOTE, vote);
    }
    dsb();
    for _ in 0..POLL_LIMIT {
        if (unsafe { read32(GCC_GPLL0_MODE) } & 0xC000_0000) != 0 {
            break;
        }
        core::hint::spin_loop();
    }

    // 5. Program USB HS system root clock (GPLL0 / 6 = 133.33 MHz: `0x10B`)
    //    and trigger CMD_RCGR update (poll bit 0 clear).
    unsafe {
        write32(GCC_USB_HS_SYSTEM_CFG_RCGR, 0x10B);
        dsb();
        write32(GCC_USB_HS_SYSTEM_CMD_RCGR, 1);
        dsb();
    }
    for _ in 0..POLL_LIMIT {
        if (unsafe { read32(GCC_USB_HS_SYSTEM_CMD_RCGR) } & 1) == 0 {
            break;
        }
        core::hint::spin_loop();
    }

    // 6. Exact `apps.elf` `hsu_init_snps_usb` (`fn_0x8134fece.c`) clock/reset cycle:
    //    enable branches -> settle -> disable resettable branches -> pulse
    //    GCC_USB_HS_BCR then GCC_QUSB2_PHY_BCR -> re-enable all USB branches.
    enable_cbcr(GCC_USB_HS_PHY_CFG_AHB_CBCR);
    enable_cbcr(GCC_USB_HS_SYSTEM_CBCR);
    enable_cbcr(GCC_USB_HS_INACTIVITY_TIMERS_CBCR);
    enable_cbcr(GCC_PCNOC_USB_HS_CBCR);
    enable_cbcr(GCC_USB2A_PHY_SLEEP_CBCR);
    delay_us_qtmr(200);

    disable_cbcr(GCC_USB_HS_SYSTEM_CBCR);
    disable_cbcr(GCC_USB_HS_PHY_CFG_AHB_CBCR);
    disable_cbcr(GCC_USB_HS_INACTIVITY_TIMERS_CBCR);
    disable_cbcr(GCC_PCNOC_USB_HS_CBCR);

    unsafe {
        write32(GCC_USB_HS_BCR, read32(GCC_USB_HS_BCR) | 1);
    }
    dsb();
    delay_us_qtmr(200);
    unsafe {
        write32(GCC_USB_HS_BCR, read32(GCC_USB_HS_BCR) & !1);
    }
    dsb();
    unsafe {
        write32(GCC_QUSB2_PHY_BCR, read32(GCC_QUSB2_PHY_BCR) | 1);
    }
    dsb();
    delay_us_qtmr(200);
    unsafe {
        write32(GCC_QUSB2_PHY_BCR, read32(GCC_QUSB2_PHY_BCR) & !1);
    }
    dsb();
    delay_us_qtmr(200);

    // Re-enable all USB branch clocks after BCR release.
    enable_cbcr(GCC_USB_HS_PHY_CFG_AHB_CBCR);
    enable_cbcr(GCC_USB_HS_SYSTEM_CBCR);
    enable_cbcr(GCC_USB_HS_INACTIVITY_TIMERS_CBCR);
    enable_cbcr(GCC_PCNOC_USB_HS_CBCR);
    enable_cbcr(GCC_USB2A_PHY_SLEEP_CBCR);

    // 7. Select UTMI+ PHY clock in QSCRATCH_GENERAL_CFG (`hsu_clkmgr_select_utmi_clk`,
    //    `fn_0x813a9d88.c`): set bit 8, bit 0, bit 3, then clear bit 8.
    unsafe {
        write32(QSCRATCH_GENERAL_CFG, read32(QSCRATCH_GENERAL_CFG) | 0x100);
        dsb();
        delay_us_qtmr(100);
        write32(QSCRATCH_GENERAL_CFG, read32(QSCRATCH_GENERAL_CFG) | 0x001);
        dsb();
        delay_us_qtmr(100);
        write32(QSCRATCH_GENERAL_CFG, read32(QSCRATCH_GENERAL_CFG) | 0x008);
        dsb();
        delay_us_qtmr(100);
        write32(QSCRATCH_GENERAL_CFG, read32(QSCRATCH_GENERAL_CFG) & !0x100);
        dsb();
    }

    // 8. Apply the proven 20-entry QUSB2PHY byte-write init sequence (`fn_0x8134fe68.c`).
    for &(off, val) in &USB2_PHY_INIT_SEQ {
        unsafe {
            ptr::write_volatile((USB2_PHY_BASE + off) as *mut u8, val);
        }
    }
    dsb();
    delay_us_qtmr(200);

    // 9. Exact `apps.elf` real-silicon tail (`fn_0x8134fece.c` -> `fn_0x813aa030(0)`):
    //    clear `ENBLSLPM` (bit 8) and `SUSPENDUSB20` (bit 6) in `GUSB2PHYCFG0`
    //    (NEVER assert RUMI/VIRTIO-only `GUSB2PHYCFG0.PHYSOFTRST` bit 31!),
    //    W1C `QSCRATCH_PWR_EVNT_IRQ_STAT`, enable bits 4 & 5 in `IRQ_MASK`,
    //    and clear `QSCRATCH_RAM1_REG`.
    unsafe {
        let mut cfg = read32(DWC3_GUSB2PHYCFG0);
        if (cfg & (1 << 8)) != 0 {
            cfg &= GUSB2PHYCFG0_CLR_ENBLSLPM_MASK;
            write32(DWC3_GUSB2PHYCFG0, cfg);
        }
        if (cfg & (1 << 6)) != 0 {
            cfg &= GUSB2PHYCFG0_CLR_SUSPEND_MASK;
            write32(DWC3_GUSB2PHYCFG0, cfg);
        }
        let st = read32(QSCRATCH_PWR_EVNT_IRQ_STAT);
        write32(QSCRATCH_PWR_EVNT_IRQ_STAT, st);
        write32(QSCRATCH_PWR_EVNT_IRQ_MASK, 0);
        write32(QSCRATCH_PWR_EVNT_IRQ_MASK, 0x10);
        write32(QSCRATCH_PWR_EVNT_IRQ_MASK, 0x30);
        write32(QSCRATCH_RAM1_REG, 0);
    }
    dsb();
    delay_us_qtmr(100);
}
