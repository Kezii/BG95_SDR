//! PME9205 PMIC RF Rails, SPMI `PMIC_ARB v2`, and `QDSP6v67` Cold-Boot Driver.
//!
//! Pure `no_std`, zero-allocation, zero-`unsafe` hardware-sequencing logic for
//! bringing up the Quectel BG95-M3 (Qualcomm MDM9205 + companion PME9205 PMIC +
//! SDR105 RFIC) directly from **PBL EDL (`05c6:9008`)** in Cortex-A7 Secure SVC
//! mode — without SBL1, RPM, TrustZone, or DDR.
//!
//! Every physical base address, SPMI channel entry, PME9205 regulator/clock
//! offset, voltage step formula, and `QDSP6v67` boot register write is proven
//! directly from stock BG95-M3 binaries (`rpm.elf`, `sbl1_main.elf`,
//! `firehose.elf`, `tz.elf`, `qdsp6sw.elf`, `apps.elf`); see
//! `docs/EDL_COLD_RF_BRINGUP.md` for full disassembly citations.
//!
//! # Safety Posture
//!
//! * All MMIO accesses go through the [`MmioBus`] trait so the driver is
//!   100% host-testable against an in-memory mock SoC/PMIC and keeps
//!   `#![forbid(unsafe_code)]`.
//! * Probing ([`PmicArbV2::probe_pme9205_revid`], [`PmicArbV2::probe_rail`]) is
//!   strictly read-only.
//! * [`PmicArbV2::enable_rf_rails`] only configures the RF supply tree
//!   (`SMPS2`, `LDO5`, `LDO3` SDR105 1.3 V, `LDO6` SDR105 1.8 V, `CLK0` XO, and
//!   `CLK4` `RF_CLK1` 19.2 MHz) and **refuses** to modify core SoC rails
//!   (`SMPS1`, `LDO1` `VDD_CX`, `LDO4` `VDD_MX`).

#![forbid(unsafe_code)]
#![deny(missing_docs)]

// ============================================================================
// MMIO Bus Abstraction
// ============================================================================

/// Platform MMIO + barrier + microsecond delay interface.
///
/// Bare-metal Cortex-A7 firmware implements this over volatile MMIO loads and
/// stores (`PA` identity-mapped in Secure SVC), `dsb sy`, and the 19.2 MHz
/// `APCS_QTMR` (`0x0B02_4000`). Host unit tests supply a deterministic mock.
pub trait MmioBus {
    /// Read a 32-bit device register at physical address `addr`.
    fn read32(&mut self, addr: usize) -> u32;
    /// Write a 32-bit device register at physical address `addr`.
    fn write32(&mut self, addr: usize, val: u32);
    /// Data synchronization barrier (`dsb sy` on ARMv7-A).
    fn dsb(&mut self);
    /// Busy-wait for at least `us` microseconds.
    fn delay_us(&mut self, us: u32);
}

// ============================================================================
// Physical Base Addresses & Register Offsets (All [P] Stock-Proven)
// ============================================================================

use bg95_pac::offsets::a7::{gcc as gcc_reg, spmi_cfg_top as spmi_reg, tcsr as tcsr_reg};
use bg95_pac::offsets::dsp::qdsp6ss_pub as q6_reg;

/// SPMI `PMIC_ARB v2` physical base (`apps.elf` BaseMap #37, `sbl1_main.elf`, from `bg95-pac`).
pub const PMIC_ARB_BASE: usize = spmi_reg::BASE;
/// `SPMI_GENI_CFG` offset (`+0xA000`): `+0x00` enable, `+0x18` cfg (`0x17F`),
/// `+0x28` halt status, `+0x2C` errstat, `+0x48` ctrl.
pub const SPMI_GENI_CFG_OFF: usize = spmi_reg::SPMI_GENI_CFG;
/// `SPMI_GENI_CFG + 0x18` (`0x0200_A018`; SBL1 sets `0x17F`).
pub const SPMI_GENI_CFG_18_OFF: usize = spmi_reg::SPMI_GENI_CFG_18;
/// `SPMI_GENI_CFG + 0x28` (`0x0200_A028`; bit 0 == 0 when bus running).
pub const SPMI_GENI_STAT_OFF: usize = spmi_reg::SPMI_GENI_STAT;
/// `SPMI_GENI_CFG + 0x2C` (`0x0200_A02C`; bit 0 checked by `SpmiCfg_Init`).
pub const SPMI_GENI_ERRSTAT_OFF: usize = spmi_reg::SPMI_GENI_ERRSTAT;
/// `SPMI_GENI_CFG + 0x48` (`0x0200_A048`; bit 0 cleared by `SpmiCfg_Init`).
pub const SPMI_GENI_48_OFF: usize = spmi_reg::SPMI_GENI_48;
/// `SPMI_PIC_OWNER` per-channel owner EE table (`0x0200_A700 + 4*ch`).
pub const SPMI_PIC_OWNER_OFF: usize = spmi_reg::SPMI_PIC_OWNER;
/// `SPMI_PVC_CFG` (`0x0200_AB00`, cleared by `SpmiCfg_Init`).
pub const SPMI_PVC_CFG_OFF: usize = spmi_reg::SPMI_PVC_CFG;
/// `SPMI_GENI_CTRL` (`0x0200_AF04`; bit 8 `0x100` set by `SpmiCfg_Init`).
pub const SPMI_GENI_AF04_OFF: usize = spmi_reg::SPMI_GENI_AF04;
/// `SPMI_CFG` (`0x0200_B000`).
pub const SPMI_CFG_OFF: usize = spmi_reg::SPMI_CFG_ERRSTAT;
/// `PMIC_ARB_CHAN_TBL` (`0x0200_F800`, 128 × 32-bit entries `(usid<<16)|(pid<<8)`).
pub const PMIC_ARB_CHAN_TBL_OFF: usize = spmi_reg::PMIC_ARB_CHAN_TBL;
/// Total hardware channel slots in `PMIC_ARB_CHAN_TBL`.
pub const PMIC_ARB_MAX_CHANS: usize = 128;
/// `PMIC_ARB_CORE` owner/write command window (`+0x400000`).
pub const PMIC_ARB_CORE_OFF: usize = spmi_reg::ARB_CH_CMD;
/// `PMIC_ARB_OBS` observer/read command window (`+0xC00000`).
pub const PMIC_ARB_OBS_OFF: usize = spmi_reg::ARB_CH_OBS_CMD;
/// `SPMI_PIC` per-channel IRQ control (`+0x1800000 + ch*0x1000`).
pub const SPMI_PIC_OFF: usize = spmi_reg::SPMI_PIC_CH_ACC_ENABLE;
/// Stride per SPMI channel inside `CORE` and `OBS` windows (`ch << 15`).
pub const PMIC_ARB_CH_STRIDE: usize = spmi_reg::ARB_CH_CMD_STRIDE;
/// Stride per Execution Environment inside a channel page (`ee << 12`).
pub const PMIC_ARB_EE_STRIDE: usize = spmi_reg::SPMI_PIC_PEND_STRIDE;

/// Per-channel `PMIC_ARB` register offsets (`apps.elf 0x81540520`, `rpm.elf 0x205e18`).
pub mod arb_reg {
    use bg95_pac::offsets::a7::spmi_cfg_top as spmi_reg;

    /// Command trigger register (`OPCODE[31:27] | PRIO[26] | ADDR[11:4] | LEN_M1[2:0]`).
    pub const CMD: usize = 0;
    /// Channel priority/arbitration config.
    pub const CONFIG: usize = spmi_reg::ARB_CH_CONFIG - spmi_reg::ARB_CH_CMD;
    /// Transaction status (`DONE[0]`, `FAILURE[1]`, `DENIED[2]`, `DROPPED[3]`).
    pub const STATUS: usize = spmi_reg::ARB_CH_STATUS - spmi_reg::ARB_CH_CMD;
    /// Write payload bytes `0..3` (little-endian).
    pub const WDATA0: usize = spmi_reg::ARB_CH_TX_DATA0 - spmi_reg::ARB_CH_CMD;
    /// Write payload bytes `4..7` (little-endian).
    pub const WDATA1: usize = spmi_reg::ARB_CH_TX_DATA1 - spmi_reg::ARB_CH_CMD;
    /// Read reply bytes `0..3` (little-endian).
    pub const RDATA0: usize = spmi_reg::ARB_CH_RDATA0 - spmi_reg::ARB_CH_CMD;
    /// Read reply bytes `4..7` (little-endian).
    pub const RDATA1: usize = spmi_reg::ARB_CH_RDATA1 - spmi_reg::ARB_CH_CMD;

    /// `STATUS.DONE` (bit 0).
    pub const STS_DONE: u32 = 1 << 0;
    /// `STATUS.FAILURE` (bit 1 — slave NACK / bus busy, error 5).
    pub const STS_FAILURE: u32 = 1 << 1;
    /// `STATUS.DENIED` (bit 2 — EE ownership/security denied, error 6).
    pub const STS_DENIED: u32 = 1 << 2;
    /// `STATUS.DROPPED` (bit 3 — hard bus error, error 7).
    pub const STS_DROPPED: u32 = 1 << 3;

    /// `CMD` opcode: `EXT_WRITEL` (`0`).
    pub const OP_EXT_WRITEL: u32 = 0 << 27;
    /// `CMD` opcode: `EXT_READL` (`1`).
    pub const OP_EXT_READL: u32 = 1 << 27;
}

/// Execution Environment (EE) index for Cortex-A7 APSS (`EE 0`).
pub const EE_APSS: u8 = 0;
/// Execution Environment (EE) index for TrustZone (`EE 1`).
pub const EE_TZ: u8 = 1;
/// Execution Environment (EE) index for Hexagon MSS (`EE 2`).
pub const EE_MSS: u8 = 2;
/// Execution Environment (EE) index for RPM Cortex-M3 (`EE 4`).
pub const EE_RPM: u8 = 4;

/// GCC (`CLK_CTL`) physical base (`PA 0x0180_0000`, from `bg95-pac`).
pub const GCC_BASE: usize = gcc_reg::BASE;
/// `GCC_SPMI_SER_CBCR` (`0x0182_E01C`).
pub const GCC_SPMI_SER_CBCR: usize = GCC_BASE + gcc_reg::GCC_SPMI_SER_CBCR;
/// `GCC_SPMI_AHB_CBCR` (`0x0182_E03C`).
pub const GCC_SPMI_AHB_CBCR: usize = GCC_BASE + gcc_reg::GCC_SPMI_AHB_CBCR;
/// `GCC_APCS_CLOCK_BRANCH_ENA_VOTE` (`0x0184_5004`).
pub const GCC_APCS_BRANCH_VOTE: usize = GCC_BASE + gcc_reg::GCC_APCS_CLOCK_BRANCH_ENA_VOTE;
/// Bit 3 in `*_CLOCK_BRANCH_ENA_VOTE`: `gcc_spmi_pcnoc_ahb_clk`.
pub const GCC_VOTE_SPMI_PCNOC_AHB: u32 = 1 << 3;

/// `GCC_MSS_Q6_BIMC_AXI_CMD_RCGR` (`0x0183_2004`).
pub const GCC_MSS_Q6_BIMC_AXI_CMD_RCGR: usize = GCC_BASE + gcc_reg::GCC_MSS_Q6_BIMC_AXI_CMD_RCGR;
/// `GCC_MSS_RESTART` (`0x0183_E000`; bit 0: `1` = assert reset, `0` = release; `tz.elf 0x81ef831c`).
pub const GCC_MSS_RESTART: usize = GCC_BASE + gcc_reg::GCC_MSS_RESTART;
/// `GCC_MSS_CFG_AHB_CBCR` (`0x0184_9000`; `tz.elf 0x81ef8338`).
pub const GCC_MSS_CFG_AHB_CBCR: usize = GCC_BASE + gcc_reg::GCC_MSS_CFG_AHB_CBCR;
/// `GCC_MSS_Q6_BIMC_AXI_CBCR` (`0x0184_9004`; `tz.elf 0x81ef8364`).
pub const GCC_MSS_Q6_BIMC_AXI_CBCR: usize = GCC_BASE + gcc_reg::GCC_MSS_Q6_BIMC_AXI_CBCR;

/// `QDSP6SS_PUB` physical base (`PA 0x0408_0000`; `tz.elf`, `qdsp6sw.elf`, from `bg95-pac`).
pub const QDSP6SS_PUB_BASE: usize = q6_reg::PA_BASE;
/// `QDSP6SS_RST_EVB` (`+0x0010`: `(entry_pa >> 4) & 0x0FFF_FFF0`; `tz.elf 0x81ed6428`).
pub const QDSP6SS_RST_EVB: usize = QDSP6SS_PUB_BASE + q6_reg::QDSP6SS_RST_EVB;
/// `QDSP6SS_CORE_CBCR` (`+0x0020`; `tz.elf 0x81ef83ec`).
pub const QDSP6SS_CORE_CBCR: usize = QDSP6SS_PUB_BASE + q6_reg::QDSP6SS_CORE_CBCR;
/// `QDSP6SS_CORE_CMD_RCGR` (`+0x0028`; `qdsp6sw.elf 0x80001538`).
pub const QDSP6SS_CORE_CMD_RCGR: usize = QDSP6SS_PUB_BASE + q6_reg::QDSP6SS_CORE_CMD_RCGR;
/// `QDSP6SS_CORE_CFG_RCGR` (`+0x002C`; `qdsp6sw.elf 0x800014ec`).
pub const QDSP6SS_CORE_CFG_RCGR: usize = QDSP6SS_PUB_BASE + q6_reg::QDSP6SS_CORE_CFG_RCGR;
/// `QDSP6SS_XO_CBCR` (`+0x0038`; `tz.elf 0x81ef83c2`).
pub const QDSP6SS_XO_CBCR: usize = QDSP6SS_PUB_BASE + q6_reg::QDSP6SS_XO_CBCR;
/// `QDSP6SS_SLEEP_CBCR` (`+0x003C`; `tz.elf 0x81ef839e`).
pub const QDSP6SS_SLEEP_CBCR: usize = QDSP6SS_PUB_BASE + q6_reg::QDSP6SS_SLEEP_CBCR;
/// `QDSP6SS_PLL_MODE` (`+0x0200`; `qdsp6sw.elf 0x80001470`).
pub const QDSP6SS_PLL_MODE: usize = QDSP6SS_PUB_BASE + q6_reg::QDSP6SS_PLL_MODE;
/// `QDSP6SS_BOOT_CORE_START` (`+0x0400`; QDSP6v67 Boot FSM; `tz.elf 0x81ef8418`).
pub const QDSP6SS_BOOT_CORE_START: usize = QDSP6SS_PUB_BASE + q6_reg::QDSP6SS_BOOT_CORE_START;
/// `QDSP6SS_BOOT_CMD` (`+0x0404`; QDSP6v67 Boot FSM trigger; `tz.elf 0x81ef8426`).
pub const QDSP6SS_BOOT_CMD: usize = QDSP6SS_PUB_BASE + q6_reg::QDSP6SS_BOOT_CMD;
/// `QDSP6SS_BOOT_STATUS` (`+0x0408`; bit 0 == 1 when FSM complete; `tz.elf 0x81ef8428`).
pub const QDSP6SS_BOOT_STATUS: usize = QDSP6SS_PUB_BASE + q6_reg::QDSP6SS_BOOT_STATUS;

/// `TCSR_MSSQ6_HALTREQ` (`0x0194_F000`; `tz.elf 0x81ef84bc`).
pub const TCSR_MSSQ6_HALTREQ: usize = tcsr_reg::BASE + tcsr_reg::TCSR_MSSQ6_HALTREQ;
/// `TCSR_MSSQ6_HALTACK` (`0x0194_F004`; `tz.elf 0x81ef84c0`).
pub const TCSR_MSSQ6_HALTACK: usize = tcsr_reg::BASE + tcsr_reg::TCSR_MSSQ6_HALTACK;
/// `TCSR_MSS_NC_HALTREQ` (`0x0195_1000`; `tz.elf 0x81ef84e2`).
pub const TCSR_MSS_NC_HALTREQ: usize = tcsr_reg::BASE + tcsr_reg::TCSR_MSS_NC_HALTREQ;
/// `TCSR_MSS_NC_HALTACK` (`0x0195_1004`; `tz.elf 0x81ef84e6`).
pub const TCSR_MSS_NC_HALTACK: usize = tcsr_reg::BASE + tcsr_reg::TCSR_MSS_NC_HALTACK;

// ============================================================================
// Complete 57-Channel BG95-M3 Live SPMI Channel Mapping Table [P]
// ============================================================================

/// Complete 57-channel SBL1-programmed `PMIC_ARB_CHAN_TBL` (`PA 0x0200_F800`)
/// measured identically across two live BG95-M3 silicon censuses.
///
/// Word encoding: `(usid << 16) | (pid << 8)`.
pub const BG95_SPMI_CHAN_TBL: [u32; 57] = [
    /*  0 */ 0x0000_C000, /*  1 */ 0x0001_BF00, /*  2 */ 0x0001_BE00,
    /*  3 */ 0x0001_BD00, /*  4 */ 0x0001_BC00, /*  5 */ 0x0000_0800,
    /*  6 */ 0x0000_6200, /*  7 */ 0x0000_5B00, /*  8 */ 0x0000_2400,
    /*  9 */ 0x0000_3100, /* 10 */ 0x0000_C200, /* 11 */ 0x0000_C100,
    /* 12 */ 0x0000_C300, /* 13 */ 0x0000_7000, /* 14 */ 0x0000_6000,
    /* 15 */ 0x0000_6100, /* 16 */ 0x0000_0A00, /* 17 */ 0x0000_3200,
    /* 18 */ 0x0000_0900, /* 19 */ 0x0000_5400, /* 20 */ 0x0000_3F00,
    /* 21 */ 0x0000_5000, /* 22 */ 0x0001_1600, /* 23 */ 0x0001_4200,
    /* 24 */ 0x0001_4100, /* 25 */ 0x0000_7300, /* 26 */ 0x0001_1900,
    /* 27 */ 0x0001_1800, /* 28 */ 0x0001_1000, /* 29 */ 0x0001_0100,
    /* 30 */ 0x0001_4400, /* 31 */ 0x0001_4300, /* 32 */ 0x0000_5F00,
    /* 33 */ 0x0000_5E00, /* 34 */ 0x0001_4000, /* 35 */ 0x0000_5A00,
    /* 36 */ 0x0000_5900, /* 37 */ 0x0001_1700, /* 38 */ 0x0000_5100,
    /* 39 */ 0x0001_1500, /* 40 */ 0x0001_1400, /* 41 */ 0x0000_3D00,
    /* 42 */ 0x0000_3C00, /* 43 */ 0x0000_3900, /* 44 */ 0x0000_3700,
    /* 45 */ 0x0000_3600, /* 46 */ 0x0002_0800, /* 47 */ 0x0000_7400,
    /* 48 */ 0x0000_2C00, /* 49 */ 0x0000_7200, /* 50 */ 0x0000_7100,
    /* 51 */ 0x0001_4600, /* 52 */ 0x0001_4500, /* 53 */ 0x0000_0600,
    /* 54 */ 0x0000_0500, /* 55 */ 0x0000_0100, /* 56 */ 0x0000_0400,
];

/// Pack a `(usid, pid)` pair into a `PMIC_ARB_CHAN_TBL` word.
pub const fn pack_chan_entry(usid: u8, pid: u8) -> u32 {
    (((usid as u32) & 0xF) << 16) | ((pid as u32) << 8)
}

/// Look up the live BG95-M3 SPMI channel index (`0..57`) for `(usid, pid)`.
pub const fn lookup_bg95_channel(usid: u8, pid: u8) -> Option<u8> {
    let target = pack_chan_entry(usid, pid);
    let mut i = 0;
    while i < BG95_SPMI_CHAN_TBL.len() {
        if BG95_SPMI_CHAN_TBL[i] == target {
            return Some(i as u8);
        }
        i += 1;
    }
    None
}

// ============================================================================
// PME9205 Register Offsets & Rail / Clock Tables [P]
// ============================================================================

/// Common PME9205 SPMI peripheral register offsets (`rpm.elf 0x0029_2C80..0x0029_2CE0`).
pub mod pme9205_reg {
    /// Analog minor revision (`REVID`: `0x00`).
    pub const REVISION3: u8 = 0x02;
    /// Analog major revision (`REVID`: `0x03`).
    pub const REVISION4: u8 = 0x03;
    /// Peripheral type (`REVID`: `0x51` `'Q'`; `ULT_BUCK`: `0x22`; `ULT_LDO`: `0x21`; `CLK`: `0x06`).
    pub const PERPH_TYPE: u8 = 0x04;
    /// Peripheral subtype (`REVID`: `0x24` = PME9205).
    pub const PERPH_SUBTYPE: u8 = 0x05;
    /// Regulator/clock status (`bit 7 = VREG_OK / CLK_OK`, `bit 2 = VREG_SETTLED`, `bit 0 = VREG_READY`).
    pub const STATUS: u8 = 0x08;
    /// Secondary status (`0x09`).
    pub const STATUS2: u8 = 0x09;
    /// ULT regulator voltage range select (`0x00` = Range 0).
    pub const VOLTAGE_CTL1: u8 = 0x40;
    /// ULT regulator 8-bit `VSET` voltage step register.
    pub const VOLTAGE_CTL2: u8 = 0x41;
    /// Clock buffer drive strength control (`CLK` peripherals only).
    pub const CLK_DRV_CTL1: u8 = 0x44;
    /// Regulator power mode control (`0x80` = NPM active, `0x00` = LPM).
    pub const MODE_CTL: u8 = 0x45;
    /// Software enable control (`bit 7 = 0x80` `SW_EN`; clocks: `bit 0 = 0x01` `PIN_CTRL_EN`).
    pub const EN_CTL: u8 = 0x46;
    /// Pull-down control (`0x48`).
    pub const PD_CTL: u8 = 0x48;

    /// `STATUS` bit 7 (`VREG_OK` for SMPS/LDO, `CLK_OK` for clock buffers).
    pub const STATUS_OK_BIT: u8 = 0x80;
    /// `EN_CTL` bit 7 (`SW_EN`).
    pub const EN_CTL_SW_EN: u8 = 0x80;
    /// `MODE_CTL` bit 7 (Normal Power Mode / active high-current).
    pub const MODE_CTL_NPM: u8 = 0x80;

    /// Expected 4-byte PME9205 `REVID` (`SID 0, PID 0x01`, regs `0x02..0x05`).
    pub const PME9205_REVID_BYTES: [u8; 4] = [0x00, 0x03, 0x51, 0x24];
    /// SPMI channel index for PME9205 `REVID` (`SID 0, PID 0x01`).
    pub const CH_REVID: u8 = 55;
}

/// PME9205 regulator hardware class (`rpm.elf 0x0029_2AE0..0x0029_2C34`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RailKind {
    /// `ULT_BUCK_CTL1` (`type 0x22`, `subtype 0x0D`): 375–1562.5 mV, 12.5 mV/step.
    UltBuckLow,
    /// `ULT_BUCK_CTL4` (`type 0x22`, `subtype 0x10`): 1550–3125 mV, 25.0 mV/step.
    UltBuckHigh,
    /// `ULT N-LDO` (`type 0x21`, `subtype 0x13`): 375–1537.5 mV, 12.5 mV/step.
    UltNLdo,
    /// `ULT P-LDO` (`type 0x21`, `subtype 0x28`): 1750–3337.5 mV, 12.5 mV/step.
    UltPLdo,
}

impl RailKind {
    /// Hardware `(range0_min_uv, range0_max_uv, step_uv)` proven in `rpm.elf`.
    pub const fn range0_uv(self) -> (u32, u32, u32) {
        match self {
            RailKind::UltBuckLow => (375_000, 1_562_500, 12_500),
            RailKind::UltBuckHigh => (1_550_000, 3_125_000, 25_000),
            RailKind::UltNLdo => (375_000, 1_537_500, 12_500),
            RailKind::UltPLdo => (1_750_000, 3_337_500, 12_500),
        }
    }

    /// Expected `(PERPH_TYPE, PERPH_SUBTYPE)` header bytes.
    pub const fn type_subtype(self) -> (u8, u8) {
        match self {
            RailKind::UltBuckLow => (0x22, 0x0D),
            RailKind::UltBuckHigh => (0x22, 0x10),
            RailKind::UltNLdo => (0x21, 0x13),
            RailKind::UltPLdo => (0x21, 0x28),
        }
    }
}

/// Static descriptor for one PME9205 SMPS or LDO voltage regulator `[P]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pme9205Rail {
    /// Human-readable rail name (e.g. `"LDO3_SDR105_1P3"`).
    pub name: &'static str,
    /// SPMI Slave ID (`1` for all PME9205 regulators).
    pub usid: u8,
    /// SPMI Peripheral ID (`0x14`/`0x17` SMPS, `0x40..0x46` LDO1..7).
    pub pid: u8,
    /// Live BG95-M3 `PMIC_ARB` channel index.
    pub channel: u8,
    /// Hardware regulator class (determines Range 0 min/max/step).
    pub kind: RailKind,
    /// RPM-proven minimum safe voltage in microvolts (`rpm.elf 0x0029_2D2C`).
    pub min_uv: u32,
    /// RPM-proven maximum safe voltage in microvolts (`rpm.elf 0x0029_2D2C`).
    pub max_uv: u32,
    /// Target active voltage in microvolts (from `qdsp6sw.elf`/`apps.elf` PAM).
    pub target_uv: u32,
    /// True if touching this rail could destabilize the Cortex-A7 / SoC core.
    pub core_protected: bool,
}

impl Pme9205Rail {
    /// Compute the Range 0 `(VOLTAGE_CTL1, VOLTAGE_CTL2)` pair for `req_uv`.
    ///
    /// Clamps/validates against `[self.min_uv, self.max_uv]` and rounds up to
    /// the next exact hardware step (`ceil((req_uv - hw_min) / step)`).
    pub const fn encode_voltage(&self, req_uv: u32) -> Result<(u8, u8, u32), BringupError> {
        if req_uv < self.min_uv || req_uv > self.max_uv {
            return Err(BringupError::VoltageOutOfBounds);
        }
        let (hw_min, hw_max, step) = self.kind.range0_uv();
        if req_uv < hw_min || req_uv > hw_max {
            return Err(BringupError::VoltageOutOfBounds);
        }
        let steps = (req_uv - hw_min + step - 1) / step;
        let actual_uv = hw_min + steps * step;
        if steps > 0xFF || actual_uv > hw_max {
            return Err(BringupError::VoltageOutOfBounds);
        }
        Ok((0x00, steps as u8, actual_uv))
    }

    /// Decode a Range 0 `VOLTAGE_CTL2` step byte back to microvolts.
    pub const fn decode_voltage(&self, ctl2_step: u8) -> u32 {
        let (hw_min, _, step) = self.kind.range0_uv();
        hw_min + (ctl2_step as u32) * step
    }
}

/// Static descriptor for one PME9205 clock buffer (`SID 0, PID 0x50..0x5D`) `[P]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pme9205Clk {
    /// Human-readable clock name (e.g. `"CLK4_RF_CLK1"`).
    pub name: &'static str,
    /// SPMI Slave ID (`0`).
    pub usid: u8,
    /// SPMI Peripheral ID (`0x50 + clk_idx`).
    pub pid: u8,
    /// Live BG95-M3 `PMIC_ARB` channel index.
    pub channel: u8,
    /// RPM `clka` resource index (`0..13`).
    pub clk_idx: u8,
    /// `pm_clk_type` enum code from `rpm.elf 0x0029_2D14`.
    pub pm_clk_type: u8,
}

/// PME9205 `SMPS1` (`1:0x14`, Ch 40): N-LDO parent (`LDO1..4`), protected.
pub const RAIL_SMPS1: Pme9205Rail = Pme9205Rail {
    name: "SMPS1_NLDO_PARENT",
    usid: 1,
    pid: 0x14,
    channel: 40,
    kind: RailKind::UltBuckLow,
    min_uv: 1_200_000,
    max_uv: 1_400_000,
    target_uv: 1_350_000,
    core_protected: true,
};

/// PME9205 `SMPS2` (`1:0x17`, Ch 37): P-LDO parent (`LDO5..7`) & RF supply
/// (`rf1_tech_init` 1.900 V standby / 2.400 V active).
pub const RAIL_SMPS2: Pme9205Rail = Pme9205Rail {
    name: "SMPS2_S2A_RF_PARENT",
    usid: 1,
    pid: 0x17,
    channel: 37,
    kind: RailKind::UltBuckHigh,
    min_uv: 1_800_000,
    max_uv: 2_400_000,
    target_uv: 1_900_000,
    core_protected: false,
};

/// PME9205 `LDO1` (`1:0x40`, Ch 34): `VDD_CX` (`/pmic/client/rail_cx`), protected.
pub const RAIL_LDO1_CX: Pme9205Rail = Pme9205Rail {
    name: "LDO1_VDD_CX",
    usid: 1,
    pid: 0x40,
    channel: 34,
    kind: RailKind::UltNLdo,
    min_uv: 496_000,
    max_uv: 1_328_000,
    target_uv: 1_050_000,
    core_protected: true,
};

/// PME9205 `LDO2` (`1:0x41`, Ch 24): `USB_HS1` 1.2 V PHY core.
pub const RAIL_LDO2_USB1P2: Pme9205Rail = Pme9205Rail {
    name: "LDO2_USB_HS1_1P2",
    usid: 1,
    pid: 0x41,
    channel: 24,
    kind: RailKind::UltNLdo,
    min_uv: 1_200_000,
    max_uv: 1_232_000,
    target_uv: 1_200_000,
    core_protected: false,
};

/// PME9205 `LDO3` (`1:0x42`, Ch 23): **SDR105 `VREG_RF_1P3`** (`rf1_tech_lte/gps/1x`:
/// 1.228 V requested, RPM bounds 1.232–1.296 V → 1.2375 V `vset = 0x45`).
pub const RAIL_LDO3_SDR105_1P3: Pme9205Rail = Pme9205Rail {
    name: "LDO3_SDR105_VREG_RF_1P3",
    usid: 1,
    pid: 0x42,
    channel: 23,
    kind: RailKind::UltNLdo,
    min_uv: 1_232_000,
    max_uv: 1_296_000,
    target_uv: 1_237_500,
    core_protected: false,
};

/// PME9205 `LDO4` (`1:0x43`, Ch 31): `VDD_MX` (`/pmic/client/rail_mx`), protected.
pub const RAIL_LDO4_MX: Pme9205Rail = Pme9205Rail {
    name: "LDO4_VDD_MX",
    usid: 1,
    pid: 0x43,
    channel: 31,
    kind: RailKind::UltNLdo,
    min_uv: 496_000,
    max_uv: 1_328_000,
    target_uv: 1_050_000,
    core_protected: true,
};

/// PME9205 `LDO5` (`1:0x44`, Ch 30): 1.800 V IO / USB_HS1 / ANT1 / PLL_SR2 / QFPROM / CODEC.
pub const RAIL_LDO5_IO_ANT_1P8: Pme9205Rail = Pme9205Rail {
    name: "LDO5_IO_USB_ANT1_PLL_1P8",
    usid: 1,
    pid: 0x44,
    channel: 30,
    kind: RailKind::UltPLdo,
    min_uv: 1_800_000,
    max_uv: 1_800_000,
    target_uv: 1_800_000,
    core_protected: false,
};

/// PME9205 `LDO6` (`1:0x45`, Ch 52): **SDR105 `VREG_RF_1P8`** (`rf1_tech_lte/gps/1x`: 1.800 V).
pub const RAIL_LDO6_SDR105_1P8: Pme9205Rail = Pme9205Rail {
    name: "LDO6_SDR105_VREG_RF_1P8",
    usid: 1,
    pid: 0x45,
    channel: 52,
    kind: RailKind::UltPLdo,
    min_uv: 1_800_000,
    max_uv: 1_800_000,
    target_uv: 1_800_000,
    core_protected: false,
};

/// PME9205 `LDO7` (`1:0x46`, Ch 51): 1.800 V `UIM1` SIM supply.
pub const RAIL_LDO7_UIM1_1P8: Pme9205Rail = Pme9205Rail {
    name: "LDO7_UIM1_1P8",
    usid: 1,
    pid: 0x46,
    channel: 51,
    kind: RailKind::UltPLdo,
    min_uv: 1_800_000,
    max_uv: 1_800_000,
    target_uv: 1_800_000,
    core_protected: false,
};

/// Complete table of all 9 PME9205 voltage regulators (`SMPS1..2`, `LDO1..7`).
pub const PME9205_RAILS: [Pme9205Rail; 9] = [
    RAIL_SMPS1,
    RAIL_SMPS2,
    RAIL_LDO1_CX,
    RAIL_LDO2_USB1P2,
    RAIL_LDO3_SDR105_1P3,
    RAIL_LDO4_MX,
    RAIL_LDO5_IO_ANT_1P8,
    RAIL_LDO6_SDR105_1P8,
    RAIL_LDO7_UIM1_1P8,
];

/// PME9205 `CLK0` (`0:0x50`, Ch 21): Core XO / `slp_clk_src` (`pm_clk_type = 0x01`).
pub const CLK0_XO: Pme9205Clk = Pme9205Clk {
    name: "CLK0_XO_SLP_SRC",
    usid: 0,
    pid: 0x50,
    channel: 21,
    clk_idx: 0,
    pm_clk_type: 0x01,
};

/// PME9205 `CLK1` (`0:0x51`, Ch 38): `BB_CLK1` 19.2 MHz SoC clock (`pm_clk_type = 0x05`).
pub const CLK1_BB1: Pme9205Clk = Pme9205Clk {
    name: "CLK1_BB_CLK1",
    usid: 0,
    pid: 0x51,
    channel: 38,
    clk_idx: 1,
    pm_clk_type: 0x05,
};

/// PME9205 `CLK4` (`0:0x54`, Ch 19): **`RF_CLK1` 19.2 MHz to SDR105** (`pm_clk_type = 0x02`).
pub const CLK4_RF1: Pme9205Clk = Pme9205Clk {
    name: "CLK4_RF_CLK1_SDR105",
    usid: 0,
    pid: 0x54,
    channel: 19,
    clk_idx: 4,
    pm_clk_type: 0x02,
};

/// PME9205 `CLK9` (`0:0x59`, Ch 36): `DIST` clock buffer (`pm_clk_type = 0x0B`).
pub const CLK9_DIST: Pme9205Clk = Pme9205Clk {
    name: "CLK9_DIST",
    usid: 0,
    pid: 0x59,
    channel: 36,
    clk_idx: 9,
    pm_clk_type: 0x0B,
};

/// PME9205 `CLK10` (`0:0x5A`, Ch 35): 32.768 kHz `SLEEP_CLK` (`pm_clk_type = 0x00`).
pub const CLK10_SLEEP: Pme9205Clk = Pme9205Clk {
    name: "CLK10_SLEEP_CLK",
    usid: 0,
    pid: 0x5A,
    channel: 35,
    clk_idx: 10,
    pm_clk_type: 0x00,
};

/// PME9205 `CLK11` (`0:0x5B`, Ch 7): `DIV_CLK1` (`pm_clk_type = 0x08`).
pub const CLK11_DIV1: Pme9205Clk = Pme9205Clk {
    name: "CLK11_DIV_CLK1",
    usid: 0,
    pid: 0x5B,
    channel: 7,
    clk_idx: 11,
    pm_clk_type: 0x08,
};

/// All 6 PME9205 clock buffers present in the live BG95-M3 57-channel SPMI table.
pub const PME9205_CLKS: [Pme9205Clk; 6] = [
    CLK0_XO,
    CLK1_BB1,
    CLK4_RF1,
    CLK9_DIST,
    CLK10_SLEEP,
    CLK11_DIV1,
];

// ============================================================================
// Errors & Diagnostic Snapshots
// ============================================================================

/// Error codes returned by [`PmicArbV2`] and [`Q6ssBootSeq`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BringupError {
    /// Transfer length outside `1..=8` bytes or channel >= 128.
    BadArgument,
    /// `PMIC_ARB_STATUS.DONE` never asserted within poll budget.
    SpmiTimeout,
    /// `PMIC_ARB_STATUS.DROPPED` (bit 3, hard bus error).
    SpmiDropped,
    /// `PMIC_ARB_STATUS.DENIED` (bit 2, EE ownership denied).
    SpmiDenied,
    /// `PMIC_ARB_STATUS.FAILURE` (bit 1, slave NACK / bus busy).
    SpmiFailure,
    /// PME9205 `REVID` (`0:0x01` regs `0x02..0x05`) did not match `[0x00, 0x03, 0x51, 0x24]`.
    UnexpectedPmicId([u8; 4]),
    /// Requested voltage outside `[min_uv, max_uv]` or hardware Range 0 bounds.
    VoltageOutOfBounds,
    /// Attempted to modify a core-protected SoC rail (`SMPS1`, `VDD_CX`, `VDD_MX`).
    ProtectedRail,
    /// Regulator `VREG_OK` or clock `CLK_OK` (`STATUS` bit 7) did not assert within 4 ms.
    RailNotReady,
    /// `QDSP6SS_RST_EVB` entry address is not 256-byte aligned.
    UnalignedEntry,
    /// A `GCC_*_CBCR` or `QDSP6SS_*_CBCR` clock branch remained off (`CLK_OFF == 1`).
    ClockNotOn(usize),
    /// `QDSP6SS_BOOT_STATUS` bit 0 did not assert within timeout.
    Q6BootTimeout,
    /// `TCSR_MSSQ6_HALTACK` or `TCSR_MSS_NC_HALTACK` did not assert within timeout.
    Q6HaltTimeout,
}

/// Read-only status snapshot of a single PME9205 regulator rail.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RailSnapshot {
    /// Peripheral type byte (`+0x04`).
    pub perph_type: u8,
    /// Peripheral subtype byte (`+0x05`).
    pub perph_subtype: u8,
    /// `STATUS` byte (`+0x08`, bit 7 = `VREG_OK`).
    pub status: u8,
    /// `VOLTAGE_CTL1` (`+0x40`).
    pub voltage_ctl1: u8,
    /// `VOLTAGE_CTL2` (`+0x41`).
    pub voltage_ctl2: u8,
    /// `MODE_CTL` (`+0x45`).
    pub mode_ctl: u8,
    /// `EN_CTL` (`+0x46`, bit 7 = `SW_EN`).
    pub en_ctl: u8,
    /// Decoded Range 0 voltage in microvolts.
    pub voltage_uv: u32,
}

impl RailSnapshot {
    /// True if `STATUS.VREG_OK` (bit 7) is set.
    pub const fn is_ok(&self) -> bool {
        (self.status & pme9205_reg::STATUS_OK_BIT) != 0
    }

    /// True if `EN_CTL.SW_EN` (bit 7) is set.
    pub const fn is_enabled(&self) -> bool {
        (self.en_ctl & pme9205_reg::EN_CTL_SW_EN) != 0
    }
}

/// RF rail enablement mode for [`PmicArbV2::enable_rf_rails`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RfRailConfig {
    /// Target `SMPS2` voltage (`1_900_000` µV RX/standby, `2_400_000` µV full RF/TX).
    pub smps2_uv: u32,
    /// Target `LDO3` (`SDR105 VREG_RF_1P3`) voltage (default `1_237_500` µV).
    pub ldo3_rf_1p3_uv: u32,
    /// Target `LDO6` (`SDR105 VREG_RF_1P8`) voltage (fixed `1_800_000` µV).
    pub ldo6_rf_1p8_uv: u32,
    /// Target `LDO5` (`1.8 V IO/ANT1/PLL_SR2`) voltage (fixed `1_800_000` µV).
    pub ldo5_io_1p8_uv: u32,
    /// Also enable `CLK0` (`0:0x50`) and `CLK4` (`RF_CLK1` `0:0x54`, 19.2 MHz to SDR105).
    pub enable_rf_clk1: bool,
}

impl RfRailConfig {
    /// Default receive-only SDR configuration (1.900 V `SMPS2`, 1.2375 V `LDO3`,
    /// 1.800 V `LDO5` + `LDO6`, `RF_CLK1` ON).
    pub const fn rx_default() -> Self {
        Self {
            smps2_uv: 1_900_000,
            ldo3_rf_1p3_uv: 1_237_500,
            ldo6_rf_1p8_uv: 1_800_000,
            ldo5_io_1p8_uv: 1_800_000,
            enable_rf_clk1: true,
        }
    }

    /// Active full-RF configuration matching `rf1_tech_init` mode 2 (`SMPS2` = 2.400 V).
    pub const fn active_high_power() -> Self {
        Self {
            smps2_uv: 2_400_000,
            ldo3_rf_1p3_uv: 1_237_500,
            ldo6_rf_1p8_uv: 1_800_000,
            ldo5_io_1p8_uv: 1_800_000,
            enable_rf_clk1: true,
        }
    }
}

// ============================================================================
// SPMI PMIC_ARB v2 Driver
// ============================================================================

/// SPMI `PMIC_ARB v2` controller (`PA 0x0200_0000`) & PME9205 RF rail driver.
pub struct PmicArbV2<B: MmioBus> {
    bus: B,
    base: usize,
    ee: u8,
    poll_spins: u32,
}

impl<B: MmioBus> PmicArbV2<B> {
    /// Default status-poll budget (400 ms equivalent at 1 µs/spin or fast poll).
    pub const DEFAULT_POLL_SPINS: u32 = 400_000;
    /// `VREG_OK` / `CLK_OK` poll iterations (`rpm.elf 0x211564`: 160 × 25 µs = 4 ms).
    pub const VREG_READY_POLLS: u32 = 160;
    /// Delay per `VREG_OK` poll in microseconds (`rpm.elf 0x21155a`: 25 µs).
    pub const VREG_READY_STEP_US: u32 = 25;

    /// Construct a driver bound to `PMIC_ARB_BASE` (`0x0200_0000`) as `EE_APSS` (`0`).
    pub const fn new(bus: B) -> Self {
        Self {
            bus,
            base: PMIC_ARB_BASE,
            ee: EE_APSS,
            poll_spins: Self::DEFAULT_POLL_SPINS,
        }
    }

    /// Override base address, EE index, and poll budget.
    pub const fn with_config(bus: B, base: usize, ee: u8, poll_spins: u32) -> Self {
        Self {
            bus,
            base,
            ee,
            poll_spins,
        }
    }

    /// Borrow the underlying MMIO bus.
    pub const fn bus(&self) -> &B {
        &self.bus
    }

    /// Mutably borrow the underlying MMIO bus.
    pub fn bus_mut(&mut self) -> &mut B {
        &mut self.bus
    }

    /// Consume the driver and return the underlying MMIO bus.
    pub fn into_bus(self) -> B {
        self.bus
    }

    /// Ensure GCC SPMI clocks (`PCNOC_AHB` vote + `SER`/`AHB` CBCRs) are ungated.
    pub fn enable_gcc_spmi_clocks(&mut self) -> Result<(), BringupError> {
        let vote = self.bus.read32(GCC_APCS_BRANCH_VOTE);
        self.bus.write32(GCC_APCS_BRANCH_VOTE, vote | GCC_VOTE_SPMI_PCNOC_AHB);
        self.bus.dsb();

        for &cbcr in &[GCC_SPMI_SER_CBCR, GCC_SPMI_AHB_CBCR] {
            let old = self.bus.read32(cbcr);
            self.bus.write32(cbcr, (old & 0xF000_8000) | 1);
            self.bus.dsb();
            let mut ok = false;
            for _ in 0..50 {
                if (self.bus.read32(cbcr) & (1 << 31)) == 0 {
                    ok = true;
                    break;
                }
                self.bus.delay_us(1);
            }
            if !ok {
                return Err(BringupError::ClockNotOn(cbcr));
            }
        }
        Ok(())
    }

    /// Check whether `PMIC_ARB_CHAN_TBL` (`0x0200_F800`) already holds the live
    /// BG95-M3 mapping (specifically `Ch 55 == SID 0, PID 0x01 REVID` and
    /// `Ch 19 == SID 0, PID 0x54 RF_CLK1`).
    pub fn is_channel_table_programmed(&mut self) -> bool {
        let ch55 = self.bus.read32(self.base + PMIC_ARB_CHAN_TBL_OFF + 55 * 4);
        let ch19 = self.bus.read32(self.base + PMIC_ARB_CHAN_TBL_OFF + 19 * 4);
        ch55 == BG95_SPMI_CHAN_TBL[55] && ch19 == BG95_SPMI_CHAN_TBL[19]
    }

    /// Probe `PMIC_ARB_CHAN_TBL` (`0x0200_F800`) and, if uninitialized (cold EDL),
    /// program the proven 57-channel BG95-M3 table, clear `SPMI_PIC`/`SPMI_PVC`,
    /// assign all 57 channels to `self.ee`, and enable `SPMI_GENI_CFG`
    /// (`sbl1_main.elf SpmiCfg_Init 0x08c3a6e0` + `SpmiCfg_ConfigureChannels 0x08c39f40`).
    ///
    /// Returns `Ok(true)` if the table was freshly programmed, or `Ok(false)` if
    /// it was already populated.
    pub fn ensure_channel_table(&mut self) -> Result<bool, BringupError> {
        if self.is_channel_table_programmed() {
            return Ok(false);
        }

        // Clear SPMI_PIC & SPMI_PIC_OWNER for all 128 channels (SpmiCfg_Init 0x08c3a70c)
        for ch in 0..PMIC_ARB_MAX_CHANS {
            let pic_ch = self.base + SPMI_PIC_OFF + ch * 0x1000;
            self.bus.write32(pic_ch + 0x08, 0xFF);
            self.bus.write32(pic_ch + 0x00, 0x00);
            self.bus
                .write32(self.base + SPMI_PIC_OWNER_OFF + ch * 4, self.ee as u32);
        }

        // Clear SPMI_PVC_CFG (0x0200_AB00)
        for idx in 0..16 {
            self.bus.write32(self.base + SPMI_PVC_CFG_OFF + idx * 4, 0);
        }

        // Program the 57 live BG95-M3 channels and zero channels 57..127
        for ch in 0..PMIC_ARB_MAX_CHANS {
            let word = if ch < BG95_SPMI_CHAN_TBL.len() {
                BG95_SPMI_CHAN_TBL[ch]
            } else {
                0
            };
            self.bus
                .write32(self.base + PMIC_ARB_CHAN_TBL_OFF + ch * 4, word);
        }

        // Enable SPMI_GENI_CFG if not yet active (sbl1_main.elf 0x08c3a7d0..0x08c3a818)
        let af04 = self.bus.read32(self.base + SPMI_GENI_AF04_OFF);
        self.bus
            .write32(self.base + SPMI_GENI_AF04_OFF, af04 | 0x100);
        let r48 = self.bus.read32(self.base + SPMI_GENI_48_OFF);
        self.bus.write32(self.base + SPMI_GENI_48_OFF, r48 & !1);
        let r18 = self.bus.read32(self.base + SPMI_GENI_CFG_18_OFF);
        self.bus
            .write32(self.base + SPMI_GENI_CFG_18_OFF, (r18 & !(1 << 9)) | 0x17F);
        let geni0 = self.bus.read32(self.base + SPMI_GENI_CFG_OFF);
        self.bus.write32(self.base + SPMI_GENI_CFG_OFF, geni0 | 1);
        self.bus.dsb();

        Ok(true)
    }

    #[inline]
    fn frame_base(&self, window_off: usize, ch: u8) -> usize {
        self.base
            + window_off
            + (ch as usize) * PMIC_ARB_CH_STRIDE
            + (self.ee as usize) * PMIC_ARB_EE_STRIDE
    }

    #[inline]
    fn pack_cmd(is_read: bool, reg_addr: u8, len: usize) -> u32 {
        let op = if is_read {
            arb_reg::OP_EXT_READL
        } else {
            arb_reg::OP_EXT_WRITEL
        };
        op | ((reg_addr as u32) << 4) | (((len as u32) - 1) & 0x7)
    }

    fn poll_status(&mut self, status_addr: usize) -> Result<(), BringupError> {
        for _ in 0..self.poll_spins {
            let s = self.bus.read32(status_addr);
            if (s & arb_reg::STS_DONE) != 0 {
                if (s & arb_reg::STS_DROPPED) != 0 {
                    return Err(BringupError::SpmiDropped);
                }
                if (s & arb_reg::STS_FAILURE) != 0 {
                    return Err(BringupError::SpmiFailure);
                }
                if (s & arb_reg::STS_DENIED) != 0 {
                    return Err(BringupError::SpmiDenied);
                }
                return Ok(());
            }
        }
        Err(BringupError::SpmiTimeout)
    }

    /// Execute an SPMI `EXT_READL` of `buf.len()` bytes (`1..=8`) from `channel`
    /// starting at peripheral register `reg_addr` via `PMIC_ARB_OBS` (`+0xC00000`).
    pub fn spmi_read(
        &mut self,
        channel: u8,
        reg_addr: u8,
        buf: &mut [u8],
    ) -> Result<(), BringupError> {
        let len = buf.len();
        if len == 0 || len > 8 || (channel as usize) >= PMIC_ARB_MAX_CHANS {
            return Err(BringupError::BadArgument);
        }
        let obs = self.frame_base(PMIC_ARB_OBS_OFF, channel);
        self.poll_status(obs + arb_reg::STATUS)?;
        self.bus
            .write32(obs + arb_reg::CMD, Self::pack_cmd(true, reg_addr, len));
        self.bus.dsb();
        self.poll_status(obs + arb_reg::STATUS)?;

        let r0 = self.bus.read32(obs + arb_reg::RDATA0);
        let r1 = if len > 4 {
            self.bus.read32(obs + arb_reg::RDATA1)
        } else {
            0
        };
        for (i, slot) in buf.iter_mut().enumerate() {
            let word = if i < 4 { r0 } else { r1 };
            *slot = ((word >> (8 * (i & 3))) & 0xFF) as u8;
        }
        Ok(())
    }

    /// Execute an SPMI `EXT_WRITEL` of `data` (`1..=8` bytes) to `channel`
    /// starting at peripheral register `reg_addr` via `PMIC_ARB_CORE` (`+0x400000`).
    pub fn spmi_write(
        &mut self,
        channel: u8,
        reg_addr: u8,
        data: &[u8],
    ) -> Result<(), BringupError> {
        let len = data.len();
        if len == 0 || len > 8 || (channel as usize) >= PMIC_ARB_MAX_CHANS {
            return Err(BringupError::BadArgument);
        }
        let core = self.frame_base(PMIC_ARB_CORE_OFF, channel);
        self.poll_status(core + arb_reg::STATUS)?;

        let mut w0 = 0u32;
        let mut w1 = 0u32;
        for (i, &b) in data.iter().enumerate() {
            if i < 4 {
                w0 |= (b as u32) << (8 * i);
            } else {
                w1 |= (b as u32) << (8 * (i - 4));
            }
        }
        self.bus.write32(core + arb_reg::WDATA0, w0);
        if len > 4 {
            self.bus.write32(core + arb_reg::WDATA1, w1);
        }
        self.bus
            .write32(core + arb_reg::CMD, Self::pack_cmd(false, reg_addr, len));
        self.bus.dsb();
        self.poll_status(core + arb_reg::STATUS)
    }

    /// Read a single 8-bit SPMI peripheral register.
    pub fn read_byte(&mut self, channel: u8, reg_addr: u8) -> Result<u8, BringupError> {
        let mut b = [0u8; 1];
        self.spmi_read(channel, reg_addr, &mut b)?;
        Ok(b[0])
    }

    /// Write a single 8-bit SPMI peripheral register.
    pub fn write_byte(&mut self, channel: u8, reg_addr: u8, val: u8) -> Result<(), BringupError> {
        self.spmi_write(channel, reg_addr, &[val])
    }

    /// Read-modify-write an 8-bit SPMI peripheral register using `mask` and `val`.
    pub fn write_byte_masked(
        &mut self,
        channel: u8,
        reg_addr: u8,
        mask: u8,
        val: u8,
    ) -> Result<u8, BringupError> {
        let old = self.read_byte(channel, reg_addr)?;
        let next = (old & !mask) | (val & mask);
        self.write_byte(channel, reg_addr, next)?;
        Ok(next)
    }

    /// Read-only probe of PME9205 `REVID` (`Ch 55`, `SID 0, PID 0x01`, regs `0x02..0x05`).
    ///
    /// Verifies the exact BG95-M3 silicon signature `{0x00, 0x03, 0x51 ('Q'), 0x24 (PME9205)}`.
    pub fn probe_pme9205_revid(&mut self) -> Result<[u8; 4], BringupError> {
        let mut id = [0u8; 4];
        self.spmi_read(pme9205_reg::CH_REVID, pme9205_reg::REVISION3, &mut id)?;
        if id != pme9205_reg::PME9205_REVID_BYTES {
            return Err(BringupError::UnexpectedPmicId(id));
        }
        Ok(id)
    }

    /// Read-only snapshot of any PME9205 voltage regulator (`SMPS1..2`, `LDO1..7`).
    pub fn probe_rail(&mut self, rail: &Pme9205Rail) -> Result<RailSnapshot, BringupError> {
        let mut hdr = [0u8; 2];
        self.spmi_read(rail.channel, pme9205_reg::PERPH_TYPE, &mut hdr)?;
        let status = self.read_byte(rail.channel, pme9205_reg::STATUS)?;
        let mut vctl = [0u8; 2];
        self.spmi_read(rail.channel, pme9205_reg::VOLTAGE_CTL1, &mut vctl)?;
        let mode_ctl = self.read_byte(rail.channel, pme9205_reg::MODE_CTL)?;
        let en_ctl = self.read_byte(rail.channel, pme9205_reg::EN_CTL)?;
        Ok(RailSnapshot {
            perph_type: hdr[0],
            perph_subtype: hdr[1],
            status,
            voltage_ctl1: vctl[0],
            voltage_ctl2: vctl[1],
            mode_ctl,
            en_ctl,
            voltage_uv: rail.decode_voltage(vctl[1]),
        })
    }

    /// Read-only check of a PME9205 clock buffer (`STATUS` bit 7 `CLK_OK`, `EN_CTL` bit 7 `SW_EN`).
    pub fn probe_clk(&mut self, clk: &Pme9205Clk) -> Result<(u8, u8), BringupError> {
        let status = self.read_byte(clk.channel, pme9205_reg::STATUS)?;
        let en_ctl = self.read_byte(clk.channel, pme9205_reg::EN_CTL)?;
        Ok((status, en_ctl))
    }

    /// Configure voltage, NPM active mode, enable (`EN_CTL` bit 7), and poll
    /// `VREG_OK` (`STATUS` bit 7) for a non-protected PME9205 rail.
    ///
    /// Refuses to modify `core_protected` rails (`SMPS1`, `VDD_CX`, `VDD_MX`).
    pub fn enable_rail(
        &mut self,
        rail: &Pme9205Rail,
        req_uv: u32,
        npm: bool,
    ) -> Result<u32, BringupError> {
        if rail.core_protected {
            return Err(BringupError::ProtectedRail);
        }
        let (ctl1, ctl2, actual_uv) = rail.encode_voltage(req_uv)?;
        self.spmi_write(rail.channel, pme9205_reg::VOLTAGE_CTL1, &[ctl1, ctl2])?;
        if npm {
            self.write_byte_masked(
                rail.channel,
                pme9205_reg::MODE_CTL,
                pme9205_reg::MODE_CTL_NPM,
                pme9205_reg::MODE_CTL_NPM,
            )?;
        }
        self.write_byte_masked(
            rail.channel,
            pme9205_reg::EN_CTL,
            pme9205_reg::EN_CTL_SW_EN,
            pme9205_reg::EN_CTL_SW_EN,
        )?;
        self.poll_status_ok(rail.channel)?;
        Ok(actual_uv)
    }

    /// Enable or disable a PME9205 clock buffer (`EN_CTL` `+0x46` bit 7) and
    /// poll `STATUS` (`+0x08`) bit 7 (`CLK_OK`) when enabling.
    pub fn set_clk_enable(&mut self, clk: &Pme9205Clk, enable: bool) -> Result<(), BringupError> {
        let val = if enable { pme9205_reg::EN_CTL_SW_EN } else { 0 };
        self.write_byte_masked(clk.channel, pme9205_reg::EN_CTL, pme9205_reg::EN_CTL_SW_EN, val)?;
        if enable {
            self.poll_status_ok(clk.channel)?;
        }
        Ok(())
    }

    fn poll_status_ok(&mut self, channel: u8) -> Result<(), BringupError> {
        for _ in 0..Self::VREG_READY_POLLS {
            let st = self.read_byte(channel, pme9205_reg::STATUS)?;
            if (st & pme9205_reg::STATUS_OK_BIT) != 0 {
                return Ok(());
            }
            self.bus.delay_us(Self::VREG_READY_STEP_US);
        }
        Err(BringupError::RailNotReady)
    }

    /// Explicitly bring up the complete SDR105 RF power tree and 19.2 MHz `RF_CLK1`
    /// in safe parent-before-child order:
    ///
    /// 1. Verify PME9205 `REVID` (`Ch 55`) == `{0x00, 0x03, 0x51, 0x24}`.
    /// 2. Read-only verify `SMPS1`, `LDO1` (`VDD_CX`), `LDO4` (`VDD_MX`) are up.
    /// 3. Enable `SMPS2` (`Ch 37`, 1.900 V or 2.400 V — parent of `LDO5..7`).
    /// 4. Enable `LDO5` (`Ch 30`, 1.800 V — IO / USB / ANT1 / PLL_SR2).
    /// 5. Enable `LDO3` (`Ch 23`, 1.2375 V — **SDR105 `VREG_RF_1P3`**).
    /// 6. Enable `LDO6` (`Ch 52`, 1.800 V — **SDR105 `VREG_RF_1P8`**).
    /// 7. If `cfg.enable_rf_clk1`, enable `CLK0` (`0:0x50`) and `CLK4` (`RF_CLK1` `0:0x54`).
    pub fn enable_rf_rails(&mut self, cfg: RfRailConfig) -> Result<(), BringupError> {
        self.probe_pme9205_revid()?;

        // Read-only safety check that core rails are already up
        for core_rail in &[RAIL_SMPS1, RAIL_LDO1_CX, RAIL_LDO4_MX] {
            let snap = self.probe_rail(core_rail)?;
            if !snap.is_ok() {
                return Err(BringupError::RailNotReady);
            }
        }

        // Parent before children: SMPS2 -> LDO5 -> LDO3 -> LDO6
        self.enable_rail(&RAIL_SMPS2, cfg.smps2_uv, true)?;
        self.enable_rail(&RAIL_LDO5_IO_ANT_1P8, cfg.ldo5_io_1p8_uv, true)?;
        self.enable_rail(&RAIL_LDO3_SDR105_1P3, cfg.ldo3_rf_1p3_uv, true)?;
        self.enable_rail(&RAIL_LDO6_SDR105_1P8, cfg.ldo6_rf_1p8_uv, true)?;

        if cfg.enable_rf_clk1 {
            self.set_clk_enable(&CLK0_XO, true)?;
            self.set_clk_enable(&CLK4_RF1, true)?;
        }
        Ok(())
    }
}

// ============================================================================
// QDSP6v67 Hexagon DSP Cold-Boot & Shutdown Sequencer (tz.elf Proven)
// ============================================================================

/// Encode a 256-byte-aligned physical entry address into `QDSP6SS_RST_EVB`
/// (`0x0408_0010`), matching `tz.elf 0x81ed642e..0x81ed643a`:
/// `RST_EVB = (entry_pa >> 4) & 0x0FFF_FFF0`.
pub const fn encode_rst_evb(entry_pa: u32) -> Result<u32, BringupError> {
    if (entry_pa & 0xFF) != 0 {
        return Err(BringupError::UnalignedEntry);
    }
    Ok((entry_pa >> 4) & 0x0FFF_FFF0)
}

/// Exact `QDSP6v67` Hexagon DSP cold-boot and clean-shutdown sequencer
/// recovered verbatim from `blobs/boot/tz.elf` (`0x81ed6414`, `0x81ef8306`,
/// `0x81ef83f8`, `0x81ef8454`).
pub struct Q6ssBootSeq<B: MmioBus> {
    bus: B,
    cbcr_polls: u32,
    fsm_polls: u32,
    halt_polls: u32,
}

impl<B: MmioBus> Q6ssBootSeq<B> {
    /// Stock `tz.elf` CBCR `CLK_OFF` poll count (`50` × 1 µs; `0x81ef834e`).
    pub const STOCK_CBCR_POLLS: u32 = 50;
    /// Stock `tz.elf` Boot FSM poll count (`0x3_0D40` = 200,000 × 5 µs = 1 s; `0x81ef8430`).
    pub const STOCK_FSM_POLLS: u32 = 200_000;
    /// Stock `tz.elf` TCSR halt-ack poll count (`0x3_0D40` = 200,000 × 5 µs; `0x81ef84a8`).
    pub const STOCK_HALT_POLLS: u32 = 200_000;

    /// Construct a `Q6ssBootSeq` with stock `tz.elf` poll budgets.
    pub const fn new(bus: B) -> Self {
        Self {
            bus,
            cbcr_polls: Self::STOCK_CBCR_POLLS,
            fsm_polls: Self::STOCK_FSM_POLLS,
            halt_polls: Self::STOCK_HALT_POLLS,
        }
    }

    /// Override poll budgets (useful for unit tests or tight bring-up timeouts).
    pub const fn with_poll_budgets(
        mut self,
        cbcr_polls: u32,
        fsm_polls: u32,
        halt_polls: u32,
    ) -> Self {
        self.cbcr_polls = cbcr_polls;
        self.fsm_polls = fsm_polls;
        self.halt_polls = halt_polls;
        self
    }

    /// Borrow the underlying MMIO bus.
    pub const fn bus(&self) -> &B {
        &self.bus
    }

    /// Consume the sequencer and return the underlying MMIO bus.
    pub fn into_bus(self) -> B {
        self.bus
    }

    fn enable_cbcr_and_poll(&mut self, addr: usize, preserve_mask: u32) -> Result<(), BringupError> {
        let old = self.bus.read32(addr);
        self.bus.write32(addr, (old & preserve_mask) | 1);
        self.bus.dsb();
        for _ in 0..self.cbcr_polls {
            // tz.elf: `cmp r0, #-1; bgt` -> succeeds when bit 31 (CLK_OFF) == 0
            if (self.bus.read32(addr) & (1 << 31)) == 0 {
                return Ok(());
            }
            self.bus.delay_us(1);
        }
        Err(BringupError::ClockNotOn(addr))
    }

    /// Execute the exact 10-step `tz.elf` cold-boot sequence to release Hexagon
    /// `QDSP6v67` at 256-byte-aligned physical address `entry_pa` (e.g.
    /// `0x0862_0000` in OCIMEM or `0x8000_0000` in DDR).
    pub fn boot_q6(&mut self, entry_pa: u32) -> Result<u32, BringupError> {
        let evb = encode_rst_evb(entry_pa)?;

        // Step 1: Release GCC_MSS_RESTART (0x0183_E000 = 0), dsb, delay 200 us (tz.elf 0x81ef831c)
        self.bus.write32(GCC_MSS_RESTART, 0);
        self.bus.dsb();
        self.bus.delay_us(200);

        // Step 2: Enable GCC_MSS_CFG_AHB_CBCR (0x0184_9000, mask 0xF000_8000) (tz.elf 0x81ef8338)
        self.enable_cbcr_and_poll(GCC_MSS_CFG_AHB_CBCR, 0xF000_8000)?;

        // Step 3: Enable GCC_MSS_Q6_BIMC_AXI_CBCR (0x0184_9004, mask 0x8000_0002) (tz.elf 0x81ef8364)
        self.enable_cbcr_and_poll(GCC_MSS_Q6_BIMC_AXI_CBCR, 0x8000_0002)?;

        // Step 4: Enable QDSP6SS_SLEEP_CBCR (0x0408_003C, preserve bit 31) (tz.elf 0x81ef839e)
        self.enable_cbcr_and_poll(QDSP6SS_SLEEP_CBCR, 0x8000_0000)?;

        // Step 5: Enable QDSP6SS_XO_CBCR (0x0408_0038, preserve bit 31) (tz.elf 0x81ef83c2)
        self.enable_cbcr_and_poll(QDSP6SS_XO_CBCR, 0x8000_0000)?;

        // Step 6: Enable QDSP6SS_CORE_CBCR (0x0408_0020, preserve bit 31) (tz.elf 0x81ef83ec)
        let core_old = self.bus.read32(QDSP6SS_CORE_CBCR);
        self.bus
            .write32(QDSP6SS_CORE_CBCR, (core_old & 0x8000_0000) | 1);

        // Step 7: Program QDSP6SS_RST_EVB (0x0408_0010) (tz.elf 0x81ed6428..0x81ed643e)
        let _ = self.bus.read32(QDSP6SS_RST_EVB);
        self.bus.write32(QDSP6SS_RST_EVB, evb);
        self.bus.dsb();

        // Step 8 & 9: Trigger QDSP6v67 Hardware Boot FSM (0x0408_0400/404) (tz.elf 0x81ef8418)
        let _ = self.bus.read32(QDSP6SS_BOOT_CORE_START);
        self.bus.write32(QDSP6SS_BOOT_CORE_START, 1);
        self.bus.write32(QDSP6SS_BOOT_CMD, 1);

        // Step 10: Poll QDSP6SS_BOOT_STATUS (0x0408_0408) bit 0 == 1 (tz.elf 0x81ef8428)
        let mut booted = false;
        for _ in 0..self.fsm_polls {
            if (self.bus.read32(QDSP6SS_BOOT_STATUS) & 1) != 0 {
                booted = true;
                break;
            }
            self.bus.delay_us(5);
        }
        if !booted {
            return Err(BringupError::Q6BootTimeout);
        }
        self.bus.delay_us(5);
        Ok(evb)
    }

    /// Cleanly halt and reset Hexagon `QDSP6v67` via `TCSR` bus-halt handshakes
    /// and `GCC_MSS_RESTART` (`tz.elf 0x81ef8454..0x81ef8534`).
    pub fn shutdown_q6(&mut self) -> Result<(), BringupError> {
        self.enable_cbcr_and_poll(GCC_MSS_CFG_AHB_CBCR, 0xF000_8000)?;

        // Halt Q6 core bus master
        self.bus.write32(TCSR_MSSQ6_HALTREQ, 1);
        let mut acked = false;
        for _ in 0..self.halt_polls {
            if (self.bus.read32(TCSR_MSSQ6_HALTACK) & 1) != 0 {
                acked = true;
                break;
            }
            self.bus.delay_us(5);
        }
        if !acked {
            return Err(BringupError::Q6HaltTimeout);
        }

        // Halt MSS non-core bus master
        self.bus.write32(TCSR_MSS_NC_HALTREQ, 1);
        let mut nc_acked = false;
        for _ in 0..self.halt_polls {
            if (self.bus.read32(TCSR_MSS_NC_HALTACK) & 1) != 0 {
                nc_acked = true;
                break;
            }
            self.bus.delay_us(5);
        }
        if !nc_acked {
            return Err(BringupError::Q6HaltTimeout);
        }

        // Pulse GCC_MSS_RESTART while clearing halt requests
        self.bus.write32(GCC_MSS_RESTART, 1);
        self.bus.delay_us(200);
        self.bus.write32(TCSR_MSSQ6_HALTREQ, 0);
        self.bus.write32(TCSR_MSS_NC_HALTREQ, 0);
        self.bus.delay_us(5);
        self.bus.write32(GCC_MSS_RESTART, 0);
        self.bus.delay_us(200);
        Ok(())
    }
}

// ============================================================================
// Unit Tests (Standalone `rustc --crate-type lib --edition 2021 --test`)
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;

    /// Full behavioral mock of MDM9205 `PMIC_ARB v2` + `PME9205` + `GCC` + `QDSP6SS_PUB` + `TCSR`.
    struct MockSoc {
        mmio: BTreeMap<usize, u32>,
        chan_tbl: [u32; PMIC_ARB_MAX_CHANS],
        wdata0: [u32; PMIC_ARB_MAX_CHANS],
        wdata1: [u32; PMIC_ARB_MAX_CHANS],
        rdata0: [u32; PMIC_ARB_MAX_CHANS],
        rdata1: [u32; PMIC_ARB_MAX_CHANS],
        /// PME9205 register file: `pmic[sid][pid][reg]` for SID 0..2.
        pmic: [[[u8; 256]; 256]; 2],
        /// Inject a one-shot SPMI error status bit on the next transaction.
        inject_spmi_err: u32,
        /// Delay ticks accumulated by `delay_us`.
        total_delay_us: u64,
        /// Record of `(addr, val)` writes to `GCC` / `QDSP6SS_PUB` / `TCSR`.
        write_log: Vec<(usize, u32)>,
        /// Simulate Boot FSM completing on the Nth read of `QDSP6SS_BOOT_STATUS`.
        fsm_ready_after: u32,
        fsm_polls_seen: u32,
        /// Simulate HALTACK asserting immediately.
        halt_ack_ready: bool,
    }

    impl MockSoc {
        fn new(preprogram_chan_tbl: bool) -> Self {
            let mut s = Self {
                mmio: BTreeMap::new(),
                chan_tbl: [0; PMIC_ARB_MAX_CHANS],
                wdata0: [0; PMIC_ARB_MAX_CHANS],
                wdata1: [0; PMIC_ARB_MAX_CHANS],
                rdata0: [0; PMIC_ARB_MAX_CHANS],
                rdata1: [0; PMIC_ARB_MAX_CHANS],
                pmic: [[[0; 256]; 256]; 2],
                inject_spmi_err: 0,
                total_delay_us: 0,
                write_log: Vec::new(),
                fsm_ready_after: 2,
                fsm_polls_seen: 0,
                halt_ack_ready: true,
            };
            if preprogram_chan_tbl {
                s.chan_tbl[..BG95_SPMI_CHAN_TBL.len()].copy_from_slice(&BG95_SPMI_CHAN_TBL);
            }
            // Seed PME9205 REVID (SID 0, PID 0x01)
            s.pmic[0][0x01][0x02..0x06].copy_from_slice(&pme9205_reg::PME9205_REVID_BYTES);

            // Seed all 9 PME9205 regulators' headers & core-rail ON states
            for rail in &PME9205_RAILS {
                let (t, st) = rail.kind.type_subtype();
                s.pmic[rail.usid as usize][rail.pid as usize][pme9205_reg::PERPH_TYPE as usize] = t;
                s.pmic[rail.usid as usize][rail.pid as usize][pme9205_reg::PERPH_SUBTYPE as usize] =
                    st;
                if rail.core_protected {
                    let (_, step, _) = rail.encode_voltage(rail.target_uv).unwrap();
                    s.pmic[rail.usid as usize][rail.pid as usize]
                        [pme9205_reg::VOLTAGE_CTL2 as usize] = step;
                    s.pmic[rail.usid as usize][rail.pid as usize][pme9205_reg::EN_CTL as usize] =
                        0x80;
                    s.pmic[rail.usid as usize][rail.pid as usize][pme9205_reg::STATUS as usize] =
                        0x85;
                }
            }
            // Seed clock headers
            for clk in &PME9205_CLKS {
                s.pmic[0][clk.pid as usize][pme9205_reg::PERPH_TYPE as usize] = 0x06;
                s.pmic[0][clk.pid as usize][pme9205_reg::PERPH_SUBTYPE as usize] = 0x01;
            }
            // Seed CBCR reset states with CLK_OFF (bit 31) = 1
            for &cbcr in &[
                GCC_SPMI_SER_CBCR,
                GCC_SPMI_AHB_CBCR,
                GCC_MSS_CFG_AHB_CBCR,
                GCC_MSS_Q6_BIMC_AXI_CBCR,
                QDSP6SS_SLEEP_CBCR,
                QDSP6SS_XO_CBCR,
                QDSP6SS_CORE_CBCR,
            ] {
                s.mmio.insert(cbcr, 0x8000_0000);
            }
            s
        }

        fn exec_spmi(&mut self, ch: usize, cmd: u32, is_obs: bool) {
            let entry = self.chan_tbl[ch];
            let usid = ((entry >> 16) & 0xF) as usize;
            let pid = ((entry >> 8) & 0xFF) as usize;
            let op = (cmd >> 27) & 0x1F;
            let reg = ((cmd >> 4) & 0xFF) as usize;
            let len = ((cmd & 0x7) + 1) as usize;
            if usid >= 2 {
                self.rdata0[ch] = 0;
                self.rdata1[ch] = 0;
                return;
            }
            if is_obs || op == 1 {
                let mut r0 = 0u32;
                let mut r1 = 0u32;
                for i in 0..len {
                    let b = self.pmic[usid][pid][(reg + i) & 0xFF] as u32;
                    if i < 4 {
                        r0 |= b << (8 * i);
                    } else {
                        r1 |= b << (8 * (i - 4));
                    }
                }
                self.rdata0[ch] = r0;
                self.rdata1[ch] = r1;
            } else {
                for i in 0..len {
                    let b = if i < 4 {
                        ((self.wdata0[ch] >> (8 * i)) & 0xFF) as u8
                    } else {
                        ((self.wdata1[ch] >> (8 * (i - 4))) & 0xFF) as u8
                    };
                    let r = (reg + i) & 0xFF;
                    self.pmic[usid][pid][r] = b;
                    if r == pme9205_reg::EN_CTL as usize {
                        let st = if (b & 0x80) != 0 { 0x85 } else { 0x00 };
                        self.pmic[usid][pid][pme9205_reg::STATUS as usize] = st;
                        self.pmic[usid][pid][pme9205_reg::STATUS2 as usize] = st;
                    }
                }
            }
        }
    }

    impl MmioBus for MockSoc {
        fn read32(&mut self, addr: usize) -> u32 {
            // PMIC_ARB channel table
            let tbl_base = PMIC_ARB_BASE + PMIC_ARB_CHAN_TBL_OFF;
            if addr >= tbl_base && addr < tbl_base + PMIC_ARB_MAX_CHANS * 4 {
                return self.chan_tbl[(addr - tbl_base) / 4];
            }
            // PMIC_ARB CORE / OBS windows
            let core_lo = PMIC_ARB_BASE + PMIC_ARB_CORE_OFF;
            let obs_lo = PMIC_ARB_BASE + PMIC_ARB_OBS_OFF;
            if (addr >= core_lo && addr < obs_lo) || (addr >= obs_lo && addr < obs_lo + 0x80_0000) {
                let rel = if addr >= obs_lo {
                    addr - obs_lo
                } else {
                    addr - core_lo
                };
                let ch = (rel >> 15) & 0x7F;
                let reg = rel & 0xFF;
                return match reg {
                    arb_reg::STATUS => {
                        let err = self.inject_spmi_err;
                        self.inject_spmi_err = 0;
                        arb_reg::STS_DONE | err
                    }
                    arb_reg::WDATA0 => self.wdata0[ch],
                    arb_reg::WDATA1 => self.wdata1[ch],
                    arb_reg::RDATA0 => self.rdata0[ch],
                    arb_reg::RDATA1 => self.rdata1[ch],
                    _ => 0,
                };
            }
            // QDSP6SS Boot FSM status
            if addr == QDSP6SS_BOOT_STATUS {
                self.fsm_polls_seen += 1;
                let cmd_armed = self.mmio.get(&QDSP6SS_BOOT_CMD).copied().unwrap_or(0) & 1;
                if cmd_armed != 0 && self.fsm_polls_seen >= self.fsm_ready_after {
                    return 1;
                }
                return 0;
            }
            if addr == TCSR_MSSQ6_HALTACK {
                let req = self.mmio.get(&TCSR_MSSQ6_HALTREQ).copied().unwrap_or(0);
                return if self.halt_ack_ready && (req & 1) != 0 {
                    1
                } else {
                    0
                };
            }
            if addr == TCSR_MSS_NC_HALTACK {
                let req = self.mmio.get(&TCSR_MSS_NC_HALTREQ).copied().unwrap_or(0);
                return if self.halt_ack_ready && (req & 1) != 0 {
                    1
                } else {
                    0
                };
            }
            self.mmio.get(&addr).copied().unwrap_or(0)
        }

        fn write32(&mut self, addr: usize, val: u32) {
            let tbl_base = PMIC_ARB_BASE + PMIC_ARB_CHAN_TBL_OFF;
            if addr >= tbl_base && addr < tbl_base + PMIC_ARB_MAX_CHANS * 4 {
                self.chan_tbl[(addr - tbl_base) / 4] = val;
                return;
            }
            let core_lo = PMIC_ARB_BASE + PMIC_ARB_CORE_OFF;
            let obs_lo = PMIC_ARB_BASE + PMIC_ARB_OBS_OFF;
            if (addr >= core_lo && addr < obs_lo) || (addr >= obs_lo && addr < obs_lo + 0x80_0000) {
                let is_obs = addr >= obs_lo;
                let rel = if is_obs {
                    addr - obs_lo
                } else {
                    addr - core_lo
                };
                let ch = (rel >> 15) & 0x7F;
                let reg = rel & 0xFF;
                match reg {
                    arb_reg::WDATA0 => self.wdata0[ch] = val,
                    arb_reg::WDATA1 => self.wdata1[ch] = val,
                    arb_reg::CMD => self.exec_spmi(ch, val, is_obs),
                    _ => {}
                }
                return;
            }

            // Track GCC / Q6SS / TCSR writes for strict sequence verification
            self.write_log.push((addr, val));

            // CBCR hardware behavior: bit 31 (CLK_OFF) clears when bit 0 (CLK_ENABLE) == 1
            let stored = match addr {
                GCC_SPMI_SER_CBCR
                | GCC_SPMI_AHB_CBCR
                | GCC_MSS_CFG_AHB_CBCR
                | GCC_MSS_Q6_BIMC_AXI_CBCR
                | QDSP6SS_SLEEP_CBCR
                | QDSP6SS_XO_CBCR
                | QDSP6SS_CORE_CBCR => {
                    if (val & 1) != 0 {
                        val & !(1 << 31)
                    } else {
                        val | (1 << 31)
                    }
                }
                _ => val,
            };
            self.mmio.insert(addr, stored);
        }

        fn dsb(&mut self) {}

        fn delay_us(&mut self, us: u32) {
            self.total_delay_us += us as u64;
        }
    }

    #[test]
    fn spmi_channel_table_matches_all_rails_and_clocks() {
        assert_eq!(BG95_SPMI_CHAN_TBL.len(), 57);
        assert_eq!(lookup_bg95_channel(0, 0x01), Some(55)); // REVID
        assert_eq!(lookup_bg95_channel(0, 0x08), Some(5)); // PON
        assert_eq!(lookup_bg95_channel(0, 0x54), Some(19)); // RF_CLK1
        assert_eq!(lookup_bg95_channel(0, 0x50), Some(21)); // XO / slp_clk_src
        for rail in &PME9205_RAILS {
            assert_eq!(
                lookup_bg95_channel(rail.usid, rail.pid),
                Some(rail.channel),
                "rail {} channel mismatch",
                rail.name
            );
        }
        for clk in &PME9205_CLKS {
            assert_eq!(
                lookup_bg95_channel(clk.usid, clk.pid),
                Some(clk.channel),
                "clk {} channel mismatch",
                clk.name
            );
        }
    }

    #[test]
    fn voltage_encoding_matches_rpm_ult_tables() {
        // SMPS2 (ULT_BUCK_CTL4): 1550 mV base, 25 mV step
        assert_eq!(
            RAIL_SMPS2.encode_voltage(1_900_000),
            Ok((0x00, 0x0E, 1_900_000))
        );
        assert_eq!(
            RAIL_SMPS2.encode_voltage(2_400_000),
            Ok((0x00, 0x22, 2_400_000))
        );
        assert_eq!(
            RAIL_SMPS2.encode_voltage(2_500_000),
            Err(BringupError::VoltageOutOfBounds)
        );

        // LDO3 (SDR105 VREG_RF_1P3, ULT N-LDO): 375 mV base, 12.5 mV step
        // 1.232 V (RPM min) rounds up to step 69 = 1.2375 V (0x45)
        assert_eq!(
            RAIL_LDO3_SDR105_1P3.encode_voltage(1_232_000),
            Ok((0x00, 0x45, 1_237_500))
        );
        assert_eq!(
            RAIL_LDO3_SDR105_1P3.encode_voltage(1_237_500),
            Ok((0x00, 0x45, 1_237_500))
        );
        assert_eq!(
            RAIL_LDO3_SDR105_1P3.encode_voltage(1_250_000),
            Ok((0x00, 0x46, 1_250_000))
        );
        assert_eq!(
            RAIL_LDO3_SDR105_1P3.encode_voltage(1_200_000),
            Err(BringupError::VoltageOutOfBounds)
        );

        // LDO5 & LDO6 (ULT P-LDO): 1750 mV base, 12.5 mV step -> 1.800 V = step 4
        assert_eq!(
            RAIL_LDO5_IO_ANT_1P8.encode_voltage(1_800_000),
            Ok((0x00, 0x04, 1_800_000))
        );
        assert_eq!(
            RAIL_LDO6_SDR105_1P8.encode_voltage(1_800_000),
            Ok((0x00, 0x04, 1_800_000))
        );
    }

    #[test]
    fn cold_edl_spmi_init_and_rf_rail_bringup() {
        // Start with empty PMIC_ARB_CHAN_TBL (cold EDL before SBL1)
        let mut arb = PmicArbV2::new(MockSoc::new(false));
        assert!(!arb.is_channel_table_programmed());

        arb.enable_gcc_spmi_clocks().unwrap();
        assert_eq!(arb.ensure_channel_table(), Ok(true));
        assert!(arb.is_channel_table_programmed());
        // Second call is a no-op
        assert_eq!(arb.ensure_channel_table(), Ok(false));

        // Verify REVID probe
        let id = arb.probe_pme9205_revid().unwrap();
        assert_eq!(id, [0x00, 0x03, 0x51, 0x24]);

        // Core rails must be protected from accidental writes
        assert_eq!(
            arb.enable_rail(&RAIL_LDO1_CX, 1_050_000, true),
            Err(BringupError::ProtectedRail)
        );
        assert_eq!(
            arb.enable_rail(&RAIL_LDO4_MX, 1_050_000, true),
            Err(BringupError::ProtectedRail)
        );
        assert_eq!(
            arb.enable_rail(&RAIL_SMPS1, 1_350_000, true),
            Err(BringupError::ProtectedRail)
        );

        // Bring up SDR105 RF power rails + RF_CLK1
        arb.enable_rf_rails(RfRailConfig::rx_default()).unwrap();

        let s2 = arb.probe_rail(&RAIL_SMPS2).unwrap();
        assert!(s2.is_ok() && s2.is_enabled());
        assert_eq!(s2.voltage_uv, 1_900_000);

        let l3 = arb.probe_rail(&RAIL_LDO3_SDR105_1P3).unwrap();
        assert!(l3.is_ok() && l3.is_enabled());
        assert_eq!(l3.voltage_uv, 1_237_500);
        assert_eq!(l3.mode_ctl & pme9205_reg::MODE_CTL_NPM, 0x80);

        let l6 = arb.probe_rail(&RAIL_LDO6_SDR105_1P8).unwrap();
        assert!(l6.is_ok() && l6.is_enabled());
        assert_eq!(l6.voltage_uv, 1_800_000);

        let (clk4_st, clk4_en) = arb.probe_clk(&CLK4_RF1).unwrap();
        assert_eq!(clk4_st & 0x80, 0x80);
        assert_eq!(clk4_en & 0x80, 0x80);
    }

    #[test]
    fn spmi_error_status_decoding() {
        let mut arb = PmicArbV2::new(MockSoc::new(true));
        arb.bus_mut().inject_spmi_err = arb_reg::STS_DROPPED;
        assert_eq!(
            arb.read_byte(55, pme9205_reg::PERPH_TYPE),
            Err(BringupError::SpmiDropped)
        );
        arb.bus_mut().inject_spmi_err = arb_reg::STS_FAILURE;
        assert_eq!(
            arb.read_byte(55, pme9205_reg::PERPH_TYPE),
            Err(BringupError::SpmiFailure)
        );
        arb.bus_mut().inject_spmi_err = arb_reg::STS_DENIED;
        assert_eq!(
            arb.read_byte(55, pme9205_reg::PERPH_TYPE),
            Err(BringupError::SpmiDenied)
        );
        assert_eq!(arb.spmi_read(55, 0, &mut []), Err(BringupError::BadArgument));
        assert_eq!(
            arb.spmi_write(55, 0, &[0u8; 9]),
            Err(BringupError::BadArgument)
        );
    }

    #[test]
    fn q6ss_rst_evb_encoding_and_cold_boot_sequence() {
        // Alignment & encoding checks (tz.elf 0x81ed642e..0x81ed643a)
        assert_eq!(encode_rst_evb(0x0862_0000), Ok(0x0086_2000)); // OCIMEM
        assert_eq!(encode_rst_evb(0x8000_0000), Ok(0x0800_0000)); // DDR
        assert_eq!(encode_rst_evb(0x0862_0100), Ok(0x0086_2010)); // 256B aligned
        assert_eq!(encode_rst_evb(0x0862_0080), Err(BringupError::UnalignedEntry));

        let mut q6 = Q6ssBootSeq::new(MockSoc::new(true)).with_poll_budgets(10, 10, 10);
        let evb = q6.boot_q6(0x0862_0000).unwrap();
        assert_eq!(evb, 0x0086_2000);

        let log = &q6.bus().write_log;
        let addrs: Vec<usize> = log.iter().map(|(a, _)| *a).collect();
        assert_eq!(
            addrs,
            vec![
                GCC_MSS_RESTART,
                GCC_MSS_CFG_AHB_CBCR,
                GCC_MSS_Q6_BIMC_AXI_CBCR,
                QDSP6SS_SLEEP_CBCR,
                QDSP6SS_XO_CBCR,
                QDSP6SS_CORE_CBCR,
                QDSP6SS_RST_EVB,
                QDSP6SS_BOOT_CORE_START,
                QDSP6SS_BOOT_CMD,
            ]
        );
        assert_eq!(log[0], (GCC_MSS_RESTART, 0));
        assert_eq!(log[6], (QDSP6SS_RST_EVB, 0x0086_2000));
        assert_eq!(log[7], (QDSP6SS_BOOT_CORE_START, 1));
        assert_eq!(log[8], (QDSP6SS_BOOT_CMD, 1));
        // 200 us after RESTART + 1*5 us FSM retry + 5 us post-FSM = 210 us
        assert_eq!(q6.bus().total_delay_us, 210);
    }

    #[test]
    fn q6ss_clean_shutdown_sequence() {
        let mut q6 = Q6ssBootSeq::new(MockSoc::new(true)).with_poll_budgets(10, 10, 10);
        q6.shutdown_q6().unwrap();

        let log = &q6.bus().write_log;
        assert_eq!(
            log.as_slice(),
            &[
                (GCC_MSS_CFG_AHB_CBCR, 0x8000_0001),
                (TCSR_MSSQ6_HALTREQ, 1),
                (TCSR_MSS_NC_HALTREQ, 1),
                (GCC_MSS_RESTART, 1),
                (TCSR_MSSQ6_HALTREQ, 0),
                (TCSR_MSS_NC_HALTREQ, 0),
                (GCC_MSS_RESTART, 0),
            ]
        );
        assert_eq!(q6.bus().total_delay_us, 405);
    }
}
