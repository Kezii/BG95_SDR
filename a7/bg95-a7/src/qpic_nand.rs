//! Bare-metal Qualcomm QPIC EBI2ND PIO SPI-NAND flash driver for MDM9205 / BG95-M3.
//!
//! Runs directly in Cortex-A7 Non-Secure SVC after PBL + XBL_SEC handoff with
//! zero SMCs and zero QPIC BAM DMA: all 2 KiB page transfers use EBI2ND's
//! internal 528-byte codeword SRAM (`NAND_FLASH_BUFFER @ 0x079B_0100`).
//!
//! Register encodings match `prog_firehose_nand_mdm9x05.elf` for the BG95-M3's
//! 64 MiB Winbond `W25N512GW` QPIC Serial SPI-NAND (`dev_type = 3`, JEDEC
//! `EF BA 20`, 4-bit BCH ECC, 4 codewords of `516 + 516 + 516 + 500 = 2048`
//! user bytes + 16 B spare in CW3).
//!
//! # Hard Firmware Write/Erase Allowlist
//! Only `qdsp` (blocks `158..250`, sectors `10112..16000`) and `apps` (blocks
//! `298..333`, sectors `19072..21312`) may EVER be erased or programmed. All
//! other partitions (`reserved`, `sbl`, `mibib`, `efs2*`, `tz`, `rpm`,
//! `tz_devcfg`, etc.) are unconditionally rejected in firmware.

use core::ptr;

use aarch32_cpu::asm::dsb;
use bg95_embassy_time::qtmr::APCS_QTMR_F0_PA;

/// QPIC EBI2ND (NANDC) physical base (identity-mapped Device in `mmu.rs`).
pub const EBI2ND_BASE: usize = 0x079B_0000;

// TLMM QPIC / EBI2 pinmux & pad drive strength (`firehose.elf` 0x08c279c4 / 0x08c2797c).
const TLMM_GPIO39_CFG: usize = 0x0102_7000;
const TLMM_GPIO43_CFG: usize = 0x0102_B000;
const TLMM_EBI2_HDRV_PULL_CTL: usize = 0x0110_A000;
const TLMM_EBI2_BOOT_SELECT: usize = 0x0111_1000;

// GCC QPIC clock branch & root clock generator registers (`firehose.elf` 0x08c365b4).
const GCC_GPLL0_MODE: usize = 0x0182_1000;
const GCC_QPIC_CMD_RCGR: usize = 0x0183_F004;
const GCC_QPIC_CFG_RCGR: usize = 0x0183_F008;
const GCC_QPIC_CBCR: usize = 0x0183_F018;
const GCC_QPIC_AHB_CBCR: usize = 0x0183_F01C;
const GCC_QPIC_SYSTEM_CBCR: usize = 0x0183_F020;
const GCC_QPIC_IO_MACRO_CBCR: usize = 0x0183_F024;
const GCC_QPIC_IO_MACRO_CMD_RCGR: usize = 0x0183_F028;
const GCC_QPIC_IO_MACRO_CFG_RCGR: usize = 0x0183_F02C;

const REG_FLASH_CMD: usize = EBI2ND_BASE + 0x000;
const REG_ADDR0: usize = EBI2ND_BASE + 0x004;
const REG_ADDR1: usize = EBI2ND_BASE + 0x008;
const REG_CHIP_SELECT: usize = EBI2ND_BASE + 0x00C;
const REG_EXEC_CMD: usize = EBI2ND_BASE + 0x010;
const REG_FLASH_STATUS: usize = EBI2ND_BASE + 0x014;
const REG_BUFFER_STATUS: usize = EBI2ND_BASE + 0x018;
const REG_DEV0_CFG0: usize = EBI2ND_BASE + 0x020;
const REG_DEV0_CFG1: usize = EBI2ND_BASE + 0x024;
const REG_DEV0_ECC_CFG: usize = EBI2ND_BASE + 0x028;
const REG_READ_ID: usize = EBI2ND_BASE + 0x040;
const REG_READ_STATUS: usize = EBI2ND_BASE + 0x044;
const REG_ERASED_CW_DETECT_CFG: usize = EBI2ND_BASE + 0x0E8;
const REG_ERASED_CW_DETECT_STATUS: usize = EBI2ND_BASE + 0x0EC;
const REG_EBI2_ECC_BUF_CFG: usize = EBI2ND_BASE + 0x0F0;
const REG_FLASH_BUFFER: usize = EBI2ND_BASE + 0x100;
const REG_QPIC_NAND_CTRL: usize = EBI2ND_BASE + 0x0F00;
const REG_FLASH_FEATURES: usize = EBI2ND_BASE + 0x0F64;

// QPIC Serial SPI-NAND wrapper & IO macro registers (`firehose.elf` 0x08c56ef4 / 0x08c56d90).
const REG_SPI_TIMING_BASE: usize = EBI2ND_BASE + 0x7070;
const REG_SPI_CFG0: usize = EBI2ND_BASE + 0x70A0;
const REG_SPI_CFG1: usize = EBI2ND_BASE + 0x70A4;
const REG_SPI_CFG2: usize = EBI2ND_BASE + 0x70A8;
const REG_QPIC_IO_MACRO_CFG: usize = EBI2ND_BASE + 0x70AC;
const REG_SPI_CFG4: usize = EBI2ND_BASE + 0x70B0;
const REG_SPI_CTRL: usize = EBI2ND_BASE + 0x70C0;
const REG_SPI_QUAD_CFG: usize = EBI2ND_BASE + 0x70C4;
const REG_SPI_CFG5: usize = EBI2ND_BASE + 0x70C8;
const REG_SPI_CFG3: usize = EBI2ND_BASE + 0x70D0;

// QPIC Serial SPI-NAND (`dev_type = 3`) opcodes (`firehose.elf` 0x08c56ef4 / 0x08c57734 / 0x08c57b44 / 0x08c57e14).
const OP_FETCH_ID: u32 = 0x3800_000B;
const OP_WAIT_SPI_READY: u32 = 0x3800_000C;
const OP_RESET_NAND: u32 = 0x3800_000D;
const OP_GET_FEATURE: u32 = 0x3800_000E;
const OP_SET_FEATURE: u32 = 0xB800_000E;
const OP_PAGE_READ_RAW: u32 = 0x3800_0032;
const OP_PAGE_READ_ALL: u32 = 0x3800_0033;
const OP_PROGRAM_PAGE_ALL: u32 = 0x3800_0036;
const OP_BLOCK_ERASE: u32 = 0x3800_003A;

// Proven MDM9205 / BG95-M3 W25N512GW QPIC SPI-NAND 4-bit BCH register words
// (derived directly from `prog_firehose_nand_mdm9x05.elf` 0x08c56738 / 0x08c56870 / 0x08c56ef4):
const CFG0_INIT_SPI: u32 = 0x0054_0010;
const CFG1_INIT_SPI: u32 = 0x0874_76B1;
const ECC_CFG_INIT_SPI: u32 = 0x0200_0001;
const IO_MACRO_SPI_NAND: u32 = 0x0000_000D;
//   W25N512GW (`dev[0]` at 0x08c65d78, idx=6) quad config & 7-word QPIC timing table (`0x08c1c154` row[6]):
const W25N512GW_QUAD_CFG: u32 = 0x000D_A4DB;
const W25N512GW_TIMING: [u32; 7] = [
    0x00E0_0080,
    0x49F0_4998,
    0x8DE0_8D80,
    0xC000_C000,
    0xC000_C000,
    0xC000_C000,
    0xC000_C000,
];
//   CFG0_RW:   NUM_ADDR_CYCLES=4 (2 row + 2 col), SPARE=4, UD_SIZE=516, CW_PER_PAGE=3 (4 CWs).
const CFG0_RW: u32 = 0x2254_08D0;
//   CFG0_ERASE: NUM_ADDR_CYCLES=2 (row only), CW_PER_PAGE=0.
const CFG0_ERASE: u32 = 0x1254_0810;
//   CFG0_RAW_1CW: 1 codeword, 516 B, 4 addr cycles (for raw col 0x800 BBM read).
const CFG0_RAW_1CW: u32 = 0x2254_0810;
//   CFG1_ECC:  BCH_ECC=1, SPI_NAND_MODE=1 (bit 21), BAD_BLOCK_BYTE_NUM=465 (0x1D1 -> col 0x800), ECC_DIS=0.
const CFG1_ECC: u32 = 0x0828_7440;
//   CFG1_RAW:  ECC_DISABLE (bit 16) set for raw BBM access.
const CFG1_RAW: u32 = 0x0829_7440;
//   ECC_CFG:   BCH_CFG=1, ECC_NUM_DATA_BYTES=516 (0x204), PARITY=7 (4-bit BCH), MODE=0.
const ECC_CFG_EN: u32 = 0x4204_0700;
const ECC_CFG_DIS: u32 = 0x4204_0701;
//   EBI2_ECC_BUF_CFG: NUM_STEPS = 516 - 1 = 515 (0x203).
const ECC_BUF_CFG: u32 = 0x0000_0203;

/// 2 KiB page geometry for 64 MiB BG95-M3 SLC SPI-NAND (`W25N512GW`).
pub const PAGE_SIZE: usize = 2048;
pub const PAGES_PER_BLOCK: u32 = 64;
pub const TOTAL_BLOCKS: u32 = 512;
pub const TOTAL_SECTORS: u32 = TOTAL_BLOCKS * PAGES_PER_BLOCK; // 32768

/// Hard non-bypassable firmware write/erase allowlist (MIBIB geometry).
pub const ALLOW_QDSP_START_BLOCK: u32 = 158;
pub const ALLOW_QDSP_BLOCKS: u32 = 92;
pub const ALLOW_QDSP_START_SECTOR: u32 = ALLOW_QDSP_START_BLOCK * PAGES_PER_BLOCK; // 10112
pub const ALLOW_QDSP_SECTORS: u32 = ALLOW_QDSP_BLOCKS * PAGES_PER_BLOCK; // 5888

pub const ALLOW_APPS_START_BLOCK: u32 = 298;
pub const ALLOW_APPS_BLOCKS: u32 = 35;
pub const ALLOW_APPS_START_SECTOR: u32 = ALLOW_APPS_START_BLOCK * PAGES_PER_BLOCK; // 19072
pub const ALLOW_APPS_SECTORS: u32 = ALLOW_APPS_BLOCKS * PAGES_PER_BLOCK; // 2240

/// Codeword user-data lengths for 2048 B 4-bit BCH layout (`[1]` in `0x08c67dd4`).
const CW_DATA_LENS: [usize; 4] = [516, 516, 516, 500];

/// Error codes returned by `QpicNand`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum NandError {
    OutOfRange = 0xE001,
    Timeout = 0xE002,
    Forbidden = 0xE003,
    EccOrOpErr = 0xE004,
    MpuErr = 0xE005,
    ProgramFail = 0xE006,
    EraseFail = 0xE007,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PageState {
    Programmed,
    Erased,
}

/// Snapshot of QPIC EBI2ND registers captured before our driver modifies them.
#[derive(Clone, Copy, Debug)]
pub struct QpicBootRegs {
    pub chip_select: u32,
    pub flash_status: u32,
    pub dev0_cfg0: u32,
    pub dev0_cfg1: u32,
    pub dev0_ecc_cfg: u32,
    pub read_id: u32,
    pub erased_cfg: u32,
    pub ecc_buf_cfg: u32,
}

/// Check whether `block` is inside the hard firmware allowlist (`apps` or `qdsp`).
#[inline]
pub const fn is_allowlisted_block(block: u32) -> bool {
    (block >= ALLOW_QDSP_START_BLOCK && block < ALLOW_QDSP_START_BLOCK + ALLOW_QDSP_BLOCKS)
        || (block >= ALLOW_APPS_START_BLOCK && block < ALLOW_APPS_START_BLOCK + ALLOW_APPS_BLOCKS)
}

/// Check whether `sector` is inside the hard firmware allowlist (`apps` or `qdsp`).
#[inline]
pub const fn is_allowlisted_sector(sector: u32) -> bool {
    (sector >= ALLOW_QDSP_START_SECTOR && sector < ALLOW_QDSP_START_SECTOR + ALLOW_QDSP_SECTORS)
        || (sector >= ALLOW_APPS_START_SECTOR
            && sector < ALLOW_APPS_START_SECTOR + ALLOW_APPS_SECTORS)
}

#[inline]
fn rd32(addr: usize) -> u32 {
    // SAFETY: EBI2ND / TLMM / GCC registers are identity-mapped Device memory.
    unsafe { ptr::read_volatile(addr as *const u32) }
}

#[inline]
fn wr32(addr: usize, val: u32) {
    // SAFETY: EBI2ND / TLMM / GCC registers are identity-mapped Device memory.
    unsafe { ptr::write_volatile(addr as *mut u32, val) }
}

#[inline]
fn delay_us(us: u32) {
    let ticks = us.saturating_mul(192) / 10;
    let qtmr = APCS_QTMR_F0_PA as *const u32;
    let start = unsafe { ptr::read_volatile(qtmr) };
    let mut guard = 0u32;
    while unsafe { ptr::read_volatile(qtmr) }.wrapping_sub(start) < ticks && guard < 1_000_000 {
        guard += 1;
        core::hint::spin_loop();
    }
}

pub struct QpicNand {
    pub boot_regs: QpicBootRegs,
    pub nand_id: u32,
    pub last_status: u32,
}

impl QpicNand {
    /// Configure TLMM EBI2/QPIC pinmux and pad drive (`firehose.elf` 0x08c279c4 / 0x08c2797c).
    fn configure_qpic_tlmm() {
        wr32(TLMM_EBI2_BOOT_SELECT, 0x1C21_0841);
        wr32(TLMM_EBI2_BOOT_SELECT, rd32(TLMM_EBI2_BOOT_SELECT) & !1);
        wr32(TLMM_GPIO39_CFG, (rd32(TLMM_GPIO39_CFG) & 0x7C3) | 0x0C);
        wr32(TLMM_GPIO43_CFG, (rd32(TLMM_GPIO43_CFG) & 0x7C3) | 0x14);
        wr32(TLMM_EBI2_HDRV_PULL_CTL, 0x0000_021B);
        dsb();
    }

    /// Enable GCC QPIC branch clocks and RCG muxes (matches `firehose.elf` `0x08c365b4`).
    fn enable_qpic_clocks() {
        for cbcr in [
            GCC_QPIC_CBCR,
            GCC_QPIC_AHB_CBCR,
            GCC_QPIC_SYSTEM_CBCR,
            GCC_QPIC_IO_MACRO_CBCR,
        ] {
            wr32(cbcr, rd32(cbcr) | 1);
            dsb();
            for _ in 0..10_000u32 {
                if (rd32(cbcr) & 0x8000_0000) == 0 {
                    break;
                }
                delay_us(1);
            }
        }

        // Select GPLL0 (src=1, 800 MHz) if locked, else leave CXO (src=0).
        let gpll0_on = (rd32(GCC_GPLL0_MODE) & 0x4000_0000) != 0;
        if gpll0_on {
            // QPIC root: GPLL0 / 8 = 100 MHz (`div_sel = 0x0F`, `src = 1`).
            let cfg0 = (rd32(GCC_QPIC_CFG_RCGR) & !0x71F) | (1 << 8) | 0x0F;
            wr32(GCC_QPIC_CFG_RCGR, cfg0);
            wr32(GCC_QPIC_CMD_RCGR, rd32(GCC_QPIC_CMD_RCGR) | 1);
            dsb();
            for _ in 0..1_000u32 {
                if (rd32(GCC_QPIC_CMD_RCGR) & 1) == 0 {
                    break;
                }
                delay_us(1);
            }

            // QPIC IO macro root: GPLL0 / 2.5 = 320 MHz (`div_sel = 0x04`, `src = 1`).
            let cfg1 = (rd32(GCC_QPIC_IO_MACRO_CFG_RCGR) & !0x71F) | (1 << 8) | 0x04;
            wr32(GCC_QPIC_IO_MACRO_CFG_RCGR, cfg1);
            wr32(GCC_QPIC_IO_MACRO_CMD_RCGR, rd32(GCC_QPIC_IO_MACRO_CMD_RCGR) | 1);
            dsb();
            for _ in 0..1_000u32 {
                if (rd32(GCC_QPIC_IO_MACRO_CMD_RCGR) & 1) == 0 {
                    break;
                }
                delay_us(1);
            }
        }
    }

    /// Issue a QPIC SPI-NAND `SET_FEATURE` or `GET_FEATURE` (`firehose.elf` `0x08c58008`).
    fn spi_feature(is_get: bool, reg: u32, write_val: u32) -> Result<u32, NandError> {
        wr32(REG_ADDR0, reg);
        wr32(REG_ADDR1, 0);
        if is_get {
            wr32(REG_FLASH_FEATURES, 0);
            wr32(REG_FLASH_CMD, OP_GET_FEATURE);
        } else {
            wr32(REG_FLASH_FEATURES, write_val);
            wr32(REG_FLASH_CMD, OP_SET_FEATURE);
        }
        dsb();
        wr32(REG_EXEC_CMD, 1);
        dsb();
        Self::wait_done()?;

        wr32(REG_FLASH_STATUS, 0x0F);
        wr32(REG_FLASH_CMD, OP_WAIT_SPI_READY);
        dsb();
        wr32(REG_EXEC_CMD, 1);
        dsb();
        let st = Self::wait_done()?;
        let val = if is_get { rd32(REG_FLASH_FEATURES) } else { 0 };
        wr32(REG_READ_STATUS, 0);
        wr32(REG_FLASH_STATUS, 0x20);
        if (st & 0x110) != 0 {
            return Err(NandError::EccOrOpErr);
        }
        Ok(val)
    }

    /// Ungate QPIC clocks, configure TLMM/SPI-NAND/PIO, reset the die, unlock features, and read JEDEC ID.
    pub fn init() -> Result<Self, NandError> {
        Self::configure_qpic_tlmm();
        Self::enable_qpic_clocks();

        let boot_regs = QpicBootRegs {
            chip_select: rd32(REG_CHIP_SELECT),
            flash_status: rd32(REG_FLASH_STATUS),
            dev0_cfg0: rd32(REG_DEV0_CFG0),
            dev0_cfg1: rd32(REG_DEV0_CFG1),
            dev0_ecc_cfg: rd32(REG_DEV0_ECC_CFG),
            read_id: rd32(REG_READ_ID),
            erased_cfg: rd32(REG_QPIC_NAND_CTRL),
            ecc_buf_cfg: rd32(REG_QPIC_IO_MACRO_CFG),
        };

        // Pure CPU PIO mode (`BAM_MODE_EN` = 0) + QPIC Serial SPI-NAND init (`firehose.elf` `0x08c56ef4`).
        wr32(REG_QPIC_NAND_CTRL, 0);
        wr32(REG_CHIP_SELECT, 0);
        wr32(REG_SPI_CTRL, 0);
        wr32(REG_SPI_CTRL, 0x1DB6_C00D);
        wr32(REG_SPI_CTRL, 0x0DB6_C00D);
        wr32(REG_SPI_CFG0, 0x1080_D8D8);
        wr32(REG_SPI_CFG1, 0xF00F_3000);
        wr32(REG_SPI_CFG2, 0xF0FF_709F);
        wr32(REG_SPI_CFG3, 0x3F31_0015);
        wr32(REG_SPI_CFG4, 0x0406_1F0F);
        wr32(REG_QPIC_IO_MACRO_CFG, IO_MACRO_SPI_NAND);
        wr32(REG_SPI_CFG5, 0x0000_0010);

        wr32(REG_DEV0_CFG0, CFG0_INIT_SPI);
        wr32(REG_DEV0_CFG1, CFG1_INIT_SPI);
        wr32(REG_DEV0_ECC_CFG, ECC_CFG_INIT_SPI);
        wr32(REG_ADDR0, 0);
        wr32(REG_ADDR1, 0);
        dsb();

        // 1. RESET_NAND (0x3800_000D)
        wr32(REG_FLASH_CMD, OP_RESET_NAND);
        wr32(REG_FLASH_STATUS, 0x0F);
        dsb();
        wr32(REG_EXEC_CMD, 1);
        dsb();
        Self::wait_done()?;

        // 2. FETCH_ID (0x3800_000B -> JEDEC 0x0020BAEF Winbond W25N512GW 64 MiB)
        wr32(REG_FLASH_CMD, OP_FETCH_ID);
        wr32(REG_FLASH_STATUS, 0x0F);
        dsb();
        wr32(REG_EXEC_CMD, 1);
        dsb();
        Self::wait_done()?;
        let nand_id = rd32(REG_READ_ID);
        wr32(REG_FLASH_STATUS, 0x0F);

        // 3. Unlock SPI-NAND block protection (reg 0xA0 = 0x00) and disable die-internal ECC / set BUF=1 (reg 0xB0 = 0x08).
        let _ = Self::spi_feature(false, 0xA0, 0x00)?;
        let _ = Self::spi_feature(true, 0xA0, 0)?;
        let _ = Self::spi_feature(false, 0xB0, 0x08)?;
        let _ = Self::spi_feature(true, 0xB0, 0)?;

        // 4. Load W25N512GW QPIC SPI-NAND timing & quad command table (`firehose.elf` `0x08c56d90`).
        wr32(REG_SPI_QUAD_CFG, W25N512GW_QUAD_CFG);
        for (i, &w) in W25N512GW_TIMING.iter().enumerate() {
            wr32(REG_SPI_TIMING_BASE + i * 4, w);
        }

        // 5. Configure 4-bit BCH ECC geometry.
        wr32(REG_DEV0_CFG0, CFG0_RW);
        wr32(REG_DEV0_CFG1, CFG1_ECC);
        wr32(REG_DEV0_ECC_CFG, ECC_CFG_EN);
        wr32(REG_EBI2_ECC_BUF_CFG, ECC_BUF_CFG);
        dsb();

        let mut this = Self {
            boot_regs,
            nand_id,
            last_status: rd32(REG_FLASH_STATUS),
        };
        // Prime the 4-codeword SPI-NAND PIO counter: transitioning from 1-CW
        // init/feature commands (`CW_PER_PAGE = 0`) to 4-CW page commands
        // (`CW_PER_PAGE = 3`) executes one trailing `CW_CNTR = 0` cycle before
        // reloading `3 -> 2 -> 1 -> 0`. Drain that single cycle cleanly here.
        this.resync_4cw_pipeline();
        Ok(this)
    }

    /// Ensure QPIC's internal codeword countdown is aligned so the next 4-CW
    /// page command begins cleanly at `CW_CNTR = 3 -> 2 -> 1 -> 0`.
    fn resync_4cw_pipeline(&mut self) {
        wr32(REG_CHIP_SELECT, 0);
        wr32(REG_DEV0_CFG0, CFG0_RW);
        wr32(REG_DEV0_CFG1, CFG1_ECC);
        wr32(REG_DEV0_ECC_CFG, ECC_CFG_EN);
        wr32(REG_EBI2_ECC_BUF_CFG, ECC_BUF_CFG);
        wr32(REG_ERASED_CW_DETECT_CFG, 0x13);
        wr32(REG_ERASED_CW_DETECT_CFG, 0x12);
        wr32(REG_ADDR0, 0);
        wr32(REG_ADDR1, 0);
        dsb();
        for _ in 0..4u32 {
            wr32(REG_FLASH_CMD, OP_PAGE_READ_ALL);
            match self.exec_and_wait() {
                Ok(st) => {
                    if ((st >> 12) & 0x0F) == 0 {
                        break;
                    }
                }
                Err(_) => break,
            }
        }
    }

    fn wait_done() -> Result<u32, NandError> {
        // Poll OPER_STATUS ([3:0] == 0) up to ~20 ms (matches firehose 0x36B0 iterations).
        for _ in 0..20_000u32 {
            let st = rd32(REG_FLASH_STATUS);
            if (st & 0x0F) == 0 {
                return Ok(st);
            }
            delay_us(1);
        }
        Err(NandError::Timeout)
    }

    fn exec_and_wait(&mut self) -> Result<u32, NandError> {
        // Set busy sentinel bits [3:0] before launching command (`fn_0x08c57734.c`).
        wr32(REG_FLASH_STATUS, rd32(REG_FLASH_STATUS) | 0x0F);
        dsb();
        wr32(REG_EXEC_CMD, 1);
        dsb();
        let res = Self::wait_done();
        self.last_status = rd32(REG_FLASH_STATUS);
        res
    }

    /// Read one 2 KiB NAND sector (`0..32768`) with 4-bit BCH ECC.
    ///
    /// Erased (`0xFF`) pages are detected via `NAND_ERASED_CW_DETECT_STATUS` and
    /// returned cleanly as `0xFF * 2048` with `Ok(PageState::Erased)`.
    pub fn read_page_ecc(&mut self, page: u32, out: &mut [u8; PAGE_SIZE]) -> Result<PageState, NandError> {
        if page >= TOTAL_SECTORS {
            return Err(NandError::OutOfRange);
        }

        wr32(REG_CHIP_SELECT, 0);
        wr32(REG_DEV0_CFG0, CFG0_RW);
        wr32(REG_DEV0_CFG1, CFG1_ECC);
        wr32(REG_DEV0_ECC_CFG, ECC_CFG_EN);
        wr32(REG_EBI2_ECC_BUF_CFG, ECC_BUF_CFG);
        wr32(REG_ERASED_CW_DETECT_CFG, 0x13); // clear + enable (threshold=4, matches firehose)
        wr32(REG_ERASED_CW_DETECT_CFG, 0x12); // enable
        wr32(REG_ADDR0, page << 16);
        wr32(REG_ADDR1, page >> 16);
        dsb();

        let mut erased_cws = 0u32;
        let mut first_err: Option<NandError> = None;
        let mut dst_off = 0usize;
        let mut st0 = 0u32;

        for (cw, &cw_len) in CW_DATA_LENS.iter().enumerate() {
            let expected_cntr = (3 - cw) as u32;
            wr32(REG_FLASH_CMD, OP_PAGE_READ_ALL);
            let st = self.exec_and_wait()?;
            if cw == 0 {
                st0 = st;
            }
            let er_sts = rd32(REG_ERASED_CW_DETECT_STATUS);
            let _buf_sts = rd32(REG_BUFFER_STATUS);

            let op_ok = (st & 0x110) == 0;
            let cntr = (st >> 12) & 0x0F;
            if !op_ok || cntr != expected_cntr {
                if (st & 0x13F) == 0x100 {
                    first_err.get_or_insert(NandError::MpuErr);
                } else if (er_sts & 0x40) != 0 {
                    erased_cws += 1;
                } else {
                    first_err.get_or_insert(NandError::EccOrOpErr);
                }
            }

            // Copy `cw_len` bytes (multiple of 4) from `NAND_FLASH_BUFFER` (`0x079B_0100`).
            let words = cw_len / 4;
            for w in 0..words {
                let v = rd32(REG_FLASH_BUFFER + w * 4).to_le_bytes();
                let o = dst_off + w * 4;
                out[o..o + 4].copy_from_slice(&v);
            }
            dst_off += cw_len;
        }
        self.last_status = ((st0 & 0xFFFF) << 16) | (self.last_status & 0xFFFF);

        if erased_cws == 4 {
            out.fill(0xFF);
            return Ok(PageState::Erased);
        }
        if let Some(err) = first_err {
            return Err(err);
        }
        Ok(PageState::Programmed)
    }

    /// Read raw bad-block marker byte at physical column `0x800` (pages 0 & 1 of `block`).
    /// Returns `Ok(true)` if the block is marked factory-bad (`marker != 0xFF`).
    pub fn is_bad_block(&mut self, block: u32) -> Result<bool, NandError> {
        if block >= TOTAL_BLOCKS {
            return Err(NandError::OutOfRange);
        }
        for page_in_blk in 0..2u32 {
            let page = block * PAGES_PER_BLOCK + page_in_blk;
            wr32(REG_CHIP_SELECT, 0);
            wr32(REG_DEV0_CFG0, CFG0_RAW_1CW);
            wr32(REG_DEV0_CFG1, CFG1_RAW);
            wr32(REG_DEV0_ECC_CFG, ECC_CFG_DIS);
            wr32(REG_ERASED_CW_DETECT_CFG, 0);
            wr32(REG_ADDR0, (page << 16) | (PAGE_SIZE as u32));
            wr32(REG_ADDR1, page >> 16);
            wr32(REG_FLASH_CMD, OP_PAGE_READ_RAW);
            let st = self.exec_and_wait()?;
            if (st & 0x110) != 0 {
                return Err(NandError::EccOrOpErr);
            }
            let bbm = (rd32(REG_FLASH_BUFFER) & 0xFF) as u8;
            if bbm != 0xFF {
                self.resync_4cw_pipeline();
                return Ok(true);
            }
        }
        self.resync_4cw_pipeline();
        Ok(false)
    }

    /// Erase one 128 KiB block (`64` pages).
    ///
    /// Enforces the hard firmware allowlist: ONLY `apps` (`298..333`) and `qdsp`
    /// (`158..250`) blocks are permitted.
    pub fn erase_block(&mut self, block: u32) -> Result<(), NandError> {
        if block >= TOTAL_BLOCKS {
            return Err(NandError::OutOfRange);
        }
        if !is_allowlisted_block(block) {
            return Err(NandError::Forbidden);
        }

        let first_page = block * PAGES_PER_BLOCK;
        wr32(REG_CHIP_SELECT, 0);
        wr32(REG_DEV0_CFG0, CFG0_ERASE);
        wr32(REG_DEV0_CFG1, CFG1_ECC);
        wr32(REG_DEV0_ECC_CFG, ECC_CFG_EN);
        // SPI-NAND (`dev_type == 3`) shifts row address via `FUN_08c58140(page, 0)`.
        wr32(REG_ADDR0, first_page << 16);
        wr32(REG_ADDR1, first_page >> 16);
        wr32(REG_FLASH_CMD, OP_BLOCK_ERASE);
        let st = self.exec_and_wait()?;

        // Restore idle status registers (`fn_0x08c57e14.c` `dev_type == 3`).
        wr32(REG_READ_STATUS, 0);
        wr32(REG_FLASH_STATUS, 0x20);
        self.resync_4cw_pipeline();

        if (st & 0x0006_0110) != 0 {
            return Err(NandError::EraseFail);
        }
        Ok(())
    }

    /// Program one 2 KiB NAND sector with 4-bit BCH ECC (matching SBL1 / Firehose layout).
    ///
    /// Enforces the hard firmware allowlist: ONLY `apps` (`19072..21312`) and
    /// `qdsp` (`10112..16000`) sectors are permitted.
    pub fn write_page_ecc(&mut self, page: u32, data: &[u8; PAGE_SIZE]) -> Result<(), NandError> {
        if page >= TOTAL_SECTORS {
            return Err(NandError::OutOfRange);
        }
        if !is_allowlisted_sector(page) {
            return Err(NandError::Forbidden);
        }

        wr32(REG_CHIP_SELECT, 0);
        wr32(REG_EBI2_ECC_BUF_CFG, ECC_BUF_CFG);
        wr32(REG_DEV0_CFG0, CFG0_RW);
        wr32(REG_DEV0_CFG1, CFG1_ECC);
        wr32(REG_DEV0_ECC_CFG, ECC_CFG_EN);
        wr32(REG_ADDR0, page << 16);
        wr32(REG_ADDR1, page >> 16);
        dsb();

        let mut src_off = 0usize;
        let mut result: Result<(), NandError> = Ok(());

        for (cw, &cw_len) in CW_DATA_LENS.iter().enumerate() {
            let expected_cntr = (3 - cw) as u32;
            let words = cw_len / 4;
            for w in 0..words {
                let o = src_off + w * 4;
                let v = u32::from_le_bytes([data[o], data[o + 1], data[o + 2], data[o + 3]]);
                wr32(REG_FLASH_BUFFER + w * 4, v);
            }
            // CW 3 has 500 user bytes + 16 user-spare bytes (filled with 0xFF).
            if cw == 3 {
                for w in 0..4usize {
                    wr32(REG_FLASH_BUFFER + 500 + w * 4, 0xFFFF_FFFF);
                }
            }
            dsb();

            wr32(REG_FLASH_CMD, OP_PROGRAM_PAGE_ALL);
            let st = self.exec_and_wait()?;
            let op_ok = (st & 0x110) == 0;
            let cntr = (st >> 12) & 0x0F;
            if !op_ok || cntr != expected_cntr || (cw == 3 && (st & 0x000A_0000) != 0) {
                result = Err(NandError::ProgramFail);
                break;
            }
            src_off += cw_len;
        }

        // Restore idle status registers (`fn_0x08c57b44.c` `dev_type == 3`).
        wr32(REG_READ_STATUS, 0);
        wr32(REG_FLASH_STATUS, 0x20);
        result
    }
}
