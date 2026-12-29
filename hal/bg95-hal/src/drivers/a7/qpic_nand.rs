//! Bare-metal Qualcomm QPIC EBI2ND PIO SPI-NAND flash driver for MDM9205 / BG95-M3,
//! built on [`bg95_pac::a7::Qpic`], [`bg95_pac::a7::Gcc`], [`bg95_pac::a7::Tlmm`],
//! and [`bg95_pac::a7::QtmrF0`].
//!
//! Runs directly in Cortex-A7 Non-Secure SVC after PBL + XBL_SEC handoff with
//! zero SMCs and zero QPIC BAM DMA: all 2 KiB page transfers use EBI2ND's
//! internal 528-byte codeword SRAM (`NAND_FLASH_BUFFER @ 0x079B_0100`).
//!
//! # Hard Firmware Write/Erase Allowlist
//! Only `qdsp` (blocks `158..250`, sectors `10112..16000`) and `apps` (blocks
//! `298..333`, sectors `19072..21312`) may EVER be erased or programmed. All
//! other partitions (`reserved`, `sbl`, `mibib`, `efs2*`, `tz`, `rpm`,
//! `tz_devcfg`, etc.) are unconditionally rejected in firmware.

use aarch32_cpu::asm::dsb;
use bg95_pac::a7::{qpic, Gcc, Qpic, QtmrF0, Tlmm};

/// QPIC EBI2ND (NANDC) physical base (`Qpic::ADDR + 0x30000` = `0x079B_0000`).
pub const EBI2ND_BASE: usize = Qpic::ADDR + 0x30000;

// QPIC Serial SPI-NAND (`dev_type = 3`) opcodes (`firehose.elf`).
const OP_FETCH_ID: u32 = 0x3800_000B;
const OP_WAIT_SPI_READY: u32 = 0x3800_000C;
const OP_RESET_NAND: u32 = 0x3800_000D;
const OP_GET_FEATURE: u32 = 0x3800_000E;
const OP_SET_FEATURE: u32 = 0xB800_000E;
const OP_PAGE_READ_RAW: u32 = 0x3800_0032;
const OP_PAGE_READ_ALL: u32 = 0x3800_0033;
const OP_PROGRAM_PAGE_ALL: u32 = 0x3800_0036;
const OP_BLOCK_ERASE: u32 = 0x3800_003A;

// Proven MDM9205 / BG95-M3 W25N512GW QPIC SPI-NAND 4-bit BCH register words.
const CFG0_INIT_SPI: u32 = 0x0054_0010;
const CFG1_INIT_SPI: u32 = 0x0874_76B1;
const ECC_CFG_INIT_SPI: u32 = 0x0200_0001;
const IO_MACRO_SPI_NAND: u32 = 0x0000_000D;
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
const CFG0_RW: u32 = 0x2254_08D0;
const CFG0_ERASE: u32 = 0x1254_0810;
const CFG0_RAW_1CW: u32 = 0x2254_0810;
const CFG1_ECC: u32 = 0x0828_7440;
const CFG1_RAW: u32 = 0x0829_7440;
const ECC_CFG_EN: u32 = 0x4204_0700;
const ECC_CFG_DIS: u32 = 0x4204_0701;
const ECC_BUF_CFG: u32 = 0x0000_0203; // 515 (516 - 1)

/// Geometry of the Quectel BG95-M3 Winbond `W25N512GW` 64 MiB SPI-NAND.
pub const PAGE_SIZE: usize = 2048;
pub const PAGES_PER_BLOCK: u32 = 64;
pub const TOTAL_BLOCKS: u32 = 512;
pub const TOTAL_SECTORS: u32 = TOTAL_BLOCKS * PAGES_PER_BLOCK;

/// User data bytes per 4-bit BCH codeword (`516 + 516 + 516 + 500 = 2048`).
const CW_DATA_LENS: [usize; 4] = [516, 516, 516, 500];

/// Hard firmware write/erase allowlist (MIBIB verified on BG95-M3).
pub const ALLOW_QDSP_START_BLOCK: u32 = 158;
pub const ALLOW_QDSP_BLOCKS: u32 = 92;
pub const ALLOW_APPS_START_BLOCK: u32 = 298;
pub const ALLOW_APPS_BLOCKS: u32 = 35;

pub const ALLOW_QDSP_START_SECTOR: u32 = ALLOW_QDSP_START_BLOCK * PAGES_PER_BLOCK;
pub const ALLOW_QDSP_SECTORS: u32 = ALLOW_QDSP_BLOCKS * PAGES_PER_BLOCK;
pub const ALLOW_APPS_START_SECTOR: u32 = ALLOW_APPS_START_BLOCK * PAGES_PER_BLOCK;
pub const ALLOW_APPS_SECTORS: u32 = ALLOW_APPS_BLOCKS * PAGES_PER_BLOCK;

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
fn qpic() -> &'static qpic::RegisterBlock {
    // SAFETY: QPIC (`0x0798_0000`) is identity-mapped Device memory on A7.
    unsafe { &*Qpic::PTR }
}

#[inline]
fn delay_us(us: u32) {
    let ticks = us.saturating_mul(192) / 10;
    let qtmr = unsafe { &*QtmrF0::PTR };
    let start = qtmr.cntpct_lo().read().bits();
    let mut guard = 0u32;
    while qtmr.cntpct_lo().read().bits().wrapping_sub(start) < ticks && guard < 1_000_000 {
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
        let tlmm = unsafe { &*Tlmm::PTR };
        tlmm.tlmm_ebi2_emmc_gpio_cfg()
            .write(|w| unsafe { w.bits(0x1C21_0841) });
        tlmm.tlmm_ebi2_emmc_gpio_cfg()
            .modify(|r, w| unsafe { w.bits(r.bits() & !1) });
        tlmm.gpio_cfg(39)
            .modify(|r, w| unsafe { w.bits((r.bits() & 0x7C3) | 0x0C) });
        tlmm.gpio_cfg(43)
            .modify(|r, w| unsafe { w.bits((r.bits() & 0x7C3) | 0x14) });
        tlmm.tlmm_sdc1_hdrv_pull_ctl()
            .write(|w| unsafe { w.bits(0x0000_021B) });
        dsb();
    }

    /// Enable GCC QPIC branch clocks and RCG muxes (matches `firehose.elf` `0x08c365b4`).
    fn enable_qpic_clocks() {
        let gcc = unsafe { &*Gcc::PTR };
        macro_rules! enable_branch {
            ($reg:ident) => {{
                gcc.$reg().modify(|r, w| unsafe { w.bits(r.bits() | 1) });
                dsb();
                for _ in 0..10_000u32 {
                    if gcc.$reg().read().clk_off().bit_is_clear() {
                        break;
                    }
                    delay_us(1);
                }
            }};
        }
        enable_branch!(gcc_qpic_cbcr);
        enable_branch!(gcc_qpic_ahb_cbcr);
        enable_branch!(gcc_qpic_system_cbcr);
        enable_branch!(gcc_qpic_io_macro_cbcr);

        // Select GPLL0 (src=1, 800 MHz) if locked, else leave CXO (src=0).
        let gpll0_on = (gcc.gcc_gpll0_mode().read().bits() & 0x4000_0000) != 0;
        if gpll0_on {
            // QPIC root: GPLL0 / 8 = 100 MHz (`div_sel = 0x0F`, `src = 1`).
            gcc.gcc_qpic_cfg_rcgr()
                .modify(|r, w| unsafe { w.bits((r.bits() & !0x71F) | (1 << 8) | 0x0F) });
            gcc.gcc_qpic_cmd_rcgr()
                .modify(|r, w| unsafe { w.bits(r.bits() | 1) });
            dsb();
            for _ in 0..1_000u32 {
                if gcc.gcc_qpic_cmd_rcgr().read().update().bit_is_clear() {
                    break;
                }
                delay_us(1);
            }

            // QPIC IO macro root: GPLL0 / 2.5 = 320 MHz (`div_sel = 0x04`, `src = 1`).
            gcc.gcc_qpic_io_macro_cfg_rcgr()
                .modify(|r, w| unsafe { w.bits((r.bits() & !0x71F) | (1 << 8) | 0x04) });
            gcc.gcc_qpic_io_macro_cmd_rcgr()
                .modify(|r, w| unsafe { w.bits(r.bits() | 1) });
            dsb();
            for _ in 0..1_000u32 {
                if gcc.gcc_qpic_io_macro_cmd_rcgr().read().update().bit_is_clear() {
                    break;
                }
                delay_us(1);
            }
        }
    }

    /// Issue a QPIC SPI-NAND `SET_FEATURE` or `GET_FEATURE` (`firehose.elf` `0x08c58008`).
    fn spi_feature(is_get: bool, reg: u32, write_val: u32) -> Result<u32, NandError> {
        let q = qpic();
        q.nand_addr0().write(|w| unsafe { w.bits(reg) });
        q.nand_addr1().write(|w| unsafe { w.bits(0) });
        if is_get {
            q.nand_flash_features().write(|w| unsafe { w.bits(0) });
            q.nand_flash_cmd().write(|w| unsafe { w.bits(OP_GET_FEATURE) });
        } else {
            q.nand_flash_features().write(|w| unsafe { w.bits(write_val) });
            q.nand_flash_cmd().write(|w| unsafe { w.bits(OP_SET_FEATURE) });
        }
        dsb();
        q.nandc_exec_cmd().write(|w| unsafe { w.bits(1) });
        dsb();
        Self::wait_done()?;

        q.nand_flash_status().write(|w| unsafe { w.bits(0x0F) });
        q.nand_flash_cmd().write(|w| unsafe { w.bits(OP_WAIT_SPI_READY) });
        dsb();
        q.nandc_exec_cmd().write(|w| unsafe { w.bits(1) });
        dsb();
        let st = Self::wait_done()?;
        let val = if is_get {
            q.nand_flash_features().read().bits()
        } else {
            0
        };
        q.nand_flash_read_status().write(|w| unsafe { w.bits(0) });
        q.nand_flash_status().write(|w| unsafe { w.bits(0x20) });
        if (st & 0x110) != 0 {
            return Err(NandError::EccOrOpErr);
        }
        Ok(val)
    }

    /// Ungate QPIC clocks, configure TLMM/SPI-NAND/PIO, reset the die, unlock features, and read JEDEC ID.
    pub fn init() -> Result<Self, NandError> {
        Self::configure_qpic_tlmm();
        Self::enable_qpic_clocks();

        let q = qpic();
        let boot_regs = QpicBootRegs {
            chip_select: q.nand_flash_chip_select().read().bits(),
            flash_status: q.nand_flash_status().read().bits(),
            dev0_cfg0: q.nand_dev0_cfg0().read().bits(),
            dev0_cfg1: q.nand_dev0_cfg1().read().bits(),
            dev0_ecc_cfg: q.nand_dev0_ecc_cfg().read().bits(),
            read_id: q.nand_flash_read_id().read().bits(),
            erased_cfg: q.qpic_nand_ctrl().read().bits(),
            ecc_buf_cfg: q.qpic_io_macro_cfg().read().bits(),
        };

        // Pure CPU PIO mode (`BAM_MODE_EN` = 0) + QPIC Serial SPI-NAND init.
        q.qpic_nand_ctrl().write(|w| unsafe { w.bits(0) });
        q.nand_flash_chip_select().write(|w| unsafe { w.bits(0) });
        q.spi_ctrl().write(|w| unsafe { w.bits(0) });
        q.spi_ctrl().write(|w| unsafe { w.bits(0x1DB6_C00D) });
        q.spi_ctrl().write(|w| unsafe { w.bits(0x0DB6_C00D) });
        q.spi_cfg0().write(|w| unsafe { w.bits(0x1080_D8D8) });
        q.spi_cfg1().write(|w| unsafe { w.bits(0xF00F_3000) });
        q.spi_cfg2().write(|w| unsafe { w.bits(0xF0FF_709F) });
        q.spi_cfg3().write(|w| unsafe { w.bits(0x3F31_0015) });
        q.spi_cfg4().write(|w| unsafe { w.bits(0x0406_1F0F) });
        q.qpic_io_macro_cfg().write(|w| unsafe { w.bits(IO_MACRO_SPI_NAND) });
        q.spi_cfg5().write(|w| unsafe { w.bits(0x0000_0010) });

        q.nand_dev0_cfg0().write(|w| unsafe { w.bits(CFG0_INIT_SPI) });
        q.nand_dev0_cfg1().write(|w| unsafe { w.bits(CFG1_INIT_SPI) });
        q.nand_dev0_ecc_cfg().write(|w| unsafe { w.bits(ECC_CFG_INIT_SPI) });
        q.nand_addr0().write(|w| unsafe { w.bits(0) });
        q.nand_addr1().write(|w| unsafe { w.bits(0) });
        dsb();

        // 1. RESET_NAND
        q.nand_flash_cmd().write(|w| unsafe { w.bits(OP_RESET_NAND) });
        q.nand_flash_status().write(|w| unsafe { w.bits(0x0F) });
        dsb();
        q.nandc_exec_cmd().write(|w| unsafe { w.bits(1) });
        dsb();
        Self::wait_done()?;

        // 2. FETCH_ID (JEDEC 0x0020BAEF Winbond W25N512GW 64 MiB)
        q.nand_flash_cmd().write(|w| unsafe { w.bits(OP_FETCH_ID) });
        q.nand_flash_status().write(|w| unsafe { w.bits(0x0F) });
        dsb();
        q.nandc_exec_cmd().write(|w| unsafe { w.bits(1) });
        dsb();
        Self::wait_done()?;
        let nand_id = q.nand_flash_read_id().read().bits();
        q.nand_flash_status().write(|w| unsafe { w.bits(0x0F) });

        // 3. Unlock SPI-NAND block protection & disable die-internal ECC (BUF=1).
        let _ = Self::spi_feature(false, 0xA0, 0x00)?;
        let _ = Self::spi_feature(true, 0xA0, 0)?;
        let _ = Self::spi_feature(false, 0xB0, 0x08)?;
        let _ = Self::spi_feature(true, 0xB0, 0)?;

        // 4. Load W25N512GW timing & quad command table.
        q.spi_quad_cfg().write(|w| unsafe { w.bits(W25N512GW_QUAD_CFG) });
        for (i, &wval) in W25N512GW_TIMING.iter().enumerate() {
            q.spi_timing(i).write(|w| unsafe { w.bits(wval) });
        }

        // 5. Configure 4-bit BCH ECC geometry.
        q.nand_dev0_cfg0().write(|w| unsafe { w.bits(CFG0_RW) });
        q.nand_dev0_cfg1().write(|w| unsafe { w.bits(CFG1_ECC) });
        q.nand_dev0_ecc_cfg().write(|w| unsafe { w.bits(ECC_CFG_EN) });
        q.ebi2_ecc_buf_cfg().write(|w| unsafe { w.bits(ECC_BUF_CFG) });
        dsb();

        let mut this = Self {
            boot_regs,
            nand_id,
            last_status: q.nand_flash_status().read().bits(),
        };
        this.resync_4cw_pipeline();
        Ok(this)
    }

    fn resync_4cw_pipeline(&mut self) {
        let q = qpic();
        q.nand_flash_chip_select().write(|w| unsafe { w.bits(0) });
        q.nand_dev0_cfg0().write(|w| unsafe { w.bits(CFG0_RW) });
        q.nand_dev0_cfg1().write(|w| unsafe { w.bits(CFG1_ECC) });
        q.nand_dev0_ecc_cfg().write(|w| unsafe { w.bits(ECC_CFG_EN) });
        q.ebi2_ecc_buf_cfg().write(|w| unsafe { w.bits(ECC_BUF_CFG) });
        q.nand_erased_cw_detect_cfg().write(|w| unsafe { w.bits(0x13) });
        q.nand_erased_cw_detect_cfg().write(|w| unsafe { w.bits(0x12) });
        q.nand_addr0().write(|w| unsafe { w.bits(0) });
        q.nand_addr1().write(|w| unsafe { w.bits(0) });
        dsb();
        for _ in 0..4u32 {
            q.nand_flash_cmd().write(|w| unsafe { w.bits(OP_PAGE_READ_ALL) });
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
        let q = qpic();
        for _ in 0..20_000u32 {
            let st = q.nand_flash_status().read().bits();
            if (st & 0x0F) == 0 {
                return Ok(st);
            }
            delay_us(1);
        }
        Err(NandError::Timeout)
    }

    fn exec_and_wait(&mut self) -> Result<u32, NandError> {
        let q = qpic();
        q.nand_flash_status()
            .modify(|r, w| unsafe { w.bits(r.bits() | 0x0F) });
        dsb();
        q.nandc_exec_cmd().write(|w| unsafe { w.bits(1) });
        dsb();
        let res = Self::wait_done();
        self.last_status = q.nand_flash_status().read().bits();
        res
    }

    /// Read one 2 KiB NAND sector (`0..32768`) with 4-bit BCH ECC.
    pub fn read_page_ecc(
        &mut self,
        page: u32,
        out: &mut [u8; PAGE_SIZE],
    ) -> Result<PageState, NandError> {
        if page >= TOTAL_SECTORS {
            return Err(NandError::OutOfRange);
        }

        let q = qpic();
        q.nand_flash_chip_select().write(|w| unsafe { w.bits(0) });
        q.nand_dev0_cfg0().write(|w| unsafe { w.bits(CFG0_RW) });
        q.nand_dev0_cfg1().write(|w| unsafe { w.bits(CFG1_ECC) });
        q.nand_dev0_ecc_cfg().write(|w| unsafe { w.bits(ECC_CFG_EN) });
        q.ebi2_ecc_buf_cfg().write(|w| unsafe { w.bits(ECC_BUF_CFG) });
        q.nand_erased_cw_detect_cfg().write(|w| unsafe { w.bits(0x13) });
        q.nand_erased_cw_detect_cfg().write(|w| unsafe { w.bits(0x12) });
        q.nand_addr0().write(|w| unsafe { w.bits(page << 16) });
        q.nand_addr1().write(|w| unsafe { w.bits(page >> 16) });
        dsb();

        let mut erased_cws = 0u32;
        let mut first_err: Option<NandError> = None;
        let mut dst_off = 0usize;
        let mut st0 = 0u32;

        for (cw, &cw_len) in CW_DATA_LENS.iter().enumerate() {
            let expected_cntr = (3 - cw) as u32;
            q.nand_flash_cmd().write(|w| unsafe { w.bits(OP_PAGE_READ_ALL) });
            let st = self.exec_and_wait()?;
            if cw == 0 {
                st0 = st;
            }
            let er_sts = q.nand_erased_cw_detect_status().read().bits();
            let _buf_sts = q.nandc_buffer_status().read().bits();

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

            let words = cw_len / 4;
            for w in 0..words {
                let v = q.nand_flash_buffer(w).read().bits().to_le_bytes();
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
    pub fn is_bad_block(&mut self, block: u32) -> Result<bool, NandError> {
        if block >= TOTAL_BLOCKS {
            return Err(NandError::OutOfRange);
        }
        let q = qpic();
        for page_in_blk in 0..2u32 {
            let page = block * PAGES_PER_BLOCK + page_in_blk;
            q.nand_flash_chip_select().write(|w| unsafe { w.bits(0) });
            q.nand_dev0_cfg0().write(|w| unsafe { w.bits(CFG0_RAW_1CW) });
            q.nand_dev0_cfg1().write(|w| unsafe { w.bits(CFG1_RAW) });
            q.nand_dev0_ecc_cfg().write(|w| unsafe { w.bits(ECC_CFG_DIS) });
            q.nand_erased_cw_detect_cfg().write(|w| unsafe { w.bits(0) });
            q.nand_addr0()
                .write(|w| unsafe { w.bits((page << 16) | (PAGE_SIZE as u32)) });
            q.nand_addr1().write(|w| unsafe { w.bits(page >> 16) });
            q.nand_flash_cmd().write(|w| unsafe { w.bits(OP_PAGE_READ_RAW) });
            let st = self.exec_and_wait()?;
            if (st & 0x110) != 0 {
                return Err(NandError::EccOrOpErr);
            }
            let bbm = (q.nand_flash_buffer(0).read().bits() & 0xFF) as u8;
            if bbm != 0xFF {
                self.resync_4cw_pipeline();
                return Ok(true);
            }
        }
        self.resync_4cw_pipeline();
        Ok(false)
    }

    /// Erase one 128 KiB block (`64` pages) within the hard `apps`/`qdsp` allowlist.
    pub fn erase_block(&mut self, block: u32) -> Result<(), NandError> {
        if block >= TOTAL_BLOCKS {
            return Err(NandError::OutOfRange);
        }
        if !is_allowlisted_block(block) {
            return Err(NandError::Forbidden);
        }

        let q = qpic();
        let first_page = block * PAGES_PER_BLOCK;
        q.nand_flash_chip_select().write(|w| unsafe { w.bits(0) });
        q.nand_dev0_cfg0().write(|w| unsafe { w.bits(CFG0_ERASE) });
        q.nand_dev0_cfg1().write(|w| unsafe { w.bits(CFG1_ECC) });
        q.nand_dev0_ecc_cfg().write(|w| unsafe { w.bits(ECC_CFG_EN) });
        q.nand_addr0().write(|w| unsafe { w.bits(first_page << 16) });
        q.nand_addr1().write(|w| unsafe { w.bits(first_page >> 16) });
        q.nand_flash_cmd().write(|w| unsafe { w.bits(OP_BLOCK_ERASE) });
        let st = self.exec_and_wait()?;

        q.nand_flash_read_status().write(|w| unsafe { w.bits(0) });
        q.nand_flash_status().write(|w| unsafe { w.bits(0x20) });
        self.resync_4cw_pipeline();

        if (st & 0x0006_0110) != 0 {
            return Err(NandError::EraseFail);
        }
        Ok(())
    }

    /// Program one 2 KiB NAND sector with 4-bit BCH ECC within the hard `apps`/`qdsp` allowlist.
    pub fn write_page_ecc(&mut self, page: u32, data: &[u8; PAGE_SIZE]) -> Result<(), NandError> {
        if page >= TOTAL_SECTORS {
            return Err(NandError::OutOfRange);
        }
        if !is_allowlisted_sector(page) {
            return Err(NandError::Forbidden);
        }

        let q = qpic();
        q.nand_flash_chip_select().write(|w| unsafe { w.bits(0) });
        q.ebi2_ecc_buf_cfg().write(|w| unsafe { w.bits(ECC_BUF_CFG) });
        q.nand_dev0_cfg0().write(|w| unsafe { w.bits(CFG0_RW) });
        q.nand_dev0_cfg1().write(|w| unsafe { w.bits(CFG1_ECC) });
        q.nand_dev0_ecc_cfg().write(|w| unsafe { w.bits(ECC_CFG_EN) });
        q.nand_addr0().write(|w| unsafe { w.bits(page << 16) });
        q.nand_addr1().write(|w| unsafe { w.bits(page >> 16) });
        dsb();

        let mut src_off = 0usize;
        let mut result: Result<(), NandError> = Ok(());

        for (cw, &cw_len) in CW_DATA_LENS.iter().enumerate() {
            let expected_cntr = (3 - cw) as u32;
            let words = cw_len / 4;
            for w in 0..words {
                let o = src_off + w * 4;
                let v = u32::from_le_bytes([data[o], data[o + 1], data[o + 2], data[o + 3]]);
                q.nand_flash_buffer(w).write(|reg| unsafe { reg.bits(v) });
            }
            // CW 3 has 500 user bytes (125 words) + 16 user-spare bytes (4 words of 0xFF).
            if cw == 3 {
                for w in 0..4usize {
                    q.nand_flash_buffer(125 + w)
                        .write(|reg| unsafe { reg.bits(0xFFFF_FFFF) });
                }
            }
            dsb();

            q.nand_flash_cmd()
                .write(|w| unsafe { w.bits(OP_PROGRAM_PAGE_ALL) });
            let st = self.exec_and_wait()?;
            let op_ok = (st & 0x110) == 0;
            let cntr = (st >> 12) & 0x0F;
            if !op_ok || cntr != expected_cntr || (cw == 3 && (st & 0x000A_0000) != 0) {
                result = Err(NandError::ProgramFail);
                break;
            }
            src_off += cw_len;
        }

        q.nand_flash_read_status().write(|w| unsafe { w.bits(0) });
        q.nand_flash_status().write(|w| unsafe { w.bits(0x20) });
        result
    }
}
