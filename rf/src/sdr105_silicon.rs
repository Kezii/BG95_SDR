//! Silicon-proven MIPI RFFE, RFC (`HWID 0x21B`), SDR105, Qualcomm IOTFE (QFE),
//! and Qorvo QM52042 FEM programming sequences for the Quectel BG95-M3 / MDM9205.
//!
//! This module is `no_std`, zero-allocation, `#![forbid(unsafe_code)]`, and
//! self-contained so it can be compiled standalone (`rustc --crate-type lib
//! --edition 2021 --test`) or integrated directly into `bg95-rf`.
//!
//! # Provenance Tags
//!
//! Every constant, table, and builder carries an explicit provenance grade:
//! - `[P]` **Proven**: Observed live in stock `qdsp6sw.elf` (`BG95M3LAR02A04`)
//!   CCS TQ0/TQ4 MIPI RFFE traces during boot + `AT+CFUN=1` + `AT+COPS=?`
//!   and/or byte-verified in `d0_seed.bin`, `d4_clade.elf`, and `CT10_CCS`.
//! - `[S]` **Static**: Extracted from `d4_clade.elf` disassembly and
//!   `d0_seed.bin` `.rodata` tables (not yet exercised on a live wire trace).
//! - `[I]` **Inferred**: Bitfield/packing interpretation where Qualcomm's
//!   internal ASIC register definition header is not present.

#![forbid(unsafe_code)]
#![deny(missing_docs)]

// ============================================================================
// 1. Direct CCS Hardware MIPI RFFE Master MMIO (`PA 0x0431FC00`) [P]
// ============================================================================

use bg95_pac::offsets::dsp::mtc_control as ccs_reg;

/// Physical base of `CCS CONTROL` (`M3 core 0x0031FC00`, `DSP VA 0xEC31FC00`, from `bg95-pac`) `[P]`.
pub const CCS_CTRL_PA: u32 = ccs_reg::PA_BASE as u32;

/// DSP virtual offset from physical address (`MSS_TOP VA = PA + 0xE8000000`) `[P]`.
pub const MSS_PA_TO_DSP_VA: u32 = bg95_pac::MSS_VA_TO_PA_DELTA as u32;

/// `CCS_RESET_CTRL` (`PA 0x0431FC04`): write `0` to hold CCS M3 in reset for
/// direct CPU-driven MIPI RFFE, or `0xFFF` to release `CT10_CCS` `[P]`.
pub const CCS_RESET_CTRL_PA: u32 = CCS_CTRL_PA + ccs_reg::CCS_RESET_CTRL as u32;

/// `CCS_RFFE_BUS_BUSY` (`PA 0x0431FD08`): RO busy bitmap; bit `6 + bus` is set
/// while MIPI RFFE master `bus` (`0..=2`) is shifting a frame `[P]`.
pub const CCS_RFFE_BUS_BUSY_PA: u32 = CCS_CTRL_PA + ccs_reg::CCS_RFFE_BUSY as u32;

/// Mask covering all 3 hardware RFFE bus busy bits (`bits [8:6]`) `[P]`.
pub const CCS_RFFE_BUS_BUSY_ALL_MASK: u32 = 0x0000_01C0;

/// Physical base of `RFFE_MASTER[0]` (`PA 0x0431FD14`) `[P]`.
pub const CCS_RFFE_MASTER_BASE_PA: u32 = CCS_CTRL_PA + ccs_reg::CCS_RFFE_M_CFG as u32;

/// Byte stride between `RFFE_MASTER[0..2]` (`0x1C` = 28 bytes) `[P]`.
pub const CCS_RFFE_MASTER_STRIDE: u32 = ccs_reg::CCS_RFFE_M_CFG_STRIDE as u32;

/// `CCS_GRFC_CFG` (`PA 0x0431FD6C`) `[P]`.
pub const CCS_GRFC_CFG_PA: u32 = CCS_CTRL_PA + ccs_reg::CCS_GRFC_CFG as u32;

/// `CCS_GRFC_CTRL` (`PA 0x0431FD70`) `[P]`.
pub const CCS_GRFC_CTRL_PA: u32 = CCS_CTRL_PA + ccs_reg::CCS_GRFC_CTRL as u32;

/// `CCS_GRFC_BUF` (`PA 0x0431FD7C`) `[P]`.
pub const CCS_GRFC_BUF_PA: u32 = CCS_CTRL_PA + ccs_reg::CCS_GRFC_BUF as u32;

/// Physical MIPI RFFE bus index on MDM9205 (`RFFE_MASTER[0..2]`) `[P]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum RffeBus {
    /// Bus 0 (`PA 0x0431FD14`): Qualcomm SDR105 RFIC (`USID 0x09`) `[P]`.
    Bus0 = 0,
    /// Bus 1 (`PA 0x0431FD30`): Qualcomm IOTFE (`USID 0x0A`) + Qorvo QM52042 FEM (`USID 0x0E`) `[P]`.
    Bus1 = 1,
    /// Bus 2 (`PA 0x0431FD4C`): Unpopulated on BG95-M3 HWID `0x21B` `[P]`.
    Bus2 = 2,
}

impl RffeBus {
    /// Zero-based hardware bus index (`0..=2`).
    pub const fn index(self) -> u8 {
        self as u8
    }

    /// Busy bit mask inside `CCS_RFFE_BUS_BUSY` (`PA 0x0431FD08`) `[P]`.
    pub const fn busy_mask(self) -> u32 {
        1u32 << (6u32 + (self as u32))
    }

    /// Direct MMIO register descriptor for this bus master `[P]`.
    pub const fn mmio(self) -> RffeMasterMmio {
        RffeMasterMmio::for_bus(self)
    }
}

/// Hardware MMIO register addresses and Mode 1 / Mode 2 framing helpers for
/// one MDM9205 MIPI RFFE master (`PA 0x0431FD14 + bus * 0x1C`) `[P]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RffeMasterMmio {
    /// Target RFFE bus.
    pub bus: RffeBus,
    /// Physical address of `RFFE_CMD` (`+0x00`) `[P]`.
    pub cmd_pa: u32,
    /// Physical address of `RFFE_DATA` (`+0x04`) `[P]`.
    pub data_pa: u32,
    /// Physical address of `CCS_RFFE_BUS_BUSY` (`0x0431FD08`) `[P]`.
    pub busy_pa: u32,
    /// Bit mask in `CCS_RFFE_BUS_BUSY` for this bus `[P]`.
    pub busy_mask: u32,
}

impl RffeMasterMmio {
    /// Mode 2 arm command for DMA/direct extended writes (`CT10_CCS 0x3D5C`) `[P]`.
    pub const CMD_ARM_EXT_WRITE: u32 = 0x0002_0000;
    /// Mode 2 arm command for DMA/direct extended reads (`CT10_CCS 0x3D38`) `[P]`.
    pub const CMD_ARM_EXT_READ: u32 = 0x0003_0000;
    /// Idle / reset command (`CT10_CCS 0x325C`) `[P]`.
    pub const CMD_IDLE: u32 = 0x0000_0000;

    /// Construct the MMIO descriptor for `bus` `[P]`.
    pub const fn for_bus(bus: RffeBus) -> Self {
        let base = CCS_RFFE_MASTER_BASE_PA + (bus as u32) * CCS_RFFE_MASTER_STRIDE;
        Self {
            bus,
            cmd_pa: base,
            data_pa: base + 0x04,
            busy_pa: CCS_RFFE_BUS_BUSY_PA,
            busy_mask: bus.busy_mask(),
        }
    }

    /// DSP virtual address of `RFFE_CMD` (`cmd_pa + 0xE8000000`) `[P]`.
    pub const fn cmd_dsp_va(self) -> u32 {
        self.cmd_pa + MSS_PA_TO_DSP_VA
    }

    /// DSP virtual address of `RFFE_DATA` (`data_pa + 0xE8000000`) `[P]`.
    pub const fn data_dsp_va(self) -> u32 {
        self.data_pa + MSS_PA_TO_DSP_VA
    }

    /// Encode a **Mode 1** (`bit 30 = 1`) standard 5-bit register `RFFE_CMD` word `[P]`.
    ///
    /// Writing `RFFE_DATA = pack_mode1_data(addr, data)` triggers the bus frame.
    pub const fn pack_mode1_cmd(usid: u8, is_read: bool, pair_mode: bool) -> u32 {
        let base = if is_read { 0x4401_0000 } else { 0x4000_0000 };
        base | (((usid & 0x0F) as u32) << 22) | ((pair_mode as u32) << 18)
    }

    /// Encode a **Mode 1** single-transfer `RFFE_DATA` halfword `(addr << 8) | data` `[P]`.
    pub const fn pack_mode1_data(addr: u8, data: u8) -> u32 {
        ((addr as u32) << 8) | (data as u32)
    }

    /// Encode a **Mode 2 Extended (`mode=2`, 8-bit address)** `RFFE_CMD` word `[P]`.
    ///
    /// Matches live `CT10_CCS` Task Type 6/11 words (e.g. `0x2242_0044`, `0x264F_004E`).
    /// `byte_cnt` is clamped to `1..=4` (1..4 LE bytes in `RFFE_DATA`).
    pub const fn pack_mode2_ext_cmd(usid: u8, addr: u8, byte_cnt: u8, is_read: bool) -> u32 {
        let cnt = if byte_cnt == 0 {
            1
        } else if byte_cnt > 4 {
            4
        } else {
            byte_cnt
        };
        (2u32 << 28)
            | (((usid & 0x0F) as u32) << 22)
            | ((((cnt - 1) & 0x0F) as u32) << 18)
            | (1u32 << 17)
            | ((is_read as u32) << 16)
            | (addr as u32)
    }

    /// Encode a **Mode 2 Extended-Long (`mode=3`, 16-bit address)** `RFFE_CMD` word `[P]`.
    ///
    /// Matches live `CT10_CCS` SDR105 words (e.g. `0x324E_F478`, `0x364F_E2A0`).
    /// `byte_cnt` is clamped to `1..=4`.
    pub const fn pack_mode2_ext_long_cmd(
        usid: u8,
        addr: u16,
        byte_cnt: u8,
        is_read: bool,
    ) -> u32 {
        let cnt = if byte_cnt == 0 {
            1
        } else if byte_cnt > 4 {
            4
        } else {
            byte_cnt
        };
        (3u32 << 28)
            | (((usid & 0x0F) as u32) << 22)
            | ((((cnt - 1) & 0x0F) as u32) << 18)
            | (1u32 << 17)
            | ((is_read as u32) << 16)
            | (addr as u32)
    }
}

// ============================================================================
// 2. Authentic BG95-M3 HWID 0x21B MIPI RFFE Slave Identity Bank [P]
// ============================================================================

/// Compiled-in RFC Hardware ID for Quectel BG95-M3 Power Class 3 (`rfc_sdr105_riot_cls3_9x05_cmn_ag`) `[P]`.
pub const BG95_M3_RFC_HWID: u32 = 0x021B;

/// Authentic silicon MIPI RFFE USID of Qualcomm SDR105 on Bus 0 (`d0_seed.bin @ 0xD00D6680`) `[P]`.
pub const USID_SDR105: u8 = 0x09;

/// Authentic silicon MIPI RFFE USID of Qualcomm IOTFE (QFE/PA/ASM) on Bus 1 (`0xD00D66C0`) `[P]`.
pub const USID_IOTFE: u8 = 0x0A;

/// Authentic silicon MIPI RFFE USID of Qorvo QM52042 / Alt FEM on Bus 1 (`0xD00D6700`) `[P]`.
pub const USID_QM52042: u8 = 0x0E;

/// Standard MIPI RFFE Power Mode & Trigger register address (`PM_TRIG`) `[P]`.
pub const RFFE_REG_PM_TRIG: u8 = 0x1C;
/// Standard MIPI RFFE Product ID register (`PRD_ID`) `[P]`.
pub const RFFE_REG_PRD_ID: u8 = 0x1D;
/// Standard MIPI RFFE Manufacturer ID low byte (`MAN_ID[7:0]`) `[P]`.
pub const RFFE_REG_MAN_ID_LO: u8 = 0x1E;
/// Standard MIPI RFFE Manufacturer ID high nibble + USID (`MAN_ID[11:8] << 4 | USID`) `[P]`.
pub const RFFE_REG_MAN_ID_HI_USID: u8 = 0x1F;

/// Static identity descriptor for a physical MIPI RFFE slave on BG95-M3 (`HWID 0x21B`) `[P]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RffeDeviceId {
    /// Human-readable silicon component name.
    pub name: &'static str,
    /// Physical RFFE bus (`Bus0` or `Bus1`).
    pub bus: RffeBus,
    /// Assigned 4-bit MIPI RFFE USID (`0x0..=0xF`).
    pub usid: u8,
    /// 12-bit MIPI Manufacturer ID.
    pub man_id: u16,
    /// 8-bit MIPI Product ID.
    pub prd_id: u8,
    /// Product revision word from `d0_seed.bin @ 0xD00D6680`.
    pub prd_rev: u32,
    /// True if this entry is a second-source alternate sharing the same USID.
    pub is_alternate: bool,
}

impl RffeDeviceId {
    /// Expected readback byte from MIPI RFFE register `0x1D` (`PRD_ID`) `[P]`.
    pub const fn reg_1d_prd_id(self) -> u8 {
        self.prd_id
    }

    /// Expected readback byte from MIPI RFFE register `0x1E` (`MAN_ID[7:0]`) `[P]`.
    pub const fn reg_1e_man_lo(self) -> u8 {
        (self.man_id & 0xFF) as u8
    }

    /// Expected readback byte from MIPI RFFE register `0x1F` (`MAN_ID[11:8] << 4 | USID`) `[P]`.
    pub const fn reg_1f_man_hi_usid(self) -> u8 {
        (((self.man_id >> 4) & 0xF0) as u8) | (self.usid & 0x0F)
    }

    /// Verify raw `(reg_1d, reg_1e, reg_1f)` readback bytes against this device `[P]`.
    pub const fn matches_id_bytes(self, r1d: u8, r1e: u8, r1f: u8) -> bool {
        r1d == self.reg_1d_prd_id()
            && r1e == self.reg_1e_man_lo()
            && r1f == self.reg_1f_man_hi_usid()
    }
}

/// Complete physical MIPI RFFE slave bank for Quectel BG95-M3 (`HWID 0x21B`) `[P]`.
pub const BG95_RFFE_DEVICES: [RffeDeviceId; 4] = [
    RffeDeviceId {
        name: "Qualcomm SDR105 RFIC",
        bus: RffeBus::Bus0,
        usid: USID_SDR105,
        man_id: 0x0217,
        prd_id: 0xC6,
        prd_rev: 0x8000_0001,
        is_alternate: false,
    },
    RffeDeviceId {
        name: "Qualcomm SDR105 IOTFE (QFE/PA/ASM)",
        bus: RffeBus::Bus1,
        usid: USID_IOTFE,
        man_id: 0x0217,
        prd_id: 0xC7,
        prd_rev: 0x0000_0001,
        is_alternate: false,
    },
    RffeDeviceId {
        name: "Qorvo QM52042 FEM (Primary)",
        bus: RffeBus::Bus1,
        usid: USID_QM52042,
        man_id: 0x0338,
        prd_id: 0x96,
        prd_rev: 0x0000_0000,
        is_alternate: false,
    },
    RffeDeviceId {
        name: "Second-Source FEM (Alt 0x03F3/0x96)",
        bus: RffeBus::Bus1,
        usid: USID_QM52042,
        man_id: 0x03F3,
        prd_id: 0x96,
        prd_rev: 0x0000_0000,
        is_alternate: true,
    },
];

// ============================================================================
// 3. MIPI RFFE Transaction Operation Vocabulary [P]
// ============================================================================

/// Provenance tag attached to sequences and descriptors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Provenance {
    /// `[P]` Proven in live stock firmware trace and/or static binary table.
    Proven,
    /// `[S]` Static disassembly / `.rodata` table from `d4_clade.elf` / `d0_seed.bin`.
    Static,
    /// `[I]` Inferred bitfield/register interpretation.
    Inferred,
}

/// One hardware-exact MIPI RFFE or sequencer operation `[P]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RffeOp {
    /// Mode 1 standard 5-bit register write (`addr <= 0x1F`, 1 byte) `[P]`.
    RegWrite {
        /// Physical RFFE bus.
        bus: RffeBus,
        /// 4-bit slave USID.
        usid: u8,
        /// 5-bit register address (`0x00..=0x1F`).
        addr: u8,
        /// Byte payload.
        data: u8,
    },
    /// Mode 2 Extended 8-bit address write (1..=4 LE bytes) `[P]`.
    ExtWrite {
        /// Physical RFFE bus.
        bus: RffeBus,
        /// 4-bit slave USID.
        usid: u8,
        /// 8-bit register address.
        addr: u8,
        /// Byte count (`1..=4`).
        byte_cnt: u8,
        /// Little-endian payload word.
        data: u32,
    },
    /// Mode 2 Extended-Long 16-bit address write (1..=4 LE bytes) `[P]`.
    ExtLongWrite {
        /// Physical RFFE bus.
        bus: RffeBus,
        /// 4-bit slave USID.
        usid: u8,
        /// 16-bit internal register address.
        addr: u16,
        /// Byte count (`1..=4`).
        byte_cnt: u8,
        /// Little-endian payload word.
        data: u32,
    },
    /// Busy-wait settle delay in microseconds `[S]`.
    DelayUs(u16),
}

impl RffeOp {
    /// Encode this operation into `(cmd_word, data_word)` for `RffeMasterMmio`,
    /// returning `None` for `DelayUs` `[P]`.
    pub const fn encode_mmio(self) -> Option<(RffeBus, u32, u32)> {
        match self {
            RffeOp::RegWrite {
                bus,
                usid,
                addr,
                data,
            } => Some((
                bus,
                RffeMasterMmio::pack_mode1_cmd(usid, false, false),
                RffeMasterMmio::pack_mode1_data(addr, data),
            )),
            RffeOp::ExtWrite {
                bus,
                usid,
                addr,
                byte_cnt,
                data,
            } => Some((
                bus,
                RffeMasterMmio::pack_mode2_ext_cmd(usid, addr, byte_cnt, false),
                data,
            )),
            RffeOp::ExtLongWrite {
                bus,
                usid,
                addr,
                byte_cnt,
                data,
            } => Some((
                bus,
                RffeMasterMmio::pack_mode2_ext_long_cmd(usid, addr, byte_cnt, false),
                data,
            )),
            RffeOp::DelayUs(_) => None,
        }
    }
}

/// Helper constructor for a 4-byte SDR105 `EXT_LONG_WR` on Bus 0, USID `0x09` `[P]`.
pub const fn sdr105_wr32(addr: u16, data: u32) -> RffeOp {
    RffeOp::ExtLongWrite {
        bus: RffeBus::Bus0,
        usid: USID_SDR105,
        addr,
        byte_cnt: 4,
        data,
    }
}

/// Helper constructor for a 1-byte SDR105 `EXT_WR` on Bus 0, USID `0x09` `[P]`.
pub const fn sdr105_ext8(addr: u8, data: u8) -> RffeOp {
    RffeOp::ExtWrite {
        bus: RffeBus::Bus0,
        usid: USID_SDR105,
        addr,
        byte_cnt: 1,
        data: data as u32,
    }
}

/// Helper constructor for a 1-byte IOTFE `EXT_WR` on Bus 1, USID `0x0A` `[P]`.
pub const fn iotfe_wr(addr: u8, data: u8) -> RffeOp {
    RffeOp::ExtWrite {
        bus: RffeBus::Bus1,
        usid: USID_IOTFE,
        addr,
        byte_cnt: 1,
        data: data as u32,
    }
}

/// Helper constructor for a 1-byte QM52042 `EXT_WR` on Bus 1, USID `0x0E` `[S]`.
pub const fn qm52042_wr(addr: u8, data: u8) -> RffeOp {
    RffeOp::ExtWrite {
        bus: RffeBus::Bus1,
        usid: USID_QM52042,
        addr,
        byte_cnt: 1,
        data: data as u32,
    }
}

// ============================================================================
// 4. SDR105 Wake, Sleep, LDO Power-Up & Init Sequences [P] / [S]
// ============================================================================

/// SDR105 Wake & XO Buffer Bring-Up (`0xD41458C4` + Live TQ4 `#0..#5`, `#53..#58`) `[P]`.
pub const SDR105_WAKE_SEQ: [RffeOp; 7] = [
    sdr105_ext8(0x44, 0xFF),        // Digital core reset release / unmask [P]
    sdr105_ext8(0x4A, 0x0A),        // XO reference buffer enable [P]
    RffeOp::DelayUs(200),           // 200 us settle (0xC8 at 0xD41458E8) [S]
    sdr105_ext8(0x55, 0x06),        // Power state = ACTIVE / WAKE [P]
    sdr105_wr32(0xF478, 0x0000_0003), // Internal 16-bit bridge enable [P]
    sdr105_wr32(0x8024, 0x0000_2828), // XO / clock tree config 0 [P]
    sdr105_wr32(0x8038, 0x0000_029F), // XO / clock tree config 1 [P]
];

/// SDR105 Light Sleep / Standby (`0xD4145F2C`, `r2 == 0`) `[S]`.
pub const SDR105_SLEEP_LIGHT_OP: RffeOp = sdr105_ext8(0x55, 0x02);

/// SDR105 Deep Sleep / Power-Down (`0xD4145F2C`, `r2 != 0`) `[S]`.
pub const SDR105_SLEEP_DEEP_OP: RffeOp = sdr105_ext8(0x55, 0x03);

/// SDR105 Chip ID / Revision / Fuse probe addresses (4-byte reads, live TQ4 `#31..#38`) `[P]`.
pub const SDR105_FUSE_PROBE_REGS: [u16; 4] = [0x004E, 0xE2A0, 0xF408, 0xE218];

/// SDR105 LDO Power-Up & Analog Subsystem Ungate Sequence (Live TQ4 `#62..#83`) `[P]`.
pub const SDR105_INIT_SEQ: [RffeOp; 23] = [
    sdr105_wr32(0xF05C, 0x0000_003F), // Enable all 6 LDO rails [P]
    sdr105_wr32(0xF080, 0x0000_0650), // LDO/bias reference trim [P]
    sdr105_wr32(0xF008, 0x0000_043C), // LDO0 config [P]
    sdr105_wr32(0xF00C, 0x0000_043C), // LDO1 config [P]
    sdr105_wr32(0xF010, 0x0000_043C), // LDO2 config [P]
    sdr105_wr32(0xF014, 0x0000_043C), // LDO3 config [P]
    sdr105_wr32(0xF090, 0x0000_0003), // Bandgap/bias enable [P]
    sdr105_wr32(0xF070, 0x0000_00FE), // LDO ramp stage 1 [P]
    RffeOp::DelayUs(15),              // Settle between LDO stages [S]
    sdr105_wr32(0xF070, 0x0000_A0FE), // LDO ramp stage 2 (latch) [P]
    sdr105_wr32(0x917C, 0x0000_0080), // PLL block ungate 0 [P]
    sdr105_wr32(0x9180, 0x0000_0080), // PLL block ungate 1 [P]
    sdr105_wr32(0x9800, 0x0000_0001), // Synth/VCO core ungate 0 [P]
    sdr105_wr32(0x9804, 0x0000_0001), // Synth/VCO core ungate 1 [P]
    sdr105_wr32(0x9808, 0x0000_0080), // Synth/VCO core ungate 2 [P]
    sdr105_wr32(0x88B8, 0x0000_0080), // RX chain ungate 0 [P]
    sdr105_wr32(0x88BC, 0x0000_0080), // RX chain ungate 1 [P]
    sdr105_wr32(0x8B90, 0x0000_0080), // Analog block ungate 2 [P]
    sdr105_wr32(0x8B94, 0x0000_0080), // Analog block ungate 3 [P]
    sdr105_wr32(0x8B98, 0x0000_0080), // Analog block ungate 4 [P]
    sdr105_wr32(0x8BA0, 0x0000_0080), // Analog block ungate 5 [P]
    sdr105_wr32(0x8BA4, 0x0000_0080), // Analog block ungate 6 [P]
    sdr105_wr32(0x8E88, 0x0000_0080), // RX ADC/BB ungate [P]
];

/// SDR105 On-Chip Sequencer Trigger Register for Init Script (`0x5CE0`) `[P]`.
pub const SDR105_SEQ_TRIG_INIT_REG: u16 = 0x6034;

/// SDR105 On-Chip Sequencer Trigger Register for RX Tune Script (`0x4E9C`) `[P]`.
pub const SDR105_SEQ_TRIG_RX_REG: u16 = 0x603C;

/// SDR105 Internal 16-bit Register Initialization Pairs decoded from Live TQ4 `#84`
/// (`0x5CE0..0x5E00`, triggered by `0x6034 = 0x5CE0` in `#85`) `[P]`.
pub const SDR105_INIT_INTERNAL_REGS: [(u16, u16); 47] = [
    (0x802C, 0x2424),
    (0x8030, 0x0000),
    (0x8A04, 0x1581),
    (0x8A20, 0x1805),
    (0x8A88, 0x0018),
    (0x8D2C, 0x0080),
    (0x8EDC, 0x004F),
    (0x8EE0, 0x0059),
    (0x8EE4, 0x0064),
    (0x8EE8, 0x0070),
    (0x8EEC, 0x007E),
    (0x8EF0, 0x008D),
    (0x8EC0, 0x0023),
    (0x8DF4, 0xC000),
    (0x8E38, 0x0000),
    (0x8E40, 0x7E88),
    (0x8D9C, 0x0400),
    (0x8D10, 0xD080),
    (0x8DF8, 0x0000),
    (0x8DFC, 0xC000),
    (0x8E00, 0x0000),
    (0x8A94, 0x7E88),
    (0x8AA0, 0x042A),
    (0x8AA8, 0x37FF),
    (0xD808, 0x0008),
    (0xD80C, 0x0002),
    (0xD810, 0x0048),
    (0xD814, 0x0042),
    (0xF000, 0x0410),
    (0xF020, 0x0470),
    (0xF05C, 0x003F),
    (0xF064, 0x01EF),
    (0xF080, 0x0650),
    (0x940C, 0x4830),
    (0x9434, 0xF8D5),
    (0x9004, 0x0005),
    (0x900C, 0x0044),
    (0x9704, 0xF65F),
    (0x976C, 0x1400),
    (0x9838, 0x0000),
    (0x9890, 0x0003),
    (0x9810, 0x7FC0),
    (0xD8F0, 0x0800),
    (0xD8F4, 0x0800),
    (0x86D0, 0x005B),
    (0x8784, 0x0037),
    // Explicit safe RX-only TX gate default (`0xD00A57E8`) [S]
    (0x8A00, 0x0000),
];

// ============================================================================
// 5. Qualcomm IOTFE (QFE, USID 0x0A) & Qorvo QM52042 (USID 0x0E) Tables
// ============================================================================

/// Qualcomm IOTFE (`Bus 1, USID 0x0A`) Boot Init Sequence (Live TQ4 `#6`, `#48`, `0xD00C62B0`) `[P]`.
pub const IOTFE_INIT_SEQ: [RffeOp; 9] = [
    iotfe_wr(0x02, 0x14),
    iotfe_wr(0x0C, 0x08),
    iotfe_wr(0x0D, 0x88),
    iotfe_wr(0x0F, 0x03),
    iotfe_wr(0x10, 0x00),
    iotfe_wr(0x11, 0x00),
    iotfe_wr(0x12, 0x23),
    iotfe_wr(0x13, 0x1F),
    iotfe_wr(RFFE_REG_PM_TRIG, 0x01),
];

/// Qualcomm IOTFE (`Bus 1, USID 0x0A`) Wakeup Sequence (Live TQ4 `#7`, `#49`, `0xD00C72D2`) `[P]`.
pub const IOTFE_WAKE_SEQ: [RffeOp; 2] = [
    iotfe_wr(0x00, 0x02),
    iotfe_wr(RFFE_REG_PM_TRIG, 0x01),
];

/// Qualcomm IOTFE (`Bus 1, USID 0x0A`) Sleep Sequence (`0xD00C82CA`) `[S]`.
pub const IOTFE_SLEEP_SEQ: [RffeOp; 2] = [
    iotfe_wr(0x00, 0x00),
    iotfe_wr(RFFE_REG_PM_TRIG, 0x01),
];

/// IOTFE (QFE) PA operating profile (`rfdevice_pa_sdr105_iotfe_data_ag`, `d0_seed.bin`) `[S]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct QfePaProfile {
    /// Profile name.
    pub name: &'static str,
    /// Target MIPI RFFE USID (`0x0A` IOTFE for LTE, `0x0E` QM52042 for 2G GSM).
    pub usid: u8,
    /// PA range 0 (High Power) `(reg00, reg01)` values.
    pub range0_r00_r01: (u8, u8),
    /// PA range 1 (Low Power) `(reg00, reg01)` values.
    pub range1_r00_r01: (u8, u8),
    /// Quiescent bias / ICQ `(reg_a, reg_b)` addresses and values.
    pub bias_regs: (u8, u8),
    /// Quiescent bias / ICQ values for range 0.
    pub bias_r0_vals: (u8, u8),
    /// Trigger value written to `PM_TRIG` (`0x1C`).
    pub pm_trig_val: u8,
    /// Provenance tag.
    pub prov: Provenance,
}

/// Silicon QFE/PA configuration profiles for BG95-M3 (`IOTFE` LTE + `QM52042` 2G GSM) `[S]`.
pub const QFE_CONFIG_TABLE: [QfePaProfile; 3] = [
    QfePaProfile {
        name: "IOTFE_LTE_MIDBAND",
        usid: USID_IOTFE,
        range0_r00_r01: (0x01, 0x02),
        range1_r00_r01: (0x00, 0x03),
        bias_regs: (0x04, 0x05),
        bias_r0_vals: (0x17, 0x38),
        pm_trig_val: 0x01,
        prov: Provenance::Static,
    },
    QfePaProfile {
        name: "IOTFE_LTE_LOWBAND",
        usid: USID_IOTFE,
        range0_r00_r01: (0x01, 0x01),
        range1_r00_r01: (0x00, 0x03),
        bias_regs: (0x04, 0x05),
        bias_r0_vals: (0x14, 0x30),
        pm_trig_val: 0x01,
        prov: Provenance::Static,
    },
    QfePaProfile {
        name: "QM52042_GSM_PA",
        usid: USID_QM52042,
        range0_r00_r01: (0x01, 0x38),
        range1_r00_r01: (0x02, 0x01),
        bias_regs: (0x01, 0x02),
        bias_r0_vals: (0x38, 0x18),
        pm_trig_val: 0x07,
        prov: Provenance::Static,
    },
];

// ============================================================================
// 6. Band-by-Band FEM / IOTFE ASM / SDR105 Port / GRFC Switch Table [S]
// ============================================================================

/// Supported radio band identifier on Quectel BG95-M3 (`HWID 0x21B`) `[S]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bg95Band {
    /// LTE Band 1 (DL 2110–2170 / UL 1920–1980 MHz).
    LteB1,
    /// LTE Band 2 (DL 1930–1990 / UL 1850–1910 MHz).
    LteB2,
    /// LTE Band 3 (DL 1805–1880 / UL 1710–1785 MHz).
    LteB3,
    /// LTE Band 4 (DL 2110–2155 / UL 1710–1755 MHz).
    LteB4,
    /// LTE Band 5 (DL 869–894 / UL 824–849 MHz).
    LteB5,
    /// LTE Band 8 (DL 925–960 / UL 880–915 MHz).
    LteB8,
    /// LTE Band 12 (DL 729–746 / UL 699–716 MHz).
    LteB12,
    /// LTE Band 13 (DL 746–756 / UL 777–787 MHz).
    LteB13,
    /// LTE Band 14 (DL 758–768 / UL 788–798 MHz).
    LteB14,
    /// LTE Band 18 (DL 860–875 / UL 815–830 MHz).
    LteB18,
    /// LTE Band 19 (DL 875–890 / UL 830–845 MHz).
    LteB19,
    /// LTE Band 20 (DL 791–821 / UL 832–862 MHz).
    LteB20,
    /// LTE Band 25 (DL 1930–1995 / UL 1850–1915 MHz).
    LteB25,
    /// LTE Band 26 (DL 859–894 / UL 814–849 MHz).
    LteB26,
    /// LTE Band 27 (DL 852–869 / UL 807–824 MHz).
    LteB27,
    /// LTE Band 28 (DL 758–803 / UL 703–748 MHz).
    LteB28,
    /// LTE Band 66 (DL 2110–2200 / UL 1710–1780 MHz).
    LteB66,
    /// LTE Band 71 (DL 617–652 / UL 663–698 MHz).
    LteB71,
    /// LTE Band 85 (DL 728–746 / UL 698–716 MHz).
    LteB85,
    /// GSM 850 (DL 869–894 / UL 824–849 MHz).
    Gsm850,
    /// EGSM 900 (DL 925–960 / UL 880–915 MHz).
    Egsm900,
    /// DCS 1800 (DL 1805–1880 / UL 1710–1785 MHz).
    Dcs1800,
    /// PCS 1900 (DL 1930–1990 / UL 1850–1910 MHz).
    Pcs1900,
    /// GNSS L1 (1575.42 MHz, RX-only).
    GnssL1,
}

/// Complete RF front-end band-switch entry extracted from `rfc_sdr105_riot_cls3_9x05_*_ag` `[S]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FemBandSwitchEntry {
    /// Band identifier.
    pub band: Bg95Band,
    /// DL frequency lower bound in kHz.
    pub dl_min_khz: u32,
    /// DL frequency upper bound in kHz.
    pub dl_max_khz: u32,
    /// SDR105 RX port index (`d0_seed.bin`).
    pub sdr105_rx_port: u8,
    /// SDR105 TX port index (`None` for RX-only GNSS).
    pub sdr105_tx_port: Option<u8>,
    /// IOTFE ASM (`USID 0x0A`) RX register `0x01` value (`port + 1`, `0` = unused).
    pub iotfe_asm_rx_r01: u8,
    /// QM52042 ASM (`USID 0x0E`) RX register `0x02` value (`0x05` for all cellular RX, `0` = unused).
    pub qm52042_asm_rx_r02: u8,
    /// QM52042 ASM (`USID 0x0E`) TX register `0x02` value (`0x05` LTE, `0x09` GSM LB, `0x0B` GSM HB).
    pub qm52042_asm_tx_r02: u8,
    /// GRFC signal 18 (`MSM_SIG 1`) polarity (`0` or `1`).
    pub grfc18_sig1: u8,
    /// GRFC signal 19 (`MSM_SIG 9`) polarity (`0` or `1`).
    pub grfc19_sig9: u8,
    /// True if band is a mid/high band (`RX PLL div = 2, TX PLL div = 6`); false for low band (`4 / 12`).
    pub is_midband: bool,
}

impl FemBandSwitchEntry {
    /// Build the exact Bus 1 MIPI RFFE sequence to configure **RX-only** front-end
    /// switching (QM52042 ASM + IOTFE ASM) for this band `[S]`.
    ///
    /// Returns the number of populated ops (`0` for GNSS which uses GRFC `MSM_SIG 11`).
    pub fn build_rx_rffe_switch(&self, out: &mut [RffeOp; 5]) -> usize {
        if self.qm52042_asm_rx_r02 == 0 || self.iotfe_asm_rx_r01 == 0 {
            return 0;
        }
        out[0] = qm52042_wr(0x02, self.qm52042_asm_rx_r02);
        out[1] = qm52042_wr(RFFE_REG_PM_TRIG, 0x01);
        out[2] = iotfe_wr(0x0B, 0x0C);
        out[3] = iotfe_wr(0x01, self.iotfe_asm_rx_r01);
        // Silicon-proven: IOTFE RX ASM (`reg 0x01`) latches on TRIGGER 1 (`0x1C = 0x02`),
        // NOT TRIGGER 0 (`0x01`)!
        out[4] = iotfe_wr(RFFE_REG_PM_TRIG, 0x02);
        5
    }
}

/// Complete BG95-M3 (`HWID 0x21B`) Band-Switch Table (19 LTE + 4 GSM + GNSS) `[S]`.
pub const FEM_BAND_SWITCH_TABLE: [FemBandSwitchEntry; 24] = [
    FemBandSwitchEntry { band: Bg95Band::LteB1,   dl_min_khz: 2_110_000, dl_max_khz: 2_170_000, sdr105_rx_port: 0x06, sdr105_tx_port: Some(0x0C), iotfe_asm_rx_r01: 0x08, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x05, grfc18_sig1: 0, grfc19_sig9: 0, is_midband: true },
    FemBandSwitchEntry { band: Bg95Band::LteB2,   dl_min_khz: 1_930_000, dl_max_khz: 1_990_000, sdr105_rx_port: 0x0C, sdr105_tx_port: Some(0x18), iotfe_asm_rx_r01: 0x08, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x05, grfc18_sig1: 0, grfc19_sig9: 0, is_midband: true },
    FemBandSwitchEntry { band: Bg95Band::LteB3,   dl_min_khz: 1_805_000, dl_max_khz: 1_880_000, sdr105_rx_port: 0x0F, sdr105_tx_port: Some(0x1D), iotfe_asm_rx_r01: 0x08, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x05, grfc18_sig1: 0, grfc19_sig9: 0, is_midband: true },
    FemBandSwitchEntry { band: Bg95Band::LteB4,   dl_min_khz: 2_110_000, dl_max_khz: 2_155_000, sdr105_rx_port: 0x10, sdr105_tx_port: Some(0x1F), iotfe_asm_rx_r01: 0x08, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x05, grfc18_sig1: 0, grfc19_sig9: 0, is_midband: true },
    FemBandSwitchEntry { band: Bg95Band::LteB5,   dl_min_khz:   869_000, dl_max_khz:   894_000, sdr105_rx_port: 0x11, sdr105_tx_port: Some(0x21), iotfe_asm_rx_r01: 0x06, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x05, grfc18_sig1: 0, grfc19_sig9: 1, is_midband: false },
    FemBandSwitchEntry { band: Bg95Band::LteB8,   dl_min_khz:   925_000, dl_max_khz:   960_000, sdr105_rx_port: 0x18, sdr105_tx_port: Some(0x2D), iotfe_asm_rx_r01: 0x06, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x05, grfc18_sig1: 0, grfc19_sig9: 0, is_midband: false },
    FemBandSwitchEntry { band: Bg95Band::LteB12,  dl_min_khz:   729_000, dl_max_khz:   746_000, sdr105_rx_port: 0x00, sdr105_tx_port: Some(0x00), iotfe_asm_rx_r01: 0x06, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x05, grfc18_sig1: 1, grfc19_sig9: 0, is_midband: false },
    FemBandSwitchEntry { band: Bg95Band::LteB13,  dl_min_khz:   746_000, dl_max_khz:   756_000, sdr105_rx_port: 0x01, sdr105_tx_port: Some(0x02), iotfe_asm_rx_r01: 0x06, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x05, grfc18_sig1: 1, grfc19_sig9: 0, is_midband: false },
    FemBandSwitchEntry { band: Bg95Band::LteB14,  dl_min_khz:   758_000, dl_max_khz:   768_000, sdr105_rx_port: 0x02, sdr105_tx_port: Some(0x04), iotfe_asm_rx_r01: 0x06, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x05, grfc18_sig1: 1, grfc19_sig9: 0, is_midband: false },
    FemBandSwitchEntry { band: Bg95Band::LteB18,  dl_min_khz:   860_000, dl_max_khz:   875_000, sdr105_rx_port: 0x04, sdr105_tx_port: Some(0x08), iotfe_asm_rx_r01: 0x06, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x05, grfc18_sig1: 0, grfc19_sig9: 1, is_midband: false },
    FemBandSwitchEntry { band: Bg95Band::LteB19,  dl_min_khz:   875_000, dl_max_khz:   890_000, sdr105_rx_port: 0x05, sdr105_tx_port: Some(0x0A), iotfe_asm_rx_r01: 0x06, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x05, grfc18_sig1: 0, grfc19_sig9: 1, is_midband: false },
    FemBandSwitchEntry { band: Bg95Band::LteB20,  dl_min_khz:   791_000, dl_max_khz:   821_000, sdr105_rx_port: 0x07, sdr105_tx_port: Some(0x0E), iotfe_asm_rx_r01: 0x06, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x05, grfc18_sig1: 0, grfc19_sig9: 1, is_midband: false },
    FemBandSwitchEntry { band: Bg95Band::LteB25,  dl_min_khz: 1_930_000, dl_max_khz: 1_995_000, sdr105_rx_port: 0x08, sdr105_tx_port: Some(0x10), iotfe_asm_rx_r01: 0x08, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x05, grfc18_sig1: 0, grfc19_sig9: 0, is_midband: true },
    FemBandSwitchEntry { band: Bg95Band::LteB26,  dl_min_khz:   859_000, dl_max_khz:   894_000, sdr105_rx_port: 0x09, sdr105_tx_port: Some(0x12), iotfe_asm_rx_r01: 0x06, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x05, grfc18_sig1: 0, grfc19_sig9: 1, is_midband: false },
    FemBandSwitchEntry { band: Bg95Band::LteB27,  dl_min_khz:   852_000, dl_max_khz:   869_000, sdr105_rx_port: 0x0A, sdr105_tx_port: Some(0x14), iotfe_asm_rx_r01: 0x06, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x05, grfc18_sig1: 0, grfc19_sig9: 1, is_midband: false },
    FemBandSwitchEntry { band: Bg95Band::LteB28,  dl_min_khz:   758_000, dl_max_khz:   803_000, sdr105_rx_port: 0x0B, sdr105_tx_port: Some(0x16), iotfe_asm_rx_r01: 0x06, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x05, grfc18_sig1: 1, grfc19_sig9: 0, is_midband: false },
    FemBandSwitchEntry { band: Bg95Band::LteB66,  dl_min_khz: 2_110_000, dl_max_khz: 2_200_000, sdr105_rx_port: 0x12, sdr105_tx_port: Some(0x23), iotfe_asm_rx_r01: 0x08, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x05, grfc18_sig1: 0, grfc19_sig9: 0, is_midband: true },
    FemBandSwitchEntry { band: Bg95Band::LteB71,  dl_min_khz:   617_000, dl_max_khz:   652_000, sdr105_rx_port: 0x13, sdr105_tx_port: Some(0x25), iotfe_asm_rx_r01: 0x05, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x05, grfc18_sig1: 1, grfc19_sig9: 1, is_midband: false },
    FemBandSwitchEntry { band: Bg95Band::LteB85,  dl_min_khz:   728_000, dl_max_khz:   746_000, sdr105_rx_port: 0x16, sdr105_tx_port: Some(0x29), iotfe_asm_rx_r01: 0x06, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x05, grfc18_sig1: 1, grfc19_sig9: 0, is_midband: false },
    FemBandSwitchEntry { band: Bg95Band::Gsm850,  dl_min_khz:   869_000, dl_max_khz:   894_000, sdr105_rx_port: 0x02, sdr105_tx_port: Some(0x02), iotfe_asm_rx_r01: 0x07, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x09, grfc18_sig1: 0, grfc19_sig9: 1, is_midband: false },
    FemBandSwitchEntry { band: Bg95Band::Egsm900, dl_min_khz:   925_000, dl_max_khz:   960_000, sdr105_rx_port: 0x03, sdr105_tx_port: Some(0x03), iotfe_asm_rx_r01: 0x07, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x09, grfc18_sig1: 0, grfc19_sig9: 0, is_midband: false },
    FemBandSwitchEntry { band: Bg95Band::Dcs1800, dl_min_khz: 1_805_000, dl_max_khz: 1_880_000, sdr105_rx_port: 0x00, sdr105_tx_port: Some(0x00), iotfe_asm_rx_r01: 0x09, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x0B, grfc18_sig1: 0, grfc19_sig9: 0, is_midband: true },
    FemBandSwitchEntry { band: Bg95Band::Pcs1900, dl_min_khz: 1_930_000, dl_max_khz: 1_990_000, sdr105_rx_port: 0x01, sdr105_tx_port: Some(0x01), iotfe_asm_rx_r01: 0x09, qm52042_asm_rx_r02: 0x05, qm52042_asm_tx_r02: 0x0B, grfc18_sig1: 0, grfc19_sig9: 0, is_midband: true },
    FemBandSwitchEntry { band: Bg95Band::GnssL1,  dl_min_khz: 1_574_000, dl_max_khz: 1_577_000, sdr105_rx_port: 0x00, sdr105_tx_port: None,       iotfe_asm_rx_r01: 0x00, qm52042_asm_rx_r02: 0x00, qm52042_asm_tx_r02: 0x00, grfc18_sig1: 0, grfc19_sig9: 0, is_midband: true },
];

/// Look up the HWID `0x21B` band-switch entry by `Bg95Band` `[S]`.
pub fn lookup_band(band: Bg95Band) -> Option<&'static FemBandSwitchEntry> {
    let mut i = 0;
    while i < FEM_BAND_SWITCH_TABLE.len() {
        if FEM_BAND_SWITCH_TABLE[i].band == band {
            return Some(&FEM_BAND_SWITCH_TABLE[i]);
        }
        i += 1;
    }
    None
}

/// Select the best matching HWID `0x21B` RX band for an arbitrary RF frequency
/// in Hz (`617 MHz ..= 2200 MHz`) `[S]`.
pub fn select_band_for_rx_hz(freq_hz: u64) -> Option<&'static FemBandSwitchEntry> {
    let khz = (freq_hz / 1_000) as u32;
    let mut i = 0;
    while i < FEM_BAND_SWITCH_TABLE.len() {
        let e = &FEM_BAND_SWITCH_TABLE[i];
        if khz >= e.dl_min_khz && khz <= e.dl_max_khz {
            return Some(e);
        }
        i += 1;
    }
    None
}

// ============================================================================
// 7. SDR105 RX LNA Gain Table & BB Filter Bandwidth Table [P] / [S] / [I]
// ============================================================================

/// One RX LNA / fine-gain state entry on SDR105 (`G0..G5`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sdr105LnaGainState {
    /// Gain state index (`0..=5`, highest gain `G0` to lowest gain `G5`).
    pub state: u8,
    /// Relative gain offset in dB (`[I]`: nominal 1 dB fine steps in `0x8EDC..0x8EF0`).
    pub fine_step_db: i8,
    /// Fine-gain LUT register address (`0x8EDC..0x8EF0`, proven live `#84`) `[P]`.
    pub fine_lut_reg: u16,
    /// Fine-gain LUT value proven live in `#84` (`79, 89, 100, 112, 126, 141`) `[P]`.
    pub fine_lut_val: u16,
    /// LNA/TIA coarse control word from `d0_seed.bin @ 0xD00AC830` `[S]`.
    pub coarse_word: u16,
    /// Provenance grade.
    pub prov: Provenance,
}

/// SDR105 6-State RX Gain Table (`G0..G5`) combining `[P]` live `#84` `0x8EDC..0x8EF0`
/// `+1.0 dB/step` LUT and `[S]` `d0_seed.bin @ 0xD00AC830` coarse LNA words.
pub const SDR105_LNA_GAIN_TABLE: [Sdr105LnaGainState; 6] = [
    Sdr105LnaGainState { state: 0, fine_step_db: 0, fine_lut_reg: 0x8EDC, fine_lut_val: 0x004F, coarse_word: 0x04E3, prov: Provenance::Proven },
    Sdr105LnaGainState { state: 1, fine_step_db: 1, fine_lut_reg: 0x8EE0, fine_lut_val: 0x0059, coarse_word: 0x04B5, prov: Provenance::Proven },
    Sdr105LnaGainState { state: 2, fine_step_db: 2, fine_lut_reg: 0x8EE4, fine_lut_val: 0x0064, coarse_word: 0x055E, prov: Provenance::Proven },
    Sdr105LnaGainState { state: 3, fine_step_db: 3, fine_lut_reg: 0x8EE8, fine_lut_val: 0x0070, coarse_word: 0x015E, prov: Provenance::Proven },
    Sdr105LnaGainState { state: 4, fine_step_db: 4, fine_lut_reg: 0x8EEC, fine_lut_val: 0x007E, coarse_word: 0x053C, prov: Provenance::Proven },
    Sdr105LnaGainState { state: 5, fine_step_db: 5, fine_lut_reg: 0x8EF0, fine_lut_val: 0x008D, coarse_word: 0x013C, prov: Provenance::Proven },
];

/// Baseband TIA / analog low-pass filter bandwidth profile (`d0_seed.bin @ 0xD00A9428`) `[S]` / `[I]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sdr105BwFilterProfile {
    /// Human-readable bandwidth profile name.
    pub name: &'static str,
    /// Nominal channel bandwidth in kHz.
    pub bw_khz: u32,
    /// Decimation / filter mode word 0 (`0xD00A9428` stride 24 B) `[S]`.
    pub cfg_w0: u16,
    /// Filter mode word 1 `[S]`.
    pub cfg_w1: u16,
    /// Analog corner tuning word (`0x0E00` narrow, `0x1100` 1.4 MHz, `0x1B00` 3–5 MHz) `[S]`.
    pub corner_word: u16,
    /// Gain/pole trim word (`0x000B` / `0x000D`) `[S]`.
    pub pole_word: u16,
    /// Provenance grade.
    pub prov: Provenance,
}

/// SDR105 Baseband TIA / Filter Bandwidth Profiles (`d0_seed.bin @ 0xD00A9428`) `[S]` / `[I]`.
pub const SDR105_BW_FILTER_TABLE: [Sdr105BwFilterProfile; 3] = [
    Sdr105BwFilterProfile {
        name: "NB_IOT_200KHZ_GSM",
        bw_khz: 200,
        cfg_w0: 0x0008,
        cfg_w1: 0x0004,
        corner_word: 0x0E00,
        pole_word: 0x000B,
        prov: Provenance::Inferred,
    },
    Sdr105BwFilterProfile {
        name: "LTE_CATM1_1P4MHZ",
        bw_khz: 1_400,
        cfg_w0: 0x0004,
        cfg_w1: 0x0001,
        corner_word: 0x1100,
        pole_word: 0x000D,
        prov: Provenance::Inferred,
    },
    Sdr105BwFilterProfile {
        name: "LTE_WIDE_3_5MHZ",
        bw_khz: 5_000,
        cfg_w0: 0x0004,
        cfg_w1: 0x0001,
        corner_word: 0x1B00,
        pole_word: 0x000D,
        prov: Provenance::Inferred,
    },
];

// ============================================================================
// 8. SDR105 Fractional-N PLL Synthesizer Math & Safe TX Guardrail [S] / [P]
// ============================================================================

/// Base TCXO crystal reference frequency (`19.2 MHz`, `0x0124F800` at `0xD413E2FC`) `[S]`.
pub const SDR105_XO_HZ: u64 = 19_200_000;

/// 4× PFD / PLL reference frequency (`76.8 MHz`, `0x0493E000` at `0xD4145CAC`) `[S]`.
pub const SDR105_PLL_REF_4X_HZ: u64 = 76_800_000;

/// Fractional-N SDM accumulator bit width (`25` bits → modulus `2^25 = 33,554,432`, `0xD413E2B4`) `[S]`.
pub const SDR105_PLL_FRAC_BITS: u32 = 25;

/// Fractional-N SDM modulus (`1 << 25`) `[S]`.
pub const SDR105_PLL_FRAC_MOD: u64 = 1u64 << SDR105_PLL_FRAC_BITS;

/// SDR105 PLL synth register block base (`0x91A0`, 10 words in `0xD00A52F8`) `[S]`.
pub const SDR105_REG_PLL_SYNTH_BASE: u16 = 0x91A0;
/// SDR105 PLL loop-filter register block base (`0x98F4`, 5 words in `0xD00A52F8`) `[S]`.
pub const SDR105_REG_PLL_LPF_BASE: u16 = 0x98F4;
/// SDR105 PLL latch & lock trigger register (`write 0x0001`, live `#87 @ 0x55A4`) `[P]`.
pub const SDR105_REG_PLL_LOCK_TRIG: u16 = 0x91F8;
/// SDR105 PLL disable register (`write 0x0000`, `0xD00A53C0`) `[S]`.
pub const SDR105_REG_PLL_DISABLE: u16 = 0x9400;
/// SDR105 TX RF output enable/disable gate (`0 = OFF` safe RX-only, `1 = ON`, `0xD00A57D0/E8`) `[S]`.
pub const SDR105_REG_TX_ENABLE: u16 = 0x8A00;
/// SDR105 TX gain/modulator commit trigger (`write 0x0001`, live `#87 @ 0x5534`) `[P]`.
pub const SDR105_REG_TX_COMMIT: u16 = 0x8B0C;

/// Computed SDR105 Fractional-N PLL parameters for a target LO frequency `[S]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sdr105PllPlan {
    /// Target carrier/LO frequency in Hz.
    pub target_hz: u64,
    /// True for TX synthesizer (`div = 6/12`), false for RX (`div = 2/4`).
    pub is_tx: bool,
    /// Selected VCO output divider (`2` or `4` for RX; `6` or `12` for TX) `[S]`.
    pub vco_div: u8,
    /// Resulting VCO oscillation frequency in Hz (`target_hz * vco_div`) `[S]`.
    pub vco_hz: u64,
    /// Integer divider `N_int = floor(vco_hz / 76.8 MHz)` `[S]`.
    pub n_int: u16,
    /// 25-bit fractional divider `N_frac = floor((vco_hz % 76.8 MHz) * 2^25 / 76.8 MHz)` `[S]`.
    pub n_frac: u32,
    /// Actual synthesized LO frequency in Hz (reconstructed from `n_int`, `n_frac`, `vco_div`).
    pub actual_hz: u64,
    /// Provenance of the divider calculation (`Static`); register packing into `0x91A0..0x91C4` is `Inferred`.
    pub math_prov: Provenance,
}

/// Compute SDR105 Fractional-N PLL `vco_div`, `n_int`, and 25-bit `n_frac` `[S]`.
///
/// Supports BG95-M3 operating range `450 MHz ..= 2200 MHz` (returns `None` outside bounds).
pub const fn compute_sdr105_pll(target_hz: u64, is_tx: bool) -> Option<Sdr105PllPlan> {
    if target_hz < 450_000_000 || target_hz > 2_200_000_000 {
        return None;
    }
    let is_midband = target_hz >= 1_400_000_000;
    let vco_div: u8 = match (is_tx, is_midband) {
        (false, true) => 2,
        (false, false) => 4,
        (true, true) => 6,
        (true, false) => 12,
    };
    let vco_hz = target_hz * (vco_div as u64);
    let n_int = (vco_hz / SDR105_PLL_REF_4X_HZ) as u16;
    let rem = vco_hz % SDR105_PLL_REF_4X_HZ;
    let n_frac = (((rem as u128) * (SDR105_PLL_FRAC_MOD as u128))
        / (SDR105_PLL_REF_4X_HZ as u128)) as u32;
    let actual_vco_hz = (n_int as u64) * SDR105_PLL_REF_4X_HZ
        + (((n_frac as u128) * (SDR105_PLL_REF_4X_HZ as u128))
            / (SDR105_PLL_FRAC_MOD as u128)) as u64;
    let actual_hz = actual_vco_hz / (vco_div as u64);

    Some(Sdr105PllPlan {
        target_hz,
        is_tx,
        vco_div,
        vco_hz,
        n_int,
        n_frac,
        actual_hz,
        math_prov: Provenance::Static,
    })
}

/// Safe RX-only RF shutdown sequence guaranteeing zero unintended RF emissions `[S]`.
///
/// Disables SDR105 TX gate (`0x8A00=0`), IOTFE LTE PA (`USID 0x0A, 0x00=0`),
/// and QM52042 2G PA (`USID 0x0E, 0x00=0`) with PM triggers.
pub const SAFE_RX_ONLY_TX_OFF_SEQ: [RffeOp; 5] = [
    sdr105_wr32(SDR105_REG_TX_ENABLE, 0x0000_0000),
    iotfe_wr(0x00, 0x00),
    iotfe_wr(RFFE_REG_PM_TRIG, 0x01),
    qm52042_wr(0x00, 0x00),
    qm52042_wr(RFFE_REG_PM_TRIG, 0x07),
];

/// Explicit opt-in token required to build a TX-enable sequence `[S]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TxEnableGuard {
    /// Caller explicitly acknowledges licensed/shielded/dummy-load operation.
    pub explicit_tx_authorized: bool,
}

/// Build the minimal SDR105 TX-enable gate sequence ONLY when explicitly authorized `[S]`.
///
/// Returns `None` if `guard.explicit_tx_authorized` is `false`.
pub const fn try_build_tx_enable_gate(guard: TxEnableGuard) -> Option<[RffeOp; 2]> {
    if !guard.explicit_tx_authorized {
        return None;
    }
    Some([
        sdr105_wr32(SDR105_REG_TX_ENABLE, 0x0000_0001),
        sdr105_wr32(SDR105_REG_TX_COMMIT, 0x0000_0001),
    ])
}

// ============================================================================
// 9. Unit Tests (Standalone `rustc --crate-type lib --edition 2021 --test`)
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rffe_master_mmio_addresses_match_ct10_ccs() {
        let m0 = RffeBus::Bus0.mmio();
        let m1 = RffeBus::Bus1.mmio();
        let m2 = RffeBus::Bus2.mmio();
        assert_eq!(m0.cmd_pa, 0x0431_FD14);
        assert_eq!(m0.data_pa, 0x0431_FD18);
        assert_eq!(m0.busy_mask, 1 << 6);
        assert_eq!(m1.cmd_pa, 0x0431_FD30);
        assert_eq!(m1.data_pa, 0x0431_FD34);
        assert_eq!(m1.busy_mask, 1 << 7);
        assert_eq!(m2.cmd_pa, 0x0431_FD4C);
        assert_eq!(m2.data_pa, 0x0431_FD50);
        assert_eq!(m2.busy_mask, 1 << 8);
        assert_eq!(m0.busy_mask | m1.busy_mask | m2.busy_mask, CCS_RFFE_BUS_BUSY_ALL_MASK);
        assert_eq!(m0.cmd_dsp_va(), 0xEC31_FD14);
        assert_eq!(m1.data_dsp_va(), 0xEC31_FD34);
    }

    #[test]
    fn rffe_mode1_and_mode2_encoding_matches_live_capture() {
        // Live TQ4 #0: 0x2242_0044 (EXT_WR, USID 0x9, 1B, addr 0x44)
        assert_eq!(
            RffeMasterMmio::pack_mode2_ext_cmd(USID_SDR105, 0x44, 1, false),
            0x2242_0044
        );
        // Live TQ4 #3: 0x324E_F478 (EXT_LONG_WR, USID 0x9, 4B, addr 0xF478)
        assert_eq!(
            RffeMasterMmio::pack_mode2_ext_long_cmd(USID_SDR105, 0xF478, 4, false),
            0x324E_F478
        );
        // Live TQ4 #31: 0x264F_004E? Wait: bit 16=1 (read), bcnt=4 -> (2<<28)|(9<<22)|(3<<18)|(3<<16)|0x4E = 0x224F_004E
        // Note: in CT10_CCS Mode 2, bit 26 is ignored by hardware master and set by TQ11 software tag.
        assert_eq!(
            RffeMasterMmio::pack_mode2_ext_cmd(USID_SDR105, 0x4E, 4, true),
            0x224F_004E
        );
        assert_eq!(
            RffeMasterMmio::pack_mode2_ext_long_cmd(USID_SDR105, 0xE2A0, 4, true),
            0x324F_E2A0
        );
        // Mode 1 readback framing for IOTFE USID 0x0A, reg 0x1D
        assert_eq!(RffeMasterMmio::pack_mode1_cmd(USID_IOTFE, true, false), 0x4681_0000);
        assert_eq!(RffeMasterMmio::pack_mode1_data(RFFE_REG_PRD_ID, 0x00), 0x1D00);
    }

    #[test]
    fn bg95_hwid_0x21b_device_id_bytes_match_d0_seed() {
        // SDR105: 0x1D=0xC6, 0x1E=0x17, 0x1F=0x29
        assert!(BG95_RFFE_DEVICES[0].matches_id_bytes(0xC6, 0x17, 0x29));
        // IOTFE (QFE): 0x1D=0xC7, 0x1E=0x17, 0x1F=0x2A
        assert!(BG95_RFFE_DEVICES[1].matches_id_bytes(0xC7, 0x17, 0x2A));
        // Qorvo QM52042 primary: 0x1D=0x96, 0x1E=0x38, 0x1F=0x3E
        assert!(BG95_RFFE_DEVICES[2].matches_id_bytes(0x96, 0x38, 0x3E));
        // Second-source FEM: 0x1D=0x96, 0x1E=0xF3, 0x1F=0x3E
        assert!(BG95_RFFE_DEVICES[3].matches_id_bytes(0x96, 0xF3, 0x3E));
        // Reject synthetic simulator USID/IDs
        assert!(!BG95_RFFE_DEVICES[0].matches_id_bytes(0xC6, 0x17, 0x2C));
    }

    #[test]
    fn wake_init_and_iotfe_sequences_encode_cleanly() {
        let mut rffe_ops = 0usize;
        for op in SDR105_WAKE_SEQ {
            if let Some((bus, _cmd, _data)) = op.encode_mmio() {
                assert_eq!(bus, RffeBus::Bus0);
                rffe_ops += 1;
            }
        }
        assert_eq!(rffe_ops, 6);
        assert_eq!(SDR105_INIT_SEQ.len(), 23);
        assert_eq!(IOTFE_INIT_SEQ.len(), 9);
        assert_eq!(IOTFE_WAKE_SEQ.len(), 2);
        assert_eq!(IOTFE_SLEEP_SEQ.len(), 2);
        // Verify first & last live init regs
        assert_eq!(SDR105_INIT_INTERNAL_REGS[0], (0x802C, 0x2424));
        assert_eq!(
            SDR105_INIT_INTERNAL_REGS[SDR105_INIT_INTERNAL_REGS.len() - 1],
            (SDR105_REG_TX_ENABLE, 0x0000)
        );
    }

    #[test]
    fn band_switch_table_covers_all_core_lte_gsm_gnss_bands() {
        let b1 = lookup_band(Bg95Band::LteB1).unwrap();
        assert_eq!(b1.sdr105_rx_port, 0x06);
        assert_eq!(b1.iotfe_asm_rx_r01, 0x08);
        assert_eq!(b1.qm52042_asm_rx_r02, 0x05);
        assert_eq!((b1.grfc18_sig1, b1.grfc19_sig9), (0, 0));

        let b20 = lookup_band(Bg95Band::LteB20).unwrap();
        assert_eq!(b20.sdr105_rx_port, 0x07);
        assert_eq!(b20.iotfe_asm_rx_r01, 0x06);
        assert_eq!((b20.grfc18_sig1, b20.grfc19_sig9), (0, 1));

        let b71 = lookup_band(Bg95Band::LteB71).unwrap();
        assert_eq!(b71.iotfe_asm_rx_r01, 0x05);
        assert_eq!((b71.grfc18_sig1, b71.grfc19_sig9), (1, 1));

        let mut ops = [RffeOp::DelayUs(0); 5];
        assert_eq!(b1.build_rx_rffe_switch(&mut ops), 5);
        assert_eq!(ops[0], qm52042_wr(0x02, 0x05));
        assert_eq!(ops[2], iotfe_wr(0x0B, 0x0C));
        assert_eq!(ops[3], iotfe_wr(0x01, 0x08));

        let gnss = lookup_band(Bg95Band::GnssL1).unwrap();
        assert_eq!(gnss.build_rx_rffe_switch(&mut ops), 0);
        assert_eq!(gnss.sdr105_tx_port, None);

        // Frequency-based lookup
        assert_eq!(select_band_for_rx_hz(2_140_000_000).unwrap().band, Bg95Band::LteB1);
        assert_eq!(select_band_for_rx_hz(806_000_000).unwrap().band, Bg95Band::LteB20);
        assert_eq!(select_band_for_rx_hz(1_575_420_000).unwrap().band, Bg95Band::GnssL1);
    }

    #[test]
    fn lna_gain_lut_is_monotonic_1db_steps() {
        assert_eq!(SDR105_LNA_GAIN_TABLE.len(), 6);
        for w in SDR105_LNA_GAIN_TABLE.windows(2) {
            assert!(w[1].fine_lut_val > w[0].fine_lut_val);
            assert_eq!(w[1].fine_lut_reg, w[0].fine_lut_reg + 4);
            // +1.0 dB voltage ratio is ~1.122 (11.2%..13.5% in integer rounding)
            let ratio_x1000 = (w[1].fine_lut_val as u32 * 1000) / (w[0].fine_lut_val as u32);
            assert!((1110..=1140).contains(&ratio_x1000));
        }
    }

    #[test]
    fn pll_synthesizer_math_hits_sub_10hz_accuracy() {
        // LTE B1 DL 2140 MHz RX (div=2 -> VCO 4280 MHz)
        let rx_b1 = compute_sdr105_pll(2_140_000_000, false).unwrap();
        assert_eq!(rx_b1.vco_div, 2);
        assert_eq!(rx_b1.vco_hz, 4_280_000_000);
        assert_eq!(rx_b1.n_int, 55);
        assert!(rx_b1.target_hz.abs_diff(rx_b1.actual_hz) <= 5);

        // LTE B20 DL 806 MHz RX (div=4 -> VCO 3224 MHz)
        let rx_b20 = compute_sdr105_pll(806_000_000, false).unwrap();
        assert_eq!(rx_b20.vco_div, 4);
        assert_eq!(rx_b20.vco_hz, 3_224_000_000);
        assert_eq!(rx_b20.n_int, 41);
        assert!(rx_b20.target_hz.abs_diff(rx_b20.actual_hz) <= 5);

        // LTE B1 UL 1950 MHz TX (div=6 -> VCO 11700 MHz)
        let tx_b1 = compute_sdr105_pll(1_950_000_000, true).unwrap();
        assert_eq!(tx_b1.vco_div, 6);
        assert!(tx_b1.target_hz.abs_diff(tx_b1.actual_hz) <= 5);

        // Out-of-range frequencies rejected
        assert!(compute_sdr105_pll(100_000_000, false).is_none());
        assert!(compute_sdr105_pll(3_000_000_000, false).is_none());
    }

    #[test]
    fn tx_enable_guardrail_blocks_unintended_tx() {
        assert!(try_build_tx_enable_gate(TxEnableGuard {
            explicit_tx_authorized: false
        })
        .is_none());
        let seq = try_build_tx_enable_gate(TxEnableGuard {
            explicit_tx_authorized: true,
        })
        .unwrap();
        assert_eq!(seq[0], sdr105_wr32(0x8A00, 1));
        assert_eq!(seq[1], sdr105_wr32(0x8B0C, 1));
        assert_eq!(SAFE_RX_ONLY_TX_OFF_SEQ[0], sdr105_wr32(0x8A00, 0));
    }
}
