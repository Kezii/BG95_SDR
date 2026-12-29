//! SPMI arbiter (`PMIC_ARB`) transaction driver, anchored to
//! [`bg95_pac::a7::SpmiCfgTop`].
//!
//! Source of truth: `svd/specs/a7/spmi.yaml` (base `0x0200_0000`, DAL sub-
//! regions `PMIC_ARB_CORE_REGISTERS +0x400000` and
//! `PMIC_ARB_CORE_REGISTERS_OBS +0xc00000`).

use core::ptr;

use bg95_pac::a7::SpmiCfgTop;
use bg95_pac::offsets::a7::spmi_cfg_top as reg;

/// PMIC_ARB base (A7 identity view, from `bg95-pac`).
pub const BASE: usize = SpmiCfgTop::ADDR;

/// Offset of the command/status/TX window (per-channel pages).
pub const CORE_REGISTERS: usize = reg::ARB_CH_CMD;
/// Offset of the observed (read-reply) window.
pub const CORE_REGISTERS_OBS: usize = reg::ARB_CH_OBS_CMD;
/// Per-channel stride inside both windows (`ch << 15`).
pub const CHANNEL_STRIDE: usize = reg::ARB_CH_CMD_STRIDE;
/// Per-owner (execution-environment) stride inside a channel page (`owner << 12`).
pub const OWNER_STRIDE: usize = reg::SPMI_PIC_PEND_STRIDE;

const CH_STATUS_OFF: usize = reg::ARB_CH_STATUS - reg::ARB_CH_CMD;
const CH_TX_DATA0_OFF: usize = reg::ARB_CH_TX_DATA0 - reg::ARB_CH_CMD;
const CH_OBS_STATUS_OFF: usize = reg::ARB_CH_OBS_STATUS - reg::ARB_CH_OBS_CMD;
const CH_OBS_DATA0_OFF: usize = reg::ARB_CH_OBS_DATA0 - reg::ARB_CH_OBS_CMD;

pub const CMD_DIR_READ: u32 = 1 << 27;
pub const CMD_PORT_FLAG: u32 = 1 << 26;
pub const STATUS_DONE: u32 = 1 << 0;
pub const STATUS_ERR_HARD: u32 = 1 << 3;
pub const STATUS_ERR_1: u32 = 1 << 1;
pub const STATUS_ERR_2: u32 = 1 << 2;

pub const OWNER_DEFAULT: u8 = 0;
pub const SLOT_DEFAULT: u8 = 0;
pub const PM8XXX_REVISION: u8 = 0x03;
pub const POLL_SPINS: u32 = 400_000;

#[inline]
unsafe fn read32(addr: usize) -> u32 {
    unsafe { ptr::read_volatile(addr as *const u32) }
}

#[inline]
unsafe fn write32(addr: usize, val: u32) {
    unsafe { ptr::write_volatile(addr as *mut u32, val) }
}

/// Failure modes of one arbiter transaction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Timeout,
    HardError,
    BusBusy,
    Refused,
    BadLength,
}

/// One SPMI arbiter master instance: `(base, owner)`.
#[derive(Clone, Copy)]
pub struct Spmi {
    base: usize,
    owner: u8,
    port_flag: bool,
    spins: u32,
}

impl Spmi {
    /// Construct an SPMI master at `base` (normally [`BASE`]) for execution
    /// environment `owner`.
    pub const fn new(base: usize, owner: u8) -> Self {
        Self {
            base,
            owner,
            port_flag: false,
            spins: POLL_SPINS,
        }
    }

    pub const fn with_timeout(mut self, spins: u32) -> Self {
        self.spins = spins;
        self
    }

    pub const fn with_port_flag(mut self, on: bool) -> Self {
        self.port_flag = on;
        self
    }

    #[inline]
    fn page(&self, channel: u8) -> usize {
        self.base + (self.owner as usize) * OWNER_STRIDE + (channel as usize) * CHANNEL_STRIDE
    }

    #[inline]
    fn cmd(&self, read: bool, addr: u8, len: usize) -> u32 {
        let dir = if read { CMD_DIR_READ } else { 0 };
        let port = if self.port_flag { CMD_PORT_FLAG } else { 0 };
        dir | port | ((addr as u32) << 4) | ((len as u32 - 1) & 0xF)
    }

    fn poll(&self, status_addr: usize) -> Result<(), Error> {
        for _ in 0..self.spins {
            let s = unsafe { read32(status_addr) };
            if s & STATUS_DONE != 0 {
                if s & STATUS_ERR_HARD != 0 {
                    return Err(Error::HardError);
                }
                if s & STATUS_ERR_1 != 0 {
                    return Err(Error::BusBusy);
                }
                if s & STATUS_ERR_2 != 0 {
                    return Err(Error::Refused);
                }
                return Ok(());
            }
        }
        Err(Error::Timeout)
    }

    /// Read `buf.len()` bytes (1..=8) from register `addr` of `channel`.
    pub fn read(&self, channel: u8, addr: u8, buf: &mut [u8]) -> Result<(), Error> {
        let len = buf.len();
        if len == 0 || len > 8 {
            return Err(Error::BadLength);
        }
        let page = self.page(channel);
        for (i, chunk) in buf.chunks(4).enumerate() {
            let mut word = 0u32;
            for (j, b) in chunk.iter().enumerate() {
                word |= (*b as u32) << (8 * j);
            }
            unsafe { write32(page + CORE_REGISTERS + CH_TX_DATA0_OFF + i * 4, word) };
        }
        unsafe { write32(page + CORE_REGISTERS_OBS, self.cmd(true, addr, len)) };
        self.poll(page + CORE_REGISTERS_OBS + CH_OBS_STATUS_OFF)?;
        for (i, chunk) in buf.chunks_mut(4).enumerate() {
            let word = unsafe { read32(page + CORE_REGISTERS_OBS + CH_OBS_DATA0_OFF + i * 4) };
            for (j, b) in chunk.iter_mut().enumerate() {
                *b = (word >> (8 * j)) as u8;
            }
        }
        Ok(())
    }

    /// Write `data` (1..=8 bytes) to register `addr` of `channel`.
    pub fn write(&self, channel: u8, addr: u8, data: &[u8]) -> Result<(), Error> {
        let len = data.len();
        if len == 0 || len > 8 {
            return Err(Error::BadLength);
        }
        let page = self.page(channel);
        for (i, chunk) in data.chunks(4).enumerate() {
            let mut word = 0u32;
            for (j, b) in chunk.iter().enumerate() {
                word |= (*b as u32) << (8 * j);
            }
            unsafe { write32(page + CORE_REGISTERS + CH_TX_DATA0_OFF + i * 4, word) };
        }
        unsafe { write32(page + CORE_REGISTERS, self.cmd(false, addr, len)) };
        self.poll(page + CORE_REGISTERS + CH_STATUS_OFF)
    }
}

pub fn pmic_read(slave: u8, reg: u8, out: &mut [u8]) -> Result<(), Error> {
    let channel = SLOT_DEFAULT.wrapping_add(slave);
    Spmi::new(BASE, OWNER_DEFAULT).read(channel, reg, out)
}

pub fn pmic_write(slave: u8, reg: u8, data: &[u8]) -> Result<(), Error> {
    let channel = SLOT_DEFAULT.wrapping_add(slave);
    Spmi::new(BASE, OWNER_DEFAULT).write(channel, reg, data)
}

pub fn pmic_ident(slave: u8) -> Result<u32, Error> {
    let mut b = [0u8; 4];
    pmic_read(slave, PM8XXX_REVISION, &mut b)?;
    Ok(u32::from_le_bytes(b))
}
