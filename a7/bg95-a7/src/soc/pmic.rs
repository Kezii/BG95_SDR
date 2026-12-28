// Bring-up surface: the write path and the slave/channel parameters have no
// caller in rung 1 (the probe is read-only).
#![allow(dead_code)]

//! SPMI arbiter (PMIC_ARB) — the transaction primitive, plus a PM8xxx byte
//! helper.
//!
//! Source of truth: `svd/specs/a7/spmi.yaml` (base `0x0200_0000`, DAL sub-
//! regions `PMIC_ARB_CORE_REGISTERS +0x400000` and
//! `PMIC_ARB_CORE_REGISTERS_OBS +0xc00000`).
//!
//! The transaction shape is **proven twice**, from two independent images:
//!
//! * `apps.elf 0x81540520` (`maybe_spi_master_xfer`): page = base +
//!   `ch << 12` + `port << 15`; CMD at page + 0x400000, status at +0x400008,
//!   TX data at +0x400010/+0x400014; read-request at +0xc00000, OBS status at
//!   +0xc00008, RX data at +0xc00018/+0xc0001c; command word =
//!   `(dir<<27) | (port_flag<<26) | ((addr & 0xff) << 4) | (len - 1)`;
//! * `rpm.elf 0x00205e18`: the same builder with the same bit positions.
//!
//! **What is not recovered.** The arbiter *channel assignment* (which channel
//! is bound to which slave id + peripheral) is programmed before the app
//! starts (SBL1/NV); neither image carries it. So:
//!
//! * [`Spmi`] takes the **channel** explicitly — the honest interface;
//! * [`SLOT_DEFAULT`] and [`OWNER_DEFAULT`] are `[U]`: the conventional
//!   PMIC USID->channel mapping and the APPS execution-environment index, both
//!   marked unverified and both overridable.
//!
//! **Safety posture.** `main` only *reads* (a PMIC revision/type register).
//! Nothing here changes a rail, a mode register or a voltage; a write helper
//! exists because the arbiter write path is the same primitive, and it is not
//! called. The read path is bounded: the stock driver polls 400 x 1 ms, this
//! one polls a spin count and returns `Err(Timeout)` instead of hanging.

use super::{read32, write32};

/// PMIC_ARB base (A7 identity view). `[P]` apps.elf DAL BaseMap entry 37.
pub const BASE: usize = 0x0200_0000;

/// Offset of the command/status/TX window (per-channel pages).
pub const CORE_REGISTERS: usize = 0x0040_0000;
/// Offset of the observed (read-reply) window.
pub const CORE_REGISTERS_OBS: usize = 0x00C0_0000;
/// Per-channel stride inside both windows (`ch << 15`).
pub const CHANNEL_STRIDE: usize = 0x0000_8000;
/// Per-owner (execution-environment) stride inside a channel page (`owner << 12`).
pub const OWNER_STRIDE: usize = 0x0000_1000;

/// `ARB_CH_CMD` / `ARB_CH_OBS_CMD`: direction bit, 1 = read.
/// spec `ARB_CH%s_CMD.DIR` (0 = write, 1 = read).
pub const CMD_DIR_READ: u32 = 1 << 27;
/// `ARB_CH_CMD.PORT_FLAG` (bit 26). 0 in every call the firmware makes; the
/// exact meaning is not established (`[U]`).
pub const CMD_PORT_FLAG: u32 = 1 << 26;
/// `ARB_CH_STATUS.DONE` (bit 0): polled until set.
pub const STATUS_DONE: u32 = 1 << 0;
/// `ARB_CH_STATUS.ERR3` (bit 3): hard error, checked first in the stock driver.
pub const STATUS_ERR_HARD: u32 = 1 << 3;
/// `ARB_CH_STATUS.ERR1` (bit 1) / `ERR2` (bit 2): failure codes 5 and 6.
pub const STATUS_ERR_1: u32 = 1 << 1;
pub const STATUS_ERR_2: u32 = 1 << 2;

/// Default SPMI **owner / execution environment** index for the A7. `[U]`:
/// the arbiter's `owner` DAL property is set by SBL1/NV and is not in either
/// image. 0 is the conventional APSS slot; APSS is EE 0 on most MSM89xx
/// targets, but this is unverified here.
pub const OWNER_DEFAULT: u8 = 0;

/// Default "PM8xxx USID -> arbiter channel" mapping. `[U]` — the channel
/// assignment is not recovered (see the module docs). `slave` is used as the
/// channel index, which is only right if the boot chain assigned channels in
/// USID order; pass an explicit channel to [`Spmi`] when that is not good
/// enough.
pub const SLOT_DEFAULT: u8 = 0;

/// PM8xxx `REVISION` register (the usual 4-byte APID/REV id at 0x003).
/// `[U]`-grade: the PMIC register map is not in this repo's SVD; this is the
/// PM8xxx *family* address the probe reads. It is a read, and the result is
/// only printed.
pub const PM8XXX_REVISION: u8 = 0x03;

/// How long a transaction may take, in status-poll spins. The stock driver
/// uses 400 x 1 ms; at an A7 core clock of ~1 GHz a few hundred thousand
/// spins is the same order of magnitude and cannot wedge the image.
pub const POLL_SPINS: u32 = 400_000;

/// Failure modes of one arbiter transaction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The channel never reported DONE.
    Timeout,
    /// `ARB_CH_STATUS` bit 3 (hard error).
    HardError,
    /// `ARB_CH_STATUS` bit 1 (the stock driver's failure code 5).
    BusBusy,
    /// `ARB_CH_STATUS` bit 2 (the stock driver's failure code 6).
    Refused,
    /// `buf.len()` outside 1..=8 (the arbiter payload is 1..8 bytes).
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
    /// `base` is [`BASE`] on this part; `owner` is the execution-environment
    /// index (see [`OWNER_DEFAULT`]).
    pub const fn new(base: usize, owner: u8) -> Self {
        Self {
            base,
            owner,
            port_flag: false,
            spins: POLL_SPINS,
        }
    }

    /// Override the poll budget (spins).
    pub const fn with_timeout(mut self, spins: u32) -> Self {
        self.spins = spins;
        self
    }

    /// Set the `PORT_FLAG` bit of the command word (0 in every stock call).
    pub const fn with_port_flag(mut self, on: bool) -> Self {
        self.port_flag = on;
        self
    }

    /// Base address of one channel page in the command window.
    #[inline]
    fn page(&self, channel: u8) -> usize {
        self.base + (self.owner as usize) * OWNER_STRIDE + (channel as usize) * CHANNEL_STRIDE
    }

    /// Build the command word: `dir<<27 | port<<26 | addr<<4 | (len-1)`.
    #[inline]
    fn cmd(&self, read: bool, addr: u8, len: usize) -> u32 {
        let dir = if read { CMD_DIR_READ } else { 0 };
        let port = if self.port_flag { CMD_PORT_FLAG } else { 0 };
        dir | port | ((addr as u32) << 4) | ((len as u32 - 1) & 0xF)
    }

    /// Poll a status register until `DONE` or the budget runs out, then decode
    /// the error bits in the stock order (bit 3 first).
    fn poll(&self, status_addr: usize) -> Result<(), Error> {
        for _ in 0..self.spins {
            let s = unsafe {
                // SAFETY: `status_addr` is inside the PMIC_ARB window, which
                // the MMU maps as Device and which is clocked by the boot chain
                // (SPMI_PCNOC_AHB vote, spec gcc.yaml).
                read32(status_addr)
            };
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
    ///
    /// `addr` is the PMIC register address low byte; for a multi-byte read the
    /// arbiter advances it, which is what the stock builder does
    /// (`(addr + byte_position) & 0xff`).
    pub fn read(&self, channel: u8, addr: u8, buf: &mut [u8]) -> Result<(), Error> {
        let len = buf.len();
        if len == 0 || len > 8 {
            return Err(Error::BadLength);
        }
        let page = self.page(channel);
        // Payload registers are written even for a read (the stock builder
        // always writes the TX words; they are the address/argument bytes).
        for (i, chunk) in buf.chunks(4).enumerate() {
            let mut word = 0u32;
            for (j, b) in chunk.iter().enumerate() {
                word |= (*b as u32) << (8 * j);
            }
            // SAFETY: page + 0x400010/0x400014 are the documented TX data
            // registers; Device memory.
            unsafe { write32(page + CORE_REGISTERS + 0x10 + i * 4, word) };
        }
        // SAFETY: 0xc00000 is ARB_CH_OBS_CMD in the observed window.
        unsafe { write32(page + CORE_REGISTERS_OBS, self.cmd(true, addr, len)) };
        self.poll(page + CORE_REGISTERS_OBS + 0x08)?;
        for (i, chunk) in buf.chunks_mut(4).enumerate() {
            // SAFETY: 0xc00018/0xc0001c are ARB_CH_OBS_DATA0/1.
            let word = unsafe { read32(page + CORE_REGISTERS_OBS + 0x18 + i * 4) };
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
            // SAFETY: TX data registers, Device memory.
            unsafe { write32(page + CORE_REGISTERS + 0x10 + i * 4, word) };
        }
        // SAFETY: 0x400000 is ARB_CH_CMD.
        unsafe { write32(page + CORE_REGISTERS, self.cmd(false, addr, len)) };
        self.poll(page + CORE_REGISTERS + 0x08)
    }
}

/// Read `out.len()` bytes from PMIC `slave` register `reg` using the `[U]`
/// default channel mapping ([`SLOT_DEFAULT`] + `slave`) and owner
/// ([`OWNER_DEFAULT`]).
///
/// Read-only: this is what `main` uses for the PMIC probe.
pub fn pmic_read(slave: u8, reg: u8, out: &mut [u8]) -> Result<(), Error> {
    let channel = SLOT_DEFAULT.wrapping_add(slave);
    Spmi::new(BASE, OWNER_DEFAULT).read(channel, reg, out)
}

/// Write `data` to PMIC `slave` register `reg` (same `[U]` mapping).
///
/// **Not called anywhere.** Writing a PMIC register can change a rail; the
/// bench rules and ARCHITECTURE.md §8 keep the PMIC sequence with the RPM.
pub fn pmic_write(slave: u8, reg: u8, data: &[u8]) -> Result<(), Error> {
    let channel = SLOT_DEFAULT.wrapping_add(slave);
    Spmi::new(BASE, OWNER_DEFAULT).write(channel, reg, data)
}

/// Read the PM8xxx `REVISION` register of `slave` into one `u32`.
///
/// The value is a PMIC identification word, not a control: safe to read.
pub fn pmic_ident(slave: u8) -> Result<u32, Error> {
    let mut b = [0u8; 4];
    pmic_read(slave, PM8XXX_REVISION, &mut b)?;
    Ok(u32::from_le_bytes(b))
}
