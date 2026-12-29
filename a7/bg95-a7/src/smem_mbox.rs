//! SMEM mailbox responder — the A7 is the **service** side of the REPL demo.
//!
//! Contract: `custom_firmware/docs/repl_demo.md` §2/§3/§5.  Two 0x100-byte
//! blocks above the IQ ring, so neither the ring nor the SMEM heap is touched:
//!
//! ```text
//! SMEM base          PA 0x81E52000   A7 VA 0x01980000
//! request  (DSP→A7)  SMEM + 0x36000  (PA 0x81E88000)  magic "D7RQ"
//! response (A7→DSP)  SMEM + 0x36100  (PA 0x81E88100)  magic "D7RS"
//! ```
//!
//! Header (both blocks, little-endian u32; `data` is 64 bytes at 0x24, so the
//! record is 0x64 bytes inside a 0x100-byte block):
//!
//! | off | field | meaning |
//! |---|---|---|
//! | 0x00 | `magic` | `0x51523744` "D7RQ" request, `0x53523744` "D7RS" response |
//! | 0x04 | `version` | 1 |
//! | 0x08 | `seq` | producer counter |
//! | 0x0c | `ack` | consumer's last processed `seq` |
//! | 0x10 | `op` | opcode |
//! | 0x14 | `status` | 0 = OK, negative = error |
//! | 0x18 | `arg0` | op-specific |
//! | 0x1c | `arg1` | op-specific |
//! | 0x20 | `len` | payload bytes (≤ 64) |
//! | 0x24 | `data[64]` | payload |
//!
//! Producer order: fill `op/arg/len/data` → barrier → `seq += 1` → barrier.
//! Consumer (this side): read `seq`; if `seq != ack`, process, write
//! `status/arg/len/data` → barrier → publish the response `seq` → barrier →
//! `ack = seq` in the request.  Both views are uncached, so no cache
//! maintenance; the barriers are still required (two masters on the
//! interconnect, and this file is the A7 half of a two-core protocol).
//!
//! The responder never touches the DSP's UART (UART3) and never writes to the
//! IQRN ring: it only reads/writes the two mailbox blocks.
//!
//! `[U]`: the PMIC op's channel/owner mapping is not recovered (same caveat as
//! `soc::pmic`), and the sim cannot reach the SPMI arbiter at all, so there it
//! answers [`ST_ERR_UNCONFIGURED`] instead of aborting.

use core::ptr;

use aarch32_cpu::asm::dmb;

// ---------------------------------------------------------------------------
// Layout (docs/repl_demo.md §2)
// ---------------------------------------------------------------------------

/// SMEM offset of the request block.
pub const REQ_OFF: usize = 0x0003_6000;
/// SMEM offset of the response block.
pub const RSP_OFF: usize = 0x0003_6100;
/// `"D7RQ"` little-endian (`0x5152_3744` as a u32 read on a LE core).
pub const REQ_MAGIC: u32 = 0x5152_3744;
/// `"D7RS"` little-endian.
pub const RSP_MAGIC: u32 = 0x5352_3744;
/// Protocol version this responder implements.
pub const VERSION: u32 = 1;
/// Payload capacity of one block.
pub const DATA_LEN: usize = 64;

const O_MAGIC: usize = 0x00;
const O_VERSION: usize = 0x04;
const O_SEQ: usize = 0x08;
const O_ACK: usize = 0x0C;
const O_OP: usize = 0x10;
const O_STATUS: usize = 0x14;
const O_ARG0: usize = 0x18;
const O_ARG1: usize = 0x1C;
const O_LEN: usize = 0x20;
const O_DATA: usize = 0x24;

// ---------------------------------------------------------------------------
// Opcodes and status
// ---------------------------------------------------------------------------

pub const OP_PING: u32 = 1;
pub const OP_INFO: u32 = 2;
pub const OP_TIME: u32 = 3;
pub const OP_COUNTER: u32 = 4;
pub const OP_ECHO: u32 = 5;
pub const OP_PMIC: u32 = 6;

/// Success.
pub const ST_OK: i32 = 0;
/// Unknown opcode.
pub const ST_ERR_OP: i32 = -1;
/// `len` outside 0..=64.
pub const ST_ERR_LEN: i32 = -2;
/// The SPMI transaction failed (timeout / arbiter error).  Never returned by
/// the `sim` build, which cannot reach the arbiter at all.
#[cfg_attr(feature = "sim", allow(dead_code))]
pub const ST_ERR_PMIC: i32 = -3;
/// The PMIC channel/owner is not configured (always the case in the sim).
pub const ST_ERR_UNCONFIGURED: i32 = -4;

// ---------------------------------------------------------------------------
// Responder
// ---------------------------------------------------------------------------

/// One processed request, for the log line in `main`.
pub struct Event {
    pub op: u32,
    pub seq: u32,
    pub status: i32,
    pub arg0: u32,
    pub arg1: u32,
    pub len: u32,
    pub data: [u8; DATA_LEN],
}

/// Polled responder over the request/response blocks.
pub struct Responder {
    smem_va: usize,
    /// Monotonic A7 counter reported by [`OP_COUNTER`].
    counter: u32,
    /// Requests answered since boot.
    pub handled: u32,
}

#[inline]
fn rd(addr: usize) -> u32 {
    // SAFETY: the caller passes addresses inside the two mailbox blocks, which
    // are inside the mapped SMEM window (Device, uncached).
    unsafe { ptr::read_volatile(addr as *const u32) }
}

#[inline]
fn wr(addr: usize, val: u32) {
    // SAFETY: as `rd`; the address belongs to one of the two blocks.
    unsafe { ptr::write_volatile(addr as *mut u32, val) };
}

impl Responder {
    /// Attach to the mailbox at `smem_va` (the A7 SMEM window base).
    pub const fn new(smem_va: usize) -> Self {
        Self {
            smem_va,
            counter: 0,
            handled: 0,
        }
    }

    /// Read the current request header without consuming it (for diagnostics).
    pub fn peek(&self) -> (u32, u32, u32) {
        let req = self.smem_va + REQ_OFF;
        (rd(req + O_MAGIC), rd(req + O_SEQ), rd(req + O_ACK))
    }

    /// Answer at most one request; `None` when there is nothing new.
    pub fn poll(&mut self) -> Option<Event> {
        let req = self.smem_va + REQ_OFF;
        let rsp = self.smem_va + RSP_OFF;

        if rd(req + O_MAGIC) != REQ_MAGIC || rd(req + O_VERSION) != VERSION {
            return None;
        }
        let seq = rd(req + O_SEQ);
        if seq == rd(req + O_ACK) {
            return None; // already answered
        }

        let op = rd(req + O_OP);
        let arg0 = rd(req + O_ARG0);
        let arg1 = rd(req + O_ARG1);
        let len = rd(req + O_LEN).min(DATA_LEN as u32);

        let mut data = [0u8; DATA_LEN];
        // Header word 0x24 is 4-byte aligned, so copy whole words.
        let words = (len as usize + 3) / 4;
        for i in 0..words {
            let w = rd(req + O_DATA + i * 4);
            let base = i * 4;
            for j in 0..4 {
                if base + j < len as usize {
                    data[base + j] = (w >> (8 * j)) as u8;
                }
            }
        }

        let (status, out_arg0, out_arg1, out_len) = self.exec(op, arg0, arg1, len, &mut data);

        // Response payload first, then the sequence word (docs/repl_demo.md §2).
        wr(rsp + O_MAGIC, RSP_MAGIC);
        wr(rsp + O_VERSION, VERSION);
        wr(rsp + O_ACK, seq);
        wr(rsp + O_OP, op);
        wr(rsp + O_STATUS, status as u32);
        wr(rsp + O_ARG0, out_arg0);
        wr(rsp + O_ARG1, out_arg1);
        wr(rsp + O_LEN, out_len);
        for i in 0..((out_len as usize + 3) / 4) {
            let mut w = 0u32;
            for j in 0..4 {
                let idx = i * 4 + j;
                if idx < out_len as usize {
                    w |= (data[idx] as u32) << (8 * j);
                }
            }
            wr(rsp + O_DATA + i * 4, w);
        }
        dmb();
        wr(rsp + O_SEQ, seq); // publish the response
        dmb();
        wr(req + O_ACK, seq); // and the request ack
        dmb();

        self.handled = self.handled.wrapping_add(1);
        Some(Event {
            op,
            seq,
            status,
            arg0: out_arg0,
            arg1: out_arg1,
            len: out_len,
            data,
        })
    }

    fn exec(
        &mut self,
        op: u32,
        arg0: u32,
        arg1: u32,
        len: u32,
        data: &mut [u8; DATA_LEN],
    ) -> (i32, u32, u32, u32) {
        match op {
            OP_PING => {
                let msg = b"a7-pong";
                data[..msg.len()].copy_from_slice(msg);
                (ST_OK, 0, 0, msg.len() as u32)
            }
            OP_INFO => {
                let id = crate::BUILD_ID.as_bytes();
                let n = id.len().min(DATA_LEN);
                data[..n].copy_from_slice(&id[..n]);
                (ST_OK, crate::mmu::midr(), crate::mmu::cntfrq(), n as u32)
            }
            OP_TIME => {
                let t = crate::mmu::cntpct();
                (ST_OK, t as u32, (t >> 32) as u32, 0)
            }
            OP_COUNTER => {
                self.counter = self.counter.wrapping_add(1);
                (ST_OK, self.counter, 0, 0)
            }
            OP_ECHO => {
                if len as usize > DATA_LEN {
                    (ST_ERR_LEN, 0, 0, 0)
                } else {
                    (ST_OK, 0, 0, len) // `data` already holds the request payload
                }
            }
            OP_PMIC => {
                // `arg0 = (owner << 16) | channel`, `arg1 = register`.
                //
                // [U] the arbiter channel assignment is not recovered
                // (soc::pmic), and the sim has no SPMI model at all: answer
                // "not configured" instead of taking an external abort.
                #[cfg(feature = "sim")]
                {
                    let _ = (arg0, arg1, len);
                    (ST_ERR_UNCONFIGURED, 0, 0, 0)
                }
                #[cfg(not(feature = "sim"))]
                {
                    let _ = len;
                    let owner = ((arg0 >> 16) & 0xFF) as u8;
                    let channel = (arg0 & 0xFF) as u8;
                    if owner > 7 {
                        return (ST_ERR_UNCONFIGURED, 0, 0, 0);
                    }
                    let mut b = [0u8; 1];
                    let spmi = bg95_hal::a7::pmic::Spmi::new(bg95_hal::a7::pmic::BASE, owner);
                    match spmi.read(channel, arg1 as u8, &mut b) {
                        Ok(()) => (ST_OK, b[0] as u32, 0, 0),
                        Err(_) => (ST_ERR_PMIC, 0, 0, 0),
                    }
                }
            }
            _ => (ST_ERR_OP, 0, 0, 0),
        }
    }
}

/// Is a request block present and version-compatible?  (Banner helper.)
pub fn request_present(smem_va: usize) -> bool {
    let req = smem_va + REQ_OFF;
    rd(req + O_MAGIC) == REQ_MAGIC && rd(req + O_VERSION) == VERSION
}
