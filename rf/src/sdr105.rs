//! The SDR105 / MTC-CCS control surface: the doors we hold, and a script
//! builder that refuses to invent the encoding.
//!
//! # The single most important fact
//!
//! The SDR105 is **not a register file**. It is driven by the MTC/CCS command
//! sequencer at `0xEC300000` (SBI/SSBI, MIPI RFFE, GRFC front-ends); a write is
//! a *script* (`append_rffe(usid, channel, addr, data, delay)` then
//! `flush_to_script()`), and a read exists only as `rf_hal_rffe_ext_read_bytes_offline`
//! with the CCS **halted** and a 5-bit address (`addr <= 0x1f`). There is no
//! transceiver register block in the DSP's 77-entry HWIO map, and no
//! `sdr105_*`/`rf_bus_ccs_*`/`rfdevice_*` code is resident: 5 of the RF DB's
//! 377 files have code in `qdsp6sw.elf` and none of them is the transceiver
//! driver. The driver is in the paged `0xD4` window.
//! Evidence: `path_BL` §0/§1/§2, `path_BV` §0/§6.4, `path_CM` §4.
//!
//! # What this module freezes
//!
//! * the five **doors** that are actually held ([`mtc`], [`wb`], [`record`]);
//! * an operation vocabulary for a future script ([`ScriptOp`]) and a builder
//!   ([`Sdr105Script`]) whose [`Sdr105Script::try_encode`] returns
//!   [`RfError::Unsupported`] — because the thing being submitted is the A2
//!   coprocessor's own code, and `0xEC322000` (`A2_MEM`, 8 KiB) has **zero**
//!   accesses in either DSP image or in any of the 83 held `0xD4` pages
//!   (`path_CM` §4.3).
//!
//! A caller that needs a tune today has exactly one proven route: the stock
//! `+QRXFTM` chain (cmd 428 → a run-time-registered paged handler), which
//! requires the stock DSP image. An own-image tune is a page-capture campaign
//! (issue #56), not an API.

use crate::error::{RfError, RfResult};

/// QuRT VA of the CCS container (`0x20000`, first `0xC000` = PDMEM alias).
pub const CCS_BASE_VA: usize = 0xEC30_0000;
/// Physical CCS base (`MSS_TOP + 0x300000`).
pub const CCS_BASE_PA: usize = 0x0430_0000;
/// QuRT VA of the MTC control page (`0x400`).
pub const MTC_CONTROL_BASE_VA: usize = 0xEC31_FC00;
/// Physical MTC control page.
pub const MTC_CONTROL_BASE_PA: usize = 0x0431_FC00;
/// QuRT VA of the A2 coprocessor control page.
pub const A2_BASE_VA: usize = 0xEC32_0800;
/// QuRT VA of the A2 program/data RAM (8 KiB) — the script itself.
pub const A2_MEM_BASE_VA: usize = 0xEC32_2000;
/// Physical A2 program/data RAM.
pub const A2_MEM_BASE_PA: usize = 0x0432_2000;
/// QuRT VA of the wideband/sample-path command block (`0x400`).
pub const WB_BASE_VA: usize = 0xEC36_4000;
/// Physical wideband/sample-path command block.
pub const WB_BASE_PA: usize = 0x0436_4000;

/// MTC doorbell register offset inside [`MTC_CONTROL_BASE_VA`].
///
/// `2` after a carrier-config commit, `4` after
/// `ipc_flush_pending_requests()` (`path_BL` §2.5, `path_CM` §4.2 D1).
pub const MTC_DOORBELL: usize = 0x008;
/// Commit acknowledgement value.
pub const MTC_DOORBELL_COMMIT: u32 = 2;
/// Flush acknowledgement value.
pub const MTC_DOORBELL_FLUSH: u32 = 4;

/// Wideband one-word mailbox data (`0xEC3640A4`), then
/// [`WB_DOORBELL`]` = (old & !0x20) | 0x20` (`path_CM` §4.2 D2).
pub const WB_MAILBOX_DATA: usize = 0x0A4;
/// Wideband mailbox control word (`0xEC364000`); bit 5 is the doorbell.
pub const WB_DOORBELL: usize = 0x000;
/// Bit 5 of [`WB_DOORBELL`].
pub const WB_DOORBELL_BIT: u32 = 1 << 5;
/// Parameter tuple index (`[20:14]`, 7-bit).
pub const WB_PARAM_INDEX: usize = 0x088;
/// Parameter tuple value.
pub const WB_PARAM_VALUE: usize = 0x08C;
/// Parameter tuple command (`1` = extra follows, `2` = none).
pub const WB_PARAM_CMD: usize = 0x090;
/// Parameter tuple extra word.
pub const WB_PARAM_EXTRA: usize = 0x098;
/// Sample-path start/stop command (`0x45` start, `0x44` stop).
pub const WB_CMD: usize = 0x03C;

/// The 0x48-byte CCS/msgr record's magic, at `+0x10`.
pub const RECORD_MAGIC: u32 = 0x0030_B134;
/// The generic submit thunk the record uses (`0xD4000290`). **[U]**: the same
/// thunk submits ordinary framebuffers, so whether this is a CCS door or a
/// messenger submit to a peer PD is not settled (`path_CM` §4.2 D4).
pub const RECORD_SUBMIT_THUNK: u32 = 0xD400_0290;

/// The largest address the offline RFFE read accepts (5 bits).
pub const RFFE_ADDR_MAX: u8 = 0x1F;

/// Proven CCS MIPI RFFE control door & SDR105 front-end constants shared with
/// `bg95-hal::sdr105` and `sim/dsp/qemu/dev/mdm9205_rf_subsys.h`.
pub mod ccs_rffe {
    /// CCS packed MIPI RFFE command register offset inside `CCS_BASE` (`PA 0x0431FD38`).
    pub const CCS_RFFE_CMD_OFF: usize = 0x1_FD38;
    /// CCS extended MIPI RFFE data/readback register offset (`PA 0x0431FD3C`).
    pub const CCS_RFFE_DATA_OFF: usize = 0x1_FD3C;
    /// CCS hardware RFFE master 0 base inside `MTC_CONTROL` (`PA 0x0431FD14`).
    pub const CCS_RFFE_M0_OFF: usize = 0x114;
    /// Stride between hardware RFFE masters 0..2 (`mdm9205_ccs.c`).
    pub const CCS_RFFE_M_STRIDE: usize = 0x1C;
    /// SDR105 MIPI RFFE USID (`0x0C`).
    pub const USID_SDR105: u8 = 0x0C;
    /// QFE APT MIPI RFFE USID (`0x0A`).
    pub const USID_QFE: u8 = 0x0A;
    /// FEM antenna switch MIPI RFFE USID (`0x0F`).
    pub const USID_FEM: u8 = 0x0F;
    /// SDR105 tuning range lower bound (699 MHz).
    pub const MIN_FREQ_HZ: u64 = 699_000_000;
    /// SDR105 tuning range upper bound (2200 MHz).
    pub const MAX_FREQ_HZ: u64 = 2_200_000_000;

    /// Pack a single MIPI RFFE transaction word for `CCS_RFFE_CMD`:
    /// `[31]=is_read, [27:24]=bus, [23:20]=usid, [19:8]=addr, [7:0]=data`.
    pub const fn pack_rffe_cmd(bus: u8, usid: u8, addr: u8, data: u8, is_read: bool) -> u32 {
        ((is_read as u32) << 31)
            | (((bus & 0xF) as u32) << 24)
            | (((usid & 0xF) as u32) << 20)
            | ((addr as u32) << 8)
            | (data as u32)
    }
}

/// One script operation, in the vocabulary the RF HAL uses.
///
/// The *names* and argument shapes are proven by the Qshrink DB
/// (`append_rffe(usid, channel, addr, data, delay)`,
/// `ssbi_rffe_issue_bytes(type, ...)`, `flush_to_script()`); the **encoding**
/// is not (`path_BL` §2.2, `path_CM` §4.3).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ScriptOp {
    /// `append_rffe`: a register write with an optional delay.
    RffeWrite {
        /// USID (bus slave id).
        usid: u8,
        /// RFFE channel.
        channel: u8,
        /// Register address (5 bits for the offline read).
        addr: u8,
        /// Value byte.
        data: u8,
        /// Delay after the write, in sequencer ticks.
        delay: u16,
    },
    /// An offline read (`rf_hal_rffe_ext_read_bytes_offline`), CCS halted.
    RffeRead {
        /// USID.
        usid: u8,
        /// RFFE channel.
        channel: u8,
        /// Register address, `<= `[`RFFE_ADDR_MAX`].
        addr: u8,
        /// Number of bytes.
        len: u8,
    },
    /// A GRFC pin write (the third front-end of the same switch).
    GrfcWrite {
        /// GRFC id.
        id: u8,
        /// Value.
        value: u8,
    },
    /// A sequencer delay.
    Delay {
        /// Ticks.
        ticks: u16,
    },
    /// An MTC doorbell (`2` or `4`).
    Doorbell {
        /// Doorbell value.
        value: u8,
    },
    /// The `0x48`-byte record submit (magic [`RECORD_MAGIC`]).
    Record {
        /// Record opcode, as the 0x2C/0x48 family uses it.
        opcode: u8,
    },
}

/// Capacity of [`Sdr105Script`] — enough for a PLL write sequence in the API's
/// own terms; the real limit is the 700-byte `+QNVFC` chain, which is a
/// different vehicle.
pub const SCRIPT_MAX_OPS: usize = 32;

/// A script under construction: the operations, not their encoding.
#[derive(Clone, Copy, Debug)]
pub struct Sdr105Script {
    ops: [Option<ScriptOp>; SCRIPT_MAX_OPS],
    len: usize,
}

impl Default for Sdr105Script {
    fn default() -> Self {
        Self::new()
    }
}

impl Sdr105Script {
    /// An empty script.
    pub const fn new() -> Self {
        Self {
            ops: [None; SCRIPT_MAX_OPS],
            len: 0,
        }
    }

    /// Append an operation. Rejects a read address above `0x1f` and a full
    /// builder.
    pub fn push(&mut self, op: ScriptOp) -> RfResult<()> {
        if let ScriptOp::RffeRead { addr, .. } = op {
            if addr > RFFE_ADDR_MAX {
                return Err(RfError::BadArgument);
            }
        }
        if self.len == SCRIPT_MAX_OPS {
            return Err(RfError::BadArgument);
        }
        self.ops[self.len] = Some(op);
        self.len += 1;
        Ok(())
    }

    /// Convenience: a write with no delay.
    pub fn write(&mut self, usid: u8, channel: u8, addr: u8, data: u8) -> RfResult<()> {
        self.push(ScriptOp::RffeWrite {
            usid,
            channel,
            addr,
            data,
            delay: 0,
        })
    }

    /// Number of operations.
    pub const fn len(&self) -> usize {
        self.len
    }

    /// True when no operation was added.
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// The operation at `index`.
    pub fn get(&self, index: usize) -> Option<ScriptOp> {
        if index < self.len {
            self.ops[index]
        } else {
            None
        }
    }

    /// Encode the script into the sequencer's word stream.
    ///
    /// **Always** [`RfError::Unsupported`] in this build: the A2 program format
    /// is not in any held image (`path_CM` §4.3 — 0 accesses to `A2_MEM`
    /// `0xEC322000` in either DSP image or the 83 held `0xD4` pages). The
    /// method exists so the call site and the failure are explicit, rather than
    /// a guessed encoding hidden in a driver.
    pub fn try_encode(&self, _out: &mut [u32]) -> RfResult<usize> {
        Err(RfError::Unsupported)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_doors_are_the_held_values() {
        // path_CM §4.2 D1–D5 / path_BL §2.5.
        assert_eq!(MTC_DOORBELL, 0x008);
        assert_eq!(MTC_DOORBELL_COMMIT, 2);
        assert_eq!(MTC_DOORBELL_FLUSH, 4);
        assert_eq!(WB_MAILBOX_DATA, 0x0A4);
        assert_eq!(WB_DOORBELL, 0x000);
        assert_eq!(WB_DOORBELL_BIT, 0x20);
        assert_eq!(WB_PARAM_INDEX, 0x088);
        assert_eq!(WB_PARAM_VALUE, 0x08C);
        assert_eq!(WB_PARAM_CMD, 0x090);
        assert_eq!(WB_PARAM_EXTRA, 0x098);
        assert_eq!(WB_CMD, 0x03C);
        assert_eq!(RECORD_MAGIC, 0x0030_B134);
        assert_eq!(RECORD_SUBMIT_THUNK, 0xD400_0290);
        // The VA → PA delta is the MSS_TOP base 0x04000000 vs 0xEC000000.
        assert_eq!(CCS_BASE_VA - CCS_BASE_PA, 0xE800_0000);
        assert_eq!(A2_MEM_BASE_VA - A2_MEM_BASE_PA, 0xE800_0000);
    }

    #[test]
    fn a_read_address_is_five_bits() {
        let mut s = Sdr105Script::new();
        assert_eq!(
            s.push(ScriptOp::RffeRead {
                usid: 0,
                channel: 0,
                addr: 0x20,
                len: 1
            }),
            Err(RfError::BadArgument)
        );
        assert_eq!(
            s.push(ScriptOp::RffeRead {
                usid: 0,
                channel: 0,
                addr: 0x1F,
                len: 4
            }),
            Ok(())
        );
        assert_eq!(s.len(), 1);
    }

    #[test]
    fn the_builder_keeps_order_and_bounds() {
        let mut s = Sdr105Script::new();
        s.write(1, 2, 3, 4).unwrap();
        s.push(ScriptOp::Delay { ticks: 10 }).unwrap();
        assert_eq!(s.len(), 2);
        assert_eq!(
            s.get(0),
            Some(ScriptOp::RffeWrite {
                usid: 1,
                channel: 2,
                addr: 3,
                data: 4,
                delay: 0
            })
        );
        assert_eq!(s.get(1), Some(ScriptOp::Delay { ticks: 10 }));
        assert_eq!(s.get(2), None);
        for _ in 2..SCRIPT_MAX_OPS {
            s.push(ScriptOp::Delay { ticks: 1 }).unwrap();
        }
        assert_eq!(s.push(ScriptOp::Delay { ticks: 1 }), Err(RfError::BadArgument));
    }

    #[test]
    fn encoding_is_refused_not_guessed() {
        // path_CM §4.3: the A2 program format is not in any held image.
        let mut s = Sdr105Script::new();
        s.write(0, 0, 0x1f, 0x5a).unwrap();
        let mut out = [0u32; 8];
        assert_eq!(s.try_encode(&mut out), Err(RfError::Unsupported));
        assert_eq!(out, [0u32; 8], "a failed encode must not write guesses");
    }

    #[test]
    fn ccs_rffe_word_packing_matches_rf_subsys_contract() {
        let w = ccs_rffe::pack_rffe_cmd(0, ccs_rffe::USID_SDR105, 0x10, 0xBE, false);
        assert_eq!(w, 0x00C0_10BE);
        let r = ccs_rffe::pack_rffe_cmd(1, ccs_rffe::USID_FEM, 0x00, 0x00, true);
        assert_eq!(r, 0x81F0_0000);
        assert_eq!(CCS_BASE_PA + ccs_rffe::CCS_RFFE_CMD_OFF, 0x0431_FD38);
    }
}
