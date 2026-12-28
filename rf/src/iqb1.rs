//! The A7→host wire header (`IQB1`): 56 bytes, one per 4088-byte HSU message.
//!
//! Evidence: `path_BY` §1.1 (the table), `path_CK` §2 (the exact header the
//! live A7 consumer writes), `sdr_tools/iq_stream_proto.py` (the codec). The
//! payload is `block_bytes - 56` bytes; at 16SC that is 1008 pairs = 131.2 µs
//! at 7.6833 MSa/s (`path_BY` §1.4).
//!
//! `4088 = 8 * 511` is deliberate: it is never a multiple of 512, so every
//! message ends in a short packet and the UDC completes one bulk transfer per
//! block. Above ~4 KiB the stock path falls off a 12× cliff (`path_BO` §2).
//!
//! No payload CRC: the USB link layer CRCs every packet and the ring carries
//! its own block CRC; a per-block CRC in the ~6900/s hot path costs the A7
//! budget it does not have (`path_BY` §1.1).

use crate::error::{RfError, RfResult};
use crate::format::FormatWord;

/// `'IQB1'` little-endian.
pub const IQB1_MAGIC: u32 = 0x3142_5149;
/// The block header is 56 bytes.
pub const IQB1_HDR_BYTES: usize = 56;
/// The largest message the stock HSU path carries fast (`path_BO` §0).
pub const IQB1_MAX_BLOCK: usize = 4088;
/// Payload bytes in a full 4088-byte 16SC block.
pub const IQB1_PAYLOAD_MAX: usize = IQB1_MAX_BLOCK - IQB1_HDR_BYTES;

/// `ts` is a real device stamp (19.2 MHz `CNTVCT`).
pub const FLAG_TS_VALID: u16 = 1 << 0;
/// First block of a run; `seq` restarts here.
pub const FLAG_RUN_START: u16 = 1 << 1;
/// The producer knows samples were lost before this block.
pub const FLAG_GAP_BEFORE: u16 = 1 << 2;
/// The ring overflowed at least once since `RUN_START` (sticky).
pub const FLAG_RING_OVF: u16 = 1 << 3;
/// The producer is a simulator, not RF.
pub const FLAG_SIM: u16 = 1 << 4;
/// The block repeats/synthesises IQ (burst loop).
pub const FLAG_REPEAT: u16 = 1 << 5;
/// DSP restart / retune / channel change.
pub const FLAG_DISCONT: u16 = 1 << 6;
/// Last block of a run; may be shorter than 4088 bytes.
pub const FLAG_SHORT: u16 = 1 << 7;

/// One decoded `IQB1` header (magic/version/hdr_bytes are constants and are
/// checked by [`IqB1Header::parse`], not carried).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IqB1Header {
    /// Block counter, +1 per transmitted block.
    pub seq: u32,
    /// Total block bytes including this header (56..=4088).
    pub block_bytes: u32,
    /// I/Q pairs in the payload.
    pub nsamples: u32,
    /// The ring `format` word (sample format / decimation / kHz).
    pub format: u32,
    /// See the `FLAG_*` constants.
    pub flags: u16,
    /// Device monotonic ticks at transmit (19.2 MHz), 0 = unknown.
    pub ts: u64,
    /// Centre frequency of the samples, Hz (0 = unknown).
    pub freq_hz: u32,
    /// RF sample rate, Hz.
    pub fs_hz: u32,
    /// A7 snapshot of the producer byte counter.
    pub ring_head: u32,
    /// A7 snapshot of its own byte counter.
    pub ring_tail: u32,
    /// DSP ring overflow counter (blocks, low 16, wraps).
    pub ring_ovf: u16,
}

impl IqB1Header {
    /// Build a data-block header and derive `nsamples` from `format`.
    pub fn new_data(
        seq: u32,
        block_bytes: u32,
        format: FormatWord,
        flags: u16,
        ts: u64,
        freq_hz: u32,
        fs_hz: u32,
    ) -> RfResult<Self> {
        let nsamples = Self::samples_for(block_bytes, format)?;
        let h = Self {
            seq,
            block_bytes,
            nsamples,
            format: format.0,
            flags,
            ts,
            freq_hz,
            fs_hz,
            ring_head: 0,
            ring_tail: 0,
            ring_ovf: 0,
        };
        h.validate()?;
        Ok(h)
    }

    /// Payload pairs for a block size and a format.
    pub fn samples_for(block_bytes: u32, format: FormatWord) -> RfResult<u32> {
        let bpp = format
            .bytes_per_pair()
            .ok_or(RfError::BadFormat)? as u32;
        if block_bytes as usize > IQB1_MAX_BLOCK || block_bytes as usize <= IQB1_HDR_BYTES {
            return Err(RfError::BadArgument);
        }
        let payload = block_bytes - IQB1_HDR_BYTES as u32;
        if payload % bpp != 0 {
            return Err(RfError::BadArgument);
        }
        Ok(payload / bpp)
    }

    /// Payload bytes for this header.
    pub const fn payload_bytes(&self) -> u32 {
        self.block_bytes - IQB1_HDR_BYTES as u32
    }

    /// The decoded format word.
    pub const fn format_word(&self) -> FormatWord {
        FormatWord(self.format)
    }

    /// Serialise to the 56-byte wire header (CRC included).
    pub fn pack(&self) -> [u8; IQB1_HDR_BYTES] {
        let mut b = [0u8; IQB1_HDR_BYTES];
        b[0x00..0x04].copy_from_slice(&IQB1_MAGIC.to_le_bytes());
        b[0x04..0x06].copy_from_slice(&1u16.to_le_bytes());
        b[0x06..0x08].copy_from_slice(&(IQB1_HDR_BYTES as u16).to_le_bytes());
        b[0x08..0x0C].copy_from_slice(&self.seq.to_le_bytes());
        b[0x0C..0x10].copy_from_slice(&self.block_bytes.to_le_bytes());
        b[0x10..0x14].copy_from_slice(&self.nsamples.to_le_bytes());
        b[0x14..0x18].copy_from_slice(&self.format.to_le_bytes());
        b[0x18..0x1C].copy_from_slice(&(self.flags as u32).to_le_bytes());
        b[0x1C..0x24].copy_from_slice(&self.ts.to_le_bytes());
        b[0x24..0x28].copy_from_slice(&self.freq_hz.to_le_bytes());
        b[0x28..0x2C].copy_from_slice(&self.fs_hz.to_le_bytes());
        b[0x2C..0x30].copy_from_slice(&self.ring_head.to_le_bytes());
        b[0x30..0x34].copy_from_slice(&self.ring_tail.to_le_bytes());
        b[0x34..0x36].copy_from_slice(&self.ring_ovf.to_le_bytes());
        let crc = crc16_x25(&b[..0x36]);
        b[0x36..0x38].copy_from_slice(&crc.to_le_bytes());
        b
    }

    /// Parse and validate the 56-byte header.
    pub fn parse(b: &[u8]) -> RfResult<Self> {
        if b.len() < IQB1_HDR_BYTES {
            return Err(RfError::BadArgument);
        }
        if u32::from_le_bytes([b[0], b[1], b[2], b[3]]) != IQB1_MAGIC {
            return Err(RfError::BadHeader);
        }
        if u16::from_le_bytes([b[4], b[5]]) != 1
            || u16::from_le_bytes([b[6], b[7]]) as usize != IQB1_HDR_BYTES
        {
            return Err(RfError::BadHeader);
        }
        let crc = u16::from_le_bytes([b[0x36], b[0x37]]);
        if crc16_x25(&b[..0x36]) != crc {
            return Err(RfError::BadHeader);
        }
        let h = Self {
            seq: u32::from_le_bytes([b[0x08], b[0x09], b[0x0A], b[0x0B]]),
            block_bytes: u32::from_le_bytes([b[0x0C], b[0x0D], b[0x0E], b[0x0F]]),
            nsamples: u32::from_le_bytes([b[0x10], b[0x11], b[0x12], b[0x13]]),
            format: u32::from_le_bytes([b[0x14], b[0x15], b[0x16], b[0x17]]),
            flags: u16::from_le_bytes([b[0x18], b[0x19]]),
            ts: u64::from_le_bytes([
                b[0x1C], b[0x1D], b[0x1E], b[0x1F], b[0x20], b[0x21], b[0x22], b[0x23],
            ]),
            freq_hz: u32::from_le_bytes([b[0x24], b[0x25], b[0x26], b[0x27]]),
            fs_hz: u32::from_le_bytes([b[0x28], b[0x29], b[0x2A], b[0x2B]]),
            ring_head: u32::from_le_bytes([b[0x2C], b[0x2D], b[0x2E], b[0x2F]]),
            ring_tail: u32::from_le_bytes([b[0x30], b[0x31], b[0x32], b[0x33]]),
            ring_ovf: u16::from_le_bytes([b[0x34], b[0x35]]),
        };
        h.validate()?;
        Ok(h)
    }

    /// Cross-check the size/format/`nsamples` triple.
    pub fn validate(&self) -> RfResult<()> {
        if self.block_bytes as usize > IQB1_MAX_BLOCK
            || self.block_bytes as usize <= IQB1_HDR_BYTES
            || self.block_bytes % 4 != 0
        {
            return Err(RfError::BadArgument);
        }
        if self.nsamples != Self::samples_for(self.block_bytes, self.format_word())? {
            return Err(RfError::BadFormat);
        }
        Ok(())
    }
}

/// CRC-16/X-25: poly `0x1021` reflected (`0x8408`), init `0xFFFF`, xorout
/// `0xFFFF`. The same CRC as `sdr_tools/qdiag.crc16` and the ring's `crc16`
/// field (`path_BY` §1.1, `path_BN` §3).
pub fn crc16_x25(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        crc ^= b as u16;
        for _ in 0..8 {
            if crc & 1 != 0 {
                crc = (crc >> 1) ^ 0x8408;
            } else {
                crc >>= 1;
            }
        }
    }
    !crc
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fmt() -> FormatWord {
        FormatWord(0x0100_1E03)
    }

    fn hdr() -> IqB1Header {
        let mut h = IqB1Header::new_data(
            7,
            IQB1_MAX_BLOCK as u32,
            fmt(),
            FLAG_TS_VALID,
            0x0102_0304_0506_0708,
            946_000_000,
            7_683_000,
        )
        .unwrap();
        h.ring_head = 0x4000;
        h.ring_tail = 0x3000;
        h.ring_ovf = 2;
        h
    }

    #[test]
    fn crc_is_x25() {
        assert_eq!(crc16_x25(b"123456789"), 0x906E);
        // init 0xFFFF, no bytes, xorout 0xFFFF -> 0 (the X-25 residue).
        assert_eq!(crc16_x25(b""), 0x0000);
    }

    #[test]
    fn a_full_block_is_1008_pairs_and_not_a_512_multiple() {
        let h = hdr();
        assert_eq!(h.nsamples, 1008);
        assert_eq!(h.payload_bytes(), 4032);
        assert_eq!(IQB1_PAYLOAD_MAX, 4032);
        assert_eq!(IQB1_MAX_BLOCK % 512, 504);
        assert_eq!(h.format_word(), fmt());
    }

    #[test]
    fn pack_parse_round_trip() {
        let h = hdr();
        let b = h.pack();
        assert_eq!(b.len(), 56);
        assert_eq!(&b[0..4], b"IQB1");
        assert_eq!(IqB1Header::parse(&b).unwrap(), h);
        // The CRC covers 0x00..0x35.
        assert_eq!(
            u16::from_le_bytes([b[0x36], b[0x37]]),
            crc16_x25(&b[..0x36])
        );
    }

    #[test]
    fn a_corrupt_header_is_refused() {
        let mut b = hdr().pack();
        b[0x08] ^= 1; // seq
        assert_eq!(IqB1Header::parse(&b), Err(RfError::BadHeader));
        let mut b = hdr().pack();
        b[0] = b'X';
        assert_eq!(IqB1Header::parse(&b), Err(RfError::BadHeader));
        assert_eq!(IqB1Header::parse(&[0u8; 10]), Err(RfError::BadArgument));
    }

    #[test]
    fn nsamples_must_match_the_format() {
        let mut h = hdr();
        h.nsamples = 1007;
        assert_eq!(h.validate(), Err(RfError::BadFormat));
        // 8-bit packs 2016 pairs in the same block.
        let h8 = IqB1Header::new_data(
            0,
            IQB1_MAX_BLOCK as u32,
            FormatWord::new(3, 0, 7683),
            0,
            0,
            0,
            0,
        )
        .unwrap();
        assert_eq!(h8.nsamples, 2016);
        // 4034 payload is not a multiple of 4.
        assert_eq!(
            IqB1Header::new_data(0, 4090, fmt(), 0, 0, 0, 0),
            Err(RfError::BadArgument)
        );
    }

    #[test]
    fn the_flags_are_the_documented_bits() {
        assert_eq!(FLAG_TS_VALID, 1);
        assert_eq!(FLAG_RUN_START, 2);
        assert_eq!(FLAG_GAP_BEFORE, 4);
        assert_eq!(FLAG_RING_OVF, 8);
        assert_eq!(FLAG_SIM, 16);
        assert_eq!(FLAG_REPEAT, 32);
        assert_eq!(FLAG_DISCONT, 64);
        assert_eq!(FLAG_SHORT, 128);
    }
}
