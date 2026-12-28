//! Byte-level conformance vectors shared by the DSP, A7 and host.
//!
//! The reference implementations are `sdr_tools/smem_ring.py` (ring header) and
//! `sdr_tools/iq_stream_proto.py` (IQB1). The vectors below were produced by
//! those scripts on 2026-11-30 and are pinned here so a firmware-side
//! reimplementation (W3 `a7/bg95-a7/src/smem_ring.rs`, W4
//! `dsp/bg95-dsp/src/ring.rs`, or any future port) can be diffed against the
//! single definition without a device:
//!
//! ```sh
//! python3 -c "import sys; sys.path.insert(0,'sdr_tools'); \
//!   import smem_ring as s; print(s.build_header(0x25D10,0x10000, \
//!   s.format_word(1,0,7683), 0x1000).hex())"
//! ```
//!
//! The two vectors are:
//!
//! * ring header at `SMEM+0x25D10`, size `0x10000`, format `0x01001E03`,
//!   block `0x1000`, all counters zero;
//! * IQB1 block, `seq = 0`, 4088 B, 1008 pairs, format `0x01001E03`,
//!   `TS_VALID`, `ts = 0`, `freq = 0`, `fs = 7_683_000`, ring snapshot zero.
//!
//! A second IQB1 vector carries a non-zero `ts`, `freq`, ring snapshot and
//! `seq` so a byte-order mistake in those fields cannot hide.

use bg95_rf::format::FormatWord;
use bg95_rf::iqb1::{IqB1Header, FLAG_TS_VALID, IQB1_MAX_BLOCK};
use bg95_rf::ring::{RingHeader, HEADER_WORDS, MAGIC, VERSION};
use bg95_rf::smem;

/// The 12 words `smem_ring.build_header(0x25D10, 0x10000, 0x01001E03, 0x1000)`
/// emits.
const RING_WORDS: [u32; HEADER_WORDS] = [
    0x4E52_4951, // magic 'IQRN'
    0x0000_0001, // version
    0x0002_5E10, // base_off = ring_off + 0x100
    0x0001_0000, // size
    0x0000_0000, // head
    0x0000_0000, // tail
    0x0000_0000, // seq
    0x0100_1E03, // format: 16SC, no decim, 7683 kHz
    0x0000_0000, // overflow
    0x0000_1000, // block_bytes
    0x0000_0000, // crc16
    0x0000_0000, // reserved
];

/// `bytes.fromhex()` of the same header.
const RING_BYTES: [u8; 48] = [
    0x51, 0x49, 0x52, 0x4E, 0x01, 0x00, 0x00, 0x00, 0x10, 0x5E, 0x02, 0x00, 0x00, 0x00, 0x01,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x1E,
    0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00,
];

fn words_to_bytes(words: &[u32; HEADER_WORDS]) -> [u8; 48] {
    let mut out = [0u8; 48];
    for (i, w) in words.iter().enumerate() {
        out[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
    }
    out
}

#[test]
fn ring_header_words_match_smem_ring_py() {
    assert_eq!(RING_WORDS[0], MAGIC);
    assert_eq!(RING_WORDS[1], VERSION);
    assert_eq!(RING_WORDS[2] as usize, smem::RING_OFF + smem::DATA_OFF);
    assert_eq!(RING_WORDS[3] as usize, smem::DATA_SIZE);
    assert_eq!(RING_WORDS[7], FormatWord(0x0100_1E03).0);

    let h = RingHeader::decode(&RING_WORDS);
    assert_eq!(h.encode(), RING_WORDS);
    h.validate(smem::RING_OFF).unwrap();
    assert_eq!(words_to_bytes(&h.encode()), RING_BYTES);
}

#[test]
fn ring_offsets_are_the_three_views() {
    assert_eq!(smem::RING_OFF, 0x25_D10);
    assert_eq!(smem::header_pa(), 0x81E7_7D10);
    assert_eq!(smem::data_pa(), 0x81E7_7E10);
    assert_eq!(smem::header_a7(), 0x019A_5D10);
    assert_eq!(smem::data_a7(), 0x019A_5E10);
    assert_eq!(smem::header_dsp(), 0xEC52_5D10);
    assert_eq!(smem::data_dsp(), 0xEC52_5E10);
}

/// IQB1, `seq = 0`, all-zero payload header, `fs = 7_683_000`.
///
/// Reproduced with
/// `iq_stream_proto.pack_block(bytes(4032), seq=0, ts=0, freq_hz=0,
/// fs_hz=7_683_000, fmt=smem_ring.format_word(1,0,7683), flags=FLAG_TS_VALID)`.
const IQB1_ZERO: [u8; 56] = [
    0x49, 0x51, 0x42, 0x31, // magic 'IQB1'
    0x01, 0x00, // version 1
    0x38, 0x00, // hdr_bytes 56
    0x00, 0x00, 0x00, 0x00, // seq 0
    0xF8, 0x0F, 0x00, 0x00, // block_bytes 4088
    0xF0, 0x03, 0x00, 0x00, // nsamples 1008
    0x03, 0x1E, 0x00, 0x01, // format 0x01001E03
    0x01, 0x00, 0x00, 0x00, // flags TS_VALID
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // ts 0
    0x00, 0x00, 0x00, 0x00, // freq_hz 0
    0xB8, 0x3B, 0x75, 0x00, // fs_hz 7_683_000
    0x00, 0x00, 0x00, 0x00, // ring_head 0
    0x00, 0x00, 0x00, 0x00, // ring_tail 0
    0x00, 0x00, // ring_ovf 0
    0xA0, 0x50, // crc16/X-25 0x50a0
];

/// IQB1 with a non-zero `seq`, `ts`, `freq` and ring snapshot.
const IQB1_LIVE: [u8; 56] = [
    0x49, 0x51, 0x42, 0x31, 0x01, 0x00, 0x38, 0x00, 0x07, 0x00, 0x00, 0x00, 0xF8, 0x0F, 0x00,
    0x00, 0xF0, 0x03, 0x00, 0x00, 0x03, 0x1E, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x08, 0x07,
    0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x80, 0xD0, 0x62, 0x38, 0xB8, 0x3B, 0x75, 0x00, 0x00,
    0x40, 0x00, 0x00, 0x00, 0x30, 0x00, 0x00, 0x02, 0x00, 0x6B, 0x91,
];

#[test]
fn iqb1_bytes_match_iq_stream_proto_py() {
    let h = IqB1Header {
        seq: 0,
        block_bytes: IQB1_MAX_BLOCK as u32,
        nsamples: 1008,
        format: 0x0100_1E03,
        flags: FLAG_TS_VALID,
        ts: 0,
        freq_hz: 0,
        fs_hz: 7_683_000,
        ring_head: 0,
        ring_tail: 0,
        ring_ovf: 0,
    };
    assert_eq!(h.pack(), IQB1_ZERO);
    assert_eq!(IqB1Header::parse(&IQB1_ZERO).unwrap(), h);
}

#[test]
fn iqb1_live_bytes_match_iq_stream_proto_py() {
    let h = IqB1Header {
        seq: 7,
        block_bytes: IQB1_MAX_BLOCK as u32,
        nsamples: 1008,
        format: 0x0100_1E03,
        flags: FLAG_TS_VALID,
        ts: 0x0102_0304_0506_0708,
        freq_hz: 946_000_000,
        fs_hz: 7_683_000,
        ring_head: 0x4000,
        ring_tail: 0x3000,
        ring_ovf: 2,
    };
    assert_eq!(h.pack(), IQB1_LIVE);
    assert_eq!(IqB1Header::parse(&IQB1_LIVE).unwrap(), h);
}
