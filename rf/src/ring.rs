//! The `IQRN` shared ring: the 12-word header, the producer and the consumer.
//!
//! This is the executable form of `path_BN` §3 and `sdr_tools/smem_ring.py`
//! (`HDR_FMT = '<12I'`). The runtime copies live in
//! `a7/bg95-a7/src/smem_ring.rs` (consumer, W3) and `dsp/bg95-dsp/src/ring.rs`
//! (producer, W4); the vectors in `tests/conformance.rs` are what keeps all
//! three byte-identical.
//!
//! ```text
//! off  field        meaning
//! 0x00 magic        0x4e524951 'IQRN'
//! 0x04 version      1
//! 0x08 base_off     SMEM offset of the data area (= ring_off + 0x100)
//! 0x0c size         data area bytes, power of two, >= 0x1000
//! 0x10 head         producer byte counter, monotonic (mod 2^32)
//! 0x14 tail         consumer byte counter; ONLY the consumer writes it
//! 0x18 seq          producer: completed blocks
//! 0x1c format       bits27:24 sample format, 23:16 decimation, 15:0 kHz
//! 0x20 overflow     producer: blocks dropped because the ring was full
//! 0x24 block_bytes  bytes per block (one seq increment)
//! 0x28 crc16        CRC16/X-25 of the last block (0 = not computed)
//! 0x2c reserved
//! ```
//!
//! Ordering (both views are uncached, no cache maintenance):
//! producer `data stores -> fence -> head += n -> fence -> seq += 1`; consumer
//! `h = head -> copy -> fence -> tail = h` (tail is the only word it writes).
//! Overflow policy is drop-newest, whole blocks: `head` never advances over a
//! partial block, so the consumer can never read a torn block.
//!
//! There is **no `unsafe` here**: the memory is behind [`RingMem`], which a
//! firmware implements over volatile loads/stores. `MemRing` is a plain-RAM
//! implementation for host tests.

use crate::error::{RfError, RfResult};
use crate::format::FormatWord;
use crate::smem;

/// `'IQRN'` as the little-endian u32 the contract compares (`QIRN` in bytes).
pub const MAGIC: u32 = 0x4E52_4951;
/// Header version.
pub const VERSION: u32 = 1;
/// The header is 12 LE u32 (0x30 bytes) in a 0x100-byte page.
pub const HEADER_WORDS: usize = 12;
/// Used header bytes.
pub const HEADER_BYTES: usize = HEADER_WORDS * 4;
/// The header lives in a whole 0x100-byte page (reserved, not used).
pub const HEADER_PAGE: usize = 0x100;

const W_MAGIC: usize = 0;
const W_VERSION: usize = 1;
const W_BASE_OFF: usize = 2;
const W_SIZE: usize = 3;
const W_HEAD: usize = 4;
const W_TAIL: usize = 5;
const W_SEQ: usize = 6;
const W_FORMAT: usize = 7;
const W_OVERFLOW: usize = 8;
const W_BLOCK_BYTES: usize = 9;
const W_CRC16: usize = 10;
const W_RESERVED: usize = 11;

/// The 12 header words, decoded.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RingHeader {
    /// `0x4e524951`.
    pub magic: u32,
    /// 1.
    pub version: u32,
    /// SMEM offset of the data area.
    pub base_off: u32,
    /// Data area bytes (power of two).
    pub size: u32,
    /// Producer byte counter.
    pub head: u32,
    /// Consumer byte counter (consumer-owned).
    pub tail: u32,
    /// Producer completed blocks.
    pub seq: u32,
    /// See [`FormatWord`].
    pub format: u32,
    /// Producer dropped-block counter.
    pub overflow: u32,
    /// Bytes per block (one `seq` increment).
    pub block_bytes: u32,
    /// CRC16/X-25 of the last completed block, 0 = not computed.
    pub crc16: u32,
    /// Reserved, zero.
    pub reserved: u32,
}

impl RingHeader {
    /// Decode the 12 words in contract order.
    pub const fn decode(w: &[u32; HEADER_WORDS]) -> Self {
        Self {
            magic: w[W_MAGIC],
            version: w[W_VERSION],
            base_off: w[W_BASE_OFF],
            size: w[W_SIZE],
            head: w[W_HEAD],
            tail: w[W_TAIL],
            seq: w[W_SEQ],
            format: w[W_FORMAT],
            overflow: w[W_OVERFLOW],
            block_bytes: w[W_BLOCK_BYTES],
            crc16: w[W_CRC16],
            reserved: w[W_RESERVED],
        }
    }

    /// Encode the header in contract order.
    pub const fn encode(&self) -> [u32; HEADER_WORDS] {
        [
            self.magic,
            self.version,
            self.base_off,
            self.size,
            self.head,
            self.tail,
            self.seq,
            self.format,
            self.overflow,
            self.block_bytes,
            self.crc16,
            self.reserved,
        ]
    }

    /// The decoded format word.
    pub const fn format_word(&self) -> FormatWord {
        FormatWord(self.format)
    }

    /// Bytes the consumer has not read (`head - tail`, clamped to `size`).
    pub const fn available(&self) -> u32 {
        let a = self.head.wrapping_sub(self.tail);
        if a > self.size {
            self.size
        } else {
            a
        }
    }

    /// Check the header against a ring placed at `ring_off`.
    pub fn validate(&self, ring_off: usize) -> RfResult<()> {
        if self.magic != MAGIC || self.version != VERSION {
            return Err(RfError::BadHeader);
        }
        if self.size < 0x1000 || !self.size.is_power_of_two() {
            return Err(RfError::BadHeader);
        }
        if self.base_off as usize != ring_off + smem::DATA_OFF {
            return Err(RfError::BadHeader);
        }
        if self.block_bytes == 0
            || self.block_bytes > self.size
            || self.block_bytes % 4 != 0
        {
            return Err(RfError::BadHeader);
        }
        smem::check_dsp_alias(ring_off, self.size as usize)
    }
}

/// The memory a ring lives in.
///
/// A firmware implementation wraps the DSP/A7 volatile load/store; `MemRing`
/// below is plain RAM. `write_data`/`read_data` take an offset *inside the data
/// area* (0..size), not a SMEM offset.
pub trait RingMem {
    /// Load one header word (index 0..11).
    fn load_word(&self, index: usize) -> u32;
    /// Store one header word.
    fn store_word(&mut self, index: usize, value: u32);
    /// Copy `bytes` to `data[offset..]`.
    fn write_data(&mut self, offset: usize, bytes: &[u8]);
    /// Copy `data[offset..offset+out.len()]` into `out`.
    fn read_data(&self, offset: usize, out: &mut [u8]);
    /// The contract's `dmb`: data visible before the index store. On the host
    /// this is a compiler fence; on Hexagon it is `barrier` (not `syncht`).
    fn fence(&mut self);
}

/// Plain-RAM [`RingMem`] for host tests and the A7/DSP host models.
#[derive(Clone)]
pub struct MemRing<const N: usize> {
    words: [u32; HEADER_WORDS],
    data: [u8; N],
    fences: u32,
}

impl<const N: usize> MemRing<N> {
    /// A zeroed ring. `N` must be a power of two for a valid header.
    pub const fn new() -> Self {
        Self {
            words: [0; HEADER_WORDS],
            data: [0; N],
            fences: 0,
        }
    }
    /// The raw data area (test assertions only).
    pub fn data(&self) -> &[u8] {
        &self.data
    }
    /// Number of fences the code under test performed.
    pub const fn fences(&self) -> u32 {
        self.fences
    }
}

impl<const N: usize> Default for MemRing<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> RingMem for MemRing<N> {
    fn load_word(&self, index: usize) -> u32 {
        self.words[index]
    }
    fn store_word(&mut self, index: usize, value: u32) {
        self.words[index] = value;
    }
    fn write_data(&mut self, offset: usize, bytes: &[u8]) {
        self.data[offset..offset + bytes.len()].copy_from_slice(bytes);
    }
    fn read_data(&self, offset: usize, out: &mut [u8]) {
        out.copy_from_slice(&self.data[offset..offset + out.len()]);
    }
    fn fence(&mut self) {
        self.fences += 1;
    }
}

/// The DSP-side producer.
///
/// `new` validates the placement and sizes; `init` publishes a fresh header;
/// `adopt` keeps a live header the A7 (or the previous boot's DSP) wrote.
pub struct RingProducer<M: RingMem> {
    mem: M,
    ring_off: usize,
    data_size: usize,
    block_bytes: usize,
    format: FormatWord,
}

impl<M: RingMem> RingProducer<M> {
    /// Configure a producer for a ring at `ring_off` with `data_size` bytes.
    ///
    /// `block_bytes` is one `seq` increment (one ring block). The placement
    /// must stay inside the DSP alias (`smem::check_dsp_alias`).
    pub fn new(
        mem: M,
        ring_off: usize,
        data_size: usize,
        block_bytes: usize,
        format: FormatWord,
    ) -> RfResult<Self> {
        Self::check(ring_off, data_size, block_bytes)?;
        Ok(Self {
            mem,
            ring_off,
            data_size,
            block_bytes,
            format,
        })
    }

    fn check(ring_off: usize, data_size: usize, block_bytes: usize) -> RfResult<()> {
        if data_size < 0x1000 || !data_size.is_power_of_two() {
            return Err(RfError::BadArgument);
        }
        if block_bytes == 0 || block_bytes > data_size || block_bytes % 4 != 0 {
            return Err(RfError::BadArgument);
        }
        if ring_off % 4 != 0 {
            return Err(RfError::BadArgument);
        }
        smem::check_dsp_alias(ring_off, data_size)
    }

    /// Publish a fresh header (counters zero, `magic` last so a consumer can
    /// never lock on to a half-written header).
    pub fn init(&mut self) {
        let h = RingHeader {
            magic: MAGIC,
            version: VERSION,
            base_off: (self.ring_off + smem::DATA_OFF) as u32,
            size: self.data_size as u32,
            head: 0,
            tail: 0,
            seq: 0,
            format: self.format.0,
            overflow: 0,
            block_bytes: self.block_bytes as u32,
            crc16: 0,
            reserved: 0,
        };
        let words = h.encode();
        for (i, w) in words.iter().enumerate().skip(1) {
            self.mem.store_word(i, *w);
        }
        self.mem.fence();
        self.mem.store_word(W_MAGIC, words[W_MAGIC]);
    }

    /// Adopt a live header (keep `head`/`tail`/`seq`/`overflow`), or publish a
    /// new one if there is none.
    pub fn adopt_or_init(&mut self) -> RfResult<RingHeader> {
        match self.snapshot() {
            Ok(h) => {
                self.data_size = h.size as usize;
                self.block_bytes = h.block_bytes as usize;
                self.format = FormatWord(h.format);
                Ok(h)
            }
            Err(_) => {
                self.init();
                self.snapshot()
            }
        }
    }

    /// Read and validate the header.
    pub fn snapshot(&self) -> RfResult<RingHeader> {
        let mut w = [0u32; HEADER_WORDS];
        for (i, v) in w.iter_mut().enumerate() {
            *v = self.mem.load_word(i);
        }
        let h = RingHeader::decode(&w);
        h.validate(self.ring_off)?;
        Ok(h)
    }

    /// True when a valid header is already published.
    pub fn is_live(&self) -> bool {
        self.snapshot().is_ok()
    }

    /// Publish one whole block.
    ///
    /// On a full ring the block is **dropped** (drop-newest): `overflow` is
    /// incremented and `Err(Overflow)` is returned; `head` and `seq` do not
    /// move. Any other error means the header did not match the producer's
    /// configuration.
    pub fn publish(&mut self, block: &[u8]) -> RfResult<()> {
        if block.len() != self.block_bytes {
            return Err(RfError::BadArgument);
        }
        self.publish_slot(block, 0)
    }

    /// Publish one block while writing only `payload` at `payload_off` inside
    /// it.
    ///
    /// This is the A7 slot layout: a 4096-byte ring block whose first 56 bytes
    /// are the `IQB1` header the **A7** writes after the producer publishes,
    /// followed by 4032 bytes of DSP payload and 8 bytes of padding
    /// (`path_CK` §2). The producer leaves `[0, payload_off)` and the tail of
    /// the block untouched, advances `head` by the whole block and increments
    /// `seq` once. With `payload_off = 0` it is the plain byte-stream block.
    pub fn publish_slot(&mut self, payload: &[u8], payload_off: usize) -> RfResult<()> {
        let n = self.block_bytes;
        if payload_off
            .checked_add(payload.len())
            .map(|end| end > n)
            .unwrap_or(true)
        {
            return Err(RfError::BadArgument);
        }
        let size = self.mem.load_word(W_SIZE) as usize;
        if size != self.data_size {
            return Err(RfError::BadHeader);
        }
        let head = self.mem.load_word(W_HEAD);
        let tail = self.mem.load_word(W_TAIL);
        let used = head.wrapping_sub(tail) as usize;
        if used.checked_add(n).map(|v| v > size).unwrap_or(true) {
            let ovf = self.mem.load_word(W_OVERFLOW).wrapping_add(1);
            self.mem.store_word(W_OVERFLOW, ovf);
            return Err(RfError::Overflow);
        }

        if !payload.is_empty() {
            self.write_wrapped((head as usize).wrapping_add(payload_off) & (size - 1), payload);
        }
        // Data before the index (path_BN §3).
        self.mem.fence();
        self.mem.store_word(W_HEAD, head.wrapping_add(n as u32));
        self.mem.fence();
        let seq = self.mem.load_word(W_SEQ);
        self.mem.store_word(W_SEQ, seq.wrapping_add(1));
        Ok(())
    }

    /// Write `bytes` at `off`, wrapping at the end of the data area.
    fn write_wrapped(&mut self, off: usize, bytes: &[u8]) {
        let size = self.data_size;
        let first = core::cmp::min(bytes.len(), size - off);
        self.mem.write_data(off, &bytes[..first]);
        if first < bytes.len() {
            self.mem.write_data(0, &bytes[first..]);
        }
    }

    /// Bytes currently unread.
    pub fn available(&self) -> RfResult<u32> {
        Ok(self.snapshot()?.available())
    }

    /// The header's `format` word.
    pub const fn format(&self) -> FormatWord {
        self.format
    }

    /// Bytes per published block.
    pub const fn block_bytes(&self) -> usize {
        self.block_bytes
    }
}

/// The A7-side consumer. `tail` is the only word it writes.
pub struct RingConsumer<M: RingMem> {
    mem: M,
    ring_off: usize,
    block_bytes: usize,
    resyncs: u32,
}

impl<M: RingMem> RingConsumer<M> {
    /// Attach to a live ring and validate the header.
    pub fn new(mem: M, ring_off: usize) -> RfResult<Self> {
        let mut me = Self {
            mem,
            ring_off,
            block_bytes: 0,
            resyncs: 0,
        };
        let h = me.snapshot()?;
        me.block_bytes = h.block_bytes as usize;
        Ok(me)
    }

    /// Read and validate the header.
    pub fn snapshot(&self) -> RfResult<RingHeader> {
        let mut w = [0u32; HEADER_WORDS];
        for (i, v) in w.iter_mut().enumerate() {
            *v = self.mem.load_word(i);
        }
        let h = RingHeader::decode(&w);
        h.validate(self.ring_off)?;
        Ok(h)
    }

    /// Bytes available to read.
    pub fn available(&self) -> RfResult<u32> {
        Ok(self.snapshot()?.available())
    }

    /// Number of producer-overrun resynchronisations (losses, never torn blocks).
    pub const fn resyncs(&self) -> u32 {
        self.resyncs
    }

    /// Bytes per block the producer declared.
    pub const fn block_bytes(&self) -> usize {
        self.block_bytes
    }

    /// The declared format.
    pub fn format(&self) -> RfResult<FormatWord> {
        Ok(self.snapshot()?.format_word())
    }

    /// Read up to `out.len()` bytes, wrap-aware.
    ///
    /// Returns [`RfError::NotReady`] when empty. If the producer overran the
    /// consumer (`head - tail > size`), the tail jumps to `head - size`, a
    /// resync is counted and [`RfError::Overflow`] is returned — the caller
    /// must report a gap, never glue the two halves together.
    pub fn read(&mut self, out: &mut [u8]) -> RfResult<usize> {
        if out.is_empty() {
            return Err(RfError::BadArgument);
        }
        let h = self.snapshot()?;
        let size = h.size as usize;
        let avail = h.head.wrapping_sub(h.tail) as usize;
        if avail == 0 {
            return Err(RfError::NotReady);
        }
        if avail > size {
            self.mem.store_word(W_TAIL, h.head.wrapping_sub(size as u32));
            self.resyncs = self.resyncs.wrapping_add(1);
            return Err(RfError::Overflow);
        }
        let n = core::cmp::min(avail, out.len());
        let mask = size - 1;
        let off = h.tail as usize & mask;
        let first = core::cmp::min(n, size - off);
        self.mem.read_data(off, &mut out[..first]);
        if first < n {
            self.mem.read_data(0, &mut out[first..n]);
        }
        self.mem.fence();
        self.mem.store_word(W_TAIL, h.tail.wrapping_add(n as u32));
        Ok(n)
    }

    /// Read exactly one producer block (the A7 framing path).
    ///
    /// [`RfError::NotReady`] when a whole block is not available: a partial
    /// block is never returned, so a consumer can never frame a torn slot.
    pub fn read_block(&mut self, out: &mut [u8]) -> RfResult<usize> {
        if self.block_bytes == 0 || out.len() < self.block_bytes {
            return Err(RfError::BadArgument);
        }
        if self.available()? < self.block_bytes as u32 {
            return Err(RfError::NotReady);
        }
        self.read(&mut out[..self.block_bytes])
    }

    /// Consume one whole block **without reading it**.
    ///
    /// This is the A7's zero-copy borrow path (`path_CK` §2): the header is
    /// written into the published slot in place, the slot is submitted as one
    /// 4088-byte message, and only `tail` moves. Loss accounting is the same:
    /// a partial block is never consumed, and an overrun resynchronises
    /// ([`RfError::Overflow`]).
    pub fn skip_block(&mut self) -> RfResult<()> {
        let h = self.snapshot()?;
        if h.available() < self.block_bytes as u32 {
            return Err(RfError::NotReady);
        }
        self.mem.fence();
        self.mem.store_word(
            W_TAIL,
            h.tail.wrapping_add(self.block_bytes as u32),
        );
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::format::{FMT_16SC, RATE_KHZ_MEASURED};
    use core::cell::RefCell;

    const RING: usize = 0x1000;
    const BLK: usize = 0x100;

    fn fmt() -> FormatWord {
        FormatWord::new(FMT_16SC, 0, RATE_KHZ_MEASURED)
    }

    fn block(seed: u8) -> [u8; BLK] {
        let mut b = [0u8; BLK];
        for (i, v) in b.iter_mut().enumerate() {
            *v = seed.wrapping_add(i as u8);
        }
        b
    }

    /// One ring behind a `RefCell`, so a producer and a consumer can share it
    /// without `unsafe` (the two firmware sides are separate cores in reality).
    struct Shared<const N: usize>(RefCell<MemRing<N>>);

    impl<const N: usize> Shared<N> {
        fn new() -> Self {
            Self(RefCell::new(MemRing::new()))
        }
    }

    impl<const N: usize> RingMem for &Shared<N> {
        fn load_word(&self, index: usize) -> u32 {
            self.0.borrow().load_word(index)
        }
        fn store_word(&mut self, index: usize, value: u32) {
            self.0.borrow_mut().store_word(index, value)
        }
        fn write_data(&mut self, offset: usize, bytes: &[u8]) {
            self.0.borrow_mut().write_data(offset, bytes)
        }
        fn read_data(&self, offset: usize, out: &mut [u8]) {
            self.0.borrow().read_data(offset, out)
        }
        fn fence(&mut self) {
            self.0.borrow_mut().fence()
        }
    }

    fn producer<const N: usize>(s: &Shared<N>) -> RingProducer<&Shared<N>> {
        let mut p = RingProducer::new(s, smem::RING_OFF, N, BLK, fmt()).unwrap();
        p.init();
        p
    }

    fn consumer<const N: usize>(s: &Shared<N>) -> RingConsumer<&Shared<N>> {
        RingConsumer::new(s, smem::RING_OFF).unwrap()
    }

    #[test]
    fn header_is_the_twelve_word_contract() {
        let s = Shared::<RING>::new();
        let p = producer(&s);
        let h = p.snapshot().unwrap();
        assert_eq!(h.magic, MAGIC);
        assert_eq!(h.version, VERSION);
        assert_eq!(h.base_off as usize, smem::RING_OFF + 0x100);
        assert_eq!(h.base_off, 0x25E10);
        assert_eq!(h.size, RING as u32);
        assert_eq!(h.block_bytes, BLK as u32);
        assert_eq!(h.format, 0x0100_1E03);
        assert_eq!(HEADER_BYTES, 0x30);
        assert_eq!(HEADER_PAGE, 0x100);
        assert_eq!(h.encode()[0], 0x4E52_4951);
    }

    #[test]
    fn seq_increments_once_per_block() {
        let s = Shared::<RING>::new();
        let mut p = producer(&s);
        for i in 0..5u8 {
            p.publish(&block(i)).unwrap();
            assert_eq!(p.snapshot().unwrap().seq, i as u32 + 1);
            assert_eq!(p.snapshot().unwrap().head, (i as u32 + 1) * BLK as u32);
        }
    }

    #[test]
    fn wrap_is_byte_exact() {
        // 0x1000 ring / 0x100 blocks = 16 slots; 40 blocks wraps twice.
        let s = Shared::<RING>::new();
        let mut p = producer(&s);
        let mut c = consumer(&s);
        let mut out = [0u8; BLK];
        for i in 0..40u8 {
            p.publish(&block(i)).unwrap();
            let n = c.read_block(&mut out).unwrap();
            assert_eq!(n, BLK);
            assert_eq!(out, block(i), "block {i} differs after wrap");
        }
        let h = p.snapshot().unwrap();
        assert_eq!(h.head, 40 * BLK as u32);
        assert_eq!(h.tail, 40 * BLK as u32);
        assert_eq!(h.seq, 40);
        assert_eq!(c.resyncs(), 0);
    }

    #[test]
    fn drop_newest_keeps_a_whole_block() {
        // 16 blocks fit; the 17th must be dropped, not wrapped over a live one.
        let s = Shared::<RING>::new();
        let mut p = producer(&s);
        for i in 0..16u8 {
            p.publish(&block(i)).unwrap();
        }
        let h = p.snapshot().unwrap();
        assert_eq!(h.head, 0x1000);
        assert_eq!(h.seq, 16);
        assert_eq!(p.publish(&block(99)), Err(RfError::Overflow));
        let h = p.snapshot().unwrap();
        assert_eq!(h.head, 0x1000, "head must not advance past a dropped block");
        assert_eq!(h.seq, 16, "a dropped block is not a completed block");
        assert_eq!(h.overflow, 1);
        // The 16 kept blocks are still intact and in order.
        let mut c = consumer(&s);
        let mut out = [0u8; BLK];
        for i in 0..16u8 {
            assert_eq!(c.read_block(&mut out).unwrap(), BLK);
            assert_eq!(out, block(i));
        }
        assert_eq!(c.read_block(&mut out), Err(RfError::NotReady));
    }

    #[test]
    fn a_partial_block_is_never_delivered() {
        let s = Shared::<RING>::new();
        let mut p = producer(&s);
        let mut c = consumer(&s);
        p.publish(&block(1)).unwrap();
        p.publish(&block(2)).unwrap();
        let mut big = [0u8; BLK];
        assert_eq!(c.read(&mut big[..0x80]).unwrap(), 0x80);
        // 0x180 still buffered: one whole block, then 0x80 (a partial read is
        // legal on the byte-stream API), then empty.
        assert_eq!(c.read_block(&mut big).unwrap(), BLK);
        assert_eq!(c.read_block(&mut big), Err(RfError::NotReady));
        assert_eq!(c.read(&mut big).unwrap(), 0x80);
        assert_eq!(c.read(&mut big), Err(RfError::NotReady));
    }

    #[test]
    fn overrun_resynchronises_and_counts() {
        let s = Shared::<RING>::new();
        let mut p = producer(&s);
        p.publish(&block(1)).unwrap();
        // Force a consumer that fell a whole ring behind (a real overrun can
        // only be produced by a consumer that stopped reading).
        let h = p.snapshot().unwrap();
        s.0.borrow_mut()
            .store_word(W_TAIL, h.head.wrapping_sub(h.size + 0x100));
        let mut c = consumer(&s);
        let mut out = [0u8; BLK];
        assert_eq!(c.read(&mut out), Err(RfError::Overflow));
        assert_eq!(c.resyncs(), 1);
        // The tail is now `head - size`; nothing is emitted on the resync.
        let h = c.snapshot().unwrap();
        assert_eq!(h.tail, h.head.wrapping_sub(h.size));
    }

    #[test]
    fn adopt_keeps_counters() {
        let s = Shared::<RING>::new();
        let mut a = producer(&s);
        a.publish(&block(7)).unwrap();
        a.publish(&block(8)).unwrap();
        let mut b = RingProducer::new(&s, smem::RING_OFF, RING, BLK, fmt()).unwrap();
        let h = b.adopt_or_init().unwrap();
        assert_eq!(h.head, 2 * BLK as u32);
        assert_eq!(h.seq, 2);
        b.publish(&block(9)).unwrap();
        assert_eq!(b.snapshot().unwrap().seq, 3);
    }

    #[test]
    fn sizes_are_validated() {
        assert!(RingProducer::new(
            MemRing::<RING>::new(),
            smem::RING_OFF,
            RING,
            RING + 4,
            FormatWord(0)
        )
        .is_err());
        assert!(RingProducer::new(
            MemRing::<RING>::new(),
            smem::RING_OFF,
            0x1001,
            0x100,
            FormatWord(0)
        )
        .is_err());
        assert!(RingProducer::new(
            MemRing::<RING>::new(),
            smem::RING_OFF,
            RING,
            0,
            FormatWord(0)
        )
        .is_err());
        assert!(RingProducer::new(
            MemRing::<RING>::new(),
            0x4B_000,
            RING,
            0x100,
            FormatWord(0)
        )
        .is_err());
    }

    #[test]
    fn a_zero_format_heartbeat_adopts() {
        let mut p =
            RingProducer::new(MemRing::<RING>::new(), smem::RING_OFF, RING, 16, FormatWord(0))
                .unwrap();
        p.init();
        let h = p.snapshot().unwrap();
        assert_eq!(h.format, 0);
        assert!(!h.format_word().is_iq());
    }

    #[test]
    fn the_a7_slot_header_is_never_touched_by_the_producer() {
        // path_CK §2: 4096-byte slot = 56 B A7-owned IQB1 header + 4032 B DSP
        // payload + 8 B padding. The producer publishes the payload only.
        const SLOT: usize = 0x1000;
        const OFF: usize = 0x38;
        const PAY: usize = SLOT - OFF - 8; // 4032
        let s = Shared::<0x4000>::new();
        let mut p =
            RingProducer::new(&s, smem::RING_OFF, 0x4000, SLOT, fmt()).unwrap();
        p.init();
        // Simulate the A7's header in the two slots the producer will fill.
        s.0.borrow_mut().write_data(0, &[0xAA; 0x38]);
        s.0.borrow_mut().write_data(SLOT, &[0xAA; 0x38]);

        let pay = [0x5Au8; PAY];
        p.publish_slot(&pay, OFF).unwrap();
        p.publish_slot(&pay, OFF).unwrap();
        assert_eq!(p.snapshot().unwrap().head, 2 * SLOT as u32);
        assert_eq!(p.snapshot().unwrap().seq, 2);

        {
            let m = s.0.borrow();
            for slot in 0..2usize {
                let base = slot * SLOT;
                assert_eq!(&m.data()[base..base + 0x38], &[0xAA; 0x38]);
                assert_eq!(&m.data()[base + OFF..base + OFF + PAY], &pay[..]);
                assert_eq!(&m.data()[base + OFF + PAY..base + SLOT], &[0u8; 8]);
            }
        }

        // The consumer's zero-copy path can consume a slot without a copy.
        let mut c = consumer(&s);
        c.skip_block().unwrap();
        assert_eq!(c.snapshot().unwrap().tail, SLOT as u32);
        let mut out = [0u8; SLOT];
        assert_eq!(c.read_block(&mut out).unwrap(), SLOT);
        assert_eq!(&out[..0x38], &[0xAA; 0x38]);
        assert_eq!(&out[0x38..0x38 + PAY], &pay[..]);
    }

    #[test]
    fn publish_slot_rejects_a_payload_outside_the_block() {
        let s = Shared::<RING>::new();
        let mut p = producer(&s);
        let pay = [0u8; 0x10];
        assert_eq!(p.publish_slot(&pay, 0xF1), Err(RfError::BadArgument));
        assert_eq!(p.publish_slot(&pay, 0xF0), Ok(()));
    }
}
