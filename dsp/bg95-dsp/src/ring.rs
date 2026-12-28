//! Producer side of the DSP→A7 SMEM ring (`smem-iq-ring` contract).
//!
//! The single definition of the header lives in `sdr_tools/smem_ring.py`
//! (`HDR_FMT = '<12I'`); this module is its DSP-side mirror and must stay
//! byte-for-byte compatible:
//!
//! ```text
//! off  field        meaning
//! 0x00 magic        0x4e524951
//! 0x04 version      1
//! 0x08 base_off     SMEM offset of the data area (= ring_off + 0x100)
//! 0x0c size         data area bytes, power of two, >= 0x1000
//! 0x10 head         producer byte counter (mod 2^32)
//! 0x14 tail         consumer byte counter; ONLY the consumer writes it
//! 0x18 seq          producer: completed blocks
//! 0x1c format       bits27:24 sample format (1 = 16SC), 23:16 decimation,
//!                   15:0 delivered rate in kHz
//! 0x20 overflow     producer: blocks dropped because the ring was full
//! 0x24 block_bytes  bytes per block (one seq increment)
//! 0x28 crc16        CRC16/X-25 of the last completed block (0 = not computed)
//! 0x2c reserved
//! ```
//!
//! `MAGIC = 0x4E52_4951` is the value the Python producer/consumer
//! (`smem_ring.py`), the A7 shellcode (`shellcode/ringwin.h`, `a7ring_c.c`) and
//! the FTM probe (`ftm_ctx_prod_probe.py`) all compare against. Their comments
//! call it `'IQRN'`; as little-endian bytes the constant is `51 49 52 4E`
//! (`"QIRN"`). The numeric value is what interoperates — do not "fix" the byte
//! order here.
//!
//! All accesses are volatile: the window is uncached (`W=1, C=6`) and the other
//! master is a different core behind the interconnect, so a cached/optimised
//! access is wrong even though the mapping itself is uncached.
//!
//! # Bring-up payload
//!
//! There is no IQ producer yet (issue #26), so this image publishes a 16-byte
//! heartbeat record per tick and declares `format = 0` (sample format 0 = *not*
//! 16SC, rate 0). A consumer that parses `format` will correctly refuse to
//! treat it as samples; the header layout itself is the frozen one.

use core::ptr::{read_volatile, write_volatile};

/// Offset of each header word, in `u32` units of the little-endian contract.
const W_MAGIC: usize = 0x00;
const W_VERSION: usize = 0x04;
const W_BASE_OFF: usize = 0x08;
const W_SIZE: usize = 0x0C;
const W_HEAD: usize = 0x10;
const W_TAIL: usize = 0x14;
const W_SEQ: usize = 0x18;
const W_FORMAT: usize = 0x1C;
const W_OVERFLOW: usize = 0x20;
const W_BLOCK_BYTES: usize = 0x24;
const W_CRC16: usize = 0x28;
const W_RESERVED: usize = 0x2C;

/// `0x4e524951` — see the module docs for why this is not `'IQRN'` byte-wise.
pub const MAGIC: u32 = 0x4E52_4951;
pub const VERSION: u32 = 1;

/// Data area offset from the ring base (`HDR_OFF = 0`, `DATA_OFF = 0x100`).
pub const DATA_OFF: usize = 0x100;

/// `format` word for the bring-up payload: sample format 0 = not 16SC,
/// decimation 0, rate 0 kHz.
pub const FORMAT_BRINGUP: u32 = 0;

/// Heartbeat record magic: bytes `'H' 'B' 'I' 'T'` little-endian.
pub const HB_MAGIC: u32 = 0x5449_4248;
/// Heartbeat record kind.
pub const HB_KIND: u32 = 1;

/// One 16-byte heartbeat block (four LE u32 words).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Heartbeat {
    pub magic: u32,
    pub seq: u32,
    pub uptime_ms: u32,
    pub kind: u32,
}

impl Heartbeat {
    pub const LEN: usize = 16;

    pub fn new(seq: u32, uptime_ms: u32) -> Self {
        Self { magic: HB_MAGIC, seq, uptime_ms, kind: HB_KIND }
    }

    /// Little-endian bytes of the record, as one whole ring block.
    pub fn to_bytes(self) -> [u8; Self::LEN] {
        let mut out = [0u8; Self::LEN];
        out[0..4].copy_from_slice(&self.magic.to_le_bytes());
        out[4..8].copy_from_slice(&self.seq.to_le_bytes());
        out[8..12].copy_from_slice(&self.uptime_ms.to_le_bytes());
        out[12..16].copy_from_slice(&self.kind.to_le_bytes());
        out
    }
}

/// A snapshot of the header, read with volatile loads in a stable order.
#[derive(Clone, Copy, Default)]
pub struct Snapshot {
    pub magic: u32,
    pub version: u32,
    pub base_off: u32,
    pub size: u32,
    pub head: u32,
    pub tail: u32,
    pub seq: u32,
    pub format: u32,
    pub overflow: u32,
    pub block_bytes: u32,
}

impl Snapshot {
    pub fn valid(&self) -> bool {
        self.magic == MAGIC
            && self.version == VERSION
            && self.size >= 0x1000
            && self.size.is_power_of_two()
    }

    /// Bytes the consumer has not read yet (`head - tail`, clamped to `size`).
    pub fn avail(&self) -> u32 {
        let a = self.head.wrapping_sub(self.tail);
        if a > self.size { self.size } else { a }
    }
}

/// Producer handle on one ring. `base` is the address of the *header*.
#[derive(Clone, Copy)]
pub struct Ring {
    base: usize,
    off: usize,
}

/// Hexagon memory barrier: makes the data stores visible before the `head`
/// store across the interconnect (`barrier`, distinct from `syncht`, which
/// synchronises hardware threads). On the host it degrades to a compiler fence
/// so the ring logic can be unit-tested against `sdr_tools/smem_ring.py`.
#[inline(always)]
pub fn dmb() {
    #[cfg(target_arch = "hexagon")]
    // SAFETY: `barrier` has no register or memory operand in the Rust abstract
    // machine; it is a global memory-ordering fence.
    unsafe {
        core::arch::asm!("barrier", options(nostack, preserves_flags))
    }
    #[cfg(not(target_arch = "hexagon"))]
    core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
}

impl Ring {
    /// `base` = address of the header page, `off` = its SMEM offset
    /// (`base_off` of the data area is derived as `off + 0x100`).
    pub const fn new(base: usize, off: usize) -> Self {
        Self { base, off }
    }

    #[inline(always)]
    fn rd(&self, word_off: usize) -> u32 {
        let p = (self.base + word_off) as *const u32;
        // SAFETY: `p` is inside the 0x100-byte header page of the SMEM window,
        // 4-byte aligned (base 0x…d10 + multiple of 4), mapped RW on the DSP.
        unsafe { read_volatile(p) }
    }

    #[inline(always)]
    fn wr(&self, word_off: usize, v: u32) {
        let p = (self.base + word_off) as *mut u32;
        // SAFETY: as `rd`, and only the producer-owned words are ever written
        // by this side (`tail` is the consumer's).
        unsafe { write_volatile(p, v) }
    }

    pub fn snapshot(&self) -> Snapshot {
        Snapshot {
            magic: self.rd(W_MAGIC),
            version: self.rd(W_VERSION),
            base_off: self.rd(W_BASE_OFF),
            size: self.rd(W_SIZE),
            head: self.rd(W_HEAD),
            tail: self.rd(W_TAIL),
            seq: self.rd(W_SEQ),
            format: self.rd(W_FORMAT),
            overflow: self.rd(W_OVERFLOW),
            block_bytes: self.rd(W_BLOCK_BYTES),
        }
    }

    /// True when a header this image can adopt is already published (the A7
    /// ran `RINGINIT`). Adopting keeps `head`/`tail`/`seq` — the ring may be
    /// live and resetting it would desynchronise the consumer.
    pub fn is_live(&self) -> bool {
        self.snapshot().valid()
    }

    /// Publish a fresh header. `magic` is written **last** so a consumer never
    /// observes a half-written header (`build_header` in `smem_ring.py` writes
    /// one 0x40-byte struct; the commit-last order is the cross-core-safe
    /// form of the same thing).
    ///
    /// Only the DSP-side self-init path calls this, and only when
    /// [`Ring::is_live`] is false.
    pub fn init(&self, format: u32, block_bytes: u32) {
        self.wr(W_VERSION, VERSION);
        self.wr(W_BASE_OFF, (self.off + DATA_OFF) as u32);
        self.wr(W_SIZE, crate::board::RING_SIZE);
        self.wr(W_HEAD, 0);
        self.wr(W_TAIL, 0);
        self.wr(W_SEQ, 0);
        self.wr(W_FORMAT, format);
        self.wr(W_OVERFLOW, 0);
        self.wr(W_BLOCK_BYTES, block_bytes);
        self.wr(W_CRC16, 0);
        self.wr(W_RESERVED, 0);
        dmb();
        self.wr(W_MAGIC, MAGIC);
        dmb();
    }

    /// Update the ring's `format` and `block_bytes` metadata in-place (used when
    /// transitioning from bring-up `FORMAT_BRINGUP` to live `16SC` CS16 streaming).
    pub fn set_format_and_block(&self, format: u32, block_bytes: u32) {
        self.wr(W_FORMAT, format);
        self.wr(W_BLOCK_BYTES, block_bytes);
        dmb();
    }

    /// Stamp the latest 19.2 MHz `UNIV_STMR` sample timestamp into header word 11 (`reserved`).
    pub fn set_timestamp(&self, ts: u32) {
        self.wr(W_RESERVED, ts);
    }

    /// Free bytes currently available before wrapping into `tail`.
    pub fn free_bytes(&self) -> u32 {
        let size = self.rd(W_SIZE);
        if size < 0x1000 || !size.is_power_of_two() {
            return 0;
        }
        let used = self.rd(W_HEAD).wrapping_sub(self.rd(W_TAIL));
        size.saturating_sub(used)
    }

    /// Push a slice of packed 32-bit `CS16` (`Q[31:16] | I[15:0]`) words as one
    /// atomic block, using aligned 32-bit volatile stores when `head` is word-aligned.
    pub fn push_cs16_words(&self, words: &[u32]) -> bool {
        let size = self.rd(W_SIZE);
        if size < 0x1000 || !size.is_power_of_two() {
            return false;
        }
        let n = (words.len() * 4) as u32;
        if n == 0 || n > size {
            return false;
        }
        let head = self.rd(W_HEAD);
        let tail = self.rd(W_TAIL);
        if head.wrapping_sub(tail).wrapping_add(n) > size {
            self.wr(W_OVERFLOW, self.rd(W_OVERFLOW).wrapping_add(1));
            return false;
        }

        let mask = (size - 1) as usize;
        let data = self.base + DATA_OFF;
        let mut off = (head as usize) & mask;
        if (off & 3) == 0 && (data & 3) == 0 {
            for &w in words {
                // SAFETY: `off` and `data` are 4-byte aligned and `off + 4 <= size`
                // because `size` is a power of two >= 0x1000.
                unsafe { write_volatile((data + off) as *mut u32, w) };
                off = (off + 4) & mask;
            }
        } else {
            for &w in words {
                let bytes = w.to_le_bytes();
                for b in bytes {
                    unsafe { write_volatile((data + off) as *mut u8, b) };
                    off = (off + 1) & mask;
                }
            }
        }
        dmb();
        self.wr(W_HEAD, head.wrapping_add(n));
        dmb();
        self.wr(W_SEQ, self.rd(W_SEQ).wrapping_add(1));
        true
    }

    /// Zero-bounce direct copy of `n_pairs` CS16 pairs (4 bytes/pair, must be even)
    /// from the hardware `RXFE_BRDG` circular SRAM ring (`sram_base`, power-of-two
    /// `sram_mask` in pairs) directly into the SMEM `IQRN` ring using 64-bit `u64`
    /// (`memd`) volatile loads/stores — zero stack traffic, 1 `dmb()` per super-block!
    ///
    /// Returns `Some(next_sram_idx)` on success or `None` if the SMEM ring lacks space.
    pub fn push_from_sram_direct(
        &self,
        sram_base: usize,
        sram_idx: usize,
        sram_mask: usize,
        n_pairs: usize,
        decim: usize,
        pick_even_2: bool,
    ) -> Option<usize> {
        let size = self.rd(W_SIZE);
        if size < 0x1000 || !size.is_power_of_two() {
            return None;
        }
        let n = (n_pairs * 4) as u32;
        if n == 0 || n > size {
            return None;
        }
        let head = self.rd(W_HEAD);
        let tail = self.rd(W_TAIL);
        if head.wrapping_sub(tail).wrapping_add(n) > size {
            self.wr(W_OVERFLOW, self.rd(W_OVERFLOW).wrapping_add(1));
            return None;
        }

        let mask = (size - 1) as usize;
        let data = self.base + DATA_OFF;
        let mut dst_off = (head as usize) & mask;
        let mut idx = sram_idx & sram_mask;

        if decim == 1 {
            // Fast path: 64-bit `memd` direct SRAM -> SMEM burst copy (2 CS16 pairs/op)!
            let mut rem_pairs = n_pairs;
            while rem_pairs > 0 {
                let src_contig = (sram_mask + 1) - idx;
                let dst_contig = (size as usize - dst_off) >> 2;
                let chunk_pairs = rem_pairs.min(src_contig).min(dst_contig);
                let src_ptr = (sram_base + (idx << 2)) as *const u32;
                let dst_ptr = (data + dst_off) as *mut u32;
                if ((src_ptr as usize) & 7) == 0 && ((dst_ptr as usize) & 7) == 0 {
                    let mut p = 0usize;
                    let src64 = src_ptr as *const u64;
                    let dst64 = dst_ptr as *mut u64;
                    let n64 = chunk_pairs >> 1;
                    while p + 4 <= n64 {
                        unsafe {
                            let v0 = read_volatile(src64.add(p));
                            let v1 = read_volatile(src64.add(p + 1));
                            let v2 = read_volatile(src64.add(p + 2));
                            let v3 = read_volatile(src64.add(p + 3));
                            write_volatile(dst64.add(p), v0);
                            write_volatile(dst64.add(p + 1), v1);
                            write_volatile(dst64.add(p + 2), v2);
                            write_volatile(dst64.add(p + 3), v3);
                        }
                        p += 4;
                    }
                    while p < n64 {
                        unsafe { write_volatile(dst64.add(p), read_volatile(src64.add(p))) };
                        p += 1;
                    }
                    if (chunk_pairs & 1) != 0 {
                        let last = chunk_pairs - 1;
                        unsafe { write_volatile(dst_ptr.add(last), read_volatile(src_ptr.add(last))) };
                    }
                } else {
                    for p in 0..chunk_pairs {
                        unsafe { write_volatile(dst_ptr.add(p), read_volatile(src_ptr.add(p))) };
                    }
                }
                idx = (idx + chunk_pairs) & sram_mask;
                dst_off = (dst_off + (chunk_pairs << 2)) & mask;
                rem_pairs -= chunk_pairs;
            }
        } else if decim == 2 {
            // Ultra-fast 64-bit `memd` 2:1 decimation:
            // - When `pick_even_2` is true (3.84 MSps after hardware NB0 11-tap HB11 LPF):
            //   picks every even sample directly (zero sinc passband droop, -42..-77 dB stopband!).
            // - Otherwise (480 kSps): averages pairs `(s0 + s1) >> 1`.
            let mut rem_out = n_pairs;
            while rem_out >= 2 && (idx & 1) == 0 && (dst_off & 7) == 0 {
                let raw_contig_out = ((sram_mask + 1) - idx) >> 1;
                let dst_contig_out = (size as usize - dst_off) >> 2;
                let chunk_out = (rem_out.min(raw_contig_out).min(dst_contig_out)) & !1;
                if chunk_out == 0 {
                    break;
                }
                let src64 = (sram_base + (idx << 2)) as *const u64;
                let dst64 = (data + dst_off) as *mut u64;
                let n64_out = chunk_out >> 1;
                if pick_even_2 {
                    for k in 0..n64_out {
                        unsafe {
                            let a = read_volatile(src64.add(k * 2));
                            let b = read_volatile(src64.add(k * 2 + 1));
                            let w0 = a as u32;
                            let w1 = b as u32;
                            write_volatile(dst64.add(k), ((w1 as u64) << 32) | (w0 as u64));
                        }
                    }
                } else {
                    for k in 0..n64_out {
                        unsafe {
                            let a = read_volatile(src64.add(k * 2));
                            let b = read_volatile(src64.add(k * 2 + 1));
                            let i0 = ((a as i16 as i32) + ((a >> 32) as i16 as i32)) >> 1;
                            let q0 = (((a >> 16) as i16 as i32) + ((a >> 48) as i16 as i32)) >> 1;
                            let i1 = ((b as i16 as i32) + ((b >> 32) as i16 as i32)) >> 1;
                            let q1 = (((b >> 16) as i16 as i32) + ((b >> 48) as i16 as i32)) >> 1;
                            let w0 = (((q0 as i16 as u16) as u32) << 16) | ((i0 as i16 as u16) as u32);
                            let w1 = (((q1 as i16 as u16) as u32) << 16) | ((i1 as i16 as u16) as u32);
                            write_volatile(dst64.add(k), ((w1 as u64) << 32) | (w0 as u64));
                        }
                    }
                }
                idx = (idx + chunk_out * 2) & sram_mask;
                dst_off = (dst_off + (chunk_out << 2)) & mask;
                rem_out -= chunk_out;
            }
            for _ in 0..rem_out {
                let w0 = unsafe { read_volatile((sram_base + (idx << 2)) as *const u32) };
                idx = (idx + 1) & sram_mask;
                let w1 = unsafe { read_volatile((sram_base + (idx << 2)) as *const u32) };
                idx = (idx + 1) & sram_mask;
                let packed = if pick_even_2 {
                    w0
                } else {
                    let iv = (((w0 as i16 as i32) + (w1 as i16 as i32)) >> 1) as i16;
                    let qv = ((((w0 >> 16) as i16 as i32) + ((w1 >> 16) as i16 as i32)) >> 1) as i16;
                    ((qv as u16 as u32) << 16) | (iv as u16 as u32)
                };
                unsafe { write_volatile((data + dst_off) as *mut u32, packed) };
                dst_off = (dst_off + 4) & mask;
            }
        } else {
            let shift = if decim == 4 { 2 } else { 1 };
            for _ in 0..n_pairs {
                let mut sum_i: i32 = 0;
                let mut sum_q: i32 = 0;
                for _ in 0..decim {
                    let w = unsafe { read_volatile((sram_base + (idx << 2)) as *const u32) };
                    idx = (idx + 1) & sram_mask;
                    sum_i += (w as i16) as i32;
                    sum_q += ((w >> 16) as i16) as i32;
                }
                let iv = (sum_i >> shift) as i16;
                let qv = (sum_q >> shift) as i16;
                let packed = ((qv as u16 as u32) << 16) | (iv as u16 as u32);
                unsafe { write_volatile((data + dst_off) as *mut u32, packed) };
                dst_off = (dst_off + 4) & mask;
            }
        }

        dmb();
        self.wr(W_HEAD, head.wrapping_add(n));
        dmb();
        self.wr(W_SEQ, self.rd(W_SEQ).wrapping_add(1));
        Some(idx)
    }

    /// Ultra-fast 64-bit `memd` direct `SRAM -> SMEM` CS8 packer (`2 B/pair`,
    /// arithmetic `sample >> 3` clamped to `[-128, 127]`): reads 4 raw CS16 pairs
    /// (`2 × u64`) and writes 4 packed CS8 pairs (`1 × u64`) in a single SMEM beat!
    /// Enables 100%-duty streaming at `10.24 MSps` (`20.48 MB/s`), `12.288 MSps`
    /// (`24.58 MB/s`), and `15.36 MSps` (`30.72 MB/s`) over USB 2.0 HS!
    pub fn push_from_sram_direct_cs8(
        &self,
        sram_base: usize,
        sram_idx: usize,
        sram_mask: usize,
        n_pairs: usize,
    ) -> Option<usize> {
        #[inline(always)]
        fn pack_i8(v: i16) -> u8 {
            ((v >> 3).clamp(-128, 127) as i8) as u8
        }
        let size = self.rd(W_SIZE);
        if size < 0x1000 || !size.is_power_of_two() {
            return None;
        }
        let n = (n_pairs * 2) as u32;
        if n == 0 || n > size {
            return None;
        }
        let head = self.rd(W_HEAD);
        let tail = self.rd(W_TAIL);
        if head.wrapping_sub(tail).wrapping_add(n) > size {
            self.wr(W_OVERFLOW, self.rd(W_OVERFLOW).wrapping_add(1));
            return None;
        }

        let mask = (size - 1) as usize;
        let data = self.base + DATA_OFF;
        let mut dst_off = (head as usize) & mask;
        let mut idx = sram_idx & sram_mask;
        let mut rem = n_pairs;

        while rem >= 4 && (idx & 1) == 0 && (dst_off & 7) == 0 {
            let src_contig = (sram_mask + 1) - idx;
            let dst_contig_pairs = (size as usize - dst_off) >> 1;
            let chunk = (rem.min(src_contig).min(dst_contig_pairs)) & !3;
            if chunk == 0 {
                break;
            }
            let src64 = (sram_base + (idx << 2)) as *const u64;
            let dst64 = (data + dst_off) as *mut u64;
            let groups = chunk >> 2;
            #[cfg(target_arch = "hexagon")]
            unsafe {
                // Hexagon QDSP6v67 VLIW-packed hardware-loop (`loop0`) SIMD packer:
                // Dual-issue 64-bit `memd` loads (4 × 8 B = 32 B = 8 CS16 pairs in flight)
                // -> dual-issue `vasrh(#3)` + `vsathb` -> 2 × 64-bit `memd` SMEM stores (16 B).
                let mut sp = src64 as usize;
                let mut dp = dst64 as usize;
                let pairs8 = groups >> 1;
                if pairs8 > 0 {
                    core::arch::asm!(
                        "loop0(1f, {cnt})",
                        "1:",
                        "{{",
                        "  r1:0 = memd({src}+#0)",
                        "  r3:2 = memd({src}+#8)",
                        "}}",
                        "{{",
                        "  r5:4 = memd({src}+#16)",
                        "  r7:6 = memd({src}+#24)",
                        "  {src} = add({src}, #32)",
                        "}}",
                        "{{",
                        "  r1:0 = vasrh(r1:0, #3)",
                        "  r3:2 = vasrh(r3:2, #3)",
                        "}}",
                        "{{",
                        "  r0 = vsathb(r1:0)",
                        "  r1 = vsathb(r3:2)",
                        "}}",
                        "{{",
                        "  memd({dst}++#8) = r1:0",
                        "  r5:4 = vasrh(r5:4, #3)",
                        "  r7:6 = vasrh(r7:6, #3)",
                        "}}",
                        "{{",
                        "  r4 = vsathb(r5:4)",
                        "  r5 = vsathb(r7:6)",
                        "}}",
                        "{{",
                        "  memd({dst}++#8) = r5:4",
                        "}}:endloop0",
                        src = inout(reg) sp,
                        dst = inout(reg) dp,
                        cnt = in(reg) pairs8,
                        out("r0") _,
                        out("r1") _,
                        out("r2") _,
                        out("r3") _,
                        out("r4") _,
                        out("r5") _,
                        out("r6") _,
                        out("r7") _,
                        options(nostack),
                    );
                }
                if (groups & 1) != 0 {
                    core::arch::asm!(
                        "{{",
                        "  r1:0 = memd({src}+#0)",
                        "  r3:2 = memd({src}+#8)",
                        "}}",
                        "{{",
                        "  r1:0 = vasrh(r1:0, #3)",
                        "  r3:2 = vasrh(r3:2, #3)",
                        "}}",
                        "{{",
                        "  r0 = vsathb(r1:0)",
                        "  r1 = vsathb(r3:2)",
                        "}}",
                        "memd({dst}+#0) = r1:0",
                        src = in(reg) sp,
                        dst = in(reg) dp,
                        out("r0") _,
                        out("r1") _,
                        out("r2") _,
                        out("r3") _,
                        options(nostack),
                    );
                }
            }
            #[cfg(not(target_arch = "hexagon"))]
            {
                let mut g = 0usize;
                while g < groups {
                    unsafe {
                        let a = read_volatile(src64.add(g * 2));
                        let b = read_volatile(src64.add(g * 2 + 1));
                        let b0 = pack_i8(a as i16) as u64;
                        let b1 = pack_i8((a >> 16) as i16) as u64;
                        let b2 = pack_i8((a >> 32) as i16) as u64;
                        let b3 = pack_i8((a >> 48) as i16) as u64;
                        let b4 = pack_i8(b as i16) as u64;
                        let b5 = pack_i8((b >> 16) as i16) as u64;
                        let b6 = pack_i8((b >> 32) as i16) as u64;
                        let b7 = pack_i8((b >> 48) as i16) as u64;
                        let out = b0
                            | (b1 << 8)
                            | (b2 << 16)
                            | (b3 << 24)
                            | (b4 << 32)
                            | (b5 << 40)
                            | (b6 << 48)
                            | (b7 << 56);
                        write_volatile(dst64.add(g), out);
                    }
                    g += 1;
                }
            }
            idx = (idx + chunk) & sram_mask;
            dst_off = (dst_off + (chunk << 1)) & mask;
            rem -= chunk;
        }
        while rem > 0 {
            let w = unsafe { read_volatile((sram_base + (idx << 2)) as *const u32) };
            idx = (idx + 1) & sram_mask;
            let i8b = pack_i8(w as i16);
            let q8b = pack_i8((w >> 16) as i16);
            unsafe {
                write_volatile((data + dst_off) as *mut u8, i8b);
                dst_off = (dst_off + 1) & mask;
                write_volatile((data + dst_off) as *mut u8, q8b);
                dst_off = (dst_off + 1) & mask;
            }
            rem -= 1;
        }

        dmb();
        self.wr(W_HEAD, head.wrapping_add(n));
        dmb();
        self.wr(W_SEQ, self.rd(W_SEQ).wrapping_add(1));
        Some(idx)
    }

    /// Push one whole block, drop-newest on overflow.
    ///
    /// Returns `false` when the block was dropped (ring full, or `block` is
    /// larger than the data area / not a whole number of blocks).
    pub fn push(&self, block: &[u8]) -> bool {
        let size = self.rd(W_SIZE);
        if size < 0x1000 || !size.is_power_of_two() {
            return false;
        }
        let n = block.len() as u32;
        if n == 0 || n > size {
            return false;
        }
        let head = self.rd(W_HEAD);
        let tail = self.rd(W_TAIL);
        if head.wrapping_sub(tail).wrapping_add(n) > size {
            self.wr(W_OVERFLOW, self.rd(W_OVERFLOW).wrapping_add(1));
            return false;
        }

        let mask = (size - 1) as usize;
        let data = self.base + DATA_OFF;
        let start = (head as usize) & mask;
        for (i, b) in block.iter().enumerate() {
            let idx = (start + i) & mask;
            // SAFETY: `idx < size` and the data area is `size` bytes starting
            // at `base + 0x100`, inside the mapped SMEM window; the byte store
            // is volatile so the compiler cannot sink it past the `barrier`.
            unsafe { write_volatile((data + idx) as *mut u8, *b) };
        }
        dmb();
        self.wr(W_HEAD, head.wrapping_add(n));
        dmb();
        self.wr(W_SEQ, self.rd(W_SEQ).wrapping_add(1));
        true
    }
}

/// Compile-time check that the record really is one 32-bit word per field:
/// a mismatch would be a silent wire-format break, not a build error.
const _: () = assert!(Heartbeat::LEN == 4 * core::mem::size_of::<u32>());
const _: () = assert!(core::mem::size_of::<Heartbeat>() == Heartbeat::LEN);

/// Magic word for the A7->DSP TX I/Q SMEM ring (`"TXRN"` in LE).
pub const TX_MAGIC: u32 = 0x4E52_5854;

/// DSP-side consumer for the A7->DSP SMEM TX I/Q ring (`TXRN`, `SMEM+0x36000`, 64 KiB).
///
/// Header layout matches `IQRN` (12 × u32 LE):
/// - A7 owns `head` (`+0x10`) & `seq` (`+0x18`)
/// - DSP owns ONLY `tail` (`+0x14`)
#[derive(Clone, Copy)]
pub struct TxRingConsumer {
    base: usize,
}

impl TxRingConsumer {
    pub const fn new(base: usize) -> Self {
        Self { base }
    }

    #[inline(always)]
    fn rd(&self, off: usize) -> u32 {
        unsafe { read_volatile((self.base + off) as *const u32) }
    }

    #[inline(always)]
    fn wr(&self, off: usize, v: u32) {
        unsafe { write_volatile((self.base + off) as *mut u32, v) }
    }

    /// Number of unread 32-bit `CS16` pairs currently buffered in `TXRN`.
    pub fn avail_words(&self) -> usize {
        if self.rd(W_MAGIC) != TX_MAGIC || self.rd(W_VERSION) != VERSION {
            return 0;
        }
        let size = self.rd(W_SIZE);
        if size < 0x1000 || !size.is_power_of_two() {
            return 0;
        }
        let head = self.rd(W_HEAD);
        let tail = self.rd(W_TAIL);
        let avail = head.wrapping_sub(tail).min(size);
        (avail as usize) >> 2
    }

    /// Pop up to `max_words` 32-bit LE `CS16` pairs into `dst_words` using 64-bit/32-bit
    /// volatile loads, then advance `tail`. Returns the number of `CS16` pairs popped.
    pub fn pop_words_into(&self, dst_words: *mut u32, max_words: usize) -> usize {
        if self.rd(W_MAGIC) != TX_MAGIC || self.rd(W_VERSION) != VERSION {
            return 0;
        }
        let size = self.rd(W_SIZE);
        if size < 0x1000 || !size.is_power_of_two() {
            return 0;
        }
        let head = self.rd(W_HEAD);
        let mut tail = self.rd(W_TAIL);
        let mut avail = head.wrapping_sub(tail);
        if avail > size {
            // Producer overran us: skip to oldest valid word-aligned byte.
            tail = head.wrapping_sub(size) & !3;
            avail = head.wrapping_sub(tail);
        }
        let take_words = ((avail as usize) >> 2).min(max_words);
        if take_words == 0 {
            return 0;
        }

        let mask = (size - 1) as usize;
        let data = self.base + DATA_OFF;
        let mut off = (tail as usize) & mask;
        let mut done = 0usize;

        while done < take_words {
            let chunk_bytes = ((take_words - done) << 2).min(size as usize - off);
            let chunk_words = chunk_bytes >> 2;
            let src_ptr = (data + off) as *const u32;
            if ((src_ptr as usize) & 7) == 0 && ((dst_words as usize + (done << 2)) & 7) == 0 {
                let dwords = chunk_words >> 1;
                let s64 = src_ptr as *const u64;
                let d64 = unsafe { dst_words.add(done) as *mut u64 };
                for i in 0..dwords {
                    unsafe { write_volatile(d64.add(i), read_volatile(s64.add(i))) };
                }
                if (chunk_words & 1) != 0 {
                    let last = chunk_words - 1;
                    unsafe {
                        write_volatile(dst_words.add(done + last), read_volatile(src_ptr.add(last)))
                    };
                }
            } else {
                for i in 0..chunk_words {
                    unsafe { write_volatile(dst_words.add(done + i), read_volatile(src_ptr.add(i))) };
                }
            }
            done += chunk_words;
            off = (off + (chunk_words << 2)) & mask;
        }

        dmb();
        self.wr(W_TAIL, tail.wrapping_add((take_words << 2) as u32));
        dmb();
        take_words
    }

    /// Zero-bounce direct copy of up to `max_words` `CS16` pairs from SMEM `TXRN`
    /// straight into `MSS_SHARED_MEM` (`dst_words`), swapping each 32-bit word's
    /// 16-bit I/Q halves (`[I_lo16, Q_hi16]` -> `[Q_lo16, I_hi16]` matching `TX_BRDG`)
    /// using 4×-unrolled 64-bit `memd` loads/stores (2 CS16 pairs per instruction!).
    pub fn pop_words_iq_swapped_into(&self, dst_words: *mut u32, max_words: usize) -> usize {
        if self.rd(W_MAGIC) != TX_MAGIC || self.rd(W_VERSION) != VERSION {
            return 0;
        }
        let size = self.rd(W_SIZE);
        if size < 0x1000 || !size.is_power_of_two() {
            return 0;
        }
        let head = self.rd(W_HEAD);
        let mut tail = self.rd(W_TAIL);
        let mut avail = head.wrapping_sub(tail);
        if avail > size {
            tail = head.wrapping_sub(size) & !3;
            avail = head.wrapping_sub(tail);
        }
        let take_words = ((avail as usize) >> 2).min(max_words);
        if take_words == 0 {
            return 0;
        }

        #[inline(always)]
        fn swap16_pair(v: u64) -> u64 {
            ((v >> 16) & 0x0000_FFFF_0000_FFFF) | ((v << 16) & 0xFFFF_0000_FFFF_0000)
        }

        let mask = (size - 1) as usize;
        let data = self.base + DATA_OFF;
        let mut off = (tail as usize) & mask;
        let mut done = 0usize;

        while done < take_words {
            let chunk_bytes = ((take_words - done) << 2).min(size as usize - off);
            let chunk_words = chunk_bytes >> 2;
            let src_ptr = (data + off) as *const u32;
            if ((src_ptr as usize) & 7) == 0 && ((dst_words as usize + (done << 2)) & 7) == 0 {
                let dwords = chunk_words >> 1;
                let s64 = src_ptr as *const u64;
                let d64 = unsafe { dst_words.add(done) as *mut u64 };
                let mut i = 0usize;
                while i + 4 <= dwords {
                    let v0 = swap16_pair(unsafe { read_volatile(s64.add(i)) });
                    let v1 = swap16_pair(unsafe { read_volatile(s64.add(i + 1)) });
                    let v2 = swap16_pair(unsafe { read_volatile(s64.add(i + 2)) });
                    let v3 = swap16_pair(unsafe { read_volatile(s64.add(i + 3)) });
                    unsafe {
                        write_volatile(d64.add(i), v0);
                        write_volatile(d64.add(i + 1), v1);
                        write_volatile(d64.add(i + 2), v2);
                        write_volatile(d64.add(i + 3), v3);
                    }
                    i += 4;
                }
                while i < dwords {
                    unsafe { write_volatile(d64.add(i), swap16_pair(read_volatile(s64.add(i)))) };
                    i += 1;
                }
                if (chunk_words & 1) != 0 {
                    let last = chunk_words - 1;
                    unsafe {
                        write_volatile(
                            dst_words.add(done + last),
                            read_volatile(src_ptr.add(last)).rotate_left(16),
                        );
                    }
                }
            } else {
                for i in 0..chunk_words {
                    unsafe {
                        write_volatile(
                            dst_words.add(done + i),
                            read_volatile(src_ptr.add(i)).rotate_left(16),
                        );
                    }
                }
            }
            done += chunk_words;
            off = (off + (chunk_words << 2)) & mask;
        }

        dmb();
        self.wr(W_TAIL, tail.wrapping_add((take_words << 2) as u32));
        dmb();
        take_words
    }
}
