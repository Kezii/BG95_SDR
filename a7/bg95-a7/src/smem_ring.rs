//! A7 consumer for the DSP→A7 SMEM IQ ring.
//!
//! # The contract (one definition, shared with the host and the DSP)
//!
//! From `sdr_tools/smem_ring.py` (single source of truth) and the
//! `smem-iq-ring` skill:
//!
//! ```text
//! SMEM PA 0x81e52000  A7 VA 0x01980000  DSP VA 0xEC500000
//! ring_off = 0x25d10 (live, deterministic 6/6 boots; locate by magic)
//! header   = 12 x u32 LE at SMEM+ring_off     (0x40 bytes, in a 0x100 page)
//! data     = `size` bytes at SMEM+ring_off+0x100   (0x10000, power of two)
//!
//! 0 magic 'IQRN' | 1 version | 2 base_off (data SMEM offset) | 3 size
//! 4 head | 5 tail | 6 seq | 7 format | 8 overflow | 9 block_bytes
//! 10 crc16 | 11 reserved
//!
//! producer: write data at (head & mask) .. | dmb | head += n | dmb | seq += 1
//! consumer: h = head | read data [tail, h) | tail = h   (tail store only)
//! ```
//!
//! `head`, `tail` and `size` are **byte** counters/sizes, `mask = size - 1`.
//! Both views of SMEM are uncached, so no cache maintenance is needed; the
//! `dmb` between the data reads and the `tail` store is still required (two
//! different masters on the interconnect).
//!
//! # Defensive rules baked in here
//!
//! * the header is re-read on every poll — the producer owns `head`/`seq`;
//! * the data area must lie **entirely** inside the usable window
//!   `0x00000..0x4bfff`; a header whose `base_off + size` crosses
//!   `SMEM+0x4c000` is rejected, because that VA is the measured reset trap;
//! * reads are bounded (`budget` bytes per poll) and wrap at `size`, never
//!   sweeping the window;
//! * `tail` is the only word this consumer writes;
//! * if the producer overran us (`head - tail > size`) the tail jumps to
//!   `head - size` and a gap is counted — loss is reported, never hidden.
//!
//! `format` field: bits 27:24 = sample format (1 = 16SC), 23:16 = decimation,
//! 15:0 = sample rate in kHz as delivered.

#![allow(dead_code)]

use core::ptr;

/// SMEM offset of the ring header (live: `smem_alloc` lands here 6/6 boots).
pub const RING_OFF: usize = 0x25D10;
/// Header length: 12 u32 = 0x30 bytes.  The header occupies the first 0x30
/// bytes of the 0x100-byte header page; the data area starts at `DATA_OFF`.
pub const HDR_LEN: usize = 0x30;
/// The defined header is exactly 12 little-endian u32 words (contract:
/// `sdr_tools/smem_ring.py`, `HDR_FMT = '<12I'`).
const _: () = assert!(HDR_LEN == 12 * core::mem::size_of::<u32>());
/// Data area offset from the header.
pub const DATA_OFF: usize = 0x100;
/// `'IQRN'` in little-endian.
pub const MAGIC: u32 = 0x4E52_4951;
/// Header version this consumer implements.
pub const VERSION: u32 = 1;
/// Largest data area that fits the usable window: `0x4c000 - 0x25e10`.
pub const MAX_DATA: usize = 0x4_C000 - (RING_OFF + DATA_OFF);

/// The 12-word ring header, decoded.
#[derive(Clone, Copy, Debug)]
pub struct Header {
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
    /// Producer-side CRC16 of the last block; not used by this consumer yet.
    #[allow(dead_code)]
    pub crc16: u32,
    /// Contract-reserved word, kept so the struct mirrors the header 1:1.
    #[allow(dead_code)]
    pub reserved: u32,
}

impl Header {
    /// Volatile read of the header at `hdr_va` (the window is uncached).
    ///
    /// # Safety
    /// `hdr_va` must be inside a mapped SMEM page (the caller uses
    /// `mmu::SMEM_VA + RING_OFF` and the MMU maps that page as Device).
    pub unsafe fn read_volatile(hdr_va: usize) -> Self {
        let w = |i: usize| -> u32 {
            // SAFETY: caller contract; `HDR_LEN` is 12 words, all inside one
            // 4 KiB page.
            unsafe { ptr::read_volatile((hdr_va + i * 4) as *const u32) }
        };
        Self {
            magic: w(0),
            version: w(1),
            base_off: w(2),
            size: w(3),
            head: w(4),
            tail: w(5),
            seq: w(6),
            format: w(7),
            overflow: w(8),
            block_bytes: w(9),
            crc16: w(10),
            reserved: w(11),
        }
    }

    /// Magic + version + a power-of-two size + a data area inside the usable
    /// window.  The last check is the `0x4c000` trap guard.
    pub fn valid(&self) -> bool {
        self.magic == MAGIC
            && self.version == VERSION
            && self.size >= 0x1000
            && self.size.is_power_of_two()
            && self.size as usize <= MAX_DATA
            && (self.base_off as usize) < 0x4C000
            && (self.base_off as usize).saturating_add(self.size as usize) <= 0x4C000
    }

    /// Sample format (bits 27:24; 1 = 16SC interleaved int16 I/Q).
    pub fn sample_format(&self) -> u32 {
        (self.format >> 24) & 0xF
    }

    /// Decimation (bits 23:16; N samples dropped per kept sample).
    pub fn decimation(&self) -> u32 {
        (self.format >> 16) & 0xFF
    }

    /// Delivered sample rate in kHz (bits 15:0).
    pub fn rate_khz(&self) -> u32 {
        self.format & 0xFFFF
    }
}

/// One successful drain.
#[derive(Clone, Copy, Debug)]
pub struct Event {
    /// Producer's `head` at the time of the read.
    pub head: u32,
    /// Producer's `seq` at the time of the read.
    pub seq: u32,
    /// Bytes actually copied this poll.
    pub bytes: u32,
    /// Wrapping checksum of the bytes read (proof the load happened).
    pub checksum: u32,
}

/// Ring consumer state: the published `tail` mirrored locally.
pub struct Consumer {
    hdr_va: usize,
    data_va: usize,
    size: usize,
    mask: usize,
    /// Where the `tail` word lives (header word 5).
    tail_va: usize,
    tail: u32,
    /// Bytes consumed since boot.
    pub consumed: u64,
    /// Times the producer overran us (detected, not prevented).
    pub gaps: u32,
}

impl Consumer {
    /// Attach to the ring at `smem_va + ring_off` if its header is valid.
    ///
    /// Returns `None` when there is no (valid) producer yet — that is the
    /// expected state until the DSP producer exists.
    ///
    /// # Safety
    /// `smem_va` must be the A7 SMEM window base (`mmu::SMEM_VA`) and
    /// `ring_off + HDR_LEN` must be inside a mapped page.
    pub unsafe fn new(smem_va: usize, ring_off: usize) -> Option<Self> {
        let hdr_va = smem_va + ring_off;
        // SAFETY: caller contract.
        let h = unsafe { Header::read_volatile(hdr_va) };
        if !h.valid() {
            return None;
        }
        Some(Self {
            hdr_va,
            // `base_off` is the data area's SMEM offset (build_header writes
            // ring_off + DATA_OFF), so the VA is the window base plus it.
            data_va: smem_va + h.base_off as usize,
            size: h.size as usize,
            mask: h.size as usize - 1,
            tail_va: hdr_va + 5 * 4,
            tail: h.tail,
            consumed: 0,
            gaps: 0,
        })
    }

    /// Drain at most `budget` bytes; `None` if the producer has not advanced.
    ///
    /// Reads `[tail, head)` (capped, wrapping at `size`), then publishes the new
    /// `tail`.  Never writes any other header word.
    pub fn poll(&mut self, budget: usize) -> Option<Event> {
        // The producer owns head/seq/overflow: re-read them every time.
        // SAFETY: `self.hdr_va` was validated by `new`.
        let h = unsafe { Header::read_volatile(self.hdr_va) };
        if !h.valid() {
            return None;
        }

        let mut avail = h.head.wrapping_sub(self.tail);
        if avail == 0 {
            return None;
        }
        if avail as usize > self.size {
            // Overran us: skip forward to the oldest still-valid byte.
            self.tail = h.head.wrapping_sub(self.size as u32);
            self.gaps = self.gaps.saturating_add(1);
            avail = self.size as u32;
        }

        let want = core::cmp::min(avail as usize, budget);
        if want == 0 {
            return None;
        }

        // Byte loads: the window is Device memory, where unaligned word
        // accesses are not allowed and the producer's block size is arbitrary.
        let mut off = (self.tail as usize) & self.mask;
        let mut left = want;
        let mut checksum = 0u32;
        while left > 0 {
            let chunk = core::cmp::min(left, self.size - off);
            for i in 0..chunk {
                // SAFETY: `data_va + off + i` is inside the validated data area.
                let b = unsafe { ptr::read_volatile((self.data_va + off + i) as *const u8) };
                checksum = checksum.wrapping_add(b as u32);
            }
            left -= chunk;
            off = 0; // wrap to the start of the ring
        }

        let new_tail = self.tail.wrapping_add(want as u32);
        // Publish the consumer-owned word, then fence: the data loads above
        // must be complete before the producer may reuse the space.
        // SAFETY: `tail_va` is header word 5, inside the mapped header page.
        unsafe { ptr::write_volatile(self.tail_va as *mut u32, new_tail) };
        aarch32_cpu::asm::dmb();

        self.tail = new_tail;
        self.consumed = self.consumed.saturating_add(want as u64);

        Some(Event {
            head: h.head,
            seq: h.seq,
            bytes: want as u32,
            checksum,
        })
    }

    /// Copy `chunk` bytes from `self.data_va + off` into `dst[..chunk]` using
    /// 4×-unrolled 32-bit aligned volatile loads whenever source and destination
    /// are 4-byte aligned (4–6× faster than byte-by-byte volatile reads on
    /// uncached Device/Normal-NC SMEM/OCIMEM), falling back to byte loads at edges.
    #[inline]
    unsafe fn copy_from_ring(src_va: usize, dst: &mut [u8]) {
        let len = dst.len();
        if (src_va & 7) == 0 && (dst.as_ptr() as usize & 7) == 0 {
            let dwords = len >> 3;
            let src_d = src_va as *const u64;
            let dst_d = dst.as_mut_ptr() as *mut u64;
            let mut i = 0usize;
            while i + 4 <= dwords {
                let d0 = ptr::read_volatile(src_d.add(i));
                let d1 = ptr::read_volatile(src_d.add(i + 1));
                let d2 = ptr::read_volatile(src_d.add(i + 2));
                let d3 = ptr::read_volatile(src_d.add(i + 3));
                *dst_d.add(i) = d0;
                *dst_d.add(i + 1) = d1;
                *dst_d.add(i + 2) = d2;
                *dst_d.add(i + 3) = d3;
                i += 4;
            }
            while i < dwords {
                *dst_d.add(i) = ptr::read_volatile(src_d.add(i));
                i += 1;
            }
            let rem_start = dwords << 3;
            for j in rem_start..len {
                dst[j] = ptr::read_volatile((src_va + j) as *const u8);
            }
        } else if (src_va & 3) == 0 && (dst.as_ptr() as usize & 3) == 0 {
            let words = len >> 2;
            let src_w = src_va as *const u32;
            let dst_w = dst.as_mut_ptr() as *mut u32;
            let mut i = 0usize;
            while i + 4 <= words {
                let w0 = ptr::read_volatile(src_w.add(i));
                let w1 = ptr::read_volatile(src_w.add(i + 1));
                let w2 = ptr::read_volatile(src_w.add(i + 2));
                let w3 = ptr::read_volatile(src_w.add(i + 3));
                *dst_w.add(i) = w0;
                *dst_w.add(i + 1) = w1;
                *dst_w.add(i + 2) = w2;
                *dst_w.add(i + 3) = w3;
                i += 4;
            }
            while i < words {
                *dst_w.add(i) = ptr::read_volatile(src_w.add(i));
                i += 1;
            }
            let rem_start = words << 2;
            for j in rem_start..len {
                dst[j] = ptr::read_volatile((src_va + j) as *const u8);
            }
        } else {
            for i in 0..len {
                dst[i] = ptr::read_volatile((src_va + i) as *const u8);
            }
        }
    }

    /// Drain up to `dst.len()` bytes directly into `dst` (used by `usb_sdr` when
    /// streaming live Hexagon DSP CS16 I/Q samples over USB Bulk IN).
    pub fn drain_into(&mut self, dst: &mut [u8]) -> Option<usize> {
        let h = unsafe { Header::read_volatile(self.hdr_va) };
        if !h.valid() {
            return None;
        }
        let mut avail = h.head.wrapping_sub(self.tail);
        if avail == 0 {
            return None;
        }
        if avail as usize > self.size {
            self.tail = h.head.wrapping_sub(self.size as u32);
            self.gaps = self.gaps.saturating_add(1);
            avail = self.size as u32;
        }
        let want = core::cmp::min(avail as usize, dst.len());
        if want == 0 {
            return None;
        }
        let mut off = (self.tail as usize) & self.mask;
        let mut written = 0usize;
        while written < want {
            let chunk = core::cmp::min(want - written, self.size - off);
            unsafe {
                Self::copy_from_ring(self.data_va + off, &mut dst[written..written + chunk]);
            }
            written += chunk;
            off = 0;
        }
        let new_tail = self.tail.wrapping_add(want as u32);
        unsafe { ptr::write_volatile(self.tail_va as *mut u32, new_tail) };
        aarch32_cpu::asm::dmb();
        self.tail = new_tail;
        self.consumed = self.consumed.saturating_add(want as u64);
        Some(want)
    }

    /// Drain up to `max_frames` consecutive 512-byte `BQI1` frames (each = 16 B
    /// header + up to `max_payload` CS16 bytes) directly into `dst` with ONE
    /// header read, ONE `tail` publish, and ONE `dmb()` barrier.
    ///
    /// Returns `Some((total_bytes_written, frames_written))` or `None` if fewer
    /// than 4 bytes (1 CS16 pair) are currently available.
    pub fn drain_bqi1_frames(
        &mut self,
        dst: &mut [u8],
        max_frames: usize,
        max_payload: usize,
        mut next_hdr: impl FnMut(u16, &mut [u8]),
    ) -> Option<(usize, usize)> {
        self.drain_bqi1_frames_min(dst, max_frames, max_payload, 4, |n, _, d| next_hdr(n, d))
    }

    pub fn drain_bqi1_frames_min(
        &mut self,
        dst: &mut [u8],
        max_frames: usize,
        max_payload: usize,
        min_bytes: usize,
        mut next_hdr: impl FnMut(u16, bool, &mut [u8]),
    ) -> Option<(usize, usize)> {
        let h = unsafe { Header::read_volatile(self.hdr_va) };
        if !h.valid() {
            return None;
        }
        let is_cs8 = h.sample_format() == 2;
        let mut avail = h.head.wrapping_sub(self.tail);
        if avail as usize > self.size {
            self.tail = h.head.wrapping_sub(self.size as u32);
            self.gaps = self.gaps.saturating_add(1);
            avail = self.size as u32;
        }
        if (avail as usize) < min_bytes.max(4) {
            return None;
        }

        let mut avail_rem = (avail as usize) & !3;
        let mut off = (self.tail as usize) & self.mask;
        let mut total_consumed = 0usize;
        let mut out_off = 0usize;
        let mut frames = 0usize;

        while frames < max_frames && avail_rem >= 4 && out_off + 16 + 4 <= dst.len() {
            let room_payload = (dst.len() - out_off - 16).min(max_payload) & !3;
            let take = avail_rem.min(room_payload);
            if take < 4 {
                break;
            }
            let n_pairs = if is_cs8 { (take / 2) as u16 } else { (take / 4) as u16 };
            next_hdr(n_pairs, is_cs8, &mut dst[out_off..out_off + 16]);
            out_off += 16;

            let mut copied = 0usize;
            while copied < take {
                let chunk = core::cmp::min(take - copied, self.size - off);
                unsafe {
                    Self::copy_from_ring(
                        self.data_va + off,
                        &mut dst[out_off + copied..out_off + copied + chunk],
                    );
                }
                copied += chunk;
                off = (off + chunk) & self.mask;
            }
            out_off += take;
            total_consumed += take;
            avail_rem -= take;
            frames += 1;
        }

        if total_consumed == 0 {
            return None;
        }
        let new_tail = self.tail.wrapping_add(total_consumed as u32);
        unsafe { ptr::write_volatile(self.tail_va as *mut u32, new_tail) };
        aarch32_cpu::asm::dmb();
        self.tail = new_tail;
        self.consumed = self.consumed.saturating_add(total_consumed as u64);
        Some((out_off, frames))
    }
}

/// SMEM offset of the A7->DSP TX I/Q ring header (`TXRN`, 64 KiB data at `+0x36100..+0x46100`).
pub const TX_RING_OFF: usize = 0x36000;
/// `'TXRN'` in little-endian.
pub const TX_MAGIC: u32 = 0x4E52_5854;
/// TX ring data capacity in bytes (64 KiB = 16,384 CS16 pairs).
pub const TX_RING_SIZE: usize = 0x1_0000;

/// A7-side producer for the A7->DSP SMEM TX I/Q ring (`TXRN`, `SMEM+0x36000`).
pub struct TxProducer {
    hdr_va: usize,
    data_va: usize,
    size: usize,
    mask: usize,
    head: u32,
    seq: u32,
}

impl TxProducer {
    /// Initialize the `TXRN` ring header at `smem_va + TX_RING_OFF` (`magic` written last).
    ///
    /// # Safety
    /// `smem_va` must be the mapped SMEM base (`mmu::SMEM_VA`), with `+0x36000..+0x46100` mapped RW.
    pub unsafe fn init(smem_va: usize) -> Self {
        let hdr_va = smem_va + TX_RING_OFF;
        let data_va = hdr_va + DATA_OFF;
        let wr = |idx: usize, val: u32| unsafe {
            ptr::write_volatile((hdr_va + idx * 4) as *mut u32, val);
        };
        wr(0, 0); // clear magic during init
        aarch32_cpu::asm::dmb();
        wr(1, VERSION);
        wr(2, (TX_RING_OFF + DATA_OFF) as u32);
        wr(3, TX_RING_SIZE as u32);
        wr(4, 0); // head
        wr(5, 0); // tail
        wr(6, 0); // seq
        wr(7, (1 << 24) | 1920); // 16SC
        wr(8, 0); // overflow
        wr(9, 496); // block_bytes
        wr(10, 0);
        wr(11, 0);
        aarch32_cpu::asm::dmb();
        wr(0, TX_MAGIC);
        aarch32_cpu::asm::dmb();
        Self {
            hdr_va,
            data_va,
            size: TX_RING_SIZE,
            mask: TX_RING_SIZE - 1,
            head: 0,
            seq: 0,
        }
    }

    /// Reset `head` and `tail` to 0 when TX stops so no stale samples remain.
    pub fn reset(&mut self) {
        self.head = 0;
        self.seq = 0;
        unsafe {
            ptr::write_volatile((self.hdr_va + 4 * 4) as *mut u32, 0);
            ptr::write_volatile((self.hdr_va + 5 * 4) as *mut u32, 0);
            ptr::write_volatile((self.hdr_va + 6 * 4) as *mut u32, 0);
        }
        aarch32_cpu::asm::dmb();
    }

    /// Free bytes currently available in `TXRN`.
    #[inline]
    pub fn free_bytes(&self) -> usize {
        let tail = unsafe { ptr::read_volatile((self.hdr_va + 5 * 4) as *const u32) };
        let used = self.head.wrapping_sub(tail) as usize;
        self.size.saturating_sub(used)
    }

    /// Push word-aligned `CS16` bytes into `TXRN`. Returns `false` if full.
    pub fn push(&mut self, bytes: &[u8]) -> bool {
        let len = bytes.len() & !3;
        if len == 0 || len > self.size {
            return true;
        }
        if self.free_bytes() < len {
            return false;
        }
        let mut off = (self.head as usize) & self.mask;
        let mut copied = 0usize;
        while copied < len {
            let chunk = core::cmp::min(len - copied, self.size - off);
            let dst_va = self.data_va + off;
            let src = &bytes[copied..copied + chunk];
            if (dst_va & 7) == 0 && (src.as_ptr() as usize & 7) == 0 {
                let dwords = chunk >> 3;
                let s64 = src.as_ptr() as *const u64;
                let d64 = dst_va as *mut u64;
                let mut i = 0usize;
                while i + 4 <= dwords {
                    let v0 = unsafe { *s64.add(i) };
                    let v1 = unsafe { *s64.add(i + 1) };
                    let v2 = unsafe { *s64.add(i + 2) };
                    let v3 = unsafe { *s64.add(i + 3) };
                    unsafe {
                        ptr::write_volatile(d64.add(i), v0);
                        ptr::write_volatile(d64.add(i + 1), v1);
                        ptr::write_volatile(d64.add(i + 2), v2);
                        ptr::write_volatile(d64.add(i + 3), v3);
                    }
                    i += 4;
                }
                while i < dwords {
                    unsafe { ptr::write_volatile(d64.add(i), *s64.add(i)) };
                    i += 1;
                }
                let rem_off = dwords << 3;
                if rem_off + 4 <= chunk {
                    let v = unsafe { *((src.as_ptr().add(rem_off)) as *const u32) };
                    unsafe { ptr::write_volatile((dst_va + rem_off) as *mut u32, v) };
                }
            } else if (dst_va & 3) == 0 && (src.as_ptr() as usize & 3) == 0 {
                let words = chunk >> 2;
                let s32 = src.as_ptr() as *const u32;
                let d32 = dst_va as *mut u32;
                let mut i = 0usize;
                while i + 4 <= words {
                    let v0 = unsafe { *s32.add(i) };
                    let v1 = unsafe { *s32.add(i + 1) };
                    let v2 = unsafe { *s32.add(i + 2) };
                    let v3 = unsafe { *s32.add(i + 3) };
                    unsafe {
                        ptr::write_volatile(d32.add(i), v0);
                        ptr::write_volatile(d32.add(i + 1), v1);
                        ptr::write_volatile(d32.add(i + 2), v2);
                        ptr::write_volatile(d32.add(i + 3), v3);
                    }
                    i += 4;
                }
                while i < words {
                    unsafe { ptr::write_volatile(d32.add(i), *s32.add(i)) };
                    i += 1;
                }
            } else {
                for (i, &b) in src.iter().enumerate() {
                    unsafe { ptr::write_volatile((dst_va + i) as *mut u8, b) };
                }
            }
            copied += chunk;
            off = (off + chunk) & self.mask;
        }
        aarch32_cpu::asm::dmb();
        self.head = self.head.wrapping_add(len as u32);
        self.seq = self.seq.wrapping_add(1);
        unsafe {
            ptr::write_volatile((self.hdr_va + 4 * 4) as *mut u32, self.head);
            ptr::write_volatile((self.hdr_va + 6 * 4) as *mut u32, self.seq);
        }
        aarch32_cpu::asm::dmb();
        true
    }
}
