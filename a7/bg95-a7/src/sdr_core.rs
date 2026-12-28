//! SDR baseband engine for `bg95-a7`: fixed-point Q15 complex NCO test-tone
//! generator, TX->RX digital loopback queue, and per-channel RF state.
//!
//! Pure integer `no_std` math — zero floating point, zero heap allocation.

/// Quarter-wave Q15 sine lookup table: `round(32767 * sin(k * pi / 128))` for `k = 0..=64`.
const SIN_Q15_QUARTER: [i16; 65] = [
    0, 804, 1608, 2410, 3212, 4011, 4808, 5602, 6393, 7179, 7962, 8739, 9512, 10278, 11039, 11793,
    12539, 13279, 14010, 14732, 15446, 16151, 16846, 17530, 18204, 18868, 19519, 20159, 20787,
    21403, 22005, 22594, 23170, 23731, 24279, 24811, 25329, 25832, 26319, 26790, 27245, 27683,
    28105, 28510, 28898, 29268, 29621, 29956, 30273, 30571, 30852, 31113, 31356, 31580, 31785,
    31971, 32137, 32285, 32412, 32521, 32609, 32678, 32728, 32757, 32767,
];

/// Evaluate `sin(2 * pi * idx / 256)` in Q15 (`-32767..=32767`).
#[inline]
pub fn sin_q15(idx: u8) -> i16 {
    let q = idx >> 6; // quadrant 0..3
    let i = (idx & 0x3F) as usize;
    match q {
        0 => SIN_Q15_QUARTER[i],
        1 => SIN_Q15_QUARTER[64 - i],
        2 => -SIN_Q15_QUARTER[i],
        _ => -SIN_Q15_QUARTER[64 - i],
    }
}

/// Evaluate `cos(2 * pi * idx / 256)` in Q15 (`-32767..=32767`).
#[inline]
pub fn cos_q15(idx: u8) -> i16 {
    sin_q15(idx.wrapping_add(64))
}

/// Number of buffered loopback packets (16 x 512 B = 8 KiB).
pub const LOOPBACK_SLOTS: usize = 16;
/// Maximum bytes per loopback packet (matches USB 2.0 HS Bulk MPS = 512 B).
pub const LOOPBACK_PKT_MAX: usize = 512;

/// Fixed-size ring buffer carrying TX->RX digital loopback packets.
pub struct LoopbackQueue {
    bufs: [[u8; LOOPBACK_PKT_MAX]; LOOPBACK_SLOTS],
    lens: [u16; LOOPBACK_SLOTS],
    head: usize,
    tail: usize,
    count: usize,
}

impl LoopbackQueue {
    pub const fn new() -> Self {
        Self {
            bufs: [[0u8; LOOPBACK_PKT_MAX]; LOOPBACK_SLOTS],
            lens: [0u16; LOOPBACK_SLOTS],
            head: 0,
            tail: 0,
            count: 0,
        }
    }

    pub fn clear(&mut self) {
        self.head = 0;
        self.tail = 0;
        self.count = 0;
    }

    #[inline]
    #[allow(dead_code)]
    pub fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// Push a packet into the loopback queue. Returns `false` on overflow.
    pub fn push(&mut self, data: &[u8]) -> bool {
        if self.count >= LOOPBACK_SLOTS || data.is_empty() {
            return false;
        }
        let n = data.len().min(LOOPBACK_PKT_MAX);
        self.bufs[self.head][..n].copy_from_slice(&data[..n]);
        self.lens[self.head] = n as u16;
        self.head = (self.head + 1) % LOOPBACK_SLOTS;
        self.count += 1;
        true
    }

    /// Pop one packet into `dst`. Returns `Some(len)` or `None` if empty.
    pub fn pop(&mut self, dst: &mut [u8]) -> Option<usize> {
        if self.count == 0 {
            return None;
        }
        let n = (self.lens[self.tail] as usize).min(dst.len());
        dst[..n].copy_from_slice(&self.bufs[self.tail][..n]);
        self.tail = (self.tail + 1) % LOOPBACK_SLOTS;
        self.count -= 1;
        Some(n)
    }
}

/// Per-channel SDR configuration (`ch 0 = RX`, `ch 1 = TX`).
#[derive(Clone, Copy)]
pub struct ChannelConfig {
    pub freq_hz: u64,
    pub sample_rate_hz: u32,
    pub bandwidth_hz: u32,
    pub antenna: u32,
    pub agc: u32,
    pub dc_offset: u32,
}

impl ChannelConfig {
    pub const fn new_rx() -> Self {
        Self {
            freq_hz: 935_000_000,
            sample_rate_hz: 1_920_000,
            bandwidth_hz: 1_400_000,
            antenna: 0, // RX_MAIN
            agc: 0,
            dc_offset: 1,
        }
    }

    pub const fn new_tx() -> Self {
        Self {
            freq_hz: 890_000_000,
            sample_rate_hz: 1_920_000,
            bandwidth_hz: 1_400_000,
            antenna: 2, // TX_MAIN
            agc: 0,
            dc_offset: 1,
        }
    }
}

/// Complete live SDR radio/streaming state owned by the USB SDR task.
pub struct SdrState {
    pub rx: ChannelConfig,
    pub tx: ChannelConfig,

    /// Individual gain elements in millidecibels (m dB).
    pub lna_mdb: i32,
    pub vga_mdb: i32,
    pub tia_mdb: i32,
    pub tx_pa_mdb: i32,

    /// Stream mode (`0=STOP, 1=RX, 2=TX, 3=DUPLEX`) and flags (`bit0=FRAMED_HDR, bit1=TEST_TONE, bit2=LOOPBACK`).
    pub stream_mode: u32,
    pub stream_flags: u32,
    pub rx_seq: u32,

    /// Fixed-point NCO phase accumulator (32-bit unsigned, wraps modulo 2^32).
    pub nco_phase: u32,
    /// Phase increment per sample (`1 << 28` = exact +fs/16 single-sided complex tone).
    pub nco_step: u32,
    /// Cached 16-entry packed LE CS16 (`(I as u16) | ((Q as u16) << 16)`) LUT for
    /// fast word-wide filling when `nco_step == 1 << 28` (+fs/16).
    nco_lut16: [u32; 16],
    /// Gain amplitude for which `nco_lut16` was computed (`-1` = uninitialized).
    nco_lut_amp: i32,

    /// Telemetry counters reported by `GET_STATS`.
    pub rx_frames: u32,
    pub rx_drops: u32,
    pub tx_frames: u32,
    pub tx_underruns: u32,
    pub rffe_ops: u32,
    pub dsp_heartbeat: u32,

    /// Last MIPI RFFE debug peek/poke result (`RFFE_GET_LAST`).
    pub last_rffe_val: u8,
    pub last_rffe_status: u8,

    /// Whether a live Hexagon DSP peer has been detected in SMEM (`SDRC`).
    pub dsp_peer_active: bool,

    /// TX->RX digital loopback queue.
    pub loopback: LoopbackQueue,
}

impl SdrState {
    pub const fn new() -> Self {
        Self {
            rx: ChannelConfig::new_rx(),
            tx: ChannelConfig::new_tx(),
            lna_mdb: 18_000,
            vga_mdb: 12_000,
            tia_mdb: 6_000,
            tx_pa_mdb: 0,
            stream_mode: 0,
            stream_flags: 1, // FRAMED_HDR default
            rx_seq: 0,
            nco_phase: 0,
            nco_step: 1u32 << 28, // +fs/16 complex exponential e^{+j*2*pi*n/16}
            nco_lut16: [0u32; 16],
            nco_lut_amp: -1,
            rx_frames: 0,
            rx_drops: 0,
            tx_frames: 0,
            tx_underruns: 0,
            rffe_ops: 0,
            dsp_heartbeat: 0,
            last_rffe_val: 0,
            last_rffe_status: 0,
            dsp_peer_active: false,
            loopback: LoopbackQueue::new(),
        }
    }

    #[inline]
    pub fn channel(&self, ch: u16) -> &ChannelConfig {
        if ch == 1 { &self.tx } else { &self.rx }
    }

    #[inline]
    pub fn channel_mut(&mut self, ch: u16) -> &mut ChannelConfig {
        if ch == 1 { &mut self.tx } else { &mut self.rx }
    }

    /// Set gain element (`0=OVERALL, 1=LNA, 2=VGA, 3=TIA, 4=TX_PA`) in millidecibels.
    pub fn set_gain(&mut self, ch: u16, elem_id: u32, gain_mdb: i32) {
        match elem_id {
            0 => {
                if ch == 1 {
                    self.tx_pa_mdb = gain_mdb.clamp(-30_000, 60_000);
                } else {
                    // Distribute overall RX gain across LNA (0..36dB), VGA (0..30dB), TIA (0..12dB).
                    let rem = gain_mdb.clamp(0, 78_000);
                    let lna = rem.min(36_000);
                    let rem2 = rem - lna;
                    let vga = rem2.min(30_000);
                    let tia = (rem2 - vga).min(12_000);
                    self.lna_mdb = lna;
                    self.vga_mdb = vga;
                    self.tia_mdb = tia;
                }
            }
            1 => self.lna_mdb = gain_mdb.clamp(0, 36_000),
            2 => self.vga_mdb = gain_mdb.clamp(0, 30_000),
            3 => self.tia_mdb = gain_mdb.clamp(0, 12_000),
            4 => self.tx_pa_mdb = gain_mdb.clamp(-30_000, 60_000),
            _ => {}
        }
    }

    /// Query gain element in millidecibels.
    pub fn get_gain(&self, ch: u16, elem_id: u32) -> i32 {
        match elem_id {
            0 => {
                if ch == 1 {
                    self.tx_pa_mdb
                } else {
                    self.lna_mdb + self.vga_mdb + self.tia_mdb
                }
            }
            1 => self.lna_mdb,
            2 => self.vga_mdb,
            3 => self.tia_mdb,
            4 => self.tx_pa_mdb,
            _ => 0,
        }
    }

    /// Compute monotonic Q15 NCO amplitude (`1024..=28024`) from total RX gain (`LNA+VGA+TIA`).
    #[inline]
    pub fn rx_nco_amplitude(&self) -> i32 {
        let total_db = ((self.lna_mdb + self.vga_mdb + self.tia_mdb).clamp(0, 78_000)) / 1000;
        1024 + (total_db * 27_000) / 78
    }

    /// Refresh and return a copy of the 16-entry packed LE CS16 LUT for `+fs/16`
    /// (`nco_step == 1 << 28`) along with `(nco_phase, nco_step, amp)`, advancing
    /// `self.nco_phase` by `advance_pairs` samples. Allows filling large DMA buffers
    /// completely outside any critical section!
    #[inline]
    pub fn snapshot_and_advance_nco(&mut self, advance_pairs: usize) -> ([u32; 16], u32, u32, i32) {
        let amp = self.rx_nco_amplitude();
        if amp != self.nco_lut_amp {
            for k in 0..16usize {
                let idx = (k as u8) << 4;
                let i_val = ((cos_q15(idx) as i32 * amp) >> 15) as i16;
                let q_val = ((sin_q15(idx) as i32 * amp) >> 15) as i16;
                self.nco_lut16[k] = ((i_val as u16) as u32) | (((q_val as u16) as u32) << 16);
            }
            self.nco_lut_amp = amp;
        }
        let start_phase = self.nco_phase;
        let step = self.nco_step;
        self.nco_phase = start_phase.wrapping_add(step.wrapping_mul(advance_pairs as u32));
        (self.nco_lut16, start_phase, step, amp)
    }

    /// Fill `dst` with `n_pairs` little-endian `CS16` `(i16 I, i16 Q)` test-tone samples
    /// using a precomputed 16-entry LUT snapshot (4×-unrolled 32-bit word stores).
    /// Bit-for-bit identical to [`Self::fill_test_tone_cs16`].
    #[inline]
    pub fn fill_test_tone_cs16_from_snapshot(
        dst: &mut [u8],
        n_pairs: usize,
        lut16: &[u32; 16],
        start_phase: u32,
        step: u32,
        amp: i32,
    ) {
        debug_assert!(dst.len() >= n_pairs * 4);
        let aligned4 = (dst.as_ptr() as usize & 3) == 0;
        if aligned4 && step == (1u32 << 28) && (start_phase & 0x0FFF_FFFF) == 0 {
            let mut p = ((start_phase >> 28) & 0xF) as usize;
            let dst_w = dst.as_mut_ptr() as *mut u32;
            let mut i = 0usize;
            while i + 4 <= n_pairs {
                let w0 = lut16[p];
                let w1 = lut16[(p + 1) & 0xF];
                let w2 = lut16[(p + 2) & 0xF];
                let w3 = lut16[(p + 3) & 0xF];
                // SAFETY: `dst` is 4-byte aligned and `i + 4 <= n_pairs <= dst.len() / 4`.
                unsafe {
                    *dst_w.add(i) = w0;
                    *dst_w.add(i + 1) = w1;
                    *dst_w.add(i + 2) = w2;
                    *dst_w.add(i + 3) = w3;
                }
                p = (p + 4) & 0xF;
                i += 4;
            }
            while i < n_pairs {
                unsafe {
                    *dst_w.add(i) = lut16[p];
                }
                p = (p + 1) & 0xF;
                i += 1;
            }
            return;
        }

        let mut phase = start_phase;
        if aligned4 {
            let dst_w = dst.as_mut_ptr() as *mut u32;
            for i in 0..n_pairs {
                let idx = (phase >> 24) as u8;
                phase = phase.wrapping_add(step);
                let i_val = ((cos_q15(idx) as i32 * amp) >> 15) as i16;
                let q_val = ((sin_q15(idx) as i32 * amp) >> 15) as i16;
                let w = ((i_val as u16) as u32) | (((q_val as u16) as u32) << 16);
                unsafe {
                    *dst_w.add(i) = w;
                }
            }
        } else {
            for i in 0..n_pairs {
                let idx = (phase >> 24) as u8;
                phase = phase.wrapping_add(step);
                let i_val = ((cos_q15(idx) as i32 * amp) >> 15) as i16;
                let q_val = ((sin_q15(idx) as i32 * amp) >> 15) as i16;
                let off = i * 4;
                dst[off..off + 2].copy_from_slice(&i_val.to_le_bytes());
                dst[off + 2..off + 4].copy_from_slice(&q_val.to_le_bytes());
            }
        }
    }

    /// Fill `dst` with `n_pairs` little-endian `CS16` `(i16 I, i16 Q)` test-tone samples.
    #[allow(dead_code)]
    pub fn fill_test_tone_cs16(&mut self, dst: &mut [u8], n_pairs: usize) {
        let (lut16, start_phase, step, amp) = self.snapshot_and_advance_nco(n_pairs);
        Self::fill_test_tone_cs16_from_snapshot(dst, n_pairs, &lut16, start_phase, step, amp);
    }
}
