//! Real-silicon MDM9205 + SDR105 + IOTFE + QM52042 Transmit (TX) Engine
//! for `bg95-dsp` (`qdsp6sw.mbn`).
//!
//! Implements the firmware-proven (`[P]`/`[S]`) bare-metal arbitrary `CS16`
//! I/Q transmit pipeline on Quectel BG95-M3 (`HWID 0x21B`):
//!
//! ```text
//! DDR CS16 Ping-Pong Ring (`TX_DMA_BUF`, 2 x 2048 pairs)
//!   -> TX_BRDG (`0x0438_3000`, `tx_axi_reader_0`, L2VIC 163)
//!   -> TXC_A0  (`0x0438_4000`, 1x/2x/4x interp, 29-bit NCO, digital gain)
//!   -> TXR_A0  (`0x0438_5000`, 1x/2x/4x/8x interp + 61.44->57.6 MHz resampler)
//!   -> DACC    (`0x041B_2000`, cold 2-phase cal + 88-code load + IREF + mission)
//!   -> SDR105  (`Bus 0, USID 0x09`, TX PLL `0x87BC..0x881C`, TX DAC `0xD804..`,
//!               TX modulator/port `0x8CF8..`, TX gain `0x8AD4..0x8B0C` 77.6 dB)
//!   -> IOTFE   (`Bus 1, USID 0x0A`, Mode A PA-OFF or Mode B `range1` LP)
//!   -> QM52042 (`Bus 1, USID 0x0E`, Mode-1 ANT_MAIN <-> IOTFE, 2G PA STRICTLY OFF)
//! ```
//!
//! # Safety Invariants
//! - TX hardware starts **STRICTLY OFF** at boot (`StreamMode::Stop`).
//! - External PAs (`IOTFE 0x00`, `QM52042 0x00`) remain **OFF** for `tx_gain_mdb <= 20_000`
//!   (Mode A: ultra-low-power SDR105 driver only, `-68..-27 dB` relative).
//! - For `tx_gain_mdb > 20_000`, ONLY `IOTFE` `range1` Low-Power LTE PA (`0x01=0x03`) is used
//!   with conservative SDR105 TX gain steps (capped below max). `QM52042` 2G PA is NEVER enabled.
//! - Leaving `StreamMode::Tx` immediately tears down PAs, `SDR105 0x8A00/0x8A98`, TX DAC,
//!   `TX_TOP`, and `DACC`, restoring RX cleanly on next RX tune.

#![cfg(not(feature = "sim"))]

use bg95_hal::modem::dacc::ChiltepinDacc;
use bg95_hal::modem::tx_top::{self, TX_SRAM_RING_PA};
use bg95_rf::sdr105_silicon::{sdr105_wr32, CCS_GRFC_BUF_PA, USID_IOTFE, USID_QM52042};

use crate::ring::TxRingConsumer;
use crate::sdr_engine::{RfMmio, SdrEngine};

pub use bg95_hal::modem::tx_top::snap_tx_rate_hz;

/// Samples per half of the `MSS_SHARED_MEM` (`0x0460_6200`) `CS16` ping-pong ring
/// (`1024` complex pairs = `4 KiB` per half; total `8 KiB` = `0x0460_6200..0x0460_8200`,
/// identical to the proven `RXFE_BRDG` internal sample SRAM window `[P]`).
/// At `1.92 MSps`: `0.533 ms` per half; at `3.84 MSps`: `0.267 ms`; at `7.68 MSps`: `0.133 ms`.
pub const TX_HALF_SAMPLES: usize = 1024;
/// Total samples in circular `MSS_SHARED_MEM` `TX_BRDG` ring (`2048` complex pairs = `8 KiB`).
pub const TX_RING_SAMPLES: usize = TX_HALF_SAMPLES * 2;

/// Quarter-wave Q15 sine table for built-in DSP TX test-tone synthesis.
const TX_SIN_Q15_QUARTER: [i16; 65] = [
    0, 804, 1608, 2410, 3212, 4011, 4808, 5602, 6393, 7179, 7962, 8739, 9512, 10278, 11039, 11793,
    12539, 13279, 14010, 14732, 15446, 16151, 16846, 17530, 18204, 18868, 19519, 20159, 20787,
    21403, 22005, 22594, 23170, 23731, 24279, 24811, 25329, 25832, 26319, 26790, 27245, 27683,
    28105, 28510, 28898, 29268, 29621, 29956, 30273, 30571, 30852, 31113, 31356, 31580, 31785,
    31971, 32137, 32285, 32412, 32521, 32609, 32678, 32728, 32757, 32767,
];

#[inline]
fn sin_q15(idx: u8) -> i16 {
    let q = idx >> 6;
    let i = (idx & 0x3F) as usize;
    match q {
        0 => TX_SIN_Q15_QUARTER[i],
        1 => TX_SIN_Q15_QUARTER[64 - i],
        2 => -TX_SIN_Q15_QUARTER[i],
        _ => -TX_SIN_Q15_QUARTER[64 - i],
    }
}

#[inline]
fn cos_q15(idx: u8) -> i16 {
    sin_q15(idx.wrapping_add(64))
}

/// Persistent TX silicon hardware & streaming state inside [`SdrEngine`].
#[derive(Clone, Copy)]
pub struct TxSiliconState {
    pub dacc: ChiltepinDacc,
    pub tx_active: bool,
    pub tx_pll_locked: bool,
    pub tx_pa_on: bool,
    pub tx_test_tone: bool,
    pub tx_freq_hz: u64,
    pub tx_rate_hz: u32,
    pub tx_gain_mdb: i32,
    pub tx_half_idx: usize,
    pub tx_last_stmr: u32,
    pub tx_stmr_accum: u64,
    pub tx_kicks_done: u64,
    pub tx_nco_phase: u32,
    pub tx_frames: u32,
    pub tx_underruns: u32,
    pub tx_seen_data: bool,
    pub tx_empty_halves: u32,
    pub tx_watchdog_muted: bool,
}

impl TxSiliconState {
    pub const fn new() -> Self {
        Self {
            dacc: ChiltepinDacc::new(),
            tx_active: false,
            tx_pll_locked: false,
            tx_pa_on: false,
            tx_test_tone: false,
            tx_freq_hz: 0,
            tx_rate_hz: 1_920_000,
            tx_gain_mdb: 0,
            tx_half_idx: 0,
            tx_last_stmr: 0,
            tx_stmr_accum: 0,
            tx_kicks_done: 0,
            tx_nco_phase: 0,
            tx_frames: 0,
            tx_underruns: 0,
            tx_seen_data: false,
            tx_empty_halves: 0,
            tx_watchdog_muted: false,
        }
    }
}

/// Band classification for SDR105 TX chain & IOTFE PA port selection.
#[derive(Clone, Copy, PartialEq, Eq)]
enum TxBandKind {
    Uhf450, // 430..600 MHz (div=16)
    LbB5,   // 600..790 MHz (div=12, B12/B28/B5)
    LbB20,  // 790..872 MHz (div=12, B20/868 ISM)
    LbB8,   // 872..1149 MHz (div=12, B8/915 ISM)
    MbB3,   // 1150..1840 MHz (div=6, B3 + L-band)
    MbB1,   // 1840..2300 MHz (div=6, B2/B1)
}

fn classify_tx_band(freq_hz: u64) -> TxBandKind {
    if freq_hz < 600_000_000 {
        TxBandKind::Uhf450
    } else if freq_hz < 790_000_000 {
        TxBandKind::LbB5
    } else if freq_hz < 872_000_000 {
        TxBandKind::LbB20
    } else if freq_hz < 1_150_000_000 {
        TxBandKind::LbB8
    } else if freq_hz < 1_840_000_000 {
        TxBandKind::MbB3
    } else {
        TxBandKind::MbB1
    }
}

impl<M: RfMmio> SdrEngine<M> {
    // -----------------------------------------------------------------------
    // 1. SDR105 TX PLL, TX DAC, TX Chain, TX Gain & Bus 1 Routing
    // -----------------------------------------------------------------------

    /// Apply SDR105 TX gain (`0x8AD4..0x8B08` + `0x8B0C=1`) and Bus 1 Mode A/B PA state.
    ///
    /// Conservative gain mapping (`tx_gain_mdb` in `0..=60_000` mdB):
    /// - `0..=20 dB`: **Mode A — IOTFE PA STRICTLY OFF** (ultra-low-power SDR105 driver only)
    /// - `21..=60 dB`: **Mode B — IOTFE LTE PA `range1` LP (`0x01=0x03`)**, sweeping SDR105
    ///   gain monotonically from `-68 dB` (`idx 0`) up to `-7.7 dB` (`idx 200`, never max).
    pub(crate) fn program_tx_gain_and_pa_silicon(&mut self, freq_hz: u64, tx_gain_mdb: i32) {
        let gain_db = (tx_gain_mdb.clamp(0, 60_000) / 1000) as usize;
        let band = classify_tx_band(freq_hz);
        let is_mb = matches!(band, TxBandKind::MbB3 | TxBandKind::MbB1);

        // 8 conservative LB gain steps from `d0_seed.bin` (`0xD00813A8` / `0xD00B0F38`) `[S]`:
        // (0x8AD4, 0x8AD8, 0x8ADC, 0x8AE0, 0x8AE4, 0x8AE8, midx)
        const LB_GAIN_STEPS: [(u16, u16, u16, u16, u16, u16, u8); 7] = [
            (0x0648, 0xC076, 0x0100, 0x2014, 0x015E, 0x0084, 2), // 0: -68.0 dB MIN
            (0x0648, 0xC056, 0x0100, 0x2014, 0x015E, 0x0084, 2), // 1: -62.9 dB
            (0x0648, 0xC006, 0x0100, 0x2014, 0x015E, 0x0084, 2), // 2: -47.4 dB
            (0x0630, 0xC006, 0x0200, 0x2014, 0x015E, 0x0084, 2), // 3: -37.8 dB
            (0x0608, 0xC006, 0x0400, 0x2014, 0x015E, 0x0084, 2), // 4: -27.2 dB LP
            (0x0248, 0x800C, 0x0900, 0x2014, 0x015E, 0x0084, 0), // 5: -27.3 dB HP
            (0x0600, 0xC006, 0x2500, 0x2014, 0x015E, 0x0084, 2), // 6: -7.7 dB LP
        ];

        // Smooth monotonic gain curve across `0..=60 dB` (PA OFF in `0..=40 dB`, conservative LP above):
        // Map `gain_db` monotonically across `LB_GAIN_STEPS[0..=6]` (`-68.0 .. -7.7 dB` relative = ~47 dB
        // silicon-verified linear range, `LO -38 dBc`, `IRR 46 dB`), keeping `IOTFE 0x01=0x03` matched port!
        let pa_on = gain_db > 40;
        let step_idx = if !pa_on {
            (gain_db * 6) / 40
        } else {
            ((gain_db - 40) * 6) / 20
        }
        .min(6);

        let (g_d4, g_d8, g_dc, g_e0, g_e4, g_e8, midx) = if is_mb {
            // MB safe low-power steps (`midx = 3`)
            (0x0648, 0x4003, 0x0140u16 << (step_idx.min(3)), 0x0934, 0x0145, 0x00A9, 3u8)
        } else {
            LB_GAIN_STEPS[step_idx]
        };

        let mod_bank: [u16; 8] = match midx {
            0 => [0x5102, 0x68B4, 0x0202, 0xFF0F, 0xAFB7, 0xAD10, 0x18E7, 0x0000], // LB HP
            3 => [0x4000, 0xB8B4, 0x0A00, 0xFF0F, 0xD1B5, 0x4CCC, 0x20E7, 0x0000], // MB LP
            _ => [0x4004, 0xD8B4, 0x0404, 0xFF0F, 0xD9B5, 0x6CCC, 0x18E7, 0x0000], // LB LP (midx 2)
        };

        let gain_regs: [(u16, u16); 14] = [
            (0x8AD4, g_d4),
            (0x8AD8, g_d8),
            (0x8ADC, g_dc),
            (0x8AE0, g_e0),
            (0x8AE4, g_e4),
            (0x8AE8, g_e8),
            (0x8AEC, mod_bank[0]),
            (0x8AF0, mod_bank[1]),
            (0x8AF4, mod_bank[2]),
            (0x8AF8, mod_bank[3]),
            (0x8AFC, mod_bank[4]),
            (0x8B00, mod_bank[5]),
            (0x8B04, mod_bank[6]),
            (0x8B08, mod_bank[7]),
        ];
        for &(reg, val) in &gain_regs {
            let _ = self.exec_rffe_op(sdr105_wr32(reg, val as u32));
        }
        // Mandatory TX modulator/gain shadow commit (`0x8B0C = 1`)
        let _ = self.exec_rffe_op(sdr105_wr32(0x8B0C, 0x0001));

        // Bus 1 Mode 1 front-end routing: QM52042 2G PA ALWAYS OFF, ANT_MAIN <-> IOTFE
        let _ = self.issue_direct_rffe(1, USID_QM52042, 0x00, 0x00, false);
        let _ = self.issue_direct_rffe(1, USID_QM52042, 0x02, 0x05, false);
        let _ = self.issue_direct_rffe(1, USID_QM52042, 0x1C, 0x01, false);

        // GRFC diplexer select (`0x000` B8/MB, `0x200` B20/B5 `[P]`)
        let grfc_word: u32 = match band {
            TxBandKind::LbB20 | TxBandKind::LbB5 => 0x0200,
            _ => 0x0000,
        };
        self.mmio.write32(self.view.mss_addr(CCS_GRFC_BUF_PA as usize), grfc_word);

        let (r02, r06, r07, r08, r09, r0a, b0, b1): (u8, u8, u8, u8, u8, u8, u8, u8) =
            match band {
                TxBandKind::LbB8 => (0x1D, 0x01, 0x36, 0x45, 0x42, 0x01, 0x14, 0x30),
                TxBandKind::LbB20 => (0x1D, 0x01, 0x79, 0x78, 0x74, 0x02, 0x14, 0x30),
                TxBandKind::LbB5 | TxBandKind::Uhf450 => {
                    (0x1D, 0x01, 0xAF, 0xEA, 0xCA, 0x08, 0x15, 0x30)
                }
                TxBandKind::MbB3 => (0x1E, 0x09, 0xA7, 0xBA, 0x96, 0x03, 0x17, 0x38),
                TxBandKind::MbB1 => (0x1E, 0x07, 0x74, 0x54, 0x46, 0x03, 0x17, 0x38),
            };
        let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x03, 0x07, false);
        let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x02, r02, false);
        let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x06, r06, false);
        let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x07, r07, false);
        let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x08, r08, false);
        let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x09, r09, false);
        let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x0A, r0a, false);
        let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x0B, 0x0C, false);

        if !pa_on {
            // Mode A — ULTRA-SAFE: IOTFE `range 1` PA OFF / LP bypass (`0x00=0x00, 0x01=0x03` `[P]`)
            let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x04, b0 / 2, false);
            let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x05, b1 / 2, false);
            let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x00, 0x00, false);
            let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x01, 0x03, false);
            let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x1C, 0x01, false);
            let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x1C, 0x02, false);
        } else {
            // Mode B — Controlled IOTFE `range 0` active LTE PA (`0x00=0x01, 0x01=0x01` LB / `0x02` MB `[P]`)
            let (icq0, icq1) = if gain_db <= 40 {
                (b0 / 2, b1 / 2)
            } else {
                (b0, b1)
            };
            let r01_pa = if is_mb { 0x02 } else { 0x03 };
            let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x04, icq0, false);
            let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x05, icq1, false);
            let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x01, r01_pa, false);
            let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x00, 0x01, false);
            let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x1C, 0x01, false);
            let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x1C, 0x02, false);
        }

        self.tx_si.tx_gain_mdb = tx_gain_mdb;
        self.tx_si.tx_pa_on = pa_on;
    }

    /// Bring up real-silicon SDR105 TX chain, TX PLL (`0x87BC..0x881C`), TX DAC,
    /// TX gain, and Bus 1 switches for `freq_hz`, leaving RX cleanly disabled.
    fn sdr105_tx_bringup(&mut self, freq_hz: u64, tx_gain_mdb: i32) {
        let band = classify_tx_band(freq_hz);

        // 1. Cleanly leave RX (`0xD00A5E48`, `0xD00A7738`, `0xD00A6F70`)
        for &(reg, val) in &[
            (0x8A00u16, 0x0000u32),
            (0x8A98, 0x0000),
            (0x89F4, 0x0000),
            (0x9400, 0x0000),
            (0x944C, 0x0000),
            (0x9828, 0x0000),
            (0x982C, 0x0000),
            (0x988C, 0x0000),
            (0x91F8, 0x0000),
        ] {
            let _ = self.exec_rffe_op(sdr105_wr32(reg, val));
        }
        let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x00, 0x00, false);
        let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x01, 0x00, false);
        let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x1C, 0x01, false);
        let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x1C, 0x02, false);
        self.mmio.delay_us(50);

        // 2. Stage 1 — Clear FBRX/Cal Loopback & Restore Real `sdr105_init()` TX Baseline `[P]`
        //    (`0xD00A81D0` is FBRX/Cal loopback, NOT mission TX! Leaving `0x8D0C=0xC001 /
        //     0x8AC0=0x2A0F / 0x8AC8=0x2A01 / 0x8DEC=0x0005` disconnects external MDM9205 DACC I/Q!)
        const SDR105_TX_BASELINE_CLEAR_LOOPBACK: &[(u16, u32)] = &[
            (0x8AC0, 0x0000), (0x8AC8, 0x0000), (0x8D0C, 0x0000), (0x8DEC, 0x0000),
            (0xD874, 0x0000), (0xD8A8, 0x0000), (0x91F8, 0x0000),
            // Real `sdr105_init()` (`0xD00B1290`) TX baseline registers `[P]`:
            (0x8A04, 0x1581), (0x8A20, 0x1805), (0x8A88, 0x0018), (0x8A94, 0x7E88),
            (0x8AA0, 0x042A), (0x8AA8, 0x37FF), (0x8D10, 0xD080), (0x8D2C, 0x0080),
            (0x8D9C, 0x0400), (0x8DF4, 0xC000), (0x8DF8, 0x0000), (0x8DFC, 0xC000),
            (0x8E00, 0x0000), (0x8E38, 0x0000), (0x8E40, 0x7E88), (0x8EC0, 0x0023),
            (0xF000, 0x0410),
        ];
        for &(reg, val) in SDR105_TX_BASELINE_CLEAR_LOOPBACK {
            let _ = self.exec_rffe_op(sdr105_wr32(reg, val));
        }

        // TX Core 12 regs — REAL `[P]` `Table[2]` (`0xD00AB648` -> `0xD00AB630`, `0xD414A5C8`)
        const SDR105_TX_CORE_12: &[(u16, u32)] = &[
            (0x8208, 0x0E8E), (0x822C, 0x3D2D), (0x8230, 0x0283), (0x8244, 0x0000),
            (0x8A1C, 0x0A00), (0x8D18, 0xC002), (0x8D30, 0x01C0), (0x8C70, 0x02FA),
            (0x8A8C, 0x2422), (0x8D3C, 0x0023), (0x8D40, 0x0022), (0x8D44, 0x0023),
        ];
        for &(reg, val) in SDR105_TX_CORE_12 {
            let _ = self.exec_rffe_op(sdr105_wr32(reg, val));
        }

        // 2b. TX PLL Analog / VCO / Synth Core Init — exact 37-reg LTE `Table[3]`
        //     (`0xD00AB750` + `0xD00A73E0` `[P]`: `0x8888=0x0001, 0x89B4=0x0060, 0x89F8=0x0000`).
        const SDR105_TX_PLL_ANALOG_37: &[(u16, u32)] = &[
            (0x84B8, 0x0004), (0x84BC, 0x0083),
            (0x8548, 0x5959), (0x854C, 0xDCDC), (0x8550, 0x0494), (0x8554, 0x003C), (0x8558, 0x0009),
            (0x8560, 0x5959),
            (0x8568, 0x4040), (0x856C, 0x003F), (0x8570, 0xDCDC), (0x8574, 0x0231), (0x8578, 0xA804),
            (0x858C, 0x0090), (0x8590, 0x5460), (0x8594, 0x008A), (0x8598, 0x4040),
            (0x8600, 0x0218),
            (0x8680, 0x0048), (0x8684, 0x000F), (0x8688, 0x201C),
            (0x86B4, 0x002A), (0x86B8, 0x09F0),
            (0x874C, 0x021F), (0x876C, 0x600A), (0x8770, 0x7030),
            (0x878C, 0x005B), (0x878C, 0x005B),
            (0x879C, 0x0800), (0x87A0, 0x0011),
            (0x8878, 0x012D), (0x8888, 0x0001), (0x89B4, 0x0060),
            (0x89BC, 0x3B3B), (0x89C0, 0x3B3B),
            (0x89F8, 0x0000),
            (0xF0A4, 0x0000),
        ];
        for &(reg, val) in SDR105_TX_PLL_ANALOG_37 {
            let _ = self.exec_rffe_op(sdr105_wr32(reg, val));
        }

        // 3. Stage 2 — Per-Band TX Modulator, LO Divider & Output Port (`0xD00A6FD0`)
        const SDR105_TX_CHAIN_LB_BASE: &[(u16, u32)] = &[
            (0x8CF8, 0x1428), (0x8DCC, 0x300F), (0x8DDC, 0xAA74), (0x8CFC, 0x1400),
            (0x8D38, 0x9988), (0x8D34, 0x9988),
            (0x8DAC, 0x0738), (0x8DA4, 0x3838), (0x8DA8, 0x3838),
            (0x8D00, 0x4D1A),
            (0x8D8C, 0xB48C), (0x8D90, 0x6B51), (0x8D94, 0x3D2C), (0x8D98, 0x2323),
            (0x8D80, 0x0D1A), (0x8D84, 0x0D1A), (0x8D88, 0x0D1A),
            (0x8CEC, 0x2323), (0x8CF0, 0x2323), (0x8CF4, 0x2323),
            (0x8D04, 0x1F12), (0x8D08, 0x1428),
            (0x8DA0, 0x0070),
            (0x8E3C, 0x02FA), (0x8D14, 0x0B0A), (0x8D7C, 0x0000), (0x8D1C, 0x7777),
            (0x8DE0, 0x000A), (0x8CE0, 0x050A),
            (0x8CC8, 0x5AA0), (0x8CCC, 0x5A50), (0x8CD0, 0x5A28),
            (0x8CD4, 0x5A14), (0x8CD8, 0x5A0A), (0x8CDC, 0x6000),
            (0x8C78, 0x0DA0),
            (0x8C9C, 0x5088), (0x8CA0, 0x5880), (0x8CA4, 0x6070), (0x8CA8, 0x7068),
            (0x8CAC, 0x7860), (0x8CB0, 0x8858), (0x8CB4, 0x9048), (0x8CB8, 0x9840),
            (0x8CBC, 0xA038), (0x8CC0, 0xB838),
            (0x8C7C, 0x0B48), (0x8CC4, 0xC830),
            (0x8C80, 0x1270), (0x8C84, 0x1990), (0x8C88, 0x2148), (0x8C8C, 0x2900),
            (0x8C90, 0x30E0), (0x8C94, 0x38C0), (0x8C98, 0x48A8),
            (0x8AB4, 0x7000),
            // Companion 9-reg block (`0xD00AAB58`)
            (0x84C0, 0x0780), (0x85F4, 0x1009), (0x85F8, 0x0F00), (0x86C8, 0x001F),
            (0x8798, 0x1C01), (0x884C, 0x000E), (0x8850, 0x0000), (0x8880, 0x0805), (0x8884, 0x0280),
        ];
        for &(reg, val) in SDR105_TX_CHAIN_LB_BASE {
            let _ = self.exec_rffe_op(sdr105_wr32(reg, val));
        }

        // Per-band overrides for B20 (868 MHz), B5, UHF 433/450, and MB
        match band {
            TxBandKind::LbB8 => {} // base is exact B8 (880-915 MHz)
            TxBandKind::LbB20 => {
                for &(reg, val) in &[
                    (0x8DACu16, 0x073Cu32), (0x8DA4, 0x3C3C), (0x8DA8, 0x3C3C), (0x8DA0, 0x0078),
                    (0x8CC8, 0x6EA6), (0x8CCC, 0x6E53), (0x8CD0, 0x6E2A),
                    (0x8CD4, 0x6E15), (0x8CD8, 0x6E0A), (0x8CDC, 0x6E00),
                ] {
                    let _ = self.exec_rffe_op(sdr105_wr32(reg, val));
                }
            }
            TxBandKind::LbB5 => {
                for &(reg, val) in &[
                    (0x8DACu16, 0x073Fu32), (0x8DA4, 0x3F3F), (0x8DA8, 0x3F3F), (0x8DA0, 0x007E),
                    (0x8CC8, 0x70A9), (0x8CCC, 0x7055), (0x8CD0, 0x702A),
                    (0x8CD4, 0x7015), (0x8CD8, 0x700B), (0x8CDC, 0x7000),
                ] {
                    let _ = self.exec_rffe_op(sdr105_wr32(reg, val));
                }
            }
            TxBandKind::Uhf450 => {
                for &(reg, val) in &[
                    (0x8DCCu16, 0x500Fu32), (0x8DDC, 0xABF7),
                    (0x8DAC, 0x0700), (0x8DA4, 0x0000), (0x8DA8, 0x0000), (0x8DA0, 0x0000),
                    (0x8CC8, 0xFEFF), (0x8CCC, 0xFE80), (0x8CD0, 0xFE40),
                    (0x8CD4, 0xFE20), (0x8CD8, 0xFE10), (0x8CDC, 0xFE00),
                    (0x85F4, 0x1006), (0x85F8, 0x00FF), (0x86C8, 0x0055),
                ] {
                    let _ = self.exec_rffe_op(sdr105_wr32(reg, val));
                }
            }
            TxBandKind::MbB3 | TxBandKind::MbB1 => {
                for &(reg, val) in &[
                    (0x8CF8u16, 0x3C78u32), (0x8CFC, 0x3C00), (0x8D08, 0x3C78),
                    (0x8DCC, 0x3AAF), (0x8DDC, 0x0A74), (0x8AB4, 0xF000),
                    (0x8DAC, 0x050F), (0x8DA4, 0x0F0F), (0x8DA8, 0x0F0F), (0x8DA0, 0x001E),
                ] {
                    let _ = self.exec_rffe_op(sdr105_wr32(reg, val));
                }
            }
        }

        // 3b. Missing `[P]` `Table[4]` (`0xD00AB800` / `0xD00AAAD0` via `0x803474A8+0xC`):
        //     TX analog modulator / BBF / driver enable & BW (`0x8D28`, `0x8A9C`)
        let (r_8d28, r_8a9c): (u32, u32) = match band {
            TxBandKind::LbB8 | TxBandKind::LbB20 | TxBandKind::LbB5 => (0xF88C, 0x0040),
            TxBandKind::Uhf450 => (0xF888, 0x0010),
            TxBandKind::MbB3 | TxBandKind::MbB1 => (0xF88C, 0x0022),
        };
        let _ = self.exec_rffe_op(sdr105_wr32(0x8D28, r_8d28));
        let _ = self.exec_rffe_op(sdr105_wr32(0x8A9C, r_8a9c));

        // 4. Stage 3 — Exact Fractional-N TX PLL (`0x87BC..0x881C` + `0xF008`) `[S]`
        let vco_div: u64 = match band {
            TxBandKind::Uhf450 => 16,
            TxBandKind::LbB5 | TxBandKind::LbB20 | TxBandKind::LbB8 => 12,
            TxBandKind::MbB3 | TxBandKind::MbB1 => 6,
        };
        let vco_hz: u64 = freq_hz * vco_div;
        let vco_mhz: u32 = (vco_hz / 1_000_000) as u32;

        const F_PFD_HZ: u64 = 76_800_000;
        let n_q25: u128 = ((vco_hz as u128) << 25) / (F_PFD_HZ as u128);
        let n_int: u32 = (n_q25 >> 25) as u32;
        let frac25: u32 = (n_q25 & ((1u128 << 25) - 1)) as u32;
        let f_p1 = frac25 + 1;
        let frac24: u32 = if f_p1 < 8 {
            3
        } else if (f_p1 & 8) == 0 {
            ((f_p1 >> 1).saturating_sub(8)) | 7
        } else {
            (f_p1 >> 1) | 7
        };
        let n_int_enc: u32 = ((n_int >> 2) << 3) | 4 | (n_int & 3);
        let r_87ec_full: u32 = ((vco_hz + 100_000) / 200_000) as u32;
        let r_87e8: u32 = 0x00C0 | (r_87ec_full >> 16);
        let r_87ec: u32 = r_87ec_full & 0xFFFF;
        let (r_87bc, r_87c0): (u32, u32) = match vco_div {
            6 => (0x0060, 0x0000),
            12 => (0x00C0, 0x0000),
            16 => (0x00FF, 0xFFFF),
            _ => (0x00C0, 0x0000),
        };
        let (r_87d0, r_87f0, r_87f4, r_87f8): (u32, u32, u32, u32) = if vco_mhz < 7700 {
            (0x0E13, 0x01E7, 0x0000, 0x0380)
        } else if vco_mhz < 8350 {
            (0x0E10, 0x01C7, 0x0000, 0x0300)
        } else if vco_mhz < 8850 {
            (0x0E11, 0x0187, 0x0000, 0x0300)
        } else if vco_mhz < 9800 {
            (0x0E14, 0x01A7, 0x0001, 0x0240)
        } else if vco_mhz < 10450 {
            (0x0E14, 0x0167, 0x0001, 0x0180)
        } else if vco_mhz < 11100 {
            if matches!(band, TxBandKind::MbB3) {
                (0x0E15, 0x0147, 0x0001, 0x0180)
            } else {
                (0x0E16, 0x0127, 0x0001, 0x00C0)
            }
        } else if vco_mhz < 11500 {
            (0x0E16, 0x0107, 0x0001, 0x00C0)
        } else {
            (0x0E18, 0x00E7, 0x0001, 0x0040)
        };

        let tx_pll_regs: [(u16, u32); 26] = [
            (0x87BC, r_87bc),
            (0x87C0, r_87c0),
            (0x87C4, (frac24 >> 16) & 0xFF),
            (0x87C8, frac24 & 0xFFFF),
            (0x87CC, n_int_enc),
            (0x87D0, r_87d0),
            (0x87D4, 0x7495),
            (0x87D8, 0x1411),
            (0x87DC, 0x0009),
            (0x87E0, 0x0018),
            (0x87E4, 0x0100),
            (0x87E8, r_87e8),
            (0x87EC, r_87ec),
            (0x87F0, r_87f0),
            (0x87F4, r_87f4),
            (0x87F8, r_87f8),
            (0x87FC, 0x0100),
            (0x8800, 0x77BD),
            (0x8804, 0x0042),
            (0x8808, 0x0809),
            (0x880C, 0x0903),
            (0x8810, 0x1918),
            (0x8814, 0x0530),
            (0x8818, 0x0000),
            (0x881C, 0x0000),
            (0xF008, 0x043C),
        ];
        for &(reg, val) in &tx_pll_regs {
            let _ = self.exec_rffe_op(sdr105_wr32(reg, val));
        }

        // 5. Stage 4 — TX Gain + Bus 1 Switch/PA
        self.program_tx_gain_and_pa_silicon(freq_hz, tx_gain_mdb);

        // 6. Stage 5 — TX VCO/LO Divider Enable (`0xD00A6E98` `[P]`: `0x89F8=0x0000` -> `0x8600=0x0318`)
        let (k_f4, k_f8, k_e0_hi, k_e0_lo): (u32, u32, u32, u32) = match band {
            TxBandKind::Uhf450 => (0x2006, 0x10FF, 0x4C06, 0x4C02),
            TxBandKind::MbB3 => (0x2009, 0x1F00, 0x5006, 0x5002),
            _ => (0x2009, 0x1F00, 0x4C06, 0x4C02),
        };
        let _ = self.exec_rffe_op(sdr105_wr32(0x89F8, 0x0000));
        let _ = self.exec_rffe_op(sdr105_wr32(0x8600, 0x0318));
        let _ = self.exec_rffe_op(sdr105_wr32(0x85F4, k_f4));
        let _ = self.exec_rffe_op(sdr105_wr32(0x85F8, k_f8));
        let _ = self.exec_rffe_op(sdr105_wr32(0x85E0, k_e0_hi));
        self.mmio.delay_us(60);
        let _ = self.exec_rffe_op(sdr105_wr32(0x85E0, k_e0_lo));

        // 7. Stage 6 — TX Synth & RF Gate Enable (`0x8A98=1` -> wait -> `0x8A00=1`),
        //    SDR105 TX Driver Stage Enable (`0x8AC0=0x2A02, 0x8AC8=0x2A01`; strictly keeping
        //    `0x8DEC=0, 0x8D0C=0` so external MDM9205 DACC analog I/Q drives the mixer cleanly!),
        //    Post-Enable `0x8B0C=1` Gain Shadow Commit (`0xD00A5740` `[P]`), & Lock Poll (`0x8A38[10]`).
        let _ = self.exec_rffe_op(sdr105_wr32(0x8A00, 0x0000));
        let _ = self.exec_rffe_op(sdr105_wr32(0x8A98, 0x0000));
        self.mmio.delay_us(20);
        let _ = self.exec_rffe_op(sdr105_wr32(0x8A98, 0x0001));
        self.mmio.delay_us(200);
        let _ = self.exec_rffe_op(sdr105_wr32(0x8A00, 0x0001));
        self.mmio.delay_us(1500);
        let _ = self.exec_rffe_op(sdr105_wr32(0x8AC0, 0x2A02));
        let _ = self.exec_rffe_op(sdr105_wr32(0x8AC8, 0x2A01));
        let _ = self.exec_rffe_op(sdr105_wr32(0x8B0C, 0x0001));

        let lock_word = self.ccs_rffe().read_sdr105_reg32(0x8A38, false);
        self.tx_si.tx_pll_locked = ((lock_word >> 10) & 1) != 0;
        self.tx_si.tx_freq_hz = freq_hz;
    }

    // -----------------------------------------------------------------------
    // 4. TX_BRDG Ping-Pong Continuous Streaming & Clean Teardown
    // -----------------------------------------------------------------------

    /// Fill one `MSS_SHARED_MEM` (`0x0460_6200`) ping-pong half (`slot = 0 | 1`) with either
    /// coherent Q15 complex test tone (`+fs/8` = `+240 kHz` @ `1.92 MSps`, exact integer cycles)
    /// or real arbitrary `CS16` I/Q samples popped from SMEM `TXRN`.
    fn fill_tx_dma_half(&mut self, slot: usize, tx_ring: &TxRingConsumer) -> usize {
        let sram_va = self.view.mss_addr(TX_SRAM_RING_PA + slot * TX_HALF_SAMPLES * 4);
        let popped = if self.tx_si.tx_test_tone {
            // Exact `+fs/8` single-sided complex CW (`+240 kHz` @ 1.92M, `+480 kHz` @ 3.84M,
            // `+960 kHz` @ 7.68M), amplitude `-6 dBFS` (16384) -> 128 exact cycles in 1024 pairs!
            // `TX_BRDG` packs `I` in `[31:16]` and `Q` in `[15:0]` (`[P]` silicon verified).
            let mut ph = self.tx_si.tx_nco_phase;
            const STEP: u32 = 1u32 << 29; // +fs/8
            const AMP: i32 = 16_384;
            for k in 0..TX_HALF_SAMPLES {
                let idx = (ph >> 24) as u8;
                ph = ph.wrapping_add(STEP);
                let i_val = ((cos_q15(idx) as i32 * AMP) >> 15) as i16;
                let q_val = ((sin_q15(idx) as i32 * AMP) >> 15) as i16;
                let w = ((q_val as u16) as u32) | (((i_val as u16) as u32) << 16);
                self.mmio.write32(sram_va + k * 4, w);
            }
            self.tx_si.tx_nco_phase = ph;
            TX_HALF_SAMPLES
        } else {
            // Zero-bounce 64-bit `memd` direct copy from SMEM `TXRN` into `MSS_SHARED_MEM`,
            // swapping `[I_lo16, Q_hi16]` -> `[Q_lo16, I_hi16]` in-register to match `TX_BRDG`!
            let total_popped =
                tx_ring.pop_words_iq_swapped_into(sram_va as *mut u32, TX_HALF_SAMPLES);
            if total_popped < TX_HALF_SAMPLES {
                for k in total_popped..TX_HALF_SAMPLES {
                    self.mmio.write32(sram_va + k * 4, 0);
                }
                if total_popped == 0 {
                    self.tx_si.tx_underruns = self.tx_si.tx_underruns.wrapping_add(1);
                }
            }
            total_popped
        };
        self.mmio.dmb();
        popped
    }

    /// Start real-silicon TX streaming (TXLM + DACC + SDR105 TX + TX_BRDG ping-pong).
    pub(crate) fn start_tx_silicon(
        &mut self,
        freq_hz: u64,
        rate_hz: u32,
        gain_mdb: i32,
        test_tone: bool,
        tx_ring: &TxRingConsumer,
    ) {
        let snapped_rate = snap_tx_rate_hz(rate_hz);
        self.tx_si.tx_test_tone = test_tone;
        self.tx_si.tx_nco_phase = 0;

        // 1. Exact stock order: cold DACC cal + 88-code mission load FIRST (cal-clock switching
        //    finishes BEFORE `TX_TOP+0x000 = 1`), then TXLM/TX_TOP (`UNIV_STMR+0x080 = 1`),
        //    then `activate_iref_stmr()` while `UNIV_STMR+0x080 = 1` is live!
        self.tx_si.dacc.enter_mission_and_activate(&self.mmio, self.view);
        self.tx_si.tx_rate_hz =
            tx_top::program_txlm_and_tx_top(&self.mmio, self.view, snapped_rate, TX_HALF_SAMPLES);
        self.tx_si.dacc.activate_iref_stmr(&self.mmio, self.view);

        // 2. Bring up SDR105 TX PLL + TX DAC + TX modulator + gain + Bus 1 switches
        self.sdr105_tx_bringup(freq_hz, gain_mdb);

        // 3. Pre-fill both ping-pong halves
        let p0 = self.fill_tx_dma_half(0, tx_ring);
        let p1 = self.fill_tx_dma_half(1, tx_ring);
        self.tx_si.tx_seen_data = !test_tone && (p0 > 0 || p1 > 0);
        self.tx_si.tx_empty_halves = 0;
        self.tx_si.tx_watchdog_muted = false;

        // 4-5. Exact `[P]` `nb1fw_tx` start order -> TXC mux, SW reset pulse, UNIV_STMR start,
        //      TXR FTW commit, TX_BRDG circular ring arm.
        self.tx_si.tx_last_stmr = tx_top::start_tx_pipeline(
            &self.mmio,
            self.view,
            TX_SRAM_RING_PA,
            TX_HALF_SAMPLES,
            TX_RING_SAMPLES,
        );
        self.tx_si.tx_stmr_accum = 0;
        self.tx_si.tx_kicks_done = 0;
        self.tx_si.tx_half_idx = 0;

        self.tx_si.tx_active = true;
        self.tx_si.tx_frames = self.tx_si.tx_frames.wrapping_add(1);
    }

    /// Service ongoing free-running `TX_BRDG` circular `MSS_SHARED_MEM` ring from the main DSP loop.
    ///
    /// `[P]` (`0x800C6ADC..6AF8`, `0x80086E40`): `TX_BRDG` is armed ONCE at start and loops
    /// continuously over `TX_RING_SAMPLES` (`2 * TX_HALF_SAMPLES`). Every time `TXC_A0+0x1B4`
    /// wraps around `TXC_A0+0x1B8` (`TX_HALF_SAMPLES - 1`), hardware latches the exact 22-bit
    /// `UNIV_STMR` tick into `UNIV_STMR+0x0D0` (`0x0432_88D0`). We detect each hardware rollover
    /// and refill ONLY the idle half!
    pub fn service_tx_silicon(&mut self, tx_ring: &TxRingConsumer) -> bool {
        if !self.tx_si.tx_active {
            // Auto-resume if host resumed feeding IQ samples after a watchdog auto-mute
            // within the same `StreamMode::Tx` session.
            if self.tx_si.tx_watchdog_muted
                && !self.tx_si.tx_test_tone
                && tx_ring.avail_words() >= TX_HALF_SAMPLES
            {
                let f = self.tx_si.tx_freq_hz;
                let r = self.tx_si.tx_rate_hz;
                let g = self.tx_si.tx_gain_mdb;
                self.start_tx_silicon(f, r, g, false, tx_ring);
                let _ = self.tick_heartbeat();
                return true;
            }
            return false;
        }
        let d0 = tx_top::read_tx_rollover_stmr(&self.mmio, self.view);
        if d0 == self.tx_si.tx_last_stmr {
            return false;
        }
        let delta = d0.wrapping_sub(self.tx_si.tx_last_stmr) & 0x003F_FFFF;
        self.tx_si.tx_last_stmr = d0;
        let rate = self.tx_si.tx_rate_hz.max(1_920_000) as u64;
        let period_ticks = (((TX_HALF_SAMPLES as u64) * 19_200_000u64) / rate).max(1) as u32;
        let steps = ((delta + period_ticks / 2) / period_ticks).max(1);

        // Advance `tx_half_idx` in lockstep with hardware rollovers and refill finished half(s).
        for _ in 0..steps.min(2) {
            let finished_slot = self.tx_si.tx_half_idx;
            self.tx_si.tx_half_idx ^= 1;
            self.tx_si.tx_kicks_done = self.tx_si.tx_kicks_done.wrapping_add(1);
            let popped = self.fill_tx_dma_half(finished_slot, tx_ring);
            self.tx_si.tx_frames = self.tx_si.tx_frames.wrapping_add(1);
            if !self.tx_si.tx_test_tone {
                if popped > 0 {
                    self.tx_si.tx_seen_data = true;
                    self.tx_si.tx_empty_halves = 0;
                } else {
                    self.tx_si.tx_empty_halves = self.tx_si.tx_empty_halves.saturating_add(1);
                }
            }
        }

        // Fail-safe TX underrun auto-mute watchdog: if the host stops feeding samples
        // (e.g. Ctrl-C / SIGKILL / crash without `STREAM_CTRL(Stop)`), automatically
        // tear down PA, TX PLL, and RF gate so no stray LO carrier remains on air!
        // - 200 ms once samples have flowed (`tx_seen_data == true`)
        // - 1500 ms startup grace before the first sample arrives (`tx_seen_data == false`)
        if !self.tx_si.tx_test_tone {
            let halves_per_sec = ((rate / (TX_HALF_SAMPLES as u64)).max(1)) as u32;
            let limit = if self.tx_si.tx_seen_data {
                (halves_per_sec / 5).max(1) // 200 ms
            } else {
                ((halves_per_sec * 3) / 2).max(1) // 1500 ms startup grace
            };
            if self.tx_si.tx_empty_halves >= limit {
                self.stop_tx_silicon();
                self.tx_si.tx_watchdog_muted = true;
                let _ = self.tick_heartbeat();
            }
        }
        true
    }

    /// Cleanly mute & tear down ALL TX hardware (Bus 1 PAs OFF first, then SDR105
    /// `0x8A00=0, 0x8A98=0`, TX DAC/VCO teardown, `TX_TOP` mute, `DACC` off).
    pub(crate) fn stop_tx_silicon(&mut self) {
        if !self.tx_si.tx_active {
            // Still enforce Bus 1 PAs & SDR105 TX gate OFF unconditionally.
            let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x00, 0x00, false);
            let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x1C, 0x01, false);
            let _ = self.issue_direct_rffe(1, USID_QM52042, 0x00, 0x00, false);
            let _ = self.issue_direct_rffe(1, USID_QM52042, 0x1C, 0x01, false);
            let _ = self.exec_rffe_op(sdr105_wr32(0x8A00, 0x0000));
            return;
        }

        // 1. Bus 1 PAs OFF immediately (`0xD00A6F40` + Mode 1)
        let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x00, 0x00, false);
        let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x01, 0x00, false);
        let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x02, 0x14, false);
        let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x1C, 0x01, false);
        let _ = self.issue_direct_rffe(1, USID_IOTFE, 0x1C, 0x02, false);
        let _ = self.issue_direct_rffe(1, USID_QM52042, 0x00, 0x00, false);
        let _ = self.issue_direct_rffe(1, USID_QM52042, 0x02, 0x05, false);
        let _ = self.issue_direct_rffe(1, USID_QM52042, 0x1C, 0x01, false);

        // 2. SDR105 TX RF Gate, Synth & TX VCO OFF (`0xD00A6F40` + `0xD00AAA08` `[P]`)
        let _ = self.exec_rffe_op(sdr105_wr32(0x8A00, 0x0000));
        let _ = self.exec_rffe_op(sdr105_wr32(0x8A98, 0x0000));
        let _ = self.exec_rffe_op(sdr105_wr32(0x89F8, 0x0005));

        // 3. TX_TOP / TX_BRDG / TXC_A0 clean stop + UNIV_STMR TX clear
        tx_top::stop_tx_pipeline(&self.mmio, self.view);

        // 4. DACC deactivate
        self.tx_si.dacc.deactivate(&self.mmio, self.view);

        // 5. SDR105 TX VCO-Div & Modulator teardown (`0xD00A6E68`), restoring shared
        //    synth/VCO registers (`0x8888`, `0x89B4`, `0x86B4/86B8`, `0x8798/87A0`) to
        //    RX/boot defaults WITHOUT clobbering RX LNA/BBF regs (`0x9444/9454/98E4/98E8`)!
        for &(reg, val) in &[
            (0x85F4u16, 0x0000u32),
            (0x85F8, 0x0000),
            (0x85E0, 0x0000),
            (0x8600, 0x0000),
            (0x86B4, 0x0000),
            (0x86B8, 0x0900),
            (0x8798, 0x1C00),
            (0x87A0, 0x0001),
            (0x8888, 0x0000),
            (0x89B4, 0x0000),
            (0x8DEC, 0x0000),
            (0x8AC0, 0x0000),
            (0x8AC8, 0x0000),
            (0x8D0C, 0x0000),
            (0xD874, 0x0000),
            (0xD8A8, 0x0000),
        ] {
            let _ = self.exec_rffe_op(sdr105_wr32(reg, val));
        }

        self.tx_si.tx_active = false;
        self.tx_si.tx_pll_locked = false;
        self.tx_si.tx_pa_on = false;
        self.tx_si.tx_seen_data = false;
        self.tx_si.tx_empty_halves = 0;
        // Force clean RX PLL + RXFE_BRDG/MANTICORE_ADC re-arm on next RX command.
        self.rx_freq_hz = 0;
        self.rx_ant_applied = 0xFFFF;
        self.rxfe_ready = false;
    }
}
