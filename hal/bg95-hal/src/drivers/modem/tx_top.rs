//! MDM9205 `TX_TOP` / `TX_BRDG` / `TXC_A0` / `TXR_A0` digital transmit datapath
//! driver (`PA 0x0438_0000..0x0438_5FFF`).
//!
//! Implements the silicon-verified TXLM programming (`1.92`, `3.84`, `7.68 MSps`),
//! free-running circular `TX_BRDG` AXI Reader 0 ring arming, `TXC`/`TXR` SW reset
//! pulse, `UNIV_STMR` TX-start strobe, hardware rollover polling, and clean teardown.

use bg95_pac::offsets::dsp::{
    mss_perph as perph_reg, tx as tx_reg, tx_brdg as brdg_reg, txc_a0 as txc_reg,
    txr_a0 as txr_reg, univ_stmr as stmr_reg,
};
use bg95_rf::rxfe_tx_silicon::{
    SiliconAddrView, MSS_PERPH_BASE_PA, TX_TOP_BASE_PA, UNIV_STMR_BASE_PA,
};

use crate::mmio::Mmio;

/// Proven `MSS_SHARED_MEM` physical base accessible to `TX_BRDG` AXI Reader 0.
pub const TX_SRAM_RING_PA: usize = 0x0460_6200;

/// Snap a requested TX sample rate to supported MDM9205 native TXLM rates
/// (`1.92`, `3.84`, or `7.68 MSps`).
#[inline]
pub const fn snap_tx_rate_hz(rate_hz: u32) -> u32 {
    if rate_hz >= 5_760_000 {
        7_680_000
    } else if rate_hz >= 2_880_000 {
        3_840_000
    } else {
        1_920_000
    }
}

/// Select `(TXC_A0+0x004, TXR_A0+0x000)` interpolation control words for a
/// snapped TX rate on the 115.2 MHz TXDAC clock.
#[inline]
pub const fn tx_interp_regs(rate_hz: u32) -> (u32, u32) {
    match snap_tx_rate_hz(rate_hz) {
        1_920_000 => (0x00CC_007A, 0x0000_000E), // 4x * TXR -> 1.92 MSps
        3_840_000 => (0x00CC_006A, 0x0000_000E), // 2x * TXR -> 3.84 MSps
        _ => (0x00CC_0062, 0x0000_000E),         // 1x * TXR -> 7.68 MSps
    }
}

/// Program `UNIV_STMR` ch0, `TX_TOP` (`0x0438_0000`), `TXC_A0` (`0x0438_4000`),
/// and `TXR_A0` (`0x0438_5000`) for `rate_hz` and `half_samples` per ping-pong half.
///
/// Returns the snapped native TX sample rate (`1_920_000`, `3_840_000`, or `7_680_000`).
pub fn program_txlm_and_tx_top<M: Mmio>(
    mmio: &M,
    view: SiliconAddrView,
    rate_hz: u32,
    half_samples: usize,
) -> u32 {
    let snapped = snap_tx_rate_hz(rate_hz);
    let (txc_004, txr_000) = tx_interp_regs(snapped);

    let perph = view.mss_addr(MSS_PERPH_BASE_PA);
    let stmr = view.mss_addr(UNIV_STMR_BASE_PA);
    let tx = view.mss_addr(TX_TOP_BASE_PA);
    let txc = view.mss_addr(txc_reg::PA_BASE);
    let txr = view.mss_addr(txr_reg::PA_BASE);

    // UNIV_STMR channel 0 valid (`+0x080 = 1`)
    mmio.write32(stmr + stmr_reg::STMR_CH_CTRL_080, 1);
    for &off in &[
        stmr_reg::STMR_CH_VALID_088,
        stmr_reg::STMR_CH_CODE_090,
        stmr_reg::STMR_TX_ACT_108,
        stmr_reg::STMR_TX_ACT_110,
        stmr_reg::STMR_TX_ACT_118,
        stmr_reg::STMR_TX_ACT_120,
        stmr_reg::STMR_TXDAC_ACT_130,
        stmr_reg::STMR_TXDAC_ACT_138,
        stmr_reg::STMR_TX_ACT_140,
        stmr_reg::STMR_TX_ACT_148,
    ] {
        mmio.write32(stmr + off, 0);
    }

    // Mission TX clocks (`115.2 MHz` TXDAC)
    mmio.write32(perph + perph_reg::MODEM_TX_CLK_CFG, 0x0004_400D);
    mmio.write32(perph + perph_reg::MODEM_TXDAC_CLK_EN, 0x0000_0001);
    mmio.dmb();

    // TX_TOP base + TXC/TXR clean reset pulse
    mmio.write32(tx + tx_reg::TX_TOP_EN_000, 1);
    mmio.write32(tx + tx_reg::TX_MEM_ACCESS_030, 0);
    mmio.write32(tx + tx_reg::TX_CFG_0E4, 3);
    mmio.dmb();
    mmio.delay_us(5);
    mmio.write32(tx + tx_reg::TX_CFG_0E4, 0);
    mmio.dmb();
    mmio.write32(tx + tx_reg::TX_CFG_004, 0);
    mmio.write32(tx + tx_reg::TX_CFG_00C, 0);
    mmio.write32(tx + tx_reg::TX_ACTIVE_CH_ATTR_010, 0);
    mmio.write32(tx + tx_reg::TX_MEM_ACCESS_030, 3);
    mmio.write32(tx + tx_reg::TX_CFG_038, 0);
    mmio.write32(tx + tx_reg::TX_CFG_03C, 0);
    mmio.write32(tx + tx_reg::TX_CFG_0BC, 0);
    mmio.write32(tx + tx_reg::TX_CTRL_0C8, 0);
    mmio.write32(tx + tx_reg::TX_CTRL_0CC, 0);

    // TXC_A0 (`0x0438_4000`)
    mmio.write32(txc + txc_reg::TXC_SLOT_004, txc_004);
    mmio.write32(txc + txc_reg::TXC_CFG_010, 0x0000_026E);
    mmio.write32(txc + txc_reg::TXC_CFG_014, 0x0000_026E);
    for &off in &[
        txc_reg::TXC_CFG_024,
        txc_reg::TXC_CFG_028,
        txc_reg::TXC_CFG_038,
        txc_reg::TXC_CFG_03C,
        txc_reg::TXC_CFG_040,
        txc_reg::TXC_CFG_080,
        txc_reg::TXC_CFG_084,
        txc_reg::TXC_CFG_088,
        txc_reg::TXC_CFG_08C,
        txc_reg::TXC_CFG_090,
        txc_reg::TXC_CFG_0A0,
        txc_reg::TXC_CFG_0A4,
        txc_reg::TXC_CFG_0A8,
        txc_reg::TXC_CFG_0AC,
        txc_reg::TXC_CFG_0B0,
        txc_reg::TXC_CFG_0B4,
        txc_reg::TXC_CFG_0D0,
        txc_reg::TXC_CFG_0D4,
        txc_reg::TXC_CFG_0F8,
        txc_reg::TXC_CFG_0FC,
        txc_reg::TXC_CFG_100,
        txc_reg::TXC_CFG_168,
        txc_reg::TXC_CFG_16C,
        txc_reg::TXC_CFG_170,
        txc_reg::TXC_CFG_174,
        txc_reg::TXC_CFG_178,
        txc_reg::TXC_CFG_17C,
        txc_reg::TXC_CFG_180,
        txc_reg::TXC_CFG_190,
        txc_reg::TXC_CFG_198,
        txc_reg::TXC_CFG_1A0,
        txc_reg::TXC_CFG_1A8,
        txc_reg::TXC_CFG_1B0,
        txc_reg::TXC_TRIG_1C0,
        txc_reg::TXC_DESC_1CC,
        txc_reg::TXC_CFG_230,
        txc_reg::TXC_CFG_234,
    ] {
        mmio.write32(txc + off, 0);
    }
    mmio.write32(txc + txc_reg::TXC_CFG_0B8, 0x0000_026E);
    mmio.write32(txc + txc_reg::TXC_CFG_0BC, 0x0000_026E);
    mmio.write32(txc + txc_reg::TXC_CFG_0D8, 0x0009_4F01);
    mmio.write32(txc + txc_reg::TXC_CFG_0DC, 0x0009_4F01);
    mmio.write32(txc + txc_reg::TXC_CFG_0F0, 0x0001_0884);
    mmio.write32(txc + txc_reg::TXC_CFG_0F4, 0x0001_0884);
    mmio.write32(txc + txc_reg::TXC_CFG_110, 0x0009_4F01);
    mmio.write32(txc + txc_reg::TXC_CFG_114, 0x0009_4F01);
    mmio.write32(txc + txc_reg::TXC_CFG_160, 0x0000_0800);
    mmio.write32(txc + txc_reg::TXC_CFG_164, 0x0000_0800);
    mmio.write32(
        txc + txc_reg::TXC_CFG_1B8,
        (half_samples.saturating_sub(1) as u32) & 0x000F_FFFF,
    );
    mmio.write32(txc + txc_reg::TXC_CFG_1C4, 0x0000_0001);
    mmio.write32(txc + txc_reg::TXC_DESC_1C8, 0x0000_0009);
    mmio.write32(txc + txc_reg::TXC_RING_1E0, 0x0000_0003);
    mmio.write32(txc + txc_reg::TXC_RING_1E4, 0x0000_0001);
    mmio.write32(txc + txc_reg::TXC_RING_1E8, 0x0000_0001);
    mmio.write32(txc + txc_reg::TXC_RING_1EC, 0x0000_0001);
    mmio.write32(txc + txc_reg::TXC_ENTITY_1F0, 0x0000_00B0);
    mmio.write32(txc + txc_reg::TXC_CFG_220, 0x0000_3000);
    mmio.write32(txc + txc_reg::TXC_CFG_224, 0x0000_3000);
    mmio.write32(txc + txc_reg::TXC_CTRL_000, 0x0000_0006);
    mmio.write32(txc + txc_reg::TXC_CFG_008, 0x0000_0000);

    // TXR_A0 (`0x0438_5000`) + 61.44 -> 57.6 MHz resampler FTW
    mmio.write32(txr + txr_reg::TXR_CTRL_000, txr_000);
    mmio.write32(txr + txr_reg::TXR_CFG_008, 0x0000_0003);
    mmio.write32(txr + txr_reg::TXR_STATUS_00C, 0x1111_1111);
    mmio.write32(txr + txr_reg::TXR_CFG_010, 0x0000_0001);
    for &off in &[
        txr_reg::TXR_CFG_014,
        txr_reg::TXR_CFG_018,
        txr_reg::TXR_CFG_01C,
        txr_reg::TXR_CFG_020,
        txr_reg::TXR_CFG_024,
        txr_reg::TXR_CFG_038,
        txr_reg::TXR_CFG_03C,
        txr_reg::TXR_MODE_040,
        txr_reg::TXR_CFG_050,
    ] {
        mmio.write32(txr + off, 0);
    }
    mmio.dmb();

    snapped
}

/// Arm the free-running circular `TX_BRDG` AXI Reader 0 ring at `sram_ring_pa`.
pub fn arm_tx_brdg_circular<M: Mmio>(
    mmio: &M,
    view: SiliconAddrView,
    sram_ring_pa: usize,
    ring_samples: usize,
    slot: usize,
    half_samples: usize,
) {
    let tx = view.mss_addr(TX_TOP_BASE_PA);
    let brdg = view.mss_addr(brdg_reg::PA_BASE);

    mmio.write32(
        brdg + brdg_reg::TXD_BUFFER_ID_000,
        (ring_samples as u32) & 0x0003_FFFF,
    );
    mmio.write32(brdg + brdg_reg::TXD_BUS_ADDR_004, sram_ring_pa as u32);
    mmio.write32(
        brdg + brdg_reg::TXD_LENGTH_034,
        ((slot * half_samples) as u32) & 0x0003_FFFF,
    );
    mmio.write32(brdg + brdg_reg::TXD_STATUS_010, 0x0000_0001);
    mmio.write32(tx + tx_reg::TX_CTRL_0C8, 0x0000_0009);
    mmio.dmb();
}

/// Execute the silicon-proven `nb1fw_tx` start sequence (`TXC_A0` mux -> `TX_CFG_0E4`
/// SW reset pulse -> re-assert `TXC_A0` -> `UNIV_STMR` TX-START strobe -> `TXR_A0`
/// FTW commit -> `TX_BRDG` circular ring arm -> 150 us settle).
///
/// Returns the initial 22-bit `UNIV_STMR` rollover latch (`STMR_CH_CNT_0D0`).
pub fn start_tx_pipeline<M: Mmio>(
    mmio: &M,
    view: SiliconAddrView,
    sram_ring_pa: usize,
    half_samples: usize,
    ring_samples: usize,
) -> u32 {
    let tx = view.mss_addr(TX_TOP_BASE_PA);
    let txc = view.mss_addr(txc_reg::PA_BASE);
    let txr = view.mss_addr(txr_reg::PA_BASE);
    let stmr = view.mss_addr(UNIV_STMR_BASE_PA);

    // (4a) Configure TXC_A0 AXI Reader 0 mux & active gate
    mmio.write32(
        txc + txc_reg::TXC_CFG_1B8,
        (half_samples.saturating_sub(1) as u32) & 0x000F_FFFF,
    );
    let f0 = (mmio.read32(txc + txc_reg::TXC_ENTITY_1F0) & 0xF0) | 0x06;
    mmio.write32(txc + txc_reg::TXC_ENTITY_1F0, f0);
    mmio.write32(txc + txc_reg::TXC_ENABLE_1F4, 0x0000_0001);
    mmio.write32(txc + txc_reg::TXC_CFG_1B0, 0x0000_0001);
    mmio.write32(txc + txc_reg::TXC_CFG_1A0, 0x0000_0000);
    mmio.dmb();

    // (4b) TXC/TXR SW reset pulse — MUST precede UNIV_STMR, TXR_A0+0x10 & TX_BRDG!
    let r30 = mmio.read32(tx + tx_reg::TX_MEM_ACCESS_030) & 0x18;
    mmio.write32(tx + tx_reg::TX_MEM_ACCESS_030, r30);
    let _ = mmio.read32(tx + tx_reg::TX_CFG_0E4);
    mmio.write32(tx + tx_reg::TX_CFG_0E4, 3);
    let _ = mmio.read32(tx + tx_reg::TX_CFG_0E4); // mandatory AHB sync read
    mmio.write32(tx + tx_reg::TX_CFG_0E4, 0);
    mmio.write32(tx + tx_reg::TX_MEM_ACCESS_030, r30 | 3);
    mmio.dmb();

    // (4c) Re-assert TXC_A0 mux/gate if `+0x0E4` reset cleared any of them
    if (mmio.read32(txc + txc_reg::TXC_ENABLE_1F4) & 1) == 0
        || (mmio.read32(txc + txc_reg::TXC_CFG_1B0) & 1) == 0
    {
        mmio.write32(
            txc + txc_reg::TXC_CFG_1B8,
            (half_samples.saturating_sub(1) as u32) & 0x000F_FFFF,
        );
        let f0b = (mmio.read32(txc + txc_reg::TXC_ENTITY_1F0) & 0xF0) | 0x06;
        mmio.write32(txc + txc_reg::TXC_ENTITY_1F0, f0b);
        mmio.write32(txc + txc_reg::TXC_ENABLE_1F4, 0x0000_0001);
        mmio.write32(txc + txc_reg::TXC_CFG_1B0, 0x0000_0001);
        mmio.write32(txc + txc_reg::TXC_CFG_1A0, 0x0000_0000);
        mmio.dmb();
    }

    // (5a) Schedule UNIV_STMR TX-START strobe ~104 us ahead (+2000 @ 19.2 MHz)
    let now22 = mmio.read32(stmr + stmr_reg::STMR_TIME_300) & 0x003F_FFFF;
    mmio.write32(
        stmr + stmr_reg::STMR_CH_CODE_090,
        now22.wrapping_add(2000) & 0x003F_FFFF,
    );
    mmio.write32(stmr + stmr_reg::STMR_CH_VALID_088, 1);
    mmio.write32(tx + tx_reg::TX_ACTIVE_CH_ATTR_010, 0);
    mmio.dmb();

    // (5b) Commit TXR_A0 resampler FTW AFTER `+0x0E4` reset
    mmio.write32(txr + txr_reg::TXR_STATUS_00C, 0x1111_1111);
    mmio.write32(txr + txr_reg::TXR_CFG_010, 0x0000_0001);
    mmio.dmb();

    // (5c) Arm TX_BRDG circular ring ONCE BEFORE `target22` fires
    arm_tx_brdg_circular(mmio, view, sram_ring_pa, ring_samples, 0, half_samples);
    mmio.delay_us(150);

    read_tx_rollover_stmr(mmio, view)
}

/// Read the 22-bit `UNIV_STMR` TX half-buffer rollover timestamp (`STMR_CH_CNT_0D0`).
#[inline]
pub fn read_tx_rollover_stmr<M: Mmio>(mmio: &M, view: SiliconAddrView) -> u32 {
    let stmr = view.mss_addr(UNIV_STMR_BASE_PA);
    mmio.read32(stmr + stmr_reg::STMR_CH_CNT_0D0) & 0x003F_FFFF
}

/// Cleanly stop `UNIV_STMR` TX trigger, `TX_TOP`, `TX_BRDG`, and `TXC_A0`.
pub fn stop_tx_pipeline<M: Mmio>(mmio: &M, view: SiliconAddrView) {
    let stmr = view.mss_addr(UNIV_STMR_BASE_PA);
    mmio.write32(stmr + stmr_reg::STMR_CH_VALID_088, 0);
    mmio.write32(stmr + stmr_reg::STMR_CH_CODE_090, 0);

    let tx = view.mss_addr(TX_TOP_BASE_PA);
    let brdg = view.mss_addr(brdg_reg::PA_BASE);
    let txc = view.mss_addr(txc_reg::PA_BASE);
    mmio.write32(tx + tx_reg::TX_CTRL_0C8, 0);
    let _ = mmio.read32(brdg + brdg_reg::TXD_STATUS_010);
    mmio.write32(brdg + brdg_reg::TXD_STATUS_010, 0);
    mmio.write32(brdg + brdg_reg::BRDG_ACK_02C, 7);
    mmio.write32(brdg + brdg_reg::BRDG_ACK_02C, 0);
    mmio.write32(txc + txc_reg::TXC_CFG_1B0, 0);
    mmio.write32(txc + txc_reg::TXC_ENABLE_1F4, 0);
    mmio.write32(tx + tx_reg::TX_CFG_0E4, 3);
    mmio.dmb();
    mmio.write32(tx + tx_reg::TX_CFG_0E4, 0);
    mmio.write32(tx + tx_reg::TX_TOP_EN_000, 0);
    mmio.dmb();
}
