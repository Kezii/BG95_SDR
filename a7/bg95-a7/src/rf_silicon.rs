//! Direct silicon hardware MIPI RFFE master & SDR105/IOTFE/QM52042 helpers
//! for Cortex-A7 Secure-World volatile EDL mode (`feature = "edl"`).
//!
//! Rebased onto [`bg95_hal::ccs_rffe::CcsRffe`] + [`bg95_hal::mmio::HardwareMmio`].
//!
//! **TX Safety Posture:** TX PA and SDR105 TX enable (`0x8A00`) remain strictly
//! OFF in all helper sequences (`SAFE_RX_ONLY_TX_OFF_SEQ`).

#![cfg_attr(not(feature = "edl-secure-world"), allow(dead_code))]

use bg95_hal::ccs_rffe::{CcsRffe, CcsRffeMode};
use bg95_hal::mmio::HardwareMmio;
use bg95_rf::rxfe_tx_silicon::SiliconAddrView;
use bg95_rf::sdr105_silicon::{
    compute_sdr105_pll, sdr105_wr32, select_band_for_rx_hz, RffeOp, IOTFE_INIT_SEQ, IOTFE_WAKE_SEQ,
    SAFE_RX_ONLY_TX_OFF_SEQ, SDR105_INIT_SEQ, SDR105_LNA_GAIN_TABLE, SDR105_REG_PLL_LOCK_TRIG,
    SDR105_REG_PLL_LPF_BASE, SDR105_REG_PLL_SYNTH_BASE, SDR105_WAKE_SEQ,
};

const BUS_IDLE_SPINS: u32 = 8_192;
static HW_MMIO: HardwareMmio = HardwareMmio::new();

#[inline]
fn rffe() -> CcsRffe<'static, HardwareMmio> {
    CcsRffe::new(&HW_MMIO, SiliconAddrView::Physical, CcsRffeMode::DirectCpu)
        .with_idle_spins(BUS_IDLE_SPINS)
}

/// Hold CCS Cortex-M3 in reset (`PA 0x0431_FC04 = 0`) for direct CPU MIPI RFFE ownership.
#[inline]
pub fn hold_ccs_m3() {
    rffe().hold_ccs_m3();
}

/// Issue one direct hardware MIPI RFFE transaction on `RFFE_MASTER[bus]`
/// (`0x0431_FD14 + bus * 0x1C`).
pub fn rffe_rw_direct(bus_idx: u8, usid: u8, addr: u16, val: u8, is_read: bool) -> (u8, u8) {
    let (out, status, _ops) = rffe().rw(bus_idx, usid, addr, val, is_read);
    (out, status)
}

/// Execute one typed `RffeOp` directly over `RFFE_MASTER[bus]`.
pub fn exec_op(op: RffeOp) -> bool {
    rffe().exec_op(op).0
}

fn exec_seq(seq: &[RffeOp]) -> u32 {
    rffe().exec_seq(seq)
}

/// Wake & initialize SDR105 (`Bus 0, USID 0x09`) + Qualcomm IOTFE (`Bus 1, USID 0x0A`)
/// in strictly RX-only mode (TX gate `0x8A00 = 0`, IOTFE PA OFF, QM52042 PA OFF).
pub fn init_rx_only_silicon() -> u32 {
    hold_ccs_m3();
    let mut ops = 0u32;
    ops = ops.wrapping_add(exec_seq(&SDR105_WAKE_SEQ));
    ops = ops.wrapping_add(exec_seq(&IOTFE_INIT_SEQ));
    ops = ops.wrapping_add(exec_seq(&IOTFE_WAKE_SEQ));
    ops = ops.wrapping_add(exec_seq(&SDR105_INIT_SEQ));
    ops = ops.wrapping_add(exec_seq(&SAFE_RX_ONLY_TX_OFF_SEQ));
    ops
}

/// Tune SDR105 RX PLL (`Bus 0, USID 0x09`) and Bus 1 RX front-end switches
/// (`QM52042 USID 0x0E` + `IOTFE USID 0x0A`) for `freq_hz`, keeping TX PA strictly OFF.
pub fn tune_rx_silicon(freq_hz: u64) -> u32 {
    hold_ccs_m3();
    let mut ops = exec_seq(&SAFE_RX_ONLY_TX_OFF_SEQ);

    if let Some(band) = select_band_for_rx_hz(freq_hz) {
        let mut sw_ops = [RffeOp::DelayUs(0); 5];
        let n = band.build_rx_rffe_switch(&mut sw_ops);
        ops = ops.wrapping_add(exec_seq(&sw_ops[..n]));
    }

    if let Some(pll) = compute_sdr105_pll(freq_hz, false) {
        let pll_seq = [
            sdr105_wr32(SDR105_REG_PLL_SYNTH_BASE, pll.n_int as u32),
            sdr105_wr32(SDR105_REG_PLL_SYNTH_BASE + 0x04, pll.n_frac & 0xFFFF),
            sdr105_wr32(SDR105_REG_PLL_SYNTH_BASE + 0x08, (pll.n_frac >> 16) & 0x01FF),
            sdr105_wr32(SDR105_REG_PLL_SYNTH_BASE + 0x0C, pll.vco_div as u32),
            sdr105_wr32(SDR105_REG_PLL_LOCK_TRIG, 0x0000_0001),
        ];
        ops = ops.wrapping_add(exec_seq(&pll_seq));
    }
    ops
}

/// Program SDR105 RX LNA/fine-gain LUT (`Bus 0, USID 0x09`, `0x8EDC..0x8EF0`)
/// corresponding to `total_rx_mdb` (`0..=78_000` mdB).
pub fn set_rx_gain_silicon(total_rx_mdb: i32) -> u32 {
    hold_ccs_m3();
    let clamped = total_rx_mdb.clamp(0, 78_000) as usize;
    let step = (clamped * SDR105_LNA_GAIN_TABLE.len()) / 78_001;
    let idx = (SDR105_LNA_GAIN_TABLE.len() - 1).saturating_sub(step);
    let entry = SDR105_LNA_GAIN_TABLE[idx];
    let op = sdr105_wr32(entry.fine_lut_reg, entry.fine_lut_val as u32);
    let _ = exec_op(op);
    1
}

/// Program SDR105 RX baseband filter / PLL LPF code (`Bus 0, USID 0x09`,
/// `SDR105_REG_PLL_LPF_BASE = 0x98F4`) matching the requested RF bandwidth
/// (`200 kHz .. 20 MHz`), while keeping TX PA strictly OFF.
pub fn set_rx_bw_silicon(bw_hz: u32) -> u32 {
    hold_ccs_m3();
    let lpf_code: u32 = match bw_hz {
        0..=500_000 => 0x01,
        500_001..=2_000_000 => 0x02,
        2_000_001..=4_000_000 => 0x03,
        4_000_001..=7_500_000 => 0x04,
        7_500_001..=12_500_000 => 0x05,
        _ => 0x06,
    };
    let mut ops = exec_seq(&SAFE_RX_ONLY_TX_OFF_SEQ);
    let _ = exec_op(sdr105_wr32(SDR105_REG_PLL_LPF_BASE, lpf_code));
    ops = ops.wrapping_add(1);
    ops
}

/// Enforce RX-only safe switch posture when changing RX antenna path (`0=RX_MAIN`,
/// `1=RX_AUX`, `3=LOOPBACK`), ensuring TX PA stays strictly OFF.
pub fn set_rx_antenna_silicon(_ant_id: u32) -> u32 {
    hold_ccs_m3();
    exec_seq(&SAFE_RX_ONLY_TX_OFF_SEQ)
}
