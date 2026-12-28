//! Direct silicon hardware MIPI RFFE master & SDR105/IOTFE/QM52042 helpers
//! for Cortex-A7 Secure-World volatile EDL mode (`feature = "edl"`).
//!
//! Drives the three MDM9205 CCS hardware MIPI RFFE masters directly at
//! `PA 0x0431_FD14 + bus * 0x1C` (holding `CCS_RESET_CTRL` `0x0431_FC04 = 0`
//! and polling `CCS_RFFE_BUS_BUSY` `0x0431_FD08` bits `8:6`), using the
//! silicon-proven `HWID 0x21B` tables in `bg95_rf::sdr105_silicon`:
//! - Bus 0 (`0x0431_FD14`): Qualcomm SDR105 RFIC (`USID 0x09`)
//! - Bus 1 (`0x0431_FD30`): Qualcomm IOTFE (`USID 0x0A`) + Qorvo QM52042 (`USID 0x0E`)
//!
//! **TX Safety Posture:** TX PA and SDR105 TX enable (`0x8A00`) remain strictly
//! OFF in all helper sequences (`SAFE_RX_ONLY_TX_OFF_SEQ`).

#![cfg_attr(not(feature = "edl-secure-world"), allow(dead_code))]

use core::ptr;

use aarch32_cpu::asm::dsb;
use bg95_embassy_time::qtmr::APCS_QTMR_F0_PA;
use bg95_rf::sdr105_silicon::{
    compute_sdr105_pll, sdr105_wr32, select_band_for_rx_hz, RffeBus, RffeMasterMmio, RffeOp,
    CCS_RESET_CTRL_PA, IOTFE_INIT_SEQ, IOTFE_WAKE_SEQ, SAFE_RX_ONLY_TX_OFF_SEQ, SDR105_INIT_SEQ,
    SDR105_LNA_GAIN_TABLE, SDR105_REG_PLL_LOCK_TRIG, SDR105_REG_PLL_LPF_BASE,
    SDR105_REG_PLL_SYNTH_BASE, SDR105_WAKE_SEQ,
};

const BUS_IDLE_SPINS: u32 = 8_192;

#[inline]
fn delay_us_qtmr(us: u32) {
    if us == 0 {
        return;
    }
    let ticks = (us.saturating_mul(192) + 9) / 10; // 19.2 MHz XO -> 19.2 ticks/us
    // SAFETY: `APCS_QTMR_F0_PA` (0x0B02_1000) is identity-mapped Device memory in `mmu.rs`.
    let start = unsafe { ptr::read_volatile(APCS_QTMR_F0_PA as *const u32) };
    let mut guard = 0u32;
    while unsafe { ptr::read_volatile(APCS_QTMR_F0_PA as *const u32) }.wrapping_sub(start) < ticks
        && guard < 2_000_000
    {
        guard += 1;
        core::hint::spin_loop();
    }
}

/// Hold CCS Cortex-M3 in reset (`PA 0x0431_FC04 = 0`) for direct CPU MIPI RFFE ownership.
#[inline]
pub fn hold_ccs_m3() {
    // SAFETY: `CCS_RESET_CTRL_PA` (`0x0431_FC04`) is identity-mapped Device memory in EDL mode.
    unsafe {
        ptr::write_volatile(CCS_RESET_CTRL_PA as *mut u32, 0);
    }
    dsb();
}

#[inline]
fn bus_from_u8(bus: u8) -> Option<RffeBus> {
    match bus {
        0 => Some(RffeBus::Bus0),
        1 => Some(RffeBus::Bus1),
        2 => Some(RffeBus::Bus2),
        _ => None,
    }
}

#[inline]
fn wait_bus_idle(mmio: RffeMasterMmio) -> bool {
    for _ in 0..BUS_IDLE_SPINS {
        // SAFETY: `mmio.busy_pa` (`0x0431_FD08`) is identity-mapped Device memory in EDL mode.
        let busy = unsafe { ptr::read_volatile(mmio.busy_pa as *const u32) };
        if (busy & mmio.busy_mask) == 0 {
            return true;
        }
        core::hint::spin_loop();
    }
    false
}

/// Issue one direct hardware MIPI RFFE transaction on `RFFE_MASTER[bus]`
/// (`0x0431_FD14 + bus * 0x1C`).
///
/// Automatically selects Mode 1 (`addr <= 0x1F`), Mode 2 Extended (`0x20..=0xFF`),
/// or Mode 2 Extended-Long (`addr > 0xFF`).
///
/// Returns `(byte, status)` where `status == 0` on success, `1` on invalid bus,
/// `2` on busy timeout.
pub fn rffe_rw_direct(bus_idx: u8, usid: u8, addr: u16, val: u8, is_read: bool) -> (u8, u8) {
    let Some(bus) = bus_from_u8(bus_idx) else {
        return (0, 1);
    };
    let mmio = bus.mmio();
    hold_ccs_m3();
    if !wait_bus_idle(mmio) {
        return (0, 2);
    }

    // SAFETY: `mmio.cmd_pa` / `mmio.data_pa` are identity-mapped Device memory in EDL mode.
    unsafe {
        if addr <= 0x1F {
            let cmd = RffeMasterMmio::pack_mode1_cmd(usid, is_read, false);
            let data = RffeMasterMmio::pack_mode1_data(addr as u8, val);
            ptr::write_volatile(mmio.cmd_pa as *mut u32, cmd);
            dsb();
            ptr::write_volatile(mmio.data_pa as *mut u32, data);
        } else {
            let arm = if is_read {
                RffeMasterMmio::CMD_ARM_EXT_READ
            } else {
                RffeMasterMmio::CMD_ARM_EXT_WRITE
            };
            ptr::write_volatile(mmio.cmd_pa as *mut u32, arm);
            dsb();
            if !is_read {
                ptr::write_volatile(mmio.data_pa as *mut u32, val as u32);
                dsb();
            }
            let cmd = if addr <= 0xFF {
                RffeMasterMmio::pack_mode2_ext_cmd(usid, addr as u8, 1, is_read)
            } else {
                RffeMasterMmio::pack_mode2_ext_long_cmd(usid, addr, 1, is_read)
            };
            ptr::write_volatile(mmio.cmd_pa as *mut u32, cmd);
        }
    }
    dsb();

    if !wait_bus_idle(mmio) {
        return (0, 2);
    }
    let out = if is_read {
        // SAFETY: `mmio.data_pa` holds readback bytes after busy clears.
        (unsafe { ptr::read_volatile(mmio.data_pa as *const u32) } & 0xFF) as u8
    } else {
        val
    };
    (out, 0)
}

/// Execute one typed `RffeOp` directly over `RFFE_MASTER[bus]`.
pub fn exec_op(op: RffeOp) -> bool {
    if let RffeOp::DelayUs(us) = op {
        delay_us_qtmr(us as u32);
        return true;
    }
    let Some((bus, cmd, data)) = op.encode_mmio() else {
        return true;
    };
    let mmio = bus.mmio();
    if !wait_bus_idle(mmio) {
        return false;
    }

    // SAFETY: `mmio.cmd_pa` / `mmio.data_pa` are identity-mapped Device memory in EDL mode.
    unsafe {
        match op {
            RffeOp::RegWrite { .. } => {
                ptr::write_volatile(mmio.cmd_pa as *mut u32, cmd);
                dsb();
                ptr::write_volatile(mmio.data_pa as *mut u32, data);
            }
            RffeOp::ExtWrite { .. } | RffeOp::ExtLongWrite { .. } => {
                ptr::write_volatile(mmio.cmd_pa as *mut u32, RffeMasterMmio::CMD_ARM_EXT_WRITE);
                dsb();
                ptr::write_volatile(mmio.data_pa as *mut u32, data);
                dsb();
                ptr::write_volatile(mmio.cmd_pa as *mut u32, cmd);
            }
            RffeOp::DelayUs(_) => {}
        }
    }
    dsb();
    wait_bus_idle(mmio)
}

fn exec_seq(seq: &[RffeOp]) -> u32 {
    let mut ops = 0u32;
    for &op in seq {
        let _ = exec_op(op);
        if !matches!(op, RffeOp::DelayUs(_)) {
            ops = ops.wrapping_add(1);
        }
    }
    ops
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
    // G0 (index 0) is highest gain, G5 (index 5) is lowest gain.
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
        0..=500_000 => 0x01,         // GSM / NB-IoT 200 kHz
        500_001..=2_000_000 => 0x02, // LTE Cat-M1 1.4 MHz
        2_000_001..=4_000_000 => 0x03,
        4_000_001..=7_500_000 => 0x04,
        7_500_001..=12_500_000 => 0x05,
        _ => 0x06, // Wideband 15..20 MHz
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
