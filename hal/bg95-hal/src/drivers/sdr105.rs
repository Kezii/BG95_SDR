//! SDR105 + IOTFE (QFE) + Qorvo QM52042 FEM MIPI RFFE frequency/gain/bandwidth/antenna
//! programming tables and CCS MIPI RFFE command builders (`no_std`, zero alloc).
//!
//! Covers 699–2200 MHz LTE/GSM/ISM bands, fractional-N PLL divider computation
//! from the 19.2 MHz XO, LNA/VGA/TIA RX gain staging & TX PA staging, RXFE
//! decimation/bandwidth selection, and both:
//! - Direct silicon hardware MIPI RFFE masters (`PA 0x0431_FD14 + bus * 0x1C`,
//!   busy poll `0x0431_FD08` bits `8:6`, CCS M3 reset hold `0x0431_FC04 = 0`),
//!   with authentic BG95-M3 `HWID 0x21B` USIDs (`0x09` SDR105 Bus 0, `0x0A`
//!   IOTFE Bus 1, `0x0E` QM52042 FEM Bus 1); and
//! - Legacy packed CCS RFFE command mailbox (`0x0431_FD38` / `0x0431_FD3C`).

use crate::XO_HZ;

/// SDR105 minimum tuning frequency (430 MHz: UHF div=16).
pub const MIN_FREQ_HZ: u64 = 430_000_000;
/// SDR105 maximum tuning frequency (2300 MHz: D=2 VCO silicon ceiling).
pub const MAX_FREQ_HZ: u64 = 2_300_000_000;

/// Supported baseband complex sample rates (Hz).
pub const SUPPORTED_RATES: [u32; 9] = [
    240_000,
    480_000,
    960_000,
    1_920_000,
    3_840_000,
    7_680_000,
    10_240_000,
    12_288_000,
    15_360_000,
];

/// Supported analog/RXFE filter bandwidths (Hz).
pub const SUPPORTED_BANDWIDTHS: [u32; 7] = [
    200_000,
    1_400_000,
    3_000_000,
    5_000_000,
    10_000_000,
    15_000_000,
    20_000_000,
];

/// RF antenna / path selection for SDR105 + FEM front-end switches.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RfPath {
    RxMain,
    RxAux,
    TxMain,
    Loopback,
}

/// Errors returned by SDR105 tuning/planning helpers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RfError {
    OutOfRange,
}

/// Snap a sample rate to the nearest entry in [`SUPPORTED_RATES`].
pub fn nearest_sample_rate(rate_hz: u32) -> u32 {
    let mut best = SUPPORTED_RATES[0];
    let mut best_diff = rate_hz.abs_diff(best);
    for &r in &SUPPORTED_RATES[1..] {
        let d = rate_hz.abs_diff(r);
        if d < best_diff {
            best = r;
            best_diff = d;
        }
    }
    best
}

/// Snap a bandwidth to the nearest entry in [`SUPPORTED_BANDWIDTHS`].
pub fn nearest_bandwidth(bw_hz: u32) -> u32 {
    let mut best = SUPPORTED_BANDWIDTHS[0];
    let mut best_diff = bw_hz.abs_diff(best);
    for &b in &SUPPORTED_BANDWIDTHS[1..] {
        let d = bw_hz.abs_diff(b);
        if d < best_diff {
            best = b;
            best_diff = d;
        }
    }
    best
}

/// MIPI RFFE bus & authentic silicon `HWID 0x21B` USID assignments for BG95-M3 RF front-end.
pub const RFFE_BUS_TRANSCEIVER: u8 = 0;
pub const RFFE_BUS_FEM: u8 = 1;
/// Qualcomm SDR105 RFIC on Bus 0 (`MAN_ID=0x0217, PRD_ID=0xC6`, `d0_seed.bin @ 0xD00D6680`).
pub const RFFE_USID_SDR105: u8 = 0x09;
/// Qualcomm SDR105 IOTFE (QFE/PA/ASM) on Bus 1 (`MAN_ID=0x0217, PRD_ID=0xC7`).
pub const RFFE_USID_IOTFE: u8 = 0x0A;
/// Backward-compatible alias for [`RFFE_USID_IOTFE`].
pub const RFFE_USID_QFE_APT: u8 = RFFE_USID_IOTFE;
/// Qorvo QM52042 FEM (2G PA + Multi-Band ASM) on Bus 1 (`MAN_ID=0x0338/0x03F3, PRD_ID=0x96`).
pub const RFFE_USID_QM52042: u8 = 0x0E;
/// Backward-compatible alias for [`RFFE_USID_QM52042`].
pub const RFFE_USID_FEM_SW: u8 = RFFE_USID_QM52042;

use bg95_pac::offsets::dsp::{mtc_ccs as ccs_pdmem_reg, mtc_control as ccs_reg};

/// Direct hardware MIPI RFFE master MMIO physical addresses (`bg95-pac` `mtc_control`).
pub const CCS_CTRL_PA: usize = ccs_reg::PA_BASE;
/// `CCS_RESET_CTRL`: write `0` to hold CCS M3 in reset for direct CPU-driven MIPI RFFE.
pub const CCS_RESET_CTRL_PA: usize = CCS_CTRL_PA + ccs_reg::CCS_RESET_CTRL;
/// `CCS_RFFE_BUS_BUSY`: RO busy bitmap; bit `6 + bus` (`bits [8:6]`) is set while shifting.
pub const CCS_RFFE_BUS_BUSY_PA: usize = CCS_CTRL_PA + ccs_reg::CCS_RFFE_BUSY;
/// Busy mask covering all 3 hardware MIPI RFFE bus masters (`bits [8:6]`).
pub const CCS_RFFE_BUS_BUSY_ALL_MASK: u32 = 0x0000_01C0;
/// Physical base of `RFFE_MASTER[0]` (`+0x00` CMD, `+0x04` DATA).
pub const CCS_RFFE_MASTER_BASE_PA: usize = CCS_CTRL_PA + ccs_reg::CCS_RFFE_M_CFG;
/// Byte stride between `RFFE_MASTER[0..2]` (`0x1C` = 28 bytes).
pub const CCS_RFFE_MASTER_STRIDE: usize = ccs_reg::CCS_RFFE_M_CFG_STRIDE;

/// Direct hardware RFFE master offsets relative to `CCS_BASE` (`0x0430_0000` PA / `0xEC30_0000` VA).
pub const CCS_RESET_CTRL_OFF: usize = CCS_RESET_CTRL_PA - ccs_pdmem_reg::PA_BASE;
pub const CCS_RFFE_BUS_BUSY_OFF: usize = CCS_RFFE_BUS_BUSY_PA - ccs_pdmem_reg::PA_BASE;
pub const CCS_RFFE_MASTER_BASE_OFF: usize = CCS_RFFE_MASTER_BASE_PA - ccs_pdmem_reg::PA_BASE;

/// Physical address of `RFFE_MASTER[bus].CMD` (`0x0431_FD14 + bus * 0x1C`).
pub const fn rffe_master_cmd_pa(bus: u8) -> usize {
    CCS_RFFE_MASTER_BASE_PA + (bus as usize) * CCS_RFFE_MASTER_STRIDE
}

/// Physical address of `RFFE_MASTER[bus].DATA` (`0x0431_FD18 + bus * 0x1C`).
pub const fn rffe_master_data_pa(bus: u8) -> usize {
    rffe_master_cmd_pa(bus) + 0x04
}

/// Offset of `RFFE_MASTER[bus].CMD` relative to `CCS_BASE` (`0x0430_0000`).
pub const fn rffe_master_cmd_off(bus: u8) -> usize {
    CCS_RFFE_MASTER_BASE_OFF + (bus as usize) * CCS_RFFE_MASTER_STRIDE
}

/// Offset of `RFFE_MASTER[bus].DATA` relative to `CCS_BASE` (`0x0430_0000`).
pub const fn rffe_master_data_off(bus: u8) -> usize {
    rffe_master_cmd_off(bus) + 0x04
}

/// Busy bit mask inside `CCS_RFFE_BUS_BUSY` (`0x0431_FD08`) for `bus` (`0..=2`).
pub const fn rffe_bus_busy_mask(bus: u8) -> u32 {
    1u32 << (6u32 + ((bus & 0x3) as u32))
}

/// Virtual/silicon SDR105 RFFE register slots (consistent with `mdm9205_rf_subsys.h`).
pub const SDR105_REG_PLL_N_INT: u8 = 0x10;
pub const SDR105_REG_PLL_FRAC_HI: u8 = 0x11;
pub const SDR105_REG_PLL_FRAC_MID: u8 = 0x12;
pub const SDR105_REG_PLL_FRAC_LO: u8 = 0x13;
pub const SDR105_REG_BAND_LO_DIV: u8 = 0x14;
pub const SDR105_REG_LNA_GAIN: u8 = 0x20;
pub const SDR105_REG_TX_GAIN: u8 = 0x21;
pub const SDR105_REG_CHAIN_EN: u8 = 0x22;
pub const SDR105_REG_VGA_GAIN: u8 = 0x23;
pub const SDR105_REG_TIA_BW: u8 = 0x24;
pub const FEM_REG_ANT_SW: u8 = 0x00;
pub const FEM_REG_PA_MODE: u8 = 0x01;
pub const QFE_REG_VOUT_CTRL: u8 = 0x02;

/// CCS RF subsystem MMIO offsets relative to `CCS_BASE` (`0x0430_0000` PA / `0xEC30_0000` VA).
pub const CCS_RFFE_CMD_OFF: usize = 0x1_FD38;
pub const CCS_RFFE_DATA_OFF: usize = 0x1_FD3C;

/// RF band family & front-end switch configuration for 699–2200 MHz.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RfBand {
    /// 699–798 MHz (LTE B12/B13/B14/B17/B28/B71-hi)
    Low700,
    /// 798–894 MHz (LTE B5/B18/B19/B20/B26, GSM850, EU ISM 868)
    Low850,
    /// 894–960 MHz (LTE B8, GSM900, US ISM 915)
    Low900,
    /// 1427–1518 MHz (LTE B11/B21/B32 L-band)
    Mid1500,
    /// 1710–1880 MHz (LTE B3/B4/B66, DCS1800)
    Mid1800,
    /// 1880–2025 MHz (LTE B2/B25, PCS1900)
    High1900,
    /// 2025–2200 MHz (LTE B1/B4-DL/B66-DL, IMT2100)
    High2100,
}

/// Static band plan row for SDR105 LO divider + FEM switch + QFE bias.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BandPlan {
    pub band: RfBand,
    pub min_hz: u64,
    pub max_hz: u64,
    /// VCO divider ratio (`4` for low bands 699–960 MHz, `2` for mid/high 1427–2200 MHz).
    pub lo_div: u8,
    /// SDR105 internal LNA port index (`0..=6`).
    pub sdr105_port: u8,
    /// FEM MIPI RFFE antenna switch code (`FEM_REG_ANT_SW`).
    pub fem_sw_code: u8,
    /// QFE APT rail code (`QFE_REG_VOUT_CTRL`).
    pub qfe_apt_code: u8,
}

/// Complete 450–2500 MHz band programming table (B31/B71/LB/L-band/MB/HB).
pub const BAND_TABLE: [BandPlan; 7] = [
    BandPlan {
        band: RfBand::Low700,
        min_hz: 430_000_000,
        max_hz: 798_000_000,
        lo_div: 4,
        sdr105_port: 0,
        fem_sw_code: 0x01,
        qfe_apt_code: 0x18,
    },
    BandPlan {
        band: RfBand::Low850,
        min_hz: 798_000_001,
        max_hz: 894_000_000,
        lo_div: 4,
        sdr105_port: 1,
        fem_sw_code: 0x02,
        qfe_apt_code: 0x1A,
    },
    BandPlan {
        band: RfBand::Low900,
        min_hz: 894_000_001,
        max_hz: 960_000_000,
        lo_div: 4,
        sdr105_port: 2,
        fem_sw_code: 0x03,
        qfe_apt_code: 0x1C,
    },
    BandPlan {
        band: RfBand::Mid1500,
        min_hz: 960_000_001,
        max_hz: 1_709_999_999,
        lo_div: 2,
        sdr105_port: 3,
        fem_sw_code: 0x04,
        qfe_apt_code: 0x20,
    },
    BandPlan {
        band: RfBand::Mid1800,
        min_hz: 1_710_000_000,
        max_hz: 1_880_000_000,
        lo_div: 2,
        sdr105_port: 4,
        fem_sw_code: 0x05,
        qfe_apt_code: 0x22,
    },
    BandPlan {
        band: RfBand::High1900,
        min_hz: 1_880_000_001,
        max_hz: 2_025_000_000,
        lo_div: 2,
        sdr105_port: 5,
        fem_sw_code: 0x06,
        qfe_apt_code: 0x24,
    },
    BandPlan {
        band: RfBand::High2100,
        min_hz: 2_025_000_001,
        max_hz: 2_300_000_000,
        lo_div: 2,
        sdr105_port: 6,
        fem_sw_code: 0x07,
        qfe_apt_code: 0x26,
    },
];

/// Fractional-N PLL synthesizer setting derived from the 19.2 MHz XO.
///
/// `f_vco = f_rf * lo_div = XO_HZ * (n_int + n_frac / 2^20)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PllConfig {
    pub freq_hz: u64,
    pub vco_hz: u64,
    pub lo_div: u8,
    pub n_int: u16,
    /// 20-bit fractional numerator (`0..0x10_0000`).
    pub n_frac: u32,
    pub band: BandPlan,
}

/// Select the [`BandPlan`] covering `freq_hz` (`699..=2200 MHz`).
pub fn select_band(freq_hz: u64) -> Result<BandPlan, RfError> {
    if !(MIN_FREQ_HZ..=MAX_FREQ_HZ).contains(&freq_hz) {
        return Err(RfError::OutOfRange);
    }
    for plan in BAND_TABLE {
        if freq_hz >= plan.min_hz && freq_hz <= plan.max_hz {
            return Ok(plan);
        }
    }
    Err(RfError::OutOfRange)
}

/// Compute exact 20-bit fractional-N PLL configuration from `XO_HZ = 19.2 MHz`.
pub fn plan_tune(freq_hz: u64) -> Result<PllConfig, RfError> {
    let band = select_band(freq_hz)?;
    let vco_hz = freq_hz * (band.lo_div as u64);
    let xo = XO_HZ as u64;
    let n_int = (vco_hz / xo) as u16;
    let rem = vco_hz % xo;
    let n_frac = (((rem as u128) << 20) / (xo as u128)) as u32;
    Ok(PllConfig {
        freq_hz,
        vco_hz,
        lo_div: band.lo_div,
        n_int,
        n_frac,
        band,
    })
}

/// RX analog gain distribution across SDR105 LNA, VGA, and TIA stages (in mdB).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxGainStaging {
    /// LNA gain `0..=36_000` mdB (6 dB steps: index 0..=6).
    pub lna_mdb: i32,
    /// Baseband VGA gain `0..=30_000` mdB (2 dB steps: index 0..=15).
    pub vga_mdb: i32,
    /// TIA gain `0..=12_000` mdB (3 dB steps: index 0..=4).
    pub tia_mdb: i32,
    pub lna_code: u8,
    pub vga_code: u8,
    pub tia_code: u8,
}

/// Split an overall RX gain (`0..=78_000` mdB) into noise-figure-optimal LNA -> VGA -> TIA stages.
pub fn split_rx_gain_mdb(total_mdb: i32) -> RxGainStaging {
    let clamped = total_mdb.clamp(0, 78_000);
    // Prioritize LNA (up to 36 dB in 6 dB steps) for lowest NF, then VGA (30 dB, 2 dB steps), then TIA (12 dB, 3 dB steps).
    let lna_steps = (clamped / 6_000).clamp(0, 6);
    let lna_mdb = lna_steps * 6_000;
    let rem1 = clamped - lna_mdb;

    let vga_steps = (rem1 / 2_000).clamp(0, 15);
    let vga_mdb = vga_steps * 2_000;
    let rem2 = rem1 - vga_mdb;

    let tia_steps = ((rem2 + 1_500) / 3_000).clamp(0, 4);
    let tia_mdb = tia_steps * 3_000;

    RxGainStaging {
        lna_mdb,
        vga_mdb,
        tia_mdb,
        lna_code: lna_steps as u8,
        vga_code: vga_steps as u8,
        tia_code: tia_steps as u8,
    }
}

/// Encode TX PA power (`-30_000..=+23_000` mdBm) to an 8-bit SDR105 TX gain code (`0..=53`).
pub fn tx_gain_mdb_to_code(tx_mdb: i32) -> u8 {
    let clamped = tx_mdb.clamp(-30_000, 23_000);
    ((clamped + 30_000) / 1_000) as u8
}

/// RXFE decimation & analog filter setting for a requested `(sample_rate_hz, bw_hz)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxfeRateConfig {
    pub sample_rate_hz: u32,
    pub bw_hz: u32,
    /// CIC/HB decimation factor from 30.72 MHz ADC rate (`2..=128`).
    pub decimation: u16,
    /// `RXFE_NB CH_MODE_018` word (`4` for narrowband <= 1.92 Msps, `8` for wideband).
    pub ch_mode_018: u16,
    /// SDR105 TIA baseband LPF corner register code (`0..=6`).
    pub tia_lpf_code: u8,
}

/// Compute RXFE decimation and SDR105 analog LPF code from `(rate_hz, bw_hz)`.
pub fn rxfe_config_for_rate_bw(rate_hz: u32, bw_hz: u32) -> RxfeRateConfig {
    const ADC_HZ: u32 = 30_720_000;
    let snapped_rate = nearest_sample_rate(rate_hz);
    let snapped_bw = nearest_bandwidth(bw_hz);
    let decimation = (ADC_HZ / snapped_rate) as u16;
    let ch_mode_018 = if snapped_rate <= 1_920_000 { 4 } else { 8 };
    let tia_lpf_code = match snapped_bw {
        200_000 => 0,
        1_400_000 => 1,
        3_000_000 => 2,
        5_000_000 => 3,
        10_000_000 => 4,
        15_000_000 => 5,
        _ => 6,
    };
    RxfeRateConfig {
        sample_rate_hz: snapped_rate,
        bw_hz: snapped_bw,
        decimation,
        ch_mode_018,
        tia_lpf_code,
    }
}

/// Single MIPI RFFE command for CCS TQ0 / `MDM9205_RF_CCS_RFFE_CMD`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CcsRffeCmd {
    pub bus: u8,
    pub usid: u8,
    pub addr: u8,
    pub data: u8,
    pub is_read: bool,
}

impl CcsRffeCmd {
    pub const fn write(bus: u8, usid: u8, addr: u8, data: u8) -> Self {
        Self {
            bus,
            usid,
            addr,
            data,
            is_read: false,
        }
    }

    pub const fn read(bus: u8, usid: u8, addr: u8) -> Self {
        Self {
            bus,
            usid,
            addr,
            data: 0,
            is_read: true,
        }
    }

    /// Pack into the 32-bit `CCS_RFFE_CMD` word format (`mdm9205_rf_subsys.c`):
    /// `[31]=is_read, [27:24]=bus, [23:20]=usid, [19:8]=addr, [7:0]=data`.
    pub const fn pack_word(self) -> u32 {
        ((self.is_read as u32) << 31)
            | (((self.bus & 0xF) as u32) << 24)
            | (((self.usid & 0xF) as u32) << 20)
            | ((self.addr as u32) << 8)
            | (self.data as u32)
    }
}

/// Fixed-capacity zero-alloc CCS TQ0 RFFE command list.
pub const MAX_CCS_CMDS: usize = 16;

#[derive(Debug, Clone, Copy)]
pub struct CcsRffeCmdList {
    cmds: [CcsRffeCmd; MAX_CCS_CMDS],
    len: usize,
}

impl CcsRffeCmdList {
    pub const fn new() -> Self {
        Self {
            cmds: [CcsRffeCmd::write(0, 0, 0, 0); MAX_CCS_CMDS],
            len: 0,
        }
    }

    pub fn push(&mut self, cmd: CcsRffeCmd) -> bool {
        if self.len >= MAX_CCS_CMDS {
            return false;
        }
        self.cmds[self.len] = cmd;
        self.len += 1;
        true
    }

    pub fn as_slice(&self) -> &[CcsRffeCmd] {
        &self.cmds[..self.len]
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
}

impl Default for CcsRffeCmdList {
    fn default() -> Self {
        Self::new()
    }
}

/// Build the full CCS TQ0 MIPI RFFE command sequence to tune SDR105 + FEM + QFE.
pub fn build_tune_cmds(freq_hz: u64, ant: RfPath) -> Result<CcsRffeCmdList, RfError> {
    let pll = plan_tune(freq_hz)?;
    let mut list = CcsRffeCmdList::new();
    // 1. SDR105 PLL integer + 20-bit fractional dividers + LO divider/port
    list.push(CcsRffeCmd::write(
        RFFE_BUS_TRANSCEIVER,
        RFFE_USID_SDR105,
        SDR105_REG_PLL_N_INT,
        (pll.n_int & 0xFF) as u8,
    ));
    list.push(CcsRffeCmd::write(
        RFFE_BUS_TRANSCEIVER,
        RFFE_USID_SDR105,
        SDR105_REG_PLL_FRAC_HI,
        ((pll.n_frac >> 16) & 0x0F) as u8,
    ));
    list.push(CcsRffeCmd::write(
        RFFE_BUS_TRANSCEIVER,
        RFFE_USID_SDR105,
        SDR105_REG_PLL_FRAC_MID,
        ((pll.n_frac >> 8) & 0xFF) as u8,
    ));
    list.push(CcsRffeCmd::write(
        RFFE_BUS_TRANSCEIVER,
        RFFE_USID_SDR105,
        SDR105_REG_PLL_FRAC_LO,
        (pll.n_frac & 0xFF) as u8,
    ));
    list.push(CcsRffeCmd::write(
        RFFE_BUS_TRANSCEIVER,
        RFFE_USID_SDR105,
        SDR105_REG_BAND_LO_DIV,
        ((pll.lo_div & 0x0F) << 4) | (pll.band.sdr105_port & 0x0F),
    ));
    // 2. FEM antenna switch + QFE APT rail
    let sw_code = match ant {
        RfPath::RxMain => pll.band.fem_sw_code,
        RfPath::RxAux => pll.band.fem_sw_code | 0x10,
        RfPath::TxMain => pll.band.fem_sw_code | 0x20,
        RfPath::Loopback => 0x80,
    };
    list.push(CcsRffeCmd::write(
        RFFE_BUS_FEM,
        RFFE_USID_FEM_SW,
        FEM_REG_ANT_SW,
        sw_code,
    ));
    list.push(CcsRffeCmd::write(
        RFFE_BUS_FEM,
        RFFE_USID_QFE_APT,
        QFE_REG_VOUT_CTRL,
        pll.band.qfe_apt_code,
    ));
    Ok(list)
}

/// Build CCS TQ0 MIPI RFFE commands for RX LNA/VGA/TIA gain + analog LPF bandwidth.
pub fn build_rx_gain_bw_cmds(total_rx_mdb: i32, bw_hz: u32) -> CcsRffeCmdList {
    let g = split_rx_gain_mdb(total_rx_mdb);
    let r = rxfe_config_for_rate_bw(1_920_000, bw_hz);
    let mut list = CcsRffeCmdList::new();
    list.push(CcsRffeCmd::write(
        RFFE_BUS_TRANSCEIVER,
        RFFE_USID_SDR105,
        SDR105_REG_LNA_GAIN,
        g.lna_code,
    ));
    list.push(CcsRffeCmd::write(
        RFFE_BUS_TRANSCEIVER,
        RFFE_USID_SDR105,
        SDR105_REG_VGA_GAIN,
        g.vga_code,
    ));
    list.push(CcsRffeCmd::write(
        RFFE_BUS_TRANSCEIVER,
        RFFE_USID_SDR105,
        SDR105_REG_TIA_BW,
        ((g.tia_code & 0x0F) << 4) | (r.tia_lpf_code & 0x0F),
    ));
    list
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn band_plan_and_pll_cover_699_to_2200_mhz() {
        assert!(plan_tune(429_999_999).is_err());
        assert!(plan_tune(2_300_000_001).is_err());

        // ISM 915 MHz -> Low900, lo_div = 4 -> VCO = 3660 MHz -> N = 190.625
        let p915 = plan_tune(915_000_000).unwrap();
        assert_eq!(p915.band.band, RfBand::Low900);
        assert_eq!(p915.lo_div, 4);
        assert_eq!(p915.vco_hz, 3_660_000_000);
        assert_eq!(p915.n_int, 190);
        assert_eq!(p915.n_frac, (5 << 20) / 8); // 0.625 * 2^20 = 655360

        // LTE B3 1842.5 MHz -> Mid1800, lo_div = 2 -> VCO = 3685 MHz
        let p1842 = plan_tune(1_842_500_000).unwrap();
        assert_eq!(p1842.band.band, RfBand::Mid1800);
        assert_eq!(p1842.lo_div, 2);
        assert_eq!(p1842.n_int, 191);

        // LTE B1 2140 MHz -> High2100
        let p2140 = plan_tune(2_140_000_000).unwrap();
        assert_eq!(p2140.band.band, RfBand::High2100);
    }

    #[test]
    fn gain_staging_and_rxfe_config() {
        let g = split_rx_gain_mdb(52_000);
        assert_eq!(g.lna_mdb, 36_000);
        assert_eq!(g.vga_mdb, 16_000);
        assert_eq!(g.tia_mdb, 0);

        let gmax = split_rx_gain_mdb(90_000);
        assert_eq!(gmax.lna_mdb + gmax.vga_mdb + gmax.tia_mdb, 78_000);
        assert_eq!(tx_gain_mdb_to_code(0), 30);
        assert_eq!(tx_gain_mdb_to_code(23_000), 53);

        let rx = rxfe_config_for_rate_bw(1_920_000, 1_400_000);
        assert_eq!(rx.decimation, 16);
        assert_eq!(rx.ch_mode_018, 4);
        assert_eq!(rx.tia_lpf_code, 1);

        let cmds = build_tune_cmds(915_000_000, RfPath::RxMain).unwrap();
        assert_eq!(cmds.len(), 7);
        let w = cmds.as_slice()[0].pack_word();
        assert_eq!((w >> 20) & 0xF, RFFE_USID_SDR105 as u32);
        assert_eq!(RFFE_USID_SDR105, 0x09);
        assert_eq!(RFFE_USID_IOTFE, 0x0A);
        assert_eq!(RFFE_USID_QFE_APT, 0x0A);
        assert_eq!(RFFE_USID_QM52042, 0x0E);
        assert_eq!(RFFE_USID_FEM_SW, 0x0E);
        assert_eq!(rffe_master_cmd_pa(0), 0x0431_FD14);
        assert_eq!(rffe_master_data_pa(0), 0x0431_FD18);
        assert_eq!(rffe_master_cmd_pa(1), 0x0431_FD30);
        assert_eq!(rffe_master_cmd_pa(2), 0x0431_FD4C);
        assert_eq!(
            rffe_bus_busy_mask(0) | rffe_bus_busy_mask(1) | rffe_bus_busy_mask(2),
            CCS_RFFE_BUS_BUSY_ALL_MASK
        );
        assert_eq!((w >> 8) & 0xFF, SDR105_REG_PLL_N_INT as u32);
        assert_eq!(w & 0xFF, 190);
    }
}
