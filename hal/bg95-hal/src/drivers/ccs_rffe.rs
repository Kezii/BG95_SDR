//! Hardware CCS MIPI RFFE master driver (`PA 0x0431_FD14 + bus * 0x1C`).
//!
//! Core-independent and host-testable via [`Mmio`]: drives MDM9205's 3 CCS
//! MIPI RFFE buses (`Bus0`: Qualcomm SDR105 `USID 0x09`; `Bus1`: Qualcomm
//! IOTFE `USID 0x0A` + Qorvo QM52042 `USID 0x0E`; `Bus2`) from either
//! Hexagon QDSP6v67 or Cortex-A7 Secure World.
//!
//! Supports two silicon-verified transport modes ([`CcsRffeMode`]):
//! * [`CcsRffeMode::SiliconDma`] — Real MDM9205 silicon after `mcpm::bringup_modem_top_mcpm`
//!   parks CCS Cortex-M3 in a WFI loop and releases `CCS_RESET_CTRL = 0xFFF`:
//!   - Mode 1 (`addr <= 0x1F`): direct CPU `0x5400_0000` word format
//!   - Mode 2 EXT/EXT_LONG writes: hardware `CCS DMA CH0` (`0x0431_FC88..FC94`,
//!     matching `CT10_CCS` Task Type 11 byte-for-byte)
//!   - Mode 2 EXT/EXT_LONG reads: direct CPU `0x4400_0000` (`rd_delay=1`),
//!     automatically issuing a pipelined 4-byte double-read for SDR105 internal
//!     16-bit registers (`addr > 0xFF`).
//! * [`CcsRffeMode::DirectCpu`] — QEMU simulator / A7 EDL direct mode:
//!   holds `CCS_RESET_CTRL = 0` and uses direct `CMD`/`DATA` register writes.

use bg95_pac::offsets::dsp::{mtc_ccs as ccs_pdmem_reg, mtc_control as ccs_reg};
use bg95_rf::rxfe_tx_silicon::SiliconAddrView;
use bg95_rf::sdr105_silicon::{
    RffeBus, RffeMasterMmio, RffeOp, BG95_RFFE_DEVICES, CCS_GRFC_BUF_PA, CCS_RESET_CTRL_PA,
    RFFE_REG_MAN_ID_HI_USID, RFFE_REG_MAN_ID_LO, RFFE_REG_PRD_ID, USID_IOTFE, USID_QM52042,
    USID_SDR105,
};

use crate::mmio::Mmio;

/// Default busy-poll spin count for `CCS_RFFE_BUS_BUSY` / `CCS_DMA_BUSY`.
pub const DEFAULT_IDLE_SPINS: u32 = 4_096;

/// Detected MIPI RFFE slave bitmask returned by [`CcsRffe::probe_slaves`].
pub const SLAVE_BIT_SDR105: u8 = 1 << 0;
pub const SLAVE_BIT_IOTFE: u8 = 1 << 1;
pub const SLAVE_BIT_QM52042: u8 = 1 << 2;

/// Transport mode for [`CcsRffe`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CcsRffeMode {
    /// Real MDM9205 silicon (CCS M3 parked in WFI, `CCS_RESET_CTRL = 0xFFF`,
    /// Mode 2 writes via `CCS DMA CH0`, SDR105 `>0xFF` reads via pipelined double-read).
    SiliconDma,
    /// Direct CPU register mode (QEMU simulator / A7 EDL — holds `CCS_RESET_CTRL = 0`).
    DirectCpu,
}

/// Hardware CCS MIPI RFFE controller over any [`Mmio`] backend.
pub struct CcsRffe<'a, M: Mmio> {
    mmio: &'a M,
    view: SiliconAddrView,
    mode: CcsRffeMode,
    idle_spins: u32,
}

impl<'a, M: Mmio> CcsRffe<'a, M> {
    /// Construct a CCS RFFE driver for the given MMIO backend, address view, and mode.
    #[inline]
    pub const fn new(mmio: &'a M, view: SiliconAddrView, mode: CcsRffeMode) -> Self {
        Self {
            mmio,
            view,
            mode,
            idle_spins: DEFAULT_IDLE_SPINS,
        }
    }

    /// Override the busy-wait spin limit (default [`DEFAULT_IDLE_SPINS`]).
    #[inline]
    pub const fn with_idle_spins(mut self, spins: u32) -> Self {
        self.idle_spins = spins;
        self
    }

    #[inline]
    fn ccs_addr(&self, pa: u32) -> usize {
        self.view.mss_addr(pa as usize)
    }

    /// In [`CcsRffeMode::DirectCpu`], hold CCS Cortex-M3 in reset (`0x0431_FC04 = 0`).
    /// In [`CcsRffeMode::SiliconDma`], this is a no-op because M3 is parked in WFI and
    /// `CCS_RESET_CTRL = 0xFFF` must stay released to keep the RFFE masters out of reset.
    #[inline]
    pub fn hold_ccs_m3(&self) {
        if self.mode == CcsRffeMode::DirectCpu {
            self.mmio.write32(self.ccs_addr(CCS_RESET_CTRL_PA), 0);
            self.mmio.dmb();
        }
    }

    /// Poll `CCS_RFFE_BUS_BUSY` until `rffe.busy_mask` clears.
    #[inline]
    pub fn wait_bus_idle(&self, rffe: RffeMasterMmio) -> bool {
        let busy_addr = self.ccs_addr(rffe.busy_pa);
        for _ in 0..self.idle_spins {
            if (self.mmio.read32(busy_addr) & rffe.busy_mask) == 0 {
                return true;
            }
            core::hint::spin_loop();
        }
        false
    }

    /// Write the CCS GRFC output buffer (`PA 0x0431_FD60`).
    #[inline]
    pub fn write_grfc_buf(&self, word: u32) {
        self.mmio.write32(self.ccs_addr(CCS_GRFC_BUF_PA), word);
        self.mmio.dmb();
    }

    /// Execute one Mode 2 `EXT` (8-bit) or `EXT_LONG` (16-bit, 1–4 B) MIPI RFFE WRITE
    /// on real silicon via hardware `CCS DMA CH0` (`0x0431_FC88..FC94`), matching
    /// `CT10_CCS.15.00.06` Task Type 11 byte-for-byte.
    pub fn ccs_dma_mode2_write(&self, bus: RffeBus, cmd: u32, data: u32) -> bool {
        let rffe = bus.mmio();
        let bus_idx = bus.index() as u32;
        let cmd_pa = self.ccs_addr(rffe.cmd_pa);
        let data_pa = self.ccs_addr(rffe.data_pa);
        let ccs_ctrl = self.view.mss_addr(ccs_reg::PA_BASE);
        let pdmem = self.view.mss_addr(ccs_pdmem_reg::PA_BASE);

        for _ in 0..self.idle_spins {
            if (self.mmio.read32(ccs_ctrl + ccs_reg::CCS_DMA_BUSY) & 0x01) == 0 {
                break;
            }
        }
        if !self.wait_bus_idle(rffe) {
            return false;
        }

        // 1. Idle master, pre-latch Mode 2 EXT/EXT_LONG cmd, load payload into RFFE_DATA.
        self.mmio.write32(cmd_pa, 0);
        self.mmio.dmb();
        self.mmio.write32(cmd_pa, cmd);
        self.mmio.dmb();
        self.mmio.write32(data_pa, data);
        self.mmio.dmb();

        // 2. Write completion sync Desc F into PDMEM @ PA 0x0430_0100 (M3 addr 0x0000_0100).
        let ccs_stmr_m3 = ((ccs_reg::PA_BASE + ccs_reg::CCS_STMR_CNT) - 0x0400_0000) as u32;
        self.mmio.write32(pdmem + 0x0100, ccs_stmr_m3);
        self.mmio.write32(pdmem + 0x0104, 0x0000_0140);
        self.mmio.write32(pdmem + 0x0108, 0x0000_0000);
        self.mmio
            .write32(pdmem + 0x010C, 0x4D00_0004 | ((bus_idx + 5) << 16));
        self.mmio.dmb();

        // 3. Submit Desc C to CCS_DMA_CH0 (`0x0431_FC88..FC94`); writing w3 launches CH0.
        let rffe_cmd_m3 = ((ccs_reg::PA_BASE + ccs_reg::CCS_RFFE_M_CFG) - 0x0400_0000) as u32
            + bus_idx * ccs_reg::CCS_RFFE_M_CFG_STRIDE as u32;
        self.mmio
            .write32(ccs_ctrl + ccs_reg::CCS_DMA_CH_DESC_ADDR, cmd);
        self.mmio
            .write32(ccs_ctrl + ccs_reg::CCS_DMA_CH_CTRL, rffe_cmd_m3);
        self.mmio
            .write32(ccs_ctrl + ccs_reg::CCS_DMA_CH_STAT, 0x0000_0100);
        self.mmio.dmb();
        self.mmio
            .write32(ccs_ctrl + ccs_reg::CCS_DMA_CH_AUX, 0x1F00_0004);
        self.mmio.dmb();

        // 4. Poll CH0 completion & RFFE bus idle, then idle master & W1C IRQ2 bit 12.
        let mut ch_done = false;
        for _ in 0..self.idle_spins {
            if (self.mmio.read32(ccs_ctrl + ccs_reg::CCS_DMA_BUSY) & 0x01) == 0 {
                ch_done = true;
                break;
            }
        }
        let bus_ok = self.wait_bus_idle(rffe);
        self.mmio.write32(cmd_pa, 0);
        self.mmio
            .write32(ccs_ctrl + ccs_reg::CCS_IRQ2_STATUS, 0x0000_1000);
        self.mmio.dmb();
        ch_done && bus_ok
    }

    /// Read a 32-bit internal `SDR105` register (`USID 0x09` on `Bus0`) using the
    /// silicon-proven pipelined 4-byte Mode 2 `EXT_LONG` double-read (`rd_delay=1`,
    /// `0x4400_0000`, or `0x4C00_0000` when `half_rate` is `true`).
    pub fn read_sdr105_reg32(&self, reg: u16, half_rate: bool) -> u32 {
        let rffe = RffeBus::Bus0.mmio();
        let cmd_a = self.ccs_addr(rffe.cmd_pa);
        let data_a = self.ccs_addr(rffe.data_pa);
        let flags = if half_rate { 0x4C00_0000 } else { 0x4400_0000 };
        let base_cmd =
            RffeMasterMmio::pack_mode2_ext_long_cmd(USID_SDR105, reg & !3, 4, true) | flags;
        let mut val = 0u32;
        for _ in 0..2 {
            let _ = self.wait_bus_idle(rffe);
            self.mmio.write32(cmd_a, 0);
            self.mmio.dmb();
            self.mmio.write32(cmd_a, RffeMasterMmio::CMD_ARM_EXT_READ);
            self.mmio.dmb();
            self.mmio.write32(cmd_a, base_cmd);
            self.mmio.dmb();
            let _ = self.wait_bus_idle(rffe);
            val = self.mmio.read32(data_a);
            self.mmio.write32(cmd_a, 0);
            self.mmio.dmb();
        }
        val
    }

    /// Issue one MIPI RFFE transaction on `RFFE_MASTER[bus_idx]`.
    ///
    /// Automatically selects Mode 1 (`addr <= 0x1F`), Mode 2 Extended (`0x20..=0xFF`),
    /// or Mode 2 Extended-Long (`addr > 0xFF`).
    ///
    /// Returns `(value, status, ops_count)` where `status == 0` on success, `1` on
    /// invalid bus, `2` on busy timeout.
    pub fn rw(
        &self,
        bus_idx: u8,
        usid: u8,
        addr: u16,
        val: u8,
        is_read: bool,
    ) -> (u8, u8, u32) {
        let bus = match bus_idx {
            0 => RffeBus::Bus0,
            1 => RffeBus::Bus1,
            2 => RffeBus::Bus2,
            _ => return (0, 1, 0),
        };
        let rffe = bus.mmio();
        let cmd_addr = self.ccs_addr(rffe.cmd_pa);
        let data_addr = self.ccs_addr(rffe.data_pa);

        self.hold_ccs_m3();
        if !self.wait_bus_idle(rffe) {
            return (0, 2, 0);
        }

        if addr <= 0x1F {
            let (cmd, data) = match self.mode {
                CcsRffeMode::DirectCpu => (
                    RffeMasterMmio::pack_mode1_cmd(usid, is_read, false),
                    RffeMasterMmio::pack_mode1_data(addr as u8, val),
                ),
                CcsRffeMode::SiliconDma => (
                    0x5400_0000u32
                        | ((is_read as u32) << 16)
                        | (((usid as u32) & 0x0F) << 22)
                        | ((addr as u32) & 0x1F),
                    if is_read {
                        ((addr as u32) & 0x1F) << 8
                    } else {
                        RffeMasterMmio::pack_mode1_data(addr as u8, val)
                    },
                ),
            };
            self.mmio.write32(cmd_addr, cmd);
            self.mmio.dmb();
            self.mmio.write32(data_addr, data);
        } else {
            match self.mode {
                CcsRffeMode::SiliconDma => {
                    if is_read {
                        let base_cmd = if addr <= 0xFF {
                            RffeMasterMmio::pack_mode2_ext_cmd(usid, addr as u8, 1, true)
                        } else {
                            RffeMasterMmio::pack_mode2_ext_long_cmd(usid, addr & !3, 4, true)
                        };
                        let passes = if addr > 0xFF { 2u32 } else { 1u32 };
                        let mut raw = 0u32;
                        for _ in 0..passes {
                            if !self.wait_bus_idle(rffe) {
                                return (0, 2, 0);
                            }
                            self.mmio.write32(cmd_addr, 0);
                            self.mmio.dmb();
                            self.mmio
                                .write32(cmd_addr, RffeMasterMmio::CMD_ARM_EXT_READ);
                            self.mmio.dmb();
                            self.mmio.write32(cmd_addr, base_cmd | 0x4400_0000);
                            self.mmio.dmb();
                            if !self.wait_bus_idle(rffe) {
                                return (0, 2, 0);
                            }
                            raw = self.mmio.read32(data_addr);
                            self.mmio.write32(cmd_addr, 0);
                            self.mmio.dmb();
                        }
                        let out_val = if addr > 0xFF {
                            ((raw >> (((addr & 3) as u32) * 8)) & 0xFF) as u8
                        } else {
                            (raw & 0xFF) as u8
                        };
                        return (out_val, 0, passes);
                    } else {
                        let base_cmd = if addr <= 0xFF {
                            RffeMasterMmio::pack_mode2_ext_cmd(usid, addr as u8, 1, false)
                        } else {
                            RffeMasterMmio::pack_mode2_ext_long_cmd(usid, addr, 1, false)
                        };
                        let ok = self.ccs_dma_mode2_write(bus, base_cmd, val as u32);
                        return (val, if ok { 0 } else { 2 }, 1);
                    }
                }
                CcsRffeMode::DirectCpu => {
                    let arm = if is_read {
                        RffeMasterMmio::CMD_ARM_EXT_READ
                    } else {
                        RffeMasterMmio::CMD_ARM_EXT_WRITE
                    };
                    self.mmio.write32(cmd_addr, arm);
                    self.mmio.dmb();
                    if !is_read {
                        self.mmio.write32(data_addr, val as u32);
                        self.mmio.dmb();
                    }
                    let cmd = if addr <= 0xFF {
                        RffeMasterMmio::pack_mode2_ext_cmd(usid, addr as u8, 1, is_read)
                    } else {
                        RffeMasterMmio::pack_mode2_ext_long_cmd(usid, addr, 1, is_read)
                    };
                    self.mmio.write32(cmd_addr, cmd);
                }
            }
        }
        self.mmio.dmb();

        let ok = self.wait_bus_idle(rffe);
        if !ok {
            return (0, 2, 1);
        }
        let out_val = if is_read {
            let raw = self.mmio.read32(data_addr);
            if addr > 0xFF {
                ((raw >> (((addr & 3) as u32) * 8)) & 0xFF) as u8
            } else {
                (raw & 0xFF) as u8
            }
        } else {
            val
        };
        (out_val, 0, 1)
    }

    /// Execute one typed [`RffeOp`]. Returns `(ok, bus_ops_issued)`.
    pub fn exec_op(&self, op: RffeOp) -> (bool, u32) {
        if let RffeOp::DelayUs(us) = op {
            self.mmio.delay_us(us as u32);
            return (true, 0);
        }
        let Some((bus, cmd, data)) = op.encode_mmio() else {
            return (true, 0);
        };
        let rffe = bus.mmio();
        let cmd_addr = self.ccs_addr(rffe.cmd_pa);
        let data_addr = self.ccs_addr(rffe.data_pa);

        if !self.wait_bus_idle(rffe) {
            return (false, 0);
        }
        match op {
            RffeOp::RegWrite { addr, .. } => {
                let hw_cmd = match self.mode {
                    CcsRffeMode::SiliconDma => (cmd | 0x5400_0000) | ((addr as u32) & 0x1F),
                    CcsRffeMode::DirectCpu => cmd,
                };
                self.mmio.write32(cmd_addr, hw_cmd);
                self.mmio.dmb();
                self.mmio.write32(data_addr, data);
                self.mmio.dmb();
                (self.wait_bus_idle(rffe), 1)
            }
            RffeOp::ExtWrite { .. } | RffeOp::ExtLongWrite { .. } => match self.mode {
                CcsRffeMode::SiliconDma => (self.ccs_dma_mode2_write(bus, cmd, data), 1),
                CcsRffeMode::DirectCpu => {
                    self.mmio
                        .write32(cmd_addr, RffeMasterMmio::CMD_ARM_EXT_WRITE);
                    self.mmio.dmb();
                    self.mmio.write32(data_addr, data);
                    self.mmio.dmb();
                    self.mmio.write32(cmd_addr, cmd);
                    self.mmio.dmb();
                    (self.wait_bus_idle(rffe), 1)
                }
            },
            RffeOp::DelayUs(_) => (true, 0),
        }
    }

    /// Execute a slice of [`RffeOp`]s and return total hardware bus transactions issued.
    pub fn exec_seq(&self, seq: &[RffeOp]) -> u32 {
        self.hold_ccs_m3();
        let mut ops = 0u32;
        for &op in seq {
            let (_, n) = self.exec_op(op);
            ops = ops.wrapping_add(n);
        }
        ops
    }

    /// Probe MIPI RFFE standard ID registers (`0x1D..=0x1F`) on all three physical
    /// BG95-M3 `HWID 0x21B` RF slaves (`SDR105`, `IOTFE`, `QM52042`).
    ///
    /// Returns `(detected_mask, total_ops)`.
    pub fn probe_slaves(&self) -> (u8, u32) {
        let mut mask = 0u8;
        let mut ops = 0u32;
        let probes: [(u8, u8, u8); 3] = [
            (RffeBus::Bus0.index(), USID_SDR105, SLAVE_BIT_SDR105),
            (RffeBus::Bus1.index(), USID_IOTFE, SLAVE_BIT_IOTFE),
            (RffeBus::Bus1.index(), USID_QM52042, SLAVE_BIT_QM52042),
        ];
        for (bus, usid, bit) in probes {
            let (r1d, s0, n0) = self.rw(bus, usid, RFFE_REG_PRD_ID as u16, 0, true);
            let (r1e, s1, n1) = self.rw(bus, usid, RFFE_REG_MAN_ID_LO as u16, 0, true);
            let (r1f, s2, n2) = self.rw(bus, usid, RFFE_REG_MAN_ID_HI_USID as u16, 0, true);
            ops = ops.wrapping_add(n0 + n1 + n2);
            if s0 == 0 && s1 == 0 && s2 == 0 {
                let matched = BG95_RFFE_DEVICES.iter().any(|d| {
                    d.bus.index() == bus && d.usid == usid && d.matches_id_bytes(r1d, r1e, r1f)
                });
                if matched {
                    mask |= bit;
                }
            }
        }
        (mask, ops)
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::cell::RefCell;
    use std::collections::BTreeMap;
    use std::vec::Vec;

    struct MockRffeMmio {
        regs: RefCell<BTreeMap<usize, u32>>,
        writes: RefCell<Vec<(usize, u32)>>,
    }

    impl MockRffeMmio {
        fn new() -> Self {
            Self {
                regs: RefCell::new(BTreeMap::new()),
                writes: RefCell::new(Vec::new()),
            }
        }
    }

    impl Mmio for MockRffeMmio {
        fn read32(&self, addr: usize) -> u32 {
            *self.regs.borrow().get(&addr).unwrap_or(&0)
        }

        fn write32(&self, addr: usize, val: u32) {
            self.writes.borrow_mut().push((addr, val));
            self.regs.borrow_mut().insert(addr, val);
        }
    }

    #[test]
    fn silicon_dma_mode2_write_uses_ch0_and_m3_view() {
        let mmio = MockRffeMmio::new();
        let rffe = CcsRffe::new(&mmio, SiliconAddrView::Physical, CcsRffeMode::SiliconDma);
        let (v, status, ops) = rffe.rw(0, USID_SDR105, 0x8A00, 0x00, false);
        assert_eq!((v, status, ops), (0x00, 0, 1));

        let writes = mmio.writes.borrow();
        // Verify Desc F written to PDMEM 0x0430_0100 and CH0 launched via 0x0431_FC94 = 0x1F00_0004.
        let pdmem = ccs_pdmem_reg::PA_BASE;
        let ctrl = ccs_reg::PA_BASE;
        assert!(writes.iter().any(|&(a, v)| a == pdmem + 0x010C && v == (0x4D00_0004 | (5 << 16))));
        assert!(writes.iter().any(|&(a, v)| a == ctrl + ccs_reg::CCS_DMA_CH_AUX && v == 0x1F00_0004));
        // SiliconDma must NOT assert CCS_RESET_CTRL = 0.
        assert!(!writes.iter().any(|&(a, _)| a == CCS_RESET_CTRL_PA as usize));
    }

    #[test]
    fn direct_cpu_mode_holds_ccs_m3_and_rejects_invalid_bus() {
        let mmio = MockRffeMmio::new();
        let rffe = CcsRffe::new(&mmio, SiliconAddrView::Physical, CcsRffeMode::DirectCpu);
        assert_eq!(rffe.rw(3, USID_SDR105, 0x00, 0, true), (0, 1, 0));

        let (_, status, ops) = rffe.rw(1, USID_IOTFE, 0x01, 0x05, false);
        assert_eq!((status, ops), (0, 1));
        assert!(mmio
            .writes
            .borrow()
            .iter()
            .any(|&(a, v)| a == CCS_RESET_CTRL_PA as usize && v == 0));
    }

    #[test]
    fn sdr105_double_read_issues_two_ext_long_passes() {
        let mmio = MockRffeMmio::new();
        let bus0 = RffeBus::Bus0.mmio();
        mmio.regs.borrow_mut().insert(bus0.data_pa as usize, 0x0000_0400);
        let rffe = CcsRffe::new(&mmio, SiliconAddrView::Physical, CcsRffeMode::SiliconDma);
        let word = rffe.read_sdr105_reg32(0x8A38, false);
        assert_eq!(word, 0x0000_0400);
        let arm_count = mmio
            .writes
            .borrow()
            .iter()
            .filter(|&&(a, v)| a == bus0.cmd_pa as usize && v == RffeMasterMmio::CMD_ARM_EXT_READ)
            .count();
        assert_eq!(arm_count, 2);
    }
}
