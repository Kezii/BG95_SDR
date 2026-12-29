//! Address model of the bare-metal DSP image (`bg95-dsp` / `qdsp6sw.mbn`).
//!
//! # Two views of the same blocks
//!
//! Every MSS peripheral has a *fixed virtual* address in the stock QuRT map
//! (`0xEC……`, see `reports/reimpl/01_soc.md` §2.3) and a *physical* address in
//! the SoC map (`0x04……`, same offsets inside `MSS_TOP` = PA `0x04000000`).
//! The mapping is a plain `+0xE8000000` for the MSS window and a different
//! offset for the SMEM alias:
//!
//! | block | DSP VA (QuRT map) | PA (this image, MMU off) | A7 VA (`bg95-a7`) |
//! |---|---|---|---|
//! | `GCC` (`CLK_CTL`) | `0xE180_0000` | `0x0180_0000` | `0x0180_0000` |
//! | `PMIC_ARB` (SPMI v2) | `0xE200_0000` | `0x0200_0000` | `0x0200_0000` |
//! | `QDSP6SS_L2VIC` | `0xEC11_0000` | `0x0411_0000` | — |
//! | `MSS_QTMR_F0` | `0xEC12_1000` | `0x0412_1000` | — |
//! | `MSS_PERPH` (MCPM/CLK) | `0xEC18_0000` | `0x0418_0000` | — |
//! | `MSS_UART1_DM` (CXM) | `0xEC1A_0000` | `0x041A_0000` | — |
//! | `MANTICORE_ADC` | `0xEC1A_1000` | `0x041A_1000` | — |
//! | `MSS_TXDAC_COMP` (DACC) | `0xEC1B_2000` | `0x041B_2000` | — |
//! | `CCS` / `PDMEM` | `0xEC30_0000` | `0x0430_0000` | — |
//! | `CCS_MTC_CTRL` (RFFE) | `0xEC31_FC00` | `0x0431_FC00` | — |
//! | `UNIV_STMR` (19.2 MHz) | `0xEC32_8800` | `0x0432_8800` | — |
//! | `MEMPOOL_PHY` | `0xEC33_0000` | `0x0433_0000` | — |
//! | `RXFE_TOP/WB/NB0/BRDG` | `0xEC36_0000..` | `0x0436_0000..` | (XPU denied) |
//! | `TX_TOP` | `0xEC38_0000` | `0x0438_0000` | (XPU denied) |
//! | SMEM window | `0xEC50_0000` | `0x81E5_2000` | `0x0198_0000` |
//! | `SDRC` (`SdrSmemCtrl`) | `0xEC52_5C00` | `0x81E7_7C00` | `0x019A_5C00` |
//! | `IQRN` header | `0xEC52_5D10` | `0x81E7_7D10` | `0x019A_5D10` |
//! | `IQRN` data (64 KiB) | `0xEC52_5E10` | `0x81E7_7E10` | `0x019A_5E10` |
//!
//! # SMEM Alignment Guarantee (A7 <-> DSP)
//!
//! `bg95-a7/src/mmu.rs` maps A7 VA `0x0198_0000..0x019C_BFFF` (76 x 4 KiB
//! Device-nGnRE pages) to PA `0x81E5_2000..0x81E9_DFFF`.
//! `bg95-dsp` runs with `SYSCFG.MMUEN = 0` (`MMU_ON = false`), issuing physical
//! addresses directly (`0x81E5_2000 + off`), so both cores hit the **exact same
//! physical DRAM bytes** for `SDRC` (`+0x25C00` = `PA 0x81E7_7C00`) and `IQRN`
//! (`+0x25D10` = `PA 0x81E7_7D10`, data `+0x25E10` = `PA 0x81E7_7E10`).

use bg95_rf::rxfe_tx_silicon::SiliconAddrView;

/// `true` once `_start` (or a later rung) installs a Q6 TLB entry for the
/// `0xEC……`/SMEM windows. Until then the image addresses physical memory.
pub const MMU_ON: bool = false;

/// `bg95-rf` address view matching [`MMU_ON`].
pub const ADDR_VIEW: SiliconAddrView = if MMU_ON {
    SiliconAddrView::DspVirtual
} else {
    SiliconAddrView::Physical
};

/// Select the base for the current `MMU_ON` setting.
pub const fn at(va: usize, pa: usize) -> usize {
    if MMU_ON { va } else { pa }
}

/// Global Clock Controller (`GCC` / `CLK_CTL`: `PA 0x0180_0000`, QuRT VA `0xE180_0000`).
#[allow(dead_code)]
pub const GCC_BASE: usize = at(0xE180_0000, bg95_pac::a7::Gcc::ADDR);

/// SPMI `PMIC_ARB v2` (`PA 0x0200_0000`, QuRT VA `0xE200_0000`; Hexagon uses `EE_MSS = 2`).
pub const PMIC_ARB: usize = at(0xE200_0000, bg95_pac::a7::SpmiCfgTop::ADDR);

/// `MSS_TOP` aperture (QDSP6SS, L2VIC, QTMR, UARTs, RXFE/TX/RF).
pub const MSS_TOP_VA: usize = 0xEC00_0000;
pub const MSS_TOP_PA: usize = 0x0400_0000;

/// L2VIC — Hexagon interrupt aggregator (1024 sources / 8 outputs).
pub const L2VIC: usize = at(
    bg95_pac::dsp::Qdsp6ssL2vic::ADDR,
    bg95_pac::dsp::Qdsp6ssL2vic::PA_ADDR,
);

/// QTMR frame 0 — free-running 56-bit 19.2 MHz counter at `+0x000`/`+0x004`.
pub const QTMR_F0: usize = at(
    bg95_pac::dsp::MssQtmrF0::ADDR,
    bg95_pac::dsp::MssQtmrF0::PA_ADDR,
);

/// `MSS_PERPH` (`MCPM` power/ack `+0x000..+0x09C`, `MSS_MODEM_CLK` `+0x1020..+0x1254`).
#[allow(dead_code)]
pub const MSS_PERPH: usize = at(
    bg95_pac::dsp::MssPerph::ADDR,
    bg95_pac::dsp::MssPerph::PA_ADDR,
);

/// CXM `UART_DM` (coexistence/companion port), 19.2 MHz reference clock.
pub const UART_CXM: usize = at(
    bg95_pac::dsp::MssUart1Dm::ADDR,
    bg95_pac::dsp::MssUart1Dm::PA_ADDR,
);

/// `MANTICORE_ADC` RX ADC interface (`PA 0x041A_1000`).
#[allow(dead_code)]
pub const MANTICORE_ADC: usize = at(
    bg95_pac::dsp::MssAdc::ADDR,
    bg95_pac::dsp::MssAdc::PA_ADDR,
);

/// `MSS_TXDAC_COMP` (`DACC`, `PA 0x041B_2000`) — TX DAC compensation/calibration block.
#[allow(dead_code)]
pub const DACC: usize = at(
    bg95_pac::dsp::MssVstmrDacc::ADDR,
    bg95_pac::dsp::MssVstmrDacc::PA_ADDR,
);

/// SMEM window base (`0x6E000` bytes at PA `0x81E5_2000`, usable alias `0x4C000`).
pub const SMEM_DSP: usize = at(0xEC50_0000, 0x81E5_2000);

/// SMEM offset of the shared A7<->DSP SDR control mailbox (`SdrSmemCtrl`, magic `"SDRC"`).
/// Placed immediately before the `IQRN` ring (`0x25D10`), well inside the `0x4C000` window.
pub const SDR_CTRL_OFF: usize = 0x25C00;
/// Address of the shared A7<->DSP SDR control mailbox (`PA 0x81E7_7C00`, A7 VA `0x019A_5C00`).
pub const SDR_CTRL_BASE: usize = SMEM_DSP + SDR_CTRL_OFF;

/// SMEM offset reserved by `smem_alloc(0x1f0, 0x10100)` — deterministic `0x25D10`.
pub const RING_OFF: usize = 0x25D10;

/// Header page (0x100 bytes, 0x30 used) at the ring base (`PA 0x81E7_7D10`, A7 VA `0x019A_5D10`).
pub const RING_HEADER: usize = SMEM_DSP + RING_OFF;

/// Data area: `RING_OFF + 0x100` = SMEM offset `0x25E10` (`PA 0x81E7_7E10`, A7 VA `0x019A_5E10`).
pub const RING_DATA: usize = RING_HEADER + 0x100;

/// Data area size in bytes (`0x10000` = 64 KiB, power of two).
pub const RING_SIZE: u32 = 0x1_0000;

/// A7->DSP TX I/Q SMEM ring (`TXRN`, magic `0x4E52_5854`): sits cleanly in the
/// free uncached SMEM window `0x36000..0x46100` (well below the `0x4C000` hole).
pub const TX_RING_OFF: usize = 0x36000;
/// Header page (`0x100` bytes) of the A7->DSP TX ring (`PA 0x81E8_8000`, A7 VA `0x019B_6000`).
pub const TX_RING_HEADER: usize = SMEM_DSP + TX_RING_OFF;
/// Data area size of the A7->DSP TX ring (`0x10000` = 64 KiB = 16,384 CS16 pairs).
#[allow(dead_code)]
pub const TX_RING_SIZE: u32 = 0x1_0000;

// Compile-time SMEM VA/PA alignment assertions against `bg95-hal` and `bg95-rf` contracts.
const _: () = assert!(SDR_CTRL_OFF + 0x100 <= RING_OFF);
const _: () = assert!(RING_OFF + 0x100 + RING_SIZE as usize <= TX_RING_OFF);
const _: () = assert!(TX_RING_OFF + 0x100 + TX_RING_SIZE as usize <= 0x4C000);
const _: () = assert!(
    SDR_CTRL_BASE
        == if MMU_ON {
            bg95_sdr_proto::smem_ipc::SMEM_SDR_CTRL_DSP_VA
        } else {
            bg95_sdr_proto::smem_ipc::SMEM_SDR_CTRL_PA
        }
);
const _: () = assert!(
    RING_HEADER
        == if MMU_ON {
            bg95_rf::smem::header_dsp()
        } else {
            bg95_rf::smem::header_pa()
        }
);
const _: () = assert!(
    RING_DATA
        == if MMU_ON {
            bg95_rf::smem::data_dsp()
        } else {
            bg95_rf::smem::data_pa()
        }
);

/// CCS PDMEM base (`0x0430_0000` PA / `0xEC30_0000` DSP VA).
#[allow(dead_code)]
pub const CCS_BASE: usize = at(0xEC30_0000, 0x0430_0000);
/// CCS MTC control page (`0x0431_FC00` PA / `0xEC31_FC00` DSP VA) — hosts MIPI RFFE masters 0..2.
pub const CCS_MTC_CTRL: usize = at(0xEC31_FC00, 0x0431_FC00);
/// Universal sample timer (`UNIV_STMR`: `0x0432_8800` PA / `0xEC32_8800` DSP VA, 19.2 MHz).
#[allow(dead_code)]
pub const UNIV_STMR: usize = at(0xEC32_8800, 0x0432_8800);
/// `MEMPOOL_PHY` sample-RAM aperture (`0x0433_0000` PA / `0xEC33_0000` DSP VA).
#[allow(dead_code)]
pub const MEMPOOL_PHY: usize = at(0xEC33_0000, 0x0433_0000);
/// RXFE top-level configuration (`0x0436_0000` PA / `0xEC36_0000` DSP VA).
pub const RXFE_TOP: usize = at(0xEC36_0000, 0x0436_0000);
/// RXFE wideband sample-path command block (`0x0436_4000` PA / `0xEC36_4000` DSP VA).
#[allow(dead_code)]
pub const RXFE_WB: usize = at(0xEC36_4000, 0x0436_4000);
/// RXFE narrowband chain 0 (`0x0437_0000` PA / `0xEC37_0000` DSP VA).
#[allow(dead_code)]
pub const RXFE_NB0: usize = at(0xEC37_0000, 0x0437_0000);
/// RXFE DMA bridge (`0x0437_F000` PA / `0xEC37_F000` DSP VA).
#[allow(dead_code)]
pub const RXFE_BRDG: usize = at(0xEC37_F000, 0x0437_F000);
/// Transmit front-end top (`TX_TOP`: `0x0438_0000` PA / `0xEC38_0000` DSP VA).
pub const TX_TOP: usize = at(0xEC38_0000, 0x0438_0000);

/// XO / `CNTFRQ`: 19.2 MHz, the reference clock of UART_DM, QTMR, and UNIV_STMR.
pub const XO_HZ: u32 = 19_200_000;

/// Bring-up console baud on CXM `UART_DM`.
pub const UART_BAUD: u32 = 115_200;
