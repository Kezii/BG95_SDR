#![cfg_attr(not(test), no_std)]
//! Embassy time drivers for the BG95-M3 (MDM9205) Cortex-A7 and Hexagon DSP.
//!
//! Provides:
//! - [`tick`]: exact 19.2 MHz XO (`CNTFRQ`) <-> `embassy_time_driver::TICK_HZ` conversion.
//! - [`qtmr`]: memory-mapped Qualcomm QTimer Frame 0 driver ([`qtmr::QtmrDriver`])
//!   supporting both polled mode (Hexagon DSP `0x0412_1000` / `0xEC12_1000`) and
//!   hardware compare-IRQ mode (APCS QTMR F0 `0x0B02_1000`, GIC INTID 38).
//! - [`a7`]: ARMv7-A architectural generic timer (`CNTPCT`/`CNTP_CVAL`, PPI 30)
//!   on `target_arch = "arm"`.
//! - [`dsp`]: Hexagon QDSP6v67 `DspTimer` wrapper on `target_arch = "hexagon"`.

pub mod qtmr;
pub mod tick;

#[cfg(target_arch = "arm")]
pub mod a7;

#[cfg(target_arch = "hexagon")]
pub mod dsp;

pub use embassy_time_driver::Driver;
pub use qtmr::QtmrDriver;
pub use tick::XO_HZ;
