#![cfg_attr(not(test), no_std)]
#![cfg_attr(target_arch = "hexagon", feature(asm_experimental_arch))]
//! Reusable `embassy-mdm9205`-style Hardware Abstraction Layer (HAL) for the
//! Qualcomm MDM9205 / Quectel BG95-M3 SoC.
//!
//! Layered cleanly as **PAC (`bg95-pac`) -> HAL (`bg95-hal`) -> App (`bg95-a7`, `bg95-dsp`)**
//! with zero application coupling (`bg95-hal` has no dependency on any SDR protocol crate).
//!
//! # Standard Embedded Traits
//! * [`embedded_hal::delay::DelayNs`] — [`delay::QtmrDelay`] (19.2 MHz `QTMR_F0`, A7 & DSP)
//! * [`embedded_hal::digital`] (`InputPin`, `OutputPin`, `StatefulOutputPin`) — [`a7::gpio`]
//! * [`embedded_io`] (`Read`, `Write`) — [`uart_dm::UartDm`]
//! * [`embassy_time_driver::Driver`] — [`a7::timer`] & [`dsp::timer`]
//! * [`embassy_usb`] — [`dwc3::Dwc3Controller`]
//!
//! # Peripheral Driver Modules
//! * [`a7`] — Cortex-A7 (`apps`) drivers (`gpio`, `tlmm`, `mmu`, `gic`, `timer`, `gcc`,
//!   `pmic`, `glink_rpm`, `qpic_nand`, `usb_clocks`, `wdt`, `bimc_mpu`, `qdsp6ss`).
//! * [`dsp`] — Hexagon QDSP6v67 (`qdsp`) core drivers (`cache`, `l2vic`, `timer`) plus
//!   re-exported [`modem`] drivers.
//! * [`modem`] — Host-testable `Mmio`-generic `MSS_TOP` drivers (`mcpm`, `manticore_adc`,
//!   `rxfe`, `dacc`, `tx_top`).
//! * Core-independent drivers: [`ccs_rffe`], [`dwc3`], [`sdr105`], [`uart_dm`], [`mmio`], [`delay`].

mod bits;
pub mod delay;
pub mod drivers;
pub mod mmio;
pub mod tick;

pub use bg95_embassy_time as embassy_time;
pub use bg95_embassy_usb as embassy_usb;
pub use bg95_pac as pac;
pub use bg95_rf as rf;

#[cfg(target_arch = "arm")]
pub use drivers::a7;
#[cfg(target_arch = "hexagon")]
pub use drivers::dsp;
pub use drivers::{ccs_rffe, dwc3, modem, sdr105, uart_dm};
pub use drivers::uart_dm::{UartDm, UartError};

/// Re-exported so consumers do not have to add `embassy-time-driver` directly.
pub use embassy_time_driver::Driver;

/// 19.2 MHz crystal / `CNTFRQ` base clock of both programmable cores.
pub const XO_HZ: u32 = tick::XO_HZ;
