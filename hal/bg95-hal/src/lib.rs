#![cfg_attr(not(test), no_std)]
//! Core hardware peripheral drivers and `embassy-time` / `embassy-usb` drivers
//! for the Quectel BG95-M3 / Qualcomm MDM9205.
//!
//! Layered cleanly as **PAC (`bg95-pac`) -> HAL (`bg95-hal::drivers`) -> App (`bg95-a7`, `bg95-dsp`)**:
//!
//! * [`drivers::a7`] (`pub use` as [`a7`]) — Cortex-A7 drivers built on [`bg95_pac::a7`].
//! * [`drivers::dsp`] (`pub use` as [`dsp`]) — Hexagon QDSP6v67 drivers built on [`bg95_pac::dsp`].
//! * [`drivers::uart_dm`], [`drivers::dwc3`], [`drivers::sdr105`] — core-independent drivers.

mod bits;
pub mod drivers;
pub mod tick;

pub use bg95_embassy_time as embassy_time;
pub use bg95_embassy_usb as embassy_usb;
pub use bg95_pac as pac;

#[cfg(target_arch = "arm")]
pub use drivers::a7;
#[cfg(target_arch = "hexagon")]
pub use drivers::dsp;
pub use drivers::{dwc3, sdr105, uart_dm};
pub use drivers::uart_dm::{UartDm, UartError};

/// Re-exported so consumers do not have to add `embassy-time-driver` directly.
pub use embassy_time_driver::Driver;

/// 19.2 MHz crystal / `CNTFRQ` base clock of both programmable cores.
pub const XO_HZ: u32 = tick::XO_HZ;
