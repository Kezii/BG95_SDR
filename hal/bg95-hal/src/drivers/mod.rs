//! Hardware peripheral drivers for the MDM9205 / Quectel BG95-M3, organized by domain:
//!
//! * [`a7`] — Cortex-A7 (`apps`) drivers (`#[cfg(target_arch = "arm")]`).
//! * [`dsp`] — Hexagon QDSP6v67 (`qdsp`) drivers (`#[cfg(target_arch = "hexagon")]`).
//! * [`modem`] — `Mmio`-generic `MSS_TOP` modem drivers (compiled on all targets).
//! * Shared / core-independent drivers: [`ccs_rffe`], [`uart_dm`], [`dwc3`], [`sdr105`].

pub mod ccs_rffe;
pub mod dwc3;
pub mod modem;
pub mod sdr105;
pub mod uart_dm;

/// Cortex-A7 MP (`apps`) drivers.
#[cfg(target_arch = "arm")]
pub mod a7;

/// Hexagon QDSP6v67 (`qdsp`) drivers.
#[cfg(target_arch = "hexagon")]
pub mod dsp;
