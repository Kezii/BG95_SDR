//! Hexagon QDSP6v67 (`qdsp`) peripheral drivers built on [`bg95_pac::dsp`].
//!
//! * [`cache`] — Hexagon L1/L2 D-cache maintenance (`dcinva`, `dccleaninva`, `syncht`/`barrier`).
//! * [`l2vic`] — QDSP6SS L2 interrupt controller (`0xEC11_0000` VA / `0x0411_0000` PA).
//! * [`timer`] — MSS QTimer frame 0 (`0xEC12_1000` VA / `0x0412_1000` PA, polled `embassy-time` driver).
//! * Re-exports [`crate::drivers::modem`] (`mcpm`, `manticore_adc`, `rxfe`, `dacc`, `tx_top`)
//!   and [`crate::drivers::ccs_rffe`] for convenient single-namespace access from DSP firmware.

pub mod cache;
pub mod l2vic;
pub mod timer;

pub use super::ccs_rffe;
pub use super::modem::{dacc, manticore_adc, mcpm, rxfe, tx_top};
