//! Hexagon QDSP6v67 (`qdsp`) peripheral drivers built on [`bg95_pac::dsp`].
//!
//! * [`l2vic`] — QDSP6SS L2 interrupt controller (`0xEC11_0000` VA / `0x0411_0000` PA).
//! * [`timer`] — MSS QTimer frame 0 (`0xEC12_1000` VA / `0x0412_1000` PA, polled `embassy-time` driver).

pub mod l2vic;
pub mod timer;
