//! Cortex-A7 MP (`apps`) drivers.
//!
//! * [`gic`] — GIC-400 (the vendor calls it `APCS_QGIC2`) at `0x0B00_0000`.
//! * [`timer`] — the ARMv7-A architectural generic timer (`CNTPCT`/`CNTP_CVAL`,
//!   `CNTFRQ`), interrupt on GIC PPI 30, implementing `embassy_time_driver::Driver`.
//!
//! Both are `#[cfg(target_arch = "arm")]` (see the crate root).

pub mod gic;
pub mod timer;
