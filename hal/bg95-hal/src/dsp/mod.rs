//! Hexagon QDSP6v67 (`qdsp`) drivers.
//!
//! * [`l2vic`] — the QDSP6SS L2 interrupt controller at `0xEC11_0000`
//!   (PA `0x0411_0000`; `reports/17` §4.3 / `svd/specs/mss/l2vic.yaml`).
//! * [`timer`] — QTimer frame 0 at `0xEC12_1000` (PA `0x0412_1000`) as a
//!   **polled** `embassy_time_driver::Driver`, because neither the Q6
//!   EVB/IMASK vector setup nor the L2VIC enable/ack/eoi layout is recovered.
//!
//! Both are `#[cfg(target_arch = "hexagon")]` (see the crate root).
//!
//! # Addresses: VA vs PA
//!
//! Everything in the reports and in `svd/specs/**` is expressed in the **fixed
//! VAs** QuRT installs (`0xEC…`, `ARCHITECTURE.md` §2). An image that runs with
//! the Q6 MMU **off** — which is the state the boot chain hands us and the only
//! one we can build today, since nothing in our image programs the TLB — must
//! pass the **physical** aperture instead (`0x0412_1000`, `0x0411_0000`). That
//! is why every driver here takes its base as an argument and why
//! [`timer::DspTimer::new_at`] exists next to the contract's `new()`.

pub mod l2vic;
pub mod timer;
