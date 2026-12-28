#![cfg_attr(not(test), no_std)]
//! Synopsys DWC3 USB 2.0 High-Speed Device Controller + Embassy USB driver
//! for the BG95-M3 (MDM9205, PA `0x01A0_0000`, QSCRATCH `0x01AF_8800`, GIC IRQ 75).
//!
//! # Architecture
//! - [`driver`]: Embassy-compatible `embassy_usb_driver` trait surface
//!   (`Driver`, `Bus`, `ControlPipe`, `Endpoint`, `EndpointIn`, `EndpointOut`,
//!   `EndpointAddress`, `EndpointInfo`, `EndpointType`, `Direction`, `Event`).
//! - [`regs`]: Hardware-faithful Synopsys DWC3 + QSCRATCH register offsets,
//!   bitfields, event encodings, and 16-byte TRB flags (verified against
//!   `svd/specs/a7/usb_dwc3.yaml` and `sim/a7/machine/mdm9205_dwc3.h`).
//! - [`dwc3`]: Zero-alloc DWC3 controller, TRB ring engine, static DMA state
//!   ([`dwc3::Dwc3State`]), synchronous/IRQ-driven [`dwc3::Dwc3Controller`],
//!   and Embassy async adapters ([`dwc3::Dwc3Driver`], [`dwc3::Dwc3Bus`],
//!   [`dwc3::Dwc3ControlPipe`], [`dwc3::Dwc3EndpointIn`], [`dwc3::Dwc3EndpointOut`]).

pub mod driver;
pub mod dwc3;
pub mod regs;

pub use driver::{
    Bus, ControlPipe, Direction, Driver, Endpoint, EndpointAddress, EndpointAllocError,
    EndpointError, EndpointIn, EndpointInfo, EndpointOut, EndpointType, Event, Unsupported,
};
pub use dwc3::{
    Dwc3Bus, Dwc3ControlPipe, Dwc3Controller, Dwc3Driver, Dwc3EndpointIn, Dwc3EndpointOut,
    Dwc3Event, Dwc3State, MmioBus, Trb, VolatileMmio,
};
