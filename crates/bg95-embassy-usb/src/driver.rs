//! Embassy-compatible `embassy-usb-driver` trait & type surface.
//!
//! Mirrors the upstream `embassy-usb-driver` API so firmware crates can code
//! directly against standard Embassy USB traits while remaining zero-network
//! offline-buildable.

use core::future::Future;

/// USB transfer direction.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum Direction {
    /// Host -> Device.
    Out,
    /// Device -> Host.
    In,
}

/// USB endpoint transfer type.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum EndpointType {
    Control = 0,
    Isochronous = 1,
    Bulk = 2,
    Interrupt = 3,
}

/// USB endpoint address (`bit 7 = direction`, `bits 3:0 = endpoint number`).
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub struct EndpointAddress(u8);

impl EndpointAddress {
    /// Construct from logical endpoint index (`0..=15`) and direction.
    pub const fn from_parts(index: usize, dir: Direction) -> Self {
        let dir_bit = match dir {
            Direction::Out => 0x00,
            Direction::In => 0x80,
        };
        Self(((index as u8) & 0x0F) | dir_bit)
    }

    /// Logical endpoint index (`0..=15`).
    pub const fn index(self) -> usize {
        (self.0 & 0x0F) as usize
    }

    /// Endpoint direction.
    pub const fn direction(self) -> Direction {
        if self.is_in() {
            Direction::In
        } else {
            Direction::Out
        }
    }

    /// Returns `true` if this is an IN (device -> host) endpoint.
    pub const fn is_in(self) -> bool {
        (self.0 & 0x80) != 0
    }

    /// Returns `true` if this is an OUT (host -> device) endpoint.
    pub const fn is_out(self) -> bool {
        (self.0 & 0x80) == 0
    }

    /// Raw USB `bEndpointAddress` byte.
    pub const fn as_u8(self) -> u8 {
        self.0
    }
}

impl From<u8> for EndpointAddress {
    fn from(v: u8) -> Self {
        Self(v)
    }
}

impl From<EndpointAddress> for u8 {
    fn from(v: EndpointAddress) -> Self {
        v.0
    }
}

/// Static properties of an allocated USB endpoint.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub struct EndpointInfo {
    pub addr: EndpointAddress,
    pub ep_type: EndpointType,
    pub max_packet_size: u16,
    pub interval_ms: u8,
}

/// USB bus-level events surfaced by [`Bus::poll`].
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum Event {
    /// VBUS detected / cable attached.
    PowerDetected,
    /// VBUS removed / cable detached.
    PowerRemoved,
    /// USB bus reset received.
    Reset,
    /// Bus suspended (U3 / L2).
    Suspend,
    /// Bus resumed from suspend.
    Resume,
}

/// Errors returned by endpoint reads/writes.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub enum EndpointError {
    /// Received packet exceeded caller buffer.
    BufferOverflow,
    /// Endpoint is disabled or halted.
    Disabled,
}

/// Error returned when an endpoint cannot be allocated.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub struct EndpointAllocError;

/// Operation not supported by this controller.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub struct Unsupported;

/// Top-level Embassy USB controller driver trait.
pub trait Driver<'a> {
    type EndpointOut: EndpointOut + 'a;
    type EndpointIn: EndpointIn + 'a;
    type ControlPipe: ControlPipe + 'a;
    type Bus: Bus + 'a;

    /// Allocate an OUT endpoint.
    fn alloc_endpoint_out(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Self::EndpointOut, EndpointAllocError>;

    /// Allocate an IN endpoint.
    fn alloc_endpoint_in(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Self::EndpointIn, EndpointAllocError>;

    /// Start the USB peripheral and split into [`Bus`] + EP0 [`ControlPipe`].
    fn start(self, control_max_packet_size: u16) -> (Self::Bus, Self::ControlPipe);
}

/// Embassy USB bus management trait.
pub trait Bus {
    /// Enable the peripheral and pull up D+ (attach).
    fn enable(&mut self) -> impl Future<Output = ()>;
    /// Disable the peripheral and detach.
    fn disable(&mut self) -> impl Future<Output = ()>;
    /// Wait for the next bus event.
    fn poll(&mut self) -> impl Future<Output = Event>;
    /// Enable or disable a configured non-EP0 endpoint.
    fn endpoint_set_enabled(&mut self, ep_addr: EndpointAddress, enabled: bool);
    /// Set or clear STALL on an endpoint.
    fn endpoint_set_stalled(&mut self, ep_addr: EndpointAddress, stalled: bool);
    /// Query STALL state of an endpoint.
    fn endpoint_is_stalled(&mut self, ep_addr: EndpointAddress) -> bool;
    /// Force a bus reset / re-enumeration.
    fn force_reset(&mut self) -> Result<(), Unsupported>;
    /// Signal remote wakeup while suspended.
    fn remote_wakeup(&mut self) -> impl Future<Output = Result<(), Unsupported>>;
}

/// Embassy USB EP0 control pipe trait.
pub trait ControlPipe {
    /// Maximum packet size for EP0 (64 bytes for USB 2.0 HS).
    fn max_packet_size(&self) -> usize;
    /// Receive the next 8-byte USB SETUP packet.
    fn setup(&mut self) -> impl Future<Output = [u8; 8]>;
    /// Receive the OUT data stage payload.
    fn data_out(
        &mut self,
        buf: &mut [u8],
        first: bool,
        last: bool,
    ) -> impl Future<Output = Result<usize, EndpointError>>;
    /// Transmit the IN data stage payload.
    fn data_in(
        &mut self,
        data: &[u8],
        first: bool,
        last: bool,
    ) -> impl Future<Output = Result<(), EndpointError>>;
    /// Complete a zero-length status stage (ACK).
    fn accept(&mut self) -> impl Future<Output = ()>;
    /// Stall EP0 to reject the request.
    fn reject(&mut self) -> impl Future<Output = ()>;
    /// Complete a `SET_ADDRESS` request and apply the new USB device address.
    fn accept_set_address(&mut self, addr: u8) -> impl Future<Output = ()>;
}

/// Common metadata/readiness trait for bulk/interrupt/isoc endpoints.
pub trait Endpoint {
    fn info(&self) -> &EndpointInfo;
    fn wait_enabled(&mut self) -> impl Future<Output = ()>;
}

/// OUT endpoint (host -> device).
pub trait EndpointOut: Endpoint {
    fn read(&mut self, buf: &mut [u8]) -> impl Future<Output = Result<usize, EndpointError>>;
}

/// IN endpoint (device -> host).
pub trait EndpointIn: Endpoint {
    fn write(&mut self, buf: &[u8]) -> impl Future<Output = Result<(), EndpointError>>;
}
