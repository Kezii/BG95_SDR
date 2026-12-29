//! Ergonomic Embassy-style GPIO pins implementing [`embedded_hal::digital`] 1.0
//! traits on top of the Cortex-A7 [`tlmm`] driver (`0x0100_0000`, 157 pins).
//!
//! # Example
//! ```ignore
//! use bg95_hal::a7::gpio::{Drive, Input, Level, Output, Pull};
//! use embedded_hal::digital::{InputPin, OutputPin};
//!
//! let mut usb_vbus_en = Output::new(29, Level::High, Drive::Ma8);
//! usb_vbus_en.set_high().unwrap();
//!
//! let btn = Input::new(42, Pull::Up);
//! let pressed = btn.is_low().unwrap();
//! ```

use core::convert::Infallible;

use embedded_hal::digital::{ErrorType, InputPin, OutputPin, StatefulOutputPin};

use super::tlmm;

pub use super::tlmm::Pull;

/// Logic level of a GPIO pad.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    Low,
    High,
}

impl From<bool> for Level {
    #[inline]
    fn from(high: bool) -> Self {
        if high {
            Self::High
        } else {
            Self::Low
        }
    }
}

impl From<Level> for bool {
    #[inline]
    fn from(level: Level) -> Self {
        matches!(level, Level::High)
    }
}

/// Pad output drive strength (`GPIO_CFG[8:6]`, 2 mA .. 16 mA in 2 mA steps).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Drive {
    Ma2 = 0,
    Ma4 = 1,
    Ma6 = 2,
    Ma8 = 3,
    Ma10 = 4,
    Ma12 = 5,
    Ma14 = 6,
    Ma16 = 7,
}

/// A TLMM GPIO pad configured as a push-pull output.
///
/// Implements [`OutputPin`] and [`StatefulOutputPin`] with infallible operations.
#[derive(Debug)]
pub struct Output {
    pin: u32,
}

impl Output {
    /// Configure `pin` (`0..157`) as a plain GPIO output (`func = 0`), pre-loading
    /// `initial` before enabling `GPIO_OE` to avoid glitches.
    pub fn new(pin: u32, initial: Level, drive: Drive) -> Self {
        let out = Self { pin };
        out.set_level(initial);
        tlmm::set_function(pin, 0);
        tlmm::set_pull(pin, Pull::None);
        tlmm::set_drive(pin, drive as u8);
        tlmm::output_enable(pin, true);
        out
    }

    /// Configure `pin` with an explicit pad pull resistor in addition to `drive`.
    pub fn new_with_pull(pin: u32, initial: Level, drive: Drive, pull: Pull) -> Self {
        let out = Self { pin };
        out.set_level(initial);
        tlmm::set_function(pin, 0);
        tlmm::set_pull(pin, pull);
        tlmm::set_drive(pin, drive as u8);
        tlmm::output_enable(pin, true);
        out
    }

    /// Underlying TLMM pin number (`0..157`).
    #[inline]
    pub const fn pin(&self) -> u32 {
        self.pin
    }

    /// Drive the output pad to `level` (uses atomic fast-GPIO SET/CLR for pins `< 128`).
    #[inline]
    pub fn set_level(&self, level: Level) {
        let high = bool::from(level);
        if tlmm::bank_of(self.pin).is_some() {
            tlmm::fast_set_output(self.pin, high);
        } else {
            tlmm::set_output(self.pin, high);
        }
    }

    /// Drive the pad HIGH.
    #[inline]
    pub fn set_high(&mut self) {
        self.set_level(Level::High);
    }

    /// Drive the pad LOW.
    #[inline]
    pub fn set_low(&mut self) {
        self.set_level(Level::Low);
    }

    /// Read the currently programmed output latch (`GPIO_IN_OUT.GPIO_OUT`).
    #[inline]
    pub fn get_output_level(&self) -> Level {
        Level::from((tlmm::in_out(self.pin) & tlmm::IN_OUT_OUT) != 0)
    }

    /// Toggle the output latch.
    #[inline]
    pub fn toggle(&mut self) {
        let next = match self.get_output_level() {
            Level::High => Level::Low,
            Level::Low => Level::High,
        };
        self.set_level(next);
    }

    /// Convert this pin into an [`Input`] with the requested `pull`.
    pub fn into_input(self, pull: Pull) -> Input {
        Input::new(self.pin, pull)
    }
}

impl ErrorType for Output {
    type Error = Infallible;
}

impl OutputPin for Output {
    #[inline]
    fn set_low(&mut self) -> Result<(), Self::Error> {
        self.set_level(Level::Low);
        Ok(())
    }

    #[inline]
    fn set_high(&mut self) -> Result<(), Self::Error> {
        self.set_level(Level::High);
        Ok(())
    }
}

impl StatefulOutputPin for Output {
    #[inline]
    fn is_set_high(&mut self) -> Result<bool, Self::Error> {
        Ok((tlmm::in_out(self.pin) & tlmm::IN_OUT_OUT) != 0)
    }

    #[inline]
    fn is_set_low(&mut self) -> Result<bool, Self::Error> {
        Ok((tlmm::in_out(self.pin) & tlmm::IN_OUT_OUT) == 0)
    }
}

/// A TLMM GPIO pad configured as an input.
///
/// Implements [`InputPin`] with infallible operations.
#[derive(Debug)]
pub struct Input {
    pin: u32,
}

impl Input {
    /// Configure `pin` (`0..157`) as a plain GPIO input (`func = 0`, `GPIO_OE = 0`).
    pub fn new(pin: u32, pull: Pull) -> Self {
        tlmm::set_function(pin, 0);
        tlmm::output_enable(pin, false);
        tlmm::set_pull(pin, pull);
        Self { pin }
    }

    /// Underlying TLMM pin number (`0..157`).
    #[inline]
    pub const fn pin(&self) -> u32 {
        self.pin
    }

    /// Sample the pad logic level (`GPIO_IN_OUT.GPIO_IN`).
    #[inline]
    pub fn get_level(&self) -> Level {
        Level::from(tlmm::input(self.pin))
    }

    /// Returns `true` if the pad is currently HIGH.
    #[inline]
    pub fn is_high(&self) -> bool {
        tlmm::input(self.pin)
    }

    /// Returns `true` if the pad is currently LOW.
    #[inline]
    pub fn is_low(&self) -> bool {
        !tlmm::input(self.pin)
    }

    /// Convert this pin into an [`Output`] driving `initial`.
    pub fn into_output(self, initial: Level, drive: Drive) -> Output {
        Output::new(self.pin, initial, drive)
    }
}

impl ErrorType for Input {
    type Error = Infallible;
}

impl InputPin for Input {
    #[inline]
    fn is_high(&mut self) -> Result<bool, Self::Error> {
        Ok(tlmm::input(self.pin))
    }

    #[inline]
    fn is_low(&mut self) -> Result<bool, Self::Error> {
        Ok(!tlmm::input(self.pin))
    }
}

/// A bidirectional TLMM GPIO pad that can switch direction dynamically at runtime
/// (Embassy `Flex` pattern).
#[derive(Debug)]
pub struct Flex {
    pin: u32,
}

impl Flex {
    /// Wrap `pin` (`0..157`) as a plain GPIO without changing its current direction.
    #[inline]
    pub fn new(pin: u32) -> Self {
        tlmm::set_function(pin, 0);
        Self { pin }
    }

    /// Underlying TLMM pin number (`0..157`).
    #[inline]
    pub const fn pin(&self) -> u32 {
        self.pin
    }

    /// Switch to input mode with `pull`.
    pub fn set_as_input(&mut self, pull: Pull) {
        tlmm::output_enable(self.pin, false);
        tlmm::set_pull(self.pin, pull);
    }

    /// Switch to output mode with `drive` strength.
    pub fn set_as_output(&mut self, drive: Drive) {
        tlmm::set_drive(self.pin, drive as u8);
        tlmm::output_enable(self.pin, true);
    }

    /// Set the output latch level.
    #[inline]
    pub fn set_level(&mut self, level: Level) {
        let high = bool::from(level);
        if tlmm::bank_of(self.pin).is_some() {
            tlmm::fast_set_output(self.pin, high);
        } else {
            tlmm::set_output(self.pin, high);
        }
    }

    /// Sample the pad input level.
    #[inline]
    pub fn get_level(&self) -> Level {
        Level::from(tlmm::input(self.pin))
    }
}

impl ErrorType for Flex {
    type Error = Infallible;
}

impl InputPin for Flex {
    #[inline]
    fn is_high(&mut self) -> Result<bool, Self::Error> {
        Ok(tlmm::input(self.pin))
    }

    #[inline]
    fn is_low(&mut self) -> Result<bool, Self::Error> {
        Ok(!tlmm::input(self.pin))
    }
}

impl OutputPin for Flex {
    #[inline]
    fn set_low(&mut self) -> Result<(), Self::Error> {
        self.set_level(Level::Low);
        Ok(())
    }

    #[inline]
    fn set_high(&mut self) -> Result<(), Self::Error> {
        self.set_level(Level::High);
        Ok(())
    }
}

impl StatefulOutputPin for Flex {
    #[inline]
    fn is_set_high(&mut self) -> Result<bool, Self::Error> {
        Ok((tlmm::in_out(self.pin) & tlmm::IN_OUT_OUT) != 0)
    }

    #[inline]
    fn is_set_low(&mut self) -> Result<bool, Self::Error> {
        Ok((tlmm::in_out(self.pin) & tlmm::IN_OUT_OUT) == 0)
    }
}
