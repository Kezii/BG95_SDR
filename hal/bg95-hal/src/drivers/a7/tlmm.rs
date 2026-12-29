//! TLMM — pad/pin mux and GPIO, built on [`bg95_pac::a7::Tlmm`].
//!
//! Source of truth: `svd/specs/a7/tlmm.yaml` (base `0x0100_0000`, one 4 KiB
//! page per pin, 157 pins).

use bg95_pac::a7::{tlmm, Tlmm};
use bg95_pac::offsets::a7::tlmm as reg;

/// TLMM base, A7 identity view (from `bg95-pac`).
pub const BASE: usize = Tlmm::ADDR;
/// Per-pin page stride.
pub const PIN_STRIDE: usize = reg::GPIO_CFG_STRIDE;
/// Number of pins the block describes (157).
pub const PINS: u32 = 157;

/// Global control block offset (+0x100000).
pub const GLOBAL_BASE: usize = reg::TLMM_CLK_GATE_EN;
/// Banked fast-access GPIO view offset (+0x200000, 4 banks x 32 pins).
pub const FAST_GPIO_BASE: usize = reg::TLMM_GPIO_OUT;

pub const CFG_PULL_MASK: u32 = 0x3;
pub const CFG_FUNC_SHIFT: u32 = 2;
pub const CFG_FUNC_MASK: u32 = 0x3F << CFG_FUNC_SHIFT;
pub const CFG_DRIVE_SHIFT: u32 = 6;
pub const CFG_DRIVE_MASK: u32 = 0x7 << CFG_DRIVE_SHIFT;
pub const CFG_OE: u32 = 1 << 9;

pub const IN_OUT_IN: u32 = 1 << 0;
pub const IN_OUT_OUT: u32 = 1 << 1;

// --- UART3 (the DSP's main UART / console) -------------------------------
pub const UART3_TX_PIN: u32 = 8;
pub const UART3_RX_PIN: u32 = 9;
pub const UART3_CTS_PIN: u32 = 10;
pub const UART3_RTS_PIN: u32 = 11;
pub const UART3_FUNC_UNVERIFIED: u8 = 2;

// --- UART4 (A7 console) --------------------------------------------------
pub const UART4_TX_PIN: u32 = 12;
pub const UART4_RX_PIN: u32 = 13;
pub const UART4_FUNC_UNVERIFIED: u8 = 2;

/// Pad pull setting (`GPIO_CFG[1:0]`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Pull {
    None = 0,
    Down = 1,
    Keeper = 2,
    Up = 3,
}

#[inline]
pub(crate) fn regs() -> &'static tlmm::RegisterBlock {
    // SAFETY: TLMM is identity-mapped Device memory on A7 (`0x0100_0000`).
    unsafe { &*Tlmm::PTR }
}

/// Is `pin` inside the block?
#[inline]
pub const fn valid(pin: u32) -> bool {
    pin < PINS
}

/// Read `GPIO_CFG` of `pin`.
pub fn cfg(pin: u32) -> u32 {
    if !valid(pin) {
        return 0;
    }
    regs().gpio_cfg(pin as usize).read().bits()
}

/// Read `GPIO_IN_OUT` of `pin`.
pub fn in_out(pin: u32) -> u32 {
    if !valid(pin) {
        return 0;
    }
    regs().gpio_in_out(pin as usize).read().bits()
}

/// Set the pin function (0 = plain GPIO, 1..15 = alternate).
pub fn set_function(pin: u32, func: u8) {
    if !valid(pin) {
        return;
    }
    regs().gpio_cfg(pin as usize).modify(|r, w| unsafe {
        w.bits((r.bits() & !CFG_FUNC_MASK) | (((func as u32) << CFG_FUNC_SHIFT) & CFG_FUNC_MASK))
    });
}

/// Set the pad pull.
pub fn set_pull(pin: u32, pull: Pull) {
    if !valid(pin) {
        return;
    }
    regs().gpio_cfg(pin as usize).modify(|r, w| unsafe {
        w.bits((r.bits() & !CFG_PULL_MASK) | (pull as u32))
    });
}

/// Set the drive-strength code (0..7).
pub fn set_drive(pin: u32, code: u8) {
    if !valid(pin) {
        return;
    }
    regs().gpio_cfg(pin as usize).modify(|r, w| unsafe {
        w.bits(
            (r.bits() & !CFG_DRIVE_MASK) | (((code as u32) << CFG_DRIVE_SHIFT) & CFG_DRIVE_MASK),
        )
    });
}

/// Enable/disable the output driver (`GPIO_CFG.GPIO_OE`).
pub fn output_enable(pin: u32, on: bool) {
    if !valid(pin) {
        return;
    }
    regs().gpio_cfg(pin as usize).modify(|r, w| unsafe {
        w.bits((r.bits() & !CFG_OE) | if on { CFG_OE } else { 0 })
    });
}

/// Drive the pad (`GPIO_IN_OUT.GPIO_OUT`, valid when OE = 1).
pub fn set_output(pin: u32, high: bool) {
    if !valid(pin) {
        return;
    }
    regs().gpio_in_out(pin as usize).modify(|r, w| unsafe {
        w.bits((r.bits() & !IN_OUT_OUT) | if high { IN_OUT_OUT } else { 0 })
    });
}

/// Sample the pad (`GPIO_IN_OUT.GPIO_IN`).
pub fn input(pin: u32) -> bool {
    valid(pin) && (in_out(pin) & IN_OUT_IN != 0)
}

/// Bank index for `pin`, if the pin has a fast-GPIO bit (pins 0..127).
#[inline]
pub const fn bank_of(pin: u32) -> Option<(usize, u32)> {
    if pin >= 128 {
        None
    } else {
        Some(((pin / 32) as usize, pin % 32))
    }
}

/// Drive `pin` through the atomic set/clear aliases (no read-modify-write).
pub fn fast_set_output(pin: u32, high: bool) {
    if let Some((bank, bit)) = bank_of(pin) {
        if high {
            regs().tlmm_gpio_out_set(bank).write(|w| unsafe { w.bits(1 << bit) });
        } else {
            regs().tlmm_gpio_out_clr(bank).write(|w| unsafe { w.bits(1 << bit) });
        }
    }
}

/// Read one bank of the fast input view.
pub fn fast_input(bank: usize) -> u32 {
    if bank >= 4 {
        return 0;
    }
    regs().tlmm_gpio_in(bank).read().bits()
}

/// Configure UART3 data pads (GPIO8 TX, GPIO9 RX) for DSP console.
pub fn uart3_pins(func: u8) {
    set_function(UART3_TX_PIN, func);
    set_pull(UART3_TX_PIN, Pull::None);
    set_drive(UART3_TX_PIN, 3);
    set_function(UART3_RX_PIN, func);
    set_pull(UART3_RX_PIN, Pull::Up);
    set_drive(UART3_RX_PIN, 3);
}

/// Configure UART3 flow-control pads (GPIO10 CTS, GPIO11 RTS).
pub fn uart3_flow_pins(func: u8) {
    set_function(UART3_CTS_PIN, func);
    set_pull(UART3_CTS_PIN, Pull::Up);
    set_drive(UART3_CTS_PIN, 3);
    set_function(UART3_RTS_PIN, func);
    set_pull(UART3_RTS_PIN, Pull::None);
    set_drive(UART3_RTS_PIN, 3);
}

/// Configure UART4 pads (GPIO12 TX, GPIO13 RX).
pub fn uart4_pins(func: u8) {
    set_function(UART4_TX_PIN, func);
    set_pull(UART4_TX_PIN, Pull::None);
    set_drive(UART4_TX_PIN, 3);
    set_function(UART4_RX_PIN, func);
    set_pull(UART4_RX_PIN, Pull::Up);
    set_drive(UART4_RX_PIN, 3);
}
