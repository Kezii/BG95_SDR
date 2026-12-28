// Bring-up surface: GPIO helpers beyond the UART4 pads have no caller yet.
#![allow(dead_code)]

//! TLMM — pad/pin mux and GPIO.
//!
//! Source of truth: `svd/specs/a7/tlmm.yaml` (base `0x0100_0000`, one 4 KiB
//! page per pin, 157 pins).
//!
//! `GPIO_CFG` layout, **proven** from the stock driver (`daltlmm.c`:
//! `pull<<0 | func<<2 | drive<<6 | oe<<9` and the matching read-back masks):
//!
//! | bits | field | grade |
//! |---|---|---|
//! | 1:0 | PULL (0 none, 1 down, 2 keeper, 3 up) | positions `[P]`, encodings `[U]` (IP family) |
//! | 5:2 | FUNC_SEL (0 = GPIO, 1..15 = alt functions) | `[P]` width, per-pin values `[U]` |
//! | 8:6 | DRV_STRENGTH 0..7 | `[P]` width, mA per code `[U]` |
//! | 9 | GPIO_OE (1 = drive) | `[P]` |
//!
//! `GPIO_IN_OUT`: bit0 = sampled input, bit1 = driven output (`[P]`,
//! `daltlmm_gpio.c` does `& 3 | 2` to set and `& 1` to clear at page+4).
//!
//! **Board pin-mux is not recovered.** The UART4 pads are SoC GPIO12 (TX) and
//! GPIO13 (RX), module pins 42/43 (ARCHITECTURE.md §6, `reports/17` §3.2
//! note "the free A7 UART is UART4 (pins 42/43)"). Which TLMM function number
//! those pads need is board-specific and was not recovered, so
//! [`UART4_FUNC_UNVERIFIED`] is 2 **as an unverified default** and every
//! function/pull/drive call takes the value as a parameter.

use super::{read32, rmw32};

/// TLMM base, A7 identity view. `[P]` apps.elf DAL BaseMap entry 33.
pub const BASE: usize = 0x0100_0000;
/// Per-pin page stride.
pub const PIN_STRIDE: usize = 0x1000;
/// Number of pins the block describes (157).
pub const PINS: u32 = 157;

/// Global control block (clock gate, IE disable, MPM masks, cal) at +0x100000.
pub const GLOBAL_BASE: usize = 0x0010_0000;
/// Banked fast-access GPIO view at +0x200000 (32 pins per bank, 4 banks).
pub const FAST_GPIO_BASE: usize = 0x0020_0000;

// --- per-pin registers ----------------------------------------------------
pub const GPIO_CFG: usize = 0x000;
pub const GPIO_IN_OUT: usize = 0x004;
pub const GPIO_INTR_CFG: usize = 0x008;
pub const GPIO_INTR_STATUS: usize = 0x00C;

pub const CFG_PULL_MASK: u32 = 0x3;
pub const CFG_FUNC_SHIFT: u32 = 2;
pub const CFG_FUNC_MASK: u32 = 0x3F << CFG_FUNC_SHIFT;
pub const CFG_DRIVE_SHIFT: u32 = 6;
pub const CFG_DRIVE_MASK: u32 = 0x7 << CFG_DRIVE_SHIFT;
pub const CFG_OE: u32 = 1 << 9;

pub const IN_OUT_IN: u32 = 1 << 0;
pub const IN_OUT_OUT: u32 = 1 << 1;

// --- UART3 (the DSP's main UART / console) -------------------------------
//
// `docs/repl_demo.md` §1: BLSP1 UART3 at 0x078B1000, pads SoC GPIO8 (TX) /
// GPIO9 (RX), flow GPIO10/11, module pins 36/37.  The A7 only *muxes* these
// pads; it must never touch the UART_DM block or drive the wire (the DSP owns
// UART3).  Function 2 is the same unverified default as UART4's.

/// SoC GPIO number of the UART3 TX pad (module pin 36). `[P]` docs/repl_demo.md §1.
pub const UART3_TX_PIN: u32 = 8;
/// SoC GPIO number of the UART3 RX pad (module pin 37). `[P]`.
pub const UART3_RX_PIN: u32 = 9;
/// UART3 CTS pad (flow control, unused by the 8N1 demo). `[P]`.
pub const UART3_CTS_PIN: u32 = 10;
/// UART3 RTS pad (flow control, unused by the 8N1 demo). `[P]`.
pub const UART3_RTS_PIN: u32 = 11;
/// TLMM function number for the UART3 pads: **`[U]`, unverified default 2**
/// (same caveat as [`UART4_FUNC_UNVERIFIED`]: the board pin-mux table is not
/// recovered).
pub const UART3_FUNC_UNVERIFIED: u8 = 2;

/// Configure the **main-UART (UART3) data pads** for the DSP: GPIO8 TX and
/// GPIO9 RX.
///
/// The pads are muxed; the UART itself is untouched (the DSP programs it).
/// Flow-control pads 10/11 are deliberately left alone — the demo is 8N1 with
/// no handshake, and grabbing two more pads is a board risk with no benefit.
/// Use [`uart3_flow_pins`] if a future build enables flow control.
pub fn uart3_pins(func: u8) {
    set_function(UART3_TX_PIN, func);
    set_pull(UART3_TX_PIN, Pull::None);
    set_drive(UART3_TX_PIN, 3);
    set_function(UART3_RX_PIN, func);
    set_pull(UART3_RX_PIN, Pull::Up);
    set_drive(UART3_RX_PIN, 3);
}

/// Configure the UART3 **flow-control** pads (GPIO10 CTS / GPIO11 RTS).
/// Not called by `main`: the demo runs without handshake.
pub fn uart3_flow_pins(func: u8) {
    set_function(UART3_CTS_PIN, func);
    set_pull(UART3_CTS_PIN, Pull::Up); // CTS is an input: never float it
    set_drive(UART3_CTS_PIN, 3);
    set_function(UART3_RTS_PIN, func);
    set_pull(UART3_RTS_PIN, Pull::None); // RTS is an output
    set_drive(UART3_RTS_PIN, 3);
}

// --- UART4 (this image's own console) ------------------------------------

/// SoC GPIO number of the UART4 TX pad (module pin 42). `[P]` board note.
pub const UART4_TX_PIN: u32 = 12;
/// SoC GPIO number of the UART4 RX pad (module pin 43). `[P]` board note.
pub const UART4_RX_PIN: u32 = 13;
/// TLMM function number for the UART4 pads: **`[U]`, unverified default 2**.
///
/// The BG95 board pin-mux table is not recovered, so this is a parameter
/// everywhere it is used. 2 is the value that makes GPIO12/13 a UART on the
/// msm8909-family reference layouts, which is the only justification for it.
pub const UART4_FUNC_UNVERIFIED: u8 = 2;

/// Pad pull setting. Positions `[P]`, encodings `[U]` (IP family:
/// 0 = none, 1 = pull-down, 2 = keeper, 3 = pull-up).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Pull {
    None = 0,
    Down = 1,
    Keeper = 2,
    Up = 3,
}

#[inline]
fn reg(pin: u32, offset: usize) -> usize {
    BASE + (pin as usize) * PIN_STRIDE + offset
}

/// Is `pin` inside the block?
#[inline]
pub fn valid(pin: u32) -> bool {
    pin < PINS
}

/// Read `GPIO_CFG` of `pin`.
pub fn cfg(pin: u32) -> u32 {
    // SAFETY: the TLMM page is Device memory inside the device aperture; pin
    // < PINS keeps the address inside the 0x400000 block.
    unsafe { read32(reg(pin, GPIO_CFG)) }
}

/// Read `GPIO_IN_OUT` of `pin`.
pub fn in_out(pin: u32) -> u32 {
    // SAFETY: as `cfg`.
    unsafe { read32(reg(pin, GPIO_IN_OUT)) }
}

/// Set the pin function (0 = plain GPIO, 1..15 = alternate).
pub fn set_function(pin: u32, func: u8) {
    if !valid(pin) {
        return;
    }
    // SAFETY: as `cfg`; a single field RMW on GPIO_CFG.
    unsafe {
        rmw32(
            reg(pin, GPIO_CFG),
            !CFG_FUNC_MASK,
            ((func as u32) << CFG_FUNC_SHIFT) & CFG_FUNC_MASK,
        )
    };
}

/// Set the pad pull.
pub fn set_pull(pin: u32, pull: Pull) {
    if !valid(pin) {
        return;
    }
    // SAFETY: as `cfg`.
    unsafe { rmw32(reg(pin, GPIO_CFG), !CFG_PULL_MASK, pull as u32) };
}

/// Set the drive-strength code (0..7).
pub fn set_drive(pin: u32, code: u8) {
    if !valid(pin) {
        return;
    }
    // SAFETY: as `cfg`.
    unsafe {
        rmw32(
            reg(pin, GPIO_CFG),
            !CFG_DRIVE_MASK,
            ((code as u32) << CFG_DRIVE_SHIFT) & CFG_DRIVE_MASK,
        )
    };
}

/// Enable/disable the output driver (`GPIO_CFG.GPIO_OE`).
pub fn output_enable(pin: u32, on: bool) {
    if !valid(pin) {
        return;
    }
    // SAFETY: as `cfg`.
    unsafe { rmw32(reg(pin, GPIO_CFG), !CFG_OE, if on { CFG_OE } else { 0 }) };
}

/// Drive the pad (`GPIO_IN_OUT.GPIO_OUT`, valid when OE = 1).
pub fn set_output(pin: u32, high: bool) {
    if !valid(pin) {
        return;
    }
    // SAFETY: as `cfg`.
    unsafe {
        rmw32(
            reg(pin, GPIO_IN_OUT),
            !IN_OUT_OUT,
            if high { IN_OUT_OUT } else { 0 },
        )
    };
}

/// Sample the pad (`GPIO_IN_OUT.GPIO_IN`).
pub fn input(pin: u32) -> bool {
    valid(pin) && (in_out(pin) & IN_OUT_IN != 0)
}

// --- banked fast-access view (+0x200000) ---------------------------------
//
// Layout from svd/specs/a7/tlmm.yaml: 4 banks of 32 pins (pins 0..127), each
// bank register 4 words apart. Offsets: OUT +0x00, OUT_CLR +0x20, OUT_SET
// +0x40, IN +0x60, OE +0x80, OE_CLR +0xA0, OE_SET +0xC0 (medium confidence,
// msm8909 IP-family table).

pub const FAST_OUT: usize = 0x00;
pub const FAST_OUT_CLR: usize = 0x20;
pub const FAST_OUT_SET: usize = 0x40;
pub const FAST_IN: usize = 0x60;
pub const FAST_OE: usize = 0x80;

/// Bank index for `pin`, if the pin has a fast-GPIO bit (pins 0..127).
#[inline]
pub fn bank_of(pin: u32) -> Option<(usize, u32)> {
    if pin >= 128 {
        None
    } else {
        Some(((pin / 32) as usize, pin % 32))
    }
}

/// Drive `pin` through the atomic set/clear aliases (no read-modify-write).
pub fn fast_set_output(pin: u32, high: bool) {
    if let Some((bank, bit)) = bank_of(pin) {
        let off = FAST_GPIO_BASE + if high { FAST_OUT_SET } else { FAST_OUT_CLR } + bank * 4;
        // SAFETY: inside the TLMM block, Device memory; write-1-to-set/clear.
        unsafe { super::write32(BASE + off, 1 << bit) };
    }
}

/// Read one bank of the fast input view.
pub fn fast_input(bank: usize) -> u32 {
    // SAFETY: inside the TLMM block, Device memory.
    unsafe { read32(BASE + FAST_GPIO_BASE + FAST_IN + bank * 4) }
}

/// Configure the UART4 pads: function, pull and drive.
///
/// `func` is the board's TLMM function number; pass
/// [`UART4_FUNC_UNVERIFIED`] if you have nothing better. TX gets no pull,
/// RX gets a pull-up (a floating RX pad idles low and every byte looks like a
/// break); the drive code is 3 (`[U]`, mid-range).
pub fn uart4_pins(func: u8) {
    set_function(UART4_TX_PIN, func);
    set_pull(UART4_TX_PIN, Pull::None);
    set_drive(UART4_TX_PIN, 3);
    set_function(UART4_RX_PIN, func);
    set_pull(UART4_RX_PIN, Pull::Up);
    set_drive(UART4_RX_PIN, 3);
}
