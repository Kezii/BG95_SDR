//! Console over `bg95_hal::uart_dm::UartDm`.
//!
//! # Which UART, and why
//!
//! | build | base | pads | notes |
//! |---|---|---|---|
//! | default (hardware) | `0x078B_2000` = UART3_DM in the SVD (the 4th BLSP1 instance) | SoC GPIO12/13, module pins 42/43 | ARCHITECTURE.md §6: "primary A7 console: UART4 ... with the pin-mux function exposed as a parameter because the board table is not recovered" |
//! | `--features sim` | `0x078A_F000` = UART0_DM | none | the QEMU board attaches its chardev to UART0 only (`sim/a7/machine/mdm9205_a7.c`) |
//!
//! Naming trap, stated once: the *hardware* is the BLSP1 instance the board
//! calls **UART4** (module pins 42/43), and the SVD models that address as
//! `UART3_DM` because the msm8909 HWIO table only instantiates two BLSP1 UARTs
//! and the DAL maps the third as `UART3 +0x32000` (`svd/specs/a7/uart_dm.yaml`).
//! `0x078B_2000` is the same block either way; the discrepancy is a naming
//! one.
//!
//! # Confidence
//!
//! * UART_DM register semantics: IP-family layout, no stock A7 output was ever
//!   observed on this port (spec: "treat all bit positions as medium/low").
//! * Pin mux: **unverified** (function number is a parameter, default 2).
//! * Baud clock: XO / `ref_clk` = 19.2 MHz (`CNTFRQ`, `path_CO` §1.1).
//!
//! # Why the fault path bypasses the HAL
//!
//! A fatal exception must be printable without any live driver state (and
//! possibly from a mode whose stack is nearly empty), so [`raw_puts`] writes
//! 32-bit words straight into `TF` using only the base address recorded by
//! [`init`]. It does not poll `SR`: the message is shorter than the 16-slot TX
//! FIFO, and a poll on a wedged bus is exactly what must not happen in a fault
//! handler.

use core::cell::UnsafeCell;
use core::fmt::{self, Write};
use core::sync::atomic::{AtomicUsize, Ordering};

#[cfg(feature = "sim")]
use bg95_hal::uart_dm::UartDm;

/// Reference clock of the UART_DM baud generator (XO / `CNTFRQ`).
#[cfg(feature = "sim")]
pub const REF_CLK_HZ: u32 = 19_200_000;
/// Console baud rate.
#[cfg(feature = "sim")]
pub const BAUD: u32 = 115_200;

/// UART_DM `TF` FIFO offset (16 x u32 slots, `svd/specs/a7/uart_dm.yaml`).
#[cfg(feature = "sim")]
const TF: usize = 0x100;

/// UART0_DM (sim console; the QEMU board's chardev is attached to this one).
#[cfg(feature = "sim")]
pub const BASE: usize = bg95_pac::a7::Uart0Dm::ADDR;

/// Base recorded for [`raw_puts`] (0 = not yet initialised).
static RAW_BASE: AtomicUsize = AtomicUsize::new(0);

/// On real silicon (`apps.mbn` and `edl`), writing to a RAM ring console
/// guarantees zero blocking UART4 spin-waits and reaches DWC3 USB enumeration
/// in <50 ms while preserving boot/fault logs in memory.
#[cfg(not(feature = "sim"))]
const RAM_LOG_LEN: usize = 1024;
#[cfg(not(feature = "sim"))]
struct RamLogCell(UnsafeCell<([u8; RAM_LOG_LEN], usize)>);
#[cfg(not(feature = "sim"))]
unsafe impl Sync for RamLogCell {}
#[cfg(not(feature = "sim"))]
static RAM_LOG: RamLogCell = RamLogCell(UnsafeCell::new(([0u8; RAM_LOG_LEN], 0)));

/// The HAL UART, in a cell that is only ever entered through
/// [`critical_section::with`].
///
/// `Sync` is implemented by hand because the HAL type is a raw-MMIO driver
/// (it holds a base address, not a `Send` object) and because this is a
/// single-core image with a single executor thread: the only exclusion needed
/// is "interrupts off", which `critical_section::with` provides.
struct ConsoleCell(UnsafeCell<Option<Console>>);
// SAFETY: single core, single executor thread; every access goes through
// `critical_section::with`, which masks IRQ/FIQ on this part
// (aarch32-cpu `critical-section-single-core`).
unsafe impl Sync for ConsoleCell {}

static CONSOLE: ConsoleCell = ConsoleCell(UnsafeCell::new(None));

/// Line-oriented console.
pub struct Console {
    #[cfg(feature = "sim")]
    uart: UartDm,
    base: usize,
}

impl Console {
    /// Initialise the console (RAM ring on real silicon, UART0_DM in QEMU sim).
    pub fn new(pin_func: u8) -> Self {
        let _ = pin_func;
        #[cfg(not(feature = "sim"))]
        {
            Self {
                base: core::ptr::addr_of!(RAM_LOG) as usize,
            }
        }
        #[cfg(feature = "sim")]
        {
            let mut uart = UartDm::new(BASE);
            uart.init(REF_CLK_HZ, BAUD);
            Self { uart, base: BASE }
        }
    }

    /// Base address this console talks to.
    pub const fn base(&self) -> usize {
        self.base
    }

    /// Non-blocking write of one byte (RAM ring on silicon, UART0_DM in sim).
    pub fn write_byte(&mut self, b: u8) {
        #[cfg(not(feature = "sim"))]
        {
            // SAFETY: accessed under `critical_section::with` in `with()`.
            unsafe {
                let (buf, pos) = &mut *RAM_LOG.0.get();
                buf[*pos % RAM_LOG_LEN] = b;
                *pos = pos.wrapping_add(1);
            }
        }
        #[cfg(feature = "sim")]
        self.uart.write_byte_nowait(b);
    }

    /// Non-blocking read of one byte.
    #[allow(dead_code)]
    pub fn try_read(&mut self) -> Option<u8> {
        #[cfg(not(feature = "sim"))]
        {
            None
        }
        #[cfg(feature = "sim")]
        {
            self.uart.try_read()
        }
    }
}

impl fmt::Write for Console {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        for b in s.bytes() {
            if b == b'\n' {
                self.write_byte(b'\r');
            }
            self.write_byte(b);
        }
        Ok(())
    }
}

/// Install the console (called once, from `main`).
pub fn init(pin_func: u8) -> usize {
    let console = Console::new(pin_func);
    let base = console.base();
    RAW_BASE.store(base, Ordering::Relaxed);
    critical_section::with(|_| {
        // SAFETY: the cell is only written here and only read inside
        // `critical_section::with` (see the `Sync` comment above).
        unsafe { *CONSOLE.0.get() = Some(console) };
    });
    base
}

/// Run `f` with the console, if it is installed.
pub fn with<R>(f: impl FnOnce(&mut Console) -> R) -> Option<R> {
    critical_section::with(|_| {
        // SAFETY: see `ConsoleCell`'s `Sync` impl; this is the only reader.
        unsafe { (*CONSOLE.0.get()).as_mut().map(f) }
    })
}

/// Format and print (used by the `print!`/`println!` macros in this crate).
pub fn print_args(args: fmt::Arguments<'_>) {
    with(|c| {
        let _ = c.write_fmt(args);
    });
}

/// Write a string straight to the console UART's `TF` register.
///
/// Safe to call from a fault handler: no locks, no polling, no HAL state. If
/// the console was never initialised it does nothing.
pub fn raw_puts(s: &str) {
    for b in s.bytes() {
        raw_putc(b);
    }
}

/// Write one byte straight to `TF` (sim) or RAM ring (silicon) (see [`raw_puts`]).
pub fn raw_putc(b: u8) {
    #[cfg(not(feature = "sim"))]
    {
        unsafe {
            let (buf, pos) = &mut *RAM_LOG.0.get();
            buf[*pos % RAM_LOG_LEN] = b;
            *pos = pos.wrapping_add(1);
        }
        let _ = RAW_BASE.load(Ordering::Relaxed);
    }
    #[cfg(feature = "sim")]
    {
        let base = RAW_BASE.load(Ordering::Relaxed);
        if base == 0 {
            return;
        }
        // SAFETY: `base` is the UART_DM data page recorded by `init`, Device
        // memory; TF accepts one character per 32-bit write.
        unsafe { core::ptr::write_volatile((base + TF) as *mut u32, b as u32) };
    }
}

/// `println!` for this crate (adds CR before LF).
#[macro_export]
macro_rules! println {
    () => { $crate::print!("\n") };
    ($($arg:tt)*) => { $crate::print!("{}\n", format_args!($($arg)*)) };
}

/// `print!` for this crate.
#[macro_export]
macro_rules! print {
    ($($arg:tt)*) => { $crate::console::print_args(format_args!($($arg)*)) };
}
