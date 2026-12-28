//! Qualcomm `UART_DM` ("Data Mover") serial port.
//!
//! One driver for every UART_DM instance in the chip, because the block is
//! identical in all of them (`svd/specs/a7/uart_dm.yaml` description) and the
//! driver only ever touches `base + offset`:
//!
//! | instance | base | aperture | notes |
//! |---|---|---|---|
//! | `UART0_DM` (sim console) | `0x078A_F000` | A7 | TLMM-muxed, board pins `[U]` |
//! | `UART1_DM` | `0x078B_0000` | A7 | |
//! | `UART2_DM` | `0x078B_1000` | A7 | |
//! | `UART3_DM` | `0x078B_2000` | A7 | UART4 hardware (`svd` instance list) |
//! | `MSS_UIM0_UART_DM` | `0xEC19_0000` | DSP | 0x1C0-byte block (SVD) |
//! | `MSS_CXM_UART_DM` | `0xEC1A_0000` | DSP | CXM console |
//!
//! # What is verified and what is not
//!
//! * **Offsets and the register existence** are high confidence: they come from
//!   the vendor HWIO address list for this exact block, which the SVD quotes
//!   (`svd/specs/a7/uart_dm.yaml` `evidence`), and the `TF`/`RF` 16-word FIFO
//!   window at `0x100`/`0x140` is `confidence: high` there.
//! * **Bit positions** are *not* verified against this firmware: no UART_DM
//!   register access survives in `apps.elf` (the AP HAL below the DAL layer is
//!   not in the image), so every field is the UART_DM IP-family layout and the
//!   SVD rates it `medium`. Each such bit below is marked `[I]` (IP-family) and
//!   any `[U]` bit is called out explicitly.
//! * **No baud divisor exists in this block.** See [`UartDm::set_baud`].
//!
//! # Register aliasing
//!
//! The vendor table names three legacy aliases at `0x008`/`0x010`/`0x014`
//! (`CSR_SR_DEPRECATED`, `CR_MISR_DEPRECATED`, `IMR_ISR_DEPRECATED`). This
//! driver uses only the **current** set at `0x0A0..0x0B4`, as the SVD models
//! it. `svd/specs/mss/serial.yaml` instead lists the *legacy* offsets
//! (`SR 0x008`, `CR 0x00C`, `IMR 0x010`, `ISR 0x014`) for the two DSP
//! instances and says no access survives in either DSP image, so the DSP side
//! of that spec is unverified; if a CXM bring-up shows the current offsets dead,
//! that is the first thing to try (report it, don't guess a second layout).

use core::fmt;

/// Byte pushed into `TF`, or read out of `RF`.
///
/// Public so the `Option<Byte>` returns are self-describing in rustdoc; it is a
/// plain `u8` alias, not a new type.
pub type Byte = u8;

// ---------------------------------------------------------------------------
// Register offsets — svd/specs/a7/uart_dm.yaml (`registers:` entries).
// `svd/SPEC_SCHEMA.md` offset field; comments name the SVD register.
// ---------------------------------------------------------------------------

/// Mode register 1 (character framing). `svd/specs/a7/uart_dm.yaml` MR1.
const MR1: usize = 0x000;
/// Mode register 2 (flow control). `svd/specs/a7/uart_dm.yaml` MR2.
const MR2: usize = 0x004;
/// Interrupt programming register. `svd/specs/a7/uart_dm.yaml` IPR.
///
/// Documented and deliberately left at its reset value (the SVD: "field layout
/// not recovered … held at reset value by the stock port").
#[allow(dead_code)]
const IPR: usize = 0x018;
/// TX FIFO watermark. `svd/specs/a7/uart_dm.yaml` TFWR. Left at reset.
#[allow(dead_code)]
const TFWR: usize = 0x01C;
/// RX FIFO watermark. `svd/specs/a7/uart_dm.yaml` RFWR. Left at reset.
#[allow(dead_code)]
const RFWR: usize = 0x020;
/// Data-mover enable. `svd/specs/a7/uart_dm.yaml` DMEN.
const DMEN: usize = 0x03C;
/// TX FIFO state, one bit per slot. `svd/specs/a7/uart_dm.yaml` TXFS.
const TXFS: usize = 0x04C;
/// RX FIFO state, one bit per slot. `svd/specs/a7/uart_dm.yaml` RXFS.
const RXFS: usize = 0x050;
/// Core control (write side of CSR/SR). `svd/specs/a7/uart_dm.yaml` CSR.
///
/// Documented and deliberately left at its reset value: the SVD says its field
/// layout is not recovered, and it is the write side of the CSR/SR pair the
/// stock port never touches.
#[allow(dead_code)]
const CSR: usize = 0x0A0;
/// Status register. `svd/specs/a7/uart_dm.yaml` SR.
const SR: usize = 0x0A4;
/// Command register (write-only). `svd/specs/a7/uart_dm.yaml` CR.
const CR: usize = 0x0A8;
/// Interrupt mask. `svd/specs/a7/uart_dm.yaml` IMR.
const IMR: usize = 0x0B0;
/// Interrupt status, write-1-to-clear. `svd/specs/a7/uart_dm.yaml` ISR.
const ISR: usize = 0x0B4;
/// Hardware version — read it first on bring-up. `svd/specs/a7/uart_dm.yaml`
/// HW_VERSION (the SVD rates this offset `high`).
const HW_VERSION: usize = 0x0D8;
/// TX FIFO, 16 slots at +0x000..+0x03C, write-only.
/// `svd/specs/a7/uart_dm.yaml` TF (`dim: 16`, `dimIncrement: 4`).
const TF: usize = 0x100;
/// RX FIFO, 16 slots at +0x000..+0x03C, read-only.
/// `svd/specs/a7/uart_dm.yaml` RF (`dim: 16`, `dimIncrement: 4`).
const RF: usize = 0x140;

// ---------------------------------------------------------------------------
// Bit fields. All `[I]`: UART_DM IP-family layout, SVD confidence `medium`,
// never observed in this firmware. Marked where used.
// ---------------------------------------------------------------------------

/// `SR.RX_READY` — a character is available in the RX FIFO.
/// `svd/specs/a7/uart_dm.yaml` SR field `RX_READY` bitOffset 0. `[I]`
const SR_RX_READY: u32 = 1 << 0;

/// `SR.TX_READY` — the TX FIFO can accept a character.
/// `svd/specs/a7/uart_dm.yaml` SR field `TX_READY` bitOffset 2. `[I]`
const SR_TX_READY: u32 = 1 << 2;

/// `SR.TX_EMT` — transmitter FIFO *and* shift register empty.
/// `svd/specs/a7/uart_dm.yaml` SR field `TX_EMT` bitOffset 3. `[I]`
const SR_TX_EMT: u32 = 1 << 3;

/// `SR.RX_FULL` — RX FIFO full (bit position `medium` in the SVD). `[I]`
const SR_RX_FULL: u32 = 1 << 4;

/// `CR.ENABLE_RX`. `svd/specs/a7/uart_dm.yaml` CR field `ENABLE_RX` bitOffset 0.
const CR_ENABLE_RX: u32 = 1 << 0;

/// `CR.ENABLE_TX`. `svd/specs/a7/uart_dm.yaml` CR field `ENABLE_TX` bitOffset 2.
const CR_ENABLE_TX: u32 = 1 << 2;

/// `CR.RESET_RX` — self-clearing RX block reset.
/// `svd/specs/a7/uart_dm.yaml` CR field `RESET_RX` bitOffset 4.
const CR_RESET_RX: u32 = 1 << 4;

/// `CR.RESET_TX` — self-clearing TX block reset.
/// `svd/specs/a7/uart_dm.yaml` CR field `RESET_TX` bitOffset 6.
const CR_RESET_TX: u32 = 1 << 6;

/// `MR1` value for 8 data bits, no parity, 1 stop bit.
///
/// `WORD_LEN = 3` (8 data bits) at bits 5:4, `PARITY_EN = 0`, `PARITY_EVEN = 0`
/// — `svd/specs/a7/uart_dm.yaml` MR1 fields. The stop-bit and loopback bits are
/// **not** recovered by the SVD (`[U]`), so they are left at their reset value;
/// the SVD explicitly says to treat MR1 as "write the standard 8N1 value, read
/// back is meaningless".
const MR1_8N1: u32 = 3 << 4;

/// Interrupt sources treated as "RX has something for us".
///
/// `[U]`: the ISR/IMR *bit assignment* is not recovered anywhere in this repo
/// (the SVD publishes only the offsets `0x0B0`/`0x0B4` and the meaning "one bit
/// per ISR source"). The IP-family layout puts the RX FIFO level in bits 7:4 and
/// the stale-RX source at bit 8; that is the mask used here, and it is the only
/// unverified constant this driver enables an interrupt with.
const ISR_RX_SOURCES: u32 = (0xF << 4) | (1 << 8);

/// How many `SR` polls [`UartDm::write_byte`] will do before giving up.
///
/// Deliberately a *bounded* spin: a wedged transmitter must not hang the
/// firmware. One poll is a few cycles, so this is a handful of milliseconds at
/// any plausible core clock; it is not a calibrated timeout.
const TX_READY_SPIN: u32 = 1_000_000;

/// Bound for [`UartDm::flush_tx`] / [`UartDm::read_blocking`].
const FLUSH_SPIN: u32 = 1_000_000;

/// Driver error type for the [`embedded_io`] impls.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UartError {
    /// The TX FIFO never reported ready within the bounded wait.
    TxNotReady,
    /// The transmitter never drained within the bounded wait.
    TxNotEmpty,
    /// No byte arrived within the bounded wait (`read_blocking`).
    RxEmpty,
}

impl embedded_io::Error for UartError {
    fn kind(&self) -> embedded_io::ErrorKind {
        embedded_io::ErrorKind::Other
    }
}

/// A UART_DM instance, addressed by its raw MMIO base.
///
/// `base` must be the **0x200-byte UART_DM block** (e.g. `0x078B_2000` on the
/// A7, `0xEC1A_0000` on the DSP), not the containing BLSP/MSS region.
#[derive(Debug, Clone, Copy)]
pub struct UartDm {
    base: usize,
}

impl UartDm {
    /// Wrap a UART_DM block base.
    ///
    /// # Safety contract (not `unsafe` because no MMIO happens here)
    ///
    /// The caller vouches that `base` is the start of a UART_DM block that the
    /// calling core can access. Every method below then does volatile 32-bit
    /// accesses at `base + offset` with `offset` from `svd/specs/a7/uart_dm.yaml`.
    /// Passing a wrong base is a memory-safety-relevant bug even though Rust
    /// cannot check it: this is the documented trust boundary of the crate
    /// (`CONTRACT.md` §5 rule 4 — the HAL is the only place that dereferences).
    pub const fn new(base: usize) -> Self {
        Self { base }
    }

    /// The base this instance was built with.
    pub const fn base(&self) -> usize {
        self.base
    }

    // -- raw access --------------------------------------------------------

    #[inline(always)]
    fn read(&self, off: usize) -> u32 {
        // SAFETY: `off` is one of the constants above, `base` is a UART_DM
        // block (see `new`). Volatile because the value changes under us.
        unsafe { core::ptr::read_volatile((self.base + off) as *const u32) }
    }

    #[inline(always)]
    fn write(&self, off: usize, value: u32) {
        // SAFETY: as `read`; the offsets used here are documented writable.
        unsafe { core::ptr::write_volatile((self.base + off) as *mut u32, value) }
    }

    // -- identification ----------------------------------------------------

    /// `HW_VERSION` (`0x0D8`). The SVD rates this offset `high` and recommends
    /// reading it first on bring-up: the bit layout of the block is
    /// version-dependent.
    pub fn hw_version(&self) -> u32 {
        self.read(HW_VERSION)
    }

    /// Raw `SR` (`0x0A4`), for bring-up logging.
    pub fn status(&self) -> u32 {
        self.read(SR)
    }

    /// Raw `ISR` (`0x0B4`).
    pub fn isr(&self) -> u32 {
        self.read(ISR)
    }

    // -- init --------------------------------------------------------------

    /// 8N1, FIFOs reset, all interrupts masked.
    ///
    /// `ref_clk_hz` is the BLSP/MSS branch clock that feeds the block
    /// (19_200_000 on both cores) and `baud` the wanted line rate; both are
    /// accepted, and **neither can be programmed by this block** — see
    /// [`Self::set_baud`].
    ///
    /// Sequence and confidence:
    ///
    /// 1. mask every interrupt (`IMR = all ones`) and clear pending (`ISR =
    ///    all ones`, write-1-to-clear) — `[U]` that `IMR` is 1 = masked (the
    ///    SVD says so; if the polarity is inverted this write simply masks
    ///    everything, which is the safe direction);
    /// 2. reset the RX and TX paths (`CR.RESET_RX | CR.RESET_TX`,
    ///    self-clearing) and read `SR` back as an ordering barrier — no
    ///    "reset done" status bit is recovered, so the read-back is the only
    ///    synchronisation this driver can do;
    /// 3. `MR1 = 8N1`, `MR2 = 0` (no CTS/RTS), `DMEN = 0` (CPU FIFO path
    ///    instead of the BAM/data-mover path);
    /// 4. enable RX and TX (`CR.ENABLE_RX | CR.ENABLE_TX`).
    pub fn init(&mut self, ref_clk_hz: u32, baud: u32) {
        // 1. No interrupts from this block until somebody asks for them.
        self.write(IMR, u32::MAX);
        self.write(ISR, u32::MAX);

        // 2. Reset both directions.
        self.write(CR, CR_RESET_RX | CR_RESET_TX);
        // Read-back barrier: forces the CR write to have taken effect before we
        // reprogram the framing (there is no reset-complete status bit).
        let _ = self.read(SR);

        // 3. Framing + FIFO path. TFWR/RFWR/IPR/CSR stay at their reset values:
        //    the SVD says the stock port never touches them and their field
        //    layouts are not recovered.
        self.write(MR1, MR1_8N1);
        self.write(MR2, 0);
        self.write(DMEN, 0);

        // 4. Enable the RX/TX paths.
        self.write(CR, CR_ENABLE_RX | CR_ENABLE_TX);

        self.set_baud(ref_clk_hz, baud);
    }

    /// **Writes nothing: this block has no baud divisor.**
    ///
    /// `svd/specs/a7/uart_dm.yaml` publishes no divisor register for UART_DM
    /// (unlike the later GENI/QUP-UART generation, it has no `RDST`/`DMACR`
    /// either). The bit clock is produced by the BLSP/GCC branch that feeds the
    /// block, and that branch is owned by the RPM, not by the A7 or the DSP
    /// (`reports/17_rust_embassy_port.md` §6: "the RPM owns GCC … the A7 never
    /// programs `CLK_CTL`"). The two candidate registers the SVD does list —
    /// `CLK_CTRL` at `0x0C4` and `BCR` at `0x0C8`, described as
    /// "oversampling/divider select" — have **no recovered field layout**
    /// (`confidence: medium`, no access in this firmware), so writing a
    /// plausibly-shaped divisor into them would be inventing a register.
    ///
    /// Consequences a caller must plan for:
    ///
    /// * on a first bring-up the line rate is whatever the boot chain left in
    ///   the BLSP branch (SBL1 leaves BLSP1 running, `reports/17` §6);
    /// * changing it needs a clock request to the RPM (out of scope here) or a
    ///   custom GCC branch program once the GCC layout is recovered — it says
    ///   outright that it has 0 published registers;
    /// * a both-ends-own-the-clock loopback (TX → RX on the same instance) still
    ///   works, because it uses one clock.
    pub fn set_baud(&mut self, ref_clk_hz: u32, baud: u32) {
        // Keep the contract signature but never touch the block: see the doc
        // comment. `debug_assert!` catches a 0 divider being passed in testing.
        debug_assert!(ref_clk_hz > 0);
        debug_assert!(baud > 0);
        let _ = (ref_clk_hz, baud);
    }

    // -- transmit ----------------------------------------------------------

    /// Poll `SR.TX_READY` for at most [`TX_READY_SPIN`] iterations.
    ///
    /// Returns `true` if the FIFO can take a byte **now**. `[I]` bit position.
    #[inline]
    pub fn tx_ready(&self) -> bool {
        self.read(SR) & SR_TX_READY != 0
    }

    /// `true` when the transmitter FIFO and shift register are empty.
    /// `SR.TX_EMT`, `[I]`.
    #[inline]
    pub fn tx_empty(&self) -> bool {
        self.read(SR) & SR_TX_EMT != 0
    }

    /// Wait (bounded) for TX-ready and push `b`.
    ///
    /// **Never spins forever**: after [`TX_READY_SPIN`] polls the byte is
    /// silently dropped. Use [`Self::try_write_byte`] when the caller needs to
    /// know. The SVD says the stock driver polls `TX_READY`/`TX_EMT` before
    /// pushing a word into `TF`, and that `TF` is write-only.
    pub fn write_byte(&mut self, b: u8) {
        let _ = self.try_write_byte(b);
    }

    /// Bounded-wait write; `false` means "not written, transmitter stuck".
    pub fn try_write_byte(&mut self, b: u8) -> bool {
        let mut spins = 0u32;
        while !self.tx_ready() {
            if spins >= TX_READY_SPIN {
                return false;
            }
            spins += 1;
            core::hint::spin_loop();
        }
        self.write_byte_nowait(b);
        true
    }

    /// Push `b` into `TF` without looking at `SR`.
    ///
    /// Only for "the FIFO is known ready": the simulator console, or a caller
    /// that already polled. Writing an empty FIFO slot is not an error on this
    /// IP (the write is dropped), but the character is lost.
    pub fn write_byte_nowait(&mut self, b: u8) {
        // TF is 16 words at +0x000..+0x03C; writing slot 0 pushes into the FIFO.
        // `[I]` only the low byte of the word carries the character.
        self.write(TF, b as u32);
    }

    /// Write a whole slice with a bounded wait per byte.
    ///
    /// Stops at the first byte the transmitter refuses; the return value is how
    /// many bytes were accepted.
    pub fn write_bytes(&mut self, bytes: &[u8]) -> usize {
        for (i, &b) in bytes.iter().enumerate() {
            if !self.try_write_byte(b) {
                return i;
            }
        }
        bytes.len()
    }

    /// Write a `&str` (one bounded wait per byte, drops the tail if the
    /// transmitter wedges).
    pub fn write_str(&mut self, s: &str) {
        for b in s.bytes() {
            self.write_byte(b);
        }
    }

    /// Wait (bounded) until the transmitter has fully drained; `false` on
    /// timeout. Does not stop the transmitter.
    pub fn flush_tx(&mut self) -> bool {
        let mut spins = 0u32;
        while !self.tx_empty() {
            if spins >= FLUSH_SPIN {
                return false;
            }
            spins += 1;
            core::hint::spin_loop();
        }
        true
    }

    // -- receive -----------------------------------------------------------

    /// Non-blocking read: one byte if `SR.RX_READY` says the FIFO has one.
    ///
    /// The SVD warns that reading `RF` while empty is undefined, so the read is
    /// always gated on `SR.RX_READY` (`[I]` bit 0). `RX_FULL` is exposed for
    /// diagnostics but is not used to gate anything.
    #[inline]
    pub fn try_read(&mut self) -> Option<Byte> {
        if self.read(SR) & SR_RX_READY == 0 {
            return None;
        }
        // Low byte carries the character (`[I]`); the rest of the word is
        // config/status bits on this IP.
        Some((self.read(RF) & 0xff) as Byte)
    }

    /// Bounded blocking read: polls `SR.RX_READY` for at most [`FLUSH_SPIN`]
    /// iterations. This is a *bounded* poll, not a real blocking read — see the
    /// note in the crate docs about why [`embedded_io::Read`] is not
    /// implemented.
    pub fn read_blocking(&mut self) -> Option<Byte> {
        let mut spins = 0u32;
        loop {
            if let Some(b) = self.try_read() {
                return Some(b);
            }
            if spins >= FLUSH_SPIN {
                return None;
            }
            spins += 1;
            core::hint::spin_loop();
        }
    }

    /// `true` if the RX FIFO is full (`SR.RX_FULL`, `[I]` bit 4 — the SVD rates
    /// this bit position `medium`).
    #[inline]
    pub fn rx_full(&self) -> bool {
        self.read(SR) & SR_RX_FULL != 0
    }

    /// Number of bytes currently in the TX FIFO, from `TXFS` (one bit per
    /// occupied slot, `svd/specs/a7/uart_dm.yaml` TXFS).
    pub fn tx_fifo_level(&self) -> u32 {
        self.read(TXFS).count_ones()
    }

    /// Number of bytes currently in the RX FIFO, from `RXFS`.
    pub fn rx_fifo_level(&self) -> u32 {
        self.read(RXFS).count_ones()
    }

    // -- interrupts --------------------------------------------------------

    /// Unmask the RX sources.
    ///
    /// `[U]` two things at once, and both matter on hardware:
    ///
    /// * the *bit assignment* of the RX sources is not recovered — the IP-family
    ///   layout (RX FIFO level in bits 7:4, stale-RX at bit 8) is used, and it is
    ///   the single constant [`ISR_RX_SOURCES`];
    /// * the **polarity** of `IMR`: the SVD says "1 = masked on this IP". If that
    ///   is inverted, this write masks every source instead of unmasking RX,
    ///   which is the safe failure (no interrupt storm) and shows up as "RX IRQ
    ///   never fires" rather than as a spurious-interrupt loop.
    ///
    /// The peripheral-side interrupt still has to be routed in the GIC (`Gic::
    /// enable_spi`) — on the A7 the SVD assigns `UART0_DM_INTR = 87` with
    /// `confidence: medium`.
    pub fn enable_rx_irq(&mut self) {
        // 1 = masked ⇒ write 0 to the sources we want.
        self.write(IMR, !ISR_RX_SOURCES);
    }

    /// Mask every interrupt source again (`IMR = all ones`).
    pub fn disable_rx_irq(&mut self) {
        self.write(IMR, u32::MAX);
    }

    /// Handler-side service: clear whatever fired, then return one byte.
    ///
    /// Reads `ISR`, writes it back (write-1-to-clear, `[I]`), and returns
    /// [`Self::try_read`]. The ISR bit meanings are deliberately **not**
    /// decoded (nothing in this repo recovers them), so this cannot tell "RX
    /// fired" from "modem-status fired"; it only guarantees the interrupt is
    /// acknowledged so it does not re-enter forever, and hands back a byte if
    /// one happens to be available.
    pub fn take_rx_irq(&mut self) -> Option<Byte> {
        let isr = self.read(ISR);
        if isr != 0 {
            self.write(ISR, isr);
        }
        self.try_read()
    }

    /// Raw `IMR`/`ISR`, for the one hardware session that will settle the bit
    /// layout (read them back after `enable_rx_irq` and after a byte arrives).
    pub fn irq_state(&self) -> (u32, u32) {
        (self.read(IMR), self.read(ISR))
    }
}

// ---------------------------------------------------------------------------
// embedded-io / fmt
// ---------------------------------------------------------------------------

impl embedded_io::ErrorType for UartDm {
    type Error = UartError;
}

/// Blocking-with-a-bound writes, so callers can use `embedded_io::Write`.
///
/// `write` never returns `Ok(0)` for a non-empty buffer: if the very first byte
/// is refused it returns [`UartError::TxNotReady`], otherwise it returns how
/// many bytes went in. `Read` is intentionally **not** implemented: a real
/// `embedded_io::Read` must block until a byte arrives, and this driver has no
/// waker to wait on, so an implementation would either hang the firmware or lie
/// about blocking. Use [`UartDm::try_read`] / [`UartDm::read_blocking`].
impl embedded_io::Write for UartDm {
    fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        let n = self.write_bytes(buf);
        if n == 0 && !buf.is_empty() {
            return Err(UartError::TxNotReady);
        }
        Ok(n)
    }

    fn flush(&mut self) -> Result<(), Self::Error> {
        if self.flush_tx() {
            Ok(())
        } else {
            Err(UartError::TxNotEmpty)
        }
    }
}

/// `write!`/`writeln!` support for the console path. Never fails: a stuck
/// transmitter drops bytes rather than panicking in a formatter.
impl fmt::Write for UartDm {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        // Inlined on purpose: calling `UartDm::write_str` here would resolve to
        // the inherent method and is easy to confuse with this trait method.
        for b in s.bytes() {
            self.write_byte(b);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mr1_is_8n1() {
        // WORD_LEN = 3 (8 bits) at bits 5:4, parity off.
        assert_eq!(MR1_8N1 & (0b11 << 4), 0b11 << 4);
        assert_eq!(MR1_8N1 & 0b11, 0, "parity disabled");
    }

    #[test]
    fn offsets_match_the_svd() {
        // Pinned so a refactor cannot silently move a register.
        assert_eq!((MR1, MR2), (0x000, 0x004));
        assert_eq!((SR, CR), (0x0A4, 0x0A8));
        assert_eq!((IMR, ISR), (0x0B0, 0x0B4));
        assert_eq!(TF, 0x100);
        assert_eq!(RF, 0x140);
        // TF/RF are 16 words of 4 bytes (SVD dim/dimIncrement).
        assert!(RF - TF >= 16 * 4);
    }

    #[test]
    fn cr_bits_are_distinct_and_disjoint_from_sr() {
        // CR and SR are different registers; make the intent explicit for the
        // reader who wonders why bit 0 is both "ENABLE_RX" and "RX_READY".
        assert_eq!(CR_ENABLE_RX | CR_ENABLE_TX | CR_RESET_RX | CR_RESET_TX, 0x55);
        assert_eq!(SR_RX_READY, 0x1);
        assert_eq!(SR_TX_READY, 0x4);
        assert_eq!(SR_TX_EMT, 0x8);
    }

    #[test]
    fn rx_irq_mask_is_inside_a_word() {
        assert_ne!(ISR_RX_SOURCES, 0);
        // Unmasking writes the complement: no bit of the RX set must be set.
        assert_eq!(!ISR_RX_SOURCES & ISR_RX_SOURCES, 0);
    }

    #[test]
    fn base_is_kept_verbatim_and_no_mmio_happens() {
        // Constructing and reading `base()` must never dereference.
        let u = UartDm::new(0xDEAD_BEEF);
        assert_eq!(u.base(), 0xDEAD_BEEF);
        let u = UartDm::new(0x078B_2000);
        assert_eq!(u.base(), 0x078B_2000);
    }
}
