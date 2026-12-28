//! BG95-M3 / MDM9205 Cortex-A7 firmware image — rung 1 bring-up.
//!
//! What this image does, in order (each step is printed):
//!
//! 1. build the MMU tables, enable MMU + caches;
//! 2. vote the BLSP1 (UART) branch on in the APSS GCC bank *(hardware only)*;
//! 3. bring up the console UART (UART4 on the board, UART0 in the sim);
//! 4. print the banner: image base/end, CNTFRQ, MIDR, MMU map, SMEM check;
//! 5. probe the PMIC over SPMI — read-only *(hardware only)*;
//! 6. dump one line of the BIMC MPU1132 *(hardware only)*;
//! 7. init the GIC and the ARM generic timer (PPI 30), unmask IRQ;
//! 8. run three embassy tasks: a 500 ms heartbeat (which also drains the SMEM
//!    IQ ring), a UART echo, and the SMEM mailbox responder (`docs/repl_demo.md`).
//!
//! Steps 2, 5 and 6 are `#[cfg(not(feature = "sim"))]` because the QEMU board
//! models none of those blocks: GCC `0x0180_0000` and the MPU `0x0003_1000`
//! are unassigned (a read is an external abort, not zero) and the TLMM stub is
//! only the first 4 KiB page, so even the pin-mux write for GPIO12 would
//! fault.  The sim is for the entry/MMU/console path; the peripherals are
//! graded by the spec files, not by the sim.
//!
//! In the sim the GIC and QTMR are inert, so the first `Timer::after` never
//! completes: one banner and then a `wfe` hang is the expected result
//! (`sim/a7/README.md` §9).
//!
//! Non-goals (ARCHITECTURE.md §8): no AT/DIAG/EFS/USB, no RF, no PMIC rail
//! change, no DSP release, no flash.

#![no_std]
#![no_main]

mod console;
mod dsp_boot;
#[cfg(all(not(feature = "sim"), not(feature = "edl")))]
mod glink_rpm;
mod mmu;
#[cfg(feature = "flasher")]
mod qpic_nand;
#[cfg(all(feature = "edl", not(feature = "flasher")))]
mod rf_silicon;
#[cfg(not(feature = "flasher"))]
mod sdr_core;
#[cfg(not(feature = "edl"))]
mod smem_mbox;
#[cfg(not(feature = "flasher"))]
mod smem_ring;
mod soc;
mod start;
#[cfg(all(not(feature = "sim"), not(feature = "edl")))]
mod usb_clocks;
#[cfg(feature = "flasher")]
mod usb_flasher;
#[cfg(not(feature = "flasher"))]
mod usb_sdr;

use core::cell::UnsafeCell;

#[cfg(feature = "sim")]
use bg95_embassy_usb::regs::USB20S_EE1_IRQ;
#[cfg(not(feature = "sim"))]
use bg95_embassy_time::qtmr::{QtmrDriver, APCS_QTMR_F0_PA};
#[cfg(feature = "sim")]
use bg95_embassy_time::qtmr::{QtmrDriver, APCS_QTMR_F0_GIC_IRQ};
#[cfg(feature = "sim")]
use bg95_hal::a7::gic::{Gic, Group};
use embassy_executor::Executor;
#[cfg(not(feature = "edl"))]
use embassy_time::{Duration, Timer};

use crate::soc::tlmm;

/// GIC-400 (QGIC2) A7 base: distributor `+0x0000`, CPU interface `+0x2000`
/// (`svd/specs/a7/qgic.yaml`).
#[cfg(feature = "sim")]
const GIC_BASE: usize = 0x0B00_0000;

/// Build identity string.  A date-stamped id can be injected at build time:
/// `BG95_BUILD_ID=... cargo build --release`.
const BUILD_ID: &str = match option_env!("BG95_BUILD_ID") {
    Some(s) => s,
    None => concat!(env!("CARGO_PKG_NAME"), "-", env!("CARGO_PKG_VERSION")),
};

// The one and only embassy-time driver registration (CONTRACT.md §2.2).
// On real silicon (`apps.mbn` & `edl`, Non-Secure SVC), use polled read-only
// APCS QTimer F0 (`0x0B02_1000`, never touching Secure-only `APCS_QTMR_AC`
// `0x0B02_0040` or GIC Group 0 registers).
#[cfg(not(feature = "sim"))]
embassy_time_driver::time_driver_impl!(static DRIVER: QtmrDriver = QtmrDriver::new_polled(APCS_QTMR_F0_PA));
#[cfg(feature = "sim")]
embassy_time_driver::time_driver_impl!(static DRIVER: QtmrDriver = QtmrDriver::new_a7_apcs());

/// Advance polled Embassy timers on real silicon (`apps.mbn` & `edl`), called
/// from `usb_irq_task`.
#[cfg(not(feature = "sim"))]
pub fn poll_timer() {
    DRIVER.poll();
}

extern "C" {
    /// End of the image (last byte of .bss, after the MMU tables); link.ld.
    static __image_end: u8;
}

/// The executor must live for `'static` and be entered exactly once.
///
/// `Executor::new()` is not a `const fn` in embassy-executor 0.10, so the
/// executor is created lazily in [`executor`] and kept here.
struct ExecutorCell(UnsafeCell<Option<Executor>>);
// SAFETY: single core, single thread of execution; every access goes through
// `executor()`, which hands out the only `&'static mut` and is called once.
unsafe impl Sync for ExecutorCell {}

static EXECUTOR: ExecutorCell = ExecutorCell(UnsafeCell::new(None));

/// Get the one `&'static mut Executor`.
fn executor() -> &'static mut Executor {
    // SAFETY: the cell is written nowhere else, and `run()` is called exactly
    // once and never returns, so no second `&mut` can exist.  `UnsafeCell`
    // (not `static mut`) keeps the mutation explicit.
    unsafe {
        let slot = &mut *EXECUTOR.0.get();
        slot.get_or_insert_with(Executor::new)
    }
}

pub fn main() -> ! {
    // ---- 0. Arm EDL auto-recovery cookie BEFORE touching any MMIO -------
    // Cleared only once USB SET_CONFIGURATION(1) succeeds in `usb_sdr.rs`.
    dsp_boot::set_edl_cookie(true);

    // ---- 1. MMU ---------------------------------------------------------
    let mmu_info = mmu::init();

    // ---- 2. console (RAM ring on real silicon -> <50 ms to USB; UART0 in sim)
    let uart_base = console::init(tlmm::UART4_FUNC_UNVERIFIED);

    // ---- 4. banner ------------------------------------------------------
    let image_end = core::ptr::addr_of!(__image_end) as usize;
    let cntfrq = mmu::cntfrq();
    let midr = mmu::midr();

    println!();
    println!("bg95-a7: Rust firmware for the MDM9205 Cortex-A7");
    println!("  build      {}", BUILD_ID);
    println!(
        "  image      base {:#010x}  end {:#010x}  size {} KiB  (entry _start)",
        mmu::IMAGE_BASE,
        image_end,
        (image_end - mmu::IMAGE_BASE) / 1024
    );
    println!(
        "  core       MIDR {:#010x}  CNTFRQ {} Hz ({})",
        midr,
        cntfrq,
        if cntfrq == 19_200_000 { "XO 19.2 MHz" } else { "unexpected" }
    );
    println!(
        "  mmu        L1 {:#010x}  1MiB sections: dev {}  ddr {}  L2 smem pages {}",
        mmu_info.l1_pa, mmu_info.device_sections, mmu_info.normal_sections, mmu_info.smem_pages
    );
    #[cfg(feature = "edl")]
    {
        println!(
            "  edl        volatile SRAM mode  OCIMEM IPC 0x08610000  DSP 0x08620000  log {:#010x}",
            uart_base
        );
    }
    #[cfg(not(feature = "edl"))]
    {
        // Three-clause MMU self-check of the SMEM window: the usable base, the
        // 0x4c000 hole (must be *unmapped*: it is the measured A7 reset trap), and
        // the single 0x6d000 page the live L2 also maps.
        let smem_base_ok = matches!(mmu::translate(mmu::SMEM_VA),
            Some(t) if t.pa == mmu::SMEM_PA && t.is_device() && t.is_xn());
        let smem_hole_unmapped = mmu::translate(mmu::SMEM_HOLE_VA).is_none();
        let smem_tail_ok = matches!(mmu::translate(mmu::SMEM_TAIL_VA),
            Some(t) if t.pa == mmu::SMEM_TAIL_PA);
        println!(
            "  smem       {:#010x}->{:#010x} {}  hole {:#010x} {}  {:#010x}->{:#010x} {}",
            mmu::SMEM_VA, mmu::SMEM_PA, ok(smem_base_ok),
            mmu::SMEM_HOLE_VA, if smem_hole_unmapped { "unmapped ok" } else { "MAPPED!" },
            mmu::SMEM_TAIL_VA, mmu::SMEM_TAIL_PA, ok(smem_tail_ok),
        );
        // SMEM IQ ring: the header is at SMEM+0x25d10 (live, deterministic), read
        // once here.  Uncached window, so plain volatile reads; no cache
        // maintenance.  A missing/invalid header is the expected state until the
        // DSP producer exists (issue #26).
        let ring_hdr_va = mmu::SMEM_VA + smem_ring::RING_OFF;
        // SAFETY: the MMU maps SMEM+0x25d10 as Device (L2 index 0xA5 of the
        // 0x01900000 section), which the banner's `smem` line above just checked.
        let ring_h = unsafe { smem_ring::Header::read_volatile(ring_hdr_va) };
        if ring_h.valid() {
            println!(
                "  ring       IQRN v{} off {:#07x} size {:#x} head {} tail {} seq {} ovf {} blk {} crc {:#06x} fmt {}/{}/{}kHz",
                ring_h.version,
                smem_ring::RING_OFF,
                ring_h.size,
                ring_h.head,
                ring_h.tail,
                ring_h.seq,
                ring_h.overflow,
                ring_h.block_bytes,
                ring_h.crc16,
                ring_h.sample_format(),
                ring_h.decimation(),
                ring_h.rate_khz()
            );
        } else {
            println!(
                "  ring       no valid IQRN header at {:#010x} (magic {:#010x}, head {}) - no producer",
                ring_hdr_va, ring_h.magic, ring_h.head
            );
        }

        #[cfg(feature = "sim")]
        println!("  console    UART0_DM {:#010x}  (sim: no pad mux)", uart_base);
        #[cfg(not(feature = "sim"))]
        println!("  console    RAM ring {:#010x}  (non-blocking, fast USB boot)", uart_base);

        // ---- 4b. SMEM mailbox (DSP REPL service) ----------------------------
        let mbox_req = mmu::SMEM_VA + smem_mbox::REQ_OFF;
        let mbox_rsp = mmu::SMEM_VA + smem_mbox::RSP_OFF;
        if smem_mbox::request_present(mmu::SMEM_VA) {
            let (magic, seq, ack) = smem_mbox::Responder::new(mmu::SMEM_VA).peek();
            println!(
                "  mbox       req {:#010x} rsp {:#010x}  magic {:#010x} (D7RQ) seq {} ack {} ready",
                mbox_req, mbox_rsp, magic, seq, ack
            );
        } else {
            println!(
                "  mbox       req {:#010x} rsp {:#010x}  no D7RQ request (no DSP producer yet)",
                mbox_req, mbox_rsp
            );
        }
    }

    // ---- 5. Timer + DWC3 USB event mode ---------------------------------
    #[cfg(not(feature = "sim"))]
    {
        // Non-Secure SVC mode (`apps.mbn` after TZ or `edl` after XBL_SEC):
        // Keep boot 100% NS-safe by polling `APCS_QTMR_F0` (`0x0B02_1000`, RO)
        // and `DWC3 GEVNTCOUNT(0)` directly — zero writes to Secure-only
        // `APCS_QTMR_AC` (`0x0B02_0040`) or GIC Group 0 registers.
        DRIVER.init();
        println!("  irq        NS-safe polled mode (QTMR 0x0B021000 RO + DWC3 GEVNTCOUNT0)");
    }
    #[cfg(feature = "sim")]
    {
        let mut gic = Gic::new(GIC_BASE);
        // QEMU `mdm9205-a7` instantiates arm_gic with `has-security-extensions = false`,
        // so Group 0 (GICD_CTLR bit 0) enables interrupt delivery.
        gic.init_group(Group::Secure);
        DRIVER.init();
        gic.enable_spi(APCS_QTMR_F0_GIC_IRQ);
        gic.enable_spi(USB20S_EE1_IRQ);
        println!(
            "  irq        GIC {:#010x}  APCS QTMR SPI {} + DWC3 USB SPI {} enabled",
            GIC_BASE, APCS_QTMR_F0_GIC_IRQ, USB20S_EE1_IRQ
        );
    }

    // Unmask IRQ only in QEMU sim (real silicon runs NS-safe polled mode).
    #[cfg(feature = "sim")]
    unsafe {
        aarch32_cpu::interrupt::enable()
    };

    println!("  tasks      usb_sdr (DWC3 EP0/Bulk), heartbeat 500 ms");
    println!();

    // ---- 8. embassy -----------------------------------------------------
    executor().run(|spawner| {
        #[cfg(feature = "flasher")]
        usb_flasher::init_and_spawn(&spawner);
        #[cfg(not(feature = "flasher"))]
        usb_sdr::init_and_spawn(&spawner);
        #[cfg(not(feature = "edl"))]
        {
            match heartbeat() {
                Ok(token) => spawner.spawn(token),
                Err(_) => println!("! heartbeat task could not be spawned"),
            }
            match echo() {
                Ok(token) => spawner.spawn(token),
                Err(_) => println!("! echo task could not be spawned"),
            }
            match mbox() {
                Ok(token) => spawner.spawn(token),
                Err(_) => println!("! mbox task could not be spawned"),
            }
        }
    })
}

/// 500 ms heartbeat task.
///
/// NOTE: Does NOT construct `smem_ring::Consumer` or touch `IQRN.tail`;
/// `usb_rx_stream_task` is the sole consumer of the DSP->A7 SMEM `IQRN` ring.
#[cfg(not(feature = "edl"))]
#[embassy_executor::task]
async fn heartbeat() {
    let mut ticks: u32 = 0;
    loop {
        Timer::after(Duration::from_millis(500)).await;
        ticks = ticks.wrapping_add(1);
        println!("hb {}", ticks);
    }
}

/// Poll the console UART and echo what arrives.
#[cfg(not(feature = "edl"))]
#[embassy_executor::task]
async fn echo() {
    loop {
        match console::with(|c| c.try_read()).flatten() {
            Some(b'\r') => println!(),
            Some(b) => {
                console::with(|c| c.write_byte(b));
            }
            None => {}
        }
        Timer::after(Duration::from_millis(10)).await;
    }
}

/// Answer SMEM mailbox requests from the DSP (`docs/repl_demo.md` §2/§3/§5).
///
/// Polled every 10 ms, and once *before* the first `await` so a request that
/// is already in place is answered the moment the executor starts (that is
/// what `run_sim.sh --mbox-demo` relies on, since the sim's timer never fires).
/// One `mbox:` line per request.
#[cfg(not(feature = "edl"))]
#[embassy_executor::task]
async fn mbox() {
    let mut responder = smem_mbox::Responder::new(mmu::SMEM_VA);
    loop {
        if let Some(ev) = responder.poll() {
            // The payload is ASCII in every op except none; fall back to a
            // marker if a future op ever puts binary there.
            let data = &ev.data[..ev.len as usize];
            let text = core::str::from_utf8(data).unwrap_or("<binary>");
            println!(
                "mbox: op={} seq={} status={} arg0={:#010x} arg1={:#010x} len={} data=\"{}\"",
                ev.op, ev.seq, ev.status, ev.arg0, ev.arg1, ev.len, text
            );
        }
        Timer::after(Duration::from_millis(10)).await;
    }
}

// ---------------------------------------------------------------------------
// Exception entry points (called from src/start.rs)
// ---------------------------------------------------------------------------

/// IRQ dispatcher.  Runs in IRQ mode on the IRQ stack, IRQ masked.
///
/// The GIC is the only source: ack, dispatch by id, EOI.  PPI 30 is the
/// generic-timer interrupt that drives `embassy-time`.
pub fn irq_dispatch() {
    #[cfg(not(feature = "sim"))]
    {
        // NS-safe polled mode on real silicon (`apps.mbn` & `edl`); IRQs stay masked.
    }
    #[cfg(feature = "sim")]
    {
        // The GIC is a plain base-address driver, so constructing it here is free.
        let mut gic = Gic::new(GIC_BASE);
        let irq = gic.ack();
        if irq >= 1020 {
            // 1020-1023: spurious / no pending interrupt. Nothing to EOI.
            return;
        }
        if irq == APCS_QTMR_F0_GIC_IRQ {
            DRIVER.on_interrupt();
        }
        if irq == USB20S_EE1_IRQ {
            usb_sdr::on_dwc3_irq();
        }
        gic.eoi(irq);
    }
}

/// FIQ dispatcher (nothing is routed to FIQ: GICC_CTLR.FIQEn is 0).
pub fn fiq_dispatch() {}

/// Fatal exception: print and stop.  Uses the lock-free raw UART path so it
/// works from any mode with any stack state.
pub fn fault(kind: u32, far: u32, fsr: u32) -> ! {
    let what = match kind {
        1 => "undefined instruction",
        2 => "svc",
        3 => "prefetch abort",
        4 => "data abort",
        _ => "exception",
    };
    console::raw_puts("\r\n!! EXCEPTION ");
    console::raw_puts(what);
    console::raw_puts("  far=");
    raw_hex(far);
    console::raw_puts("  fsr=");
    raw_hex(fsr);
    console::raw_puts("  halted\r\n");
    #[cfg(not(feature = "sim"))]
    crate::dsp_boot::reboot_warm(true);
    loop {
        core::hint::spin_loop();
    }
}

/// Panic handler: print and stop (auto-reboots to EDL on real silicon).
#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    console::raw_puts("\r\n!! PANIC ");
    if let Some(loc) = info.location() {
        console::raw_puts(loc.file());
        console::raw_puts(":");
        raw_dec(loc.line());
    } else {
        console::raw_puts("(no location)");
    }
    console::raw_puts("  halted\r\n");
    #[cfg(not(feature = "sim"))]
    crate::dsp_boot::reboot_warm(true);
    loop {
        core::hint::spin_loop();
    }
}

/// "ok" / "FAIL" for the banner's self-checks.
#[cfg(not(feature = "edl"))]
fn ok(b: bool) -> &'static str {
    if b { "ok" } else { "FAIL" }
}

/// Decimal helper for the panic path (no formatting machinery).
fn raw_dec(mut v: u32) {
    let mut buf = [0u8; 10];
    let mut i = buf.len();
    loop {
        i -= 1;
        buf[i] = b'0' + (v % 10) as u8;
        v /= 10;
        if v == 0 {
            break;
        }
    }
    for b in &buf[i..] {
        console::raw_putc(*b);
    }
}

/// Hex dump helper for the fault path (no formatting machinery).
fn raw_hex(v: u32) {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    console::raw_puts("0x");
    for i in (0..8).rev() {
        console::raw_putc(HEX[((v >> (i * 4)) & 0xF) as usize]);
    }
}
