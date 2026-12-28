//! `bg95-dsp` — bare-metal Real-RF Silicon DSP image (`qdsp6sw.mbn`) for the
//! Hexagon QDSP6v67 (`qdsp` PD) of the Quectel BG95-M3 / MDM9205.
//!
//! Linked at `0x80000000`, entered by the boot chain at `_start` (`src/start.rs`),
//! no QuRT, no Clade, no `0xD4`/`0xDC` paging.
//!
//! # What this image does
//!
//! 1. brings up the CXM `UART_DM` (`0xEC1A0000` / PA `0x041A0000`) and prints a
//!    banner with the physical/virtual address map;
//! 2. initialises the L2VIC (no source enabled) and the polled QTMR frame-0
//!    19.2 MHz time base, registered as the global `embassy_time` driver;
//! 3. publishes / adopts the DSP->A7 SMEM `IQRN` ring (`SMEM+0x25D10` =
//!    `PA 0x81E7_7D10`, matching A7 VA `0x019A_5D10`) and `SDRC` mailbox
//!    (`SMEM+0x25C00` = `PA 0x81E7_7C00`, matching A7 VA `0x019A_5C00`);
//! 4. runs `sdr_engine_task` (PME9205 EE2 rail check/enable, direct CCS MIPI
//!    RFFE masters `0x0431_FD14`/`0x0431_FD30` for SDR105 `0x09` + IOTFE `0x0A`
//!    + QM52042 `0x0E`, real `RXFE` + `MEMPOOL`/`RXFE_BRDG` CS16 streaming,
//!    with TX PA strictly OFF by default), `heartbeat`, and `ring_report`.

#![cfg_attr(not(test), no_std)]
#![cfg_attr(not(test), no_main)]
#![cfg_attr(target_arch = "hexagon", feature(asm_experimental_arch))]

mod board;
#[allow(dead_code)]
mod ring;
mod sdr_engine;
#[cfg(target_arch = "hexagon")]
mod start;
#[cfg(not(feature = "sim"))]
mod tx_silicon;

#[cfg(feature = "sim")]
use core::cell::RefCell;
use core::future::poll_fn;
use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use core::task::Poll;

use bg95_embassy_time::QtmrDriver;
#[cfg(target_arch = "hexagon")]
use bg95_hal::dsp::l2vic::L2Vic;
#[cfg(feature = "sim")]
use bg95_hal::UartDm;
#[cfg(feature = "sim")]
use critical_section::Mutex;
use embassy_executor::raw;
use embassy_time::{Duration, Instant, Timer};

// ---------------------------------------------------------------------------
// Global time driver
// ---------------------------------------------------------------------------

#[cfg(not(test))]
embassy_time_driver::time_driver_impl!(
    static DRIVER: QtmrDriver = QtmrDriver::new_dsp_pa()
);

#[cfg(test)]
#[allow(dead_code)]
static DRIVER: QtmrDriver = QtmrDriver::new_dsp_pa();

// ---------------------------------------------------------------------------
// critical-section
// ---------------------------------------------------------------------------

#[cfg(not(test))]
struct SingleThreadCriticalSection;

#[cfg(not(test))]
critical_section::set_impl!(SingleThreadCriticalSection);

// SAFETY: single hardware thread, interrupts masked (`IMASK = 0`) for the whole image.
#[cfg(not(test))]
unsafe impl critical_section::Impl for SingleThreadCriticalSection {
    unsafe fn acquire() -> critical_section::RawRestoreState {}
    unsafe fn release(_token: critical_section::RawRestoreState) {}
}

// ---------------------------------------------------------------------------
// Console
// ---------------------------------------------------------------------------

#[cfg(feature = "sim")]
static CONSOLE: Mutex<RefCell<Option<UartDm>>> = Mutex::new(RefCell::new(None));

#[cfg(feature = "sim")]
#[inline]
fn put_str(uart: &mut UartDm, s: &str) {
    for b in s.bytes() {
        uart.write_byte_nowait(b);
    }
}

struct Log;

impl core::fmt::Write for Log {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        #[cfg(feature = "sim")]
        critical_section::with(|cs| {
            if let Some(uart) = CONSOLE.borrow(cs).borrow_mut().as_mut() {
                put_str(uart, s);
            }
        });
        #[cfg(not(feature = "sim"))]
        let _ = s;
        Ok(())
    }
}

macro_rules! log {
    ($($arg:tt)*) => {{
        let _ = core::fmt::write(&mut Log, format_args!($($arg)*));
    }};
}

// ---------------------------------------------------------------------------
// Shared state
// ---------------------------------------------------------------------------

static RING: ring::Ring = ring::Ring::new(board::RING_HEADER, board::RING_OFF);
#[cfg(not(feature = "sim"))]
static TX_RING: ring::TxRingConsumer = ring::TxRingConsumer::new(board::TX_RING_HEADER);
static HEARTBEATS: AtomicU32 = AtomicU32::new(0);
/// Set while `sdr_engine_task` owns `IQRN` for CS16 I/Q streaming so `heartbeat`
/// never injects 16-byte `HBIT` bring-up records into the live I/Q stream.
static RX_STREAMING: AtomicBool = AtomicBool::new(false);
static mut EXECUTOR: MaybeUninit<raw::Executor> = MaybeUninit::uninit();

/// Single-poll cooperative yield so high-rate CS16 RX streaming stays at line
/// rate without starving `heartbeat`, `ring_report`, or `DRIVER.poll()`.
async fn yield_once() {
    let mut yielded = false;
    poll_fn(|cx| {
        if yielded {
            Poll::Ready(())
        } else {
            yielded = true;
            cx.waker().wake_by_ref();
            Poll::Pending
        }
    })
    .await;
}

// ---------------------------------------------------------------------------
// Entry
// ---------------------------------------------------------------------------

/// Publish an early SMEM `SdrSmemCtrl` breadcrumb into `dsp_heartbeat` so A7
/// USB telemetry (`REQ_DSP_STATUS`) shows the exact DSP bring-up milestone
/// even if a downstream hardware peripheral traps or blocks.
#[inline]
pub fn smem_breadcrumb(stage: u32) {
    use bg95_hal::sdr_proto::smem_ipc::{SdrSmemCtrl, SDR_CTRL_MAGIC, SDR_CTRL_VERSION};
    let p = board::SDR_CTRL_BASE as *mut SdrSmemCtrl;
    unsafe {
        if core::ptr::read_volatile(core::ptr::addr_of!((*p).magic)) != SDR_CTRL_MAGIC {
            core::ptr::write_volatile(p, SdrSmemCtrl::default_init());
            core::ptr::write_volatile(core::ptr::addr_of_mut!((*p).version), SDR_CTRL_VERSION);
        }
        core::ptr::write_volatile(core::ptr::addr_of_mut!((*p).dsp_heartbeat), stage);
    }
}

#[no_mangle]
pub extern "C" fn rust_entry() -> ! {
    // --- 0. Immediately announce DSP alive in SMEM before touching any MMIO!
    smem_breadcrumb(0x1001);

    // --- 1. console: QEMU sim only (UART_CXM 0x041A_0000 is clock-gated on cold silicon).
    #[cfg(feature = "sim")]
    {
        let mut uart = UartDm::new(board::UART_CXM);
        uart.init(board::XO_HZ, board::UART_BAUD);
        put_str(&mut uart, "\r\n");
        put_str(&mut uart, "========================================================\r\n");
        put_str(&mut uart, "bg95-dsp 0.2.0 - BG95-M3 QDSP6v67 Real-RF Silicon DSP\r\n");
        put_str(&mut uart, "========================================================\r\n");
        put_str(&mut uart, "build:  SIM (UART write-nowait; not for device use)\r\n");
        critical_section::with(|cs| *CONSOLE.borrow(cs).borrow_mut() = Some(uart));
    }

    log!(
        "entry:  0x80000000 (.text at the same address), stack inside RW PT_LOAD\r\n"
    );
    log!(
        "mmu:    {} - every base below is the PHYSICAL address\r\n",
        if board::MMU_ON { "on" } else { "off" }
    );
    log!(
        "map:    mss_top va 0x{:08x} -> pa 0x{:08x}; smem va 0xec500000 -> pa 0x{:08x}\r\n",
        board::MSS_TOP_VA,
        board::MSS_TOP_PA,
        board::SMEM_DSP
    );
    log!(
        "uart:   cxm 0x{:08x} (dsp va 0xec1a0000), {} Hz / {} 8N1\r\n",
        board::UART_CXM,
        board::XO_HZ,
        board::UART_BAUD
    );

    // --- 2. L2VIC: init only (polled bring-up with IMASK = 0).
    smem_breadcrumb(0x1002);
    #[cfg(target_arch = "hexagon")]
    {
        let mut vic = L2Vic::new(board::L2VIC);
        vic.init();
    }
    log!(
        "l2vic:  0x{:08x} init, no source enabled (polled bring-up)\r\n",
        board::L2VIC
    );

    // --- 3. Time base: QTMR frame 0, polled (`bg95-embassy-time`).
    smem_breadcrumb(0x1003);
    DRIVER.init();
    log!(
        "qtmr:   frame0 0x{:08x}, free-run counter + enqueue-only wake, tick 1 MHz\r\n",
        board::QTMR_F0
    );

    // --- 4. SMEM ring: adopt a live header if A7 already ran RINGINIT, else publish our own.
    smem_breadcrumb(0x1004);
    let adopted = RING.is_live();
    if adopted {
        log!("ring:   live header found at smem+0x{:x}, adopting it\r\n", board::RING_OFF);
    } else {
        RING.init(ring::FORMAT_BRINGUP, ring::Heartbeat::LEN as u32);
        log!(
            "ring:   no live header; initialised at smem+0x{:x} (data 0x{:x})\r\n",
            board::RING_OFF,
            board::RING_OFF + ring::DATA_OFF
        );
    }
    let snap = RING.snapshot();
    log!(
        "ring:   hdr 0x{:08x} (data 0x{:08x}) magic 0x{:08x} v{} size 0x{:x} base_off 0x{:x} fmt 0x{:x} blk {} -> {}\r\n",
        board::RING_HEADER,
        board::RING_DATA,
        snap.magic,
        snap.version,
        snap.size,
        snap.base_off,
        snap.format,
        snap.block_bytes,
        if snap.valid() { "VALID" } else { "INVALID" }
    );

    // --- 5. Tasks and poll loop.
    let executor: &'static raw::Executor = unsafe {
        let p = core::ptr::addr_of_mut!(EXECUTOR).cast::<raw::Executor>();
        p.write(raw::Executor::new(core::ptr::null_mut()));
        &*p
    };
    let spawner = executor.spawner();
    spawner.spawn(sdr_engine_task().unwrap());
    spawner.spawn(heartbeat().unwrap());
    spawner.spawn(ring_report().unwrap());
    log!("exec:   3 tasks spawned (sdr_engine, heartbeat, ring_report), entering poll loop\r\n");

    loop {
        unsafe { executor.poll() };
        DRIVER.poll();
    }
}

// ---------------------------------------------------------------------------
// Tasks
// ---------------------------------------------------------------------------

/// Real-RF Silicon SDR engine task: polls SMEM `SdrSmemCtrl` (`SMEM+0x25C00`),
/// drives direct CCS MIPI RFFE masters (`SDR105 0x09`, `IOTFE 0x0A`, `QM52042 0x0E`)
/// + `RXFE` + `MEMPOOL`/`RXFE_BRDG`, and pumps full-bit CS16 I/Q into `IQRN`.
#[embassy_executor::task]
async fn sdr_engine_task() {
    let mut eng = sdr_engine::SdrEngine::new_hardware();
    eng.init();
    log!(
        "sdr:    ctrl 0x{:08x} (SDRC), pmic={:?}, slaves=0x{:02x}, ccs 0x{:08x}, rxfe 0x{:08x}, tx 0x{:08x} (MUTED)\r\n",
        board::SDR_CTRL_BASE,
        eng.pmic_status(),
        eng.rffe_slaves_mask(),
        board::CCS_MTC_CTRL,
        board::RXFE_TOP,
        board::TX_TOP
    );

    let mut last_hb = Instant::now();
    let boot_t0 = Instant::now();
    let mut deferred_rf_done = false;
    loop {
        #[cfg(not(feature = "sim"))]
        if !deferred_rf_done && boot_t0.elapsed() >= Duration::from_millis(1200) {
            // Wait 1.2 s so A7 GLINK-RPM has voted SMPS2/LDO3/LDO6/CLK4 ON,
            // then enforce TX PA OFF and probe/init SDR105 + IOTFE + QM52042!
            eng.probe_and_init_rf_frontend();
            deferred_rf_done = true;
            let _ = eng.tick_heartbeat();
        }
        #[cfg(feature = "sim")]
        let _ = (&boot_t0, &mut deferred_rf_done);
        if let Some(cfg) = eng.poll_mailbox(&RING) {
            RX_STREAMING.store(eng.is_rx_streaming(), Ordering::Release);
            log!(
                "sdr:    cmd#{} freq={}Hz rate={}Hz bw={}Hz gain={}mdB mode={} src={:?} rffe_ops={}\r\n",
                cfg.cmd_seq,
                cfg.rx_freq_hz,
                cfg.rx_rate_hz,
                cfg.rx_bw_hz,
                cfg.rx_gain_mdb,
                cfg.stream_mode,
                cfg.capture_source,
                cfg.rffe_ops_issued
            );
        }

        if eng.is_rx_streaming() {
            let mut produced = 0u32;
            while produced < 16 && RING.free_bytes() >= sdr_engine::BLOCK_BYTES {
                if eng.produce_iq_block(&RING) {
                    produced += 1;
                } else {
                    break;
                }
            }
            yield_once().await;
        } else if eng.is_tx_streaming() {
            RX_STREAMING.store(false, Ordering::Release);
            #[cfg(not(feature = "sim"))]
            {
                let _ = eng.service_tx_silicon(&TX_RING);
            }
            yield_once().await;
        } else {
            RX_STREAMING.store(false, Ordering::Release);
            Timer::after(Duration::from_micros(200)).await;
        }

        let now = Instant::now();
        if now.saturating_duration_since(last_hb) >= Duration::from_millis(50) {
            let _ = eng.tick_heartbeat();
            last_hb = now;
        }
    }
}

/// 500 ms heartbeat: pushes 16-byte `HBIT` bring-up records into `IQRN` ONLY while
/// RX CS16 streaming is idle (preserving `run_sim.sh` proof without corrupting live IQ).
#[embassy_executor::task]
async fn heartbeat() {
    let mut seq: u32 = 0;
    loop {
        Timer::after(Duration::from_millis(500)).await;
        seq = seq.wrapping_add(1);
        let uptime_ms = Instant::now().as_millis() as u32;
        HEARTBEATS.store(seq, Ordering::Relaxed);

        #[cfg(feature = "sim")]
        if RX_STREAMING.load(Ordering::Acquire) {
            let snap = RING.snapshot();
            log!(
                "hb {:>6}: t={} ms [RX ACTIVE] head={} seq={} ovf={}\r\n",
                seq,
                uptime_ms,
                snap.head,
                snap.seq,
                snap.overflow
            );
        } else {
            let rec = ring::Heartbeat::new(seq, uptime_ms);
            let pushed = RING.push(&rec.to_bytes());
            let snap = RING.snapshot();
            if pushed {
                log!(
                    "hb {:>6}: t={} ms head={} seq={}\r\n",
                    seq,
                    uptime_ms,
                    snap.head,
                    snap.seq
                );
            } else {
                log!(
                    "hb {:>6}: t={} ms DROPPED (ovf={})\r\n",
                    seq,
                    uptime_ms,
                    snap.overflow
                );
            }
        }
        #[cfg(not(feature = "sim"))]
        let _ = uptime_ms;
    }
}

/// Every 2 s: dump the header the consumer sees, and verify magic validity.
#[embassy_executor::task]
async fn ring_report() {
    loop {
        Timer::after(Duration::from_secs(2)).await;
        let s = RING.snapshot();
        log!(
            "ring: {} head={} tail={} avail={} seq={} ovf={} fmt=0x{:x} base_off=0x{:x} hb={}\r\n",
            if s.valid() { "ok" } else { "BAD" },
            s.head,
            s.tail,
            s.avail(),
            s.seq,
            s.overflow,
            s.format,
            s.base_off,
            HEARTBEATS.load(Ordering::Relaxed)
        );
    }
}

// ---------------------------------------------------------------------------
// Panic
// ---------------------------------------------------------------------------

#[cfg(not(test))]
extern "C" {
    fn __halt() -> !;
}

#[cfg(not(test))]
#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    smem_breadcrumb(0xDEAD_0001);
    #[cfg(feature = "sim")]
    {
        let mut uart = UartDm::new(board::UART_CXM);
        uart.init(board::XO_HZ, board::UART_BAUD);
        struct P<'a>(&'a mut UartDm);
        impl core::fmt::Write for P<'_> {
            fn write_str(&mut self, s: &str) -> core::fmt::Result {
                put_str(self.0, s);
                Ok(())
            }
        }
        let _ = core::fmt::write(&mut P(&mut uart), format_args!("\r\n*** PANIC: {info}\r\n"));
    }
    #[cfg(not(feature = "sim"))]
    let _ = info;
    unsafe { __halt() }
}
