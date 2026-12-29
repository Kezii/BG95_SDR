//! Embassy async USB 2.0 HS SDR device firmware for Cortex-A7 (`bg95-a7`).
//!
//! Wires together:
//! - `bg95-embassy-usb` (`Dwc3Controller`, `Dwc3DriverCell`, `Dwc3Bus`,
//!   `Dwc3ControlPipe`, `Dwc3EndpointIn`, `Dwc3EndpointOut`) over MDM9205
//!   Synopsys DWC3 (`0x01A0_0000`) + QSCRATCH (`0x01AF_8810`) + GIC IRQ 75
//! - `bg95-hal::sdr_proto` (`BSDR` v1 USB descriptors, vendor control requests,
//!   `"BQI1"` framed Bulk I/Q packets, and shared SMEM `SdrSmemCtrl` IPC)
//! - `crate::sdr_core` (Q15 complex NCO test-tone generator + TX->RX loopback)
//! - `crate::smem_ring` (DSP->A7 SMEM `IQRN` I/Q consumer when DSP peer active)

use core::cell::{RefCell, UnsafeCell};
use core::future::poll_fn;
use core::ptr;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use core::task::{Poll, Waker};

use aarch32_cpu::asm::dmb;
use bg95_embassy_usb::driver::{
    Bus, ControlPipe, Direction, Driver, Endpoint, EndpointAddress, EndpointType,
};
#[cfg(feature = "sim")]
use bg95_embassy_usb::dwc3::EVBUF_WORDS;
use bg95_embassy_usb::dwc3::{
    wake_all, Dwc3BulkInRing, Dwc3Bus, Dwc3ControlPipe, Dwc3Controller, Dwc3DriverCell,
    Dwc3EndpointIn, Dwc3EndpointOut, Dwc3State, HS_BULK_MPS,
};
#[cfg(feature = "sim")]
use bg95_embassy_usb::regs::{gevntsiz, GEVNTSIZ_INTMASK, GEVNTSIZ_SIZE_MASK};
use bg95_embassy_usb::regs::DWC3_BASE;
#[cfg(feature = "edl")]
use bg95_sdr_proto::smem_ipc::{
    SdrSmemCtrl, OCIMEM_IPC_BASE, OCIMEM_IQRN_OFF, OCIMEM_SDR_CTRL_PA, SDR_CTRL_MAGIC,
    SDR_CTRL_VERSION,
};
#[cfg(not(feature = "edl"))]
use bg95_sdr_proto::smem_ipc::{
    SdrSmemCtrl, SDR_CTRL_MAGIC, SDR_CTRL_VERSION, SMEM_SDR_CTRL_A7_VA,
};
use bg95_sdr_proto::{
    encode_usb_string_desc, nearest_bandwidth, nearest_sample_rate, validate_freq_hz,
    Bg95IqFrameHdr, DeviceInfo, DspBootReq, RffeLastResp, RffeRwReq, SetGainReq, StreamCtrlReq,
    StreamMode, StreamStats, VendorReq, CAP_CS16, CAP_DSP_SMEM, CAP_LOOPBACK, CAP_RX,
    CAP_TEST_TONE, CAP_TX, CONFIG_DESCRIPTOR, DEVICE_DESCRIPTOR, EP_RX_IN, EP_TX_OUT,
    IQ_FLAG_CS8, IQ_FLAG_TEST_TONE, MAX_CS16_PAIRS_PER_USB_PKT, MAX_PACKET_SIZE, STREAM_FLAG_FRAMED_HDR,
    STREAM_FLAG_LOOPBACK, STREAM_FLAG_TEST_TONE, STRING_LANGID, STRING_MANUFACTURER,
    STRING_PRODUCT, STRING_SERIAL,
};
use critical_section::Mutex;
use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};

use crate::dsp_boot::{self, DspBootState};
#[cfg(not(feature = "edl"))]
use crate::mmu;
use crate::println;
use crate::sdr_core::SdrState;
use crate::smem_ring;

/// Firmware revision encoded in `GET_INFO.fw_rev` (`0.1.0` -> `0x0001_0000`).
const FW_REV: u32 = 0x0001_0000;

/// USB 2.0 HS Device Qualifier Descriptor (10 bytes).
const DEVICE_QUALIFIER: [u8; 10] = [10, 0x06, 0x00, 0x02, 0xFF, 0x53, 0x01, 64, 1, 0];

// ---------------------------------------------------------------------------
// Static DMA & driver storage
// ---------------------------------------------------------------------------

struct DmaStateCell(UnsafeCell<Dwc3State>);
// SAFETY: accessed exclusively through `Dwc3DriverCell`'s critical-section Mutex
// after single-threaded initialization in `init_and_spawn`.
unsafe impl Sync for DmaStateCell {}

#[link_section = ".dma_buf"]
static DWC3_DMA: DmaStateCell = DmaStateCell(UnsafeCell::new(Dwc3State::new()));
static DWC3_CELL: Dwc3DriverCell<'static> = Dwc3DriverCell::new();

/// Number of TRB/DMA slots in the continuous Bulk IN (`EP1 IN 0x81`) streaming ring.
/// `16 × 4096 B = 64 KiB` (~1.6 ms hardware lookahead at 40 MB/s USB 2.0 HS, while
/// each `4096 B` TRB fits 2× inside QEMU `mdm9205_dwc3.c`'s `8192 B` FIFO).
const RX_RING_SLOTS: usize = 16;
/// Bytes per Bulk IN TRB slot (`8 × 512 B` High-Speed `BQI1` frames = `4096 B`).
const RX_SLOT_BYTES: usize = 8 * HS_BULK_MPS;
const RX_FRAMES_PER_SLOT: usize = RX_SLOT_BYTES / HS_BULK_MPS;

struct BulkInRingCell(UnsafeCell<Dwc3BulkInRing<RX_RING_SLOTS, RX_SLOT_BYTES>>);
// SAFETY: accessed exclusively by `usb_rx_stream_task` (single owner).
unsafe impl Sync for BulkInRingCell {}

#[link_section = ".dma_buf"]
static BULK_IN_RING: BulkInRingCell =
    BulkInRingCell(UnsafeCell::new(Dwc3BulkInRing::new()));

/// Number of TRB/DMA slots in the continuous Bulk OUT (`EP1 OUT 0x01`) TX streaming ring.
/// `8 × 4096 B = 32 KiB` in `.dma_buf` sustains `>30 MB/s` (`7.68 MSps` CS16 = `30.72 MB/s`)
/// with zero per-packet `DEPSTRTXFER` overhead and automatic DWC3 NAK flow control!
#[cfg(not(feature = "edl"))]
const TX_RING_SLOTS: usize = 8;
#[cfg(feature = "edl")]
const TX_RING_SLOTS: usize = 2;
const TX_SLOT_BYTES: usize = 8 * HS_BULK_MPS;

struct BulkOutRingCell(UnsafeCell<Dwc3BulkInRing<TX_RING_SLOTS, TX_SLOT_BYTES>>);
// SAFETY: accessed exclusively by `usb_tx_stream_task` (single owner).
unsafe impl Sync for BulkOutRingCell {}

#[link_section = ".dma_buf"]
static BULK_OUT_RING: BulkOutRingCell =
    BulkOutRingCell(UnsafeCell::new(Dwc3BulkInRing::new()));

/// Shared `Dwc3Bus` handle used synchronously by `usb_irq_task` (draining
/// `evbuf[0]`) and `usb_ep0_task` (enabling/disabling EP1 on `SET_CONFIGURATION`).
static USB_BUS: Mutex<RefCell<Option<Dwc3Bus<'static>>>> = Mutex::new(RefCell::new(None));

/// Shared SDR radio configuration, telemetry, NCO, and loopback queue.
static SDR_STATE: Mutex<RefCell<SdrState>> = Mutex::new(RefCell::new(SdrState::new()));

/// Shared volatile Hexagon DSP loader / boot state (`REQ_DSP_LOAD` / `REQ_DSP_BOOT` / `REQ_DSP_STATUS`).
static DSP_BOOT: Mutex<RefCell<DspBootState>> = Mutex::new(RefCell::new(DspBootState::new()));

/// Top-half -> bottom-half IRQ flag & waker for GIC IRQ 75 (`USB20S_EE1_IRQ`).
static DWC3_IRQ_PENDING: AtomicBool = AtomicBool::new(false);
#[cfg(feature = "sim")]
static IRQ_TASK_WAKER: Mutex<RefCell<Option<Waker>>> = Mutex::new(RefCell::new(None));

/// Current USB configuration value (`0` = unconfigured, `1` = configured).
static USB_CONFIG: Mutex<RefCell<u8>> = Mutex::new(RefCell::new(0));

/// Disarms the 20-second pre-enumeration EDL auto-recovery watchdog once
/// `SET_CONFIGURATION(1)` succeeds on real silicon (`apps.mbn` & `edl`).
#[cfg(not(feature = "sim"))]
static USB_ENUMERATED: AtomicBool = AtomicBool::new(false);

/// Lock-free mirror of RX streaming active state + generation counter bumped on
/// every `STREAM_CTRL` or `SET_CONFIGURATION(0)` so `usb_rx_stream_task` resets
/// its circular TRB ring cleanly with zero stale packets.
static RX_STREAM_ON: AtomicBool = AtomicBool::new(false);
static RX_STREAM_GEN: AtomicU32 = AtomicU32::new(0);
static TX_STREAM_GEN: AtomicU32 = AtomicU32::new(0);

/// Wake `usb_rx_stream_task` immediately when streaming starts or loopback data arrives.
static RX_WAKE: Mutex<RefCell<Option<Waker>>> = Mutex::new(RefCell::new(None));

fn wake_rx_stream() {
    critical_section::with(|cs| {
        if let Some(w) = RX_WAKE.borrow(cs).borrow_mut().take() {
            w.wake();
        }
    });
}

/// Fast 4-word aligned writer for the 16-byte `"BQI1"` framed I/Q header.
#[inline]
fn write_bqi1_hdr(dst: &mut [u8], flags: u16, n_pairs: u16, seq: u32, vstmr_ts: u32) {
    debug_assert!(dst.len() >= 16);
    if (dst.as_ptr() as usize & 3) == 0 {
        let w = dst.as_mut_ptr() as *mut u32;
        // SAFETY: `dst` is 4-byte aligned and at least 16 bytes long.
        unsafe {
            *w.add(0) = u32::from_le_bytes(*b"BQI1");
            *w.add(1) = (flags as u32) | ((n_pairs as u32) << 16);
            *w.add(2) = seq;
            *w.add(3) = vstmr_ts;
        }
    } else {
        let hdr = Bg95IqFrameHdr::new(flags, n_pairs, seq, vstmr_ts);
        let _ = hdr.encode(dst);
    }
}

/// Enforce strictly increasing 32-bit 19.2 MHz VSTMR timestamps across
/// back-to-back frames packed into a single multi-frame TRB slot.
#[inline]
fn next_monotonic_ts(candidate: u32, last_ts: &mut u32, has_last_ts: &mut bool) -> u32 {
    let ts = if *has_last_ts && (candidate.wrapping_sub(*last_ts) as i32) <= 0 {
        last_ts.wrapping_add(1)
    } else {
        candidate
    };
    *last_ts = ts;
    *has_last_ts = true;
    ts
}

/// Cooperative single-poll yield so `usb_irq_task`, `usb_ep0_task`, and
/// `usb_tx_stream_task` stay 100% responsive between back-to-back Bulk IN
/// packets without artificially sleeping milliseconds per 512 B packet.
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
// GIC IRQ 75 top-half handler & INTMASK helpers
// ---------------------------------------------------------------------------

/// Top-half handler called from `irq_dispatch()` on GIC IRQ 75 (`USB20S_EE1_IRQ`).
///
/// Masks `GEVNTSIZ(0).INTMASK` so the level-triggered GIC line drops immediately
/// without locking any driver mutex in ISR context, then wakes the Embassy USB
/// bottom-half and endpoint tasks.
#[cfg(feature = "sim")]
pub fn on_dwc3_irq() {
    let ev_bytes = ((EVBUF_WORDS * 4) as u32) & GEVNTSIZ_SIZE_MASK;
    // SAFETY: `DWC3_BASE + gevntsiz(0)` is mapped Device memory in `mmu.rs`.
    unsafe {
        ptr::write_volatile(
            (DWC3_BASE + gevntsiz(0)) as *mut u32,
            ev_bytes | GEVNTSIZ_INTMASK,
        );
    }
    DWC3_IRQ_PENDING.store(true, Ordering::Release);
    critical_section::with(|cs| {
        if let Some(w) = IRQ_TASK_WAKER.borrow(cs).borrow_mut().take() {
            w.wake();
        }
    });
    wake_all();
}

#[cfg(feature = "sim")]
#[inline]
fn unmask_dwc3_irq() {
    let ev_bytes = ((EVBUF_WORDS * 4) as u32) & GEVNTSIZ_SIZE_MASK;
    // SAFETY: `DWC3_BASE + gevntsiz(0)` is mapped Device memory in `mmu.rs`.
    unsafe {
        ptr::write_volatile((DWC3_BASE + gevntsiz(0)) as *mut u32, ev_bytes);
    }
}

/// 19.2 MHz timestamp for `Bg95IqFrameHdr.vstmr_ts`.
#[inline]
fn current_vstmr_ts() -> u32 {
    // APCS QTimer Frame 0 CNTPCT_LO (NS-accessible RO 19.2 MHz counter in silicon & QEMU).
    unsafe { ptr::read_volatile(bg95_embassy_time::qtmr::APCS_QTMR_F0_PA as *const u32) }
}

/// Busy-wait `ms` milliseconds using the 19.2 MHz APCS QTimer Frame 0 counter
/// (`0x0B02_1000`), used between `DCTL.RUN_STOP=0` and `DCTL.CSFTRST=1` in EDL
/// mode so the Linux USB host cleanly disconnects PBL (`05c6:9008`).
#[cfg(feature = "edl")]
fn delay_ms_qtmr(ms: u32) {
    let ticks = (ms as u32).saturating_mul(19_200);
    let start = current_vstmr_ts();
    let mut guard = 0u32;
    while current_vstmr_ts().wrapping_sub(start) < ticks && guard < 20_000_000 {
        guard += 1;
        core::hint::spin_loop();
    }
}

// ---------------------------------------------------------------------------
// Shared A7 <-> DSP SDR Control IPC (OCIMEM 0x0861_0000 in EDL, SMEM in apps/sim)
// ---------------------------------------------------------------------------

#[cfg(feature = "edl")]
const IPC_WINDOW_BASE: usize = OCIMEM_IPC_BASE;
#[cfg(not(feature = "edl"))]
const IPC_WINDOW_BASE: usize = mmu::SMEM_VA;

#[cfg(feature = "edl")]
const IPC_RING_OFF: usize = OCIMEM_IQRN_OFF;
#[cfg(not(feature = "edl"))]
const IPC_RING_OFF: usize = smem_ring::RING_OFF;

/// Local Boot-IMEM shadow of `SdrSmemCtrl` used in `edl` mode until the host
/// explicitly loads/boots the Hexagon DSP (avoids touching OCIMEM during cold
/// USB enumeration before XBL_SEC/OCIMEM_MPU permissions are verified).
#[cfg(feature = "edl")]
struct EdlCtrlShadow(UnsafeCell<SdrSmemCtrl>);
#[cfg(feature = "edl")]
unsafe impl Sync for EdlCtrlShadow {}
#[cfg(feature = "edl")]
static EDL_CTRL_SHADOW: EdlCtrlShadow = EdlCtrlShadow(UnsafeCell::new(SdrSmemCtrl::default_init()));
#[cfg(feature = "edl")]
static EDL_DSP_IPC_ENABLED: AtomicBool = AtomicBool::new(false);

fn smem_ctrl_ptr() -> *mut SdrSmemCtrl {
    #[cfg(feature = "edl")]
    {
        if EDL_DSP_IPC_ENABLED.load(Ordering::Acquire) {
            OCIMEM_SDR_CTRL_PA as *mut SdrSmemCtrl
        } else {
            EDL_CTRL_SHADOW.0.get()
        }
    }
    #[cfg(not(feature = "edl"))]
    {
        SMEM_SDR_CTRL_A7_VA as *mut SdrSmemCtrl
    }
}

/// Initialize the SMEM `SdrSmemCtrl` block (preserving any existing DSP heartbeat).
fn init_smem_ctrl() {
    let p = smem_ctrl_ptr();
    // SAFETY: `SMEM_SDR_CTRL_A7_VA` (`0x019A_5C00`) is inside the mapped SMEM Device
    // window (`0x0198_0000..0x019C_BFFF`) verified in `main.rs`.
    let existing_magic = unsafe { ptr::read_volatile(ptr::addr_of!((*p).magic)) };
    if existing_magic != SDR_CTRL_MAGIC {
        let def = SdrSmemCtrl::default_init();
        unsafe {
            ptr::write_volatile(p, def);
        }
        dmb();
    }
}

/// Push current `SdrState` parameters to SMEM `SdrSmemCtrl` and sample DSP telemetry.
fn sync_smem_ctrl(st: &mut SdrState, bump_cmd: bool) {
    let p = smem_ctrl_ptr();
    // SAFETY: `p` is mapped Device SMEM; volatile field writes + `dmb()` publish cleanly.
    unsafe {
        let dsp_hb = ptr::read_volatile(ptr::addr_of!((*p).dsp_heartbeat));
        let dsp_st = ptr::read_volatile(ptr::addr_of!((*p).dsp_status));
        let dsp_rffe_ops = ptr::read_volatile(ptr::addr_of!((*p).rffe_ops));
        let dsp_tx_underruns = ptr::read_volatile(ptr::addr_of!((*p).tx_underruns));
        st.dsp_heartbeat = dsp_hb;
        st.dsp_peer_active = dsp_hb != 0 || (dsp_st & 1) != 0;
        if st.dsp_peer_active {
            if dsp_rffe_ops > st.rffe_ops {
                st.rffe_ops = dsp_rffe_ops;
            }
            st.tx_underruns = dsp_tx_underruns;
        }

        if bump_cmd {
            ptr::write_volatile(ptr::addr_of_mut!((*p).magic), SDR_CTRL_MAGIC);
            ptr::write_volatile(ptr::addr_of_mut!((*p).version), SDR_CTRL_VERSION);
            ptr::write_volatile(ptr::addr_of_mut!((*p).rx_freq_hz), st.rx.freq_hz);
            ptr::write_volatile(ptr::addr_of_mut!((*p).tx_freq_hz), st.tx.freq_hz);
            ptr::write_volatile(ptr::addr_of_mut!((*p).rx_rate_hz), st.rx.sample_rate_hz);
            ptr::write_volatile(ptr::addr_of_mut!((*p).tx_rate_hz), st.tx.sample_rate_hz);
            ptr::write_volatile(ptr::addr_of_mut!((*p).rx_bw_hz), st.rx.bandwidth_hz);
            ptr::write_volatile(ptr::addr_of_mut!((*p).tx_bw_hz), st.tx.bandwidth_hz);
            ptr::write_volatile(
                ptr::addr_of_mut!((*p).rx_gain_mdb),
                st.lna_mdb + st.vga_mdb + st.tia_mdb,
            );
            ptr::write_volatile(ptr::addr_of_mut!((*p).lna_gain_mdb), st.lna_mdb);
            ptr::write_volatile(ptr::addr_of_mut!((*p).vga_gain_mdb), st.vga_mdb);
            ptr::write_volatile(ptr::addr_of_mut!((*p).tia_gain_mdb), st.tia_mdb);
            ptr::write_volatile(ptr::addr_of_mut!((*p).tx_gain_mdb), st.tx_pa_mdb);
            ptr::write_volatile(ptr::addr_of_mut!((*p).rx_ant), st.rx.antenna);
            ptr::write_volatile(ptr::addr_of_mut!((*p).tx_ant), st.tx.antenna);
            ptr::write_volatile(ptr::addr_of_mut!((*p).agc_enable), st.rx.agc);
            ptr::write_volatile(ptr::addr_of_mut!((*p).dc_offset_enable), st.rx.dc_offset);
            ptr::write_volatile(ptr::addr_of_mut!((*p).stream_mode), st.stream_mode);
            ptr::write_volatile(ptr::addr_of_mut!((*p).stream_flags), st.stream_flags);
            dmb();
            let seq = ptr::read_volatile(ptr::addr_of!((*p).cmd_seq)).wrapping_add(1);
            ptr::write_volatile(ptr::addr_of_mut!((*p).cmd_seq), seq);
            dmb();
        }
    }
}

/// Forward a debug `RFFE_RW` request to the DSP over SMEM (or handle locally if standalone).
fn smem_rffe_rw(st: &mut SdrState, bus_usid: u16, addr: u16, req: RffeRwReq) {
    st.rffe_ops = st.rffe_ops.wrapping_add(1);
    let p = smem_ctrl_ptr();
    // SAFETY: mapped SMEM Device memory.
    unsafe {
        let dsp_hb = ptr::read_volatile(ptr::addr_of!((*p).dsp_heartbeat));
        st.dsp_heartbeat = dsp_hb;
        st.dsp_peer_active = dsp_hb != 0;

        ptr::write_volatile(ptr::addr_of_mut!((*p).rffe_bus_usid), bus_usid as u32);
        ptr::write_volatile(ptr::addr_of_mut!((*p).rffe_addr), addr as u32);
        let val_rw = (req.val as u32) | ((req.is_read as u32) << 8);
        ptr::write_volatile(ptr::addr_of_mut!((*p).rffe_val_rw), val_rw);
        dmb();
        let next_seq = ptr::read_volatile(ptr::addr_of!((*p).rffe_req_seq)).wrapping_add(1);
        ptr::write_volatile(ptr::addr_of_mut!((*p).rffe_req_seq), next_seq);
        dmb();

        if st.dsp_peer_active {
            // Bounded 50 ms wait on 19.2 MHz APCS QTMR F0 for synchronous DSP RFFE reply.
            let qtmr = &*bg95_pac::a7::QtmrF0::PTR;
            let start = qtmr.cntpct_lo().read().bits();
            const TIMEOUT_TICKS: u32 = 50 * 19_200; // 50 ms
            while qtmr.cntpct_lo().read().bits().wrapping_sub(start) < TIMEOUT_TICKS {
                if ptr::read_volatile(ptr::addr_of!((*p).rffe_ack_seq)) == next_seq {
                    let resp = ptr::read_volatile(ptr::addr_of!((*p).rffe_resp_val_status));
                    st.last_rffe_val = (resp & 0xFF) as u8;
                    st.last_rffe_status = ((resp >> 8) & 0xFF) as u8;
                    return;
                }
                core::hint::spin_loop();
            }
            st.last_rffe_val = 0;
            st.last_rffe_status = 0xFE; // timeout waiting for DSP
            return;
        }
    }
    // Standalone A7 mode (no DSP peer attached):
    #[cfg(feature = "edl")]
    {
        if crate::dsp_boot::rf_rails_ready() {
            let bus = ((bus_usid >> 8) & 0x0F) as u8;
            let usid = (bus_usid & 0x0F) as u8;
            let (out_val, status) =
                crate::rf_silicon::rffe_rw_direct(bus, usid, addr, req.val, req.is_read);
            st.last_rffe_val = out_val;
            st.last_rffe_status = status;
        } else {
            // Cold-EDL MSS/CCS RFFE masters (`0x0431_FC04`) are clock-gated until
            // `rf_rails=on` brings up PME9205 rails + MSS AHB clocks.
            st.last_rffe_val = 0x00;
            st.last_rffe_status = 0xFE;
        }
    }
    #[cfg(not(feature = "edl"))]
    {
        // Non-EDL standalone/sim mode: latch written value & report OK.
        if !req.is_read {
            st.last_rffe_val = req.val;
        }
        st.last_rffe_status = 0;
    }
}

// ---------------------------------------------------------------------------
// Initialization & task spawning
// ---------------------------------------------------------------------------

/// Bring up Synopsys DWC3 via `bg95-embassy-usb` and spawn the Embassy USB SDR tasks.
pub fn init_and_spawn(spawner: &Spawner) {
    init_smem_ctrl();

    // SBL1 gates USB HS clocks before jumping to `apps.mbn`; bring up GPLL0,
    // GCC USB HS clocks/resets, and QUSB2PHY BEFORE touching any DWC3 register.
    #[cfg(all(not(feature = "sim"), not(feature = "edl")))]
    {
        let (usb_acks, rf_acks) = bg95_hal::a7::usb_clocks::init_usb_hs_clocks_and_phy();
        println!(
            "  rpm        GLINK-RPM votes: usb_clk={}/5  rf_rails={}/4",
            usb_acks, rf_acks
        );
    }

    let ctrl = Dwc3Controller::new(DWC3_BASE);
    let snps_id = ctrl.snps_id();
    let hw3 = ctrl.hw_params3();
    println!(
        "  usb        DWC3 {:#010x}  GSNPSID {:#010x}  GHWPARAMS3 {:#010x}  VID:PID 2c7c:0795",
        DWC3_BASE, snps_id, hw3
    );

    // SAFETY: called once from `main()` before any USB task runs.
    let dma_state: &'static mut Dwc3State = unsafe { &mut *DWC3_DMA.0.get() };
    *dma_state = Dwc3State::new();
    let mut driver = DWC3_CELL.init(ctrl, dma_state);

    let ep_in = driver
        .alloc_endpoint_in(
            EndpointType::Bulk,
            Some(EndpointAddress::from_parts(1, Direction::In)),
            MAX_PACKET_SIZE,
            0,
        )
        .expect("alloc EP1 IN 0x81");
    let ep_out = driver
        .alloc_endpoint_out(
            EndpointType::Bulk,
            Some(EndpointAddress::from_parts(1, Direction::Out)),
            MAX_PACKET_SIZE,
            0,
        )
        .expect("alloc EP1 OUT 0x01");

    #[cfg(feature = "edl")]
    let (bus, ctrl_pipe) = driver.start_with_disconnect_delay(64, || delay_ms_qtmr(250));
    #[cfg(not(feature = "edl"))]
    let (bus, ctrl_pipe) = driver.start(64);

    if let Ok(tok) = usb_ep0_task(bus, ctrl_pipe) {
        spawner.spawn(tok);
    }
    if let Ok(tok) = usb_irq_task() {
        spawner.spawn(tok);
    }
    if let Ok(tok) = usb_rx_stream_task(ep_in) {
        spawner.spawn(tok);
    }
    if let Ok(tok) = usb_tx_stream_task(ep_out) {
        spawner.spawn(tok);
    }
}

// ---------------------------------------------------------------------------
// Embassy Tasks
// ---------------------------------------------------------------------------

/// Bottom-half event task:
/// - Real silicon (`apps.mbn` & `edl`): NS-safe polled `GEVNTCOUNT(0)` +
///   `APCS_QTMR_F0` (`0x0B02_1000` RO) + 20 s pre-enumeration EDL auto-recovery.
/// - QEMU `sim`: woken by GIC IRQ 75 (`on_dwc3_irq`).
#[embassy_executor::task]
async fn usb_irq_task() {
    #[cfg(not(feature = "sim"))]
    let enum_start_ts: u32 = current_vstmr_ts();
    // 20 s @ 19.2 MHz XO: if host fails to complete SET_CONFIGURATION(1) within
    // 20 s of boot on real silicon, auto-reboot cleanly into PBL EDL (05c6:9008).
    #[cfg(not(feature = "sim"))]
    let enum_watchdog_ticks: u32 = 20 * 19_200_000;

    loop {
        #[cfg(not(feature = "sim"))]
        {
            // Direct NS-safe GEVNTCOUNT(0) + APCS_QTMR_F0 polling:
            // zero dependency on GIC SPI 75 / PPI 30 or Secure-only APCS_QTMR_AC.
            poll_fn(|cx| {
                crate::poll_timer();
                if !USB_ENUMERATED.load(Ordering::Acquire)
                    && current_vstmr_ts().wrapping_sub(enum_start_ts) >= enum_watchdog_ticks
                {
                    dsp_boot::reboot_warm(true);
                }
                let irq_hit = DWC3_IRQ_PENDING.swap(false, Ordering::AcqRel);
                let ev_cnt = unsafe {
                    ptr::read_volatile(
                        (DWC3_BASE + bg95_embassy_usb::regs::gevntcount(0)) as *const u32,
                    )
                } & bg95_embassy_usb::regs::GEVNTCOUNT_MASK;
                if irq_hit || ev_cnt >= 4 {
                    return Poll::Ready(());
                }
                cx.waker().wake_by_ref();
                Poll::Pending
            })
            .await;

            let drained = critical_section::with(|cs| {
                let guard = USB_BUS.borrow(cs).borrow();
                if let Some(bus) = guard.as_ref() {
                    bus.poll_hardware()
                } else {
                    0
                }
            });
            if drained > 0 {
                wake_all();
            }
        }
        #[cfg(feature = "sim")]
        {
            poll_fn(|cx| {
                if DWC3_IRQ_PENDING.swap(false, Ordering::AcqRel) {
                    return Poll::Ready(());
                }
                critical_section::with(|cs| {
                    *IRQ_TASK_WAKER.borrow(cs).borrow_mut() = Some(cx.waker().clone());
                });
                if DWC3_IRQ_PENDING.swap(false, Ordering::AcqRel) {
                    Poll::Ready(())
                } else {
                    Poll::Pending
                }
            })
            .await;

            let drained = critical_section::with(|cs| {
                let guard = USB_BUS.borrow(cs).borrow();
                if let Some(bus) = guard.as_ref() {
                    bus.poll_hardware()
                } else {
                    0
                }
            });
            let _ = drained;
            unmask_dwc3_irq();
        }
    }
}

/// USB EP0 Control & Enumeration task (`BSDR` v1 + USB 2.0 HS standard requests).
#[embassy_executor::task]
async fn usb_ep0_task(mut bus: Dwc3Bus<'static>, mut ctrl: Dwc3ControlPipe<'static>) {
    // Assert QSCRATCH VBUS bits 20 & 28 + DCTL.RUN_STOP=1 and arm initial EP0 SETUP TRB.
    bus.enable().await;
    println!("  usb        DCTL.RUN_STOP=1 + QSCRATCH VBUS asserted; awaiting USB host");

    // Publish `bus` so `usb_irq_task` can drain events on GIC IRQ 75.
    critical_section::with(|cs| {
        *USB_BUS.borrow(cs).borrow_mut() = Some(bus);
    });
    // Drain any immediate USBRST/CONNECTDONE posted during `vbus_connect()`.
    let _ = critical_section::with(|cs| {
        USB_BUS
            .borrow(cs)
            .borrow()
            .as_ref()
            .map(|b| b.poll_hardware())
            .unwrap_or(0)
    });
    #[cfg(feature = "sim")]
    unmask_dwc3_irq();

    let mut data_buf = [0u8; 512];

    loop {
        let setup = ctrl.setup().await;
        let bm_req = setup[0];
        let b_req = setup[1];
        let w_val = u16::from_le_bytes([setup[2], setup[3]]);
        let w_idx = u16::from_le_bytes([setup[4], setup[5]]);
        let w_len = u16::from_le_bytes([setup[6], setup[7]]) as usize;

        let req_type = (bm_req >> 5) & 0x03;
        let dir_in = (bm_req & 0x80) != 0;

        match req_type {
            // ---- Standard USB 2.0 requests (type 0) ----
            0 => handle_standard_req(&mut ctrl, bm_req, b_req, w_val, w_idx, w_len, &mut data_buf).await,
            // ---- Vendor BSDR v1 requests (type 2) ----
            2 => handle_vendor_req(&mut ctrl, dir_in, b_req, w_val, w_idx, w_len, &mut data_buf).await,
            // ---- Unknown request type ----
            _ => ctrl.reject().await,
        }
    }
}

async fn handle_standard_req(
    ctrl: &mut Dwc3ControlPipe<'static>,
    _bm_req: u8,
    b_req: u8,
    w_val: u16,
    _w_idx: u16,
    w_len: usize,
    buf: &mut [u8; 512],
) {
    match b_req {
        // GET_STATUS (0x00)
        0x00 => {
            let reply = [0u8, 0u8];
            let n = reply.len().min(w_len);
            if ctrl.data_in(&reply[..n], true, true).await.is_ok() {
                ctrl.accept().await;
            }
        }
        // CLEAR_FEATURE (0x01) / SET_FEATURE (0x03)
        0x01 | 0x03 => {
            ctrl.accept().await;
        }
        // SET_ADDRESS (0x05)
        0x05 => {
            let addr = (w_val & 0x7F) as u8;
            println!("usb: SET_ADDRESS({})", addr);
            ctrl.accept_set_address(addr).await;
        }
        // GET_DESCRIPTOR (0x06)
        0x06 => {
            let desc_type = (w_val >> 8) as u8;
            let desc_idx = (w_val & 0xFF) as u8;
            let len_opt: Option<usize> = match desc_type {
                0x01 => {
                    buf[..DEVICE_DESCRIPTOR.len()].copy_from_slice(&DEVICE_DESCRIPTOR);
                    Some(DEVICE_DESCRIPTOR.len())
                }
                0x02 => {
                    buf[..CONFIG_DESCRIPTOR.len()].copy_from_slice(&CONFIG_DESCRIPTOR);
                    Some(CONFIG_DESCRIPTOR.len())
                }
                0x03 => match desc_idx {
                    0 => {
                        buf[..STRING_LANGID.len()].copy_from_slice(&STRING_LANGID);
                        Some(STRING_LANGID.len())
                    }
                    1 => Some(encode_usb_string_desc(STRING_MANUFACTURER, buf)),
                    2 => Some(encode_usb_string_desc(STRING_PRODUCT, buf)),
                    3 => Some(encode_usb_string_desc(STRING_SERIAL, buf)),
                    _ => None,
                },
                0x06 => {
                    buf[..DEVICE_QUALIFIER.len()].copy_from_slice(&DEVICE_QUALIFIER);
                    Some(DEVICE_QUALIFIER.len())
                }
                _ => None,
            };
            if let Some(full_len) = len_opt {
                let send_len = full_len.min(w_len);
                if ctrl.data_in(&buf[..send_len], true, true).await.is_ok() {
                    ctrl.accept().await;
                }
            } else {
                ctrl.reject().await;
            }
        }
        // GET_CONFIGURATION (0x08)
        0x08 => {
            let cfg = critical_section::with(|cs| *USB_CONFIG.borrow(cs).borrow());
            let reply = [cfg];
            let n = reply.len().min(w_len);
            if ctrl.data_in(&reply[..n], true, true).await.is_ok() {
                ctrl.accept().await;
            }
        }
        // SET_CONFIGURATION (0x09)
        0x09 => {
            let cfg = (w_val & 0xFF) as u8;
            let enable = cfg == 1;
            critical_section::with(|cs| {
                *USB_CONFIG.borrow(cs).borrow_mut() = cfg;
                if !enable {
                    RX_STREAM_ON.store(false, Ordering::Release);
                    RX_STREAM_GEN.fetch_add(1, Ordering::AcqRel);
                    let mut st = SDR_STATE.borrow(cs).borrow_mut();
                    st.stream_mode = StreamMode::Stop as u32;
                    st.loopback.clear();
                }
                if let Some(bus) = USB_BUS.borrow(cs).borrow_mut().as_mut() {
                    bus.endpoint_set_enabled(EndpointAddress::from(EP_TX_OUT), enable);
                    bus.endpoint_set_enabled(EndpointAddress::from(EP_RX_IN), enable);
                }
            });
            println!("usb: SET_CONFIGURATION({}) -> EP1 OUT(0x01)/IN(0x81) {}", cfg, if enable { "enabled" } else { "disabled" });
            ctrl.accept().await;
            #[cfg(not(feature = "sim"))]
            if enable {
                USB_ENUMERATED.store(true, Ordering::Release);
                dsp_boot::set_edl_cookie(false);
            }
            wake_rx_stream();
        }
        // GET_INTERFACE (0x0A)
        0x0A => {
            let reply = [0u8];
            let n = reply.len().min(w_len);
            if ctrl.data_in(&reply[..n], true, true).await.is_ok() {
                ctrl.accept().await;
            }
        }
        // SET_INTERFACE (0x0B)
        0x0B => {
            ctrl.accept().await;
        }
        _ => ctrl.reject().await,
    }
}

async fn handle_vendor_req(
    ctrl: &mut Dwc3ControlPipe<'static>,
    dir_in: bool,
    b_req: u8,
    w_val: u16,
    w_idx: u16,
    w_len: usize,
    buf: &mut [u8; 512],
) {
    let Ok(req) = VendorReq::from_u8(b_req) else {
        ctrl.reject().await;
        return;
    };

    if dir_in {
        let resp_len: Option<usize> = critical_section::with(|cs| {
            let mut st = SDR_STATE.borrow(cs).borrow_mut();
            sync_smem_ctrl(&mut st, false);
            match req {
                VendorReq::GetInfo => {
                    let mut caps = CAP_RX | CAP_TX | CAP_CS16 | CAP_TEST_TONE | CAP_LOOPBACK;
                    if st.dsp_peer_active {
                        caps |= CAP_DSP_SMEM;
                    }
                    let dsp_status = if st.dsp_peer_active {
                        unsafe { ptr::read_volatile(ptr::addr_of!((*smem_ctrl_ptr()).dsp_status)) }
                    } else {
                        0
                    };
                    let info = DeviceInfo::default_bg95(caps, dsp_status, FW_REV);
                    info.encode(buf).ok()
                }
                VendorReq::GetFreq => {
                    let f = st.channel(w_idx).freq_hz;
                    buf[..8].copy_from_slice(&f.to_le_bytes());
                    Some(8)
                }
                VendorReq::GetSampleRate => {
                    let r = st.channel(w_idx).sample_rate_hz;
                    buf[..4].copy_from_slice(&r.to_le_bytes());
                    Some(4)
                }
                VendorReq::GetBandwidth => {
                    let bw = st.channel(w_idx).bandwidth_hz;
                    buf[..4].copy_from_slice(&bw.to_le_bytes());
                    Some(4)
                }
                VendorReq::GetGain => {
                    let g = st.get_gain(w_idx, w_val as u32);
                    buf[..4].copy_from_slice(&g.to_le_bytes());
                    Some(4)
                }
                VendorReq::GetAntenna => {
                    let a = st.channel(w_idx).antenna;
                    buf[..4].copy_from_slice(&a.to_le_bytes());
                    Some(4)
                }
                VendorReq::GetAgc => {
                    let a = st.channel(w_idx).agc;
                    buf[..4].copy_from_slice(&a.to_le_bytes());
                    Some(4)
                }
                VendorReq::GetStats => {
                    let stats = StreamStats {
                        rx_frames: st.rx_frames,
                        rx_drops: st.rx_drops,
                        tx_frames: st.tx_frames,
                        tx_underruns: st.tx_underruns,
                        rffe_ops: st.rffe_ops,
                        dsp_heartbeat: st.dsp_heartbeat,
                    };
                    stats.encode(buf).ok()
                }
                VendorReq::RffeGetLast => {
                    let r = RffeLastResp {
                        val: st.last_rffe_val,
                        status: st.last_rffe_status,
                    };
                    r.encode(buf).ok()
                }
                VendorReq::DspStatus => {
                    let mut db = DSP_BOOT.borrow(cs).borrow_mut();
                    let resp = db.status(st.dsp_heartbeat);
                    resp.encode(buf).ok()
                }
                _ => None,
            }
        });

        if let Some(n) = resp_len {
            let send_n = n.min(w_len);
            if ctrl.data_in(&buf[..send_n], true, true).await.is_ok() {
                ctrl.accept().await;
            }
        } else {
            ctrl.reject().await;
        }
        return;
    }

    // Host -> Device OUT vendor request
    let got = if w_len > 0 {
        let want = w_len.min(buf.len());
        match ctrl.data_out(&mut buf[..want], true, true).await {
            Ok(n) => n,
            Err(_) => {
                ctrl.reject().await;
                return;
            }
        }
    } else {
        0
    };

    let payload = &buf[..got];
    let ok = critical_section::with(|cs| {
        let mut st = SDR_STATE.borrow(cs).borrow_mut();
        let applied = match req {
            VendorReq::SetFreq if payload.len() >= 8 => {
                let f = u64::from_le_bytes([
                    payload[0], payload[1], payload[2], payload[3], payload[4], payload[5],
                    payload[6], payload[7],
                ]);
                if let Ok(valid_f) = validate_freq_hz(f) {
                    st.channel_mut(w_idx).freq_hz = valid_f;
                    #[cfg(feature = "edl")]
                    if w_idx == 0 && !st.dsp_peer_active && dsp_boot::rf_rails_ready() {
                        let ops = crate::rf_silicon::tune_rx_silicon(valid_f);
                        st.rffe_ops = st.rffe_ops.wrapping_add(ops);
                    }
                    true
                } else {
                    false
                }
            }
            VendorReq::SetSampleRate if payload.len() >= 4 => {
                let r = u32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]);
                st.channel_mut(w_idx).sample_rate_hz = nearest_sample_rate(r);
                true
            }
            VendorReq::SetBandwidth if payload.len() >= 4 => {
                let bw = u32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]);
                let snapped = nearest_bandwidth(bw);
                st.channel_mut(w_idx).bandwidth_hz = snapped;
                #[cfg(feature = "edl")]
                if w_idx == 0 && !st.dsp_peer_active && dsp_boot::rf_rails_ready() {
                    let ops = crate::rf_silicon::set_rx_bw_silicon(snapped);
                    st.rffe_ops = st.rffe_ops.wrapping_add(ops);
                }
                true
            }
            VendorReq::SetGain if payload.len() >= 8 => {
                if let Ok(greq) = SetGainReq::decode(payload) {
                    st.set_gain(w_idx, greq.elem as u32, greq.gain_mdb);
                    #[cfg(feature = "edl")]
                    if w_idx == 0 && !st.dsp_peer_active && dsp_boot::rf_rails_ready() {
                        let total_rx = st.lna_mdb + st.vga_mdb + st.tia_mdb;
                        let ops = crate::rf_silicon::set_rx_gain_silicon(total_rx);
                        st.rffe_ops = st.rffe_ops.wrapping_add(ops);
                    }
                    true
                } else {
                    false
                }
            }
            VendorReq::SetAntenna if payload.len() >= 4 => {
                let ant = u32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]);
                if ant <= 3 {
                    st.channel_mut(w_idx).antenna = ant;
                    #[cfg(feature = "edl")]
                    if w_idx == 0 && !st.dsp_peer_active && dsp_boot::rf_rails_ready() {
                        let ops = crate::rf_silicon::set_rx_antenna_silicon(ant);
                        st.rffe_ops = st.rffe_ops.wrapping_add(ops);
                    }
                    true
                } else {
                    false
                }
            }
            VendorReq::SetAgc if payload.len() >= 4 => {
                let en = u32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]);
                st.channel_mut(w_idx).agc = if en != 0 { 1 } else { 0 };
                true
            }
            VendorReq::SetDcOffset if payload.len() >= 4 => {
                let en = u32::from_le_bytes([payload[0], payload[1], payload[2], payload[3]]);
                st.channel_mut(w_idx).dc_offset = if en != 0 { 1 } else { 0 };
                true
            }
            VendorReq::StreamCtrl if payload.len() >= 8 => {
                if let Ok(sc) = StreamCtrlReq::decode(payload) {
                    let rx_on = sc.mode == StreamMode::Rx || sc.mode == StreamMode::Duplex;
                    st.stream_mode = sc.mode as u32;
                    st.stream_flags = sc.flags;
                    if sc.mode == StreamMode::Stop {
                        st.loopback.clear();
                    }
                    RX_STREAM_ON.store(rx_on, Ordering::Release);
                    RX_STREAM_GEN.fetch_add(1, Ordering::AcqRel);
                    TX_STREAM_GEN.fetch_add(1, Ordering::AcqRel);
                    true
                } else {
                    false
                }
            }
            VendorReq::RffeRw if payload.len() >= 4 => {
                if let Ok(rreq) = RffeRwReq::decode(payload) {
                    smem_rffe_rw(&mut st, w_val, w_idx, rreq);
                    return true;
                } else {
                    false
                }
            }
            VendorReq::DspLoad => {
                let target_mem = (w_idx >> 8) as u8;
                let offset = (((w_idx & 0xFF) as usize) << 16) | (w_val as usize);
                let mut db = DSP_BOOT.borrow(cs).borrow_mut();
                return db.load_chunk(target_mem, offset, payload);
            }
            VendorReq::DspBoot if payload.len() >= DspBootReq::BYTES => {
                if let Ok(breq) = DspBootReq::decode(payload) {
                    #[cfg(feature = "edl-secure-world")]
                    {
                        EDL_DSP_IPC_ENABLED.store(true, Ordering::Release);
                        init_smem_ctrl();
                    }
                    sync_smem_ctrl(&mut st, true);
                    let mut db = DSP_BOOT.borrow(cs).borrow_mut();
                    return db.boot(breq.entry_pa, breq.flags, st.dsp_heartbeat);
                } else {
                    false
                }
            }
            VendorReq::RebootEdl | VendorReq::RebootStock => {
                // ACK the EP0 control transfer first; warm reboot happens right after `accept()`.
                return true;
            }
            _ => false,
        };
        if applied {
            sync_smem_ctrl(&mut st, true);
        }
        applied
    });

    if ok {
        if req == VendorReq::StreamCtrl {
            // Synchronously halt any in-flight Bulk IN & Bulk OUT TRB rings BEFORE returning
            // the EP0 Status ACK so stale packets from a prior mode/stream can never leak
            // into the next stream and every TX session starts on a freshly synced TRB ring.
            critical_section::with(|cs| {
                if let Some(bus) = USB_BUS.borrow(cs).borrow().as_ref() {
                    bus.end_endpoint_transfer(EndpointAddress::from(EP_RX_IN));
                    bus.end_endpoint_transfer(EndpointAddress::from(EP_TX_OUT));
                }
            });
            wake_rx_stream();
        }
        ctrl.accept().await;
        if req == VendorReq::StreamCtrl {
            wake_all();
            wake_rx_stream();
        } else if req == VendorReq::RebootEdl || req == VendorReq::RebootStock {
            let delay_ms = (w_val as u64).min(5_000);
            if delay_ms > 0 {
                Timer::after(Duration::from_millis(delay_ms)).await;
            }
            // Drop D+ pullup cleanly before WDT warm reset.
            let bus_opt = critical_section::with(|cs| USB_BUS.borrow(cs).borrow_mut().take());
            if let Some(mut bus) = bus_opt {
                bus.disable().await;
            }
            dsp_boot::reboot_warm(req == VendorReq::RebootEdl);
        }
    } else {
        ctrl.reject().await;
    }
}

/// Bulk IN (`0x81`, phys EP 3) RX I/Q high-throughput streaming task.
///
/// Drives a zero-copy `16 × 4096 B` (`64 KiB`) continuous circular DWC3 TRB ring
/// (`STARTTRANSFER` + `UPDATETRANSFER` with `LST = 0`, `IOC = 1` + `LINK_TRB`)
/// directly in Normal Non-Cacheable `.dma_buf` SRAM so DWC3 hardware streams
/// back-to-back 512 B USB 2.0 HS packets across microframes with zero gaps.
#[embassy_executor::task]
async fn usb_rx_stream_task(mut ep_in: Dwc3EndpointIn<'static>) {
    ep_in.wait_enabled().await;
    // SAFETY: `usb_rx_stream_task` is the sole owner of `BULK_IN_RING`.
    let ring: &'static mut Dwc3BulkInRing<RX_RING_SLOTS, RX_SLOT_BYTES> =
        unsafe { &mut *BULK_IN_RING.0.get() };
    ring.reset_sw();

    let mut smem_consumer: Option<smem_ring::Consumer> = None;
    let mut active_gen: u32 = RX_STREAM_GEN.load(Ordering::Acquire);
    let mut last_ts: u32 = 0;
    let mut has_last_ts = false;

    loop {
        let cur_gen = RX_STREAM_GEN.load(Ordering::Acquire);
        if cur_gen != active_gen {
            ep_in.ring_stop(ring);
            active_gen = cur_gen;
        }

        if !RX_STREAM_ON.load(Ordering::Acquire) {
            if ring.is_started() || ring.inflight() > 0 {
                ep_in.ring_stop(ring);
            }
            // Sleep until `STREAM_CTRL` starts RX (zero polling overhead when idle).
            poll_fn(|cx| {
                if RX_STREAM_ON.load(Ordering::Acquire)
                    || RX_STREAM_GEN.load(Ordering::Acquire) != active_gen
                {
                    return Poll::Ready(());
                }
                critical_section::with(|cs| {
                    *RX_WAKE.borrow(cs).borrow_mut() = Some(cx.waker().clone());
                });
                if RX_STREAM_ON.load(Ordering::Acquire)
                    || RX_STREAM_GEN.load(Ordering::Acquire) != active_gen
                {
                    Poll::Ready(())
                } else {
                    Poll::Pending
                }
            })
            .await;
            continue;
        }

        let (flags, is_loopback, dsp_active) = critical_section::with(|cs| {
            let st = SDR_STATE.borrow(cs).borrow();
            let lb = (st.stream_flags & STREAM_FLAG_LOOPBACK) != 0 || st.rx.antenna == 3;
            (st.stream_flags, lb, st.dsp_peer_active)
        });
        let framed = (flags & STREAM_FLAG_FRAMED_HDR) != 0;
        let test_tone = (flags & STREAM_FLAG_TEST_TONE) != 0;

        // 1. Reclaim any completed TRBs and account delivered frames.
        match ep_in.ring_try_reclaim(ring) {
            Ok((_, completed_frames)) => {
                if completed_frames > 0 {
                    critical_section::with(|cs| {
                        let mut st = SDR_STATE.borrow(cs).borrow_mut();
                        st.rx_frames = st.rx_frames.wrapping_add(completed_frames);
                    });
                }
            }
            Err(_) => {
                ep_in.ring_stop(ring);
                ep_in.wait_enabled().await;
                continue;
            }
        }

        // 2. Fill up to 4 free DMA slots (`16 KiB` per batch) directly in-place.
        //    Warm-starting 4 slots before `STARTTRANSFER` gives instant full-rate
        //    bursting; subsequent batches top up the 64 KiB hardware ring with a
        //    single `UPDATETRANSFER` per batch.
        const BATCH_SLOTS: usize = 4;
        let max_fill = ring.free_slots().min(BATCH_SLOTS);
        let mut committed = 0usize;
        let mut need_data_wait = false;

        for _ in 0..max_fill {
            let Some(slot_buf) = ring.next_buf_mut() else {
                break;
            };

            let fill_res: Option<(usize, u16)> = if is_loopback {
                // Pack all currently queued loopback packets (up to 8 frames / 4 KiB)
                // into one TRB and submit immediately for minimum turnaround latency.
                let mut raw = [0u8; HS_BULK_MPS];
                let mut out_off = 0usize;
                let mut frames = 0u16;
                let base_ts = current_vstmr_ts();
                while (frames as usize) < RX_FRAMES_PER_SLOT
                    && out_off + HS_BULK_MPS <= slot_buf.len()
                {
                    let popped = critical_section::with(|cs| {
                        let mut st = SDR_STATE.borrow(cs).borrow_mut();
                        st.loopback.pop(&mut raw).map(|n| {
                            let s = st.rx_seq;
                            if framed {
                                st.rx_seq = s.wrapping_add(1);
                            }
                            (n, s)
                        })
                    });
                    let Some((n, seq)) = popped else {
                        break;
                    };
                    if framed {
                        let max_payload = (MAX_CS16_PAIRS_PER_USB_PKT as usize) * 4;
                        let copy_n = n.min(max_payload) & !3;
                        let n_pairs = (copy_n / 4) as u16;
                        let ts = next_monotonic_ts(base_ts, &mut last_ts, &mut has_last_ts);
                        write_bqi1_hdr(&mut slot_buf[out_off..out_off + 16], 0, n_pairs, seq, ts);
                        slot_buf[out_off + 16..out_off + 16 + copy_n]
                            .copy_from_slice(&raw[..copy_n]);
                        out_off += 16 + copy_n;
                    } else {
                        let copy_n = n.min(HS_BULK_MPS);
                        slot_buf[out_off..out_off + copy_n].copy_from_slice(&raw[..copy_n]);
                        out_off += copy_n;
                    }
                    frames += 1;
                }
                if frames > 0 {
                    Some((out_off, frames))
                } else {
                    need_data_wait = true;
                    None
                }
            } else if test_tone || !dsp_active {
                // Fast word-wide zero-copy Q15 NCO generator: snapshot state once per
                // 4096 B slot (8× fewer critical sections) and fill all 4096 B outside
                // any interrupt-disabled section.
                if framed {
                    let n_pairs = MAX_CS16_PAIRS_PER_USB_PKT as usize; // 124 pairs -> 512 B exact
                    let total_pairs = RX_FRAMES_PER_SLOT * n_pairs;
                    let (seq0, lut16, phase0, step, amp) = critical_section::with(|cs| {
                        let mut st = SDR_STATE.borrow(cs).borrow_mut();
                        let s0 = st.rx_seq;
                        st.rx_seq = s0.wrapping_add(RX_FRAMES_PER_SLOT as u32);
                        let (lut, ph, stp, a) = st.snapshot_and_advance_nco(total_pairs);
                        (s0, lut, ph, stp, a)
                    });
                    let base_ts = current_vstmr_ts();
                    let mut ph = phase0;
                    let frame_phase_inc = step.wrapping_mul(n_pairs as u32);
                    for f in 0..RX_FRAMES_PER_SLOT {
                        let off = f * HS_BULK_MPS;
                        let ts = next_monotonic_ts(base_ts, &mut last_ts, &mut has_last_ts);
                        write_bqi1_hdr(
                            &mut slot_buf[off..off + 16],
                            IQ_FLAG_TEST_TONE,
                            n_pairs as u16,
                            seq0.wrapping_add(f as u32),
                            ts,
                        );
                        SdrState::fill_test_tone_cs16_from_snapshot(
                            &mut slot_buf[off + 16..off + HS_BULK_MPS],
                            n_pairs,
                            &lut16,
                            ph,
                            step,
                            amp,
                        );
                        ph = ph.wrapping_add(frame_phase_inc);
                    }
                    Some((RX_SLOT_BYTES, RX_FRAMES_PER_SLOT as u16))
                } else {
                    let total_pairs = RX_SLOT_BYTES / 4; // 1024 raw CS16 pairs
                    let (lut16, phase0, step, amp) = critical_section::with(|cs| {
                        let mut st = SDR_STATE.borrow(cs).borrow_mut();
                        st.snapshot_and_advance_nco(total_pairs)
                    });
                    SdrState::fill_test_tone_cs16_from_snapshot(
                        slot_buf,
                        total_pairs,
                        &lut16,
                        phase0,
                        step,
                        amp,
                    );
                    Some((RX_SLOT_BYTES, RX_FRAMES_PER_SLOT as u16))
                }
            } else {
                // Live Hexagon DSP SMEM/OCIMEM `IQRN` ring path (word-wide batched drain).
                if smem_consumer.is_none() {
                    // SAFETY: IPC_WINDOW_BASE + IPC_RING_OFF is mapped uncached memory.
                    smem_consumer =
                        unsafe { smem_ring::Consumer::new(IPC_WINDOW_BASE, IPC_RING_OFF) };
                }
                if framed {
                    let max_payload = (MAX_CS16_PAIRS_PER_USB_PKT as usize) * 4;
                    let base_ts = current_vstmr_ts();
                    let (mut seq_cur, rx_rate) = critical_section::with(|cs| {
                        let st = SDR_STATE.borrow(cs).borrow();
                        (st.rx_seq, st.rx.sample_rate_hz)
                    });
                    // At >= 1.92 MSps, wait for a full 4096 B slot (8 x 496 B = 3968 B) so every
                    // DWC3 TRB is a full-speed 4 KiB USB 2.0 HS burst with zero short-packet overhead!
                    let min_bytes = if rx_rate >= 1_920_000 {
                        max_payload * RX_FRAMES_PER_SLOT
                    } else {
                        max_payload
                    };
                    let drained = smem_consumer.as_mut().and_then(|c| {
                        c.drain_bqi1_frames_min(
                            slot_buf,
                            RX_FRAMES_PER_SLOT,
                            max_payload,
                            min_bytes,
                            |n_pairs, is_cs8, hdr_dst| {
                                let ts =
                                    next_monotonic_ts(base_ts, &mut last_ts, &mut has_last_ts);
                                let f = if is_cs8 { IQ_FLAG_CS8 } else { 0 };
                                write_bqi1_hdr(hdr_dst, f, n_pairs, seq_cur, ts);
                                seq_cur = seq_cur.wrapping_add(1);
                            },
                        )
                    });
                    if let Some((bytes, frames)) = drained {
                        critical_section::with(|cs| {
                            SDR_STATE.borrow(cs).borrow_mut().rx_seq = seq_cur;
                        });
                        Some((bytes, frames as u16))
                    } else {
                        need_data_wait = true;
                        None
                    }
                } else {
                    let got = smem_consumer
                        .as_mut()
                        .and_then(|c| c.drain_into(slot_buf))
                        .unwrap_or(0);
                    let aligned = got & !3;
                    if aligned >= 4 {
                        let frames = ((aligned + HS_BULK_MPS - 1) / HS_BULK_MPS) as u16;
                        Some((aligned, frames))
                    } else {
                        need_data_wait = true;
                        None
                    }
                }
            };

            let Some((len, frames)) = fill_res else {
                break;
            };
            ring.commit_filled(len, frames);
            committed += 1;

            // In loopback low-latency mode only, kick immediately if partial.
            if is_loopback && len < RX_SLOT_BYTES {
                break;
            }
        }

        // 3. Kick DWC3 hardware (`STARTTRANSFER` first time, `UPDATETRANSFER` thereafter).
        if committed > 0 {
            if ep_in.ring_kick(ring).is_err() {
                ep_in.ring_stop(ring);
                ep_in.wait_enabled().await;
                continue;
            }
        }

        // 4. Wait for a free slot if the 64 KiB hardware ring is full, or yield
        //    cooperatively so EP0 control & Bulk OUT TX stay sub-ms responsive.
        if ring.free_slots() == 0 {
            let stop_gen = active_gen;
            match ep_in
                .ring_wait_slot_or_stop(ring, || {
                    !RX_STREAM_ON.load(Ordering::Acquire)
                        || RX_STREAM_GEN.load(Ordering::Acquire) != stop_gen
                })
                .await
            {
                Ok((_, completed_frames)) => {
                    if completed_frames > 0 {
                        critical_section::with(|cs| {
                            let mut st = SDR_STATE.borrow(cs).borrow_mut();
                            st.rx_frames = st.rx_frames.wrapping_add(completed_frames);
                        });
                    }
                }
                Err(_) => {
                    ep_in.ring_stop(ring);
                    ep_in.wait_enabled().await;
                    continue;
                }
            }
            // Cooperative yield even if a slot was already free on the first poll.
            yield_once().await;
        } else if need_data_wait && is_loopback {
            // Instant wakeup when `usb_tx_stream_task` pushes new loopback data
            // or `STREAM_CTRL` stops RX.
            let stop_gen = active_gen;
            poll_fn(|cx| {
                let has_lb = critical_section::with(|cs| {
                    !SDR_STATE.borrow(cs).borrow().loopback.is_empty()
                });
                if has_lb
                    || !RX_STREAM_ON.load(Ordering::Acquire)
                    || RX_STREAM_GEN.load(Ordering::Acquire) != stop_gen
                {
                    return Poll::Ready(());
                }
                critical_section::with(|cs| {
                    *RX_WAKE.borrow(cs).borrow_mut() = Some(cx.waker().clone());
                });
                let has_lb2 = critical_section::with(|cs| {
                    !SDR_STATE.borrow(cs).borrow().loopback.is_empty()
                });
                if has_lb2
                    || !RX_STREAM_ON.load(Ordering::Acquire)
                    || RX_STREAM_GEN.load(Ordering::Acquire) != stop_gen
                {
                    Poll::Ready(())
                } else {
                    Poll::Pending
                }
            })
            .await;
        } else {
            yield_once().await;
        }
    }
}

/// Bulk OUT (`0x01`, phys EP 2) high-throughput TX I/Q receive task.
///
/// Uses a continuous `8 × 4096 B` (`32 KiB`) DWC3 circular TRB ring (`STARTTRANSFER` +
/// `UPDATETRANSFER`, `LST=0, IOC=1, ISP_IMI=1`) so USB 2.0 High-Speed Bulk OUT streams
/// up to `30.72 MB/s` (`7.68 MSps` CS16) losslessly into SMEM `TXRN`!
#[embassy_executor::task]
async fn usb_tx_stream_task(mut ep_out: Dwc3EndpointOut<'static>) {
    ep_out.wait_enabled().await;
    // SAFETY: `usb_tx_stream_task` is the sole owner of `BULK_OUT_RING`.
    let ring: &'static mut Dwc3BulkInRing<TX_RING_SLOTS, TX_SLOT_BYTES> =
        unsafe { &mut *BULK_OUT_RING.0.get() };
    ring.reset_sw();

    #[cfg(not(feature = "edl"))]
    let mut tx_prod: Option<smem_ring::TxProducer> = None;
    let mut active_tx_gen: u32 = TX_STREAM_GEN.load(Ordering::Acquire);

    loop {
        let cur_tx_gen = TX_STREAM_GEN.load(Ordering::Acquire);
        if cur_tx_gen != active_tx_gen {
            ep_out.ring_stop(ring);
            #[cfg(not(feature = "edl"))]
            if let Some(prod) = tx_prod.as_mut() {
                prod.reset();
            }
            active_tx_gen = cur_tx_gen;
        }

        // Ensure all free OUT TRB slots are armed and kicked into DWC3 hardware.
        let mut armed = false;
        while ring.free_slots() > 0 {
            if ring.arm_out_slot() {
                armed = true;
            } else {
                break;
            }
        }
        if armed || !ring.is_started() {
            if ep_out.ring_kick(ring).is_err() {
                ep_out.ring_stop(ring);
                #[cfg(not(feature = "edl"))]
                if let Some(prod) = tx_prod.as_mut() {
                    prod.reset();
                }
                active_tx_gen = TX_STREAM_GEN.load(Ordering::Acquire);
                ep_out.wait_enabled().await;
                continue;
            }
        }

        // Wait for the next completed Bulk OUT TRB (`<= 4096 B`).
        let (slot_idx, n) = match ep_out.ring_wait_ready(ring).await {
            Ok(v) => v,
            Err(_) => {
                ep_out.ring_stop(ring);
                #[cfg(not(feature = "edl"))]
                if let Some(prod) = tx_prod.as_mut() {
                    prod.reset();
                }
                active_tx_gen = TX_STREAM_GEN.load(Ordering::Acquire);
                ep_out.wait_enabled().await;
                continue;
            }
        };
        if n == 0 {
            continue;
        }

        // Drain all completed TRBs in this batch (re-arming each slot immediately after
        // pushing its samples to SMEM `TXRN` / loopback so DWC3 stays continuously fed).
        let mut cur = Some((slot_idx, n));
        let mut aborted = false;
        while let Some((sidx, got)) = cur {
            if TX_STREAM_GEN.load(Ordering::Acquire) != active_tx_gen {
                aborted = true;
                break;
            }
            let raw = ring.slot_slice(sidx, got);

            // Support both raw CS16 bulk transfers AND batched 512 B `"BQI1"` framed transfers!
            let (is_lb, tx_on) = critical_section::with(|cs| {
                let mut st = SDR_STATE.borrow(cs).borrow_mut();
                let frames = ((got + HS_BULK_MPS - 1) / HS_BULK_MPS).max(1) as u32;
                st.tx_frames = st.tx_frames.wrapping_add(frames);
                let lb = (st.stream_flags & STREAM_FLAG_LOOPBACK) != 0 || st.rx.antenna == 3;
                let tx = st.stream_mode == StreamMode::Tx as u32
                    && (st.stream_flags & STREAM_FLAG_TEST_TONE) == 0;
                (lb, tx)
            });

            let mut off = 0usize;
            while off < got {
                let rem = &raw[off..got];
                let (payload, advance) = if rem.len() >= 16 && &rem[..4] == b"BQI1" {
                    let pkt_len = rem.len().min(HS_BULK_MPS);
                    let n_pairs = u16::from_le_bytes([rem[6], rem[7]]) as usize;
                    let plen = (n_pairs * 4).min(pkt_len - 16);
                    (&rem[16..16 + plen], pkt_len)
                } else {
                    (rem, rem.len())
                };
                off += advance;
                if payload.is_empty() {
                    continue;
                }

                if is_lb {
                    critical_section::with(|cs| {
                        let mut st = SDR_STATE.borrow(cs).borrow_mut();
                        if !st.loopback.push(payload) {
                            st.rx_drops = st.rx_drops.wrapping_add(1);
                        }
                    });
                    wake_rx_stream();
                } else if tx_on {
                    #[cfg(not(feature = "edl"))]
                    {
                        let prod = tx_prod.get_or_insert_with(|| unsafe {
                            smem_ring::TxProducer::init(mmu::SMEM_VA)
                        });
                        // Lossless hardware-paced backpressure: hold the slot until TXRN has room
                        // (DWC3 automatically NAKs USB OUT when all 8 TRBs are full, pacing host
                        // cleanly to the exact DSP TX sample rate with ZERO drops!), aborting
                        // immediately if host stops TX!
                        while !prod.push(payload) {
                            let still_tx = critical_section::with(|cs| {
                                let st = SDR_STATE.borrow(cs).borrow();
                                st.stream_mode == StreamMode::Tx as u32
                                    && (st.stream_flags & STREAM_FLAG_TEST_TONE) == 0
                            });
                            if !still_tx || TX_STREAM_GEN.load(Ordering::Acquire) != active_tx_gen {
                                prod.reset();
                                aborted = true;
                                break;
                            }
                            yield_once().await;
                        }
                        if aborted {
                            break;
                        }
                    }
                }
            }
            if aborted {
                break;
            }

            // Re-arm slot right away and check if another TRB already completed!
            let _ = ring.arm_out_slot();
            let _ = ep_out.ring_kick(ring);
            cur = ring.pop_out_completed();
        }
    }
}
