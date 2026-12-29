//! Open-source bare-metal USB 2.0 HS NAND flasher (`VID 0x2C7C, PID 0x0796`).
//!
//! Runs out of Boot IMEM (`0x08C1_6000`) after PBL Sahara + `XBL_SEC` handoff
//! (replaces Qualcomm's proprietary `prog_firehose_nand_mdm9x05.elf`).
//!
//! Speaks the compact fixed-framing `BFL1` protocol on Bulk OUT `0x01` / IN `0x81`:
//! - `OP_INFO (0x0001)`          : NAND ID, geometry, allowlist bounds, boot QPIC regs
//! - `OP_READ_SECTORS (0x0002)`  : read any 1..=64 sectors (full 25-partition backup) + CRC-32
//! - `OP_ERASE_BLOCK (0x0003)`   : erase 128 KiB block (HARD ALLOWLIST: `apps`/`qdsp` only!)
//! - `OP_WRITE_SECTOR (0x0004)`  : program 2 KiB sector with CRC-32 check (`apps`/`qdsp` only!)
//! - `OP_CHECK_BBM (0x0005)`     : raw factory bad-block check on page 0/1 col `0x800`
//! - `OP_REBOOT (0x0006)`        : ACK + 50 ms flush + clean warm SoC reboot to NAND

use core::cell::{RefCell, UnsafeCell};
use core::future::poll_fn;
use core::ptr;
use core::sync::atomic::{AtomicBool, Ordering};
use core::task::Poll;

use bg95_embassy_usb::driver::{
    Bus, ControlPipe, Direction, Driver, Endpoint, EndpointAddress, EndpointIn, EndpointOut,
    EndpointType,
};
use bg95_embassy_usb::dwc3::{
    wake_all, Dwc3Bus, Dwc3ControlPipe, Dwc3Controller, Dwc3DriverCell, Dwc3EndpointIn,
    Dwc3EndpointOut, Dwc3State, HS_BULK_MPS,
};
use bg95_embassy_usb::regs::DWC3_BASE;
use bg95_hal::a7::qpic_nand::{
    NandError, PageState, QpicNand, ALLOW_APPS_SECTORS, ALLOW_APPS_START_SECTOR,
    ALLOW_QDSP_SECTORS, ALLOW_QDSP_START_SECTOR, PAGES_PER_BLOCK, PAGE_SIZE, TOTAL_BLOCKS,
    TOTAL_SECTORS,
};
use bg95_sdr_proto::{encode_usb_string_desc, STRING_LANGID};
use critical_section::Mutex;
use embassy_executor::Spawner;

use crate::dsp_boot;
use crate::println;

// ---------------------------------------------------------------------------
// USB Descriptors (`VID 0x05C6, PID 0x9008, bcdDevice 0x0196`: BG95SDR Open Flasher)
//
// Reuses Qualcomm's standard EDL VID:PID (`05c6:9008`) so existing EDL udev
// rules and ModemManager ignore rules work out-of-the-box with zero extra
// permissions, while `bcdDevice = 0x0196` and interface subclass `0x46` ('F')
// unambiguously distinguish BG95SDR Open Flasher from PBL Sahara (`0x0000`).
// ---------------------------------------------------------------------------

const FLASHER_VID: u16 = 0x05C6;
const FLASHER_PID: u16 = 0x9008;
const EP_IN_ADDR: u8 = 0x81;
const EP_OUT_ADDR: u8 = 0x01;

const FLASHER_DEVICE_DESC: [u8; 18] = [
    18,
    0x01,
    0x00,
    0x02, // USB 2.00
    0x00,
    0x00,
    0x00,
    64, // bMaxPacketSize0
    (FLASHER_VID & 0xFF) as u8,
    (FLASHER_VID >> 8) as u8,
    (FLASHER_PID & 0xFF) as u8,
    (FLASHER_PID >> 8) as u8,
    0x96,
    0x01, // bcdDevice 0x0196 (BG95SDR Open Flasher marker)
    1,    // iManufacturer
    2,    // iProduct
    3,    // iSerialNumber
    1,    // bNumConfigurations
];

const FLASHER_QUALIFIER_DESC: [u8; 10] = [10, 0x06, 0x00, 0x02, 0xFF, 0x46, 0x01, 64, 1, 0];

const FLASHER_CONFIG_DESC: [u8; 32] = [
    // Configuration descriptor (9 bytes)
    9,
    0x02,
    32,
    0,
    1,    // bNumInterfaces
    1,    // bConfigurationValue
    0,    // iConfiguration
    0x80, // bmAttributes (bus-powered)
    250,  // bMaxPower (500 mA)
    // Interface 0 (9 bytes): Vendor-specific BG95 Open Flasher
    9,
    0x04,
    0,
    0,
    2,    // bNumEndpoints
    0xFF, // vendor class
    0x46, // 'F' flasher subclass
    0x01, // protocol v1
    0,
    // EP1 IN (7 bytes): Bulk IN 0x81, MPS 512
    7,
    0x05,
    EP_IN_ADDR,
    0x02,
    0x00,
    0x02,
    0,
    // EP1 OUT (7 bytes): Bulk OUT 0x01, MPS 512
    7,
    0x05,
    EP_OUT_ADDR,
    0x02,
    0x00,
    0x02,
    0,
];

// ---------------------------------------------------------------------------
// `BFL1` Protocol Constants
// ---------------------------------------------------------------------------

const BFL1_MAGIC: u32 = u32::from_le_bytes(*b"BFL1");
const BFL1_VERSION: u32 = 1;
const ERASE_MAGIC_KEY: u32 = 0x4552_4153; // "ERAS"

const OP_INFO: u16 = 0x0001;
const OP_READ_SECTORS: u16 = 0x0002;
const OP_ERASE_BLOCK: u16 = 0x0003;
const OP_WRITE_SECTOR: u16 = 0x0004;
const OP_CHECK_BBM: u16 = 0x0005;
const OP_REBOOT: u16 = 0x0006;

const STATUS_OK: u16 = 0x0000;
const STATUS_BAD_CMD: u16 = 0xE010;
const STATUS_BAD_CRC: u16 = 0xE011;
const STATUS_BAD_ARG: u16 = 0xE012;
const STATUS_NAND_UNINIT: u16 = 0xE013;

const MAX_READ_SECTORS_PER_CMD: u32 = 64;

// ---------------------------------------------------------------------------
// Static DMA & Shared State
// ---------------------------------------------------------------------------

struct DmaStateCell(UnsafeCell<Dwc3State>);
// SAFETY: accessed exclusively through `DWC3_CELL` after single-threaded init.
unsafe impl Sync for DmaStateCell {}

#[link_section = ".dma_buf"]
static DWC3_DMA: DmaStateCell = DmaStateCell(UnsafeCell::new(Dwc3State::new()));
static DWC3_CELL: Dwc3DriverCell<'static> = Dwc3DriverCell::new();
static USB_BUS: Mutex<RefCell<Option<Dwc3Bus<'static>>>> = Mutex::new(RefCell::new(None));
static USB_CONFIG: Mutex<RefCell<u8>> = Mutex::new(RefCell::new(0));
static CONFIGURED: AtomicBool = AtomicBool::new(false);

#[inline]
fn current_qtmr_ticks() -> u32 {
    unsafe { ptr::read_volatile(bg95_embassy_time::qtmr::APCS_QTMR_F0_PA as *const u32) }
}

fn delay_ms_qtmr(ms: u32) {
    let ticks = ms.saturating_mul(19_200);
    let start = current_qtmr_ticks();
    let mut guard = 0u32;
    while current_qtmr_ticks().wrapping_sub(start) < ticks && guard < 20_000_000 {
        guard += 1;
        core::hint::spin_loop();
    }
}

/// Fast nibble-table IEEE 802.3 CRC-32 (matches Python `zlib.crc32`).
const CRC32_NIBBLE_LUT: [u32; 16] = [
    0x0000_0000,
    0x1DB7_1064,
    0x3B6E_20C8,
    0x26D9_30AC,
    0x76DC_4190,
    0x6B6B_51F4,
    0x4DB2_6158,
    0x5005_713C,
    0xEDB8_8320,
    0xF00F_9344,
    0xD6D6_A3E8,
    0xCB61_B38C,
    0x9B64_C2B0,
    0x86D3_D2D4,
    0xA00A_E278,
    0xBDBDF21C,
];

fn crc32_update(mut crc: u32, data: &[u8]) -> u32 {
    crc = !crc;
    for &b in data {
        crc ^= b as u32;
        crc = (crc >> 4) ^ CRC32_NIBBLE_LUT[(crc & 0x0F) as usize];
        crc = (crc >> 4) ^ CRC32_NIBBLE_LUT[(crc & 0x0F) as usize];
    }
    !crc
}

fn encode_resp(status: u16, flags: u16, arg0: u32, arg1: u32) -> [u8; 16] {
    let mut out = [0u8; 16];
    out[0..4].copy_from_slice(&BFL1_MAGIC.to_le_bytes());
    out[4..6].copy_from_slice(&status.to_le_bytes());
    out[6..8].copy_from_slice(&flags.to_le_bytes());
    out[8..12].copy_from_slice(&arg0.to_le_bytes());
    out[12..16].copy_from_slice(&arg1.to_le_bytes());
    out
}

/// Initialize DWC3 USB 2.0 HS and spawn the open-source flasher Embassy tasks.
pub fn init_and_spawn(spawner: &Spawner) {
    let ctrl = Dwc3Controller::new(DWC3_BASE);
    let snps_id = ctrl.snps_id();
    println!(
        "  flasher    DWC3 {:#010x}  GSNPSID {:#010x}  VID:PID 05c6:9008 (bcdDevice 0x0196)",
        DWC3_BASE, snps_id
    );

    // SAFETY: called once from `main()` before any task runs.
    let dma_state: &'static mut Dwc3State = unsafe { &mut *DWC3_DMA.0.get() };
    *dma_state = Dwc3State::new();
    let mut driver = DWC3_CELL.init(ctrl, dma_state);

    let ep_in = driver
        .alloc_endpoint_in(
            EndpointType::Bulk,
            Some(EndpointAddress::from_parts(1, Direction::In)),
            HS_BULK_MPS as u16,
            0,
        )
        .expect("alloc EP1 IN 0x81");
    let ep_out = driver
        .alloc_endpoint_out(
            EndpointType::Bulk,
            Some(EndpointAddress::from_parts(1, Direction::Out)),
            HS_BULK_MPS as u16,
            0,
        )
        .expect("alloc EP1 OUT 0x01");

    // 250 ms disconnect delay so Linux cleanly drops PBL 05c6:9008 before enumerating 2c7c:0796.
    let (bus, ctrl_pipe) = driver.start_with_disconnect_delay(64, || delay_ms_qtmr(250));

    if let Ok(tok) = flasher_ep0_task(bus, ctrl_pipe) {
        spawner.spawn(tok);
    }
    if let Ok(tok) = flasher_irq_task() {
        spawner.spawn(tok);
    }
    if let Ok(tok) = flasher_io_task(ep_in, ep_out) {
        spawner.spawn(tok);
    }
}

#[embassy_executor::task]
async fn flasher_irq_task() {
    loop {
        poll_fn(|cx| {
            crate::poll_timer();
            let ev_cnt = unsafe {
                ptr::read_volatile(
                    (DWC3_BASE + bg95_embassy_usb::regs::gevntcount(0)) as *const u32,
                )
            } & bg95_embassy_usb::regs::GEVNTCOUNT_MASK;
            if ev_cnt >= 4 {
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
}

#[embassy_executor::task]
async fn flasher_ep0_task(mut bus: Dwc3Bus<'static>, mut ctrl: Dwc3ControlPipe<'static>) {
    bus.enable().await;
    critical_section::with(|cs| {
        *USB_BUS.borrow(cs).borrow_mut() = Some(bus);
    });
    let _ = critical_section::with(|cs| {
        USB_BUS
            .borrow(cs)
            .borrow()
            .as_ref()
            .map(|b| b.poll_hardware())
            .unwrap_or(0)
    });

    let mut buf = [0u8; 256];
    loop {
        let setup = ctrl.setup().await;
        let bm_req = setup[0];
        let b_req = setup[1];
        let w_val = u16::from_le_bytes([setup[2], setup[3]]);
        let w_len = u16::from_le_bytes([setup[6], setup[7]]) as usize;
        let req_type = (bm_req >> 5) & 0x03;

        if req_type != 0 {
            ctrl.reject().await;
            continue;
        }

        match b_req {
            // GET_STATUS (0x00)
            0x00 => {
                let r = [0u8, 0u8];
                let n = r.len().min(w_len);
                if ctrl.data_in(&r[..n], true, true).await.is_ok() {
                    ctrl.accept().await;
                }
            }
            // CLEAR_FEATURE (0x01) / SET_FEATURE (0x03)
            0x01 | 0x03 => ctrl.accept().await,
            // SET_ADDRESS (0x05)
            0x05 => {
                let addr = (w_val & 0x7F) as u8;
                ctrl.accept_set_address(addr).await;
            }
            // GET_DESCRIPTOR (0x06)
            0x06 => {
                let desc_type = (w_val >> 8) as u8;
                let desc_idx = (w_val & 0xFF) as u8;
                let full_len: Option<usize> = match desc_type {
                    0x01 => {
                        buf[..FLASHER_DEVICE_DESC.len()].copy_from_slice(&FLASHER_DEVICE_DESC);
                        Some(FLASHER_DEVICE_DESC.len())
                    }
                    0x02 | 0x07 => {
                        buf[..FLASHER_CONFIG_DESC.len()].copy_from_slice(&FLASHER_CONFIG_DESC);
                        if desc_type == 0x07 {
                            buf[1] = 0x07;
                        }
                        Some(FLASHER_CONFIG_DESC.len())
                    }
                    0x06 => {
                        buf[..FLASHER_QUALIFIER_DESC.len()]
                            .copy_from_slice(&FLASHER_QUALIFIER_DESC);
                        Some(FLASHER_QUALIFIER_DESC.len())
                    }
                    0x03 => match desc_idx {
                        0 => {
                            buf[..STRING_LANGID.len()].copy_from_slice(&STRING_LANGID);
                            Some(STRING_LANGID.len())
                        }
                        1 => Some(encode_usb_string_desc("BG95SDR", &mut buf)),
                        2 => Some(encode_usb_string_desc("BG95SDR Open Flasher", &mut buf)),
                        3 => Some(encode_usb_string_desc("BG95FLSH", &mut buf)),
                        _ => None,
                    },
                    _ => None,
                };
                if let Some(fl) = full_len {
                    let n = fl.min(w_len);
                    if ctrl.data_in(&buf[..n], true, true).await.is_ok() {
                        ctrl.accept().await;
                    }
                } else {
                    ctrl.reject().await;
                }
            }
            // GET_CONFIGURATION (0x08)
            0x08 => {
                let cfg = critical_section::with(|cs| *USB_CONFIG.borrow(cs).borrow());
                let r = [cfg];
                let n = r.len().min(w_len);
                if ctrl.data_in(&r[..n], true, true).await.is_ok() {
                    ctrl.accept().await;
                }
            }
            // SET_CONFIGURATION (0x09)
            0x09 => {
                let cfg = (w_val & 0xFF) as u8;
                let enable = cfg == 1;
                critical_section::with(|cs| {
                    *USB_CONFIG.borrow(cs).borrow_mut() = cfg;
                    if let Some(b) = USB_BUS.borrow(cs).borrow_mut().as_mut() {
                        b.endpoint_set_enabled(
                            EndpointAddress::from_parts(1, Direction::Out),
                            enable,
                        );
                        b.endpoint_set_enabled(
                            EndpointAddress::from_parts(1, Direction::In),
                            enable,
                        );
                    }
                });
                CONFIGURED.store(enable, Ordering::Release);
                wake_all();
                ctrl.accept().await;
            }
            // GET_INTERFACE (0x0A)
            0x0A => {
                let r = [0u8];
                let n = r.len().min(w_len);
                if ctrl.data_in(&r[..n], true, true).await.is_ok() {
                    ctrl.accept().await;
                }
            }
            // SET_INTERFACE (0x0B)
            0x0B => ctrl.accept().await,
            _ => ctrl.reject().await,
        }
    }
}

async fn write_exact(ep_in: &mut Dwc3EndpointIn<'static>, data: &[u8]) -> Result<(), ()> {
    let mut off = 0usize;
    while off < data.len() {
        let end = (off + HS_BULK_MPS).min(data.len());
        ep_in.write(&data[off..end]).await.map_err(|_| ())?;
        off = end;
    }
    Ok(())
}

async fn read_exact(ep_out: &mut Dwc3EndpointOut<'static>, dst: &mut [u8]) -> Result<(), ()> {
    let mut off = 0usize;
    while off < dst.len() {
        let take = (dst.len() - off).min(HS_BULK_MPS);
        let n = ep_out
            .read(&mut dst[off..off + take])
            .await
            .map_err(|_| ())?;
        if n == 0 {
            return Err(());
        }
        off += n;
    }
    Ok(())
}

#[embassy_executor::task]
async fn flasher_io_task(
    mut ep_in: Dwc3EndpointIn<'static>,
    mut ep_out: Dwc3EndpointOut<'static>,
) {
    // Initialize QPIC lazily on first NAND command (after USB 2.0 HS enumeration completes).
    let mut nand: Option<Result<QpicNand, NandError>> = None;
    let mut cmd_buf = [0u8; HS_BULK_MPS];
    let mut page_buf = [0u8; PAGE_SIZE];

    loop {
        ep_out.wait_enabled().await;
        ep_in.wait_enabled().await;

        let got = match ep_out.read(&mut cmd_buf).await {
            Ok(n) => n,
            Err(_) => continue,
        };
        if got < 16 {
            let r = encode_resp(STATUS_BAD_CMD, 0, got as u32, 0);
            let _ = write_exact(&mut ep_in, &r).await;
            continue;
        }

        let magic = u32::from_le_bytes([cmd_buf[0], cmd_buf[1], cmd_buf[2], cmd_buf[3]]);
        let op = u16::from_le_bytes([cmd_buf[4], cmd_buf[5]]);
        let _flags = u16::from_le_bytes([cmd_buf[6], cmd_buf[7]]);
        let arg0 = u32::from_le_bytes([cmd_buf[8], cmd_buf[9], cmd_buf[10], cmd_buf[11]]);
        let arg1 = u32::from_le_bytes([cmd_buf[12], cmd_buf[13], cmd_buf[14], cmd_buf[15]]);

        if magic != BFL1_MAGIC {
            let r = encode_resp(STATUS_BAD_CMD, 0, magic, 0);
            let _ = write_exact(&mut ep_in, &r).await;
            continue;
        }

        if op != OP_REBOOT && nand.is_none() {
            nand = Some(QpicNand::init());
        }

        match op {
            OP_INFO => {
                let mut info = [0u8; 80];
                info[0..4].copy_from_slice(&BFL1_MAGIC.to_le_bytes());
                info[4..8].copy_from_slice(&BFL1_VERSION.to_le_bytes());
                info[12..16].copy_from_slice(&(PAGE_SIZE as u32).to_le_bytes());
                info[16..20].copy_from_slice(&PAGES_PER_BLOCK.to_le_bytes());
                info[20..24].copy_from_slice(&TOTAL_SECTORS.to_le_bytes());
                info[24..28].copy_from_slice(&TOTAL_BLOCKS.to_le_bytes());
                info[28..32].copy_from_slice(&ALLOW_QDSP_START_SECTOR.to_le_bytes());
                info[32..36].copy_from_slice(&ALLOW_QDSP_SECTORS.to_le_bytes());
                info[36..40].copy_from_slice(&ALLOW_APPS_START_SECTOR.to_le_bytes());
                info[40..44].copy_from_slice(&ALLOW_APPS_SECTORS.to_le_bytes());
                let status = match nand.as_ref() {
                    Some(Ok(q)) => {
                        info[8..12].copy_from_slice(&q.nand_id.to_le_bytes());
                        info[44..48].copy_from_slice(&q.boot_regs.chip_select.to_le_bytes());
                        info[48..52].copy_from_slice(&q.boot_regs.flash_status.to_le_bytes());
                        info[52..56].copy_from_slice(&q.boot_regs.dev0_cfg0.to_le_bytes());
                        info[56..60].copy_from_slice(&q.boot_regs.dev0_cfg1.to_le_bytes());
                        info[60..64].copy_from_slice(&q.boot_regs.dev0_ecc_cfg.to_le_bytes());
                        info[64..68].copy_from_slice(&q.boot_regs.read_id.to_le_bytes());
                        info[68..72].copy_from_slice(&q.boot_regs.erased_cfg.to_le_bytes());
                        info[72..76].copy_from_slice(&q.boot_regs.ecc_buf_cfg.to_le_bytes());
                        STATUS_OK
                    }
                    Some(Err(e)) => *e as u16,
                    None => STATUS_NAND_UNINIT,
                };
                let crc = crc32_update(0, &info[..76]);
                info[76..80].copy_from_slice(&crc.to_le_bytes());
                let _ = write_exact(&mut ep_in, &info).await;
                let r = encode_resp(status, 0, info.len() as u32, crc);
                let _ = write_exact(&mut ep_in, &r).await;
            }

            OP_READ_SECTORS => {
                let start = arg0;
                let count = arg1;
                if count == 0
                    || count > MAX_READ_SECTORS_PER_CMD
                    || start.saturating_add(count) > TOTAL_SECTORS
                {
                    let r = encode_resp(STATUS_BAD_ARG, 0, start, count);
                    let _ = write_exact(&mut ep_in, &r).await;
                    continue;
                }
                let q = match nand.as_mut() {
                    Some(Ok(q)) => q,
                    _ => {
                        let r = encode_resp(STATUS_NAND_UNINIT, 0, 0, 0);
                        let _ = write_exact(&mut ep_in, &r).await;
                        continue;
                    }
                };
                let mut status = STATUS_OK;
                let mut erased_cnt = 0u16;
                let mut ok_cnt = 0u32;
                let mut crc = 0u32;
                for i in 0..count {
                    match q.read_page_ecc(start + i, &mut page_buf) {
                        Ok(PageState::Programmed) => ok_cnt += 1,
                        Ok(PageState::Erased) => {
                            ok_cnt += 1;
                            erased_cnt = erased_cnt.saturating_add(1);
                        }
                        Err(e) => {
                            if status == STATUS_OK {
                                status = e as u16;
                            }
                            page_buf.fill(0x00);
                        }
                    }
                    crc = crc32_update(crc, &page_buf);
                    if write_exact(&mut ep_in, &page_buf).await.is_err() {
                        break;
                    }
                }
                let r = encode_resp(
                    status,
                    erased_cnt,
                    if status == STATUS_OK { ok_cnt } else { q.last_status },
                    crc,
                );
                let _ = write_exact(&mut ep_in, &r).await;
            }

            OP_ERASE_BLOCK => {
                if arg1 != ERASE_MAGIC_KEY {
                    let r = encode_resp(NandError::Forbidden as u16, 0, arg0, 0);
                    let _ = write_exact(&mut ep_in, &r).await;
                    continue;
                }
                let status = match nand.as_mut() {
                    Some(Ok(q)) => match q.erase_block(arg0) {
                        Ok(()) => STATUS_OK,
                        Err(e) => e as u16,
                    },
                    _ => STATUS_NAND_UNINIT,
                };
                let r = encode_resp(status, 0, arg0, 0);
                let _ = write_exact(&mut ep_in, &r).await;
            }

            OP_WRITE_SECTOR => {
                let sector = arg0;
                let expected_crc = arg1;
                if read_exact(&mut ep_out, &mut page_buf).await.is_err() {
                    let r = encode_resp(STATUS_BAD_ARG, 0, sector, 0);
                    let _ = write_exact(&mut ep_in, &r).await;
                    continue;
                }
                let actual_crc = crc32_update(0, &page_buf);
                if actual_crc != expected_crc {
                    let r = encode_resp(STATUS_BAD_CRC, 0, sector, actual_crc);
                    let _ = write_exact(&mut ep_in, &r).await;
                    continue;
                }
                let status = match nand.as_mut() {
                    Some(Ok(q)) => match q.write_page_ecc(sector, &page_buf) {
                        Ok(()) => STATUS_OK,
                        Err(e) => e as u16,
                    },
                    _ => STATUS_NAND_UNINIT,
                };
                let r = encode_resp(status, 0, sector, actual_crc);
                let _ = write_exact(&mut ep_in, &r).await;
            }

            OP_CHECK_BBM => {
                let (status, is_bad) = match nand.as_mut() {
                    Some(Ok(q)) => match q.is_bad_block(arg0) {
                        Ok(b) => (STATUS_OK, u32::from(b)),
                        Err(e) => (e as u16, q.last_status),
                    },
                    _ => (STATUS_NAND_UNINIT, 0),
                };
                let r = encode_resp(status, 0, arg0, is_bad);
                let _ = write_exact(&mut ep_in, &r).await;
            }

            OP_REBOOT => {
                let r = encode_resp(STATUS_OK, 0, arg0, 0);
                let _ = write_exact(&mut ep_in, &r).await;
                delay_ms_qtmr(50);
                dsp_boot::reboot_warm(false);
            }

            _ => {
                let r = encode_resp(STATUS_BAD_CMD, op, arg0, arg1);
                let _ = write_exact(&mut ep_in, &r).await;
            }
        }
    }
}
