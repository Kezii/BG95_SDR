//! Hardware-faithful Synopsys DWC3 USB 2.0 HS Device Controller driver.
//!
//! Matches both real MDM9205 silicon (`apps.elf` `snps_dcd`) and the QEMU
//! `mdm9205_dwc3.c` hardware model:
//! - Global init: `DCTL.CSFTRST`, `GCTL.PRTCAP=DEVICE`, `GSBUSCFG0=0x0E`,
//!   `DCFG` High-Speed, `GEVNT0` 64-entry event ring, `DEVTEN`.
//! - QSCRATCH `0x01AF_8810` VBUS override (`UTMI_OTG_VBUS_VALID | SW_SESSVLD_SEL`).
//! - `DEPCMD` commands (`DEPSTARTCFG`, `SETEPCONFIG`, `SETTRANSFRESOURCE`,
//!   `STARTTRANSFER` with `PAR0 = TDAddrHi, PAR1 = TDAddrLo`, `ENDTRANSFER`,
//!   `SETSTALL`, `CLEARSTALL`).
//! - 16-byte DMA Transfer Request Blocks ([`Trb`]) for EP0 Control + Bulk IN/OUT
//!   (`EP1 IN 0x81` = phys EP 3, `EP1 OUT 0x01` = phys EP 2).
//! - Full Embassy [`crate::driver::Driver`] / [`crate::driver::Bus`] /
//!   [`crate::driver::ControlPipe`] / [`crate::driver::EndpointIn`] /
//!   [`crate::driver::EndpointOut`] async wrappers.

use core::cell::RefCell;
use core::future::poll_fn;
use core::task::{Poll, Waker};

use critical_section::Mutex;

use crate::driver::{
    Bus, ControlPipe, Direction, Driver, Endpoint, EndpointAddress, EndpointAllocError,
    EndpointError, EndpointIn, EndpointInfo, EndpointOut, EndpointType, Event, Unsupported,
};
use crate::regs::*;

/// Number of 32-bit event words in the DWC3 hardware event buffer (1024 bytes).
pub const EVBUF_WORDS: usize = 256;
/// Number of 32-bit event words in the software bus-event FIFO.
const BUS_EVENT_QUEUE_CAP: usize = 16;
/// Maximum poll iterations waiting for `DEPCMD.CMDACT` / `DCTL.CSFTRST` clear.
const CMD_POLL_LIMIT: u32 = 100_000;
/// Maximum packet size for USB 2.0 High-Speed Bulk endpoints.
pub const HS_BULK_MPS: usize = 512;
/// Maximum packet size for USB 2.0 High-Speed EP0.
pub const HS_EP0_MPS: usize = 64;

/// Abstract 32-bit MMIO register bus (enables host unit tests without hardware).
pub trait MmioBus {
    fn read32(&self, offset: usize) -> u32;
    fn write32(&self, offset: usize, val: u32);
}

/// Real volatile MMIO bus rooted at a physical/virtual base address (`0x01A0_0000`).
#[derive(Debug, Clone, Copy)]
#[repr(transparent)]
pub struct VolatileMmio {
    base: usize,
}

impl VolatileMmio {
    /// Wrap a DWC3 MMIO base address (default [`DWC3_BASE`] = `0x01A0_0000`).
    pub const fn new(base: usize) -> Self {
        Self { base }
    }

    pub const fn base(&self) -> usize {
        self.base
    }
}

impl MmioBus for VolatileMmio {
    #[inline(always)]
    fn read32(&self, offset: usize) -> u32 {
        // SAFETY: caller supplies the mapped DWC3 MMIO base and `offset` is a
        // 4-byte aligned register offset from `crate::regs`.
        unsafe { core::ptr::read_volatile((self.base + offset) as *const u32) }
    }

    #[inline(always)]
    fn write32(&self, offset: usize, val: u32) {
        // SAFETY: caller supplies the mapped DWC3 MMIO base and `offset` is a
        // 4-byte aligned register offset from `crate::regs`.
        unsafe { core::ptr::write_volatile((self.base + offset) as *mut u32, val) }
    }
}

/// Synopsys DWC3 16-byte DMA Transfer Request Block (TRB).
#[repr(C, align(16))]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Trb {
    /// Buffer Pointer Low (32-bit DMA address).
    pub bpl: u32,
    /// Buffer Pointer High.
    pub bph: u32,
    /// Transfer length in `[23:0]` (decremented by hardware on completion) and status `[31:28]`.
    pub size: u32,
    /// Control flags (`HWO`, `LST`, `CHN`, `TRBCTL`, `ISP_IMI`, `IOC`).
    pub ctrl: u32,
}

impl Trb {
    pub const fn zeroed() -> Self {
        Self {
            bpl: 0,
            bph: 0,
            size: 0,
            ctrl: 0,
        }
    }

    /// Construct a TRB with the given DMA address, byte length, `TRBCTL`, and flags.
    pub const fn new(buf_addr: u64, len: u32, trbctl: u32, extra_flags: u32) -> Self {
        Self {
            bpl: buf_addr as u32,
            bph: (buf_addr >> 32) as u32,
            size: len & TRB_SIZE_MASK,
            ctrl: TRB_CTRL_HWO | ((trbctl & 0x3F) << TRB_CTRL_TRBCTL_SHIFT) | extra_flags,
        }
    }

    /// EP0 Setup TRB (8 bytes, `LST | IOC`).
    pub const fn setup(buf_addr: u64) -> Self {
        Self::new(
            buf_addr,
            8,
            TRBCTL_CONTROL_SETUP,
            TRB_CTRL_LST | TRB_CTRL_IOC,
        )
    }

    /// EP0 Data stage TRB (`LST | IOC | ISP_IMI`).
    pub const fn control_data(buf_addr: u64, len: u32) -> Self {
        Self::new(
            buf_addr,
            len,
            TRBCTL_CONTROL_DATA,
            TRB_CTRL_LST | TRB_CTRL_IOC | TRB_CTRL_ISP_IMI,
        )
    }

    /// EP0 2-stage Status TRB (no data stage, `LST | IOC | ISP_IMI`).
    pub const fn status2(buf_addr: u64) -> Self {
        Self::new(
            buf_addr,
            0,
            TRBCTL_CONTROL_STATUS2,
            TRB_CTRL_LST | TRB_CTRL_IOC | TRB_CTRL_ISP_IMI,
        )
    }

    /// EP0 3-stage Status TRB (after data stage, `LST | IOC | ISP_IMI`).
    pub const fn status3(buf_addr: u64) -> Self {
        Self::new(
            buf_addr,
            0,
            TRBCTL_CONTROL_STATUS3,
            TRB_CTRL_LST | TRB_CTRL_IOC | TRB_CTRL_ISP_IMI,
        )
    }

    /// Normal Bulk/Interrupt data TRB (`LST | IOC | ISP_IMI`, single-TRB TD).
    pub const fn normal(buf_addr: u64, len: u32) -> Self {
        Self::new(
            buf_addr,
            len,
            TRBCTL_NORMAL,
            TRB_CTRL_LST | TRB_CTRL_IOC | TRB_CTRL_ISP_IMI,
        )
    }

    /// Normal Bulk IN circular-ring TRB (`LST = 0`, `CHN = 0`, optional `IOC`).
    /// Keeps the endpoint transfer continuously active across back-to-back TRBs.
    pub const fn normal_ring(buf_addr: u64, len: u32, ioc: bool) -> Self {
        Self::new(
            buf_addr,
            len,
            TRBCTL_NORMAL,
            if ioc { TRB_CTRL_IOC } else { 0 },
        )
    }

    /// Link TRB pointing to the next TRB ring segment.
    pub const fn link(next_trb_addr: u64) -> Self {
        Self::new(next_trb_addr, 0, TRBCTL_LINK_TRB, 0)
    }

    /// Remaining (untransferred) byte count after hardware completion.
    pub const fn remaining(&self) -> u32 {
        self.size & TRB_SIZE_MASK
    }

    /// Returns `true` while hardware still owns this TRB.
    pub const fn hw_owned(&self) -> bool {
        (self.ctrl & TRB_CTRL_HWO) != 0
    }
}

/// Decoded 32-bit DWC3 event word from the hardware event ring.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Dwc3Event {
    Disconnect,
    UsbReset,
    ConnectDone { speed: u8 },
    LinkStateChange { state: u8 },
    Wakeup,
    Suspend,
    Sof,
    EpXferComplete { phys_ep: u8, status: u8 },
    EpXferInProgress { phys_ep: u8, status: u8 },
    EpXferNotReady { phys_ep: u8, stage: u8 },
    EpCmdComplete { phys_ep: u8, status: u8 },
    Raw(u32),
}

impl Dwc3Event {
    /// Decode a raw 32-bit Synopsys DWC3 event word.
    pub const fn decode(word: u32) -> Self {
        if (word & EVENT_IS_NON_EP) == 0 {
            let phys_ep = ((word >> DEPEVT_EPNUM_SHIFT) & DEPEVT_EPNUM_MASK) as u8;
            let etype = ((word >> DEPEVT_TYPE_SHIFT) & DEPEVT_TYPE_MASK) as u8;
            let status = ((word >> DEPEVT_STATUS_SHIFT) & DEPEVT_STATUS_MASK) as u8;
            match etype {
                DEPEVT_XFERCOMPLETE => Self::EpXferComplete { phys_ep, status },
                DEPEVT_XFERINPROGRESS => Self::EpXferInProgress { phys_ep, status },
                DEPEVT_XFERNOTREADY => Self::EpXferNotReady {
                    phys_ep,
                    stage: status & 0x3,
                },
                DEPEVT_EPCMDCMPLT => Self::EpCmdComplete { phys_ep, status },
                _ => Self::Raw(word),
            }
        } else {
            let dtype = ((word >> DEVT_TYPE_SHIFT) & DEVT_TYPE_MASK) as u8;
            let info = ((word >> DEVT_INFO_SHIFT) & 0xF) as u8;
            match dtype {
                DEVT_DISCONN => Self::Disconnect,
                DEVT_USBRST => Self::UsbReset,
                DEVT_CONNECTDONE => Self::ConnectDone { speed: info },
                DEVT_ULSTCHNG => Self::LinkStateChange { state: info },
                DEVT_WAKEUP => Self::Wakeup,
                DEVT_SUSPEND => Self::Suspend,
                DEVT_SOF => Self::Sof,
                _ => Self::Raw(word),
            }
        }
    }
}

/// Statically allocated DMA-aligned buffers and transfer state for DWC3.
///
/// Place in uncached/DMA-coherent memory (or clean/invalidate D-cache around
/// transfers on Cortex-A7 with MMU on).
#[repr(C, align(64))]
pub struct Dwc3State {
    /// Hardware event buffer 0 (256 bytes, 64 x 32-bit event words).
    pub evbuf: [u32; EVBUF_WORDS],
    /// EP0 OUT Setup/Data/Status TRB.
    pub ep0_out_trb: Trb,
    /// EP0 IN Data/Status TRB.
    pub ep0_in_trb: Trb,
    /// EP1 OUT (phys EP 2) Bulk TRB.
    pub ep1_out_trb: Trb,
    /// EP1 IN (phys EP 3) Bulk TRB.
    pub ep1_in_trb: Trb,
    /// 8-byte EP0 SETUP DMA buffer (aligned to 16 bytes).
    pub ep0_setup_buf: [u8; 16],
    /// 512-byte EP0 control data bounce buffer.
    pub ep0_data_buf: [u8; HS_BULK_MPS],
    /// 512-byte Bulk OUT (`0x01`) DMA bounce buffer.
    pub bulk_out_buf: [u8; HS_BULK_MPS],
    /// 512-byte Bulk IN (`0x81`) DMA bounce buffer.
    pub bulk_in_buf: [u8; HS_BULK_MPS],
    /// Software cursor inside `evbuf` (`0..EVBUF_WORDS`).
    pub ev_rd_idx: usize,
    /// Active transfer resource index per physical endpoint (`0..15`).
    pub rsc_idx: [u8; NUM_PHYS_EPS],
    /// Negotiated USB speed (`0 = HS`, `1 = FS`).
    pub speed: u8,
    /// Last programmed USB device address.
    pub dev_addr: u8,
    /// Pending EP0 transfer direction (true = Device->Host IN).
    pub ep0_expect_in: bool,
    /// True when EP0 had a non-zero data stage (selects STATUS3 vs STATUS2).
    pub ep0_has_data: bool,
    /// True after DWC3 delivers `DEPEVT_XFERNOTREADY(Control Status)` on EP0/EP1.
    pub ep0_status_nrdy: bool,
    /// Set on `UsbReset` so any in-flight EP0 `data_in`/`data_out`/`accept` aborts
    /// cleanly and re-arms `CONTROL_SETUP` instead of stalling forever.
    pub ep0_aborted: bool,
    /// When `true` (real Synopsys DWC3 silicon in `init_soft_reenum`), 3-stage
    /// `accept()` waits for `DEPEVT_XFERNOTREADY(Control Status)` before arming
    /// `TRBCTL_CONTROL_STATUS3` per DWC3 Databook §8.4.2.1.
    pub wait_status_nrdy: bool,
    /// Completion flags set by `process_event` / IRQ handler (`XferComplete`).
    pub ep_done: [bool; NUM_PHYS_EPS],
    /// Progress flags set by `EpXferInProgress` for continuous circular TRB rings.
    pub ep_progress: [bool; NUM_PHYS_EPS],
    /// True while a continuous circular TRB ring (`LST=0`) is active on `phys_ep`.
    pub ep_ring_active: [bool; NUM_PHYS_EPS],
    /// Last received length for OUT transfers (`requested - remaining`).
    pub ep_xfer_len: [usize; NUM_PHYS_EPS],
    /// Enabled mask for non-EP0 endpoints.
    pub ep_enabled: u16,
    /// Stalled mask for endpoints.
    pub ep_stalled: u16,
    /// Software FIFO of Embassy bus events.
    bus_events: [Option<Event>; BUS_EVENT_QUEUE_CAP],
    bus_ev_head: usize,
    bus_ev_tail: usize,
}

impl Dwc3State {
    pub const fn new() -> Self {
        Self {
            evbuf: [0; EVBUF_WORDS],
            ep0_out_trb: Trb::zeroed(),
            ep0_in_trb: Trb::zeroed(),
            ep1_out_trb: Trb::zeroed(),
            ep1_in_trb: Trb::zeroed(),
            ep0_setup_buf: [0; 16],
            ep0_data_buf: [0; HS_BULK_MPS],
            bulk_out_buf: [0; HS_BULK_MPS],
            bulk_in_buf: [0; HS_BULK_MPS],
            ev_rd_idx: 0,
            rsc_idx: [0; NUM_PHYS_EPS],
            speed: 0,
            dev_addr: 0,
            ep0_expect_in: false,
            ep0_has_data: false,
            ep0_status_nrdy: false,
            ep0_aborted: false,
            wait_status_nrdy: false,
            ep_done: [false; NUM_PHYS_EPS],
            ep_progress: [false; NUM_PHYS_EPS],
            ep_ring_active: [false; NUM_PHYS_EPS],
            ep_xfer_len: [0; NUM_PHYS_EPS],
            ep_enabled: 0x0003,
            ep_stalled: 0,
            bus_events: [None; BUS_EVENT_QUEUE_CAP],
            bus_ev_head: 0,
            bus_ev_tail: 0,
        }
    }

    pub fn push_bus_event(&mut self, ev: Event) {
        let next = (self.bus_ev_tail + 1) % BUS_EVENT_QUEUE_CAP;
        if next != self.bus_ev_head {
            self.bus_events[self.bus_ev_tail] = Some(ev);
            self.bus_ev_tail = next;
        }
    }

    pub fn pop_bus_event(&mut self) -> Option<Event> {
        if self.bus_ev_head == self.bus_ev_tail {
            return None;
        }
        let ev = self.bus_events[self.bus_ev_head].take();
        self.bus_ev_head = (self.bus_ev_head + 1) % BUS_EVENT_QUEUE_CAP;
        ev
    }
}

impl Default for Dwc3State {
    fn default() -> Self {
        Self::new()
    }
}

/// Hardware-faithful Synopsys DWC3 device controller.
#[derive(Debug, Clone, Copy)]
pub struct Dwc3Controller<B: MmioBus = VolatileMmio> {
    mmio: B,
}

impl Dwc3Controller<VolatileMmio> {
    /// Construct a controller bound to a raw MMIO base (default [`DWC3_BASE`]).
    pub const fn new(base: usize) -> Self {
        Self {
            mmio: VolatileMmio::new(base),
        }
    }
}

impl<B: MmioBus> Dwc3Controller<B> {
    /// Construct a controller with a custom [`MmioBus`] (for testing or custom VA).
    pub const fn with_bus(mmio: B) -> Self {
        Self { mmio }
    }

    pub fn bus(&self) -> &B {
        &self.mmio
    }

    pub fn bus_mut(&mut self) -> &mut B {
        &mut self.mmio
    }

    /// Read Synopsys core ID (`GSNPSID`, expected `0x5533_320A` on MDM9205).
    pub fn snps_id(&self) -> u32 {
        self.mmio.read32(GSNPSID)
    }

    /// Read `GHWPARAMS3` (expected `0x0821_0084` -> 16 EPs, 8 IN EPs).
    pub fn hw_params3(&self) -> u32 {
        self.mmio.read32(GHWPARAMS3)
    }

    /// Read `DSTS` device status.
    pub fn status(&self) -> u32 {
        self.mmio.read32(DSTS)
    }

    /// Read `DALEPENA` active endpoint bitmap.
    pub fn active_endpoints(&self) -> u32 {
        self.mmio.read32(DALEPENA)
    }

    /// Issue a `DEPCMD` to physical endpoint `phys_ep` and wait for `CMDACT` clear.
    /// Returns the final `DEPCMD` register value (containing `XferRscIdx` in `[22:16]`).
    pub fn ep_cmd(&mut self, phys_ep: u8, cmd: u32, par0: u32, par1: u32, par2: u32) -> u32 {
        self.mmio.write32(depcmdpar2(phys_ep), par2);
        self.mmio.write32(depcmdpar1(phys_ep), par1);
        self.mmio.write32(depcmdpar0(phys_ep), par0);
        self.mmio.write32(depcmd(phys_ep), cmd | DEPCMD_CMDACT);
        let mut guard = 0u32;
        loop {
            let v = self.mmio.read32(depcmd(phys_ep));
            if (v & DEPCMD_CMDACT) == 0 || guard >= CMD_POLL_LIMIT {
                return v;
            }
            guard += 1;
        }
    }

    /// Soft re-enumeration for volatile EDL boot where Qualcomm PBL has ALREADY
    /// initialized and tuned QUSB2PHY, GCC USB clocks, GCTL, and TX/RX FIFOs:
    /// drops `DCTL.RUN_STOP = 0`, waits `disconnect_delay` so the USB host
    /// disconnects `05c6:9008`, drains stale PBL events, repoints `GEVNT0` and
    /// `EP0` without issuing `DCTL.CSFTRST` (which would wipe PBL's live UTMI
    /// PHY lock), and resets `DCFG.DEVADDR = 0`.
    pub fn init_soft_reenum(
        &mut self,
        state: &mut Dwc3State,
        disconnect_delay: impl FnOnce(),
    ) {
        // 1. Cleanly stop controller (DCTL.RUN_STOP = 0) so host detects disconnect.
        let prev_dctl = self.mmio.read32(DCTL);
        self.mmio.write32(DCTL, prev_dctl & !DCTL_RUN_STOP);
        if (prev_dctl & DCTL_RUN_STOP) != 0 {
            let mut hlt_guard = 0u32;
            while (self.mmio.read32(DSTS) & DSTS_DEVCTRLHLT) == 0 && hlt_guard < 100_000 {
                hlt_guard += 1;
            }
        }
        disconnect_delay();

        // 2. Cleanly end any stale PBL transfers on EP0..EP3 before repointing rings
        //    and drain any stale PBL events from Event Buffer 0.
        let prev_ena = self.mmio.read32(DALEPENA);
        for ep in 0..4u8 {
            if (prev_ena & (1u32 << ep)) != 0 {
                self.end_transfer(ep, 1);
                if ep >= 2 {
                    self.stall_ep(ep, false);
                }
            }
        }
        let stale = self.mmio.read32(gevntcount(0)) & GEVNTCOUNT_MASK;
        if stale > 0 {
            self.mmio.write32(gevntcount(0), stale);
        }

        // 3. Reset device address to 0 (keep HS speed + existing DCFG/GCTL/PHY tuning).
        let dcfg = (self.mmio.read32(DCFG) & !(DCFG_DEVADDR_MASK | DCFG_SPEED_MASK | DCFG_LPMCAP))
            | DCFG_HIGHSPEED;
        self.mmio.write32(DCFG, dcfg);

        // 4. Disable any non-EP0 endpoints left enabled by PBL, then repoint Event Buffer 0.
        self.mmio.write32(DALEPENA, 0x0000_0003);
        state.ev_rd_idx = 0;
        let ev_addr = state.evbuf.as_ptr() as usize as u64;
        let ev_bytes = (EVBUF_WORDS * 4) as u32;
        self.mmio.write32(gevntadrlo(0), ev_addr as u32);
        self.mmio.write32(gevntadrhi(0), (ev_addr >> 32) as u32);
        self.mmio.write32(gevntsiz(0), ev_bytes & GEVNTSIZ_SIZE_MASK);
        self.mmio.write32(gevntcount(0), 0);

        // 5. Enable device events (matching firehose.elf DEVTEN = 0x47 + standard events).
        self.mmio.write32(DEVTEN, DEVTEN_DEFAULT);

        // 6. Re-initialize EP0 OUT (0) & EP0 IN (1) transfer resources and config.
        self.ep_cmd(0, DEPCMD_DEPSTARTCFG, 0, 0, 0);
        self.configure_ep(0, EP_TYPE_CONTROL, HS_EP0_MPS as u16, 0, 0, false);
        self.configure_ep(1, EP_TYPE_CONTROL, HS_EP0_MPS as u16, 0, 0, true);
        self.ep_cmd(0, DEPCMD_SETTRANSFRESOURCE, 1, 0, 0);
        self.ep_cmd(1, DEPCMD_SETTRANSFRESOURCE, 1, 0, 0);

        self.mmio.write32(DALEPENA, 0x0000_0003);
        state.ep_enabled = 0x0003;
        state.ep_stalled = 0;
        state.dev_addr = 0;
        state.ep0_status_nrdy = false;
        state.ep0_aborted = false;
        state.wait_status_nrdy = true;
    }

    /// Clean EDL-mode device soft-reset (`DCTL.CSFTRST = 1`) preserving PBL's
    /// live QUSB2PHY, QSCRATCH, `GSBUSCFG0` AXI attributes, and TX/RX FIFO
    /// sizing, while resetting DWC3's internal `GEVNT0` write pointer to `0`
    /// and releasing all PBL Sahara endpoint transfer resources.
    pub fn init_edl_csftrst(
        &mut self,
        state: &mut Dwc3State,
        disconnect_delay: impl FnOnce(),
    ) {
        // 1. Cleanly stop controller (DCTL.RUN_STOP = 0) so host detects disconnect.
        let prev_dctl = self.mmio.read32(DCTL);
        self.mmio.write32(DCTL, prev_dctl & !DCTL_RUN_STOP);
        if (prev_dctl & DCTL_RUN_STOP) != 0 {
            let mut hlt_guard = 0u32;
            while (self.mmio.read32(DSTS) & DSTS_DEVCTRLHLT) == 0 && hlt_guard < 100_000 {
                hlt_guard += 1;
            }
        }
        disconnect_delay();

        // 2. Device soft-reset (DCTL.CSFTRST = 1) ONLY — do NOT clobber GSBUSCFG0
        //    AXI cache/burst attributes, QSCRATCH_RAM1_REG, or QUSB2PHY registers!
        self.mmio.write32(DCTL, DCTL_CSFTRST);
        let mut guard = 0u32;
        while (self.mmio.read32(DCTL) & DCTL_CSFTRST) != 0 && guard < CMD_POLL_LIMIT {
            guard += 1;
        }

        // 3. Match firehose.elf (FUN_08c55250 + FUN_08c53a7c):
        //    GCTL.PRTCAP=DEVICE, GSBUSCFG1[11:8]=0xE, DCFG HS+NUMP=3, DCTL HIRDTHRES.
        let gctl = (self.mmio.read32(GCTL) & !GCTL_PRTCAP_MASK) | GCTL_PRTCAP_DEVICE;
        self.mmio.write32(GCTL, gctl);
        let gsbus1 = (self.mmio.read32(GSBUSCFG1) & 0xFFFF_F0FF) | 0x0000_0E00;
        self.mmio.write32(GSBUSCFG1, gsbus1);
        let dcfg = (self.mmio.read32(DCFG) & 0xFF81_FC00) | DCFG_HIGHSPEED | (3 << DCFG_NUMP_SHIFT);
        self.mmio.write32(DCFG, dcfg);
        let dctl_hird = (self.mmio.read32(DCTL) & !DCTL_HIRDTHRES_MASK) | DCTL_HIRDTHRES_DEFAULT;
        self.mmio.write32(DCTL, dctl_hird);

        // 4. Event Buffer 0 (hardware write pointer is now 0 after CSFTRST).
        state.ev_rd_idx = 0;
        let ev_addr = state.evbuf.as_ptr() as usize as u64;
        let ev_bytes = (EVBUF_WORDS * 4) as u32;
        self.mmio.write32(gevntadrlo(0), ev_addr as u32);
        self.mmio.write32(gevntadrhi(0), (ev_addr >> 32) as u32);
        self.mmio.write32(gevntsiz(0), ev_bytes & GEVNTSIZ_SIZE_MASK);
        self.mmio.write32(gevntcount(0), 0);

        // 5. Enable device events.
        self.mmio.write32(DEVTEN, DEVTEN_DEFAULT);

        // 6. Initialize EP0 OUT (0) & EP0 IN (1).
        self.ep_cmd(0, DEPCMD_DEPSTARTCFG, 0, 0, 0);
        self.configure_ep(0, EP_TYPE_CONTROL, HS_EP0_MPS as u16, 0, 0, false);
        self.configure_ep(1, EP_TYPE_CONTROL, HS_EP0_MPS as u16, 0, 0, true);
        self.ep_cmd(0, DEPCMD_SETTRANSFRESOURCE, 1, 0, 0);
        self.ep_cmd(1, DEPCMD_SETTRANSFRESOURCE, 1, 0, 0);

        self.mmio.write32(DALEPENA, 0x0000_0003);
        state.ep_enabled = 0x0003;
        state.ep_stalled = 0;
        state.dev_addr = 0;
        state.ep0_status_nrdy = false;
        state.ep0_aborted = false;
        state.wait_status_nrdy = true;
        state.ep_ring_active = [false; NUM_PHYS_EPS];
        state.ep_progress = [false; NUM_PHYS_EPS];
        state.rsc_idx = [0; NUM_PHYS_EPS];
    }

    /// Perform full DWC3 device-mode initialization matching `snps_dcd` + `mdm9205_dwc3.c`.
    ///
    /// Configures:
    /// 1. Cleanly drop `DCTL.RUN_STOP = 0` + optional host disconnect delay
    /// 2. Device soft reset (`DCTL.CSFTRST`) and wait clear
    /// 3. `GCTL` device mode (`PRTCAP = 2`), `GSBUSCFG0 = 0x0E`
    /// 4. `DCFG` High-Speed (`DEVSPD = 0`, `NUMP = 1`, `LPMCAP = 1`)
    /// 5. Event Buffer 0 pointing to `state.evbuf`
    /// 6. `DEVTEN` device interrupts enabled
    /// 7. `DEPSTARTCFG(0)` + EP0 OUT (phys 0) & EP0 IN (phys 1) configured & enabled in `DALEPENA`
    pub fn init(&mut self, state: &mut Dwc3State) {
        self.init_with_disconnect_delay(state, || {});
    }

    /// Same as [`Self::init`], executing `disconnect_delay` after clearing
    /// `DCTL.RUN_STOP = 0` and before asserting `DCTL.CSFTRST = 1` so a USB
    /// host cleanly drops any prior PBL EDL (`05c6:9008`) session before
    /// re-enumerating `2c7c:0795`.
    pub fn init_with_disconnect_delay(
        &mut self,
        state: &mut Dwc3State,
        disconnect_delay: impl FnOnce(),
    ) {
        // 1. Cleanly stop controller (DCTL.RUN_STOP = 0) so host detects disconnect.
        let prev_dctl = self.mmio.read32(DCTL);
        self.mmio.write32(DCTL, prev_dctl & !DCTL_RUN_STOP);
        if (prev_dctl & DCTL_RUN_STOP) != 0 {
            // Wait (bounded) for DSTS.DEVCTRLHLT (bit 22) to confirm halt.
            let mut hlt_guard = 0u32;
            while (self.mmio.read32(DSTS) & DSTS_DEVCTRLHLT) == 0 && hlt_guard < 100_000 {
                hlt_guard += 1;
            }
        }
        disconnect_delay();

        // 2. Device soft-reset (DCTL.CSFTRST = 1) and wait clear.
        self.mmio.write32(DCTL, DCTL_CSFTRST);
        let mut guard = 0u32;
        while (self.mmio.read32(DCTL) & DCTL_CSFTRST) != 0 && guard < CMD_POLL_LIMIT {
            guard += 1;
        }

        // 2b. QSCRATCH UTMI pipe clock & GUSB3PIPECTL0 bit 18 clear
        //     (proven MDM9205 silicon sequence from apps.elf FUN_813a9d88 & firehose.elf FUN_08c53638).
        //     Skip toggling PIPE_UTMI_CLK_DIS if `usb_clocks.rs` already switched
        //     QSCRATCH_GENERAL_CFG before applying the 20-byte QUSB2PHY init sequence.
        let mut qgen = self.mmio.read32(QSCRATCH_GENERAL_CFG);
        let utmi_ready = QSCRATCH_GEN_PIPE_UTMI_CLK_SEL | QSCRATCH_GEN_PIPE3_PHYSTATUS_SW;
        if (qgen & utmi_ready) != utmi_ready || (qgen & QSCRATCH_GEN_PIPE_UTMI_CLK_DIS) != 0 {
            qgen |= QSCRATCH_GEN_PIPE_UTMI_CLK_DIS;
            self.mmio.write32(QSCRATCH_GENERAL_CFG, qgen);
            for _ in 0..2000 {
                core::hint::spin_loop();
            }
            qgen |= QSCRATCH_GEN_PIPE_UTMI_CLK_SEL;
            self.mmio.write32(QSCRATCH_GENERAL_CFG, qgen);
            for _ in 0..2000 {
                core::hint::spin_loop();
            }
            qgen |= QSCRATCH_GEN_PIPE3_PHYSTATUS_SW;
            self.mmio.write32(QSCRATCH_GENERAL_CFG, qgen);
            for _ in 0..2000 {
                core::hint::spin_loop();
            }
            qgen &= !QSCRATCH_GEN_PIPE_UTMI_CLK_DIS;
            self.mmio.write32(QSCRATCH_GENERAL_CFG, qgen);
        }

        let pipe3 = self.mmio.read32(GUSB3PIPECTL0) & !GUSB3PIPECTL_U2SSINP3OK_OR_SUSP;
        self.mmio.write32(GUSB3PIPECTL0, pipe3);
        for _ in 0..2000 {
            core::hint::spin_loop();
        }

        // 2c. Global device mode, clock-gating disable, PWRDNSCALE=2, and AXI burst
        //     config matching stock `apps.elf` `snps_dcd_ops_config_core` (`fn_0x8153bddc.c`):
        //     GCTL = (((GCTL & 0xFFFF_FE3F) | DSBLCLKGTNG) & 0x0007_CFF7) | 0x0010_2000.
        let gctl = (((self.mmio.read32(GCTL) & 0xFFFF_FE3F) | GCTL_DSBLCLKGTNG) & 0x0007_CFF7)
            | 0x0010_0000
            | GCTL_PRTCAP_DEVICE;
        self.mmio.write32(GCTL, gctl);
        self.mmio.write32(GSBUSCFG0, 0x0000_000E);
        let gsbus1 = (self.mmio.read32(GSBUSCFG1) & 0xFFFF_F0FF) | 0x0000_0E00;
        self.mmio.write32(GSBUSCFG1, gsbus1);

        // 2d. Ensure `GUSB2PHYCFG0.{ENBLSLPM, SUSPENDUSB20}` stay cleared after
        //     `DCTL.CSFTRST` (exact `apps.elf` `FUN_813aa030(0)` masks).
        let mut phycfg = self.mmio.read32(GUSB2PHYCFG0);
        if (phycfg & (1 << 8)) != 0 {
            phycfg &= 0xFDFE_BEFF;
            self.mmio.write32(GUSB2PHYCFG0, phycfg);
        }
        if (phycfg & (1 << 6)) != 0 {
            phycfg &= 0xFDFE_BFBF;
            self.mmio.write32(GUSB2PHYCFG0, phycfg);
        }

        // 3. Clear QSCRATCH RAM1_REG (per apps.elf snps_dcd_ops_enable)
        self.mmio.write32(QSCRATCH_RAM1_REG, 0);

        // 4. Device config: High-Speed, addr 0, NUMP=3 (firehose.elf FUN_08c55250: 0x60000)
        let dcfg = (self.mmio.read32(DCFG) & 0xFF81_FC00) | DCFG_HIGHSPEED | (3 << DCFG_NUMP_SHIFT);
        self.mmio.write32(DCFG, dcfg);

        // 4b. DCTL HIRDTHRES (firehose.elf FUN_08c53a7c: 0x0780_0000)
        let dctl_hird = (self.mmio.read32(DCTL) & !DCTL_HIRDTHRES_MASK) | DCTL_HIRDTHRES_DEFAULT;
        self.mmio.write32(DCTL, dctl_hird);

        // 5. Event Buffer 0
        state.ev_rd_idx = 0;
        let ev_addr = state.evbuf.as_ptr() as usize as u64;
        let ev_bytes = (EVBUF_WORDS * 4) as u32;
        self.mmio.write32(gevntadrlo(0), ev_addr as u32);
        self.mmio.write32(gevntadrhi(0), (ev_addr >> 32) as u32);
        self.mmio.write32(gevntsiz(0), ev_bytes & GEVNTSIZ_SIZE_MASK);
        self.mmio.write32(gevntcount(0), 0);

        // 6. Enable device events
        self.mmio.write32(DEVTEN, DEVTEN_DEFAULT);

        // 7. Reset transfer resource allocator and configure EP0 OUT (0) & EP0 IN (1)
        self.ep_cmd(0, DEPCMD_DEPSTARTCFG, 0, 0, 0);
        self.configure_ep(0, EP_TYPE_CONTROL, HS_EP0_MPS as u16, 0, 0, false);
        self.configure_ep(1, EP_TYPE_CONTROL, HS_EP0_MPS as u16, 0, 0, true);
        self.ep_cmd(0, DEPCMD_SETTRANSFRESOURCE, 1, 0, 0);
        self.ep_cmd(1, DEPCMD_SETTRANSFRESOURCE, 1, 0, 0);

        // 8. Enable physical EP0 OUT & EP0 IN
        self.mmio.write32(DALEPENA, 0x0000_0003);
        state.ep_enabled = 0x0003;
        state.ep_stalled = 0;
        state.dev_addr = 0;
        state.ep0_status_nrdy = false;
        state.ep0_aborted = false;
        state.wait_status_nrdy = cfg!(not(feature = "sim"));
        state.ep_ring_active = [false; NUM_PHYS_EPS];
        state.ep_progress = [false; NUM_PHYS_EPS];
        state.rsc_idx = [0; NUM_PHYS_EPS];
    }

    /// Start DWC3 (`DCTL.RUN_STOP`) and assert VBUS override in QSCRATCH (`0x01AF_8810` bits 20 & 28)
    /// matching firehose.elf (`FUN_08c53c78(1)` followed by `FUN_08c55280()`).
    pub fn vbus_connect(&mut self) {
        let dctl = self.mmio.read32(DCTL) | DCTL_RUN_STOP;
        self.mmio.write32(DCTL, dctl);

        let mut hs = self.mmio.read32(QSCRATCH_HS_PHY_CTRL);
        hs |= QSCRATCH_HS_PHY_UTMI_VBUS_VALID;
        self.mmio.write32(QSCRATCH_HS_PHY_CTRL, hs);
        hs |= QSCRATCH_HS_PHY_SW_SESSVLD_SEL;
        self.mmio.write32(QSCRATCH_HS_PHY_CTRL, hs);
    }

    /// Stop DWC3 (`DCTL.RUN_STOP = 0`) and clear QSCRATCH VBUS override bits 20 & 28.
    pub fn vbus_disconnect(&mut self) {
        let dctl = self.mmio.read32(DCTL) & !DCTL_RUN_STOP;
        self.mmio.write32(DCTL, dctl);

        let hs = self.mmio.read32(QSCRATCH_HS_PHY_CTRL)
            & !(QSCRATCH_HS_PHY_UTMI_VBUS_VALID | QSCRATCH_HS_PHY_SW_SESSVLD_SEL);
        self.mmio.write32(QSCRATCH_HS_PHY_CTRL, hs);
    }

    /// Program the 7-bit USB device address into `DCFG.DEVADDR`.
    pub fn set_address(&mut self, addr: u8) {
        let dcfg = (self.mmio.read32(DCFG) & !DCFG_DEVADDR_MASK)
            | (((addr & 0x7F) as u32) << DCFG_DEVADDR_SHIFT);
        self.mmio.write32(DCFG, dcfg);
    }

    /// Configure a physical endpoint via `SETEPCONFIG`.
    ///
    /// Matches Qualcomm `firehose.elf` (`fn_0x08c53a7c.c` for EP0, `fn_0x08c547dc.c`
    /// for Bulk EP1):
    /// - Control EP0: `XFER_CMPL_EN | XFER_NRDY_EN` (`0x500`)
    /// - Bulk EP1+: `XFER_CMPL_EN | XFER_IN_PROG_EN` (`0x300`, no `XFER_NRDY_EN`
    ///   event-ring spam on idle Bulk polls!) + `BrstSiz = 3` (`0x00C0_0000`).
    pub fn configure_ep(
        &mut self,
        phys_ep: u8,
        ep_type: u8,
        mps: u16,
        fifo_num: u8,
        usb_ep_num: u8,
        is_in: bool,
    ) {
        let burst = if ep_type == EP_TYPE_BULK {
            3u32 << DEPCFG_BURST_SIZE_SHIFT
        } else {
            0
        };
        let par0 = DEPCFG_ACTION_INIT
            | burst
            | (((ep_type & 0x3) as u32) << DEPCFG_EP_TYPE_SHIFT)
            | (((mps & 0x7FF) as u32) << DEPCFG_MPS_SHIFT)
            | (((fifo_num & 0x1F) as u32) << DEPCFG_FIFO_NUM_SHIFT);
        let ev_en = if ep_type == EP_TYPE_CONTROL {
            DEPCFG_XFER_CMPL_EN | DEPCFG_XFER_NRDY_EN
        } else {
            DEPCFG_XFER_CMPL_EN | DEPCFG_XFER_IN_PROG_EN
        };
        let par1 = ev_en
            | if is_in { DEPCFG_EP_DIR_IN } else { 0 }
            | (((usb_ep_num & 0xF) as u32) << DEPCFG_EP_NUM_SHIFT);
        self.ep_cmd(phys_ep, DEPCMD_SETEPCONFIG, par0, par1, 0);
    }

    /// Update EP0 OUT & IN MPS after `CONNECTDONE` using `DEPCFG_ACTION_MODIFY`
    /// (preserves any already-armed EP0 SETUP TRB per Synopsys DWC3 Databook §8.1.3).
    pub fn modify_ep0_mps(&mut self, mps: u16) {
        for (phys_ep, is_in) in [(0u8, false), (1u8, true)] {
            let par0 = DEPCFG_ACTION_MODIFY
                | ((EP_TYPE_CONTROL as u32) << DEPCFG_EP_TYPE_SHIFT)
                | (((mps & 0x7FF) as u32) << DEPCFG_MPS_SHIFT);
            let par1 = DEPCFG_XFER_CMPL_EN
                | DEPCFG_XFER_NRDY_EN
                | if is_in { DEPCFG_EP_DIR_IN } else { 0 };
            self.ep_cmd(phys_ep, DEPCMD_SETEPCONFIG, par0, par1, 0);
        }
    }

    /// Configure & enable a symmetric Bulk OUT + Bulk IN pair (e.g. EP1 -> phys 2 & 3).
    pub fn configure_bulk_pair(&mut self, state: &mut Dwc3State, ep_num: u8, mps: u16) {
        let ep_out = phys_ep(ep_num, false);
        let ep_in = phys_ep(ep_num, true);
        // Reset non-EP0 transfer resource allocator starting at resource index 2.
        self.ep_cmd(0, DEPCMD_DEPSTARTCFG | (2 << DEPCMD_PARAM_SHIFT), 0, 0, 0);
        self.configure_ep(ep_out, EP_TYPE_BULK, mps, 0, ep_num, false);
        self.configure_ep(ep_in, EP_TYPE_BULK, mps, ep_num, ep_num, true);
        self.ep_cmd(ep_out, DEPCMD_SETTRANSFRESOURCE, 1, 0, 0);
        self.ep_cmd(ep_in, DEPCMD_SETTRANSFRESOURCE, 1, 0, 0);
        self.enable_ep(ep_out);
        self.enable_ep(ep_in);
        state.ep_ring_active[ep_out as usize] = false;
        state.ep_ring_active[ep_in as usize] = false;
        state.ep_progress[ep_out as usize] = false;
        state.ep_progress[ep_in as usize] = false;
        state.ep_done[ep_out as usize] = false;
        state.ep_done[ep_in as usize] = false;
        state.rsc_idx[ep_out as usize] = 0;
        state.rsc_idx[ep_in as usize] = 0;
        state.ep_enabled |= (1u16 << ep_out) | (1u16 << ep_in);
    }

    /// Enable physical endpoint `phys_ep` in `DALEPENA`.
    pub fn enable_ep(&mut self, phys_ep: u8) {
        let v = self.mmio.read32(DALEPENA) | (1u32 << phys_ep);
        self.mmio.write32(DALEPENA, v);
    }

    /// Disable physical endpoint `phys_ep` in `DALEPENA`.
    pub fn disable_ep(&mut self, phys_ep: u8) {
        let v = self.mmio.read32(DALEPENA) & !(1u32 << phys_ep);
        self.mmio.write32(DALEPENA, v);
    }

    /// Set or clear STALL on physical endpoint `phys_ep`.
    pub fn stall_ep(&mut self, phys_ep: u8, stall: bool) {
        let cmd = if stall {
            DEPCMD_SETSTALL
        } else {
            DEPCMD_CLEARSTALL
        };
        self.ep_cmd(phys_ep, cmd, 0, 0, 0);
    }

    /// Issue `STARTTRANSFER` on `phys_ep`.
    ///
    /// Per Synopsys DWC3 Databook Table 6-70 (verified in `mdm9205_dwc3.c`):
    /// **`PAR0 = TDAddrHi`, `PAR1 = TDAddrLo`**.
    /// Returns the allocated 7-bit `XferRscIdx`.
    pub fn start_transfer(&mut self, phys_ep: u8, trb_addr: u64) -> u8 {
        // Ensure TRB and DMA payload stores are globally visible before DWC3 fetches the TRB.
        #[cfg(target_arch = "arm")]
        unsafe {
            core::arch::asm!("dsb sy", options(nostack, preserves_flags));
        }
        let par0 = (trb_addr >> 32) as u32;
        let par1 = trb_addr as u32;
        let res = self.ep_cmd(phys_ep, DEPCMD_STARTTRANSFER, par0, par1, 0);
        ((res >> DEPCMD_PARAM_SHIFT) & DEPCMD_RSC_IDX_MASK) as u8
    }

    /// Issue `UPDATETRANSFER` on `phys_ep` for active transfer resource `rsc_idx`
    /// after appending new `HWO=1` TRBs to an active circular TRB ring.
    pub fn update_transfer(&mut self, phys_ep: u8, rsc_idx: u8) {
        #[cfg(target_arch = "arm")]
        unsafe {
            core::arch::asm!("dsb sy", options(nostack, preserves_flags));
        }
        let cmd = DEPCMD_UPDATETRANSFER | (((rsc_idx & 0x7F) as u32) << DEPCMD_PARAM_SHIFT);
        self.ep_cmd(phys_ep, cmd, 0, 0, 0);
    }

    /// Issue `ENDTRANSFER` (`HIPRI_FORCERM`) on `phys_ep` for `rsc_idx`.
    /// Per Synopsys DWC3 Databook §6.3.2.5.7, wait briefly after `CMDACT` clears
    /// so the endpoint TXFIFO and transfer resource finish retiring before any
    /// subsequent `STARTTRANSFER` or `CLEARSTALL`.
    pub fn end_transfer(&mut self, phys_ep: u8, rsc_idx: u8) {
        let cmd = DEPCMD_ENDTRANSFER
            | DEPCMD_HIPRI_FORCERM
            | (((rsc_idx & 0x7F) as u32) << DEPCMD_PARAM_SHIFT);
        self.ep_cmd(phys_ep, cmd, 0, 0, 0);
        #[cfg(target_arch = "arm")]
        for _ in 0..8_000u32 {
            unsafe {
                core::arch::asm!("nop", options(nomem, nostack, preserves_flags));
            }
        }
    }

    /// Arm EP0 OUT (phys 0) to receive an 8-byte USB SETUP packet.
    pub fn arm_ep0_setup(&mut self, state: &mut Dwc3State) {
        state.ep_done[0] = false;
        state.ep0_status_nrdy = false;
        let buf_addr = state.ep0_setup_buf.as_ptr() as usize as u64;
        state.ep0_out_trb = Trb::setup(buf_addr);
        let trb_addr = (&state.ep0_out_trb as *const Trb) as usize as u64;
        state.rsc_idx[0] = self.start_transfer(0, trb_addr);
    }

    /// Arm EP0 IN (phys 1) to transmit `data.len()` bytes (copied into `ep0_data_buf`).
    pub fn arm_ep0_data_in(&mut self, state: &mut Dwc3State, data: &[u8]) {
        let len = data.len().min(state.ep0_data_buf.len());
        state.ep0_data_buf[..len].copy_from_slice(&data[..len]);
        state.ep_done[1] = false;
        state.ep0_status_nrdy = false;
        state.ep0_has_data = true;
        let buf_addr = state.ep0_data_buf.as_ptr() as usize as u64;
        state.ep0_in_trb = Trb::control_data(buf_addr, len as u32);
        let trb_addr = (&state.ep0_in_trb as *const Trb) as usize as u64;
        state.rsc_idx[1] = self.start_transfer(1, trb_addr);
    }

    /// Arm EP0 OUT (phys 0) to receive up to `len` bytes into `ep0_data_buf`.
    ///
    /// Per Synopsys DWC3 Databook & Qualcomm `firehose.elf` (`fn_0x08c37c5c.c`),
    /// EP0 OUT `CONTROL_DATA` TRB length must be a non-zero multiple of EP0 MPS
    /// (64 bytes); `EpXferComplete` subtracts `TRB.remaining()` to recover the
    /// exact host-transmitted byte count.
    pub fn arm_ep0_data_out(&mut self, state: &mut Dwc3State, len: usize) {
        let n = len.min(state.ep0_data_buf.len());
        let trb_len = ((n + HS_EP0_MPS - 1) & !(HS_EP0_MPS - 1))
            .max(HS_EP0_MPS)
            .min(state.ep0_data_buf.len());
        state.ep_done[0] = false;
        state.ep0_status_nrdy = false;
        state.ep_xfer_len[0] = trb_len;
        state.ep0_has_data = true;
        let buf_addr = state.ep0_data_buf.as_ptr() as usize as u64;
        state.ep0_out_trb = Trb::control_data(buf_addr, trb_len as u32);
        let trb_addr = (&state.ep0_out_trb as *const Trb) as usize as u64;
        state.rsc_idx[0] = self.start_transfer(0, trb_addr);
    }

    /// Arm EP0 Status stage (STATUS2 on IN when no data stage; STATUS3 on opposite dir).
    pub fn arm_ep0_status(&mut self, state: &mut Dwc3State, is_in: bool, three_stage: bool) {
        let buf_addr = state.ep0_data_buf.as_ptr() as usize as u64;
        let trb = if three_stage {
            Trb::status3(buf_addr)
        } else {
            Trb::status2(buf_addr)
        };
        if is_in {
            state.ep_done[1] = false;
            state.ep0_in_trb = trb;
            let trb_addr = (&state.ep0_in_trb as *const Trb) as usize as u64;
            state.rsc_idx[1] = self.start_transfer(1, trb_addr);
        } else {
            state.ep_done[0] = false;
            state.ep0_out_trb = trb;
            let trb_addr = (&state.ep0_out_trb as *const Trb) as usize as u64;
            state.rsc_idx[0] = self.start_transfer(0, trb_addr);
        }
    }

    /// Arm EP1 IN (`0x81`, phys EP 3) to transmit `data` (up to 512 bytes).
    pub fn arm_bulk_in(&mut self, state: &mut Dwc3State, data: &[u8]) {
        let len = data.len().min(state.bulk_in_buf.len());
        state.bulk_in_buf[..len].copy_from_slice(&data[..len]);
        state.ep_done[3] = false;
        let buf_addr = state.bulk_in_buf.as_ptr() as usize as u64;
        state.ep1_in_trb = Trb::normal(buf_addr, len as u32);
        let trb_addr = (&state.ep1_in_trb as *const Trb) as usize as u64;
        state.rsc_idx[3] = self.start_transfer(3, trb_addr);
    }

    /// Arm EP1 OUT (`0x01`, phys EP 2) to receive up to `max_len` bytes (up to 512).
    pub fn arm_bulk_out(&mut self, state: &mut Dwc3State, max_len: usize) {
        let len = max_len.min(state.bulk_out_buf.len());
        state.ep_done[2] = false;
        state.ep_xfer_len[2] = len;
        let buf_addr = state.bulk_out_buf.as_ptr() as usize as u64;
        state.ep1_out_trb = Trb::normal(buf_addr, len as u32);
        let trb_addr = (&state.ep1_out_trb as *const Trb) as usize as u64;
        state.rsc_idx[2] = self.start_transfer(2, trb_addr);
    }

    /// Pop one 32-bit event from hardware Event Buffer 0, advance the consumer
    /// cursor, and acknowledge 4 bytes to `GEVNTCOUNT(0)`.
    pub fn poll_event(&mut self, state: &mut Dwc3State) -> Option<Dwc3Event> {
        let count = self.mmio.read32(gevntcount(0)) & GEVNTCOUNT_MASK;
        if count < 4 {
            return None;
        }
        let idx = state.ev_rd_idx;
        // SAFETY: reading from DMA event ring slot populated by DWC3.
        let word = unsafe { core::ptr::read_volatile(&state.evbuf[idx] as *const u32) };
        state.ev_rd_idx = (idx + 1) % EVBUF_WORDS;
        self.mmio.write32(gevntcount(0), 4);
        Some(Dwc3Event::decode(word))
    }

    /// Drain all pending hardware events into `state` (safe to call from GIC IRQ 75
    /// handler or a polling loop). Returns the number of events processed.
    pub fn service_events(&mut self, state: &mut Dwc3State) -> usize {
        let mut total = 0usize;
        loop {
            let count = self.mmio.read32(gevntcount(0)) & GEVNTCOUNT_MASK;
            let n_words = (count / 4) as usize;
            if n_words == 0 {
                break;
            }
            for _ in 0..n_words {
                let idx = state.ev_rd_idx;
                // SAFETY: reading from DMA event ring slot populated by DWC3.
                let word = unsafe { core::ptr::read_volatile(&state.evbuf[idx] as *const u32) };
                state.ev_rd_idx = (idx + 1) % EVBUF_WORDS;
                let ev = Dwc3Event::decode(word);
                total += 1;
                match ev {
                    Dwc3Event::UsbReset => {
                        // Per Synopsys DWC3 Databook §8.1.2: end active non-EP0 transfers,
                        // clear stall state, disable non-EP0 endpoints, and reset DEVADDR=0.
                        for ep in 2..NUM_PHYS_EPS as u8 {
                            if (state.ep_enabled & (1u16 << ep)) != 0 {
                                if state.rsc_idx[ep as usize] != 0 {
                                    self.end_transfer(ep, state.rsc_idx[ep as usize]);
                                    state.rsc_idx[ep as usize] = 0;
                                }
                                self.stall_ep(ep, false);
                                state.ep_done[ep as usize] = false;
                                state.ep_progress[ep as usize] = false;
                                state.ep_ring_active[ep as usize] = false;
                            }
                        }
                        self.mmio.write32(DALEPENA, 0x0000_0003);
                        state.ep_enabled = 0x0003;
                        state.ep_stalled = 0;
                        state.ep0_status_nrdy = false;
                        self.set_address(0);
                        state.dev_addr = 0;
                        state.push_bus_event(Event::Reset);
                    }
                    Dwc3Event::ConnectDone { speed } => {
                        state.speed = speed;
                        let mps: u16 = if speed == (DCFG_SUPERSPEED as u8) {
                            512
                        } else {
                            HS_EP0_MPS as u16
                        };
                        self.modify_ep0_mps(mps);
                        state.push_bus_event(Event::PowerDetected);
                    }
                    Dwc3Event::Disconnect => {
                        state.push_bus_event(Event::PowerRemoved);
                    }
                    Dwc3Event::Suspend => {
                        state.push_bus_event(Event::Suspend);
                    }
                    Dwc3Event::Wakeup => {
                        state.push_bus_event(Event::Resume);
                    }
                    Dwc3Event::EpXferNotReady { phys_ep, stage } => {
                        if (phys_ep == 0 || phys_ep == 1) && stage == DEPEVT_STATUS_CTRL_STATUS {
                            state.ep0_status_nrdy = true;
                        }
                    }
                    Dwc3Event::EpXferInProgress { phys_ep, .. } => {
                        let ep = phys_ep as usize;
                        if ep < NUM_PHYS_EPS {
                            state.ep_progress[ep] = true;
                        }
                    }
                    Dwc3Event::EpXferComplete { phys_ep, .. } => {
                        let ep = phys_ep as usize;
                        if ep < NUM_PHYS_EPS {
                            state.ep_done[ep] = true;
                            state.ep_ring_active[ep] = false;
                            if ep == 2 {
                                let rem = state.ep1_out_trb.remaining() as usize;
                                state.ep_xfer_len[2] = state.ep_xfer_len[2].saturating_sub(rem);
                            } else if ep == 0 {
                                let rem = state.ep0_out_trb.remaining() as usize;
                                state.ep_xfer_len[0] = state.ep_xfer_len[0].saturating_sub(rem);
                            }
                        }
                    }
                    _ => {}
                }
            }
            self.mmio.write32(gevntcount(0), (n_words * 4) as u32);
        }
        total
    }
}

// ===========================================================================
// Embassy async Driver / Bus / ControlPipe / EndpointIn / EndpointOut adapter
// ===========================================================================

static BUS_WAKER: Mutex<RefCell<Option<Waker>>> = Mutex::new(RefCell::new(None));
static EP_WAKERS: Mutex<RefCell<[Option<Waker>; NUM_PHYS_EPS]>> =
    Mutex::new(RefCell::new([const { None }; NUM_PHYS_EPS]));

/// Wake Embassy tasks waiting on DWC3 bus or endpoint events (call from GIC IRQ 75).
pub fn wake_all() {
    critical_section::with(|cs| {
        if let Some(w) = BUS_WAKER.borrow(cs).borrow_mut().take() {
            w.wake();
        }
        let mut eps = EP_WAKERS.borrow(cs).borrow_mut();
        for slot in eps.iter_mut() {
            if let Some(w) = slot.take() {
                w.wake();
            }
        }
    });
}

/// Wake any task whose pending flag was just raised by `service_events()`,
/// preventing one task (e.g. high-rate Bulk IN) from draining an EP0 or Bus
/// event out of `GEVNT0` and leaving the owner task asleep forever.
#[inline]
fn wake_pending_from_state(cs: critical_section::CriticalSection<'_>, state: &Dwc3State) {
    if state.bus_ev_head != state.bus_ev_tail {
        if let Some(w) = BUS_WAKER.borrow(cs).borrow_mut().take() {
            w.wake();
        }
    }
    let mut eps = EP_WAKERS.borrow(cs).borrow_mut();
    if state.ep_done[0] || state.ep0_status_nrdy || state.ep0_aborted {
        if let Some(w) = eps[0].take() {
            w.wake();
        }
    }
    if state.ep_done[1] || state.ep0_status_nrdy || state.ep0_aborted {
        if let Some(w) = eps[1].take() {
            w.wake();
        }
    }
    for ep in 2..NUM_PHYS_EPS {
        if state.ep_done[ep] || state.ep_progress[ep] {
            if let Some(w) = eps[ep].take() {
                w.wake();
            }
        }
    }
}

struct SharedDwc3<'d, B: MmioBus> {
    ctrl: Dwc3Controller<B>,
    state: &'d mut Dwc3State,
}

/// Embassy [`Driver`] implementation for MDM9205 Synopsys DWC3.
pub struct Dwc3Driver<'d, B: MmioBus = VolatileMmio> {
    shared: &'d Mutex<RefCell<Option<SharedDwc3<'d, B>>>>,
    next_in_ep: u8,
    next_out_ep: u8,
}

/// Backing cell needed to build a [`Dwc3Driver`] without heap allocation.
pub struct Dwc3DriverCell<'d, B: MmioBus = VolatileMmio> {
    inner: Mutex<RefCell<Option<SharedDwc3<'d, B>>>>,
}

impl<'d, B: MmioBus> Dwc3DriverCell<'d, B> {
    pub const fn new() -> Self {
        Self {
            inner: Mutex::new(RefCell::new(None)),
        }
    }

    /// Bind a controller and DMA [`Dwc3State`] and yield an Embassy [`Dwc3Driver`].
    pub fn init(
        &'d self,
        ctrl: Dwc3Controller<B>,
        state: &'d mut Dwc3State,
    ) -> Dwc3Driver<'d, B> {
        critical_section::with(|cs| {
            *self.inner.borrow(cs).borrow_mut() = Some(SharedDwc3 { ctrl, state });
        });
        Dwc3Driver {
            shared: &self.inner,
            next_in_ep: 1,
            next_out_ep: 1,
        }
    }
}

impl<'d, B: MmioBus> Default for Dwc3DriverCell<'d, B> {
    fn default() -> Self {
        Self::new()
    }
}

/// Embassy [`Bus`] handle for MDM9205 DWC3.
pub struct Dwc3Bus<'d, B: MmioBus = VolatileMmio> {
    shared: &'d Mutex<RefCell<Option<SharedDwc3<'d, B>>>>,
}

/// Embassy [`ControlPipe`] handle for MDM9205 DWC3 EP0.
pub struct Dwc3ControlPipe<'d, B: MmioBus = VolatileMmio> {
    shared: &'d Mutex<RefCell<Option<SharedDwc3<'d, B>>>>,
    max_packet_size: usize,
}

/// Embassy [`EndpointIn`] handle for MDM9205 DWC3 (e.g. `EP1 IN 0x81`).
pub struct Dwc3EndpointIn<'d, B: MmioBus = VolatileMmio> {
    shared: &'d Mutex<RefCell<Option<SharedDwc3<'d, B>>>>,
    info: EndpointInfo,
}

/// Embassy [`EndpointOut`] handle for MDM9205 DWC3 (e.g. `EP1 OUT 0x01`).
pub struct Dwc3EndpointOut<'d, B: MmioBus = VolatileMmio> {
    shared: &'d Mutex<RefCell<Option<SharedDwc3<'d, B>>>>,
    info: EndpointInfo,
}

impl<'d, B: MmioBus> Dwc3Bus<'d, B> {
    /// Service hardware event ring immediately (can be called from IRQ 75 or poll loop).
    pub fn poll_hardware(&self) -> usize {
        let n = critical_section::with(|cs| {
            let mut guard = self.shared.borrow(cs).borrow_mut();
            if let Some(sh) = guard.as_mut() {
                sh.ctrl.service_events(sh.state)
            } else {
                0
            }
        });
        if n > 0 {
            wake_all();
        }
        n
    }

    /// Synchronously terminate any active transfer (e.g. continuous Bulk IN ring)
    /// on `ep_addr` via `DEPCMD_ENDTRANSFER(HIPRI_FORCERM)`. Safe to call from
    /// EP0 `STREAM_CTRL(Stop)` before returning Status ACK so no stale packets
    /// can leak into subsequent streams.
    pub fn end_endpoint_transfer(&self, ep_addr: EndpointAddress) {
        let phys = phys_ep(ep_addr.index() as u8, ep_addr.is_in()) as usize;
        critical_section::with(|cs| {
            let mut guard = self.shared.borrow(cs).borrow_mut();
            if let Some(sh) = guard.as_mut() {
                if sh.state.ep_ring_active[phys] || sh.state.rsc_idx[phys] != 0 {
                    let rsc = sh.state.rsc_idx[phys];
                    if rsc != 0 {
                        sh.ctrl.end_transfer(phys as u8, rsc);
                        sh.state.rsc_idx[phys] = 0;
                    }
                    sh.state.ep_ring_active[phys] = false;
                    sh.state.ep_progress[phys] = false;
                    sh.state.ep_done[phys] = false;
                }
            }
        });
        wake_all();
    }
}

impl<'d, B: MmioBus> Dwc3Driver<'d, B> {
    /// Start the DWC3 driver with a custom disconnect delay closure executed
    /// between `DCTL.RUN_STOP = 0` and `DCTL.CSFTRST = 1` (used by volatile EDL
    /// boot so the Linux host cleanly disconnects `05c6:9008` before
    /// re-enumerating `2c7c:0795`).
    pub fn start_with_disconnect_delay(
        self,
        control_max_packet_size: u16,
        disconnect_delay: impl FnOnce(),
    ) -> (Dwc3Bus<'d, B>, Dwc3ControlPipe<'d, B>) {
        critical_section::with(|cs| {
            let mut guard = self.shared.borrow(cs).borrow_mut();
            if let Some(sh) = guard.as_mut() {
                // Clean DCTL.CSFTRST preserving PBL's live QUSB2PHY, GSBUSCFG0 AXI
                // attributes, and QSCRATCH_RAM1_REG while resetting DWC3's internal
                // GEVNT0 write pointer to 0 and releasing all PBL transfer resources.
                sh.ctrl.init_edl_csftrst(sh.state, disconnect_delay);
            }
        });
        (
            Dwc3Bus {
                shared: self.shared,
            },
            Dwc3ControlPipe {
                shared: self.shared,
                max_packet_size: control_max_packet_size as usize,
            },
        )
    }
}

impl<'d, B: MmioBus + 'd> Driver<'d> for Dwc3Driver<'d, B> {
    type EndpointOut = Dwc3EndpointOut<'d, B>;
    type EndpointIn = Dwc3EndpointIn<'d, B>;
    type ControlPipe = Dwc3ControlPipe<'d, B>;
    type Bus = Dwc3Bus<'d, B>;

    fn alloc_endpoint_out(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Self::EndpointOut, EndpointAllocError> {
        let idx = match ep_addr {
            Some(a) if a.is_out() && a.index() > 0 && a.index() < 8 => a.index() as u8,
            Some(_) => return Err(EndpointAllocError),
            None => {
                if self.next_out_ep >= 8 {
                    return Err(EndpointAllocError);
                }
                let i = self.next_out_ep;
                self.next_out_ep += 1;
                i
            }
        };
        let info = EndpointInfo {
            addr: EndpointAddress::from_parts(idx as usize, Direction::Out),
            ep_type,
            max_packet_size,
            interval_ms,
        };
        Ok(Dwc3EndpointOut {
            shared: self.shared,
            info,
        })
    }

    fn alloc_endpoint_in(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Self::EndpointIn, EndpointAllocError> {
        let idx = match ep_addr {
            Some(a) if a.is_in() && a.index() > 0 && a.index() < 8 => a.index() as u8,
            Some(_) => return Err(EndpointAllocError),
            None => {
                if self.next_in_ep >= 8 {
                    return Err(EndpointAllocError);
                }
                let i = self.next_in_ep;
                self.next_in_ep += 1;
                i
            }
        };
        let info = EndpointInfo {
            addr: EndpointAddress::from_parts(idx as usize, Direction::In),
            ep_type,
            max_packet_size,
            interval_ms,
        };
        Ok(Dwc3EndpointIn {
            shared: self.shared,
            info,
        })
    }

    fn start(self, control_max_packet_size: u16) -> (Self::Bus, Self::ControlPipe) {
        critical_section::with(|cs| {
            let mut guard = self.shared.borrow(cs).borrow_mut();
            if let Some(sh) = guard.as_mut() {
                sh.ctrl.init(sh.state);
            }
        });
        (
            Dwc3Bus {
                shared: self.shared,
            },
            Dwc3ControlPipe {
                shared: self.shared,
                max_packet_size: control_max_packet_size as usize,
            },
        )
    }
}

impl<'d, B: MmioBus> Bus for Dwc3Bus<'d, B> {
    async fn enable(&mut self) {
        critical_section::with(|cs| {
            let mut guard = self.shared.borrow(cs).borrow_mut();
            if let Some(sh) = guard.as_mut() {
                // Arm EP0 SETUP TRB BEFORE asserting DCTL.RUN_STOP=1 (Synopsys DWC3 & firehose.elf order).
                sh.ctrl.arm_ep0_setup(sh.state);
                sh.ctrl.vbus_connect();
            }
        });
    }

    async fn disable(&mut self) {
        critical_section::with(|cs| {
            let mut guard = self.shared.borrow(cs).borrow_mut();
            if let Some(sh) = guard.as_mut() {
                sh.ctrl.vbus_disconnect();
            }
        });
    }

    async fn poll(&mut self) -> Event {
        poll_fn(|cx| {
            critical_section::with(|cs| {
                let mut guard = self.shared.borrow(cs).borrow_mut();
                if let Some(sh) = guard.as_mut() {
                    if sh.ctrl.service_events(sh.state) > 0 {
                        wake_pending_from_state(cs, sh.state);
                    }
                    if let Some(ev) = sh.state.pop_bus_event() {
                        return Poll::Ready(ev);
                    }
                }
                *BUS_WAKER.borrow(cs).borrow_mut() = Some(cx.waker().clone());
                Poll::Pending
            })
        })
        .await
    }

    fn endpoint_set_enabled(&mut self, ep_addr: EndpointAddress, enabled: bool) {
        let ep_num = ep_addr.index() as u8;
        let phys = phys_ep(ep_num, ep_addr.is_in());
        critical_section::with(|cs| {
            let mut guard = self.shared.borrow(cs).borrow_mut();
            if let Some(sh) = guard.as_mut() {
                if enabled {
                    if ep_num == 1 && (sh.state.ep_enabled & 0x000C) == 0 {
                        sh.ctrl.configure_bulk_pair(sh.state, 1, HS_BULK_MPS as u16);
                    } else {
                        sh.ctrl.enable_ep(phys);
                        sh.state.ep_enabled |= 1u16 << phys;
                    }
                } else {
                    let p = phys as usize;
                    if sh.state.ep_ring_active[p] && sh.state.rsc_idx[p] != 0 {
                        sh.ctrl.end_transfer(phys, sh.state.rsc_idx[p]);
                        sh.state.rsc_idx[p] = 0;
                    }
                    sh.state.ep_ring_active[p] = false;
                    sh.state.ep_progress[p] = false;
                    sh.state.ep_done[p] = false;
                    sh.ctrl.disable_ep(phys);
                    sh.state.ep_enabled &= !(1u16 << phys);
                }
            }
        });
        wake_all();
    }

    fn endpoint_set_stalled(&mut self, ep_addr: EndpointAddress, stalled: bool) {
        let phys = phys_ep(ep_addr.index() as u8, ep_addr.is_in());
        critical_section::with(|cs| {
            let mut guard = self.shared.borrow(cs).borrow_mut();
            if let Some(sh) = guard.as_mut() {
                sh.ctrl.stall_ep(phys, stalled);
                if stalled {
                    sh.state.ep_stalled |= 1u16 << phys;
                } else {
                    sh.state.ep_stalled &= !(1u16 << phys);
                }
            }
        });
    }

    fn endpoint_is_stalled(&mut self, ep_addr: EndpointAddress) -> bool {
        let phys = phys_ep(ep_addr.index() as u8, ep_addr.is_in());
        critical_section::with(|cs| {
            let guard = self.shared.borrow(cs).borrow();
            guard
                .as_ref()
                .map(|sh| (sh.state.ep_stalled & (1u16 << phys)) != 0)
                .unwrap_or(false)
        })
    }

    fn force_reset(&mut self) -> Result<(), Unsupported> {
        critical_section::with(|cs| {
            let mut guard = self.shared.borrow(cs).borrow_mut();
            if let Some(sh) = guard.as_mut() {
                sh.ctrl.vbus_disconnect();
                sh.ctrl.vbus_connect();
            }
        });
        Ok(())
    }

    async fn remote_wakeup(&mut self) -> Result<(), Unsupported> {
        Err(Unsupported)
    }
}

impl<'d, B: MmioBus> ControlPipe for Dwc3ControlPipe<'d, B> {
    fn max_packet_size(&self) -> usize {
        self.max_packet_size
    }

    async fn setup(&mut self) -> [u8; 8] {
        poll_fn(|cx| {
            critical_section::with(|cs| {
                let mut guard = self.shared.borrow(cs).borrow_mut();
                if let Some(sh) = guard.as_mut() {
                    if sh.ctrl.service_events(sh.state) > 0 {
                        wake_pending_from_state(cs, sh.state);
                    }
                    if sh.state.ep_done[0] {
                        sh.state.ep_done[0] = false;
                        let mut setup = [0u8; 8];
                        setup.copy_from_slice(&sh.state.ep0_setup_buf[..8]);
                        sh.state.ep0_expect_in = (setup[0] & 0x80) != 0;
                        sh.state.ep0_has_data = u16::from_le_bytes([setup[6], setup[7]]) > 0;
                        sh.state.ep0_aborted = false;
                        return Poll::Ready(setup);
                    }
                }
                EP_WAKERS.borrow(cs).borrow_mut()[0] = Some(cx.waker().clone());
                Poll::Pending
            })
        })
        .await
    }

    async fn data_out(
        &mut self,
        buf: &mut [u8],
        _first: bool,
        _last: bool,
    ) -> Result<usize, EndpointError> {
        let req_len = buf.len();
        critical_section::with(|cs| {
            let mut guard = self.shared.borrow(cs).borrow_mut();
            if let Some(sh) = guard.as_mut() {
                sh.state.ep_xfer_len[0] = req_len;
                sh.ctrl.arm_ep0_data_out(sh.state, req_len);
            }
        });
        poll_fn(|cx| {
            critical_section::with(|cs| {
                let mut guard = self.shared.borrow(cs).borrow_mut();
                if let Some(sh) = guard.as_mut() {
                    if sh.ctrl.service_events(sh.state) > 0 {
                        wake_pending_from_state(cs, sh.state);
                    }
                    if sh.state.ep0_aborted {
                        sh.state.ep0_aborted = false;
                        if sh.state.rsc_idx[0] != 0 {
                            sh.ctrl.end_transfer(0, sh.state.rsc_idx[0]);
                            sh.state.rsc_idx[0] = 0;
                        }
                        sh.ctrl.arm_ep0_setup(sh.state);
                        return Poll::Ready(Err(EndpointError::Disabled));
                    }
                    if sh.state.ep_done[0] {
                        sh.state.ep_done[0] = false;
                        let got = sh.state.ep_xfer_len[0].min(buf.len());
                        buf[..got].copy_from_slice(&sh.state.ep0_data_buf[..got]);
                        return Poll::Ready(Ok(got));
                    }
                }
                EP_WAKERS.borrow(cs).borrow_mut()[0] = Some(cx.waker().clone());
                Poll::Pending
            })
        })
        .await
    }

    async fn data_in(
        &mut self,
        data: &[u8],
        _first: bool,
        _last: bool,
    ) -> Result<(), EndpointError> {
        critical_section::with(|cs| {
            let mut guard = self.shared.borrow(cs).borrow_mut();
            if let Some(sh) = guard.as_mut() {
                sh.ctrl.arm_ep0_data_in(sh.state, data);
            }
        });
        poll_fn(|cx| {
            critical_section::with(|cs| {
                let mut guard = self.shared.borrow(cs).borrow_mut();
                if let Some(sh) = guard.as_mut() {
                    if sh.ctrl.service_events(sh.state) > 0 {
                        wake_pending_from_state(cs, sh.state);
                    }
                    if sh.state.ep0_aborted {
                        sh.state.ep0_aborted = false;
                        if sh.state.rsc_idx[1] != 0 {
                            sh.ctrl.end_transfer(1, sh.state.rsc_idx[1]);
                            sh.state.rsc_idx[1] = 0;
                        }
                        sh.ctrl.arm_ep0_setup(sh.state);
                        return Poll::Ready(Err(EndpointError::Disabled));
                    }
                    if sh.state.ep_done[1] {
                        sh.state.ep_done[1] = false;
                        return Poll::Ready(Ok(()));
                    }
                }
                EP_WAKERS.borrow(cs).borrow_mut()[1] = Some(cx.waker().clone());
                Poll::Pending
            })
        })
        .await
    }

    async fn accept(&mut self) {
        // On real Synopsys DWC3 silicon (Databook §8.4.2.1, Linux ep0.c, firehose.elf),
        // wait for `DEPEVT_XFERNOTREADY(Control Status)` before arming BOTH 2-stage
        // `STATUS2` and 3-stage `STATUS3`.
        let (status_in, need_nrdy) = critical_section::with(|cs| {
            let guard = self.shared.borrow(cs).borrow();
            if let Some(sh) = guard.as_ref() {
                let has_data = sh.state.ep0_has_data;
                let status_in = !has_data || !sh.state.ep0_expect_in;
                (status_in, sh.state.wait_status_nrdy)
            } else {
                (true, false)
            }
        });
        let phys = if status_in { 1 } else { 0 };

        if need_nrdy {
            poll_fn(|cx| {
                critical_section::with(|cs| {
                    let mut guard = self.shared.borrow(cs).borrow_mut();
                    if let Some(sh) = guard.as_mut() {
                        if sh.ctrl.service_events(sh.state) > 0 {
                            wake_pending_from_state(cs, sh.state);
                        }
                        if sh.state.ep0_status_nrdy {
                            sh.state.ep0_status_nrdy = false;
                            return Poll::Ready(());
                        }
                    }
                    EP_WAKERS.borrow(cs).borrow_mut()[phys] = Some(cx.waker().clone());
                    Poll::Pending
                })
            })
            .await;
        }

        critical_section::with(|cs| {
            let mut guard = self.shared.borrow(cs).borrow_mut();
            if let Some(sh) = guard.as_mut() {
                let has_data = sh.state.ep0_has_data;
                sh.ctrl.arm_ep0_status(sh.state, status_in, has_data);
            }
        });
        poll_fn(|cx| {
            critical_section::with(|cs| {
                let mut guard = self.shared.borrow(cs).borrow_mut();
                if let Some(sh) = guard.as_mut() {
                    if sh.ctrl.service_events(sh.state) > 0 {
                        wake_pending_from_state(cs, sh.state);
                    }
                    if sh.state.ep_done[phys] {
                        sh.state.ep_done[phys] = false;
                        sh.ctrl.arm_ep0_setup(sh.state);
                        return Poll::Ready(());
                    }
                }
                EP_WAKERS.borrow(cs).borrow_mut()[phys] = Some(cx.waker().clone());
                Poll::Pending
            })
        })
        .await;
    }

    async fn reject(&mut self) {
        critical_section::with(|cs| {
            let mut guard = self.shared.borrow(cs).borrow_mut();
            if let Some(sh) = guard.as_mut() {
                sh.ctrl.stall_ep(0, true);
                sh.ctrl.arm_ep0_setup(sh.state);
            }
        });
    }

    async fn accept_set_address(&mut self, addr: u8) {
        critical_section::with(|cs| {
            let mut guard = self.shared.borrow(cs).borrow_mut();
            if let Some(sh) = guard.as_mut() {
                // DWC3 applies DCFG.DEVADDR before the Status stage completes.
                sh.ctrl.set_address(addr);
                sh.state.dev_addr = addr;
                sh.state.ep0_has_data = false;
            }
        });
        self.accept().await;
    }
}

impl<'d, B: MmioBus> Endpoint for Dwc3EndpointIn<'d, B> {
    fn info(&self) -> &EndpointInfo {
        &self.info
    }

    async fn wait_enabled(&mut self) {
        let phys = phys_ep(self.info.addr.index() as u8, true) as usize;
        poll_fn(|cx| {
            critical_section::with(|cs| {
                let guard = self.shared.borrow(cs).borrow();
                if let Some(sh) = guard.as_ref() {
                    if (sh.state.ep_enabled & (1u16 << phys)) != 0 {
                        return Poll::Ready(());
                    }
                }
                EP_WAKERS.borrow(cs).borrow_mut()[phys] = Some(cx.waker().clone());
                Poll::Pending
            })
        })
        .await;
    }
}

/// Zero-copy, DMA-aligned circular TRB ring for maximum USB 2.0 HS Bulk IN throughput.
///
/// Lays out `SLOTS` contiguous 16-byte Normal TRBs (`trbs[0..SLOTS]`) immediately
/// followed by a `LINK_TRB` (`link_trb`) pointing back to `trbs[0]`, paired with
/// `SLOTS` 64-byte-aligned DMA buffers of `SLOT_BYTES` each.
///
/// Place in uncached/DMA-coherent memory (e.g. `.dma_buf` mapped Normal Non-Cacheable
/// in EDL Boot IMEM).
#[repr(C, align(64))]
pub struct Dwc3BulkInRing<const SLOTS: usize, const SLOT_BYTES: usize> {
    /// `SLOTS` contiguous Normal TRBs (`0..SLOTS`).
    pub trbs: [Trb; SLOTS],
    /// `LINK_TRB` positioned at exact byte offset `SLOTS * 16` wrapping to `trbs[0]`.
    pub link_trb: Trb,
    /// DMA payload buffers (`SLOTS × SLOT_BYTES`).
    pub bufs: [[u8; SLOT_BYTES]; SLOTS],
    /// Per-slot caller metadata (e.g. count of `BQI1` frames packed into this slot).
    pub slot_meta: [u16; SLOTS],
    head: usize,
    tail: usize,
    inflight: usize,
    started: bool,
}

impl<const SLOTS: usize, const SLOT_BYTES: usize> Dwc3BulkInRing<SLOTS, SLOT_BYTES> {
    pub const fn new() -> Self {
        Self {
            trbs: [Trb::zeroed(); SLOTS],
            link_trb: Trb::zeroed(),
            bufs: [[0u8; SLOT_BYTES]; SLOTS],
            slot_meta: [0u16; SLOTS],
            head: 0,
            tail: 0,
            inflight: 0,
            started: false,
        }
    }

    /// Reset software ring pointers and initialize all TRBs (`HWO=0`) + `link_trb` (`HWO=1`).
    pub fn reset_sw(&mut self) {
        let base_addr = self.trbs.as_ptr() as usize as u64;
        for i in 0..SLOTS {
            unsafe {
                core::ptr::write_volatile(&mut self.trbs[i], Trb::zeroed());
            }
            self.slot_meta[i] = 0;
        }
        unsafe {
            core::ptr::write_volatile(&mut self.link_trb, Trb::link(base_addr));
        }
        self.head = 0;
        self.tail = 0;
        self.inflight = 0;
        self.started = false;
    }

    #[inline]
    pub const fn capacity(&self) -> usize {
        SLOTS
    }

    #[inline]
    pub const fn slot_bytes(&self) -> usize {
        SLOT_BYTES
    }

    #[inline]
    pub fn inflight(&self) -> usize {
        self.inflight
    }

    #[inline]
    pub fn free_slots(&self) -> usize {
        SLOTS - self.inflight
    }

    #[inline]
    pub fn is_started(&self) -> bool {
        self.started
    }

    /// Reclaim all TRBs whose `HWO` bit hardware has cleared to `0`.
    /// Returns `(reclaimed_slots, sum_of_slot_meta)`.
    pub fn reclaim(&mut self) -> (usize, u32) {
        let mut count = 0usize;
        let mut meta_sum = 0u32;
        while self.inflight > 0 {
            let idx = self.tail;
            // SAFETY: volatile read of hardware-updated TRB control word.
            let ctrl = unsafe { core::ptr::read_volatile(&self.trbs[idx].ctrl) };
            if (ctrl & TRB_CTRL_HWO) != 0 {
                break;
            }
            count += 1;
            meta_sum = meta_sum.wrapping_add(self.slot_meta[idx] as u32);
            self.slot_meta[idx] = 0;
            self.tail = (idx + 1) % SLOTS;
            self.inflight -= 1;
        }
        (count, meta_sum)
    }

    /// Borrow the next free DMA payload buffer for zero-copy in-place filling.
    #[inline]
    pub fn next_buf_mut(&mut self) -> Option<&mut [u8; SLOT_BYTES]> {
        if self.inflight >= SLOTS {
            return None;
        }
        Some(&mut self.bufs[self.head])
    }

    /// Publish the filled buffer at `head` as a Normal Ring TRB (`HWO=1, LST=0, IOC=1`).
    /// Caller must follow one or more commits with `Dwc3EndpointIn::ring_kick()`.
    pub fn commit_filled(&mut self, len: usize, meta: u16) {
        debug_assert!(self.inflight < SLOTS);
        debug_assert!(len <= SLOT_BYTES);
        let idx = self.head;
        let buf_addr = self.bufs[idx].as_ptr() as usize as u64;
        let trb_len = (len.min(SLOT_BYTES) as u32) & TRB_SIZE_MASK;

        // If committing the last slot before `link_trb`, ensure `link_trb` is armed
        // with `HWO=1` BEFORE setting `HWO=1` on `trbs[SLOTS - 1]`.
        if idx == SLOTS - 1 {
            let base_addr = self.trbs.as_ptr() as usize as u64;
            let link = Trb::link(base_addr);
            unsafe {
                core::ptr::write_volatile(&mut self.link_trb.bpl, link.bpl);
                core::ptr::write_volatile(&mut self.link_trb.bph, link.bph);
                core::ptr::write_volatile(&mut self.link_trb.size, 0);
                core::ptr::write_volatile(&mut self.link_trb.ctrl, link.ctrl);
            }
        }

        // Write BPL/BPH/SIZE first, issue barrier so payload & descriptors are visible
        // before handing ownership to DWC3 hardware via `HWO = 1`.
        let ctrl = TRB_CTRL_HWO | (TRBCTL_NORMAL << TRB_CTRL_TRBCTL_SHIFT) | TRB_CTRL_IOC;
        unsafe {
            core::ptr::write_volatile(&mut self.trbs[idx].bpl, buf_addr as u32);
            core::ptr::write_volatile(&mut self.trbs[idx].bph, (buf_addr >> 32) as u32);
            core::ptr::write_volatile(&mut self.trbs[idx].size, trb_len);
        }
        #[cfg(target_arch = "arm")]
        unsafe {
            core::arch::asm!("dmb sy", options(nostack, preserves_flags));
        }
        unsafe {
            core::ptr::write_volatile(&mut self.trbs[idx].ctrl, ctrl);
        }

        self.slot_meta[idx] = meta;
        self.head = (idx + 1) % SLOTS;
        self.inflight += 1;
    }

    /// Arm the next free Bulk OUT slot at `head` to receive up to `SLOT_BYTES`
    /// (`HWO=1, LST=0, CHN=0, CSP=1, IOC=1, ISP_IMI=1`).
    ///
    /// Per Synopsys DWC3 Databook §8.2.3.3 ("Short Packet Handling for OUT
    /// Endpoints"), `TRB_CTRL_CSP` (Continue on Short Packet) is **mandatory**
    /// on multi-TRB Bulk OUT rings so a short packet (`< 512 B`, e.g. framed
    /// `"BQI1"` tails or arbitrary-length host writes) cleanly retires the
    /// current TRB and seamlessly advances hardware to the next TRB instead of
    /// stopping/desynchronizing the DWC3 TRB cache!
    pub fn arm_out_slot(&mut self) -> bool {
        if self.inflight >= SLOTS {
            return false;
        }
        let idx = self.head;
        let buf_addr = self.bufs[idx].as_ptr() as usize as u64;
        let trb_len = (SLOT_BYTES as u32) & TRB_SIZE_MASK;

        if idx == SLOTS - 1 {
            let base_addr = self.trbs.as_ptr() as usize as u64;
            let link = Trb::link(base_addr);
            unsafe {
                core::ptr::write_volatile(&mut self.link_trb.bpl, link.bpl);
                core::ptr::write_volatile(&mut self.link_trb.bph, link.bph);
                core::ptr::write_volatile(&mut self.link_trb.size, 0);
                core::ptr::write_volatile(&mut self.link_trb.ctrl, link.ctrl);
            }
        }

        let ctrl = TRB_CTRL_HWO
            | (TRBCTL_NORMAL << TRB_CTRL_TRBCTL_SHIFT)
            | TRB_CTRL_CSP
            | TRB_CTRL_IOC
            | TRB_CTRL_ISP_IMI;
        unsafe {
            core::ptr::write_volatile(&mut self.trbs[idx].bpl, buf_addr as u32);
            core::ptr::write_volatile(&mut self.trbs[idx].bph, (buf_addr >> 32) as u32);
            core::ptr::write_volatile(&mut self.trbs[idx].size, trb_len);
        }
        #[cfg(target_arch = "arm")]
        unsafe {
            core::arch::asm!("dmb sy", options(nostack, preserves_flags));
        }
        unsafe {
            core::ptr::write_volatile(&mut self.trbs[idx].ctrl, ctrl);
        }

        self.head = (idx + 1) % SLOTS;
        self.inflight += 1;
        true
    }

    /// Inspect and pop the oldest completed Bulk OUT slot (`HWO == 0`).
    /// Returns `Some((slot_idx, received_bytes))`.
    pub fn pop_out_completed(&mut self) -> Option<(usize, usize)> {
        if self.inflight == 0 {
            return None;
        }
        let idx = self.tail;
        let ctrl = unsafe { core::ptr::read_volatile(&self.trbs[idx].ctrl) };
        if (ctrl & TRB_CTRL_HWO) != 0 {
            return None;
        }
        let rem = (unsafe { core::ptr::read_volatile(&self.trbs[idx].size) } & TRB_SIZE_MASK) as usize;
        #[cfg(target_arch = "arm")]
        unsafe {
            core::arch::asm!("dmb sy", options(nostack, preserves_flags));
        }
        let got = SLOT_BYTES.saturating_sub(rem);
        self.tail = (idx + 1) % SLOTS;
        self.inflight -= 1;
        Some((idx, got))
    }

    /// Borrow received buffer slice for `slot_idx`.
    #[inline]
    pub fn slot_slice(&self, slot_idx: usize, len: usize) -> &[u8] {
        &self.bufs[slot_idx][..len.min(SLOT_BYTES)]
    }
}

impl<const SLOTS: usize, const SLOT_BYTES: usize> Default for Dwc3BulkInRing<SLOTS, SLOT_BYTES> {
    fn default() -> Self {
        Self::new()
    }
}

impl<'d, B: MmioBus> Dwc3EndpointIn<'d, B> {
    /// Start or update the hardware circular TRB ring after committing one or more slots.
    ///
    /// Issues `DEPCMD_STARTTRANSFER` on the first kick, and `DEPCMD_UPDATETRANSFER` on
    /// every subsequent kick while the transfer remains active in hardware.
    pub fn ring_kick<const S: usize, const B_SZ: usize>(
        &mut self,
        ring: &mut Dwc3BulkInRing<S, B_SZ>,
    ) -> Result<(), EndpointError> {
        let phys = phys_ep(self.info.addr.index() as u8, true) as usize;
        critical_section::with(|cs| {
            let mut guard = self.shared.borrow(cs).borrow_mut();
            let Some(sh) = guard.as_mut() else {
                return Err(EndpointError::Disabled);
            };
            if (sh.state.ep_enabled & (1u16 << phys)) == 0 {
                ring.started = false;
                return Err(EndpointError::Disabled);
            }
            if !sh.state.ep_ring_active[phys] {
                if ring.started {
                    // Hardware transfer was terminated externally (e.g. UsbReset or STREAM_CTRL Stop).
                    ring.started = false;
                    return Err(EndpointError::Disabled);
                }
                let trb_addr = (&ring.trbs[ring.tail] as *const Trb) as usize as u64;
                sh.state.ep_done[phys] = false;
                sh.state.ep_progress[phys] = false;
                sh.state.rsc_idx[phys] = sh.ctrl.start_transfer(phys as u8, trb_addr);
                sh.state.ep_ring_active[phys] = true;
                ring.started = true;
            } else {
                sh.ctrl.update_transfer(phys as u8, sh.state.rsc_idx[phys]);
            }
            Ok(())
        })
    }

    /// Cleanly terminate an active circular Bulk IN transfer (`ENDTRANSFER`) and reset `ring`.
    pub fn ring_stop<const S: usize, const B_SZ: usize>(
        &mut self,
        ring: &mut Dwc3BulkInRing<S, B_SZ>,
    ) {
        let phys = phys_ep(self.info.addr.index() as u8, true) as usize;
        critical_section::with(|cs| {
            let mut guard = self.shared.borrow(cs).borrow_mut();
            if let Some(sh) = guard.as_mut() {
                if sh.state.ep_ring_active[phys] || sh.state.rsc_idx[phys] != 0 {
                    let rsc = sh.state.rsc_idx[phys];
                    if rsc != 0 {
                        sh.ctrl.end_transfer(phys as u8, rsc);
                        sh.state.rsc_idx[phys] = 0;
                    }
                    sh.state.ep_ring_active[phys] = false;
                    sh.state.ep_progress[phys] = false;
                    sh.state.ep_done[phys] = false;
                }
            }
        });
        ring.reset_sw();
    }

    /// Poll DWC3 events once and reclaim any completed TRB slots without suspending.
    pub fn ring_try_reclaim<const S: usize, const B_SZ: usize>(
        &mut self,
        ring: &mut Dwc3BulkInRing<S, B_SZ>,
    ) -> Result<(usize, u32), EndpointError> {
        let phys = phys_ep(self.info.addr.index() as u8, true) as usize;
        critical_section::with(|cs| {
            let mut guard = self.shared.borrow(cs).borrow_mut();
            let Some(sh) = guard.as_mut() else {
                return Err(EndpointError::Disabled);
            };
            if sh.ctrl.service_events(sh.state) > 0 {
                wake_pending_from_state(cs, sh.state);
            }
            sh.state.ep_progress[phys] = false;
            if (sh.state.ep_enabled & (1u16 << phys)) == 0
                || (ring.started && !sh.state.ep_ring_active[phys])
            {
                return Err(EndpointError::Disabled);
            }
            Ok(ring.reclaim())
        })
    }

    /// Wait until at least one TRB slot becomes free, `should_stop()` returns `true`,
    /// or the endpoint is disabled/reset. Returns `Ok((reclaimed_slots, meta_sum))`.
    pub async fn ring_wait_slot_or_stop<const S: usize, const B_SZ: usize, F: Fn() -> bool>(
        &mut self,
        ring: &mut Dwc3BulkInRing<S, B_SZ>,
        should_stop: F,
    ) -> Result<(usize, u32), EndpointError> {
        let phys = phys_ep(self.info.addr.index() as u8, true) as usize;
        poll_fn(|cx| {
            if should_stop() {
                return Poll::Ready(Ok(ring.reclaim()));
            }
            critical_section::with(|cs| {
                let mut guard = self.shared.borrow(cs).borrow_mut();
                let Some(sh) = guard.as_mut() else {
                    return Poll::Ready(Err(EndpointError::Disabled));
                };
                if sh.ctrl.service_events(sh.state) > 0 {
                    wake_pending_from_state(cs, sh.state);
                }
                sh.state.ep_progress[phys] = false;
                if (sh.state.ep_enabled & (1u16 << phys)) == 0
                    || (ring.started && !sh.state.ep_ring_active[phys])
                {
                    return Poll::Ready(Err(EndpointError::Disabled));
                }
                let (reclaimed, meta) = ring.reclaim();
                if reclaimed > 0 || ring.free_slots() > 0 {
                    return Poll::Ready(Ok((reclaimed, meta)));
                }
                EP_WAKERS.borrow(cs).borrow_mut()[phys] = Some(cx.waker().clone());
                Poll::Pending
            })
        })
        .await
    }
}

impl<'d, B: MmioBus> EndpointIn for Dwc3EndpointIn<'d, B> {
    async fn write(&mut self, buf: &[u8]) -> Result<(), EndpointError> {
        let phys = phys_ep(self.info.addr.index() as u8, true) as usize;
        let enabled = critical_section::with(|cs| {
            let mut guard = self.shared.borrow(cs).borrow_mut();
            if let Some(sh) = guard.as_mut() {
                if (sh.state.ep_enabled & (1u16 << phys)) == 0 {
                    return false;
                }
                sh.ctrl.arm_bulk_in(sh.state, buf);
                true
            } else {
                false
            }
        });
        if !enabled {
            return Err(EndpointError::Disabled);
        }
        poll_fn(|cx| {
            critical_section::with(|cs| {
                let mut guard = self.shared.borrow(cs).borrow_mut();
                if let Some(sh) = guard.as_mut() {
                    if sh.ctrl.service_events(sh.state) > 0 {
                        wake_pending_from_state(cs, sh.state);
                    }
                    if sh.state.ep_done[phys] {
                        sh.state.ep_done[phys] = false;
                        return Poll::Ready(Ok(()));
                    }
                }
                EP_WAKERS.borrow(cs).borrow_mut()[phys] = Some(cx.waker().clone());
                Poll::Pending
            })
        })
        .await
    }
}

impl<'d, B: MmioBus> Dwc3EndpointOut<'d, B> {
    /// Start or update a continuous circular Bulk OUT TRB ring (`STARTTRANSFER` / `UPDATETRANSFER`).
    pub fn ring_kick<const S: usize, const B_SZ: usize>(
        &mut self,
        ring: &mut Dwc3BulkInRing<S, B_SZ>,
    ) -> Result<(), EndpointError> {
        let phys = phys_ep(self.info.addr.index() as u8, false) as usize;
        critical_section::with(|cs| {
            let mut guard = self.shared.borrow(cs).borrow_mut();
            let Some(sh) = guard.as_mut() else {
                return Err(EndpointError::Disabled);
            };
            if (sh.state.ep_enabled & (1u16 << phys)) == 0 {
                ring.started = false;
                return Err(EndpointError::Disabled);
            }
            if !sh.state.ep_ring_active[phys] {
                if ring.started {
                    ring.started = false;
                    return Err(EndpointError::Disabled);
                }
                let trb_addr = (&ring.trbs[ring.tail] as *const Trb) as usize as u64;
                sh.state.ep_done[phys] = false;
                sh.state.ep_progress[phys] = false;
                sh.state.rsc_idx[phys] = sh.ctrl.start_transfer(phys as u8, trb_addr);
                sh.state.ep_ring_active[phys] = true;
                ring.started = true;
            } else {
                sh.ctrl.update_transfer(phys as u8, sh.state.rsc_idx[phys]);
            }
            Ok(())
        })
    }

    /// Cleanly terminate an active circular Bulk OUT transfer (`ENDTRANSFER`) and reset `ring`.
    pub fn ring_stop<const S: usize, const B_SZ: usize>(
        &mut self,
        ring: &mut Dwc3BulkInRing<S, B_SZ>,
    ) {
        let phys = phys_ep(self.info.addr.index() as u8, false) as usize;
        critical_section::with(|cs| {
            let mut guard = self.shared.borrow(cs).borrow_mut();
            if let Some(sh) = guard.as_mut() {
                if sh.state.ep_ring_active[phys] || sh.state.rsc_idx[phys] != 0 {
                    let rsc = sh.state.rsc_idx[phys];
                    if rsc != 0 {
                        sh.ctrl.end_transfer(phys as u8, rsc);
                        sh.state.rsc_idx[phys] = 0;
                    }
                    sh.state.ep_ring_active[phys] = false;
                    sh.state.ep_progress[phys] = false;
                    sh.state.ep_done[phys] = false;
                }
            }
        });
        ring.reset_sw();
    }

    /// Wait until at least one Bulk OUT TRB completes (`HWO == 0`) or the endpoint resets.
    pub async fn ring_wait_ready<const S: usize, const B_SZ: usize>(
        &mut self,
        ring: &mut Dwc3BulkInRing<S, B_SZ>,
    ) -> Result<(usize, usize), EndpointError> {
        let phys = phys_ep(self.info.addr.index() as u8, false) as usize;
        poll_fn(|cx| {
            critical_section::with(|cs| {
                let mut guard = self.shared.borrow(cs).borrow_mut();
                let Some(sh) = guard.as_mut() else {
                    return Poll::Ready(Err(EndpointError::Disabled));
                };
                if sh.ctrl.service_events(sh.state) > 0 {
                    wake_pending_from_state(cs, sh.state);
                }
                sh.state.ep_progress[phys] = false;
                if (sh.state.ep_enabled & (1u16 << phys)) == 0
                    || (ring.started && !sh.state.ep_ring_active[phys])
                {
                    return Poll::Ready(Err(EndpointError::Disabled));
                }
                if let Some(done) = ring.pop_out_completed() {
                    return Poll::Ready(Ok(done));
                }
                EP_WAKERS.borrow(cs).borrow_mut()[phys] = Some(cx.waker().clone());
                Poll::Pending
            })
        })
        .await
    }
}

impl<'d, B: MmioBus> Endpoint for Dwc3EndpointOut<'d, B> {
    fn info(&self) -> &EndpointInfo {
        &self.info
    }

    async fn wait_enabled(&mut self) {
        let phys = phys_ep(self.info.addr.index() as u8, false) as usize;
        poll_fn(|cx| {
            critical_section::with(|cs| {
                let guard = self.shared.borrow(cs).borrow();
                if let Some(sh) = guard.as_ref() {
                    if (sh.state.ep_enabled & (1u16 << phys)) != 0 {
                        return Poll::Ready(());
                    }
                }
                EP_WAKERS.borrow(cs).borrow_mut()[phys] = Some(cx.waker().clone());
                Poll::Pending
            })
        })
        .await;
    }
}

impl<'d, B: MmioBus> EndpointOut for Dwc3EndpointOut<'d, B> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        let phys = phys_ep(self.info.addr.index() as u8, false) as usize;
        let max_len = buf.len().min(HS_BULK_MPS);
        let enabled = critical_section::with(|cs| {
            let mut guard = self.shared.borrow(cs).borrow_mut();
            if let Some(sh) = guard.as_mut() {
                if (sh.state.ep_enabled & (1u16 << phys)) == 0 {
                    return false;
                }
                sh.ctrl.arm_bulk_out(sh.state, max_len);
                true
            } else {
                false
            }
        });
        if !enabled {
            return Err(EndpointError::Disabled);
        }
        poll_fn(|cx| {
            critical_section::with(|cs| {
                let mut guard = self.shared.borrow(cs).borrow_mut();
                if let Some(sh) = guard.as_mut() {
                    if sh.ctrl.service_events(sh.state) > 0 {
                        wake_pending_from_state(cs, sh.state);
                    }
                    if sh.state.ep_done[phys] {
                        sh.state.ep_done[phys] = false;
                        let got = sh.state.ep_xfer_len[phys].min(buf.len());
                        buf[..got].copy_from_slice(&sh.state.bulk_out_buf[..got]);
                        return Poll::Ready(Ok(got));
                    }
                }
                EP_WAKERS.borrow(cs).borrow_mut()[phys] = Some(cx.waker().clone());
                Poll::Pending
            })
        })
        .await
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell as StdRefCell;
    use std::collections::BTreeMap;

    struct HostTestCriticalSection;
    critical_section::set_impl!(HostTestCriticalSection);
    unsafe impl critical_section::Impl for HostTestCriticalSection {
        unsafe fn acquire() -> critical_section::RawRestoreState {}
        unsafe fn release(_token: critical_section::RawRestoreState) {}
    }

    struct FakeDwc3Mmio {
        regs: StdRefCell<BTreeMap<usize, u32>>,
        ep_cmds: StdRefCell<Vec<(u8, u32, u32, u32)>>,
        next_rsc: StdRefCell<u8>,
    }

    impl FakeDwc3Mmio {
        fn new() -> Self {
            let mut m = BTreeMap::new();
            m.insert(GSNPSID, GSNPSID_MDM9205);
            m.insert(GHWPARAMS3, GHWPARAMS3_MDM9205);
            m.insert(GCTL, 0x0010_2001);
            Self {
                regs: StdRefCell::new(m),
                ep_cmds: StdRefCell::new(Vec::new()),
                next_rsc: StdRefCell::new(1),
            }
        }

        fn reg(&self, off: usize) -> u32 {
            *self.regs.borrow().get(&off).unwrap_or(&0)
        }

        fn set_evcount(&self, bytes: u32) {
            self.regs.borrow_mut().insert(gevntcount(0), bytes);
        }
    }

    impl MmioBus for FakeDwc3Mmio {
        fn read32(&self, offset: usize) -> u32 {
            self.reg(offset)
        }

        fn write32(&self, offset: usize, mut val: u32) {
            if offset == DCTL && (val & DCTL_CSFTRST) != 0 {
                // Self-clearing soft reset.
                val &= !DCTL_CSFTRST;
            }
            if offset == gevntcount(0) {
                let cur = self.reg(gevntcount(0));
                self.regs
                    .borrow_mut()
                    .insert(offset, cur.saturating_sub(val & GEVNTCOUNT_MASK));
                return;
            }
            // Intercept DEPCMD writes: clear CMDACT and allocate XferRscIdx.
            if offset >= DEPCMD_BASE && offset < DEPCMD_BASE + NUM_PHYS_EPS * 0x10 {
                let rem = (offset - DEPCMD_BASE) % 0x10;
                if rem == 0x0C {
                    let ep = ((offset - DEPCMD_BASE) / 0x10) as u8;
                    let par0 = self.reg(depcmdpar0(ep));
                    let par1 = self.reg(depcmdpar1(ep));
                    self.ep_cmds.borrow_mut().push((ep, val, par0, par1));
                    val &= !DEPCMD_CMDACT;
                    if (val & DEPCMD_CMDTYP_MASK) == DEPCMD_STARTTRANSFER {
                        let rsc = if ep == 0 {
                            0
                        } else {
                            let mut n = self.next_rsc.borrow_mut();
                            let cur = *n;
                            *n += 1;
                            cur
                        };
                        val = (val & 0x0000_FFFF) | ((rsc as u32) << DEPCMD_PARAM_SHIFT);
                    }
                }
            }
            self.regs.borrow_mut().insert(offset, val);
        }
    }

    #[test]
    fn init_and_vbus_connect_match_mdm9205_silicon_and_qemu() {
        let mmio = FakeDwc3Mmio::new();
        let mut ctrl = Dwc3Controller::with_bus(mmio);
        let mut state = Dwc3State::new();

        assert_eq!(ctrl.snps_id(), GSNPSID_MDM9205);
        assert_eq!(ctrl.hw_params3(), GHWPARAMS3_MDM9205);

        ctrl.init(&mut state);
        assert_eq!(ctrl.bus().reg(GCTL) & GCTL_PRTCAP_MASK, GCTL_PRTCAP_DEVICE);
        assert_ne!(ctrl.bus().reg(GCTL) & GCTL_DSBLCLKGTNG, 0);
        assert_eq!(ctrl.bus().reg(GCTL), 0x0010_2001);
        assert_eq!(ctrl.bus().reg(GUSB2PHYCFG0) & ((1 << 8) | (1 << 6)), 0);
        assert_eq!(ctrl.bus().reg(GSBUSCFG0), 0x0E);
        assert_eq!(ctrl.bus().reg(DCFG) & DCFG_SPEED_MASK, DCFG_HIGHSPEED);
        assert_eq!(ctrl.bus().reg(GEVNT_BASE + 0x08), (EVBUF_WORDS * 4) as u32);
        assert_eq!(ctrl.active_endpoints(), 0x3);

        ctrl.vbus_connect();
        assert_eq!(
            ctrl.bus().reg(QSCRATCH_HS_PHY_CTRL)
                & (QSCRATCH_HS_PHY_UTMI_VBUS_VALID | QSCRATCH_HS_PHY_SW_SESSVLD_SEL),
            QSCRATCH_HS_PHY_UTMI_VBUS_VALID | QSCRATCH_HS_PHY_SW_SESSVLD_SEL
        );
        assert_ne!(ctrl.bus().reg(DCTL) & DCTL_RUN_STOP, 0);

        // Configure EP1 Bulk OUT (0x01, phys 2) & Bulk IN (0x81, phys 3).
        ctrl.configure_bulk_pair(&mut state, 1, 512);
        assert_eq!(ctrl.active_endpoints(), 0x000F);

        // Arm Bulk IN and verify PAR0=hi, PAR1=lo per Synopsys Table 6-70.
        ctrl.arm_bulk_in(&mut state, &[0x11, 0x22, 0x33, 0x44]);
        let expected_trb = (&state.ep1_in_trb as *const Trb) as usize as u64;
        let cmds = ctrl.bus().ep_cmds.borrow();
        let last = cmds.last().copied().unwrap();
        assert_eq!(last.0, 3);
        assert_eq!(last.1 & DEPCMD_CMDTYP_MASK, DEPCMD_STARTTRANSFER);
        assert_eq!(last.2, (expected_trb >> 32) as u32);
        assert_eq!(last.3, expected_trb as u32);
        assert_eq!(&state.bulk_in_buf[..4], &[0x11, 0x22, 0x33, 0x44]);
    }

    #[test]
    fn event_ring_decode_and_service_work_end_to_end() {
        let mmio = FakeDwc3Mmio::new();
        let mut ctrl = Dwc3Controller::with_bus(mmio);
        let mut state = Dwc3State::new();
        ctrl.init(&mut state);
        ctrl.set_address(7);
        assert_eq!((ctrl.bus().reg(DCFG) & DCFG_DEVADDR_MASK) >> DCFG_DEVADDR_SHIFT, 7);

        // Inject USBRST, CONNECTDONE (HS=0), and EP3 Bulk IN XferComplete into evbuf.
        state.evbuf[0] = EVENT_IS_NON_EP | ((DEVT_USBRST as u32) << DEVT_TYPE_SHIFT);
        state.evbuf[1] = EVENT_IS_NON_EP | ((DEVT_CONNECTDONE as u32) << DEVT_TYPE_SHIFT);
        state.evbuf[2] = (3u32 << DEPEVT_EPNUM_SHIFT) | ((DEPEVT_XFERCOMPLETE as u32) << DEPEVT_TYPE_SHIFT);
        ctrl.bus().set_evcount(12);

        let n = ctrl.service_events(&mut state);
        assert_eq!(n, 3);
        assert_eq!(ctrl.bus().reg(gevntcount(0)), 0);
        assert_eq!(state.ev_rd_idx, 3);
        assert_eq!(state.dev_addr, 0); // cleared by USBRST
        assert_eq!(state.pop_bus_event(), Some(Event::Reset));
        assert_eq!(state.pop_bus_event(), Some(Event::PowerDetected));
        assert!(state.ep_done[3]);
    }

    #[test]
    fn cold_reset_gctl_phycfg_and_qscratch_idempotency() {
        let mmio = FakeDwc3Mmio::new();
        // Simulate cold BCR reset defaults: GCTL without DSBLCLKGTNG/Device,
        // GUSB2PHYCFG0 with ENBLSLPM(8)+SUSPENDUSB20(6) set, and QSCRATCH_GENERAL_CFG
        // already switched to UTMI+ by `usb_clocks.rs`.
        mmio.write32(GCTL, 0x30C0_3000);
        mmio.write32(GUSB2PHYCFG0, 0x4010_2540);
        mmio.write32(
            QSCRATCH_GENERAL_CFG,
            QSCRATCH_GEN_PIPE_UTMI_CLK_SEL | QSCRATCH_GEN_PIPE3_PHYSTATUS_SW,
        );

        let mut ctrl = Dwc3Controller::with_bus(mmio);
        let mut state = Dwc3State::new();
        ctrl.init(&mut state);

        // Matches apps.elf snps_dcd_ops_config_core (DSBLCLKGTNG=1, PRTCAP=2, PWRDNSCALE=2).
        assert_eq!(ctrl.bus().reg(GCTL), 0x0010_2001);
        // Matches apps.elf FUN_813aa030(0): ENBLSLPM and SUSPENDUSB20 cleared, PHYSOFTRST untouched.
        assert_eq!(ctrl.bus().reg(GUSB2PHYCFG0) & ((1 << 31) | (1 << 8) | (1 << 6)), 0);
        // QSCRATCH_GENERAL_CFG stays UTMI-selected with PIPE_UTMI_CLK_DIS clear.
        assert_eq!(
            ctrl.bus().reg(QSCRATCH_GENERAL_CFG),
            QSCRATCH_GEN_PIPE_UTMI_CLK_SEL | QSCRATCH_GEN_PIPE3_PHYSTATUS_SW
        );
    }

    #[test]
    fn trb_layout_is_16_bytes_aligned() {
        assert_eq!(core::mem::size_of::<Trb>(), 16);
        assert_eq!(core::mem::align_of::<Trb>(), 16);
        let t = Trb::setup(0x8131_0000);
        assert_eq!(t.bpl, 0x8131_0000);
        assert_eq!(t.bph, 0);
        assert_eq!(t.remaining(), 8);
        assert!(t.hw_owned());
    }

    #[test]
    fn soft_reenum_usb_reset_and_status_nrdy_are_idempotent() {
        let mmio = FakeDwc3Mmio::new();
        // Simulate PBL leaving EP0..EP3 enabled and 8 bytes of stale events.
        mmio.write32(DALEPENA, 0x000F);
        mmio.set_evcount(8);
        let mut ctrl = Dwc3Controller::with_bus(mmio);
        let mut state = Dwc3State::new();
        let mut delay_called = false;

        ctrl.init_soft_reenum(&mut state, || {
            delay_called = true;
        });
        assert!(delay_called);
        assert!(state.wait_status_nrdy);
        assert_eq!(ctrl.active_endpoints(), 0x0003);
        assert_eq!(ctrl.bus().reg(gevntcount(0)), 0);

        // Enable Bulk EP1 pair and start a transfer, then simulate USB Reset.
        ctrl.configure_bulk_pair(&mut state, 1, 512);
        ctrl.arm_bulk_in(&mut state, &[1, 2, 3, 4]);
        assert_eq!(ctrl.active_endpoints(), 0x000F);

        state.evbuf[0] = EVENT_IS_NON_EP | ((DEVT_USBRST as u32) << DEVT_TYPE_SHIFT);
        state.evbuf[1] = EVENT_IS_NON_EP | ((DEVT_CONNECTDONE as u32) << DEVT_TYPE_SHIFT);
        state.evbuf[2] = (1u32 << DEPEVT_EPNUM_SHIFT)
            | ((DEPEVT_XFERNOTREADY as u32) << DEPEVT_TYPE_SHIFT)
            | ((DEPEVT_STATUS_CTRL_STATUS as u32) << DEPEVT_STATUS_SHIFT);
        ctrl.bus().set_evcount(12);

        let n = ctrl.service_events(&mut state);
        assert_eq!(n, 3);
        assert_eq!(ctrl.active_endpoints(), 0x0003);
        assert_eq!(state.ep_enabled, 0x0003);
        assert!(state.ep0_status_nrdy);
    }

    #[test]
    fn bulk_in_circular_trb_ring_layout_update_wrap_and_stop() {
        let mmio = FakeDwc3Mmio::new();
        let mut ctrl = Dwc3Controller::with_bus(mmio);
        let mut state = Dwc3State::new();
        ctrl.init(&mut state);
        ctrl.configure_bulk_pair(&mut state, 1, 512);

        let mut ring = Dwc3BulkInRing::<4, 512>::new();
        ring.reset_sw();

        // Verify `link_trb` is strictly contiguous at offset `4 * 16` after `trbs[0]`.
        let trb0_addr = (&ring.trbs[0] as *const Trb) as usize;
        let link_addr = (&ring.link_trb as *const Trb) as usize;
        assert_eq!(link_addr - trb0_addr, 4 * core::mem::size_of::<Trb>());
        assert_eq!(ring.link_trb.bpl, (trb0_addr as u64) as u32);
        assert!(ring.link_trb.hw_owned());

        let cell = Dwc3DriverCell::new();
        let mut driver = cell.init(ctrl, &mut state);
        let mut ep_in = driver
            .alloc_endpoint_in(
                EndpointType::Bulk,
                Some(EndpointAddress::from_parts(1, Direction::In)),
                512,
                0,
            )
            .unwrap();

        // Fill 2 slots and issue first kick -> STARTTRANSFER at trbs[0].
        for k in 0..2u8 {
            let b = ring.next_buf_mut().unwrap();
            b[0] = 0xA0 + k;
            ring.commit_filled(512, 1);
        }
        assert_eq!(ring.inflight(), 2);
        assert!(ring.trbs[0].hw_owned());
        assert_eq!(ring.trbs[0].ctrl & TRB_CTRL_LST, 0);
        assert_ne!(ring.trbs[0].ctrl & TRB_CTRL_IOC, 0);
        ep_in.ring_kick(&mut ring).unwrap();
        assert!(ring.is_started());

        // Fill 2 more slots (wrapping past slot 3 -> link_trb) and kick -> UPDATETRANSFER.
        for k in 2..4u8 {
            let b = ring.next_buf_mut().unwrap();
            b[0] = 0xA0 + k;
            ring.commit_filled(512, 2);
        }
        assert_eq!(ring.free_slots(), 0);
        assert!(ring.next_buf_mut().is_none());
        assert!(ring.link_trb.hw_owned());
        ep_in.ring_kick(&mut ring).unwrap();

        // Simulate hardware completing slots 0, 1, 2 (clearing HWO) and posting XferInProgress.
        for i in 0..3 {
            ring.trbs[i].ctrl &= !TRB_CTRL_HWO;
        }
        let (reclaimed, meta) = ep_in.ring_try_reclaim(&mut ring).unwrap();
        assert_eq!(reclaimed, 3);
        assert_eq!(meta, 1 + 1 + 2);
        assert_eq!(ring.inflight(), 1);
        assert_eq!(ring.free_slots(), 3);

        // Commit 1 wrapped slot at index 0 and kick -> UPDATETRANSFER.
        ring.next_buf_mut().unwrap()[0] = 0xEE;
        ring.commit_filled(256, 1);
        assert_eq!(ring.trbs[0].remaining(), 256);
        assert!(ring.trbs[0].hw_owned());
        ep_in.ring_kick(&mut ring).unwrap();

        // Verify DEPCMD sequence: STARTTRANSFER then 2x UPDATETRANSFER, then ENDTRANSFER on stop.
        ep_in.ring_stop(&mut ring);
        assert!(!ring.is_started());
        assert_eq!(ring.inflight(), 0);

        critical_section::with(|cs| {
            let guard = cell.inner.borrow(cs).borrow();
            let sh = guard.as_ref().unwrap();
            let cmds = sh.ctrl.bus().ep_cmds.borrow();
            let ep3_cmds: Vec<u32> = cmds
                .iter()
                .filter(|(ep, _, _, _)| *ep == 3)
                .map(|(_, cmd, _, _)| *cmd & DEPCMD_CMDTYP_MASK)
                .collect();
            assert_eq!(
                &ep3_cmds[ep3_cmds.len() - 4..],
                &[
                    DEPCMD_STARTTRANSFER,
                    DEPCMD_UPDATETRANSFER,
                    DEPCMD_UPDATETRANSFER,
                    DEPCMD_ENDTRANSFER,
                ]
            );
        });
    }

    #[test]
    fn bulk_out_ring_arms_csp_and_handles_short_packet() {
        let mut ring = Dwc3BulkInRing::<4, 4096>::new();
        ring.reset_sw();
        for _ in 0..4 {
            assert!(ring.arm_out_slot());
        }
        assert_eq!(ring.inflight(), 4);
        for i in 0..4 {
            let c = ring.trbs[i].ctrl;
            assert_ne!(c & TRB_CTRL_HWO, 0);
            assert_ne!(c & TRB_CTRL_CSP, 0, "Bulk OUT ring TRB must set CSP");
            assert_ne!(c & TRB_CTRL_IOC, 0);
            assert_ne!(c & TRB_CTRL_ISP_IMI, 0);
            assert_eq!(c & TRB_CTRL_LST, 0);
        }
        // Simulate hardware completing slot 0 with a 1456 B short packet (rem = 2640, TRBSTS = 3).
        ring.trbs[0].size = (3u32 << 28) | (4096 - 1456);
        ring.trbs[0].ctrl &= !TRB_CTRL_HWO;
        assert_eq!(ring.pop_out_completed(), Some((0, 1456)));
        assert_eq!(ring.inflight(), 3);
        assert!(ring.arm_out_slot());
        assert_eq!(ring.inflight(), 4);
    }
}
