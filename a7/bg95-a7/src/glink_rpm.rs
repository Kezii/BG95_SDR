//! Minimal, bounded, Non-Secure GLINK-RPM client over `RPM_MSG_RAM` (`0x0006_0000`).
//!
//! Talks directly to stock `rpm.mbn` (Cortex-M3) via the hardware-verified
//! MDM9205 GLINK RPM transport (`apps.elf` `xport_rpm.c` / `rpmclient.c`,
//! `rpm.elf`, and live `ramdump_20261126/MSGRAM.BIN`):
//!
//! - TOC at `0x0006_2F00`: magic `"0trg"` (`0x6772_7430`), `count`, then
//!   `count` × 12-byte `{ name: [u8; 4], offset: u32, size: u32 }` entries.
//! - APPS -> RPM TX ring `"r2pa"` (`off = 0x0210`, `size = 0x0600`):
//!   `+0x00` = `rd` (owned by RPM), `+0x04` = `wr` (owned by APPS), `+0x08..` = data.
//! - RPM -> APPS RX ring `"pa2r"` (`off = 0x0818`, `size = 0x0600`):
//!   `+0x00` = `rd` (owned by APPS), `+0x04` = `wr` (owned by RPM), `+0x08..` = data.
//! - APPS -> RPM doorbell: `APCS_IPC` (`0x0B01_1008`) = `1 << 0` (NS-writable).
//!
//! Used by `apps.mbn` to vote:
//! 1. Stock USB HS1 regulators & clocks (`/pmic/client/usb_hs1` = `LDO2` 1.2 V +
//!    `LDO5` 1.8 V; `/xo/cxo` = `clk0`; `/clk/pcnoc` = `clk1`; `/clk/bimc` = `clk2`).
//! 2. SDR105 RX-only RF rails (`SMPS2` 1.9 V, `LDO3` 1.2375 V, `LDO6` 1.8 V,
//!    `CLK4` `RF_CLK1` 19.2 MHz) through stock `rpm.mbn`, resolving direct SPMI
//!    EE ownership denial without touching protected core rails (`SMPS1`/`LDO1`/`LDO4`).

use core::ptr;

use aarch32_cpu::asm::{dmb, dsb};
use bg95_embassy_time::qtmr::APCS_QTMR_F0_PA;

/// `RPM_SS_MSG_RAM` physical base (identity-mapped Device memory in `mmu.rs`).
const RPM_MSG_RAM_BASE: usize = 0x0006_0000;
const RPM_MSG_RAM_SIZE: usize = 0x0000_3000;
const RPM_TOC_OFF: usize = 0x0000_2F00;
const RPM_TOC_MAGIC: u32 = u32::from_le_bytes(*b"0trg");

/// `APCS_IPC` (`0x0B01_1008`): bit 0 rings the APPS -> RPM GLINK doorbell.
const APCS_IPC_REG: usize = 0x0B01_1008;
const APCS_IPC_RPM_GLINK_BIT: u32 = 1 << 0;

/// GCC `MSG_RAM` branch vote (`svd/specs/a7/gcc.yaml`, `apps.bin` has 5 hits for `0x45004`).
/// NOTE: NEVER touch `GCC_MSG_RAM_AHB_CBCR` (`0x0182_B004`) directly — 0 hits in `apps.bin`!
const GCC_APCS_CLOCK_BRANCH_ENA_VOTE: usize = 0x0184_5004;
const GCC_VOTE_MSG_RAM_AHB: u32 = 1 << 6;

// GLINK-RPM wire commands (`xport_rpm.c` + `MSGRAM.BIN`).
const CMD_VERSION: u16 = 0;
const CMD_VERSION_ACK: u16 = 1;
const CMD_OPEN: u16 = 2;
const CMD_OPEN_ACK: u16 = 4;
const CMD_TX_DATA: u16 = 9;

const GLINK_VER: u16 = 1;
const LOCAL_LCID: u16 = 1;
const CHANNEL_NAME: &[u8] = b"rpm_requests\0";

/// RPM KVP request service & active set (`MSGRAM.BIN`: `0x0100_00xx`, ack `0x0103_0004`).
const RPM_SVC_REQUEST: u8 = 0x01;
const RPM_SET_ACTIVE: u8 = 0x00;
const RPM_ACK_HDR: u32 = 0x0103_0004;

/// 19.2 MHz ticks per millisecond.
const TICKS_PER_MS: u32 = 19_200;

#[inline]
unsafe fn read32(addr: usize) -> u32 {
    unsafe { ptr::read_volatile(addr as *const u32) }
}

#[inline]
unsafe fn write32(addr: usize, val: u32) {
    unsafe { ptr::write_volatile(addr as *mut u32, val) }
}

#[inline]
fn qtmr_now() -> u32 {
    unsafe { ptr::read_volatile(APCS_QTMR_F0_PA as *const u32) }
}

#[derive(Clone, Copy)]
struct RingDesc {
    off: usize,
    size: usize,
}

impl RingDesc {
    fn is_valid(&self) -> bool {
        self.size >= 64
            && (self.size & 7) == 0
            && self.off < RPM_TOC_OFF
            && self.off + 8 + self.size <= RPM_TOC_OFF
    }

    #[inline]
    fn rd(&self) -> usize {
        (unsafe { read32(RPM_MSG_RAM_BASE + self.off) } as usize) % self.size
    }

    #[inline]
    fn set_rd(&self, val: usize) {
        dmb();
        unsafe { write32(RPM_MSG_RAM_BASE + self.off, (val % self.size) as u32) };
        dsb();
    }

    #[inline]
    fn wr(&self) -> usize {
        (unsafe { read32(RPM_MSG_RAM_BASE + self.off + 4) } as usize) % self.size
    }

    #[inline]
    fn set_wr(&self, val: usize) {
        dmb();
        unsafe { write32(RPM_MSG_RAM_BASE + self.off + 4, (val % self.size) as u32) };
        dsb();
    }

    fn avail(&self) -> usize {
        let rd = self.rd();
        let wr = self.wr();
        if wr >= rd {
            wr - rd
        } else {
            self.size - rd + wr
        }
    }

    fn free(&self) -> usize {
        self.size.saturating_sub(self.avail() + 8)
    }

    fn read_bytes(&self, pos: usize, dst: &mut [u8]) {
        // RPM_MSG_RAM (`0x0006_0000`) requires 32-bit aligned word accesses;
        // sub-word `ldrb`/`strb` faults with AXI slave error -> TZ Data Abort!
        let base = RPM_MSG_RAM_BASE + self.off + 8;
        let mut i = 0usize;
        while i < dst.len() {
            let idx = (pos + i) % self.size;
            let word = unsafe { read32(base + (idx & !3)) }.to_le_bytes();
            let lane = idx & 3;
            let take = (4 - lane).min(dst.len() - i);
            dst[i..i + take].copy_from_slice(&word[lane..lane + take]);
            i += take;
        }
    }

    fn write_bytes(&self, pos: usize, src: &[u8]) {
        // Strictly 32-bit word-aligned writes (all GLINK frames & ring cursors
        // are 8-byte aligned multiples of 4).
        let base = RPM_MSG_RAM_BASE + self.off + 8;
        let mut i = 0usize;
        while i + 4 <= src.len() {
            let idx = (pos + i) % self.size;
            let word = u32::from_le_bytes([src[i], src[i + 1], src[i + 2], src[i + 3]]);
            unsafe { write32(base + (idx & !3), word) };
            i += 4;
        }
    }
}

/// Active GLINK-RPM link over `RPM_MSG_RAM` (`r2pa` TX / `pa2r` RX).
pub struct RpmLink {
    tx: RingDesc,
    rx: RingDesc,
    next_msg_id: u32,
    ver_acked: bool,
    remote_opened: bool,
    open_acked: bool,
    last_acked_id: u32,
}

impl RpmLink {
    /// Ensure `GCC_MSG_RAM_AHB_CBCR` is running, locate `"r2pa"`/`"pa2r"` in the
    /// `"0trg"` TOC, and complete the GLINK-RPM `VERSION` + `OPEN("rpm_requests")`
    /// handshake with stock `rpm.mbn` (bounded timeout, never hangs).
    pub fn connect() -> Option<Self> {
        // Vote MSG_RAM AHB clock on in APCS bank (never read XPU-protected 0x0182_B004).
        unsafe {
            let v = read32(GCC_APCS_CLOCK_BRANCH_ENA_VOTE) | GCC_VOTE_MSG_RAM_AHB;
            write32(GCC_APCS_CLOCK_BRANCH_ENA_VOTE, v);
        }
        dsb();

        // Verify `"0trg"` TOC magic at 0x0006_2F00.
        let magic = unsafe { read32(RPM_MSG_RAM_BASE + RPM_TOC_OFF) };
        if magic != RPM_TOC_MAGIC {
            return None;
        }
        let count = unsafe { read32(RPM_MSG_RAM_BASE + RPM_TOC_OFF + 4) }.min(16) as usize;
        let mut tx = None;
        let mut rx = None;
        for i in 0..count {
            let ent = RPM_MSG_RAM_BASE + RPM_TOC_OFF + 8 + i * 12;
            if ent + 12 > RPM_MSG_RAM_BASE + RPM_MSG_RAM_SIZE {
                break;
            }
            let name = unsafe { read32(ent) }.to_le_bytes();
            let off = unsafe { read32(ent + 4) } as usize;
            let size = unsafe { read32(ent + 8) } as usize;
            let desc = RingDesc { off, size };
            if !desc.is_valid() {
                continue;
            }
            if &name == b"r2pa" {
                tx = Some(desc);
            } else if &name == b"pa2r" {
                rx = Some(desc);
            }
        }
        let mut link = Self {
            tx: tx?,
            rx: rx?,
            next_msg_id: 1,
            ver_acked: false,
            remote_opened: false,
            open_acked: false,
            last_acked_id: 0,
        };

        // Match `apps.elf` `xport_rpm_init` (`fn_0x814dad7a.c` lines 94-95):
        // initialize APPS-owned ring cursors cleanly on fresh cold boot.
        if link.tx.rd() == 0 {
            link.tx.set_wr(0);
        }
        if link.rx.wr() == 0 {
            link.rx.set_rd(0);
        }

        // Drain any early RPM hello frames already sitting in `pa2r`.
        link.drain_rx();

        // 1. GLINK VERSION(1) handshake.
        link.send_ctrl(CMD_VERSION, GLINK_VER, 0);
        if !link.wait_until(50, |l| l.ver_acked) {
            return None;
        }

        // 2. Open `"rpm_requests"` channel (`lcid = 1`, `len = 13`).
        link.send_open(LOCAL_LCID, CHANNEL_NAME);
        if !link.wait_until(50, |l| l.open_acked && l.remote_opened) {
            // Some RPM revisions may already have the channel open; accept open_acked.
            if !link.open_acked {
                return None;
            }
        }
        Some(link)
    }

    fn ring_doorbell(&self) {
        dsb();
        unsafe { write32(APCS_IPC_REG, APCS_IPC_RPM_GLINK_BIT) };
        dsb();
    }

    fn send_raw_frame(&mut self, frame: &[u8]) -> bool {
        let padded = (frame.len() + 7) & !7;
        if padded > 128 {
            return false;
        }
        let mut aligned = [0u8; 128];
        aligned[..frame.len()].copy_from_slice(frame);
        // Wait briefly for TX ring space (bounded 20 ms).
        let start = qtmr_now();
        while self.tx.free() < padded {
            self.drain_rx();
            if qtmr_now().wrapping_sub(start) >= 20 * TICKS_PER_MS {
                return false;
            }
            core::hint::spin_loop();
        }
        let wr = self.tx.wr();
        self.tx.write_bytes(wr, &aligned[..padded]);
        self.tx.set_wr((wr + padded) % self.tx.size);
        self.ring_doorbell();
        true
    }

    fn send_ctrl(&mut self, cmd: u16, param: u16, word1: u32) -> bool {
        let mut buf = [0u8; 8];
        buf[0..2].copy_from_slice(&cmd.to_le_bytes());
        buf[2..4].copy_from_slice(&param.to_le_bytes());
        buf[4..8].copy_from_slice(&word1.to_le_bytes());
        self.send_raw_frame(&buf)
    }

    fn send_open(&mut self, lcid: u16, name: &[u8]) -> bool {
        let mut buf = [0u8; 32];
        let n = name.len().min(24);
        buf[0..2].copy_from_slice(&CMD_OPEN.to_le_bytes());
        buf[2..4].copy_from_slice(&lcid.to_le_bytes());
        buf[4..8].copy_from_slice(&(n as u32).to_le_bytes());
        buf[8..8 + n].copy_from_slice(&name[..n]);
        let total = (8 + n + 7) & !7;
        self.send_raw_frame(&buf[..total])
    }

    fn drain_rx(&mut self) {
        let mut hdr = [0u8; 16];
        let mut body = [0u8; 64];
        for _ in 0..32u32 {
            let avail = self.rx.avail();
            if avail < 8 {
                break;
            }
            let rd = self.rx.rd();
            self.rx.read_bytes(rd, &mut hdr[..8]);
            let cmd = u16::from_le_bytes([hdr[0], hdr[1]]);
            let param = u16::from_le_bytes([hdr[2], hdr[3]]);
            let word1 = u32::from_le_bytes([hdr[4], hdr[5], hdr[6], hdr[7]]);

            let frame_len = match cmd {
                CMD_VERSION => {
                    self.rx.set_rd((rd + 8) % self.rx.size);
                    let _ = self.send_ctrl(CMD_VERSION_ACK, param, 0);
                    continue;
                }
                CMD_VERSION_ACK => {
                    self.ver_acked = true;
                    8
                }
                CMD_OPEN => {
                    let name_len = word1 as usize;
                    let total = 8 + ((name_len + 7) & !7);
                    if avail < total {
                        break;
                    }
                    self.rx.set_rd((rd + total) % self.rx.size);
                    self.remote_opened = true;
                    let _ = self.send_ctrl(CMD_OPEN_ACK, param, 0);
                    continue;
                }
                CMD_OPEN_ACK => {
                    self.open_acked = true;
                    8
                }
                CMD_TX_DATA => {
                    if avail < 16 {
                        break;
                    }
                    self.rx.read_bytes(rd, &mut hdr);
                    let body_len = u32::from_le_bytes([hdr[8], hdr[9], hdr[10], hdr[11]]) as usize;
                    let total = 16 + ((body_len + 7) & !7);
                    if total > self.rx.size || avail < total {
                        break;
                    }
                    if body_len >= 8 && body_len <= body.len() {
                        self.rx.read_bytes((rd + 16) % self.rx.size, &mut body[..body_len]);
                        let ack_hdr = u32::from_le_bytes([body[0], body[1], body[2], body[3]]);
                        if ack_hdr == RPM_ACK_HDR {
                            self.last_acked_id =
                                u32::from_le_bytes([body[4], body[5], body[6], body[7]]);
                        }
                    }
                    total
                }
                _ => 8,
            };
            self.rx.set_rd((rd + frame_len) % self.rx.size);
        }
    }

    fn wait_until(&mut self, timeout_ms: u32, pred: impl Fn(&Self) -> bool) -> bool {
        let ticks = timeout_ms.saturating_mul(TICKS_PER_MS);
        let start = qtmr_now();
        let mut guard = 0u32;
        while !pred(self) {
            self.drain_rx();
            if pred(self) {
                return true;
            }
            guard += 1;
            if qtmr_now().wrapping_sub(start) >= ticks || guard >= 5_000_000 {
                return false;
            }
            core::hint::spin_loop();
        }
        true
    }

    /// Send one Active-Set RPM KVP resource request over `"rpm_requests"` and
    /// wait (bounded 30 ms) for RPM's `0x0103_0004 <msg_id>` completion ACK.
    pub fn send_kvp_request(
        &mut self,
        res_type: [u8; 4],
        res_id: u16,
        kvps: &[([u8; 4], u32)],
    ) -> bool {
        let kvp_bytes = kvps.len() * 12;
        let body_len = 16 + kvp_bytes;
        let total_len = 16 + ((body_len + 7) & !7);
        if total_len > 128 {
            return false;
        }
        let msg_id = self.next_msg_id;
        self.next_msg_id = self.next_msg_id.wrapping_add(1).max(1);

        let mut buf = [0u8; 128];
        // GLINK TX_DATA header (16 bytes)
        buf[0..2].copy_from_slice(&CMD_TX_DATA.to_le_bytes());
        buf[2..4].copy_from_slice(&LOCAL_LCID.to_le_bytes());
        buf[8..12].copy_from_slice(&(body_len as u32).to_le_bytes());

        // RPM Request header (16 bytes, verified against MSGRAM.BIN 0x0270..0x03B0)
        let hdr0 = ((RPM_SVC_REQUEST as u32) << 24)
            | ((RPM_SET_ACTIVE as u32) << 16)
            | ((12 + kvp_bytes) as u32);
        let res_word = u32::from_le_bytes(res_type);
        let id_len_word = ((res_id as u32) << 16) | (kvp_bytes as u32);
        buf[16..20].copy_from_slice(&hdr0.to_le_bytes());
        buf[20..24].copy_from_slice(&msg_id.to_le_bytes());
        buf[24..28].copy_from_slice(&res_word.to_le_bytes());
        buf[28..32].copy_from_slice(&id_len_word.to_le_bytes());

        let mut off = 32;
        for &(key, val) in kvps {
            buf[off..off + 4].copy_from_slice(&key);
            buf[off + 4..off + 8].copy_from_slice(&4u32.to_le_bytes());
            buf[off + 8..off + 12].copy_from_slice(&val.to_le_bytes());
            off += 12;
        }

        if !self.send_raw_frame(&buf[..total_len]) {
            return false;
        }
        self.wait_until(30, |l| l.last_acked_id == msg_id)
    }

    /// Vote stock `apps.elf` USB HS1 supplies and clocks:
    /// - `/pmic/client/usb_hs1` = 1: `LDO2` (1.2 V) + `LDO5` (1.8 V) (`apps.elf @0x8164a9bc..0x8164ac6c`)
    /// - `/xo/cxo` = 2: `clk0` #0 `Enab = 1` (`apps.elf ClockAppsXO.c`)
    /// - `/clk/pcnoc` = 100 MHz (`clk1` #0 `KHz = 100_000`) & `/clk/bimc` = 240 MHz (`clk2` #0 `KHz = 240_000`)
    pub fn vote_usb_hs1_and_clocks(&mut self) -> u32 {
        let mut acks = 0u32;
        // LDO2 (1.2 V USB HS1 PHY core): exact MSGRAM.BIN KVP order (uv + swen)
        if self.send_kvp_request(*b"ldoa", 2, &[(*b"uv\0\0", 1_200_000), (*b"swen", 1)]) {
            acks += 1;
        }
        // LDO5 (1.8 V USB HS1 PHY I/O & RF VIO): exact MSGRAM.BIN KVP order + NPM (`lsmd=1`)
        if self.send_kvp_request(
            *b"ldoa",
            5,
            &[(*b"uv\0\0", 1_800_000), (*b"swen", 1), (*b"lsmd", 1)],
        ) {
            acks += 1;
        }
        // CXO 19.2 MHz XO clock buffer (/xo/cxo)
        if self.send_kvp_request(*b"clk0", 0, &[(*b"Enab", 1)]) {
            acks += 1;
        }
        // PCNOC 100 MHz (/clk/pcnoc)
        if self.send_kvp_request(*b"clk1", 0, &[(*b"KHz\0", 100_000)]) {
            acks += 1;
        }
        // BIMC 240 MHz (/clk/bimc)
        if self.send_kvp_request(*b"clk2", 0, &[(*b"KHz\0", 240_000)]) {
            acks += 1;
        }
        acks
    }

    /// Vote SDR105 RX-only RF supplies & reference clock through stock `rpm.mbn`
    /// (`qdsp6sw.elf` PAM table + `bg95-rf/src/pmic_rf_rails.rs`):
    /// - `SMPS2` (`smpa` #2): 1.900 V P-LDO parent
    /// - `LDO3` (`ldoa` #3): 1.2375 V SDR105 `VREG_RF_1P3`
    /// - `LDO6` (`ldoa` #6): 1.800 V SDR105 `VREG_RF_1P8`
    /// - `CLK4` (`clka` #4): 19.2 MHz `RF_CLK1` to SDR105
    ///
    /// Strictly RX-safe: never touches protected core rails (`SMPS1`/`LDO1`/`LDO4`)
    /// or any TX PA control.
    pub fn vote_sdr105_rf_rails(&mut self) -> u32 {
        let mut acks = 0u32;
        // SMPS2 active RF mode (`rf1_tech_init` mode 2): 2.400 V + PWM (`ssmd=2`)
        if self.send_kvp_request(
            *b"smpa",
            2,
            &[(*b"uv\0\0", 2_400_000), (*b"swen", 1), (*b"ssmd", 2)],
        ) {
            acks += 1;
        }
        // LDO3 (`VREG_RF_1P3`, `rf1_tech_lte` mode 2): 1.2375 V + NPM (`lsmd=1`)
        if self.send_kvp_request(
            *b"ldoa",
            3,
            &[(*b"uv\0\0", 1_237_500), (*b"swen", 1), (*b"lsmd", 1)],
        ) {
            acks += 1;
        }
        // LDO6 (`VREG_RF_1P8`, `rf1_tech_lte` mode 2): 1.800 V + NPM (`lsmd=1`)
        if self.send_kvp_request(
            *b"ldoa",
            6,
            &[(*b"uv\0\0", 1_800_000), (*b"swen", 1), (*b"lsmd", 1)],
        ) {
            acks += 1;
        }
        // CLK4 (`PM_CLK_RF_1` 19.2 MHz XO to SDR105)
        if self.send_kvp_request(*b"clka", 4, &[(*b"swen", 1)]) {
            acks += 1;
        }
        acks
    }
}

/// Connect to stock `rpm.mbn` over `RPM_MSG_RAM` and vote both USB HS1 rails/clocks
/// and SDR105 RX-only RF rails. Returns `(usb_acks, rf_acks)`.
pub fn vote_usb_and_rf_rails() -> (u32, u32) {
    let Some(mut link) = RpmLink::connect() else {
        return (0, 0);
    };
    let usb_acks = link.vote_usb_hs1_and_clocks();
    let rf_acks = link.vote_sdr105_rf_rails();
    (usb_acks, rf_acks)
}
