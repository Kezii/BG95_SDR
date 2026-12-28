//! Volatile Hexagon QDSP6v67 DSP loader, cold-boot sequence, and APCS WDT warm reboot.
//!
//! Used by `usb_sdr` to handle the frozen `BSDR` v1 EDL extensions:
//! - `REQ_DSP_LOAD` (`0x40`): copy `<= 512` B chunks into OCIMEM (`0x0862_0000`, max 32 KiB)
//!   or DDR (`0x8000_0000`)
//! - `REQ_DSP_BOOT` (`0x41`): Secure-World QDSP6v67 clock/clamp/EVB/reset-release sequence
//! - `REQ_DSP_STATUS` (`0x42`): report `{state, entry_pa, loaded_bytes, dsp_heartbeat}`
//! - `REQ_REBOOT_EDL` (`0xFE`) / `REQ_REBOOT_STOCK` (`0xFF`): program `TCSR_BOOT_MISC_DETECT`
//!   (`0x0193_D100`) and trigger `APCS_WDT` (`0x0B01_7000`) warm reset.

#![cfg_attr(feature = "flasher", allow(dead_code))]

use core::ptr;
#[cfg(feature = "edl")]
use core::sync::atomic::{AtomicBool, Ordering};

use aarch32_cpu::asm::{dsb, isb};
#[cfg(not(all(feature = "edl", not(feature = "edl-secure-world"))))]
use bg95_hal::sdr_proto::DSP_STATE_LOADED;
use bg95_hal::sdr_proto::{
    DspStatusResp, DSP_BOOT_FLAG_HW_RESET, DSP_DDR_BASE, DSP_LOAD_CHUNK_MAX, DSP_OCIMEM_BASE,
    DSP_OCIMEM_MAX_LEN, DSP_STATE_BOOTING, DSP_STATE_ERR, DSP_STATE_IDLE, DSP_STATE_RUNNING,
    DSP_TARGET_DDR, DSP_TARGET_OCIMEM,
};
#[cfg(feature = "edl")]
use bg95_hal::sdr_proto::DSP_BOOT_FLAG_RF_RAILS;
#[cfg(feature = "edl-secure-world")]
use bg95_rf::pmic_rf_rails::{MmioBus, PmicArbV2, Q6ssBootSeq, RfRailConfig};

// ---------------------------------------------------------------------------
// Hardware MMIO addresses
// ---------------------------------------------------------------------------

/// Tracks whether cold-EDL PME9205 RF rails (`SMPS2`/`LDO5`/`LDO3`/`LDO6`/`CLK4`)
/// and MSS CCS RFFE masters (`0x0431_FC04`) are verified accessible & active.
#[cfg(feature = "edl")]
static RF_RAILS_READY: AtomicBool = AtomicBool::new(false);

/// Returns `true` after `bringup_edl_rf_rails()` has enabled the SDR105 RF supplies
/// and confirmed MSS CCS RFFE master accessibility.
#[cfg(feature = "edl")]
pub fn rf_rails_ready() -> bool {
    RF_RAILS_READY.load(Ordering::Acquire)
}

#[cfg(feature = "edl-secure-world")]
extern "C" {
    fn probe_mmio_read32(addr: usize, out: *mut u32) -> u32;
    fn probe_mmio_write32(addr: usize, val: u32) -> u32;
}

/// Fault-safe 32-bit MMIO read (returns `None` on Data Abort instead of rebooting).
#[cfg(feature = "edl-secure-world")]
#[inline]
pub fn try_read32(addr: usize) -> Option<u32> {
    let mut val: u32 = 0;
    // SAFETY: `probe_mmio_read32` installs `__mmio_probe_fixup` caught by `_dabt`.
    let ok = unsafe { probe_mmio_read32(addr, &mut val as *mut u32) };
    if ok != 0 {
        Some(val)
    } else {
        None
    }
}

/// Fault-safe 32-bit MMIO write (returns `false` on Data Abort instead of rebooting).
#[cfg(feature = "edl-secure-world")]
#[inline]
pub fn try_write32(addr: usize, val: u32) -> bool {
    // SAFETY: `probe_mmio_write32` installs `__mmio_probe_fixup` caught by `_dabt`.
    unsafe { probe_mmio_write32(addr, val) != 0 }
}

/// Bare-metal fault-safe identity-mapped MMIO bus adapter for `bg95_rf::pmic_rf_rails` in EDL mode.
#[cfg(feature = "edl-secure-world")]
struct EdlMmioBus {
    aborts: u32,
}

#[cfg(feature = "edl-secure-world")]
impl EdlMmioBus {
    const fn new() -> Self {
        Self { aborts: 0 }
    }
}

#[cfg(feature = "edl-secure-world")]
impl MmioBus for EdlMmioBus {
    fn read32(&mut self, addr: usize) -> u32 {
        match try_read32(addr) {
            Some(v) => v,
            None => {
                self.aborts = self.aborts.saturating_add(1);
                0
            }
        }
    }

    fn write32(&mut self, addr: usize, val: u32) {
        if !try_write32(addr, val) {
            self.aborts = self.aborts.saturating_add(1);
        }
    }

    fn dsb(&mut self) {
        dsb();
    }

    fn delay_us(&mut self, us: u32) {
        if us == 0 {
            return;
        }
        let ticks = (us.saturating_mul(192) + 9) / 10;
        let qtmr = bg95_embassy_time::qtmr::APCS_QTMR_F0_PA as *const u32;
        let start = unsafe { ptr::read_volatile(qtmr) };
        let mut guard = 0u32;
        while unsafe { ptr::read_volatile(qtmr) }.wrapping_sub(start) < ticks && guard < 4_000_000 {
            guard += 1;
            core::hint::spin_loop();
        }
    }
}

/// Cold-EDL PME9205 RF rail & MSS/RFFE bring-up.
///
/// Under stock `XBL_SEC` (`SCR.NS = 1`, `SCR.EA = 1`), `PMIC_ARB` / `GCC_MSS` /
/// `QDSP6SS` / `CCS RFFE` are XPU-protected or clock-gated and trap into the
/// Secure Monitor on direct access. In default NS-SVC `edl` builds this returns
/// `(0, false)` cleanly without touching restricted MMIO (keeping USB 2.0 HS
/// 100% live). Direct Secure-World bring-up is compiled only under
/// `feature = "edl-secure-world"`.
#[cfg(all(feature = "edl", not(feature = "edl-secure-world")))]
pub fn bringup_edl_rf_rails() -> (u32, bool) {
    RF_RAILS_READY.store(false, Ordering::Release);
    (0, false)
}

#[cfg(feature = "edl-secure-world")]
pub fn bringup_edl_rf_rails() -> (u32, bool) {
    use bg95_rf::pmic_rf_rails::{
        GCC_APCS_BRANCH_VOTE, GCC_MSS_CFG_AHB_CBCR, GCC_MSS_RESTART, GCC_SPMI_SER_CBCR,
        PMIC_ARB_BASE, PMIC_ARB_CHAN_TBL_OFF, PMIC_ARB_CH_STRIDE, PMIC_ARB_CORE_OFF,
        PMIC_ARB_OBS_OFF, QDSP6SS_RST_EVB,
    };

    let mut mask: u32 = 0;
    if try_read32(GCC_APCS_BRANCH_VOTE).is_some() {
        mask |= 1 << 0;
    }
    if try_read32(GCC_SPMI_SER_CBCR).is_some() {
        mask |= 1 << 1;
    }
    if try_read32(PMIC_ARB_BASE + PMIC_ARB_CHAN_TBL_OFF + 55 * 4).is_some() {
        mask |= 1 << 2;
    }
    if try_read32(PMIC_ARB_BASE + PMIC_ARB_OBS_OFF + 55 * PMIC_ARB_CH_STRIDE + 0x08).is_some() {
        mask |= 1 << 3;
    }
    if try_read32(PMIC_ARB_BASE + PMIC_ARB_CORE_OFF + 23 * PMIC_ARB_CH_STRIDE + 0x08).is_some() {
        mask |= 1 << 4;
    }
    if try_read32(GCC_MSS_CFG_AHB_CBCR).is_some() {
        mask |= 1 << 5;
    }
    if try_read32(GCC_MSS_RESTART).is_some() {
        mask |= 1 << 6;
    }
    if try_read32(QDSP6SS_RST_EVB).is_some() {
        mask |= 1 << 7;
    }
    if try_read32(DSP_OCIMEM_BASE).is_some() {
        mask |= 1 << 9;
    }

    // Attempt SPMI clocks + PME9205 REVID + RF rails only on accessible windows.
    let mut arb = PmicArbV2::new(EdlMmioBus::new());
    if (mask & (1 << 0)) != 0 && (mask & (1 << 1)) != 0 {
        let _ = arb.enable_gcc_spmi_clocks();
    }
    if (mask & (1 << 2)) != 0 {
        let _ = arb.ensure_channel_table();
    }
    if (mask & (1 << 3)) != 0 {
        if arb.probe_pme9205_revid().is_ok() && arb.bus().aborts == 0 {
            mask |= 1 << 10;
        }
    }
    if (mask & (1 << 4)) != 0 {
        let aborts_before = arb.bus().aborts;
        if arb.enable_rf_rails(RfRailConfig::rx_default()).is_ok()
            && arb.bus().aborts == aborts_before
        {
            mask |= 1 << 11;
        }
    }

    // Attempt MSS reset release & AHB ungate only if GCC MSS registers are accessible.
    if (mask & (1 << 5)) != 0 && (mask & (1 << 6)) != 0 {
        let _ = try_write32(GCC_MSS_RESTART, 0);
        dsb();
        let mut bus = EdlMmioBus::new();
        bus.delay_us(200);
        if let Some(ahb) = try_read32(GCC_MSS_CFG_AHB_CBCR) {
            let _ = try_write32(GCC_MSS_CFG_AHB_CBCR, (ahb & 0xF000_8000) | 1);
            dsb();
            for _ in 0..50_000u32 {
                if try_read32(GCC_MSS_CFG_AHB_CBCR).map_or(true, |v| (v & (1 << 31)) == 0) {
                    break;
                }
                core::hint::spin_loop();
            }
        }
    }

    let ccs_ok = try_read32(bg95_rf::sdr105_silicon::CCS_RESET_CTRL_PA as usize).is_some();
    if ccs_ok {
        mask |= 1 << 8;
        RF_RAILS_READY.store(true, Ordering::Release);
        let _ = crate::rf_silicon::init_rx_only_silicon();
        mask |= 1 << 12;
        return (mask, true);
    }

    RF_RAILS_READY.store(false, Ordering::Release);
    (mask, false)
}

/// `TCSR_BOOT_MISC_DETECT` (`0x0193_D100`): `1` = warm-reboot into PBL EDL (`05c6:9008`),
/// `0` = warm-reboot into stock boot (`2c7c:0700`).
#[cfg(not(feature = "edl"))]
const TCSR_BOOT_MISC_DETECT: usize = 0x0193_D100;

/// `APCS_WDT` (`0x0B01_7000`): KPSS/APCS watchdog (`svd/specs/a7/apcs_wdt.yaml`).
const APCS_WDT_BASE: usize = 0x0B01_7000;
const APCS_WDT_RESET: usize = APCS_WDT_BASE + 0x04;
const APCS_WDT_CTL: usize = APCS_WDT_BASE + 0x08;
const APCS_WDT_BITE_TIME: usize = APCS_WDT_BASE + 0x14;

/// Maximum DDR DSP load window (`0x8000_0000..0x8120_0000`, 18 MiB DSP DDR half).
const DSP_DDR_MAX_LEN: usize = 0x0120_0000;

/// Tracked volatile DSP load/boot state.
pub struct DspBootState {
    pub state: u32,
    pub entry_pa: u32,
    pub loaded_bytes: u32,
    #[allow(dead_code)]
    pub target_mem: u8,
}

impl DspBootState {
    pub const fn new() -> Self {
        Self {
            state: DSP_STATE_IDLE,
            entry_pa: 0,
            loaded_bytes: 0,
            target_mem: DSP_TARGET_OCIMEM,
        }
    }

    /// Build `REQ_DSP_STATUS` (`0x42`) response, promoting `BOOTING -> RUNNING`
    /// as soon as the Hexagon DSP increments `SdrSmemCtrl.dsp_heartbeat`.
    pub fn status(&mut self, dsp_heartbeat: u32) -> DspStatusResp {
        if self.state == DSP_STATE_BOOTING && dsp_heartbeat > 0 {
            self.state = DSP_STATE_RUNNING;
        }
        DspStatusResp {
            state: self.state,
            entry_pa: self.entry_pa,
            loaded_bytes: self.loaded_bytes,
            dsp_heartbeat,
        }
    }

    /// Handle `REQ_DSP_LOAD` (`0x40`): copy `data` (`<= 512` B) into target memory.
    pub fn load_chunk(&mut self, target_mem: u8, offset: usize, data: &[u8]) -> bool {
        if data.len() > DSP_LOAD_CHUNK_MAX {
            self.state = DSP_STATE_ERR;
            return false;
        }

        let (base, max_len) = match target_mem {
            DSP_TARGET_OCIMEM => (DSP_OCIMEM_BASE, DSP_OCIMEM_MAX_LEN),
            DSP_TARGET_DDR => (DSP_DDR_BASE, DSP_DDR_MAX_LEN),
            _ => {
                self.state = DSP_STATE_ERR;
                return false;
            }
        };

        let Some(end) = offset.checked_add(data.len()) else {
            self.state = DSP_STATE_ERR;
            return false;
        };
        if end > max_len {
            self.state = DSP_STATE_ERR;
            return false;
        }

        // Under stock XBL_SEC NS-SVC (`edl` without `edl-secure-world`), direct
        // OCIMEM/DDR DSP image writes are XPU-protected; reject cleanly instead
        // of triggering a Secure Monitor reset (`SCR.EA=1`).
        #[cfg(all(feature = "edl", not(feature = "edl-secure-world")))]
        {
            let _ = (base, max_len, end);
            self.state = DSP_STATE_ERR;
            return false;
        }

        #[cfg(not(all(feature = "edl", not(feature = "edl-secure-world"))))]
        {
            let dst = (base + offset) as *mut u8;
            #[cfg(feature = "edl-secure-world")]
            if try_read32(base + (offset & !3)).is_none() {
                self.state = DSP_STATE_ERR;
                return false;
            }
            // SAFETY: `base..base+max_len` is mapped uncached shareable OCIMEM (0x0862_0000)
            // or DDR (0x8000_0000) in `mmu.rs` (and OCIMEM stub in QEMU `mdm9205-a7`).
            for (i, &b) in data.iter().enumerate() {
                unsafe { ptr::write_volatile(dst.add(i), b) };
            }
            dsb();

            if offset == 0 {
                self.loaded_bytes = data.len() as u32;
            } else {
                self.loaded_bytes = self.loaded_bytes.max(end as u32);
            }
            self.target_mem = target_mem;
            self.state = DSP_STATE_LOADED;
            true
        }
    }

    /// Handle `REQ_DSP_BOOT` (`0x41`): validate `entry_pa` and optionally execute
    /// the real Secure-World QDSP6v67 hardware reset-release sequence.
    pub fn boot(&mut self, entry_pa: u32, flags: u32, dsp_heartbeat: u32) -> bool {
        let addr = entry_pa as usize;
        let in_ocimem =
            addr >= DSP_OCIMEM_BASE && addr < (DSP_OCIMEM_BASE + DSP_OCIMEM_MAX_LEN);
        let in_ddr = addr >= DSP_DDR_BASE && addr < (DSP_DDR_BASE + DSP_DDR_MAX_LEN);

        // QDSP6SS_RST_EVB = (entry_pa >> 4) & 0x0FFF_FFF0 requires 256-byte alignment [P].
        if (entry_pa & 0xFF) != 0 || (!in_ocimem && !in_ddr) {
            self.state = DSP_STATE_ERR;
            return false;
        }

        self.entry_pa = entry_pa;
        self.state = DSP_STATE_BOOTING;

        #[cfg(feature = "edl")]
        if (flags & DSP_BOOT_FLAG_RF_RAILS) != 0 {
            let (probe_mask, ready) = bringup_edl_rf_rails();
            crate::println!(
                "edl: PME9205/MSS probe_mask={:#06x} rf_ready={}",
                probe_mask,
                ready
            );
            // Publish hardware probe capability bitmask in `loaded_bytes` when called
            // standalone (`rf_rails=on`, no DSP binary uploaded yet) so host telemetry
            // sees exact NS-SVC peripheral availability cleanly without aborting USB.
            if (flags & DSP_BOOT_FLAG_HW_RESET) == 0 && self.loaded_bytes == 0 {
                self.loaded_bytes = probe_mask;
            }
            if !ready && (flags & DSP_BOOT_FLAG_HW_RESET) == 0 {
                self.state = DSP_STATE_ERR;
            }
        }

        if (flags & DSP_BOOT_FLAG_HW_RESET) != 0 {
            #[cfg(feature = "edl-secure-world")]
            {
                let mut q6 = Q6ssBootSeq::new(EdlMmioBus::new());
                if let Err(e) = q6.boot_q6(entry_pa) {
                    crate::println!("edl: QDSP6v67 boot err={:?}", e);
                    self.state = DSP_STATE_ERR;
                }
            }
            #[cfg(all(feature = "edl", not(feature = "edl-secure-world")))]
            {
                crate::println!("edl: QDSP6v67 HW boot requires Secure World (SCR.NS=0)");
                self.state = DSP_STATE_ERR;
            }
            #[cfg(all(not(feature = "sim"), not(feature = "edl")))]
            {
                // TZ already booted `qdsp6sw.mbn` before jumping to `apps.mbn`;
                // NEVER touch Secure-only QDSP6SS/GCC_MSS_RESTART from NS-SVC.
                // `apps.mbn` simply attaches to SMEM "SDRC"/"IQRN".
                crate::println!("apps: TZ owns qdsp6sw.mbn cold boot; attaching via SMEM");
            }
        }

        if dsp_heartbeat > 0 {
            self.state = DSP_STATE_RUNNING;
        }
        true
    }
}

/// Invoke Qualcomm TZ SCM `IO_WRITE` (`0x0200_0502`) to write Secure-owned
/// `TCSR_BOOT_MISC_DETECT` (`0x0193_D100`) from Non-Secure `apps.mbn`.
#[cfg(all(not(feature = "sim"), not(feature = "edl")))]
fn tz_scm_write_boot_misc(val: u32) {
    const SCM_IO_WRITE: u32 = 0x0200_0502;
    const SCM_INTERRUPTED: u32 = 1;
    for _ in 0..16u32 {
        let mut r0 = SCM_IO_WRITE;
        let mut r1 = 2u32;
        let mut r2 = TCSR_BOOT_MISC_DETECT as u32;
        let mut r3 = val;
        // SAFETY: ARMv7 TrustZone SMC fast call to QSEE (`tz.mbn`) IO_WRITE.
        // Save/restore r4-r6 on the stack because LLVM reserves r6 internally.
        unsafe {
            core::arch::asm!(
                ".arch_extension sec",
                "push {{r4, r5, r6, lr}}",
                "mov r4, #0",
                "mov r5, #0",
                "mov r6, #0",
                "smc #0",
                "pop {{r4, r5, r6, lr}}",
                inout("r0") r0,
                inout("r1") r1,
                inout("r2") r2,
                inout("r3") r3,
                lateout("r12") _,
            );
        }
        let _ = (r1, r2, r3);
        if r0 != SCM_INTERRUPTED {
            break;
        }
    }
    dsb();
}

/// Set or clear the PBL EDL warm-boot cookie (`TCSR_BOOT_MISC_DETECT` bit 0)
/// via TZ SCM `0x0200_0502`. Armed on entry to `main()` and cleared only after
/// USB `SET_CONFIGURATION(1)` succeeds so even an unexpected TZ External Abort
/// during early bring-up auto-recovers into PBL EDL (`05c6:9008`).
pub fn set_edl_cookie(enable: bool) {
    #[cfg(all(not(feature = "sim"), not(feature = "edl")))]
    tz_scm_write_boot_misc(if enable { 1 } else { 0 });
    #[cfg(any(feature = "sim", feature = "edl"))]
    let _ = enable;
}

/// Trigger a warm SoC reset back to stock (`to_edl == false`) or EDL (`to_edl == true`).
///
/// - In `apps.mbn` (`not(sim), not(edl)`): writes `TCSR_BOOT_MISC_DETECT` via
///   TZ SCM `0x0200_0502` (never direct Secure MMIO), then fires `APCS_WDT` +
///   `MPM2_MPM_PS_HOLD`.
/// - In `edl` (NS-SVC under XBL_SEC): skips `TCSR_BOOT_MISC_DETECT` and triggers
///   `APCS_WDT` + `MPM2_MPM_PS_HOLD`.
/// - In `sim` (QEMU): writes `TCSR_BOOT_MISC_DETECT` + `APCS_WDT` directly.
pub fn reboot_warm(to_edl: bool) {
    #[cfg(all(not(feature = "sim"), not(feature = "edl")))]
    {
        tz_scm_write_boot_misc(if to_edl { 1 } else { 0 });
    }
    #[cfg(feature = "sim")]
    {
        let mode_val: u32 = if to_edl { 1 } else { 0 };
        unsafe {
            ptr::write_volatile(TCSR_BOOT_MISC_DETECT as *mut u32, mode_val);
            dsb();
        }
    }
    #[cfg(feature = "edl")]
    {
        let _ = to_edl;
    }
    unsafe {
        ptr::write_volatile(APCS_WDT_CTL as *mut u32, 1);
        ptr::write_volatile(APCS_WDT_BITE_TIME as *mut u32, 1);
        ptr::write_volatile(APCS_WDT_RESET as *mut u32, 1);
        dsb();
        // Fallback: drop MPM2_MPM_PS_HOLD (0x004A_B000 = 0) for immediate PMIC warm reset.
        ptr::write_volatile(0x004A_B000 as *mut u32, 0);
        dsb();
        isb();
    }

    // On real hardware, park in WFI while WDT/PS_HOLD resets the SoC (~30 us).
    #[cfg(not(feature = "sim"))]
    loop {
        unsafe { core::arch::asm!("wfi", options(nomem, nostack)) };
    }
}
