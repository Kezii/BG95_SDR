//! APCS Watchdog (`APCS_WDT`), PBL EDL boot cookie (`TCSR_BOOT_MISC_DETECT`),
//! and `MPM2_MPM_PS_HOLD` warm-reset driver, built on [`bg95_pac::a7`].
//!
//! Uses typed PAC register blocks:
//! - [`bg95_pac::a7::ApcsWdt`] (`0x0B01_7000`)
//! - [`bg95_pac::a7::Tcsr`] (`0x0190_0000`, `TCSR_BOOT_MISC_DETECT` `+0x3D100`)
//! - [`bg95_pac::a7::Mpm2`] (`0x004A_0000`, `PS_HOLD` `+0xB000`)

use aarch32_cpu::asm::{dsb, isb};
use bg95_pac::a7::{ApcsWdt, Mpm2, Tcsr};

/// Invoke Qualcomm TZ SCM `IO_WRITE` (`0x0200_0502`) to write Secure-owned
/// `TCSR_BOOT_MISC_DETECT` (`0x0193_D100`) from Non-Secure `apps.mbn`.
pub fn set_boot_misc_scm(val: u32) {
    const SCM_IO_WRITE: u32 = 0x0200_0502;
    const SCM_INTERRUPTED: u32 = 1;
    let reg_pa = unsafe { (*Tcsr::PTR).tcsr_boot_misc_detect().as_ptr() as u32 };
    for _ in 0..16u32 {
        let mut r0 = SCM_IO_WRITE;
        let mut r1 = 2u32;
        let mut r2 = reg_pa;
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

/// Write `TCSR_BOOT_MISC_DETECT` directly (valid in QEMU sim or Secure World;
/// from NS `apps.mbn` use [`set_boot_misc_scm`] instead).
pub fn set_boot_misc_direct(val: u32) {
    // SAFETY: caller ensures TCSR is writable in current security state.
    unsafe {
        (*Tcsr::PTR).tcsr_boot_misc_detect().write(|w| w.bits(val));
    }
    dsb();
}

/// Trigger an immediate SoC warm reset via `APCS_WDT` bite + `MPM2_PS_HOLD`
/// drop fallback.
pub fn trigger_warm_reset() {
    // SAFETY: APCS_WDT and MPM2 are identity-mapped Device memory on A7.
    unsafe {
        let wdt = &*ApcsWdt::PTR;
        wdt.apcs_wdog_ctl().write(|w| w.enable().set_bit());
        wdt.apcs_wdog_bite_time().write(|w| w.bits(1));
        wdt.apcs_wdog_reset().write(|w| w.reset().set_bit());
        dsb();
        // Fallback: drop MPM2_MPM_PS_HOLD (`0x004A_B000` = 0) for immediate PMIC warm reset.
        (*Mpm2::PTR).ps_hold().write(|w| w.pshold().clear_bit());
        dsb();
        isb();
    }
}
