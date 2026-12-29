//! Cortex-A7 (`apps`) peripheral drivers built on [`bg95_pac::a7`].
//!
//! * [`gpio`] — Embassy-style `Input`/`Output`/`Flex` implementing `embedded-hal` 1.0 traits.
//! * [`tlmm`] — Low-level pin mux & GPIO (`0x0100_0000`, 157 pins).
//! * [`mmu`] — ARMv7-A short-descriptor MMU, cache maintenance, and CP15 timer/ID helpers.
//! * [`gic`] — GIC-400 (`APCS_QGIC2`) distributor + CPU interface (`0x0B00_0000`).
//! * [`timer`] — ARMv7-A architectural generic timer (`embassy-time` driver).
//! * [`gcc`] — Global Clock Controller (`0x0180_0000`).
//! * [`pmic`] — SPMI arbiter (`PMIC_ARB`, `0x0200_0000`).
//! * [`bimc_mpu`] — BIMC / PCNOC MPU1132 (`0x0003_1000`).
//! * [`qdsp6ss`] — QDSP6SS PUB/CSR raw accessors (`0x0408_0000` / `0x0410_0000`).
//! * [`glink_rpm`] — Non-Secure GLINK-RPM client over `RPM_MSG_RAM` (`0x0006_0000`).
//! * [`qpic_nand`] — QPIC EBI2ND PIO SPI-NAND driver with 4-bit BCH ECC (`0x0798_0000`).
//! * [`usb_clocks`] — Real-silicon USB HS clocks, TLMM GPIO 29, QUSB2PHY, and QSCRATCH bring-up.
//! * [`wdt`] — `APCS_WDT`, `TCSR_BOOT_MISC_DETECT` (direct & TZ SCM), and `MPM2_PS_HOLD`.

pub mod bimc_mpu;
pub mod gcc;
pub mod gic;
pub mod glink_rpm;
pub mod gpio;
pub mod mmu;
pub mod pmic;
pub mod qdsp6ss;
pub mod qpic_nand;
pub mod timer;
pub mod tlmm;
pub mod usb_clocks;
pub mod wdt;
