# rpm — per-peripheral SVD pieces

| peripheral | base | size | conf | regs | fields | file |
|---|---|---|---|---|---|---|
| RPM_APU | 0x287000 | 0x300 | high | 0 | 0 | RPM_APU.svd |
| RPM_DEC | 0x80000 | 0x2000 | high | 14 | 3 | RPM_DEC.svd |
| RPM_GCC | 0x61800000 | 0x100000 | high | 3 | 0 | RPM_GCC.svd |
| RPM_MSG_RAM | 0x60060000 | 0x3000 | high | 0 | 0 | RPM_MSG_RAM.svd |
| RPM_NVIC | 0xE000E100 | 0xC00 | high | 11 | 0 | RPM_NVIC.svd |
| RPM_NVIC_STIR | 0xE000EF00 | 0x4 | high | 1 | 1 | RPM_NVIC_STIR.svd |
| RPM_PMIC_ARB | 0x62000000 | 0x2000000 | high | 9 | 0 | RPM_PMIC_ARB.svd |
| RPM_QTMR_AC | 0x82000 | 0x1000 | high | 3 | 0 | RPM_QTMR_AC.svd |
| RPM_QTMR_F0 | 0x83000 | 0x1000 | high | 2 | 1 | RPM_QTMR_F0.svd |
| RPM_QTMR_F1 | 0x84000 | 0x1000 | high | 3 | 1 | RPM_QTMR_F1.svd |
| RPM_SCB | 0xE000ED00 | 0x100 | high | 21 | 52 | RPM_SCB.svd |
| RPM_SCNSCB | 0xE000E000 | 0x10 | high | 2 | 4 | RPM_SCNSCB.svd |
| RPM_SYSTICK | 0xE000E010 | 0x10 | high | 4 | 9 | RPM_SYSTICK.svd |
| RPM_VMIDMT | 0x288000 | 0x1000 | high | 0 | 0 | RPM_VMIDMT.svd |
