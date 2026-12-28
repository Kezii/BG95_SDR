# BG95SDR EDL Cold RF, PMIC & QDSP6v67 Bring-Up Runbook

**Target:** Quectel BG95-M3 / Qualcomm MDM9205 + Companion PME9205 PMIC + Qualcomm SDR105 RFIC  
**Boot Mode:** Zero-Flash PBL EDL (`05c6:9008`) via Sahara → Cortex-A7 Secure SVC mode  
**Evidence Grading:**  
- `[P]` **Proven** directly from disassembled stock BG95-M3 ELF binaries (`blobs/boot/{rpm,sbl1_main,firehose,tz,qdsp6sw,apps}.elf`) or live BG95-M3 silicon dumps.  
- `[S]` **Strongly supported** by stock cross-module references, DAL BaseMaps, or SVD specs corroborated across binaries.  
- `[I]` **Inferred** from Qualcomm MDM9205/PME9205 architecture and register behavior (clearly flagged where live EDL verification is recommended).

---

## 1. Executive Summary: Zero-Flash Cold EDL Bring-Up Architecture

When `BG95SDR` boots directly from **PBL EDL (`05c6:9008`) via Sahara** without touching NAND flash:
1. **Cortex-A7 enters in Secure SVC mode** with unrestricted MMIO access to `PMIC_ARB` (`0x0200_0000`), `GCC` (`0x0180_0000`), `TCSR` (`0x0190_0000`), `BIMC` (`0x0040_0000`), and `QDSP6SS_PUB` (`0x0408_0000`) — TrustZone (`tz.elf`) and its XPU2/MPU1132 locks have **not** run `[P]`.
2. **SBL1 and RPM have NOT run**:
   - `PMIC_ARB_CHAN_TBL` (`0x0200_F800`) and `SPMI_GENI_CFG` (`0x0200_A000`) may be uninitialized on cold power-on EDL (SBL1's `SpmiCfg_Init` + `SpmiCfg_ConfigureChannels` normally programs them) `[P]`. A7 must probe `0x0200_F800` and initialize the 57-channel table if empty.
   - Companion **PME9205** RF rails (`SMPS2`, `LDO3`, `LDO6`, `LDO5`) and the SDR105 19.2 MHz clock buffer (`RF_CLK1` = `PID 0x54`, Ch 19) are **not** voted on by RPM; A7 enables them directly via `PMIC_ARB v2` (EE 0) `[P]`.
   - **LPDDR2 (`0x8000_0000`) is NOT usable** in either cold EDL or after `4B 65 01 00` warm reset without running BIMC/DDRPHY training/re-init (even `firehose.elf` bypasses `ddr_init` and runs 100% from on-chip SRAM) `[P]`.
   - **Hexagon QDSP6v67 (`MSS`)** can be cold-booted directly from Secure A7 using the exact 10-step `tz.elf` sequence (`GCC_MSS_RESTART` + `GCC_MSS_*_CBCR` + `QDSP6SS_*_CBCR` + `QDSP6SS_RST_EVB` + QDSP6v67 Hardware Boot FSM `0x0408_0400/404/408`) — and **`QDSP6SS_RST_EVB` accepts any 256-byte-aligned PA, including OCIMEM `0x0862_0000` (`RST_EVB = 0x0086_2000`)**, eliminating any need for DDR `[P]`.

---

## 2. SPMI `PMIC_ARB v2` (`PA 0x0200_0000`) Engine & Cold-EDL Init

### 2.1 Sub-Region Map (`apps.elf`, `rpm.elf`, `sbl1_main.elf`, `firehose.elf`) `[P]`

| Offset | Physical Addr | Size | Block | Role |
|---|---|---|---|---|
| `+0x000A000` | `0x0200_A000` | `0x0100` | `SPMI_GENI_CFG` | Serial engine config: `+0xA000` enable (bit 0), `+0xA018` (`0x17F`), `+0xA028` bus-halt status (bit 0 == 0 running), `+0xA02C` `ERRSTAT`, `+0xA048` |
| `+0x000A700` | `0x0200_A700` | `0x0200` | `SPMI_PIC_OWNER` | Per-channel owner EE table (`+0xA700 + 4*ch`; `0` = A7 EE0, `4` = RPM EE4) |
| `+0x000AB00` | `0x0200_AB00` | `0x0100` | `SPMI_PVC_CFG` | Priority Virtual Channel config (cleared to `0` by `SpmiCfg_Init`) |
| `+0x000AF04` | `0x0200_AF04` | `0x0004` | `SPMI_GENI_CTRL` | Bit 8 (`0x100`) set by `SpmiCfg_Init` (`sbl1_main.elf 0x08c3a7d0`) |
| `+0x000B000` | `0x0200_B000` | `0x0040` | `SPMI_CFG` | Protocol controller config/error (`live = 0x0000_0484`) |
| `+0x000F800` | `0x0200_F800` | `0x0200` | `PMIC_ARB_CHAN_TBL` | 128-entry channel lookup table (`(usid << 16) | (pid << 8)`), 57 active on BG95-M3 |
| `+0x0400000` | `0x0240_0000` | `0x800000` | `PMIC_ARB_CORE` | Owner/Write window: `0x0240_0000 + (ch << 15) + (ee << 12) + reg` |
| `+0x0C00000` | `0x02C0_0000` | `0x800000` | `PMIC_ARB_OBS` | Observer/Read window: `0x02C0_0000 + (ch << 15) + (ee << 12) + reg` |
| `+0x1800000` | `0x0380_0000` | `0x080000` | `SPMI_PIC_CH` | Per-channel IRQ control (`+0x00` `ACC_ENABLE`, `+0x04` `STATUS`, `+0x08` `CLEAR`) |
| `+0x1900000` | `0x0390_0000` | `0x010000` | `SPMI_PIC_OWNER_ACC` | Per-EE aggregated pending bitmap (`+ee*0x1000 + 4*(ch>>5)`) |

### 2.2 Per-Channel Command Frame (`CORE +0x400000` / `OBS +0xC00000`) `[P]`

Frame address for `(ch, ee)`:
- **Write (Owner) frame:** `0x0240_0000 + ((ch as usize) << 15) + ((ee as usize) << 12)`
- **Read (Observer) frame:** `0x02C0_0000 + ((ch as usize) << 15) + ((ee as usize) << 12)`

| Frame Offset | Register | Encoding / Semantics (`apps.elf 0x81540520`, `rpm.elf 0x00205e18`) |
|---|---|---|
| `+0x00` | `PMIC_ARB_CMD` | `(opcode << 27) \| (prio << 26) \| ((reg_addr as u32) << 4) \| ((len - 1) & 0x7)` — `opcode = 0` (`EXT_WRITEL`), `1` (`EXT_READL`), `len = 1..=8` |
| `+0x04` | `PMIC_ARB_CONFIG` | Channel priority / arbitration config |
| `+0x08` | `PMIC_ARB_STATUS` | `[0]` `DONE`, `[1]` `FAILURE` (err 5), `[2]` `DENIED` (err 6), `[3]` `DROPPED` (err 7). Poll `DONE == 1` before and after `CMD`. |
| `+0x10` | `PMIC_ARB_WDATA0` | Write payload bytes `0..3` (little-endian), written before `CMD` |
| `+0x14` | `PMIC_ARB_WDATA1` | Write payload bytes `4..7` (little-endian), for `len > 4` |
| `+0x18` | `PMIC_ARB_RDATA0` | Read reply bytes `0..3` (little-endian), valid after `OBS_STATUS.DONE == 1` |
| `+0x1C` | `PMIC_ARB_RDATA1` | Read reply bytes `4..7` (little-endian), for `len > 4` |

### 2.3 Is `PMIC_ARB_CHAN_TBL` (`0x0200_F800`) Programmed by PBL in EDL? `[P]`

Disassembly of `sbl1_main.elf` and `firehose.elf` proves the exact division of labor:
- **`sbl1_main.elf`** contains both **`SpmiCfg_Init` (`0x08c3a6e0`)** and **`SpmiCfg_ConfigureChannels` (`0x08c39f40`)**:
  1. `SpmiCfg_Init` checks `0x0200_A02C` bit 0 (`SPMI_GENI_ERRSTAT`/init flag). When clear (cold boot), it initializes the SPMI GENI core: clears `0x0200_A000` bit 0, configures timing/GENI, sets `0x0200_AF04 |= 0x100`, clears `0x0200_A048` bit 0, and writes `0x0200_A018 = (old & ~(1 << 9)) | 0x17F` (matching live silicon `k_spmi_geni_live[6] = 0x0000_017F`!).
  2. It clears `SPMI_PIC` (`0x0380_0000 + ch*0x1000 + 8 = 0xFF`, `+0 = 0`), `SPMI_PIC_OWNER` (`0x0200_A700 + ch*4 = 0`), and `SPMI_PVC` (`0x0200_AB00`).
  3. `SpmiCfg_ConfigureChannels` writes all 57 entries `(usid << 16) | (pid << 8)` into `PMIC_ARB_CHAN_TBL` (`0x0200_F800 + ch*4`) and programs per-channel EE ownership.
- **`firehose.elf`** calls `SpmiCfg_Init` (`0x08c46000`) and **`SpmiBus_ReadChannelMap` (`0x08c457b0`)**, which reads `0x0200_F800` into RAM `[P]`.
- **Cold EDL Requirement:** Because SBL1 has not run on cold EDL entry, `BG95SDR` **must**:
  1. Ensure GCC SPMI clocks are ungated: set `GCC_APCS_CLOCK_BRANCH_ENA_VOTE` (`0x0184_5004`) bit 3 (`gcc_spmi_pcnoc_ahb_clk`), and ensure `GCC_SPMI_SER_CBCR` (`0x0182_E01C`) & `GCC_SPMI_AHB_CBCR` (`0x0182_E03C`) have `CLK_ENABLE = 1` and `CLK_OFF == 0` `[P]`.
  2. Probe `PMIC_ARB_CHAN_TBL[55]` (`0x0200_F8DC`). If it does not already equal `0x0000_0100` (`SID 0, PID 0x01` REVID), program all 57 BG95-M3 entries into `0x0200_F800..0x0200_F8E0`, zero entries `57..127`, set `SPMI_PIC_OWNER[0..56] = 0` (EE 0 = Secure A7), and ensure `SPMI_GENI_CFG` (`0x0200_A018 |= 0x17F`, `0x0200_AF04 |= 0x100`, `0x0200_A000 |= 1`) is active `[P]`/`[I]`.
  3. Verify SPMI bus health by issuing a read-only 4-byte `EXT_READL` on **Ch 55 (`SID 0, PID 0x01` REVID) reg `0x02..0x05`** — must return `{0x00, 0x03, 0x51 ('Q'), 0x24 (PME9205)}` `[P]`.

### 2.4 Complete 57-Channel BG95-M3 SPMI Channel Table (`PA 0x0200_F800`) `[P]`

Measured verbatim across two independent live BG95-M3 silicon censuses (57/57 identical) and cross-verified against `rpm.elf`, `qdsp6sw.elf`, and `apps.elf`:

| Ch | Raw Word | SID | PID | Role / PME9205 Peripheral | Ch | Raw Word | SID | PID | Role / PME9205 Peripheral |
|---:|---|---:|---|---|---:|---|---:|---|---|
| 0 | `0x0000C000` | 0 | `0xC0` | PMIC GPIO1 (USB VBUS detect) `[P]` | 29 | `0x00010100` | 1 | `0x01` | SID 1 REVID `[I]` |
| 1 | `0x0001BF00` | 1 | `0xBF` | SID 1 Misc/Reg `[P]` | 30 | `0x00014400` | 1 | `0x44` | **LDO5** (ULT P-LDO 1.8V IO/USB/ANT1/PLL_SR2) `[P]` |
| 2 | `0x0001BE00` | 1 | `0xBE` | SID 1 Misc/Reg `[P]` | 31 | `0x00014300` | 1 | `0x43` | **LDO4** (ULT N-LDO `VDD_MX`) `[P]` |
| 3 | `0x0001BD00` | 1 | `0xBD` | SID 1 Misc/Reg `[P]` | 32 | `0x00005F00` | 0 | `0x5F` | XO / Misc Aux `[P]` |
| 4 | `0x0001BC00` | 1 | `0xBC` | SID 1 Misc/Reg `[P]` | 33 | `0x00005E00` | 0 | `0x5E` | XO / Misc Aux `[P]` |
| 5 | `0x00000800` | 0 | `0x08` | **PON** (Power-On / Reset / `PS_HOLD`) `[P]` | 34 | `0x00014000` | 1 | `0x40` | **LDO1** (ULT N-LDO `VDD_CX`) `[P]` |
| 6 | `0x00006200` | 0 | `0x62` | RTC Timer Aux `[I]` | 35 | `0x00005A00` | 0 | `0x5A` | **CLK10** (`PM_CLK_SLEEP`, `0x5A`) `[P]` |
| 7 | `0x00005B00` | 0 | `0x5B` | **CLK11** (`PM_CLK_DIV_1`, `0x5B`) `[P]` | 36 | `0x00005900` | 0 | `0x59` | **CLK9** (`PM_CLK_DIST`, `0x59`) `[P]` |
| 8 | `0x00002400` | 0 | `0x24` | TEMP_ALARM `[I]` | 37 | `0x00011700` | 1 | `0x17` | **SMPS2** (`ULT_BUCK_CTL4` 1.8–2.4V S2A / P-LDO parent / RF) `[P]` |
| 9 | `0x00003100` | 0 | `0x31` | VADC1_USR (ADC5) `[P]` | 38 | `0x00005100` | 0 | `0x51` | **CLK1** (`PM_CLK_BB_1`, `0x51`) `[P]` |
| 10 | `0x0000C200` | 0 | `0xC2` | PMIC GPIO3 `[P]` | 39 | `0x00011500` | 1 | `0x15` | SMPS1 Power Stage (`PS`) `[P]` |
| 11 | `0x0000C100` | 0 | `0xC1` | PMIC GPIO2 (`QADC`) `[P]` | 40 | `0x00011400` | 1 | `0x14` | **SMPS1** (`ULT_BUCK_CTL1` 1.2–1.4V S1A / N-LDO parent) `[P]` |
| 12 | `0x0000C300` | 0 | `0xC3` | PMIC GPIO4 `[P]` | 41 | `0x00003D00` | 0 | `0x3D` | ADC / BTM Aux `[I]` |
| 13 | `0x00007000` | 0 | `0x70` | PBS_CORE `[I]` | 42 | `0x00003C00` | 0 | `0x3C` | ADC_TM Aux `[I]` |
| 14 | `0x00006000` | 0 | `0x60` | RTC_RW `[P]` | 43 | `0x00003900` | 0 | `0x39` | ADC Aux `[I]` |
| 15 | `0x00006100` | 0 | `0x61` | RTC_ALARM `[P]` | 44 | `0x00003700` | 0 | `0x37` | ADC Aux `[I]` |
| 16 | `0x00000A00` | 0 | `0x0A` | PMIC Misc (`0x0A`) `[I]` | 45 | `0x00003600` | 0 | `0x36` | ADC Aux `[I]` |
| 17 | `0x00003200` | 0 | `0x32` | VADC2_MDM (ADC5) `[P]` | 46 | `0x00020800` | 2 | `0x08` | SID 2 Slave (`0x08`) `[P]` |
| 18 | `0x00000900` | 0 | `0x09` | PMIC Misc (`0x09`) `[I]` | 47 | `0x00007400` | 0 | `0x74` | PBS_CLIENT4 `[I]` |
| 19 | `0x00005400` | 0 | `0x54` | **CLK4 (`RF_CLK1`, 19.2 MHz to SDR105!)** `[P]` | 48 | `0x00002C00` | 0 | `0x2C` | MBG / VREF Trim `[I]` |
| 20 | `0x00003F00` | 0 | `0x3F` | ADC Aux `[I]` | 49 | `0x00007200` | 0 | `0x72` | PBS_CLIENT2 `[I]` |
| 21 | `0x00005000` | 0 | `0x50` | **CLK0 (`XO` / `slp_clk_src`, `0x50`)** `[P]` | 50 | `0x00007100` | 0 | `0x71` | PBS_CLIENT1 `[I]` |
| 22 | `0x00011600` | 1 | `0x16` | SMPS1 Freq/Aux `[P]` | 51 | `0x00014600` | 1 | `0x46` | **LDO7** (ULT P-LDO 1.8V UIM1) `[P]` |
| 23 | `0x00014200` | 1 | `0x42` | **LDO3** (ULT N-LDO **SDR105 VREG_RF_1P3** 1.23–1.30V!) `[P]` | 52 | `0x00014500` | 1 | `0x45` | **LDO6** (ULT P-LDO **SDR105 VREG_RF_1P8** 1.80V!) `[P]` |
| 24 | `0x00014100` | 1 | `0x41` | **LDO2** (ULT N-LDO 1.2V USB_HS1 PHY) `[P]` | 53 | `0x00000600` | 0 | `0x06` | SPMI Options `[I]` |
| 25 | `0x00007300` | 0 | `0x73` | PBS_CLIENT3 `[I]` | 54 | `0x00000500` | 0 | `0x05` | PMIC INT Ctrl `[I]` |
| 26 | `0x00011900` | 1 | `0x19` | SMPS2 Freq/Aux `[P]` | 55 | `0x00000100` | 0 | `0x01` | **REVID (`PME9205`: `00 03 51 24`)** `[P]` |
| 27 | `0x00011800` | 1 | `0x18` | SMPS2 Power Stage (`PS`) `[P]` | 56 | `0x00000400` | 0 | `0x04` | SPMI Bus Ctrl `[I]` |
| 28 | `0x00011000` | 1 | `0x10` | BUCK_CMN `[I]` | 57..127 | `0x00000000` | — | — | Unused `[P]` |

---

## 3. PME9205 Complete Power Rail & Clock Buffer Map `[P]`

Extracted directly from `qdsp6sw.elf` PMIC NPA PAM KVP tables (`0x8033_C058..0x8033_F510`), `apps.elf` PAM tables (`0x8164_A7EC..0x8164_AD90`), and `rpm.elf` rail/voltage/clock tables (`0x0029_2AE0..0x0029_2F80`, `0x0020_FC50..0x0021_1E60`).

### 3.1 Voltage Regulators (`USID 1`: `SMPS1..2`, `LDO1..7`)

PME9205 implements **exactly 2 ULT SMPS bucks** (`SMPS1..2`) and **7 ULT LDOs** (`LDO1..7`). Parent supply topology is proven directly from `rpm.elf 0x0029_2E80..0x0029_2ED0`: `SMPS1` feeds N-LDOs `LDO1..LDO4`; `SMPS2` feeds P-LDOs `LDO5..LDO7`.

| Rail | SID:PID | Ch | Type / Subtype | Parent | HW Range / Step (`rpm.elf`) | RPM Bounds | Proven PAM Clients & Exact Active Voltages | RF Bring-Up Role |
|---|---|---|---|---|---|---|---|---|
| **SMPS1** | `1:0x14` | 40 | `0x22` / `0x0D` (`ULT_BUCK_CTL1`) | VPH_PWR | 375–1562.5 mV / 12.5 mV | 1200–1400 mV | Feeds `LDO1..LDO4` (`rpm.elf 0x292e80`) | **Do NOT lower** (feeds CX/MX); keep ≥ 1.35 V |
| **SMPS2** | `1:0x17` | 37 | `0x22` / `0x10` (`ULT_BUCK_CTL4`) | VPH_PWR | 1550–3125 mV / 25.0 mV | 1800–2400 mV | `rf1_tech_init`, `rf1_tech_pc5`: **1.900 V** standby (`mode 1`), **2.400 V** active PWM (`mode 2`, `ssmd=2`, `freq=33`); feeds `LDO5..LDO7` | **Enable ≥ 1.900 V** (2.400 V for TX/PA/RF active) |
| **LDO1** | `1:0x40` | 34 | `0x21` / `0x13` (`ULT N-LDO`) | SMPS1 | 375–1537.5 mV / 12.5 mV | 496–1328 mV | `/pmic/client/rail_cx` (**VDD_CX**, corners `vlvl` 16..384) | **System core — read-only / do NOT disable** |
| **LDO2** | `1:0x41` | 24 | `0x21` / `0x13` (`ULT N-LDO`) | SMPS1 | 375–1537.5 mV / 12.5 mV | 1200–1232 mV | `/pmic/client/usb_hs1` (**1.200 V** USB HS PHY core) | Already active in EDL (USB active) |
| **LDO3** | `1:0x42` | 23 | `0x21` / `0x13` (`ULT N-LDO`) | SMPS1 | 375–1537.5 mV / 12.5 mV | 1232–1296 mV | `rf1_tech_lte`, `rf1_tech_gps`, `rf1_tech_1x`: **1.228 V** requested → **1.2375 V** (`vset=0x45`, NPM `lsmd=1` in mode 2) | **SDR105 VREG_RF_1P3 (REQUIRED for RF)** |
| **LDO4** | `1:0x43` | 31 | `0x21` / `0x13` (`ULT N-LDO`) | SMPS1 | 375–1537.5 mV / 12.5 mV | 496–1328 mV | `/pmic/client/rail_mx` (**VDD_MX**, corners `vlvl` 16..384) | **System memory — read-only / do NOT disable** |
| **LDO5** | `1:0x44` | 30 | `0x21` / `0x28` (`ULT P-LDO`) | SMPS2 | 1750–3337.5 mV / 12.5 mV | 1800–1800 mV | `usb_hs1`, `ant1` (20 mA), `pll_sr2` (50 mA), `qfprom`, `codec`: **1.800 V** (`vset=0x04`, NPM `lsmd=1`) | **1.8V IO / USB / ANT1 / PLL_SR2 (REQUIRED)** |
| **LDO6** | `1:0x45` | 52 | `0x21` / `0x28` (`ULT P-LDO`) | SMPS2 | 1750–3337.5 mV / 12.5 mV | 1800–1800 mV | `rf1_tech_lte`, `rf1_tech_gps`, `rf1_tech_1x`: **1.800 V** (`vset=0x04`, NPM `lsmd=1` in mode 2) | **SDR105 VREG_RF_1P8 (REQUIRED for RF)** |
| **LDO7** | `1:0x46` | 51 | `0x21` / `0x28` (`ULT P-LDO`) | SMPS2 | 1750–3337.5 mV / 12.5 mV | 1800–1800 mV | `uim1_activity`, `uim1_enable`: **1.800 V** (`vset=0x04`) | SIM/UIM1 only (leave off for SDR) |

### 3.2 Clock Buffers (`USID 0`, `PID 0x50..0x5D`) `[P]`

Proven from `rpm.elf 0x0029_2C80` (`base=0x5000`, `stride=0x0100`, `DRV_CTL1=+0x44`, `EN_CTL=+0x46`, `PD_CTL=+0x48`), `clk_common[0..13]` at `0x0029_2D14`, `pm_rpm_clk_buffer_apply` (`0x0021_1E16..0x0021_1E60`), and `qdsp6sw.elf 0x8033_F454..0x8033_F478`:

| `clka` Resource | SID:PID | Ch | `clk_common` (`pm_clk_type`) | Role | Proven PAM Client |
|---|---|---:|---|---|---|
| **`clk0`** | `0:0x50` | 21 | `0x01` (`PM_CLK_XO`) | Core XO / sleep clock source | `/pmic/client/slp_clk_src` (`swen=1`) |
| `clk1` | `0:0x51` | 38 | `0x05` (`PM_CLK_BB_1`) | Baseband 19.2 MHz clock buffer 1 | SoC active CXO (on at boot) |
| **`clk4`** | **`0:0x54`** | **19** | **`0x02` (`PM_CLK_RF_1`)** | **19.2 MHz `RF_CLK1` to SDR105 RFIC!** | **`rf1_tech_lte`, `rf1_tech_gps`, `rf1_tech_1x` (`mode 2: swen=1`)** |
| `clk9` | `0:0x59` | 36 | `0x0B` (`PM_CLK_DIST`) | Clock distribution buffer (`0x59`) | RPM internal (`rpm.elf 0x21210a`) |
| `clk10` | `0:0x5A` | 35 | `0x00` (`PM_CLK_SLEEP`) | 32.768 kHz sleep clock buffer | Always-on sleep domain |
| `clk11` | `0:0x5B` | 7 | `0x08` (`PM_CLK_DIV_1`) | Divided clock output 1 | Auxiliary |

### 3.3 Exact Register Programming & `VREG_OK` / `CLK_OK` Sequence (`rpm.elf`) `[P]`

Register offsets proven in `rpm.elf 0x0029_2C80..0x0029_2CE0` and `0x0020_FD74..0x0021_194E`:

| Reg Offset | Name | Bitfields & Programming Rule |
|---|---|---|
| `+0x04` | `PERPH_TYPE` | `0x22` = `ULT_BUCK`, `0x21` = `ULT_LDO`, `0x06` = `CLK` |
| `+0x05` | `PERPH_SUBTYPE` | `0x0D` = `ULT_BUCK_CTL1`, `0x10` = `ULT_BUCK_CTL4`, `0x13` = `ULT_N_LDO`, `0x28` = `ULT_P_LDO` |
| `+0x08` | `STATUS` | Bit 7 (`0x80`): `VREG_OK` (regulators) / `CLK_OK` (clocks). Poll up to 160 × 25 µs = 4 ms (`rpm.elf 0x21155a..0x211568`). |
| `+0x40` | `VOLTAGE_CTL1` | ULT range select: write `0x00` for Range 0 (`SMPS1/2`, `LDO1..7`). |
| `+0x41` | `VOLTAGE_CTL2` | 8-bit `VSET` step code (`rpm.elf 0x2116b0`): `vset = ceil((uV - range_min_uV) / step_uV)`. |
| `+0x45` | `MODE_CTL` | Regulator mode (`rpm.elf 0x2111ae`): `0x80` = NPM (Normal Power Mode, active RF), `0x00` = LPM; ULT SMPS PWM/Auto. |
| `+0x46` | `EN_CTL` | Bit 7 (`0x80`) = `SW_EN` (`rpm.elf 0x21126a`, `0x20fdbe`); for clocks, bit 0 (`0x01`) = `PIN_CTRL_EN` (`0x20fd36`). |

**Safe Cold-EDL RF Power-Up Order (Parent-Before-Child):**
1. Probe `REVID` (`Ch 55`, `0:0x01` regs `0x02..0x05`) == `{0x00, 0x03, 0x51, 0x24}`.
2. Read-only check `SMPS1` (`Ch 40`), `LDO1` (`VDD_CX`), `LDO4` (`VDD_MX`) — verify `STATUS.VREG_OK == 1` (do **not** reprogram CX/MX).
3. Ensure **`SMPS2`** (`Ch 37`, `1:0x17`): set `VOLTAGE_CTL1 = 0x00`, `VOLTAGE_CTL2 = 0x0E` (1.900 V RX/standby) or `0x22` (2.400 V full RF active), `EN_CTL |= 0x80`, poll `STATUS & 0x80` (`VREG_OK`).
4. Ensure **`LDO5`** (`Ch 30`, `1:0x44`, 1.800 V IO/ANT1/PLL_SR2): `VOLTAGE_CTL1 = 0x00`, `VOLTAGE_CTL2 = 0x04` (1.800 V), `MODE_CTL |= 0x80` (NPM), `EN_CTL |= 0x80`, poll `VREG_OK`.
5. Enable **`LDO3`** (`Ch 23`, `1:0x42`, **SDR105 VREG_RF_1P3**): `VOLTAGE_CTL1 = 0x00`, `VOLTAGE_CTL2 = 0x45` (1.2375 V; satisfies PAM `1.228 V` & RPM `[1.232, 1.296] V`), `MODE_CTL |= 0x80` (NPM), `EN_CTL |= 0x80`, poll `VREG_OK`.
6. Enable **`LDO6`** (`Ch 52`, `1:0x45`, **SDR105 VREG_RF_1P8**): `VOLTAGE_CTL1 = 0x00`, `VOLTAGE_CTL2 = 0x04` (1.800 V), `MODE_CTL |= 0x80` (NPM), `EN_CTL |= 0x80`, poll `VREG_OK`.
7. Enable **`CLK0`** (`Ch 21`, `0:0x50`) and **`CLK4` (`RF_CLK1`, 19.2 MHz to SDR105)** (`Ch 19`, `0:0x54`): `EN_CTL |= 0x80`, poll `STATUS & 0x80` (`CLK_OK`).

---

## 4. Exact `QDSP6v67` Hexagon DSP Cold-Boot Sequence from Secure A7 `[P]`

Recovered verbatim from Thumb-2 and ARM disassembly of `blobs/boot/tz.elf`:
- Entry wrapper: **`0x81ed6414`** (`mss_pil_bring_up(entry_pa)`)
- Pre-reset / clock ungating: **`0x81ef8306`** (and ARM twin **`0x81ef736c`**)
- Hardware Boot FSM release: **`0x81ef83f8`** (and ARM twin **`0x81ef7464`**)
- Clean shutdown / halt / restart: **`0x81ef8454`**
- Microsecond timer delay: **`0x81ef78a4`** (19.2 MHz `APCS_QTMR` at `0x0B02_4000`: `ticks = us * 19200 / 1000`)

### 4.1 Key Architectural Discovery: QDSP6v67 Hardware Boot FSM

Unlike older QDSP6v5 SoCs (MSM8909/MSM8916) where software manually toggles `QDSP6SS_PWR_CTL` (`+0x18`: BHS, LDO bypass, `CLAMP_IO`, `CLAMP_QMC_MEM`, `L2DATA_SLP_NRET`) and `QDSP6SS_RESET` (`+0x14`), **MDM9205 (`QDSP6v67`) integrates a dedicated Hardware Boot FSM at `QDSP6SS_PUB + 0x400/+0x404/+0x408`** (`tz.elf 0x81ef8418..0x81ef8452`) `[P]`. TrustZone never writes `+0x14` or `+0x18` during cold bring-up; writing `1` to `BOOT_CORE_START` (`+0x400`) and `BOOT_CMD` (`+0x404`) sequences power clamps, memory arrays, BHS/LDO, and core reset release autonomously in hardware, setting `BOOT_STATUS` (`+0x408`) bit 0 when the Hexagon core is running!

### 4.2 Exact Step-by-Step Cold-Boot Register Sequence (`tz.elf`) `[P]`

| Step | Register | Physical Addr | Exact Operation (`tz.elf` Proven) | Poll / Delay |
|---:|---|---|---|---|
| 1 | `GCC_MSS_RESTART` | `0x0183_E000` | `write32(0x0183_E000, 0)` + `dsb sy` (`0x81ef831c..0x81ef8334`) | `delay_us(200)` |
| 2 | `GCC_MSS_CFG_AHB_CBCR` | `0x0184_9000` | `write32(addr, (read32(addr) & 0xF000_8000) \| 1)` + `dsb sy` (`0x81ef8338..0x81ef8362`) | Poll bit 31 (`CLK_OFF`) == `0` (50 × 1 µs) |
| 3 | `GCC_MSS_Q6_BIMC_AXI_CBCR` | `0x0184_9004` | `write32(addr, (read32(addr) & 0x8000_0002) \| 1)` + `dsb sy` (`0x81ef8364..0x81ef8394`) | Poll bit 31 (`CLK_OFF`) == `0` (50 × 1 µs) |
| 4 | `QDSP6SS_SLEEP_CBCR` | `0x0408_003C` | `write32(addr, (read32(addr) & 0x8000_0000) \| 1)` + `dsb sy` (`0x81ef8396..0x81ef83bc`) | Poll bit 31 (`CLK_OFF`) == `0` (50 × 1 µs) |
| 5 | `QDSP6SS_XO_CBCR` | `0x0408_0038` | `write32(addr, (read32(addr) & 0x8000_0000) \| 1)` + `dsb sy` (`0x81ef83c2..0x81ef83ea`) | Poll bit 31 (`CLK_OFF`) == `0` (50 × 1 µs) |
| 6 | `QDSP6SS_CORE_CBCR` | `0x0408_0020` | `write32(addr, (read32(addr) & 0x8000_0000) \| 1)` (`0x81ef83ec..0x81ef83f6`) | — |
| 7 | `QDSP6SS_RST_EVB` | `0x0408_0010` | Dummy `read32(addr)`; `write32(addr, (entry_pa >> 4) & 0x0FFF_FFF0)` + `dsb sy` (`0x81ed6424..0x81ed643e`) | `entry_pa` MUST be **256-byte aligned** (`entry_pa & 0xFF == 0`) |
| 8 | `QDSP6SS_BOOT_CORE_START` | `0x0408_0400` | Dummy `read32(addr)`; `write32(0x0408_0400, 1)` (`0x81ef8418..0x81ef8424`) | — |
| 9 | `QDSP6SS_BOOT_CMD` | `0x0408_0404` | `write32(0x0408_0404, 1)` (`0x81ef8426`) | Triggers HW Boot FSM |
| 10 | `QDSP6SS_BOOT_STATUS` | `0x0408_0408` | Poll `(read32(0x0408_0408) & 1) == 1` (`0x81ef8428..0x81ef8450`) | Up to 200,000 × 5 µs (1.0 s), then `delay_us(5)` |

> **Optional DSP-Side PLL Ramp (executed by Hexagon after release, `qdsp6sw.elf 0x80001190..0x80001560`) `[P]`:**  
> Hexagon starts on 19.2 MHz XO and then configures `QDSP6SS_PLL` (`0x0408_0200..0x0408_0220`): `L_VAL = 0x19` (480 MHz), `ALPHA = 0`, `CONFIG_CTL` bits 21 & 0, vendor cal words `+0x214=0x001C_0004`, `+0x218=0x4001_055B`, `+0x21C=0`, `+0x220=0x0040_0006`, asserts `RESET_N | BYPASSNL`, polls `PLL_MODE` (`+0x200`) bit 31 (`LOCK_DET`), writes `QDSP6SS_CORE_CFG_RCGR` (`+0x2C`) = `(old & ~0x71F) | 0x101`, and strobes `QDSP6SS_CORE_CMD_RCGR` (`+0x28`) bit 0 (`UPDATE`).

### 4.3 `QDSP6SS_RST_EVB` Alignment & OCIMEM Bootability `[P]`

From `tz.elf 0x81ed642e..0x81ed643a`:
```asm
movw  r1, #0xfff0
movt  r1, #0x0fff             ; r1 = 0x0FFF_FFF0
and.w r1, r1, r5, lsr #4      ; r1 = (entry_pa >> 4) & 0x0FFF_FFF0
str   r1, [r0, #0]            ; QDSP6SS_RST_EVB (0x0408_0010)
```
- **Exact encoding:** `RST_EVB = (entry_pa >> 4) & 0x0FFF_FFF0`.
- **Alignment:** Because bits `[3:0]` of `RST_EVB` are masked to zero after shifting right by 4, `entry_pa` MUST be **256-byte aligned** (`entry_pa & 0xFF == 0`).
- **Valid Boot Regions:**
  - **OCIMEM (`0x0862_0000`)** → `RST_EVB = 0x0086_2000` (fits cleanly in `0x0FFF_FFF0`; **zero DDR required!**) `[P]`/`[I]`.
  - **DDR (`0x8000_0000`)** → `RST_EVB = 0x0800_0000` (stock `qdsp6sw.elf` entry) `[P]`.

### 4.4 Clean QDSP6 Shutdown / Re-Reset Sequence (`tz.elf 0x81ef8454`) `[P]`

Before re-loading a DSP payload or cleanly halting Hexagon:
1. Ensure `GCC_MSS_CFG_AHB_CBCR` (`0x0184_9000`) is enabled (`(old & 0xF000_8000) | 1`, poll bit 31 == `0`).
2. Assert `TCSR_MSSQ6_HALTREQ` (`0x0194_F000 = 1`); poll `TCSR_MSSQ6_HALTACK` (`0x0194_F004` bit 0 == `1`, up to 200,000 × 5 µs).
3. Assert `TCSR_MSS_NC_HALTREQ` (`0x0195_1000 = 1`); poll `TCSR_MSS_NC_HALTACK` (`0x0195_1004` bit 0 == `1`, up to 200,000 × 5 µs).
4. Assert `GCC_MSS_RESTART` (`0x0183_E000 = 1`); `delay_us(200)`.
5. Clear `TCSR_MSSQ6_HALTREQ = 0` and `TCSR_MSS_NC_HALTREQ = 0`; `delay_us(5)`.
6. Release `GCC_MSS_RESTART` (`0x0183_E000 = 0`); `delay_us(200)`.

---

## 5. DDR (`0x8000_0000`) Availability: Cold EDL vs `4B 65 01 00` Warm Reset

### 5.1 Does `prog_firehose_nand_mdm9x05.elf` (`firehose.elf`) Initialize DDR? `[P]`

**No!** Direct disassembly of `blobs/boot/firehose.elf` proves:
- `firehose.elf` shares the XBL/SBL1 object files (so it contains the BIMC/DDR driver code, `sbl1_ddr_set_params` at `0x08c2_07c0`, `Pre_DDR_clock_init`, and `sbl1_config_table` at `0x08c6_3b98`).
- However, at `0x08c2_027c..0x08c2_02d0` inside `sbl1_main_ctl` (`0x08c2_00dc`), `firehose.elf` checks `[0x08c1_b2c0] == 1` (`DEVICE_PROGRAMMER` mode), runs **only** `sbl1_hw_init` (`0x08c2_0530` — PMIC/SPMI init, `MPM2_G_CTRL_CNTR = 1`, clocks/USB), and **explicitly branches around `sbl1_config_table` (`0x08c4_2844`)** directly into `deviceprogrammer_entry` (`0x08c2_1220 -> 0x08c2_3d04 -> 0x08c2_3ba8`) `[P]`.
- Consequently, `firehose.elf` runs **100% in on-chip SRAM**: Boot-IMEM (`0x08C1_6000..0x08C7_D400`), OCIMEM (`0x0860_0000..0x0861_AC30`), and RPM Code RAM (`0x0020_0000..0x0022_3658`).
- By contrast, `sbl1_main.elf`'s full `ddr_init` touches >410 BIMC/DDRPHY registers across `0x0040_0000..0x0049_FFFF` (SCMO, DPE, SHKE, CA/DQ training, ZQ cal, `BIMC_PLL` clock-plan switching, CDT parsing) `[P]` — far too large and fragile to reimplement for an SDR firmware when on-chip SRAM suffices.

### 5.2 DDR State After `4B 65 01 00` Warm Reset vs Cold EDL `[P]`/`[S]`/`[I]`

| Scenario | `TCSR_BOOT_MISC_DETECT` (`0x0193_D100`) | LPDDR2 / BIMC (`0x8000_0000`) State on PBL EDL Entry | Verdict for `BG95SDR` |
|---|---|---|---|
| **Cold EDL** (power-on / hard reset / testpoint) | `0x0000_0000` `[S]` | **OFF / Untrained** — BIMC/DDRPHY uninitialized by PBL; accessing `0x8000_0000` faults or hangs the AXI bus `[P]`. | **Must NOT access DDR.** Run in Boot-IMEM + OCIMEM. |
| **Warm Reset EDL** (`4B 65 01 00` DIAG cmd) | Bits `[3:0] = 0x1` (`EDL` cookie); bits `[5:4]` handshake (`apps.elf 0x8134_d5e4`, `sbl1_main.elf 0x08c2_3c5c..0x08c2_3cac`) `[P]` | **Not directly accessible without BIMC re-init** — Even when LPDDR2 contents survive in Self-Refresh behind `MPM2_DDR_PHY_FREEZEIO_EBI1` (`0x004A_B004`, `sbl1_main.elf 0x8130_144c`), the SoC warm reset resets BIMC/GCC/DDRPHY controllers; SBL1 must re-init BIMC, unfreeze EBI1 I/O, and exit Self-Refresh before AXI masters can touch `0x8000_0000` `[S]`/`[I]`. | **Do NOT rely on DDR in EDL.** Stay 100% in on-chip SRAM. |

### 5.3 Recommended Zero-DDR On-Chip SRAM Layout for `BG95SDR` EDL

| SRAM Region | Physical Address | Usable Size | Proposed `BG95SDR` Assignment |
|---|---|---|---|
| **Boot-IMEM** | `0x08C1_6000..0x08C7_FFFF` | ~424 KiB | Cortex-A7 EDL firmware (Sahara-loaded), USB DWC3 buffers, A7 stack `[P]` |
| **OCIMEM (Low)** | `0x0860_0000..0x0861_FFFF` | 128 KiB | Shared A7↔DSP `IQRN` ring buffer (e.g. 64 KiB data + 4 KiB header) `[I]` |
| **OCIMEM (High)** | `0x0862_0000..0x0863_FFFF` | 128 KiB | Bare-metal Hexagon QDSP6v67 SDR payload (`QDSP6SS_RST_EVB = 0x0086_2000`) `[P]`/`[I]` |
| **Q6 L2 / TCM** | `0x0440_0000..0x0447_FFFF` | 512 KiB | Hexagon DSP fast scratch / RXFE DMA ring (verify TCM window on silicon) `[I]` |

---

## 6. Rust Driver Cross-Reference

The companion `no_std`, zero-allocation, zero-`unsafe` driver [`pmic_rf_rails.rs`](../rf/src/pmic_rf_rails.rs) implements:
- `PmicArbV2`: SPMI v2 `EXT_READL` / `EXT_WRITEL`, `STATUS` polling & error decoding, 57-channel `BG95_SPMI_CHAN_TBL` probe & cold-EDL initialization (`ensure_channel_table`).
- `Pme9205Rail` & `Pme9205Clk`: Complete extracted PME9205 `SMPS1..2`, `LDO1..7`, and `CLK0..11` table, exact ULT voltage encoding (`encode_voltage_step`), read-only `probe_pme9205_revid()` & `probe_rail()`, and explicit guarded `enable_rf_rails()`.
- `Q6ssBootSeq`: Exact 10-step `tz.elf` cold-boot sequence (`boot_q6`), `encode_rst_evb`, and clean shutdown (`shutdown_q6`).
