# Quectel BG95-M3 (MDM9205 / HWID `0x21B`) Silicon MIPI RFFE & SDR105/IOTFE/FEM Register Map

> **Provenance Legend**
> - **`[P]` Proven**: Directly observed in live stock `qdsp6sw.elf` (`BG95M3LAR02A04_01.003.01.003`) execution over CCS Task Queues (`TQ0`/`TQ4`) during boot + `AT+CFUN=1` (`ONLINE`) + `AT+COPS=?` AND/OR byte-verified in `d0_seed.bin` / `d4_clade.elf` / `CT10_CCS.15.00.06`.
> - **`[S]` Static**: Extracted directly from uncompressed Hexagon disassembly of `blobs/boot/d4_clade.elf` (`0xD4000000..0xD4540000`) and static `.rodata` tables in `assets/generated/d0_seed.bin` (`0xD0000000..0xD0400000`), without a live on-wire trace of that specific branch.
> - **`[I]` Inferred**: Functional interpretation of a bitfield/register role inferred from surrounding sequences, standard MIPI RFFE v1.1/v2.0 semantics, or frequency/gain ratios where Qualcomm's internal ASIC register header is not present.

---

## 1. Executive Summary: Silicon vs. Legacy Simulator Constants

Earlier simulator scaffolding (`bg95-sdr-fw/rf/src/sdr105.rs`, `sim/dsp/qemu/dev/mdm9205_rf_subsys.h`) used synthetic placeholder USIDs (`0x0C` for SDR105, `0x0F` for FEM) and synthetic 8-bit registers (`0x10` PLL, `0x20` LNA, `0x21` TX gain, `0x22` chain enable).

Reverse-engineering of stock `BG95M3LAR02A04_01.003.01.003` (`blobs/boot/d4_clade.elf`, `assets/generated/d0_seed.bin`, `CT10_CCS.15.00.06`) combined with a full live 6-TQ capture of `AT+CFUN=1` + `AT+COPS=?` (`88` CCS tasks, `350+` MIPI RFFE transactions, `rfc_initialized = 1`, `panic = 0`) proves the **real Quectel BG95-M3 silicon RF architecture** (`HWID 0x21B` = `rfc_sdr105_riot_cls3_9x05_cmn_ag`):

1. **Bus 0 (`PA 0x0431FD14`)**: **Qualcomm SDR105 RFIC** at **`USID 0x09`** (`MAN_ID = 0x0217`, `PRD_ID = 0xC6`, `PRD_REV = 0x80000001`). Uses **MIPI RFFE Mode 2 EXT** (8-bit addresses `0x44..0x56` for sleep/wake/XO) and **Mode 2 EXT_LONG** (16-bit addresses `0x4000..0xFFFF`, 32-bit/4-byte payloads for internal registers AND an on-chip hardware script sequencer RAM at `0x4500..0x5FFF`, triggered via `0x6030..0x604C`) `[P]`.
2. **Bus 1 (`PA 0x0431FD30`)**:
   - **Qualcomm SDR105 IOTFE (QFE/PA/ASM)** at **`USID 0x0A`** (`MAN_ID = 0x0217`, `PRD_ID = 0xC7`, `PRD_REV = 0x01`): serves as **LTE Power Amplifier** (`rfdevice_pa_sdr105_iotfe_data_ag`, 39 ports `0..38`, 2 PA ranges) **and** **RX/Band Antenna Switch Module** (`rfdevice_asm_sdr105_iotfe_data_ag`, 11 ports `0..10`) `[P]`.
   - **Qorvo QM52042 FEM (2G PA + Multi-Band ASM)** at **`USID 0x0E`** (`MAN_ID = 0x0338` primary / `0x03F3` second-source, `PRD_ID = 0x96`, `PRD_REV = 0x00`): serves as **Antenna Switch** for all 20 LTE bands + 4 GSM bands (`reg 0x02 = 0x05` for LTE RX/TX & GSM RX; `0x09` for GSM850/900 TX; `0x0B` for DCS1800/PCS1900 TX) **and** **Quad-Band GSM Power Amplifier** (`rfdevice_pa_qorvo_qm52042_data_ag`) `[P]`.
3. **GRFC / RF GPIO Switch Pins**: Two modem RF control signals (`RFC signal index 18` → `MSM_SIG 1`, `RFC signal index 19` → `MSM_SIG 9`) select the external diplexer/filter bank `(0,0) / (0,1) / (1,0) / (1,1)` across all 20 LTE and 4 GSM bands, while `RFC signal index 25` (`MSM_SIG 11`) enables the GNSS LNA `[S]`.

---

## 2. Complete BG95-M3 (`HWID 0x21B`) MIPI RFFE Bus Topology `[P]`

Extracted from `rfc_sdr105_riot_cls3_9x05_cmn_ag::phy_devices_cfg_get()` (`d4_clade.elf @ 0xD4036C34` → `d0_seed.bin @ 0xD00D6680`, stride `0x40` = 64 bytes) and `logical_devices_cfg_get()` (`0xD4036CA4` → `0xD00D6610`), verified live in CCS TQ4 tasks `#8..#30` `[P]`:

### 2.1 Physical MIPI RFFE Slave Inventory (`d0_seed.bin @ 0xD00D6680`)

| Phy Idx | Device | Driver Class(es) | RFFE Bus | Assigned USID | `MAN_ID` | `PRD_ID` | `PRD_REV` | Reg `0x1D` (`PRD_ID`) | Reg `0x1E` (`MAN[7:0]`) | Reg `0x1F` (`MAN[11:8]\|USID`) | Status |
|---:|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `0` | **Qualcomm SDR105 RFIC** | `sdr105_physical_device`, `sdr105_{common,lte_rx,lte_tx,gsm_rx,gsm_tx,gnss}_class` | **0** | **`0x09`** | `0x0217` | `0xC6` | `0x80000001` | `0xC6` | `0x17` | `0x29` | `[P]` |
| `1` | **Qualcomm IOTFE (QFE/PA/ASM)** | `rfdevice_pa_sdr105_iotfe_data_ag`, `rfdevice_asm_sdr105_iotfe_data_ag` | **1** | **`0x0A`** | `0x0217` | `0xC7` | `0x00000001` | `0xC7` | `0x17` | `0x2A` | `[P]` |
| `2` | **Qorvo QM52042 FEM (Primary)** | `rfdevice_pa_qorvo_qm52042_data_ag` + ASM variant `r2=0x1F` (`r3=0x0D`) | **1** | **`0x0E`** | `0x0338` | `0x96` | `0x00000000` | `0x96` | `0x38` | `0x3E` | `[P]` |
| `2` (alt 1) | **Second-Source FEM (Alt)** | Second-source pin/register-compatible FEM (`r2=0x20`, `r3=0x0E`) | **1** | **`0x0E`** | `0x03F3` | `0x96` | `0x00000000` | `0x96` | `0xF3` | `0x3E` | `[P]` |

> **Bus 2 (`PA 0x0431FD4C`)**: Unused on HWID `0x21B` (no physical slaves configured in `0xD00D6680`; TQ5 bus-2 tasks `#7/#8` are empty timing/NOP sync slots) `[P]`.

### 2.2 Logical Device Binding (`d0_seed.bin @ 0xD00D6610`)

| Logical Slot | `dev_type` | `module_id` | `instance` | `phy_idx` | Role |
|---:|---:|---:|---:|---:|---|
| 0 | `0` (`RFDEVICE_TRANSCEIVER`) | `0x62` (`SDR105`) | `0` | `0` | SDR105 RFIC (`Bus 0, USID 0x09`) `[P]` |
| 1 | `5` (`RFDEVICE_PA`) | `0x09` (`GEN_PA`) | `0` | `1` | IOTFE LTE PA (`Bus 1, USID 0x0A`) `[P]` |
| 2 | `5` (`RFDEVICE_PA`) | `0x09` (`GEN_PA`) | `1` | `2` | QM52042 2G GSM PA (`Bus 1, USID 0x0E`) `[P]` |
| 3 | `3` (`RFDEVICE_ASM`) | `0x10` (`GEN_ASM`) | `0` | `1` | IOTFE RX/Band ASM (`Bus 1, USID 0x0A`) `[P]` |
| 4 | `3` (`RFDEVICE_ASM`) | `0x10` (`GEN_ASM`) | `1` | `2` | QM52042 Antenna Switch (`Bus 1, USID 0x0E`) `[P]` |
| 5 | `10` (`RFDEVICE_HDET`) | `0x11` (`HDET`) | `0` | `0` | SDR105 Internal TX Power Detector (`Bus 0, USID 0x09`) `[P]` |

### 2.3 RFC Device Mapping Word Encoding `[P]`

In `rfc_sdr105_riot_cls3_9x05_{lte,gsm}_ag`, every PA/ASM port binding in `rfc_device_info_type.data[]` uses Qualcomm's packed 32-bit `RFDEVICE_CREATE_MAPPING_DATA` format `[P]`:
```text
word = (man_id << 22) | (prd_id << 14) | (prd_rev << 8) | port
  Example 0x85F1C007 -> man_id=0x217, prd_id=0xC7, rev=0, port=0x07 (IOTFE ASM port 7)
  Example 0xCE25800D -> man_id=0x338, prd_id=0x96, rev=0, port=0x0D (QM52042 ASM port 13)
  Example 0xFCE5800B -> man_id=0x3F3, prd_id=0x96, rev=0, port=0x0B (Alt FEM ASM port 11)
```

---

## 3. Direct Hardware MIPI RFFE Master MMIO Programming (`PA 0x0431FD14 + bus * 0x1C`) `[P]`

Disassembly of `CT10_CCS.15.00.06` (`sim/ccs/README.md`, `sim/ccs/machine/mdm9205_ccs.c`) proves that the three hardware MIPI RFFE masters sit inside `CCS CONTROL` (`PA 0x0431FC00`, DSP VA `0xEC31FC00`, M3 core `0x0031FC00`). **Cortex-A7 (Secure mode from EDL) or Hexagon DSP can drive MIPI RFFE directly over these MMIO registers while holding CCS Cortex-M3 in reset (`PA 0x0431FC04 = 0x0`) — zero `CT10_CCS` firmware required `[P]`:**

| Register | Physical Address | DSP VA | Access | Semantics |
|---|---:|---:|---|---|
| `CCS_RESET_CTRL` | `0x0431FC04` | `0xEC31FC04` | RW | Write `0x0` to hold CCS M3 in reset before direct MMIO RFFE access `[P]` |
| `CCS_RFFE_BUS_BUSY` | `0x0431FD08` | `0xEC31FD08` | RO | Bit `6 + bus` (`0x40` bus 0, `0x80` bus 1, `0x100` bus 2; mask `0x1C0` checked `== 0` at `CT10_CCS 0x326C`) `[P]` |
| `RFFE_M0_CMD` / `DATA` | `0x0431FD14` / `0x0431FD18` | `0xEC31FD14` / `18` | RW | **Bus 0 (SDR105, USID `0x09`)** Command/Control (`+0x00`) & Data (`+0x04`) `[P]` |
| `RFFE_M1_CMD` / `DATA` | `0x0431FD30` / `0x0431FD34` | `0xEC31FD30` / `34` | RW | **Bus 1 (IOTFE `0x0A`, QM52042 `0x0E`)** Command/Control (`+0x00`) & Data (`+0x04`) `[P]` |
| `RFFE_M2_CMD` / `DATA` | `0x0431FD4C` / `0x0431FD50` | `0xEC31FD4C` / `50` | RW | **Bus 2** (unpopulated on BG95-M3 HWID `0x21B`) `[P]` |
| `CCS_GRFC_CFG..BUF` | `0x0431FD6C..0x0431FD7C` | `0xEC31FD6C..7C` | RW | General RF Control (GRFC) timing/pin block `[P]` |

### 3.1 Hardware Framing Encodings (`RFFE_Mn_CMD` at `+0x00`, `RFFE_Mn_DATA` at `+0x04`) `[P]`

1. **Idle / Reset Master**: Write `RFFE_CMD = 0x0000_0000`, poll `(CCS_RFFE_BUS_BUSY & (1 << (6 + bus))) == 0`.
2. **Mode 1 — Standard 5-bit Register R/W (`addr 0x00..0x1F`, `RFFE_CMD[30] = 1`)** (used for MIPI ID probes `0x1D..0x1F`, IOTFE/QM52042 fast writes):
   - Write `RFFE_CMD = 0x4000_0000 | ((usid & 0xF) << 22) | ((pair_mode as u32) << 18) | ((is_read as u32) << 16)`
     - Single read: `0x4401_0000 | (usid << 22)` (matches `CT10_CCS` Task Type 10 `0xD<usid>00<addr>00`) `[P]`
     - Single write: `0x4000_0000 | (usid << 22)` `[P]`
   - Write `RFFE_DATA = ((addr & 0xFF) << 8) | (data & 0xFF)` (triggers wire frame!).
   - Poll `CCS_RFFE_BUS_BUSY` bit `6 + bus == 0`. For reads, read byte from `RFFE_DATA & 0xFF`.
3. **Mode 2 — Extended 8-bit (`mode=2`) & Extended-Long 16-bit (`mode=3`) R/W (`RFFE_CMD[30] = 0`)** (required for **all SDR105 writes/reads** and **IOTFE multi-register writes**):
   - Arm: Write `RFFE_CMD = 0x0002_0000` (write) or `0x0003_0000` (read).
   - For **Write**: first write 1..4 little-endian payload bytes into `RFFE_DATA`, then write `RFFE_CMD`:
     ```text
     cmd = ((mode & 0x3) << 28)        // 2 = EXT (8-bit addr), 3 = EXT_LONG (16-bit addr)
         | ((usid & 0xF) << 22)        // 0x9 = SDR105, 0xA = IOTFE, 0xE = QM52042
         | (((byte_cnt - 1) & 0xF) << 18)  // 0 = 1B, 3 = 4B (32-bit SDR105 word)
         | (1 << 17)                   // IS_EXT = 1
         | ((is_read as u32) << 16)    // 0 = WRITE, 1 = READ
         | (addr & (0xFFFF if mode==3 else 0xFF))
     ```
     - Verified live word examples:
       - `0x2242_0044` = `EXT_WR`, `usid=0x9`, `1B`, `addr=0x44` `[P]`
       - `0x324E_F478` = `EXT_LONG_WR`, `usid=0x9`, `4B`, `addr=0xF478` `[P]`
       - `0x264F_004E` = `EXT_RD`, `usid=0x9`, `4B`, `addr=0x4E` `[P]`
       - `0x364F_E2A0` = `EXT_LONG_RD`, `usid=0x9`, `4B`, `addr=0xE2A0` `[P]`
   - Poll `CCS_RFFE_BUS_BUSY` bit `6 + bus == 0`. For reads, read `byte_cnt` LE bytes from `RFFE_DATA`.
   - Note: On bare-metal silicon (direct CPU writes without CCS DMA), issue `RFFE_DATA` before `RFFE_CMD` for Mode 2 writes, and read `RFFE_DATA` after `CCS_RFFE_BUS_BUSY` clears for Mode 2 reads `[P]`.

---

## 4. SDR105 (`Bus 0, USID 0x09`) Init, Sleep/Wake, XO Buffer & Calibration Sequences

### 4.1 Wake / XO Buffer / Digital Bridge Enable (`sdr105_common_class @ 0xD41458C4`, Live TQ4 `#0..#5`, `#53..#58`) `[P]`

| Step | Mode | Addr | Bytes | Data (LE) | Proven Role | Provenance |
|---:|---|---:|---:|---:|---|---|
| 1 | `EXT_WR` (`mode=2`) | `0x0044` | 1 | `0xFF` | Digital core reset release / clock unmask | `[P]` |
| 2 | `EXT_WR` (`mode=2`) | `0x004A` | 1 | `0x0A` | XO reference clock buffer enable | `[P]` |
| 3 | `DELAY` | — | — | `200 µs` (`0xC8`) | XO buffer settling (`0xD41458E8` → `0xD403547C`) | `[S]` |
| 4 | `EXT_WR` (`mode=2`) | `0x0055` | 1 | `0x06` | Power state = **ACTIVE / WAKE** (`0x06`) | `[P]` |
| 5 | `EXT_LONG_WR` (`mode=3`) | `0xF478` | 4 | `0x0000_0003` | Internal 16-bit register bridge & clock enable | `[P]` |
| 6 | `EXT_LONG_WR` (`mode=3`) | `0x8024` | 4 | `0x0000_2828` | XO / Top clock distribution config 0 | `[P]` |
| 7 | `EXT_LONG_WR` (`mode=3`) | `0x8038` | 4 | `0x0000_029F` | XO / Top clock distribution config 1 | `[P]` |

### 4.2 Sleep Sequence (`sdr105_common_class @ 0xD4145F2C`) `[S]`

| Mode | Addr | Bytes | Data | Role | Provenance |
|---|---:|---:|---:|---|---|
| `EXT_WR` (`mode=2`) | `0x0055` | 1 | `0x02` | **Light Sleep / Standby** (`r2 == 0`) | `[S]` |
| `EXT_WR` (`mode=2`) | `0x0055` | 1 | `0x03` | **Deep Sleep / Power-Down** (`r2 != 0`) | `[S]` |

### 4.3 Chip Fuse / Revision / Calibration Probes (Live TQ4 `#31..#38`) `[P]`

| Mode | Addr | Bytes | Role | Provenance |
|---|---:|---:|---|---|
| `EXT_RD` (`mode=2`) | `0x004E` | 4 | SDR105 RFFE slave/revision status | `[P]` |
| `EXT_LONG_RD` (`mode=3`) | `0xE2A0` | 4 | Chip version / silicon ID fuse word 0 | `[P]` |
| `EXT_LONG_RD` (`mode=3`) | `0xF408` | 4 | Chip silicon ID / revision register | `[P]` |
| `EXT_LONG_RD` (`mode=3`) | `0xE218` | 4 | Factory trim / calibration fuse word | `[P]` |

### 4.4 Power/LDO & Subsystem Wakeup Direct Sequence (Live TQ4 `#62..#83`, `d0_seed.bin @ 0xD00A5240`) `[P]`

All writes are `EXT_LONG_WR` (4-byte LE, `Bus 0, USID 0x09`):

| Order | Reg Addr | Value | Block / Proven Role |
|---:|---:|---:|---|
| 1 | `0xF05C` | `0x0000_003F` | Power/LDO bank enable mask (all 6 rails) `[P]` |
| 2 | `0xF080` | `0x0000_0650` | LDO/bias reference trim (`0x06F0` in `0xD00A5240` template) `[P]` |
| 3–6 | `0xF008..0xF014` | `0x0000_043C` | 4× LDO output voltage/mode settings (`+0x04` stride) `[P]` |
| 7 | `0xF090` | `0x0000_0003` | Bias/bandgap enable `[P]` |
| 8 | `0xF070` | `0x0000_00FE` | LDO power-up stage 1 (wait ~15 µs) `[P]` |
| 9 | `0xF070` | `0x0000_A0FE` | LDO power-up stage 2 (latch/enable, poll `0xF0B0`) `[P]` |
| 10–11 | `0x917C`, `0x9180` | `0x0000_0080` | RX/TX PLL block ungate/reset release `[P]` |
| 12–14 | `0x9800`, `0x9804`, `0x9808` | `0x0001`, `0x0001`, `0x0080` | Synthesizer / VCO core ungate `[P]` |
| 15–22 | `0x88B8`, `0x88BC`, `0x8B90`, `0x8B94`, `0x8B98`, `0x8BA0`, `0x8BA4`, `0x8E88` | `0x0000_0080` | RX/TX analog chain block ungate / calibration clear `[P]` |

### 4.5 SDR105 On-Chip Hardware Sequencer ISA & Live Init Script (`0x5CE0`, Live TQ4 `#84` + `#85`) `[P]`

The SDR105 contains an **internal script RAM (`0x4500..0x5FFF`)** loaded via 4-byte `EXT_LONG_WR` transactions and executed autonomously by writing the script start address to a **trigger register (`0x6030`, `0x6034`, `0x603C`, `0x6044`, `0x604C`)** `[P]`.

- **Script Instruction Format `[P]`**:
  - `0xA0<n-1>0_<reg16>` (`0xB0<n-1>0_<reg16>` = final write in block): write `n` (`1..16`) consecutive 16-bit internal registers starting at `reg16` (`+4` byte stride per register), followed by `ceil(n / 2)` 32-bit words packing two 16-bit register values `[val_even | (val_odd << 16)]`.
  - `0x2400_xxxx`: internal timed wait (`0x2400_0000` = sync/0 wait, `0x2400_0300` = short settle wait).
  - `0xFFFF_FFFF`: end-of-script terminator.

- **Live Init Script `#84` (`0x5CE0..0x5E00`, 73 words, triggered by `0x6034 = 0x0000_5CE0` in `#85`) `[P]`**:
  - **XO/Clock**: `0x802C=0x2424`, `0x8030=0x0000`
  - **RX Bias/ADC/Calibration**: `0x8A04=0x1581`, `0x8A20=0x1805`, `0x8A88=0x0018`, `0x8D2C=0x0080`, `0x8EC0=0x0023`, **`0x8EDC..0x8EF0 = [0x004F, 0x0059, 0x0064, 0x0070, 0x007E, 0x008D]`** (6-step `+1.0 dB` exponential fine-gain LUT: `79, 89, 100, 112, 126, 141`), `0x8DF4=0xC000`, `0x8E38=0x0000`, `0x8E40=0x7E88`, `0x8D9C=0x0400`, `0x8D10=0xD080`, `0x8DF8=0x0000`, `0x8DFC=0xC000`, `0x8E00=0x0000`, `0x8A94=0x7E88`, `0x8AA0=0x042A`, `0x8AA8=0x37FF`
  - **TX DAC Midscale Init**: `0xD808=0x0008`, `0xD80C=0x0002`, `0xD810=0x0048`, `0xD814=0x0042`, `0xD8F0=0x0800`, `0xD8F4=0x0800`
  - **LDO/Power Trim**: `0xF000=0x0410`, `0xF020=0x0470`, `0xF05C=0x003F`, `0xF064=0x01EF`, `0xF080=0x0650`
  - **Synth/PLL Base Init**: `0x940C=0x4830`, `0x9434=0xF8D5`, `0x9004=0x0005`, `0x900C=0x0044`, `0x9704=0xF65F`, `0x976C=0x1400`, `0x9838=0x0000`, `0x9890=0x0003`, `0x9810=0x7FC0`
  - **RX LNA/Mixer Trim**: `0x86D0=0x005B`, `0x8784=0x0037`

---

## 5. Qualcomm IOTFE (`Bus 1, USID 0x0A`) & Qorvo QM52042 FEM (`Bus 1, USID 0x0E`) Sequences

### 5.1 Qualcomm IOTFE (`Bus 1, USID 0x0A`, `0x0217/0xC7`) — PA & ASM Register Map `[P]`

Extracted from `rfdevice_pa_sdr105_iotfe_data_ag` (`d4_clade.elf @ 0xD4159198..0xD41593F8`) and `rfdevice_asm_sdr105_iotfe_data_ag` (`0xD415B5F4..0xD415B758`), and cross-verified byte-for-byte in live TQ4 `#6/#7/#39..#43` `[P]`:

| Sequence | Regs (`USID 0x0A`) | Values | Provenance |
|---|---|---|---|
| **IOTFE Init** (`case 10` + `PM_TRIG`) | `0x02, 0x0C, 0x0D, 0x0F, 0x10, 0x11, 0x12, 0x13, 0x1C` | `0x14, 0x08, 0x88, 0x03, 0x00, 0x00, 0x23, 0x1F, 0x01` | `[P]` (live `#6`, `#48`) |
| **IOTFE Wakeup** (`case 11`) | `0x00, 0x1C` | `0x02, 0x01` | `[P]` (live `#7`, `#49`) |
| **IOTFE Sleep** (`case 12`) | `0x00, 0x1C` | `0x00, 0x01` | `[S]` (`0xD00C82CA`) |
| **IOTFE ASM Enable RX (Port `p` = 0..9)** | `0x0B, 0x01, 0x1C` | `0x0C, (p + 1), 0x01` (`p=4→0x05`, `p=5→0x06`, `p=6→0x07`, `p=7→0x08`, `p=8→0x09`) | `[S]` (`0xD00C5F30`) |
| **IOTFE ASM Disable RX** (`case 1`) | `0x01` | `0x00` | `[P]` (live `#86`) |
| **IOTFE ASM Enable TX** (`case 2`) | `0x03, 0x02, 0x1C` | `0x07, 0x14, 0x02` | `[P]` (live `#41/#42`, `#50/#51`) |
| **IOTFE PA On / Off** (`case 0` / `1`) | `0x00` | `0x01` (ON) / `0x00` (OFF) | `[S]` (`0xD00C5A98`/`0xD039F368`) |
| **IOTFE PA Set Range (`r0` HP / `r1` LP)** | `0x00, 0x01` | Mid-band (`p 0..4,19..23`): `r0=[0x01, 0x02]`, `r1=[0x00, 0x03]`<br>Low-band (`p 5..18,24..38`): `r0=[0x01, 0x01]`, `r1=[0x00, 0x03]` | `[S]` (`0xD00C9030`) |
| **IOTFE PA Set Bias/ICQ** (`case 4`) | `0x04, 0x05` | Mid-band: `[0x17, 0x38]`; Low-band: `[0x14, 0x30]` | `[S]` (`0xD00C8970`) |
| **IOTFE PA Band/Mode Config** (`case 2`) | `0x02, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B` | 39 port profiles (`0xD00C80A0 + port * 14`): e.g. MB `p0=[0x1E,0x07,0x74,0x54,0x46,0x03,0x0C]`, LB `p5=[0x1D,0x01,0x79,0x78,0x74,0x02,0x0C]` | `[S]` (`0xD00C80A0`) |
| **IOTFE PA Trigger** (`case 9`) | `0x1C, 0x1C` | `0x01, 0x02` | `[S]` (`0xD00C85B0`) |

### 5.2 Qorvo QM52042 FEM (`Bus 1, USID 0x0E`, `0x0338/0x96` & Alt `0x03F3/0x96`) `[S]`

Extracted from `rfdevice_pa_qorvo_qm52042_data_ag` (`0xD415BA34..0xD415C5A0`) and QM52042 ASM (`0xD4159854` `r3=0x0D` primary / `r3=0x0E` second-source):

| Sequence | Regs (`USID 0x0E`) | Values | Provenance |
|---|---|---|---|
| **QM52042 ASM — LTE RX/TX & GSM RX** (Port `0x0D` / Alt `0x0B`) | `0x02, 0x1C` | **`0x05, 0x01`** (identical on primary & alt FEM!) | `[S]` (`0xD00C5F60`/`0xD00C5BB8`) |
| **QM52042 ASM — GSM850 / EGSM900 TX** (Port `0x01` / Alt `0x0F`) | `0x02, 0x1C` | **`0x09, 0x01`** (identical on primary & alt FEM!) | `[S]` |
| **QM52042 ASM — DCS1800 / PCS1900 TX** (Port `0x03/0x04` / Alt `0x11`) | `0x02, 0x1C` | **`0x0B, 0x01`** (identical on primary & alt FEM!) | `[S]` |
| **QM52042 ASM — Disable / Isolation** | `0x02, 0x1C` | **`0x00, 0x01`** | `[S]` (`0xD00C68D8`) |
| **QM52042 2G PA — Set Range (`r0..r3`)** | `0x00` | `r0..r2 = 0x01`, `r3 = 0x02` | `[S]` (`0xD00C9308`) |
| **QM52042 2G PA — Set Bias/ICQ (`r0..r3`)** | `0x01, 0x02` | `r0..r2 = [0x38, 0x18]`, `r3 = [0x01, 0x0A]` | `[S]` (`0xD00C8E68`) |
| **QM52042 2G PA — Off** | `0x00` | `0x00` | `[S]` (`0xD039F3E6`) |
| **QM52042 2G PA — Trigger** | `0x1C` | `0x07` | `[S]` (`0xD00C8808`) |

---

## 6. Band-by-Band RX & TX Programming Table (BG95-M3 HWID `0x21B`) `[S]`

Extracted exhaustively from `rfc_sdr105_riot_cls3_9x05_lte_ag` (`0xD4037138..0xD4037E3C`), `rfc_sdr105_riot_cls3_9x05_gsm_ag` (`0xD4036D60..0xD4037084`), and `rfc_sdr105_riot_cls3_9x05_gnss_ag` (`0xD4038A18..0xD4038A98`):

### 6.1 LTE Bands (All 20 Compiled HWID `0x21B` Bands)

| Band | QCT Enum | DL Freq (MHz) | UL Freq (MHz) | SDR105 RX Port | SDR105 TX Port | IOTFE ASM (`0x0A`) `0x0B, 0x01` | QM52042 ASM (`0x0E`) `0x02` | GRFC `(18, 19)` (`MSM_SIG 1, 9`) | RX PLL Div | TX PLL Div |
|---|---:|---|---|---:|---:|---|---:|---|---:|---:|
| **B1** | `0x00` | 2110–2170 | 1920–1980 | `0x06` | `0x0C` | `0x0C, 0x08` (p7) | `0x05` (p13) | `(0, 0)` | 2 | 6 |
| **B2** | `0x01` | 1930–1990 | 1850–1910 | `0x0C` | `0x18` | `0x0C, 0x08` (p7) | `0x05` (p13) | `(0, 0)` | 2 | 6 |
| **B3** | `0x02` | 1805–1880 | 1710–1785 | `0x0F` | `0x1D` | `0x0C, 0x08` (p7) | `0x05` (p13) | `(0, 0)` | 2 | 6 |
| **B4** | `0x03` | 2110–2155 | 1710–1755 | `0x10` | `0x1F` | `0x0C, 0x08` (p7) | `0x05` (p13) | `(0, 0)` | 2 | 6 |
| **B5** | `0x04` | 869–894 | 824–849 | `0x11` | `0x21` | `0x0C, 0x06` (p5) | `0x05` (p13) | `(0, 1)` | 4 | 12 |
| **B8** | `0x07` | 925–960 | 880–915 | `0x18` | `0x2D` | `0x0C, 0x06` (p5) | `0x05` (p13) | `(0, 0)` | 4 | 12 |
| **B12** | `0x0B` | 729–746 | 699–716 | `0x00` | `0x00` | `0x0C, 0x06` (p5) | `0x05` (p13) | `(1, 0)` | 4 | 12 |
| **B13** | `0x0C` | 746–756 | 777–787 | `0x01` | `0x02` | `0x0C, 0x06` (p5) | `0x05` (p13) | `(1, 0)` | 4 | 12 |
| **B14** | `0x0D` | 758–768 | 788–798 | `0x02` | `0x04` | `0x0C, 0x06` (p5) | `0x05` (p13) | `(1, 0)` | 4 | 12 |
| **B18** | `0x11` | 860–875 | 815–830 | `0x04` | `0x08` | `0x0C, 0x06` (p5) | `0x05` (p13) | `(0, 1)` | 4 | 12 |
| **B19** | `0x12` | 875–890 | 830–845 | `0x05` | `0x0A` | `0x0C, 0x06` (p5) | `0x05` (p13) | `(0, 1)` | 4 | 12 |
| **B20** | `0x13` | 791–821 | 832–862 | `0x07` | `0x0E` | `0x0C, 0x06` (p5) | `0x05` (p13) | `(0, 1)` | 4 | 12 |
| **B25** | `0x18` | 1930–1995 | 1850–1915 | `0x08` | `0x10` | `0x0C, 0x08` (p7) | `0x05` (p13) | `(0, 0)` | 2 | 6 |
| **B26** | `0x19` | 859–894 | 814–849 | `0x09` | `0x12` | `0x0C, 0x06` (p5) | `0x05` (p13) | `(0, 1)` | 4 | 12 |
| **B27** | `0x1A` | 852–869 | 807–824 | `0x0A` | `0x14` | `0x0C, 0x06` (p5) | `0x05` (p13) | `(0, 1)` | 4 | 12 |
| **B28** | `0x1B` | 758–803 | 703–748 | `0x0B` | `0x16` | `0x0C, 0x06` (p5) | `0x05` (p13) | `(1, 0)` | 4 | 12 |
| **B66** | `0x36` | 2110–2200 | 1710–1780 | `0x12` | `0x23` | `0x0C, 0x08` (p7) | `0x05` (p13) | `(0, 0)` | 2 | 6 |
| **B71** | `0x3A` | 617–652 | 663–698 | `0x13` | `0x25` | `0x0C, 0x05` (p4) | `0x05` (p13) | `(1, 1)` | 4 | 12 |
| **B85** | `0x3F` | 728–746 | 698–716 | `0x16` | `0x29` | `0x0C, 0x06` (p5) | `0x05` (p13) | `(1, 0)` | 4 | 12 |
| **B85_ALT (0x40)** | `0x40` | 728–746 | 698–716 | `0x17` | `0x2B` | `0x0C, 0x06` (p5) | `0x05` (p13) | `(0, 1)` | 4 | 12 |

### 6.2 GSM & GNSS Bands

| Band | QCT Enum | DL / UL (MHz) | SDR105 RX/TX Port | RX IOTFE ASM (`0x0A`) | RX QM52042 ASM (`0x0E`) | TX QM52042 ASM (`0x0E`) | GRFC `(18, 19)` |
|---|---:|---|---:|---|---|---|
| **GSM850** | `0x00` | 869–894 / 824–849 | `0x02` / `0x02` | `0x0B=0x0C, 0x01=0x07` (p6) | `0x02=0x05` (p13) | `0x02=0x09` (p1) | `(0, 1)` |
| **EGSM900** | `0x01` | 925–960 / 880–915 | `0x03` / `0x03` | `0x0B=0x0C, 0x01=0x07` (p6) | `0x02=0x05` (p13) | `0x02=0x09` (p1) | `(0, 0)` |
| **DCS1800** | `0x02` | 1805–1880 / 1710–1785 | `0x00` / `0x00` | `0x0B=0x0C, 0x01=0x09` (p8) | `0x02=0x05` (p13) | `0x02=0x0B` (p3) | `(0, 0)` |
| **PCS1900** | `0x03` | 1930–1990 / 1850–1910 | `0x01` / `0x01` | `0x0B=0x0C, 0x01=0x09` (p8) | `0x02=0x05` (p13) | `0x02=0x0B` (p4) | `(0, 0)` |
| **GNSS L1** | — | 1575.42 (RX-only) | `0x00` | — (dedicated GNSS path) | — | — | `sig 25` (`MSM_SIG 11`) = `1` |

---

## 7. SDR105 PLL, RX LNA/BB Filter & TX Register Subsystems

### 7.1 Fractional-N PLL Synthesizer (`0xD4145BC0`, `0xD413E2A0`, `0xD413E4EC`) `[S]` / `[P]`

- **Reference Clocks `[S]`**:
  - Base XO = **`19.2 MHz`** (`0x0124_F800` at `0xD413E2FC`).
  - 4× PFD / VCO scaling reference = **`76.8 MHz`** (`0x0493_E000` at `0xD4145CAC`).
  - Fractional-N sigma-delta accumulator modulus = **`2^25 = 33,554,432`** (`asl(..., #0x19)` at `0xD413E2B4`, `extractu(..., #0x19, #0x0)` at `0xD413E328`), yielding **`0.572 Hz`** step resolution at `19.2 MHz` (or `2.289 Hz` at `76.8 MHz`).
- **VCO Divider Plan (`d0_seed.bin @ 0xD00AB858` RX & `0xD00AFB88` TX) `[S]`**:
  - **RX**: `div = 2` for mid/high bands (`>= 1400 MHz`, VCO `3.4–4.4 GHz`) and `div = 4` for low bands (`< 1400 MHz`, VCO `2.4–3.9 GHz`).
  - **TX**: `div = 6` for mid bands (`>= 1400 MHz`) and `div = 12` for low bands (`< 1400 MHz`).
- **Exact PLL Formula `[S]`**:
  $$f_{\text{VCO}} = f_{\text{LO}} \times D_{\text{VCO}}, \qquad N_{\text{int}} = \left\lfloor \frac{f_{\text{VCO}}}{f_{\text{PFD}}} \right\rfloor, \qquad N_{\text{frac}} = \left\lfloor \frac{(f_{\text{VCO}} \bmod f_{\text{PFD}}) \times 2^{25}}{f_{\text{PFD}}} \right\rfloor$$
- **Proven PLL Internal Register Map (`0xD00A52F8`, `0xD00A5330`, `0xD00A53C0`, live `#84`/`#87`) `[P]`**:
  - `0x91A0..0x91C4` (10 × 16-bit words): Fractional-N divider (`N_int`, `N_frac_lo/hi`, SDM dither, VCO tank coarse/fine cap) `[S]`.
  - `0x98F4..0x9904` (5 × 16-bit words): Loop filter, charge-pump current, VCO bias `[S]`.
  - `0x9424=0x0BFF`, `0x942C=0x3D20`, `0x9438=0x0000`, `0x901C/28/34/40=0x3C59`, `0x984C=0x0010`, `0x98EC=0x00C4`, `0x9104/08=0xB305`, `0x910C=0x0068`: Live RX PLL/LO chain configuration captured in `#87` (`0x4E9C`) `[P]`.
  - `0x9444=0x8000`, `0x9454..0x9460=[0x0068, 0x000F, 0x0091, 0x000F]`, `0x98E4..0x98F0=[0x0017, 0x3139/0x3239, 0x00F4, 0x0000]`: Live RX LO buffer & divider enable captured in `#87` (`0x548C`/`0x54B0`) `[P]`.
  - **`0x91F8 = 0x0001`**: **PLL Latch & Lock Trigger** `[P]` (live `#87 @ 0x55A4` & `0xD00A52F8`).
  - **`0x9400 = 0x0000`**: **PLL Disable / Power-Down** `[S]` (`0xD00A53C0`).
  - `0x973C`, `0x9748`: Fine PLL trim/calibration words (`0xD00A5330`) `[S]`.
  - **Honest Gap `[I]`**: The exact bit-packing of `N_int` and `N_frac[24:0]` across the 10 words `0x91A0..0x91C4` depends on the per-band LUT pointers `0xD007ABD0..0xD00943C0` and runtime VCO autocalibration; `sdr105_silicon.rs` computes the exact `[S]` `N_int`/`N_frac`/`div` mathematically and explicitly tags the `0x91A0..0x91C4` register packing as `[I]` pending live single-frequency `AT+QRXFTM` capture across 2 distinct frequencies on the same band.

### 7.2 RX LNA Gain States (`G0..G5`) & BB TIA/Filter Bandwidth `[P]` / `[S]`

- **6-Step 1 dB Fine Gain LUT (`0x8EDC..0x8EF0`) `[P]`**: Proven live in `#84`: `[0x004F, 0x0059, 0x0064, 0x0070, 0x007E, 0x008D]` (`79, 89, 100, 112, 126, 141` → exact `+1.0 dB/step`).
- **RX LNA / Mixer / BB TIA / Filter Chain (`0x84B8..0x89F8`) `[P]`**: Proven live in `#87` (`0x4EF0..0x4FA8` and `0x51E8..0x52B8`) and matched byte-for-byte in `d0_seed.bin @ 0xD00A8910` & `0xD00A8A00`:
  - LNA input/bias: `0x84B8=0x0008`, `0x84BC=0x0086`, `0x84C0=0x0602`
  - Mixer/TIA gain stages: `0x8548..0x8558 = [0x2929, 0x8888, 0x04E4, 0x0025, 0x001B]`, `0x8560=0x2929`, `0x8568..0x8578 = [0x6060, 0x0007, 0x8888, 0x0188, 0x0402]`, `0x858C..0x8598 = [0x01B0, 0x64E0, 0x004A, 0x6060]`
  - BB filter / corner BW (`0x8680..0x8888`): `0x8680..0x8688 = [0xE048, 0x0010, 0x2010]`, `0x86B4=0x012B`, `0x86B8=0x0900`, `0x86C8=0x0055`, `0x874C=0x021F`, `0x876C=0x700A`, `0x8770=0x3030`, `0x878C=0x003E`, `0x879C=0x0800`, `0x87A0=0x2011`, `0x884C=0x1A9B`, `0x8850=0x008A`, `0x8878=0x0092`, `0x8880..0x8888 = [0x0004, 0x02E0, 0x0000]`
  - Dynamic LNA gain state block (`0xD00A5390` + `0xD00AC830` gain profiles): `0x88C4..0x8900` (16 words) + `0x87FC..0x8824` (11 words) + `0xF00C` (LDO rail) `[S]`.
  - Per-BW filter bank table (`0xD00A9428`, 3 filter profiles for NB-IoT 200 kHz / Cat-M1 1.4 MHz / LTE 3–5 MHz): `[0x0008, 0x0004, 0x0E00, 0x000B]` (NB/narrow), `[0x0004, 0x0001, 0x1100, 0x000D]` (1.4 MHz), `[0x0004, 0x0001, 0x1B00, 0x000D]` (3–5 MHz) `[S]`/`[I]`.

### 7.3 TX Synthesizer, TX DAC/Modulator & Safe RX-Only Guardrail `[P]` / `[S]`

- **TX Chain & DAC Calibration (`0xD00A81D0`, `0xD00A9848`, live `#87 @ 0x54D4..0x55A4`) `[P]`**:
  - `0x8AC0=0x2A0F`, `0x8AC8=0x2A01`, `0x8AD8=0x048E`, `0x8AEC..0x8B04 = [0x0C00, 0x03F1, 0x0101, 0x080D, 0xC795, 0x6510, 0x2084]`, `0x8B0C=0x0001` (TX modulator/gain commit)
  - `0xD874=0x0091`, `0xD804=0x0000`, `0xD8AC..0xD8B8=0x0020`, `0xD878=0x0000`, `0xD87C=0x0340`, `0xD898..0xD8A4=[0x0030, 0x0820, 0x0010, 0x00D8]`, `0xD880..0xD894=[0x0405, 0xF020, 0x0080, 0x0000, 0x0000, 0x0200]`, `0xD8A8=0x0002 -> 0x0003` (TX DAC power-on ramp), `0xD8CC=0x0000`
  - TX gain index bank (`0xD00A5740` / `0xD00A5768`): `0x8AD4..0x8B08` (14 words) + `0x8B0C = 0x0001` commit `[S]`.
- **Safe RX-Only vs. TX-Enable Guardrail (`0xD00A57D0` / `0xD00A57E8`) `[S]`**:
  - **TX DISABLE (Default RX-Only Safe State)**:
    1. SDR105 `0x8A00 = 0x0000` (`0xD00A57E8`, TX RF output gate OFF) `[S]`
    2. IOTFE `USID 0x0A`, `reg 0x00 = 0x00`, `reg 0x1C = 0x01` (LTE PA OFF) `[S]`
    3. QM52042 `USID 0x0E`, `reg 0x00 = 0x00`, `reg 0x1C = 0x07` (2G PA OFF) `[S]`
    4. SDR105 RX teardown (`0xD00A8118 @ 0x55AC`): `0x9444=0`, `0x9454=0`, `0x8DEC=0`, `0x8AC0=0`, `0x8AC8=0`, `0x8D0C=0`, `0x8D9C=0`, `0xD8A8=0xA0->0`, `0xD874=0`, `0x98E4=0` `[S]`
  - **TX ENABLE (Requires Explicit Opt-In Guard)**:
    1. SDR105 `0x8A00 = 0x0001` (`0xD00A57D0`, TX RF output gate ON) `[S]`
    2. IOTFE `USID 0x0A` (for LTE) or QM52042 `USID 0x0E` (for GSM) PA band/range/bias + `reg 0x00 = 0x01` + `PM_TRIG` `[S]`.
