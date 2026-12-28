# MDM9205 (Quectel BG95-M3) `RXFE` / `MEMPOOL` / `TX_TOP` Silicon Baseband I/Q Datapath Map

**Status:** Silicon baseband I/Q capture & TX playback hardware register reference for `BG95SDR` (`iq_path.md` M3 / issue #93).
**Companion Rust module:** [`../rf/src/rxfe_tx_silicon.rs`](../rf/src/rxfe_tx_silicon.rs) (`no_std`, zero-alloc, standalone-tested).

---

## 0. Provenance Tags & Authoritative Ground-Truth Sources

Every register address, bitfield, sequence, and sample packing claim in this document is strictly tagged:

| Tag | Meaning |
|---|---|
| **`[P]`** | **Proven on MDM9205 / BG95-M3**: directly read from `blobs/boot/qdsp6sw.elf`, `blobs/boot/qdsp6sw_2.elf`, `blobs/boot/d4_clade.elf`, `assets/generated/d0_seed.bin`, `firmware/stock/.../qdsp6sw_paging.bin`, live silicon captures (`path_CF` b4/b29/b32, `direct_smem_20261129`), or live QEMU `AT+CFUN=1` ONLINE execution of stock `qdsp6sw.elf` (`cellular_cfun1_online_gate.py`). |
| **`[S]`** | **Sibling / structural corroboration**: cross-checked against Qualcomm MSM8909 / MDM9x07/9205 AMSS architecture, SVD specs (`bg95-sdr-fw/svd/specs/mss/*.yaml`), or TRM documentation (`docs/trm/chapters/ch11_rf_sdr105_ccs.typ`, `ch12_modem_phy_a2.typ`). |
| **`[I]`** | **Inferred / model-defined**: QEMU baseband accelerator register interface (`mdm9205_modem_phy.{h,c}` `PA 0x04330000..0x0433BFFF`, `mdm9205_rf_subsys.{h,c}` synthetic telemetry words), or software contract derived from `[P]` constraints with basis explicitly stated. |
| **`[U]`** | **Unknown**: hardware behavior not settled in held firmware images or live device measurements (explicitly flagged, never fabricated). |

### 0.1 Top-Level Silicon Memory Map (`MSS_TOP`, `qdsp6sw.elf` BaseMap `0x803383E8`)

All cellular modem RF/baseband peripherals sit in `MSS_TOP` (`PA 0x04000000`, size `0x800000`, QuRT DSP VA `0xEC000000`, constant translation **`DSP_VA = PA + 0xE8000000`**) **`[P]`**:

| Block | Base PA | Size | QuRT DSP VA | Grade | Role |
|---|---:|---:|---:|---|---|
| `GCC` (`CLK_CTL`) | `0x01800000` | `0x100000` | `0xE1800000` | `[P]` | Global clock controller (MSS AHB/AXI CBCRs, GPLL vote banks) |
| `MSS_QDSP6V67SS_PUB` | `0x04080000` | `0x004040` | `0xEC080000` | `[P]` | QDSP6SS PLL & core RCGR |
| `MSS_QDSP6SS_QTMR_F0_0` | `0x04121000` | `0x001000` | `0xEC121000` | `[P]` | 19.2 MHz 56-bit QTimer frame 0 (retry-read at `0x80059A30`) |
| `MSS_PERPH` (`MCPM` / `MODEM_CLK`) | `0x04180000` | `0x00F020` | `0xEC180000` | `[P]` | MCPM power/ack (`+0x000..+0xFFF`), Modem PLL/RXFE/TXDAC clocks (`+0x1020..+0x1254`) |
| `MANTICORE_ADC` | `0x041A1000` | `0x000100` | `0xEC1A1000` | `[P]` | RX ADC / housekeeping ADC interface programmed inside `rxlm_program_rxfe` (`0xD4344DF0`) |
| `MSS_TXDAC_COMP` (`DACC`) | `0x041B2000` | `0x001000` | `0xEC1B2000` | `[P]` | `MODEM_DTR_DAC_CALIB_0` (`+0x000`) & `DAC_REGARRAY_0` (`+0x400`); TX DAC cal/enable |
| `CCS` / `PDMEM` / `CONTROL` | `0x04300000` | `0x020000` | `0xEC300000` | `[P]` | CCS Cortex-M3 48 KiB SRAM (`+0x00000`) & RFFE0..2/DMA/STMR control (`+0x1FC00`) |
| `MTC_TOP` / `A2` / `MCDMA` | `0x04320000` | `0x008800` | `0xEC320000` | `[P]` | `MTC_CLK`, `MCDMA`, `A2`, `DBG`, `A2_MEM`, `STMR_EXPY` (`0x04324C00`), `ENCRYPT` (`0x04325000`) |
| `UNIV_STMR` (`VSTMR` HW) | `0x04328800` | `0x000400` | `0xEC328800` | `[P]` | Universal 19.2 MHz XO sample/frame timer (BaseMap row 76; see §5.1) |
| `MEMPOOL_PHY` aperture | `0x04330000` | `0x00C000` | `0xEC330000` | `[I]` | Unclaimed `MODEM_TOP` gap (no BaseMap conflict): QEMU/BG95SDR MEMPOOL DTR rings, Searcher, FFT, PRACH (`mdm9205_modem_phy.h`) |
| `TDEC_TOP` | `0x0433C000` | `0x004000` | `0xEC33C000` | `[P]` | Turbo/Conv decoder (`TDEC`, `TD_CFG_TRIF`, `TD_TRIF`, 4 KiB `TDECIB_MEM`) |
| `DEMBACK_TOP` | `0x04340000` | `0x020000` | `0xEC340000` | `[P]` | Demod back-end (`DEMBACK_COMMON`, `BRDG`, `CCHP`, 16 KiB `DB_BUF`, 32 KiB `DECOB`, 16 KiB `DB_BUF_PAGE`) |
| **`RXFE`** (top container) | **`0x04360000`** | **`0x020000`** | **`0xEC360000`** | **`[P]`** | **`RXFE_TOP_CFG` (`+0x0000`), `RXFE_WB_WB0` (`+0x4000`), `RXFE_NB_NB0` (`+0x10000`), `RXFE_NB_NB1` (`+0x11000`), `RXFE_BRDG` (`+0x1F000`)** |
| **`TX_TOP`** (top container) | **`0x04380000`** | **`0x010000`** | **`0xEC380000`** | **`[P]`** | **`TX` (`+0x0000`), `TX_MEM` (`+0x2000`), `TX_BRDG` (`+0x3000`), `TXC_A0` (`+0x4000`), `TXR_A0` (`+0x5000`), `TXC_MEM` (`+0x8000`), `O_TX_*` (`+0xA000`)** |

> **Address Clarification (`VSTMR` vs `UNIV_STMR` vs `DACC`) `[P]`:**
> - **`PA 0x041B2000`** is BaseMap row 18 **`MSS_TXDAC_COMP`** (`MODEM_DTR_DAC_CALIB_0` + `DAC_REGARRAY_0`, SVD alias `MSS_VSTMR_DACC`). It is the **TX DAC compensation/calibration block**, NOT a timer counter.
> - **`PA 0x04328800`** (size `0x400`, BaseMap row 76) is **`UNIV_STMR`**, the actual 19.2 MHz hardware timer backing RCInit row 89 `vstmr` (`0xD43C85A0`).
> - **`PA 0x04326000..0x043287FF`** is an **unmapped gap** inside `MTC_TOP` between `ENCRYPT` (`0x04325000..0x043250FD`) and `UNIV_STMR` (`0x04328800..0x04328BFF`) — zero BaseMap entries and zero references in `qdsp6sw.elf`, `d4_clade.elf`, or `d8_image.bin` **`[P]`**.

### 0.2 Access-Control & Address-View Rules (Issue #93)

| Context | MMIO Base View | RXFE Access | Bridge DMA Destination | Grade |
|---|---|---|---|---|
| **Cortex-A7 (`apps.elf`)** | Physical (`0x0436xxxx`) | **DENIED** (post-MMU XPU hang/reset on `0x0437F040`, `path_CO` §0) | N/A | `[P]` |
| **DSP AT task (QuRT)** | `0xEC36xxxx` | **DENIED** (post-MMU task/HW-thread XPU profile, `path_CF` §3.26) | N/A | `[P]` |
| **DSP RF / FTM task (QuRT)** | `0xEC36xxxx` | **ALLOWED** (`b4_arm`, `b29`, `b32`, live `AT+CFUN=1`) | **DSP VA only**: DDR `0x80000000..0x812FFFFF` or SMEM alias `0xEC500000..0xEC54BFFF` (`0x81E77E10` PA rejected synchronously!) | `[P]` |
| **Bare-metal DSP (`MMUEN=0`)** | Physical (`0x0436xxxx`) | Requires Q6 reset thread XPU profile `[I]`/`[U]` | Physical DDR `0x80000000..0x812FFFFF` or SMEM PA `0x81E77E10` (if bridge master bypasses MMU when `MMUEN=0`; else map 1 MiB TLB `0xEC500000->0x81E52000`) `[I]`/`[U]` | `[I]`/`[U]` |

---

## 1. RXFE / TX_TOP Clock, Reset & Power-Domain Prerequisites

Static disassembly of `rxlm_program_rxfe` (`d4_clade.elf @ 0xD4344BE4`), `rxfe_reg_dump` (`0xD400D630`), `txlm_program_tx` (`0xD43456BC`), and `dacc_enable_calib` (`0xD4345C28`) proves the exact clock/reset tree **`[P]`**:

| Block | PA | DSP VA | Offset / Mask | Proven Sequence & Role | Grade |
|---|---:|---:|---|---|---|
| `GCC` | `0x0181B000` | `0xE181B000` | `MSS_GPLL_ENA_VOTE` (`+0x00`), `MSS_CLOCK_BRANCH_ENA_VOTE` (`+0x04`) | DSP/MSS PLL & branch clock vote banks | `[P]` |
| `GCC` | `0x01849000` | `0xE1849000` | `MSS_CFG_AHB_CBCR` (`+0x00`), `MSS_Q6_BIMC_AXI_CBCR` (`+0x04`), `+0x08/+0x0C` | Modem subsystem AHB/AXI fabric branch enables (`bit 0` EN, `bit 31` CLK_OFF) | `[P]` |
| `MCPM` (`MSS_PERPH`) | `0x04180000` | `0xEC180000` | `MCPM_CTRL` (`+0x000`), `MCPM_ACK` (`+0x09C`) | Write `1` to `+0x09C`, poll `bit 16` (`0x10000`) set (`0xD80037B4`) | `[P]` |
| `MSS_MODEM_CLK` | `0x04181020` | `0xEC181020` | `+0x020..+0x03C` (8 words) | Modem PLL / RXFE divider snapshot read in `rxfe_reg_dump` (`0xD400D674..0xD400D6C8`) | `[P]` |
| `MSS_MODEM_CLK` | `0x041811C4` | `0xEC1811C4` | `RXFE_CBCR_0` (`mask 0x80000001`) | RXFE branch clock (`bit 0` EN, `bit 31` CLK_OFF; `0xD400D6CC`) | `[P]` |
| `MSS_MODEM_CLK` | `0x041811C8` | `0xEC1811C8` | `RXFE_CBCR_1` (`mask 0x80000001`) | RXFE/ADC branch clock written by `rxlm_program_rxfe` (`0xD4344DE4`) | `[P]` |
| `MSS_MODEM_CLK` | `0x04181250` | `0xEC181250` | `RXFE_CMD_RCGR` (`mask 0x80000003`) | RXFE root clock command (`bit 0` UPDATE, `bit 1` ROOT_EN, `bit 31` ROOT_OFF; `0xD4344DDC`) | `[P]` |
| `MSS_MODEM_CLK` | `0x04181254` | `0xEC181254` | `RXFE_CFG_RCGR` (`mask 0x0000071F`) | RXFE root clock source/divider (`SRC_SEL[10:8]`, `SRC_DIV[4:0]`; `0xD4344DD4`) | `[P]` |
| `MSS_MODEM_CLK` | `0x041811F4` | `0xEC1811F4` | `TX_CLK_CFG` (`bits 0, [5:2], 18`) | TX chain clock RMW in `txlm_program_tx` (`0xD4345744..0xD434577C`) | `[P]` |
| `MSS_MODEM_CLK` | `0x041811F8` | `0xEC1811F8` | `TXDAC_CLK_EN` (`= 1`) | TXDAC clock enable written `1` in `txlm_program_tx` (`0xD434580C`) & `dacc_enable_calib` (`0xD4345C38`) | `[P]` |
| `MANTICORE_ADC` | `0x041A1000` | `0xEC1A1000` | `+0x00, +0x04, +0x08, +0x34, +0x38` (W); `+0x14` (R) | RX ADC interface configured by `rxlm_program_rxfe` (`0xD4344DF0..0xD4344E10`) | `[P]` |
| `RXFE_TOP_CFG` | `0x04360000` | `0xEC360000` | `TOP_EN_000` (`= 1`), `ADC_MUX_004` (`= 1`) | Global RXFE top enable (must be `bit 0 = 1` before reading RXFE regs; checked at `0xD400D640`) | `[P]` |

---

## 2. Complete `RXFE` (`PA 0x04360000`, DSP VA `0xEC360000`, 128 KiB) Silicon Register Map

### 2.1 Discovery of the 17 Resident `RXLM` Hardware Profiles (`qdsp6sw.elf`) `[P]`

Static inspection of `blobs/boot/qdsp6sw.elf` (`VA 0x803280F0..0x8032B40F`, file offset `0x31B0F0`) and `blobs/boot/qdsp6sw_2.elf` (`0x1335AC+`) revealed **17 compiled-in `0x300`-byte `RXLM` static register tables** (header magic `0x537300B7` at `+0x18`, populated by `rxlm_program_rxfe` at `d4_clade.elf @ 0xD4344BE4`).

**Live `AT+CFUN=1` ONLINE Verification:** Executing `cellular_cfun1_online_gate.py` with full `MDM9205_RF_TRACE=1` (`MDM9205_RF_TRACE_MIN_NS=0`) captured **all 113 live RXFE MMIO accesses across 84 unique offsets** (`9 TOP + 35 WB0 + 37 NB0 + 3 BRDG`), matching **RXLM Entry 3 (`VA 0x80328A10`, `id = 0x0107`) byte-for-byte** and culminating in a live narrowband capture arm (`NB0 +0x0B4 = 0x11` -> 1536 pairs / 6144 B) **`[P]`**!

### 2.2 `RXFE_TOP_CFG` (`PA 0x04360000`, DSP VA `0xEC360000`, 4 KiB)

| Offset | PA | DSP VA | Name | Live Value(s) | Access | Proven Semantics & Bitfields | Grade |
|---:|---:|---:|---|---|---|---|---|
| `+0x000` | `0x04360000` | `0xEC360000` | `TOP_EN_000` | `W:0x1` | RW | Global RXFE clock/block enable (`bit 0 = 1` enabled; `0xD400CE24` disables only if `+0x09C[0] == 0`; `0xD400D640` tests `bit 0`) | `[P]` |
| `+0x004` | `0x04360004` | `0xEC360004` | `ADC_MUX_004` | `W:0x1` | RW | ADC-to-RXFE input enable/mux (`+0x004 + 4*adc_idx`, `bit 0`, written by `0xD4344E1C`, read by `0xD400D71C`) | `[P]` |
| `+0x018` | `0x04360018` | `0xEC360018` | `TOP_WB_STATE_018` | `W:0x0` (x2) | RW | Per-WB chain top state/reset (`+0x018 + 4*wb_idx`, `bit 0`; written `0` before WB0 enable at `0xD4344CD8` and before clear sweep at `0x80056F38`) | `[P]` |
| `+0x02C` | `0x0436002C` | `0xEC36002C` | `TOP_NB_CLEAR_02C[0..31]` | `W:0x0` (x2) | RW | Per-NB / per-bit clear array (`+0x02C + 4*idx`, `bit 0`; `0xD4344EC0` writes `nb0`, `0x80056F4C` clears pending mask bits `0..31`) | `[P]` |
| `+0x04C` | `0x0436004C` | `0xEC36004C` | `TOP_STATUS_04C` | *(static)* | RO | Top status mask `0x187` (`bits [8:7], [2:0]`, read in `0xD400D764`) | `[P]` |
| `+0x050` | `0x04360050` | `0xEC360050` | `TOP_ADC_SEL_050` | `W:0x0` | WO | Shifted ADC routing word (`val << adc_idx`, written at `0xD4344C94`) | `[P]` |
| `+0x084` | `0x04360084` | `0xEC360084` | `TOP_STATUS_084` | *(static)* | RO | Top 32-bit status word read in `0xD400D770` | `[P]` |
| `+0x090` | `0x04360090` | `0xEC360090` | `TOP_CFG_090` | `W:0x0` | RW | Top routing/clock cfg (`mask 0x61`, `0xD4344C60`, `0xD400D778`) | `[P]` |
| `+0x094` | `0x04360094` | `0xEC360094` | `TOP_CFG_094` | `W:0x0` | RW | Top routing/clock cfg (`mask 0x3C7`, `0xD4344C68`, `0xD400D784`) | `[P]` |
| `+0x098` | `0x04360098` | `0xEC360098` | `TOP_CFG_098` | `W:0x0` | WO | Top cfg word 2 (`0xD4344C70`) | `[P]` |
| `+0x09C` | `0x0436009C` | `0xEC36009C` | `TOP_CLK_MODE_09C` | `R:0x0, W:0x60C` | RW | Top clock/ADC rate mode (`11-bit` `[10:0]`, `0xD4344C78` RMW `(old & 0x1F1) \| (val & 0x60E)` -> `0x60C` for LTE/5 MHz, `0x406` for GSM/narrow; `0xD400CB78` toggles `bit 0`) | `[P]` |

### 2.3 `RXFE_WB_WB0` (`PA 0x04364000`, DSP VA `0xEC364000`, 4 KiB)

All **35 live-touched WB0 offsets** plus all resident static-audited registers (`0xD4344CA8..0xD4344E9C`, `0xD400BFA8..0xD400C358`, `rxfe_wb.yaml`):

| Offset | PA | Name | Live Value(s) | Access | Proven Semantics & Bitfields | Grade |
|---:|---:|---|---|---|---|---|
| `+0x000` | `0x04364000` | `WB_CTRL_000` | `W:0x1 -> 0x3 -> 0x1 -> 0x8D` | RW | **WB0 power/reset/enable & mailbox doorbell**: `bit 0` = CLK_EN, `bit 1` = SW_RESET pulse (`1 -> 3 -> 1`), `bit 2` = WB_EN, `bit 3` = WBDC_EN, `bit 5` = MBOX_DOORBELL (`\| 0x20` after `+0x0A4`), `bit 7` = RUN (`0x8D = 0b1000_1101`); `0xD400D45C` RMW `(old & 0x83) \| 0x44` | `[P]` |
| `+0x004` | `0x04364004` | `WB_MODE_004` | `W:0x0` | WO | WB0 mode/path select (`0` in RXLM init, `2` in `rflm_rf_request.c:429`) | `[P]` |
| `+0x008` | `0x04364008` | `WB_STATUS_008` | `R:0x0` | RO | WB0 status (`bits [2:0]`, `bit 2` = PORT_BUSY in `0x80056FF8`; read `& 7` in `0xD400D374`) | `[P]` |
| `+0x00C` | `0x0436400C` | `WB_CTX_BASE_00C` | `W:0x0` | RW | WB0 context/offset (`0` in RXLM init; `hw_ctx*0x20+0x280` in `rflm_rf_request.c:427`) | `[P]` |
| `+0x010` | `0x04364010` | `WB_STAT_010` | *(static)* | RO | Masked `0x07007FFF` in `0xD400D388` & `0xD400D7C8` | `[P]` |
| `+0x018` | `0x04364018` | `WB_DCOC_CFG_018` | `W:0x0` (x2) | RW | WBDC / ADC front-end cfg (`bits [4:0]`; `0xD400BFB0` RMW `bit 0` EN, `bit 1` mode, preserves `[4:2]`; `rflm_rf_request` writes `3`) | `[P]` |
| `+0x01C` | `0x0436401C` | `WB_DCOC_GAIN_01C` | `W:0x0` | WO | WBDC loop/step gain (`0` in RXLM init; `0x30` in `rflm_rf_request`) | `[P]` |
| `+0x020` | `0x04364020` | `WB_DCOC_EST_I_020` | `W:0x0` | RW | WBDC accumulator/mask (`0` in RXLM init; `0x7FF` in `rflm_rf_request`; read in `0xD400D7E0`) | `[P]` |
| `+0x024` | `0x04364024` | `WB_DCOC_EST_Q_024` | `W:0x0` | WO | WBDC accumulator/mask (`0` in RXLM init; `0xFFF` in `rflm_rf_request`) | `[P]` |
| `+0x028` | `0x04364028` | `WB_POWER_028` | `W:0x0` | RW | WB0 power/threshold (`0` in RXLM init; QEMU `mdm9205_rf_subsys.h` returns measured mean power `[I]`) | `[P]`/`[I]` |
| `+0x02C` | `0x0436402C` | `WB_STATUS_02C` | *(static)* | RO | Status word read 4x per submit (`rflm_rf_request.c:144`) | `[P]` |
| `+0x034` | `0x04364034` | `WB_MEAS_034` | *(static)* | RO | WB measurement base value (`rflm_rf_request.c:140`, reduced by scaled `+0x70² + +0x74²`) | `[P]` |
| `+0x038` | `0x04364038` | `WB_DECIM_CFG_038` | `W:0x1345` | RW | **WB0 decimation & power/WBDC mode**: `0xD400C1D4..C1FC` packs `bit 0`=EN, `bit 1`=mode, `bit 3`=flag, `bits [8:5]`=4b shift/decim, `bits [12:9]`=4b stage (<=13), `bit 13`=sel, `bits [25:14]`=12b coeff (`0x1345` for LTE, `0x0891` for GSM!) | `[P]` |
| `+0x03C` | `0x0436403C` | `WB_CMD_03C` | `W:0x80` | WO | **WB0 command / sample-path trigger**: `0x80` = RXLM/sample-path init, `0x45` = sample-path START, `0x44` = sample-path STOP, `0x10`/`0x20` = update strobe (`0xD400C2DC/C304`), `0x1/0x2/0x4/0x8` = WBDC update (`0xD400C23C..C268`) | `[P]` |
| `+0x040` | `0x04364040` | `WB_CMD_EN_040` | `W:0x0` | WO | Sample-path command enable (`1` around `0x45`/`0x44`; `r3` param in `0xD400C238`) | `[P]` |
| `+0x044` | `0x04364044` | `WB_CMD_ARG_044` | `W:0x0` | WO | Sample-path command argument (`0xA01` on START `0x45`, `0` on STOP `0x44`; `r4` in `0xD400C250`) | `[P]` |
| `+0x048..+0x054` | `0x04364048..54` | `WB_DCOC_VAL_048..054` | `W:0x0` (x4) | WO | WBDC/IQMC initial offsets (`+0x48` = `r2+0x10`, `+0x4C` = `r2+0x14` in `0xD400C2D4/C2FC`) | `[P]` |
| `+0x058..+0x05C` | `0x04364058..5C` | `WB_MEAS_ADDR_LO/HI` | *(static)* | RO | 64-bit measurement/NCO snapshot address (`nco_task.c:641`) | `[P]` |
| `+0x068..+0x06C` | `0x04364068..6C` | `WB_FILT_068..06C` | `W:0x0` (x2) | WO | WB0 filter/gain words (`r2+0x30`, `r2+0x34` in `0xD400C288/C290`) | `[P]` |
| `+0x070..+0x074` | `0x04364070..74` | `WB_MEAS_A/B_070..074` | *(static)* | RO | WB measurement I/Q components A & B (`rflm_rf_request.c:141-142`) | `[P]` |
| `+0x080..+0x084` | `0x04364080..84` | `WB_IQMC_080..084` | `W:0x0` (x2) | WO | WB0 IQ mismatch / filter params (`r2+0x48`, `r2+0x4C` in `0xD400C298/C2A0`) | `[P]` |
| `+0x088` | `0x04364088` | `WB_PARAM_CTRL_088` | `W:0x00134000` | RW | **WB0 resampler / parameter index control**: `[20:14]` = 7-bit `PARAM_INDEX` (`RMW (old & 0x203FFF) \| ((idx & 0x7F) << 14)` in `sample_path.c:135`; RXLM profiles set `0x1A8000 / 0x180000 / 0x134000 / 0x0C0000` = resampler rate/index!) | `[P]` |
| `+0x08C` | `0x0436408C` | `WB_PARAM_VALUE_08C` | `W:0xA95A95A9` | WO | **WB0 resampler phase / parameter value**: paired with `+0x088` (`0x35576F11 / 0x544877BB / 0xA95A95A9 / 0xFFFFFFFF` across RXLM BW profiles = 32-bit fractional resampler/NCO step!) | `[P]` |
| `+0x090` | `0x04364090` | `WB_PARAM_CMD_090` | `W:0x2` | WO | Parameter command / WB read-gate trigger (`1` = extra at `+0x098`, `2` = commit/no-extra, `0x10` = pre-poll measurement gate `0x80094EEC`) | `[P]` |
| `+0x098` | `0x04364098` | `WB_PARAM_EXTRA_098` | `W:0x0` | WO | Optional extra parameter word (`sample_path.c:145`) | `[P]` |
| `+0x09C..+0x0A0` | `0x0436409C..A0` | `WB_DESC_FLAGS/W1` | *(static)* | RO | Descriptor flags `[6:0]` (`& 0x7F`) and word 1 (`sample_path.c:913-915`) | `[P]` |
| `+0x0A4` | `0x043640A4` | `WB_MBOX_DATA_0A4` | `W:0x0` | WO | One-word WB mailbox payload (followed by `WB_CTRL_000 \|= 0x20`, `ipc_ring.c:310`) | `[P]` |
| `+0x0A8` | `0x043640A8` | `WB_DCOC_BW_0A8` | `W:0x0002FFFF` (x2) | RW | WB0 DCOC/status mask (written `0x2FFFF` by RXLM init & post-init; read in `rflm_rf_request.c:426`) | `[P]` |
| `+0x0B4` | `0x043640B4` | `WB_ROT_CFG_0B4` | `W:0x35` | WO | WB0 rotator/DCOC config (`0x35` in RXLM Entry 3; `0xD4344DB0`) | `[P]` |
| `+0x0B8` | `0x043640B8` | `WB_WBPWR_LEN_0B8` | `W:0x0C00` | RW | WB0 power/NOTCH window (`0x0C00` = 3072; `0xD400C350` writes `0x400` or `[9:0]` in runtime update!) | `[P]` |
| `+0x0BC` | `0x043640BC` | `WB_WBPWR_CFG_0BC` | `W:0x03000000` | WO | WB0 power/NOTCH dual 13-bit config (`0xD400C318` packs `r3[12:0] << 13 \| r4[12:0]`, `0x03000000` in RXLM init) | `[P]` |
| `+0x0C4` | `0x043640C4` | `WB_WBPWR_CMD_0C4` | `W:0x2` | WO | WB0 power/NOTCH commit command (`1` with `+0x0C8`, `2` without; `0xD400C358`) | `[P]` |
| `+0x0C8` | `0x043640C8` | `WB_WBPWR_EXTRA_0C8` | `W:0x0` | WO | WB0 power/NOTCH extra word (`0xD400C344`) | `[P]` |
| `+0x0CC/+0x0D0/+0x0E4` | `0x043640CC..E4` | `WB_PWR_TBL_0CC/D0/E4` | `W:0x0, R:0x0` | RW | 3-word per-power-index / AGC threshold triple (`rflm_rf_request.c:403-405`, `0xD4344E8C..E9C`) | `[P]` |

### 2.4 `RXFE_NB_NB0` (`PA 0x04370000`) & `RXFE_NB_NB1` (`PA 0x04371000`, stride `0x1000`)

Only **NB0 (`chain = 0`)** and **NB1 (`chain = 1`)** are implemented (`0x04372000+` is absent from BaseMap). All **37 live-touched NB0 offsets** plus static-audited registers (`0xD4344EC4..0xD43451D4`, `0xD400C054..0xD400CE10`, `rxfe_nb.yaml`):

| Offset | NB0 PA | Name | Live Value(s) | Access | Proven Semantics & Bitfields | Grade |
|---:|---:|---|---|---|---|---|
| `+0x000` | `0x04370000` | `NB_CTRL_000` | `W:0x1 -> 0x3 -> 0x1 -> 0x5` | RW | **NB chain clock/reset/enable**: `bit 0` = CLK_EN, `bit 1` = SW_RESET pulse (`1 -> 3 -> 1`, 16-NOP wait in `0xD400CDD4`), `bit 2` = CHAIN_EN (`0x5 = 0b101`) | `[P]` |
| `+0x004` | `0x04370004` | `NB_SRC_SEL_004` | `W:0x2` | RW | NB input source / WB0 routing mux (`2` in RXLM init; `0xD4344F20`) | `[P]` |
| `+0x008` | `0x04370008` | `NB_STATUS_008` | *(static)* | RO | NB chain status low 3 bits (`& 7` read at `0xD400D3B4`) | `[P]` |
| `+0x00C` | `0x0437000C` | `NB_CFG_00C` | `W:0x0` | WO | NB chain auxiliary config (`0xD4344F18`) | `[P]` |
| `+0x014` | `0x04370014` | `NB_CH_CFG_014` | `W:0x1C00` | RW | **NB sample/capture config**: `bits [9:0]` = cfg (`0xD400C3EC`), `bit 10` (`0x400`) = capture/update trigger (`0xD400C3B0`), `bit 11` (`0x800`) cleared (`& 0xF7FF`) on sample-path arm, `bit 12` (`0x1000`) cleared (`& 0xEFFF`) on arm / set on power-up, `bit 27` (`0x8000000`) tested post-power-up | `[P]` |
| `+0x018` | `0x04370018` | `NB_CH_MODE_018` | `W:0x0` (x2) | RW | Transfer width / sample mode (`0` init, `4` = 4-word short mode, `8` = 8-word RF capture mode; `1`/`2` in `0xD400C3D4`) | `[P]` |
| `+0x01C` | `0x0437001C` | `NB_CH_EXTRA_01C` | `W:0x0` | WO | Auxiliary sample-path word (`r2+#0x8` in `0xD400C3C8`, `0xD4345000`) | `[P]` |
| `+0x020` | `0x04370020` | `NB_CH_BUF_CFG_020` | `W:0x0` | RW | Short-form capture buffer length / base (`sample_path.c:111`, `0xD434504C`) | `[P]` |
| `+0x024` | `0x04370024` | `NB_CH_CFG_024` | `W:0x0` | WO | NB sample path word (`0xD4345010`) | `[P]` |
| `+0x028` | `0x04370028` | `NB_CH_POWER_028` | `W:0x0` | RW | **29-bit `[28:0]` capture DMA descriptor address** (`mask 0x1FFF_FFFF`; reconstructed as `0x80000000 \| field` in DDR `0x80000000..0x812FFFFF`; `0` on teardown; also holds scaled power on power path) | `[P]` |
| `+0x02C` | `0x0437002C` | `NB_CH_RSSI_PWR_02C` | *(model)* | RO | Measured `mean(I² + Q²)` power (`mdm9205_rf_subsys.h`) | `[I]` |
| `+0x030` | `0x04370030` | `NB_CH_STATUS_030` | *(static)* | RO | NB chain status forwarded in RF config messages (`rflm_rf_request.c:358`) | `[P]` |
| `+0x034` | `0x04370034` | `NB_CH_CTRL_034` | `R:0->W:0x3B->W:0x1983B` | RW | **NB filter/decimation & power-update control**: 3 RMW bitfields proven in `0xD4344F24..F78` & `rflm_rf_request.c:239`: `[7:0]` (mask `0xFB`, live `0x3B`), `[17:10]` (mask `0x3FC00`, live `0x19800`), `bit 18` (`0x40000`), plus power-update bits `5`, `7`, `10` | `[P]` |
| `+0x038` | `0x04370038` | `NB_CH_RSSI_DBFS_038` | *(model)* | RO | `[31:16]=peak`, `[15:0]=dBFS*10` (`mdm9205_rf_subsys.h`) | `[I]` |
| `+0x03C..+0x064` | `0x0437003C..64` | `NB_FIR_COEFF[0..10]` | `0x3DD, 0x146, 0x3DD, 0..0` | WO | **11-word NB channel FIR / decimation filter coefficient bank** (written by `loop0(#0xB)` at `0xD4344EE4..F5C` & runtime setter `0xD400C634`; symmetric 3-tap `0x3DD, 0x146, 0x3DD` in Entry 3 LTE, 11-tap in GSM!) | `[P]` |
| `+0x06C..+0x07C` | `0x0437006C..7C` | `NB_ROT_DCOC_06C..7C` | `W:0x0` (x5) | RW | NB rotator / NBDC / gain config (`+0x074` RMW `bit 0` EN, `bit 1` mode, `bits [5:3]` in `0xD400C064`, `0xD400C100`) | `[P]` |
| **`+0x080`** | **`0x04370080`** | **`NB_HAZARD_080`** | `W:0x0` (cold init) | **HAZARD** | **CRITICAL SILICON HAZARD:** Live silicon probing while running (`path_BL` §5) caused an immediate modem reset on access to `0xEC370080`! However, `rxlm_program_rxfe` (`0xD4344FA0`) writes `0` here **only during cold chain init while NB0 is in reset/config**. Bare-metal/live SDR drivers MUST NOT read/write `+0x080` outside a full RXLM cold-init sequence! | `[P]` |
| `+0x084` | `0x04370084` | `NB_ROT_CFG_084` | `W:0x0` | WO | NB rotator/DCOC word (`0xD4344FA8`) | `[P]` |
| `+0x0AC` | `0x043700AC` | `NB_SAMP_CFG_0AC` | `W:0x9` | RW | NB sample/decimation scaling (`0x9` in RXLM init, `0xD4344FB8`; RMW in `0xD400C0F4` mask `0x7F1` / `bit 3..1`) | `[P]` |
| `+0x0B0` | `0x043700B0` | `NB_CAP_CFG_0B0` | `W:0x0` | WO | Capture pre-config (`0xD4344FC8`, `0xD400A078`) | `[P]` |
| **`+0x0B4`** | **`0x043700B4`** | **`NB_CH_CAPTURE_0B4`** | **`W:0x11`** | **RW** | **NB I/Q Capture Arm**: reset `0x04` (NB0 live silicon); `0x10` = arm IQ capture (`0x300` pairs / 3 KiB per chain); `0x11` = arm normal RF path (`0x600` pairs / 6 KiB); `0x03`/`0xD4` in GSM/NB1 RXLM profiles | **`[P]`** |
| `+0x0B8..+0x0C8` | `0x043700B8..C8` | `NB_CAP_WIN_0B8..C8` | `W:0x0` (x5) | WO | NB capture window/stride/trigger config (`0xD4344FD0..FF0`) | `[P]` |
| `+0x0D4` | `0x043700D4` | `NB_CH_STATUS_0D4` | *(static)* | RO | **Per-TTI completion/status counter**: low 16 bits `[15:0]` polled every TTI (`0x80094F04`, `0x800A0288`) | `[P]` |
| `+0x0DC` | `0x043700DC` | `NB_CAP_EXTRA_0DC` | `W:0x0` | WO | NB capture extra cfg (`0xD4344FC0`) | `[P]` |

### 2.5 `RXFE_BRDG` (`PA 0x0437F000`, DSP VA `0xEC37F000`, 256 B)

Proven from the 328-byte resident submit body (`d4_clade.elf @ 0xD400D208..0xD400D350`, `path_CD`) and live `AT+CFUN=1` trace **`[P]`**:

| Offset | PA | DSP VA | Name | Reset / Live | Access | Proven Semantics | Grade |
|---:|---:|---:|---|---|---|---|---|
| `+0x000 + 8*p` | `0x0437F000/08` | `0xEC37F000/08` | `BRDG_COUNT[0..1]` | `0` | RW | Complex IQ sample pair count `[15:0]` for path `p` (`4` bytes/pair; `0x300`=3 KiB, `0x600`=6 KiB, `0x1000`=16 KiB max FTM; telemetry mask `0x3FF0FFFF`) | `[P]` |
| `+0x004 + 8*p` | `0x0437F004/0C` | `0xEC37F004/0C` | `BRDG_DMA[0..1]` | `0` | RW | 32-bit DMA destination address for path `p` (DSP VA under QuRT; PA under `MMUEN=0` `[I]`/`[U]`) | `[P]` |
| `+0x040` | `0x0437F040` | `0xEC37F040` | `BRDG_HOLD_ENABLE_040` | `0x03` / `R:3, W:2` | RW | Per-path enable/hold bitmap (`bit 0`=path 0, `bit 1`=path 1). Clear bit to hold/abort; set bit `0->1` to arm; **auto-clears on completion** (`0x00`) | `[P]` |
| `+0x044` | `0x0437F044` | `0xEC37F044` | `BRDG_STAT_044` | `0` | RO | Telemetry status (`mask 0xF`, `0xD400D2B8`) | `[P]` |
| `+0x048` | `0x0437F048` | `0xEC37F048` | `BRDG_BUSY_048` | `0x00` / `R:0x0` | RO | Per-path busy bitmap (`bits [1:0]` polled until `(mask & 3) & val == 0`; `bits [17:16]` also forwarded on TX publish) | `[P]` |
| `+0x04C` | `0x0437F04C` | `0xEC37F04C` | `BRDG_HALT_04C` | `R/W:0->1->0` | RW | Bridge halt/ack handshake observed in live `AT+CFUN=1` steps 2–10 (`0 -> 1 -> poll 0x048 -> 0`; telemetry `mask 0x3F`) | `[P]` |

---

## 3. `MEMPOOL` / Sample RAM & RXFE DMA Capture Mechanics

### 3.1 Real Silicon Capture Path vs Accelerator `MEMPOOL_PHY`

On physical MDM9205 silicon, there is **no standalone BaseMap `MEMPOOL` register block at `0x04330000`** **`[P]`**:
1. **Silicon RXFE Capture DMA (`[P]`/`[L]`)**:
   - The DSP configures `RXFE_TOP_CFG`, `RXFE_WB_WB0`, and `RXFE_NB_NBn` (via `rxlm_program_rxfe`), arms `NBn +0x0B4 = 0x10` (or `0x11`), executes the 7-step `sample_path_arm()` sequence (`NBn +0x014 &= ~0x1000`, `+0x028 = dma`, `+0x014 &= ~0x0800`, `+0x018 = 8`, `WB0 +0x040 = 1`, `+0x044 = 0xA01`, `+0x03C = 0x45`), and submits descriptors to `RXFE_BRDG` (`0x0437F000`) via the 328-byte sequence (`0xD400D208`):
     1. Read `BRDG_HOLD_ENABLE_040`, clear `mask & 3` (hold).
     2. Poll `BRDG_BUSY_048` until `(val & (mask & 3)) == 0` (up to 19 passes).
     3. For each 16-byte software descriptor `{u8 flag, u8 path, u16 pad, u32 count, u32 dma, u32 pad2}`: write `BRDG_COUNT[path] = count`, `BRDG_DMA[path] = dma`.
     4. Write `BRDG_HOLD_ENABLE_040 = held | (bitmap & mask)` (arm).
   - **No hardware descriptor ring / wrap bit exists in `RXFE_BRDG`**: the 16-byte descriptor array is flattened in CPU software (`loop0` at `0xD400D300`). Continuous streaming requires re-submitting `RXFE_BRDG` on every `rxfe_wrt_trig0_irq` (L2VIC 140) or TTI boundary, ping-ponging `dma` across slots in DDR or SMEM (`SMEM+0x25E10` = `PA 0x81E77E10` / `DSP VA 0xEC525E10`).
   - **On-chip Demback Sample/LLR SRAMs (`[P]`)**: `DB_BUF` (`PA 0x04344000`, 16 KiB), `DECOB` (`PA 0x04350500`, 32 KiB), and `DB_BUF_PAGE` (`PA 0x0435C000`, 16 KiB) sit inside `DEMBACK_TOP` and feed L1 demodulation.
2. **`MEMPOOL_PHY` Sample-RAM Aperture (`PA 0x04330000..0x0433BFFF`, DSP VA `0xEC330000`, 48 KiB) `[I]`**:
   - Claims the unallocated 48 KiB gap between `MTC_TOP` (`0x04300000..0x0432FFFF`) and `TDEC_TOP` (`0x0433C000..0x0433FFFF`) for `BG95SDR` / `mdm9205_modem_phy` DTR circular sample banks (2 RX banks `RX0`/`RX1` + 1 TX bank, each **`32,768` complex pairs = `128 KiB`**, wrap mask `0x7FFF`, `17.07 ms` at `1.92 MSa/s` or `4.26 ms` at `7.6833 MSa/s`):

| Offset from `0x04330000` | PA | Name | Access | Semantics | Grade |
|---:|---:|---|---|---|---|
| `+0x0000` | `0x04330000` | `PHY_ID_VER` | RO | `0x92050100` | `[I]` |
| `+0x0014/+0x0018` | `0x04330014/18` | `VSTMR_XO_LO / HI` | RO | 64-bit 19.2 MHz XO tick snapshot | `[I]` |
| `+0x001C/+0x0020` | `0x0433001C/20` | `VSTMR_SFN_SF / SUB_TS` | RO | `[15:4]=SFN[9:0]`, `[3:0]=subframe`; `sub_ts` in `0..30719` | `[I]` |
| `+0x0100` | `0x04330100` | `MP_CTRL` | RW | `bit 0`=RST_RX, `bit 1`=RST_TX, `bit 2`=digital TX->RX LOOPBACK | `[I]` |
| `+0x0104` | `0x04330104` | `MP_BANK_SEL` | RW | Active RX bank (`0`=NB0, `1`=NB1) for `MP_RX_DATA_PORT` | `[I]` |
| `+0x0108` | `0x04330108` | `MP_SAMPLE_RATE` | RW | Configured sample rate in Hz (default `1,920,000`; `7,683,300` for 5 MHz RXFE) | `[I]` |
| `+0x010C/+0x110/+0x114` | `0x0433010C..14` | `MP_RX0_{WR_PTR,RD_PTR,LEVEL}` | RO/RW/RO | Bank 0 ring write idx, read idx (`0..32767`), unread pair count (`0..32768`) | `[I]` |
| `+0x0118/+0x11C/+0x120` | `0x04330118..20` | `MP_RX1_{WR_PTR,RD_PTR,LEVEL}` | RO/RW/RO | Bank 1 ring pointers & fill level | `[I]` |
| `+0x0124/+0x128/+0x12C` | `0x04330124..2C` | `MP_TX_{WR_PTR,RD_PTR,LEVEL}` | RW/RO/RO | TX ring pointers & fill level | `[I]` |
| `+0x0130/+0x0134` | `0x04330130/34` | `MP_RSSI_{DBFS,DBM}_X10` | RO | Live RX power in `0.1 dBFS` / `0.1 dBm` | `[I]` |
| `+0x0138/+0x013C` | `0x04330138/3C` | `MP_{RX_OVERFLOW,TX_UNDERFLOW}` | RO | Cumulative sample drop / underrun counters | `[I]` |
| `+0x0140` | `0x04330140` | `MP_RX_DATA_PORT` | RO | Pop one packed 32-bit `CS16` word `(Q[31:16] \| I[15:0])` from selected RX bank | `[I]` |
| `+0x0144` | `0x04330144` | `MP_TX_DATA_PORT` | WO | Push one packed 32-bit `CS16` word `(Q[31:16] \| I[15:0])` into TX bank | `[I]` |
| `+0x0150/+0x0154` | `0x04330150/54` | `MP_ALIGN_{SFN,SF}` | RO | VSTMR SFN (`0..1023`) and subframe (`0..9`) of latest RX write | `[I]` |

### 3.2 Exact Sample Word Packing Format & Conversion to SoapySDR `CS16`

| Format | Raw Word / Byte Layout | Conversion to SoapySDR `CS16` `(i16 I, i16 Q)` | Grade | Evidence |
|---|---|---|---|---|
| **Native Silicon `CS16` (`16SC`, `FMT_16SC = 1`)** | 32-bit LE word: **`Q[31:16] \| I[15:0]`** (`[I_lo, I_hi, Q_lo, Q_hi]` in memory, 4 B/pair) | `I = (word & 0xFFFF) as i16`, `Q = (word >> 16) as i16` (identity!) | **`[P]`** | Live silicon `b29` (`buf0=0x80538A10`): `0xFF44FEF1` = `I=-271 (0xFEF1), Q=-188 (0xFF44)` (`path_CF` §3.15, `path_AK` §4) |
| **Swapped `Q\|I` (`iq_swap_flag = 1`)** | 32-bit LE word: **`I[31:16] \| Q[15:0]`** | `I = (word >> 16) as i16`, `Q = (word & 0xFFFF) as i16` | **`[P]`** | `rflm_capture.c:141,235` (`iq_swap_flag` swaps I/Q buffers on HVX unpack) |
| **Wire `CS8` (`FMT_CS8 = 3`)** | 2 bytes/pair: `[I8, Q8]` (2 pairs per u32: `[I0, Q0, I1, Q1]`) | `I = (i8 as i16) << 8`, `Q = (q8 as i16) << 8` (never `* 257`, `path_DC_cs8` §0) | **`[P]`** | `path_DC_cs8_wire_format.md` §1.3 (`q = (v >> 8) as i8`, 74k pair vector) |
| **Packed 20-bit (`SC10`, 10-bit I + 10-bit Q)** | 20-bit packed word: `Q[19:10] \| I[9:0]` (two's complement 10-bit, stored in `[19:0]` of 32-bit word) | Sign-extend 10b -> `i16`, left-shift by 6 (`(raw << 6)` after sign-ext) for full-scale `CS16` | `[I]` | Qualcomm DTR/MEMPOOL narrow-bitwidth packing helper |
| **Packed 24-bit (`SC12`, 12-bit I + 12-bit Q)** | 24-bit packed word: `Q[23:12] \| I[11:0]` (two's complement 12-bit, stored in `[23:0]` of 32-bit word) | Sign-extend 12b -> `i16`, left-shift by 4 for full-scale `CS16` | `[I]` | Qualcomm 12-bit ADC/MEMPOOL packing helper |

* **Transport Rate Reality (`[P]`):** Native RXFE 5 MHz path delivers **`7.6833 MSa/s ± 0.005`** (`30.73 MB/s` as `CS16`, exceeding single-lane A7 ring consumer `25.51 MB/s`). Honest lossless baselines: **`decim=1` `CS16` (`3.8417 MSa/s`, `15.36 MB/s`)** or **DSP-packed `CS8` (`7.6833 MSa/s`, `15.36 MB/s`)**.

---

## 4. Complete `TX_TOP` (`PA 0x04380000`, 64 KiB) & `DACC` (`PA 0x041B2000`) TX Playback Path

### 4.1 `TX_TOP` Sub-Block Register Map (All Proven D4 + Live `AT+CFUN=1` Offsets)

Proven from `d4_clade.elf` (`txc_mem_write 0xD4339A6C`, `txlm_program_tx 0xD43456BC`, `txc_trigger 0xD4000928..0xD4000A08`, `txlm_generate_reg_dump 0xD400B3C0`), `qdsp6sw.elf` (`rflm_ccs_slot.c`, `lte_ml1_ulm_rfmgr_if.c`), and the **24 live `TX_TOP` accesses** during `AT+CFUN=1`:

| Sub-Block | Offset from `0x04380000` | PA | Name | Access | Proven Semantics & Bitfields | Grade |
|---|---:|---:|---|---|---|---|
| **`TX`** | `+0x0000` | `0x04380000` | `TX_TOP_EN_000` | RW | Global TX top clock/enable (`bit 0 = 1` enabled; checked/set before `TXC_MEM` CPU access in `0xD4339A7C..A8C`) | `[P]` |
| `TX` | `+0x0004/+0x000C` | `0x04380004/0C` | `TX_CFG_004 / 00C` | RW | TX top cfg (`0xD43457E8`, masked RMW at `0xD4345848`) | `[P]` |
| `TX` | `+0x0010` | `0x04380010` | `TX_ACTIVE_CH_ATTR_010` | WO | Active channel attribute `[7:0]` (`clade.c:187`, `0xD43457F0`) | `[P]` |
| `TX` | `+0x0018/+0x001C` | `0x04380018/1C` | `TX_CELL_SLOT_018[0..1]` | RO | Per-cell slot byte `[7:0]` (`0x80086E30`) | `[P]` |
| **`TX`** | **`+0x0030`** | **`0x04380030`** | **`TX_MEM_ACCESS_030`** | **RW** | **`TXC_MEM` CPU-access gate**: `0xD4339AC0..AF8` saves `bits [1:0]`, writes **`(old & 0x18) \| 0x3`** to open CPU write access to `TXC_MEM`, then restores `[1:0]`! | **`[P]`** |
| `TX` | `+0x0038/+0x003C` | `0x04380038/3C` | `TX_CFG_038 / 03C` | RW | TX chain cfg (`0xD43457A8..C4`, preserves `bit 2` on `+0x38`) | `[P]` |
| `TX` | `+0x0090` | `0x04380090` | `TX_MODE_090` | WO | TX mode `[8:5]` (`(val << 5) & 0x1E0`, `0xD400B3AC`) | `[P]` |
| `TX` | `+0x00BC` | `0x043800BC` | `TX_CFG_0BC` | RW | TX cfg (`0xD43457DC`, preserves `bit 0`) | `[P]` |
| `TX` | `+0x00C8/+0x00CC` | `0x043800C8/CC` | `TX_CTRL_0C8 / 0CC` | RW | TX publish run/idle (`9` = publish, `0` = idle/mute in `rflm_ccs_slot.c:7322`; RMW in `0xD4345864/87C`) | `[P]` |
| **`TX_MEM`** | **`+0x2000..+0x2FFF`** | **`0x04382000`** | **`TX_MEM[0..1023]`** | **RW** | **4 KiB TX IQ sample memory window** (1024 `CS16` pairs; read at `0xD400B67C`) | **`[P]`** |
| `TX_BRDG` | `+0x3000 + 8*n` | `0x04383000/08` | `TXD_BUFFER_ID[0..1]` | RW | Descriptor slot `n` buffer ID `[17:0]` (`rflm_ccs_slot.c:7296`, `0xD400BDC0`) | `[P]` |
| `TX_BRDG` | `+0x3004 + 8*n` | `0x04383004/0C` | `TXD_BUS_ADDR[0..1]` | WO | Descriptor slot `n` 32-bit bus address (`rflm_ccs_slot.c:7311`) | `[P]` |
| `TX_BRDG` | `+0x3010/+0x3014` | `0x04383010/14` | `TXD_STATUS[0..1]` | RW | **Live `AT+CFUN=1` (`W:0x0` x2)**: descriptor valid flag (`1` = valid, read-clear `0` on commit) | `[P]` |
| `TX_BRDG` | `+0x3020` | `0x04383020` | `TX_BRDG_CFG_020` | WO | **Live `AT+CFUN=1` (`W:0x0` x2)**: bridge cfg (`0xD400B3B4`) | `[P]` |
| `TX_BRDG` | `+0x3028` | `0x04383028` | `TX_BRDG_STATUS_028` | RO | **Live `AT+CFUN=1` (`R:0x0` x2)**: TX bridge status `[2:0]` (`& 7` polled idle alongside `DEMBACK_BRDG+0x94`) | `[P]` |
| `TX_BRDG` | `+0x302C` | `0x0438302C` | `TX_BRDG_ACK_02C` | RW | **Live `AT+CFUN=1` (`0 -> 7 -> 0` x2)**: TX bridge halt/ack latch (`7` = all 3 bits, then `0`; `0xD400B05C`, `rflm_ccs_slot.c:7468`) | `[P]` |
| `TX_BRDG` | `+0x3034 + 4*n` | `0x04383034/38` | `TXD_LENGTH[0..1]` | WO | Descriptor slot `n` payload length in bytes `[17:0]` (`rflm_ccs_slot.c:7319`) | `[P]` |
| `TXC_A0` | `+0x4000/+0x4004/+0x4008` | `0x04384000..08` | `TXC_CTRL_000 / SLOT_004 / CFG_008` | RW | TXC chain A0 ctrl, current slot (`+0x04`), cfg (`0xD4345A18/A24`, `0xD43458B4`) | `[P]` |
| `TXC_A0` | `+0x4010/+0x4014` | `0x04384010/14` | `TXC_CFG_010 / 014` | RW | 11-bit `[10:0]` TXC params (`0xD400B7E8..F8`, `0xD43458BC/C4`) | `[P]` |
| `TXC_A0` | `+0x4080..+0x41B4` | `0x04384080..1B4` | `TXC_A0` datapath regs | RW | Written by `txlm_program_tx` (`0xD43458CC..A7C`): `+0x80..+0x90`, `+0xA0..+0xB4`, `+0xF0..+0x114`, `+0x138`, `+0x160..+0x194`, `+0x1A0..+0x1B8`; `+0x1B4[19:0]` status read in `0xD40009C0` | `[P]` |
| **`TXC_A0`** | **`+0x41C0`** | **`0x043841C0`** | **`TXC_TRIG_1C0`** | **RW** | **TX Chain A0 Burst Trigger**: `0xD4000930..944` writes `+0x1C8 = w1`, `+0x1CC = w2`, then **`+0x1C0 = 1`** to fire burst! `0xD4000964` writes `0` to `+0x1C0` & `+0x1F0` to mute/stop! | **`[P]`** |
| `TXC_A0` | `+0x41C4..+0x41CC` | `0x043841C4..CC` | `TXC_DESC_1C4 / 1C8 / 1CC` | WO | Burst descriptor words written immediately before `TXC_TRIG_1C0 = 1` (`0xD400093C/944/A08`) | `[P]` |
| **`TXC_A0`** | **`+0x41D0`** | **`0x043841D0`** | **`TXC_DONE_1D0`** | **RO** | **TX Burst Done Poll**: `0xD40009A8..9B0` polls `bit 0` (`tstbit(r2, #0)`) until set, then snapshots `+0x1B4[19:0]` & `UNIV_STMR +0x008[26:0]`! | **`[P]`** |
| `TXC_A0` | `+0x41F0/+0x41F4` | `0x043841F0/F4` | `TXC_ENTITY_1F0 / ENABLE_1F4` | RW | Entity ID (`[3:0] = 6` in `rflm_ccs_slot.c:7366`, `[7:4]` in `0xD4000984`, `0` on mute) & chain enable (`bit 0 = 1` start, `0` mute) | `[P]` |
| `TXR_A0` | `+0x5000..+0x5050` | `0x04385000..50` | `TXR_A0` DPD/upsampler regs | RW | 13 registers written by `txlm_program_tx` (`0xD4345AA0..B00`: `+0x00, +0x08..+0x18, +0x1C..+0x24, +0x38..+0x40, +0x50`); `+0x00C` status (`rflm_tick.c:112`); `+0x040[3:2]` RMW (`0xD400B378`) | `[P]` |
| **`TXC_MEM`** | **`+0x8000..+0x9DFF`** | **`0x04388000`** | **`TXC_MEM` (7.5 KiB)** | **RW** | **TX waveform / PRACH sample RAM**: organized as **`1 KiB` banks (`bank << 10`, max `0x100` 32-bit words/bank, `7.5` banks)**; CPU writes require `TX_TOP_EN_000=1` & `TX_MEM_ACCESS_030[1:0]=3` (`0xD4339A6C`)! | **`[P]`** |
| `O_TX_*_TS_TRIF` | `+0xA200..+0xAEFF` | `0x0438A200..EFF` | `WMORE` / `ENC` / `MOD` | WO | Write-only per-subframe UL shadow mirrors (`+0xA300` 23w, `+0xA700` 6w, `+0xA900` 23w, `+0xA9EC` 19w, `+0xAD00` `CONST_0xB[23:20]`, `+0xAE00/04`) | `[P]` |

### 4.2 `MSS_TXDAC_COMP` (`DACC`, `PA 0x041B2000`, DSP VA `0xEC1B2000`, 4 KiB)

Proven from `d4_clade.elf` (`0xD400BCC4`, `0xD4345800..830`, `0xD4345B20..B38`, `0xD4345C28..CEC`) **`[P]`**:

| Offset | PA | Name | Access | Proven Semantics | Grade |
|---:|---:|---|---|---|---|
| `+0x000` | `0x041B2000` | `DACC_CTRL_000` | RW | DAC enable & calibration control (`0xD400BCD0` mask `0xC8ED`; `0xD4345818` RMW `(old & 0xC00D) \| (val & 0x8E0)`) | `[P]` |
| `+0x004` | `0x041B2004` | `DACC_STATUS_004` | RW | Calibration status (`bit 0` read at `0xD400BCD8`; cleared `0` at `0xD4345C64` after `0xEC1811F8 = 1`) | `[P]` |
| `+0x00C` | `0x041B200C` | `DACC_CFG_00C` | WO | DAC config word (`0xD4345830`) | `[P]` |
| `+0x010/+0x014/+0x018` | `0x041B2010..18` | `DACC_CAL_010 / 014 / 018` | RW | DAC I/Q DC & gain calibration words (`0xD4345B28..B38`, `+0x010` read at `0xD4345CC8`) | `[P]` |
| `+0x400..+0x7FF` | `0x041B2400` | `DAC_REGARRAY_0` | RW | DAC calibration coefficient register array (BaseMap row 20) | `[P]` |

### 4.3 Mandatory TX Hardware & Software Safety Interlocks

Because `TX_TOP` drives a real multi-band cellular RF transceiver (`SDR105` + `QFE` APT + `FEM` PA on RFFE1 USIDs `0x0A`/`0x0E`), **`BG95SDR` enforces fail-safe RX-only defaults**:
1. **Default Muted State**: `TX_TOP_EN_000 = 0`, `TXC_ENABLE_1F4 = 0`, `TXC_TRIG_1C0 = 0`, `TXC_ENTITY_1F0 = 0`, `TX_CTRL_0C8 = 0`, `DACC_CTRL_000 = 0`, `MSS_MODEM_CLK.TXDAC_CLK_EN (0x041811F8) = 0`.
2. **PA Bias OFF by Default**: Neither `QFE` (RFFE1 USID `0x0A`) nor `FEM` (RFFE1 USID `0x0E`) PA bias/enable scripts are issued unless the host explicitly authorizes RF emission with an explicit arming token and verified licensed/dummy-load frequency band.
3. **Two-Step Software Arming**: `TxBurstWriter` in [`rxfe_tx_silicon.rs`](../rf/src/rxfe_tx_silicon.rs) rejects every TX burst write and trigger with `SiliconError::TxMuted` unless explicitly armed via `TxSafetyInterlock::arm_tx(explicit_confirm, pa_bias_allowed)` and validates burst length (`<= 1024` pairs for `TX_MEM`, `<= 256` pairs/bank for `TXC_MEM`) before touching `TXC_TRIG_1C0`.
4. **Emergency Mute (`emergency_mute()`)**: Single-call teardown writing `0` to `TXC_TRIG_1C0`, `TXC_ENABLE_1F4`, `TXC_ENTITY_1F0`, `TX_CTRL_0C8`, `TX_TOP_EN_000`, `DACC_CTRL_000`, and `TXDAC_CLK_EN`.

---

## 5. `UNIV_STMR` (`PA 0x04328800`) & `VSTMR` Timestamp Synchronization

### 5.1 Hardware Timebase Registers (`[P]`)

| Block | PA | DSP VA | Offset | Name | Access | Proven Semantics | Grade |
|---|---:|---:|---:|---|---|---|---|
| `UNIV_STMR` | `0x04328808` | `0xEC328808` | `+0x008` | `STMR_CNT27_008` | RO | 27-bit `[26:0]` 19.2 MHz counter (sampled at port alloc & `TXC_DONE_1D0` `0xD40009CC`) | `[P]` |
| `UNIV_STMR` | `0x04328888` | `0xEC328888` | `+0x088` | `STMR_CH_VALID_088[ch]` | RW | Per-channel valid flag (`= 1`, `clade.c:190`, `txlm_program_tx 0xD434570C`) | `[P]` |
| `UNIV_STMR` | `0x04328890` | `0xEC328890` | `+0x090` | `STMR_CH_CODE_090[ch]` | RW | Per-channel 22-bit channel code (`& 0x3FFFFF`) | `[P]` |
| `UNIV_STMR` | `0x043288D0` | `0xEC3288D0` | `+0x0D0` | `STMR_CH_CNT_0D0[cell]` | RO | Per-cell 22-bit counter (`& 0x3FFFFF`) | `[P]` |
| `UNIV_STMR` | `0x04328980` | `0xEC328980` | `+0x180` | `STMR_TIME32_180` | RO/RW | 32-bit 19.2 MHz timestamp sampled by LTE L1 (`lte_ml1_tti.c:1386`, `0xD4344C44`) | `[P]` |
| `UNIV_STMR` | `0x043289A0` | `0xEC3289A0` | `+0x1A0` | `STMR_MODE_1A0[cell]` | WO | Per-cell subframe mode word (`0xD4344C50`) | `[P]` |
| `UNIV_STMR` | `0x04328B00` | `0xEC328B00` | `+0x300` | `STMR_PACK24_300` | RO | **24-bit `[23:0]` packed sample timestamp** (hottest STMR reg: 26 main / 138 D4 sites; feeds `0xEA60` wrap math; forwarded in sample-path IPC `sample_path.c:508,916`) | `[P]` |
| `UNIV_STMR` | `0x04328B04` | `0xEC328B04` | `+0x304` | `STMR_SRC_304[0..31]` | RW | 32-word per-source status (`bits [30:24]` consumed by `0xD43C7D00`) | `[P]` |
| `QTMR_F0_0` | `0x04121000` | `0xEC121000` | `+0x000/+0x004` | `CNTPCT_LO / HI` | RO | 56-bit 19.2 MHz monotonic counter (`0x80059A30`: read HI, LO, re-read HI `[23:0]`, retry until equal) | `[P]` |

### 5.2 Exact Sample-Boundary & LTE/SoapySDR Timestamp Equations (`[P]`/`[I]`)

With $f_{\text{XO}} = 19.2\text{ MHz}$ (`52.0833 ns` per tick):
- **LTE / Cat-M1 / NB-IoT Grid** (`mdm9205_vstmr.h`):
  - $1\text{ ms TTI (subframe)} = 19{,}200\text{ XO ticks} = 30{,}720\ T_s\ (30.72\text{ MHz})$
  - $10\text{ ms radio frame} = 192{,}000\text{ XO ticks}$ (`SFN = (tti / 10) % 1024`, `H-SFN = (tti / 10240) % 1024`, `subframe = tti % 10`)
  - $\text{sub\_ts} = \lfloor (\text{xo\_ticks} \bmod 19200) \times 30720 / 19200 \rfloor = \lfloor (\text{sub\_xo} \times 8) / 5 \rfloor \in [0, 30719]$
- **RXFE Capture Boundary Alignment**:
  - At native `7.68 MSa/s` (`fs_nom = 7,680,000 Hz`): **1 complex pair = `2.5` XO ticks** (`10` XO ticks = `4` pairs); one `0x300` (768-pair) capture = **`1,920` XO ticks (`100.0 µs`)**; one `0x600` (1536-pair) capture = **`3,840` XO ticks (`200.0 µs`)**; one `0x1000` (4096-pair) capture = **`10,240` XO ticks (`533.33 µs`)**.
  - At `1.92 MSa/s` (Cat-M1/NB1 `MEMPOOL_PHY` rate): **1 complex pair = `10` XO ticks** (`1920` pairs = 1 exact `1 ms` subframe = `19,200` XO ticks).
  - **SoapySDR `timeNs`**: $\text{timeNs} = \lfloor \text{xo\_ticks} / 19{,}200{,}000 \rfloor \times 10^9 + \lfloor (\text{xo\_ticks} \bmod 19{,}200{,}000) \times 10^9 / 19{,}200{,}000 \rfloor$ (overflow-free 64-bit split).

---

## 6. L2VIC Modem RF/PHY Interrupt Vector Summary (`qdsp6sw.elf` `0x80333844`) `[P]`

| L2VIC IRQ | Hex | Signal Name | Block | Trigger Role |
|---:|---:|---|---|---|
| 24 | `0x018` | `rxfe_wbpwr0_irq` | `RXFE_WB_WB0` | WB0 power measurement ready |
| 27–29, 31, 209 | `0x01B..0x0D1` | `ccs_swi_irq[0..3,misc]` | `CCS CONTROL` | CCS M3 -> DSP IPC / TQ0 completion |
| 60–61 | `0x03C..0x03D` | `vfr_irq_mux_out[0..1]` | `VFR` | Virtual Frame Reference 10/20 ms frame tick |
| 140, 146 | `0x08C, 0x092` | `rxfe_wrt_trig[0..1]_irq` | `RXFE_NB_NB0/1` | NB0/NB1 sample-capture DMA write trigger |
| 147, 153 | `0x093, 0x099` | `rxfe_nbpwr[0..1]_irq` | `RXFE_NB_NB0/1` | NB0/NB1 power / RSSI ready |
| 156–159 | `0x09C..0x09F` | `tx_{error,axi_wr_done,debug,ahb_err}_irq` | `TX_TOP` | TX error, AXI burst-write done (`157`), debug, AHB error |
| 163 | `0x0A3` | `tx_axi_reader_0_done_irq` | `TX_TOP` | TX AXI reader channel 0 complete |
| 164–167 | `0x0A4..0x0A7` | `rxfe_spare[0..3]_irq` | `RXFE` | RXFE auxiliary/spare triggers |
| 188, 192 | `0x0BC, 0x0C0` | `demback_cchp_done`, `tdec_evt_irq` | `DEMBACK` / `TDEC` | Viterbi PBCH/PDCCH and Turbo/CRC completion |
| 11–13, 25–27, ... | `0x00B..0x0EC` | `stmr_evt0..stmr_evt31` | `UNIV_STMR` | 32 hardware system-timer comparator events |

---

## Appendix A. Complete Census of All 84 Live `RXFE` & 5 Live `TX_TOP` Offsets (`AT+CFUN=1` ONLINE) `[P]`

Captured directly from native `qemu-system-hexagon` executing stock `qdsp6sw.elf` + `qdsp6sw_paging.bin` (`warm_efs2_online_nand.bin`, `rfc_initialized = 1`, `MDM9205_RF_TRACE=1`, `MDM9205_RF_TX_TRACE=1`, `MDM9205_RF_TRACE_MIN_NS=0`):

- **`RXFE_TOP_CFG` (9 unique offsets, PA `0x04360000 + off`):**
  `+0x000` (`W:0x1`), `+0x004` (`W:0x1`), `+0x018` (`W:0x0` x2), `+0x02C` (`W:0x0` x2), `+0x050` (`W:0x0`), `+0x090` (`W:0x0`), `+0x094` (`W:0x0`), `+0x098` (`W:0x0`), `+0x09C` (`R:0x0, W:0x60C`).
- **`RXFE_WB_WB0` (35 unique offsets, PA `0x04364000 + off`):**
  `+0x000` (`W:0x1 -> 0x3 -> 0x1 -> 0x8D`), `+0x004` (`W:0x0`), `+0x008` (`R:0x0`), `+0x00C` (`W:0x0`), `+0x018` (`W:0x0` x2), `+0x01C` (`W:0x0`), `+0x020` (`W:0x0`), `+0x024` (`W:0x0`), `+0x028` (`W:0x0`), `+0x038` (`W:0x1345`), `+0x03C` (`W:0x80`), `+0x040` (`W:0x0`), `+0x044` (`W:0x0`), `+0x048` (`W:0x0`), `+0x04C` (`W:0x0`), `+0x050` (`W:0x0`), `+0x054` (`W:0x0`), `+0x068` (`W:0x0`), `+0x06C` (`W:0x0`), `+0x080` (`W:0x0`), `+0x084` (`W:0x0`), `+0x088` (`W:0x00134000`), `+0x08C` (`W:0xA95A95A9`), `+0x090` (`W:0x2`), `+0x098` (`W:0x0`), `+0x0A4` (`W:0x0`), `+0x0A8` (`W:0x0002FFFF` x2), `+0x0B4` (`W:0x35`), `+0x0B8` (`W:0x0C00`), `+0x0BC` (`W:0x03000000`), `+0x0C4` (`W:0x2`), `+0x0C8` (`W:0x0`), `+0x0CC` (`W:0x0, R:0x0`), `+0x0D0` (`W:0x0, R:0x0`), `+0x0E4` (`W:0x0, R:0x0`).
- **`RXFE_NB_NB0` (37 unique offsets, PA `0x04370000 + off`):**
  `+0x000` (`W:0x1 -> 0x3 -> 0x1 -> 0x5`), `+0x004` (`W:0x2`), `+0x00C` (`W:0x0`), `+0x014` (`W:0x1C00`), `+0x018` (`W:0x0` x2), `+0x01C` (`W:0x0`), `+0x020` (`W:0x0`), `+0x024` (`W:0x0`), `+0x028` (`W:0x0`), `+0x034` (`R:0 -> W:0x3B -> R:0x3B -> W:0x1983B -> R/W:0x1983B`), `+0x03C` (`W:0x3DD`), `+0x040` (`W:0x146`), `+0x044` (`W:0x3DD`), `+0x048..+0x064` (8 words `W:0x0`), `+0x06C` (`W:0x0`), `+0x070` (`W:0x0`), `+0x074` (`W:0x0` x2), `+0x078` (`W:0x0`), `+0x07C` (`W:0x0`), `+0x080` (`W:0x0` cold init — hazard on live probe!), `+0x084` (`W:0x0`), `+0x0AC` (`W:0x9`), `+0x0B0` (`W:0x0`), `+0x0B4` (`W:0x11` -> live 1536-pair / 6144 B capture arm!), `+0x0B8` (`W:0x0`), `+0x0BC` (`W:0x0`), `+0x0C0` (`W:0x0`), `+0x0C4` (`W:0x0`), `+0x0C8` (`W:0x0`), `+0x0DC` (`W:0x0`).
- **`RXFE_BRDG` (3 unique offsets, PA `0x0437F000 + off`):**
  `+0x040` (`R:0x3, W:0x2`), `+0x048` (`R:0x0`), `+0x04C` (`R:0 -> W:0 -> R:0 -> W:1 -> R:0 -> R:0 -> W:0 -> R:0`).
- **`TX_TOP` / `TX_BRDG` (5 unique offsets, 24 accesses, PA `0x04383000 + off`):**
  `+0x010` (`W:0x0` x2), `+0x014` (`W:0x0` x2), `+0x020` (`W:0x0` x2), `+0x028` (`R:0x0` x2), `+0x02C` (`0 -> 7 -> 0` halt/ack handshake x2).

