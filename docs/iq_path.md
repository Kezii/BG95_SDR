# IQ path — SDR105 → RXFE → DSP → SMEM ring → A7 → USB

Status: **design + interface freeze, 2026-11-30.** Host-side only: no device
access, no lease, no flash, no live claim. The evidence is the repo's reports,
skills and `sim/radio` model; the interfaces are in
[`../rf/`](../rf/README.md) and the firmware modules are W3 (`a7/`) and W4
(`dsp/`).

This document is the end-to-end design the parallel build codes against. It
answers four questions in order: **what the RF chain can produce** (§2), **how
the DSP gets it into the shared ring** (§3), **how the A7 carries it to USB**
(§4), and **what is actually proven** (§5) — then the milestone gates (§6). If a
claim here disagrees with a newer `reports/CURRENT_STATE.md` banner, the banner
wins; this file is dated.

Grades used everywhere: **[P]** proven by bytes/instructions, **[L]** live on
this bench, **[I]** inference with its basis stated, **[U]** unknown. Every
address has the report or spec file that carries it.

Forms (from `reports/reimpl/04_plan.md` §0): **A** = RAM payload in the stock
firmware (live-testable today), **B** = host model/sim (no device), **C** =
flashed replacement image (out of scope for the bench; the `custom_firmware/`
artifact). A milestone's state can differ per form, and does.

---

## 0. The chain in one page

```
 SDR105 transceiver ── no CPU register block ── MTC/CCS script engine
        │                                      CCS 0xEC300000, A2 0xEC320800,
        │                                      doors D1–D5 (§2.1)
        ▼
 RF request  maybe_rflm_process_rf_request 0x80071384   (one arm per message)
        │  source arm: 0xEC370014/018/028 + 0xEC36403C=0x45   (§2.3)
        ▼
 RXFE NB chain 0xEC370000 + chain*0x1000
        │  0x0B4 |= 0x10 arms the IQ capture                    (§2.4)
        ▼
 RXFE bridge 0xEC37F000:  count[path] @ +0x00/+0x08
                          dma[path]   @ +0x04/+0x0C
                          enable      @ +0x040, busy @ +0x048   (§2.3)
        │  one-shot DMA, auto-clears; 0x300 pairs = 0xC00 B per descriptor,
        │  two descriptors = D and D+0xC00 = 6 KiB per submit
        ▼
 DDR block  D = *(hw_ctx+0x264) (per boot)  or FTM buf0 (heap, per boot)  (§2.5)
        │  CPU copy (proven)  or the bridge's own DMA into SMEM (dest proven)
        ▼
 SMEM ring  PA 0x81E52000 + 0x25D10
            12-word IQRN header (0x30 used of a 0x100 page)
            64 KiB data at +0x100 = 0x25E10                         (§3.2)
        │  A7 VA 0x01980000 + off ; DSP VA (QuRT) 0xEC500000 + off
        ▼
 A7 consumer  SMEM 25.51 MB/s measured; frames IQB1 4088-byte messages
        │      (56 B header + 4032 B payload = 1008 pairs = 131.2 µs)
        ▼
 USB  stock HSU 0x202: 28.26 MB/s @ 4088 B, 29.03 borrow
      or our own DWC3 0x01A00000 + QUSB2 PHY 0x0006C000           (§4)
        ▼
 host libusb → `stream_host.py` / SoapySDR (IQB1, no fake continuity)
```

The two clocks are the design's hard part:

* the **RF clock** — one capture per RF request / FTM wake. It is not a timer
  we own: the FTM workq task drains a queue, and that drain is the capture
  (`path_CF` §3.15, `path_CZ`). Its rate is still open (§3.4).
* the **USB clock** — one 4088-byte block per ~145–160 µs on the A7
  (`path_BO` §3, `path_CK` §4). It is fast, regular and proven.

The ring absorbs the mismatch: the DSP may publish in bursts, the A7 drains at
line rate, and a full ring drops whole blocks (visible in `seq`/`overflow`),
never tears one.

**The one-paragraph verdict.** The *data* path DSP→SMEM→A7→USB is proven at
6.377 MSa/s (16SC) against a mock producer and at 28.26 MB/s on the wire; the
DSP image itself writes the ring header and a 500 ms heartbeat in the sim (M2,
§6); the *capture* path is proven into `buf0` (b29) and into the ring by CPU
copy (b32); the **producer clock and the live source are not** (`path_CX` §5).
Full-rate 16SC (30.73 MB/s) does not fit the measured one-lane transport, so the
honest product baseline is **decim=1 (3.8417 MSa/s, 15.36 MB/s)**, with 8-bit
packing as the alternative that keeps 7.6833. And a from-scratch DSP image
cannot tune the SDR105 from held bytes: the LO and the RF schedule live in the
paged driver (§2.6). That is the architectural boundary this document refuses to
hide.

---

## 1. What each module owns

| module | owner | what it must do for this path | state |
|---|---|---|---|
| `custom_firmware/rf` | W6 (this doc) | freeze the interfaces: `IqSource`, `RxfeConfig`, `Sdr105Script`, `RingProducer`/`RingConsumer`, `FormatWord`, `IqB1Header`; host tests + byte vectors | **done** (41 tests) |
| `custom_firmware/dsp/bg95-dsp` | W4 | `_start` at `0x80000000`, QTMR, SMEM ring producer, heartbeat | M1/M2 done in the sim: the image writes the IQRN header and a 16-byte heartbeat, read back by an independent host via QEMU `pmemsave` (`run_sim.sh`) |
| `custom_firmware/a7/bg95-a7` | W3 | MMU/SMEM map, ring consumer, console, (eventually) USB | MMU + ring reader + UART; no USB yet |
| `custom_firmware/pac`, `hal` | W1/W2 | MMIO views, UART/GIC/QTMR/L2VIC | scaffold |
| `custom_firmware/packaging` | W5 | MBN artifacts for `apps`/`qdsp` | scaffold |
| `docs/iq_path.md` | W6 | this design + milestone gates | this file |

The `rf` crate is the **only** place the contracts are executable. W3/W4 keep
their runtime code; the crate's `tests/conformance.rs` is how their headers are
diffed against `sdr_tools/smem_ring.py` and `sdr_tools/iq_stream_proto.py`
without a device.

---

## 2. The RF chain as the evidence describes it

### 2.1 SDR105: a script engine, not a register file

The transceiver has **no memory-mapped register block** in the DSP's 77-entry
HWIO map. The whole `MODEM_TOP` (`+0x300000`, `0x90000` bytes) is the MTC/CCS
world:

| VA | size | block | role |
|---|---|---|---|
| `0xEC300000` | `0x20000` | CCS | command sequencer; first `0xC000` = PDMEM alias |
| `0xEC31FC00` | `0x400` | MTC_CONTROL | doorbell at `+0x008` |
| `0xEC320400` | `0x400` | MCDMA | MTC DMA (no directly addressed register held) |
| `0xEC320800` | `0x400` | A2 | sequencer coprocessor control |
| `0xEC322000` | `0x2000` | A2_MEM | **8 KiB program/data RAM — the script** |
| `0xEC328800` | `0x400` | UNIV_STMR | sample time base |
| `0xEC360000` | `0x20000` | RXFE | digital receive front-end (§2.3) |
| `0xEC380000` | `0x10000` | TX | out of scope (no TX) |

Evidence: `path_BL` §2.1 (the HWIO table at `qdsp6sw.elf@0x803383E8`),
`svd/maps.json` → `mss_hwio`, `svd/specs/mss/ccs.yaml`.

What follows from that table:

* **a write is a script**, not a store: `append_rffe(usid, channel, addr, data,
  delay)` accumulates command words and `flush_to_script()` submits them; the
  front-ends are SBI/SSBI, MIPI RFFE and GRFC behind one interface
  (`rf_bus_ccs_{sbi,rffe,grfc}.c`, `rfdevice_ccs_rffe_comm_impl.cpp`;
  `path_BL` §2.2).
* **a read exists only offline**: `rf_hal_rffe_ext_read_bytes_offline`, CCS
  halted, 5-bit address (`addr <= 0x1f`), timeout (`path_BL` §2.3).
* **the driver is paged**: of the RF DB's 377 source files, 5 have resident
  code in `qdsp6sw.elf` (`rflm_ccs*`, `rflm_diag_log`, `VAdcLog`) and none is
  `sdr105_*`, `rf_bus_ccs_*`, `rf_hal_ccs` or `rfdevice_*`. The transceiver
  driver lives in the `0xD4` task window; the `0xDC` overlay is absent in every
  measured state (`path_BL` §1, `path_BV` §1/§5.1.1).
* **no register offset for the SDR105 exists in any held image**, and no
  report that quotes one is trustworthy (`path_BL` §0).

The five **doors** that are actually held (`path_CM` §4.2, `path_BL` §2.4,
`path_CW` §1):

| door | exact words | what it demonstrably does | grade |
|---|---|---|---|
| D1 MTC doorbell | `0xEC31FC08 = 2` (commit-ack) / `= 4` (flush-ack) | called after a carrier-config commit / `ipc_flush_pending_requests()` | [P] |
| D2 WB mailbox | `0xEC3640A4 = value`, then `0xEC364000 = (old & ~0x20) \| 0x20` | one-word mailbox with a bit-5 doorbell | [P] |
| D3 WB parameter tuple | `0xEC364088 = (old & 0x203FFF) \| (idx & 0x7F) << 14`; `0xEC36408C = value`; `0xEC364090 = cmd` (1 = extra, 2 = none); `0xEC364098 = extra` | sample-path parameter write / start trigger (`cmd = 0x10`) | [P] |
| D4 `0x48`-byte record | builder `0x800810CC` (twin `0x80050E4C`), magic `0x0030B134` at `+0x10`, submit `thunk(0xDC27F778, 0x48)` → `0xD4000290` | message submit; whether it is a CCS door or a messenger submit to a peer PD is **[U]** | [P] builder, [U] target |
| D5 completion | `0xEC30AC08`/`0xEC30AC0C` group-3 pair → handler by index | sequencer completion | [P] |

**Do not blind-write D2/D3.** They are exported for the paged module and have
no resident caller, so the index/value vocabulary is paged (`path_CW` §0).
Writing a guess is how a modem stops answering.

What this means for the path: the SDR105 can be *tuned* only by the stock
driver (or by a future reimplementation after a page-capture campaign, issue
#56). Our own image can drive the digital RXFE (§2.3), but not the LO. There is
no "set frequency" register to write, and the PLL is a generated script
(`calc_na_nb_nf` → `populate_pll_script`), not a word (`path_BL` §7.3).

### 2.2 The RF request: one arm per request, and no repeat

`maybe_rflm_configure_iq_capture_chains` `0x80071AAC` is the builder for the IQ
case; `maybe_rflm_configure_rf_path` `0x80071A10` for the normal case. Both are
called from `maybe_rflm_process_rf_request` `0x80071384`, which is called from
`maybe_rflm_submit_request` `0x80071EC4`, which has exactly one caller,
`0x8006E1EC` in `FUN_8006E118` — a small dispatcher that parses one message and
jumps through an 8-entry table. **One message = one arm.** There is no timer,
no self-post, no counter and no repeat (`path_CM` §2.3/§11).

The builder's exact stores (`path_CM` §2.1/§2.2, byte-verified with
`llvm-mc`):

```
0x80071AAC  r3 = ##0xEC3700B4 ; r2 = memw(r0+#0)      ; hw_ctx
            r4 = memw(r2+#0x224)                      ; primary path id
            r3 = insert(r4,#4,#0xc)                   ; (path & 0xF) << 12
            memw(r3+#0) = #0x10                       ; ARM path 0
            r1 = memw(r2+#0x234)                      ; secondary path id
            r3 = insert(r1,#4,#0xc)
            memw(r3+#0) = #0x10                       ; ARM path 1
            memh(r0+#0x68) = ##0x300                  ; descriptor 1 count
            memw(r0+#0x6c) = memw(r2+#0x264)          ; descriptor 1 dma = D
            ... descriptor 2 at +0x74: count 0x300, dma = D + 0xC00
```

Two `0x300`-pair descriptors = `2 × 0xC00 = 0x1800 = 6 KiB` per submit. The
second descriptor is the **second RF chain**, not a ring rotation
(`path_CM` §3.2). The non-IQ path captures `0x600` pairs = the same 6 KiB in
one descriptor, which is why `hw+0x264` must be a ≥6 KiB sample buffer in a
capture state — not the 1 KiB tagged-event slot (`path_BM` §5.4's "B3" is
resolved this way, `path_CM` §3.2).

The builder does **not** configure the source. The caller `0x80071384` writes
the sample-path start *after* the builder returns (`path_CM` §2.3):

```
0xEC370014 &= 0xEFFF        ; bit 12 = 0
0xEC370028  = <dest>        ; the sample-path write address
0xEC370014 &= 0xF7FF        ; bit 11 = 0
0xEC370018  = 8             ; 8-word transfer
0xEC364040  = 1             ; WB enable/valid
0xEC364044  = 0xA01         ; WB argument
0xEC36403C  = 0x45          ; WB command = START
```

and on teardown `0x028 = 0`, `0xEC364040 = 1`, `0xEC36403C = 0x44` (STOP), plus
the `0xEC364024/020/018/01C` writes (`path_CM` §2.3). This is the sequence
`crate::rxfe::sample_path_arm()` encodes.

### 2.3 The RXFE window and the bridge (the only capture primitive)

The narrowband chain window is `0xEC370000 + chain*0x1000` — 16 slots of 4 KiB,
of which **only NB0 and NB1 are implemented** (`0xEC372000+` is not in the HWIO
map). Per-chain registers, all proven by literal MMIO in at least one resident
function (`svd/specs/mss/rxfe_nb.yaml`; `path_BL` §3.2; `path_CM` §2):

| offset | name here | access | proven behaviour |
|---|---|---|---|
| `+0x014` | `CH_CFG_014` | RW | RMW bits 11 and 12; `& 0xF7FF` clears 11, `& 0xEFFF` clears 12; bit 27 tested after power-up |
| `+0x018` | `CH_MODE_018` | RW | written **8** on the RF path, **4** in the short branch |
| `+0x020` | `CH_BUF_CFG_020` | RW | written only in the 4-word branch |
| `+0x028` | `CH_POWER_028` | RW | `[28:0]` = descriptor address; 0 on teardown |
| `+0x030` | `CH_STATUS_030` | RO | read into a message descriptor; never written |
| `+0x034` | `CH_CTRL_034` | RW | three RMW bits: 7, 5, 10 (power-update flag) |
| `+0x0B4` | `CH_CAPTURE_0B4` | RW | `0x10` arms the capture, `0x11` on the alternate path |
| `+0x0D4` | `CH_STATUS_0D4` | RO | low 16 bits forwarded in an IPC message every TTI |

The bridge is `0xEC37F000` (PA `0x0437F000`):

| offset | meaning | proven value/behaviour |
|---|---|---|
| `+0x000`/`+0x008` | `count` for path 0/1 | 16-bit complex pairs, 4 B each |
| `+0x004`/`+0x00C` | `dma` for path 0/1 | consumed by a bus master; see the VA/PA rule below |
| `+0x040` | enable/hold bitmap, one bit per path | live `0x03`; a level, not a pulse |
| `+0x048` | busy bitmap | live `0x00` when idle; polled by the submit |
| `+0x044/04C/050/054` | telemetry-only words | read with masks `0xF`, `3`, `0x3F`, `3` by the telemetry builder; no data path |

The resident submit body is **328 bytes at `0xD400D208`** (`path_CD` §2/§4):

```
v = read 0xEC37F040
write 0xEC37F040 = v & ~(mask & 3)          ; hold selected paths (aborts in flight)
poll 0xEC37F048 until (mask & 3) & value == 0   ; <= 19 short delays
for each {u8 flag, u8 path, u16 pad, u32 count, u32 dma}:
    write 0xEC37F000 + 8*path = count
    write 0xEC37F004 + 8*path = dma
    bitmap |= flag << path
write 0xEC37F040 = v | (bitmap & mask)       ; arm
```

* **3 stores** (`count`, `dma`, `0xF040 |= 1<<path`) are enough when the chain
  is idle; **4 stores + 1 poll** is the body-identical form (`path_CD` §5.1).
* There is **no separate re-arm entry**: the submit *is* the re-arm, and it
  aborts an in-flight capture. `0xF040` auto-clears after completion
  (`CURRENT_STATE` 2026-11-29 11:35; `sim/radio/registers.json` `auto_clear`).
* The descriptor is 16 bytes `{u8 flag, u8 path, u16 pad, u32 count, u32 dma,
  u32 pad2}` (`path_CD` §3/§5.3; `crate::rxfe::RxfeConfig::descriptor()`).
* `+0x0C` (`pad2`) is never read; the hardware never fetches a descriptor. The
  array is flattened by **CPU software** (`loop0(0xD400D304, r18)` at
  `0xD400D300`), so there is no descriptor ring, no next pointer and no wrap
  bit (`path_CM` §0/§3.1). A hardware free-run does not exist on this path.

**The DMA destination is the trap.** In the stock (QuRT) context the field
takes a **DSP VA**: `0xEC525E10` completes and clears `0xF040`; `0x81E77E10`
(a physical address used as a VA) is rejected synchronously and ends the boot
(`CURRENT_STATE` 2026-11-29 11:35; `reports/live/direct_smem_20261129/`;
`sim/radio/registers.json` `destination_policy`). That is consistent with the
field being resolved through the DSP's page table by the bridge master. With
`MMUEN = 0` the same numeric value is a physical address and there is **no
measured rule** — this is §3.3's `[U]`.

### 2.4 The `0x0B4` arm bit: proven, and not sufficient

`CH_CAPTURE_0B4 |= 0x10` is the only value the firmware ever writes on the IQ
path (`0x11` on the alternate path). The live proof is `b4_arm`: the payload
read `0x04`, wrote `0x14`, and the FTM task survived (`path_CF` §3.3). The
builder writes it *before* the submit (`0x80071AD0`/`0x80071AE0`), so a submit
without it is not body-identical.

But **the arm alone zero-fills**. `b3_submit` armed and the destination kept its
`0xDEADBEEF` poison; `b4_arm` added `0xB4 |= 0x10` and the destination was
written — with **zeros**; `b11_live` pointed the DMA at the correct live block
and still got zeros (`path_CF` 3.2/3.3/3.11). The reason is §2.2: the source
was never started. `b3_f2` wrote the full `0x028/0x018/0x014` + `0xEC36403C =
0x45` sequence **twice** and still zero-filled in FTM no-cell
(`CURRENT_STATE` 2026-11-29 11:35). So the RXFE is a copy-out whose *source* is
fed only by a scheduled RF request; the arm is necessary, not sufficient.

### 2.5 The trigger: FTM task, ACQUIRE, and the drain

The host `0x385` ACQUIRE is **not** a capture. The handler `0xD42713A8`
validates the mode `{0x1D, 0x2F, 0x41}` and the size (cap `0x1000`), rounds up
to a multiple of 128, posts a **0x20-byte record** whose only numeric payload is
`blocks << 7` through the worker `0xD43774A0` → record builder `0xD4377320` →
`0xD429ED58` → `0x8005DAF0`, and replies
with status 0 (`path_DD` §0/§1.1). Status 0 means **queued**, not captured
(`ftm-iq-capture` skill; `path_CF` 3q).

The capture runs in the **FTM workq task's loop**, on a later wake:

* `b28` (no settle) read `buf0 = 0` at the second wake; `b29` (with a 32 KiB
  settle) read `buf0 = 0x80538A10`, first pair `0xFF44FEF1` (I −271, Q −188),
  different from the host's capture in the same boot. The drain happens **after
  the next wake's entry**, not at it (`path_CF` §3.15).
* A second ACQUIRE post in the same drain cycle **never returns** (`b33`–`b35`);
  one outstanding record per drain (`path_CF` §3.18).
* There is **no per-capture callback** in the held capture chain: the drain
  `0xD429EF10` walks a list and calls the message dispatcher `0xD42A0B60`
  directly; the only `callr` is a refcounted DSM release. Completion is a queued
  message, so our code is entered only on a wake (`path_CF` §3.17). That is why
  there is no 100 %-duty hook.

The context rule is the other half. The AT task cannot touch **any** `0xEC…`
device page — not the RXFE, not the QTMR — while the FTM workq task can read
`0xEC37F040` and write `0xEC3700B4` (`path_CF` §3.26; 4/4 vs 2/2 live). All 83
tasks run ASID 0 and the PTE is `U=1 R=1 W=1`, so the denial is **below the
MMU**: an MPU/XPU profile carried by the task or its hardware thread, with no
programming path in the image. This is why a chain-driven producer is closed
and the FTM task is the only live vehicle (`path_CF` §3.26, issue #72).

Lifetime: the chain's AT half stops answering at **0.67 s** — that is the
ATFWD thread parking, not a capture crash (`path_CF` §3.7, `path_CH` §1.3).
The usable producer window per boot is **5–15 s** (`path_CU`, `reimpl/04` C3).
The host-pull FTM path itself is 165 kSa/s / 660 KB/s / 40.3 blocks/s / 2.15 %
duty (`iq-transport-ceiling`), which is a snapshot server, not a stream.

### 2.6 The paged driver boundary — the hard architectural constraint

This section is the one a plan must absorb before promising a from-scratch tune.

* The **LO/PLL, gain, filter and rate state** are set by paged code: the PLL is
  a generated script, the gain is an RFNV ladder applied by the paged driver,
  and the sample rate is `sm_get_rx_bw()` → 7.68/15.36/30.72 MHz in
  `rflte_ftm_iq_capture_get_config` (`path_BD` §6, `path_CM` §3).
* The **rate table** at `0x8027B730` (7.68/15.36/30.72) is resident and
  writable, but **no held code references it** (0 refs in 2 ELFs, 8 dumps and
  1 801 live pages) and the ACQUIRE request carries only a size. `bw` codes 3–5
  are parser-legal and radio-dead (`+QRXFTM: 0,0`, AGC 0); `fs` never moves
  (`path_CY`, `path_CN` §6.7). The axis is closed: **7.6833 MSa/s is the only
  rate this build produces** (measured, `path_BJ`; quote 7.68 ± 0.01).
* The **RF request schedule** is the stock LL1/FTM loop. A from-scratch DSP
  image that replaces `qdsp6sw.mbn` has no QuRT, no paged `0xD4`, no RF task
  and no `+QRXFTM`. It can write the RXFE chain/bridge registers **if** its
  hardware thread carries the `0xEC…` profile (unknown for a bare-metal
  image), and it can issue the source-arm sequence — but the source is fed by
  the schedule it just removed.

Therefore the IQ path has three honest product shapes:

1. **Form A (today):** keep the stock DSP image, host our producer payload in
   the FTM workq task, keep the stock A7 (or an ACE A7 stub) for USB. Proven
   pieces, 5–15 s window. This is the only shape that can be live-tested now.
2. **Form C with the stock RF:** replace `apps` (our A7 + DWC3) but keep
   `qdsp6sw.mbn` (the tune and the RF schedule). The A7 must then speak the
   DSP's AT/DIAG/msgr transport to trigger the producer; SBL1 loads both
   partitions independently, so the split is possible (`reimpl/02` §1).
3. **Form C, both images ours:** requires reimplementing the SDR105 script
   layer and the RF schedule — issue #56's page-capture campaign, not a
   register map we hold. Until that closes, this shape cannot tune and
   therefore cannot produce IQ.

This document designs the *interfaces* so all three shapes can use the same
ring, the same IQB1 framing and the same host consumer; it does not pretend
shape 3 is a coding task.

### 2.7 What the RF gives us, numerically

| quantity | value | grade | evidence |
|---|---|---|---|
| sample rate, 5 MHz path | **7.6833 MSa/s ± 0.005** (quote 7.68 ± 0.01) | [L] | `path_BJ` (500 kHz two-tone, 10 estimates / 5 bursts / B28+B20) |
| 15.36 / 30.72 MSa/s | **not selectable** on this build | [L] | `path_BJ`, `path_CY`, `path_CN` §6.7 |
| one 4096-pair block | 16 KiB, 533 µs | [P] | `path_BM` §7.1, `path_AK` §4 |
| one 0x300-pair descriptor | 0xC00 B, 100 µs | [P] | `path_CD` §3, `ftm-iq-capture` §4 |
| per submit (two descriptors) | 6 KiB | [P] | `path_CM` §3.2 |
| full-rate 16SC wire | 30.73 MB/s | [P] arithmetic | 7.6833e6 × 4 B |
| FTM host-pull | 165 kSa/s / 660 KB/s / 2.15 % duty | [L] | `iq-transport-ceiling` |
| FTM family ceiling, no host | 203 kSa/s (4096 / 20.2 ms) | [I] | `path_BM` §7.1 |
| first 768 pairs of a capture | settling, 3–10× lower power | [L] | `iq-transport-ceiling` |

---

## 3. The DSP producer

### 3.1 Two shapes, and what each is worth

| shape | what it does | proven | open | rate |
|---|---|---|---|---|
| **A. RXFE direct → ring** | arm the bridge with `dma` = ring data, source live; the engine writes the ring itself | destination: `0xEC525E10` accepted, poison → 0, `0xF040` auto-clears; the DMA master can write SMEM | **source idle in every arm-only boot** (zero-fill); the source arm + a live RF request are not solved | 4 stores + 1 poll per block; at 4096 pairs/533 µs the stores are ≤0.02 % CPU (`path_CM` §0) |
| **B. ACQUIRE → `buf0` → CPU copy → ring** | post the FTM ACQUIRE, the FTM loop fills `buf0`, the payload/loop copies 16 KiB into the ring | data: `b29` fresh `buf0`, `b32` ring write from `buf0`; the copy is ~0.6 ms at 28 MB/s | **the clock**: one ACQUIRE per wake, no second post, no per-capture callback; FTM arm-to-ready 20.2 ms | ≤203 kSa/s with no pipelining (`path_BM` §7.1) — cannot reach 1 MSa/s |

Shape B is the bridge to M3 (it can produce a *known block* now); shape A is
the endgame (no CPU copy, one re-arm per block). Both write the same ring. The
`rf` crate's `IqSource` is deliberately shaped so either can implement it:
`arm()` is the bridge cycle or the ACQUIRE post, `poll_block()` is the completion
or the copy.

### 3.2 The ring: the 12-word header, and the slot inside it

The ring is at SMEM+`0x25D10` (`smem_alloc(0x1f0, 0x10100)` landed there live;
the stock heap high-water is `0x25D10` in 6/6 dumps — locate by magic anyway,
`path_BN` §1.3/§5.2). The header is **12 LE u32**, 0x30
bytes used of a 0x100-byte page; the data area is the next 0x10000 bytes, so the
data begins at `0x25E10`:

| off | field | meaning |
|---|---|---|
| `0x00` | `magic` | `0x4e524951` (`'IQRN'` as the value; bytes read `QIRN`) |
| `0x04` | `version` | 1 |
| `0x08` | `base_off` | SMEM offset of the data area (`0x25E10`) |
| `0x0c` | `size` | data bytes, power of two, ≥ `0x1000` |
| `0x10` | `head` | producer byte counter (mod 2³²) |
| `0x14` | `tail` | consumer byte counter — **only the consumer writes it** |
| `0x18` | `seq` | producer completed blocks |
| `0x1c` | `format` | `27:24` sample format, `23:16` decimation, `15:0` delivered kHz |
| `0x20` | `overflow` | producer dropped blocks |
| `0x24` | `block_bytes` | bytes per block (one `seq` increment) |
| `0x28` | `crc16` | CRC16/X-25 of the last block, 0 = not computed |
| `0x2c` | `reserved` | 0 |

Addresses, all three views (`path_BN` §1, `path_BZ` §1, `path_CD` §5 update):

| item | PA | A7 VA | DSP VA under QuRT |
|---|---|---|---|
| header | `0x81E77D10` | `0x019A5D10` | `0xEC525D10` |
| data | `0x81E77E10` | `0x019A5E10` | `0xEC525E10` |

Issue #65's body says the data A7 VA is `0x019B3D10`; that is an arithmetic
slip (`0x01980000 + 0x25D10 = 0x019A5D10`, `+0x100` = `0x019A5E10`). The header
of #65 also calls `0xEC525D10` "ring data"; it is the **header**. The pinned
values are in `crate::smem` and `tests/conformance.rs`.

**Ordering** (both views uncached, so no cache maintenance; the fence is still
required across the interconnect):

```
producer:  if (head - tail) + n > size { overflow += 1; drop; return }
           write payload at (head & (size-1))
           fence
           head += n
           fence
           seq += 1
consumer:  h = head; avail = h - tail
           if avail > size { tail = h - size; count gap; return }
           copy [tail, h)
           fence
           tail = h
```

* **Drop-newest, whole blocks.** `head` never advances past a partial block;
  the consumer can never read a torn block. Loss is `seq` jump + `overflow`.
* **`dmb` is a real fence.** On Hexagon it is `barrier` (not `syncht`, which
  only synchronises hardware threads); on the host the reference uses a
  compiler fence. W4's image already uses `barrier` (`dsp/bg95-dsp/src/ring.rs`).
* **The A7 slot layout is a refinement, not a second contract** (`path_CK` §2):
  a 4096-byte ring block = 56-byte `IQB1` header (the **A7** writes it after the
  producer publishes) + 4032-byte DSP payload + 8 bytes padding. The producer
  writes the payload at slot+0x38 and advances `head` by 4096, so the message
  is contiguous and the A7's submit can borrow it in place. `block_bytes =
  4096`, one `seq` per slot; `crate::ring::RingProducer::publish_slot` and
  `RingConsumer::skip_block` are that path.

**Which block size?** For the zero-copy A7 path, `block_bytes = 4096` (one
`IQB1` slot); for a plain byte-stream ring, `block_bytes` is whatever the
producer declares (W4's bring-up heartbeat uses 16). The two must not mix: the
A7 reads `block_bytes` from the header and frames exactly that.

### 3.3 The DMA destination under `MMUEN = 0` ([U])

The stock rule is measured under QuRT: the field is a **VA**
(`0xEC525E10` completes, `0x81E77E10` rejects). Our DSP image runs with
`SYSCFG.MMUEN = 0` (`dsp/bg95-dsp/README.md`: no TLB, all MMIO physical), so:

* if the bridge master's address goes through the core's MMU **with
  translation off**, the field is a **physical address** and the correct value
  is `0x81E77E10`; programming the `0xEC…` alias would write the wrong place
  (or be rejected, depending on the master's address check);
* if the bridge master requires a *mapped* VA regardless, our image must install
  a TLB entry for `0xEC500000 → PA 0x81E52000` (PTE format in
  `path_BH_qurt_page_tables_verified.md` §3) and then use `0xEC525E10`.

Both are consistent with everything measured; neither is proven. The `rf` crate
therefore carries `AddrView::{Physical, DspVirtual}`, validates the VA form
against the measured policy, and refuses to guess for the physical form. **This
is the first question W4's M3 must answer**, and it can be answered in the sim
before any device: does the QEMU `mdm9205` bridge model resolve the DMA field
through the core's MMU or not? `sim/radio/registers.json` currently encodes
"through the DSP MMU" (`destination_policy`), which is the QuRT case; if our
image runs with MMUEN=0 the model needs an `mmu_en` switch or it will reject the
PA form the image must use. (Opened as issue #93.)

### 3.4 The clock ([U]) — the frontier

`path_CX` §1 is the closure table. The state on 2026-11-30:

* host/chain wake per block: **closed** (25–41 ms/block, 165 kSa/s);
* self-trapping payload: re-enters 106–115 k times, but a parked payload never
  lets the loop drain → no capture (`b38`/`b39`) — **closed**;
* callback queue `0xD023CB80`/`0xD023CBB8`: the DS item is appended and is
  gone (`path_CZ` §0), but the FTM tail that owns the callback queue never runs
  (`b3 dsclock`, `CURRENT_STATE` 2026-11-30 01:41) — **open**, narrowed to the
  DS-handler return → purge/drain transition (U2);
* helper thread + `workq_hash_table_insert`: fatal in two boots (`clock12`/
  `clock14`) — **closed**;
* helper thread + event set: `0xD0014A04` is the string `"ftm"`, the setter
  reads `"gsm"` at `name+4`, and the mutex dereferences an unmapped word — no
  legal poster (`path_CS`) — **closed**;
* AT task poster: AT dies at 0.67 s; 0 commands in a 0.34 s window (`b54`) —
  **closed**;
* chain gate `send` per iteration: appends and the loop processes the DS item,
  same drain gap as the callback queue — **open**, same U2;
* timer callback (`qurt_timer`): the 2 ms timer fires **24/24** and posts the
  FTM semaphore legally (`0x00010000` at the parked semaphore), but `BC = 0` —
  the loop still does not reach the drain (`timer_poster/b4`) — **open, but the
  poster works**; what fails is the handoff into the tail;
* thread created by the FTM payload: clock9 created a thread from the AT task
  and it ran 17 iterations; the FTM task's RF/XPU profile may differ — **open
  (U3)**, and it is the only route that could also use the RXFE DMA directly.

So the producer has a **repeating DSP context** (the timer + sem post) and no
**drain**. M3's acceptance is written to make that the only thing measured.

### 3.5 The budget per block

Shape A is CPU-cheap: 3 stores + 1 poll + one counter store per 533 µs is
≤0.02 % of a core (`path_CM` §0). Shape B's copy is ~0.6 ms per 16 KiB at
28 MB/s — longer than one 533 µs block, which is exactly why shape B cannot
run at 7.68 MSa/s; at one ACQUIRE per 20.2 ms it is fine. The
chain budget is the *vehicle* limit, not the producer's: ≤700 B per `+QNVFC`
line, ~10 page reads per boot (issue #49). W4's image is 9.6 KiB, so the
budget does not apply to form C.

---

## 4. The A7 consumer and the USB transport

### 4.1 The A7 side is proven

* The A7 maps SMEM at `0x01980000` (76 × 4 KiB, uncached, XN); `SMEM+0x4c000`
  is an unmapped VA and resets the A7, so the usable window is
  `0x00000..0x4bfff` (`path_BZ` §1.2, `path_BN` §5.4). The DSP alias stops at
  the same offset.
* The A7 reads this window at **28.1 MB/s = 7.03 Mwords/s**, flat from 4 KiB
  to 1 MiB, timed by its own `CNTVCT` (`path_BN` §5, `smem-iq-ring`).
* The 0x386 landing copy in SMEM is byte-identical to the host's DIAG reply
  (1792 B, CRC equal) — the window is not a lossy path.
* `A7 → DSP DDR` is **denied** post-MMU/per-master: a stub-installed 1 MiB
  section for PA `0x80AA54C8` (and `0x80538A10`) lands — the live table reads
  back `0x8052140e`/`0x80aa140e` — and the read never returns; the same
  mechanism reads `0x81300000` (`path_CV` §0). The A7 cannot be the producer,
  and the ring is the only DSP→A7 channel.
* The A7 is also denied at the RXFE (`0x0437F040` never returns; TLMM returns 4
  in the same boot, `path_CO` §0). Every RXFE access is a DSP one.

### 4.2 The two honest USB options

| | **(a) stock HSU `0x202`** | **(b) our own DWC3 + QUSB2 PHY** |
|---|---|---|
| what it is | the stock apps image's `hsu_al_ser_transmit(1, 0x202, msg)` → `hsu_al_ser_base_transmit` → `cdc_write_multiple` → `jusb`/`snps_dcd` | our A7 image programs `USB20S` `0x01A00000` (DWC3 core + QSCRATCH + DBM + BAM) and the QUSB2 PHY `0x0006C000`, enumerates, and owns EP0 + one bulk IN |
| measured | **28.26 MB/s** @4088 B (1.59 s, lossless, device counters exact); 29.03 MB/s borrowed payload; 25.51 MB/s ring consumer (6.377 MSa/s) | none; the only number to beat is (a) |
| available in our image | **no**: it is stock code with ThreadX/QAPI/DSM dependencies, not linkable; it exists only as an ACE payload in the stock image (form A) | yes, in form C |
| duration | 5–15 s per boot (ATFWD parking; the producer chain kills AT at 0.67 s) | product-grade, unlimited |
| risk | low (live-proven) but not a product; the DIAG function is shared with the host client and a pre-trigger fd is a measurement artifact | high but bounded: PHY init sequence (15 addresses, 20 ordered byte writes, values known, meanings unknown), DWC3 release unknown (`GSNPSID` `0xC120` read first), EP0/descriptors/TRBs, cache/DMA coherency, RPM-owned clocks/rails |
| evidence | `path_BO` §0/§2/§5, `path_BS`, `path_CG`, `path_CK` | `reports/17_rust_embassy_port.md` §3.2 #13/#36, §6; `svd/specs/a7/usb_dwc3.yaml` (14 regs, 9 fields), `svd/specs/a7/usb2_phy.yaml` (15 addrs, values) |

**The decision this document freezes:** (a) is the **measurement vehicle and
the protocol reference**; (b) is the **product transport**, hidden behind the
same `IqB1Header` and 4088-byte block so the ring, the host reader and the
Soapy module do not change when the A7 image switches. (a) cannot be the final
answer because we replace `apps`; the stock HSU stack is not a library.

Two facts that make (b) plausible rather than a rewrite of the world:

* the **USB DMA master can read SMEM**: the stock borrow path handed
  `cdc_write_multiple` the physical address of the ring (`vaddr_to_paddr(ring)
  = 0x81E77E10`) and 2000/2000 blocks arrived byte-identical at 140.4 µs
  (`path_CG` §7.1). That is a DWC3 TD pointed at SMEM, i.e. exactly what our
  own TRB would do. (The `cdc` `+0xc8` branch that would prove "no internal
  copy" could not be read, so the transfer is "borrow", not "zero-copy
  proven"; the rate says no 4032-byte copy happened.)
* the **28.26 MB/s is an A7 submit-loop limit, not a USB limit**: the port
  queue never filled (`inflight` 0–1 of 5) and the pace was ~6900 messages/s
  at 0.13–0.15 ms each (`path_BO` §3). A custom driver can submit multi-block
  TRBs, so the same 480 Mbps bus has headroom the stock stack cannot reach.
  **This is an inference, not a measurement** — the product gate is a
  host-visible bulk IN, then a rate.

### 4.3 The measured ceiling and the decimation/packing consequence

The numbers, with their stage:

| number | what it is | evidence |
|---|---|---|
| 28.26 MB/s | one 4088-B message per bulk transfer, A7 fills the buffer | `path_BO` #2 |
| 29.03 MB/s | borrowed payload (the ring *is* the message), 140.4 µs/block | `path_CG` §7.1 |
| 25.51 MB/s | ring consumer: borrow + 56-B header + one DIAG poll, 160.3 µs/block | `path_CK` §4 |
| 14.1 MB/s | A7 **copy** path: 145 µs SMEM read + 145 µs submit per block | `path_BY` #66 update, `path_CG` §4 |
| 28.1 MB/s | raw A7 SMEM read (7.03 Mwords/s) | `path_BN` §5 |
| ~6900 msg/s | the stock submit loop's message rate | `path_BO` §3 |
| 7622 msg/s | what 7.6833 MSa/s needs at 1008 pairs/block (7.6833e6 / 1008) | `path_BY` §1.4 prints 7637.5, 0.2 % high; its own 90.5 % duty uses 7622 |

Consequence table (16SC = 4 B/pair unless stated):

| mode | delivered rate | wire | vs 28.26 submit | vs 25.51 consumer | vs 14.1 copy |
|---|---|---:|---:|---:|---:|
| 16SC, full | 7.6833 MSa/s | **30.73 MB/s** | 109 % ✗ | 120 % ✗ | 218 % ✗ |
| **16SC, decim=1** | **3.8417 MSa/s** | **15.36 MB/s** | 54 % ✓ | 60 % ✓ | **109 % ✗ (9 % over)** |
| 8-bit (CS8), full | 7.6833 MSa/s | 15.36 MB/s | 54 % ✓ | 60 % ✓ | 109 % ✗ |
| 16SC, decim=2 | 1.9208 MSa/s | 7.68 MB/s | 27 % ✓ | 30 % ✓ | 54 % ✓ |

(With the 56-byte `IQB1` header the same rates need 1.4 % more wire: full 16SC
is 31.2 MB/s, decim=1 is 15.6 MB/s — `path_BY` §1.4. The table keeps the raw
payload number so the sample-rate arithmetic is checkable. One slip in
`path_BY` §1.4's decim=1 row — "1905 blocks/s, 7.8 MB/s" — halves twice; its
own §3 update and the arithmetic give **3810 blocks/s = 15.36 MB/s of payload
(15.6 MB/s on the wire)**.)

So:

* **16SC at 7.6833 MSa/s is not transportable on one lane** with the proven
  stack. It misses by 8 % on submit-only and 20 % on the consumer.
* **decim=1 (3.8417 MSa/s) is lossless at the declared rate** and fits the
  submit-only and zero-copy paths with ~1.8× headroom. It does **not** fit a
  copying A7 consumer (15.36 > 14.1) — so the zero-copy slot layout is not an
  optimisation, it is a requirement for decim=1.
* **8-bit packing** keeps 7.6833 MSa/s at the same 15.36 MB/s, but the packing
  must happen on the **DSP**: the A7 `PACK8` measures **3.41 MSa/s**
  (`path_CG` §0), so an A7-side packer is worse than decim=1. A CS8 producer
  changes the ring format nibble to 3 and `nsamples = (block_bytes-56)/2 =
  2016` (`path_CX` §5; `crate::iqb1`).
* **decim=2 (1.9208 MSa/s)** is the safe mode if the A7 must copy.

**Chosen baseline: 16SC, `decim=1`, 3.8417 MSa/s, 15.36 MB/s, 4088-byte IQB1
blocks.** It is the only mode that is both honest (declared decimation, no
synthesised samples) and comfortably inside the proven lane, provided the A7
path is zero-copy. CS8 at full rate is the documented alternative, gated on a
DSP packer. Full 16SC is a stretch goal that needs (b) to beat 31.2 MB/s —
which no measurement yet shows.

The `format` word must say this: `decimation = 1`, `rate_khz = 3841` (integer
division of the measured 7683), `sample_format = 1`. The `rf` crate's
`FormatWord::iq_16sc_decimated(1)` produces `0x01010F01` and the test pins the
arithmetic; the A7's live RINGMOCK header used `0x01001E03` (no decimation) and
is the no-decimation reference.

### 4.4 The wire format and loss accounting

One `HSU 0x202` message = one `IQB1` block = 4088 bytes = 56-byte header + 4032
payload (1008 pairs, 131.2 µs) — `path_BY` §1.1, `crate::iqb1`. Fields: `magic,
version, hdr_bytes, seq, block_bytes, nsamples, format, flags, ts, freq_hz,
fs_hz, ring_head, ring_tail, ring_ovf, hdr_crc`. `4088 = 8 × 511` is never a
multiple of 512, so each message ends in a short packet and the UDC completes
one transfer per message; >4096 B falls off a 12× cliff (`path_BO` §2).

Loss is counted at every stage and never hidden:

| stage | counter | where |
|---|---|---|
| producer ring full | `overflow` (blocks) + `seq` jump | IQRN header `0x20`/`0x18` |
| A7 consumer overrun | tail resync + `resyncs` | `crate::ring::RingConsumer` |
| A7 submit accepted but not delivered | `seq` gap in IQB1 | `path_BY` §1.5 |
| host FIFO / resync | `host_drop`, `junk_bytes`, `resyncs` | `stream_host.py` |
| gap flag | `FLAG_GAP_BEFORE` / `FLAG_RING_OVF` | `crate::iqb1` |

`hsu_al_ser_transmit` returning means *accepted*, never *delivered* — only
`seq` proves delivery (`path_BO` §6, `path_BY` §1.5). The host reader must
never reopen the port mid-run: a reopen loses the kernel/libusb queue and is
reported as a gap, not silently glued over.

### 4.5 What the host sees

`stream_host.py` (raw libusb, 16 × 32 KiB URBs, `option` detached) parses IQB1,
writes raw 16SC payloads plus a JSONL index (`seq, off, bytes, pairs, ts,
flags, ring_depth`), and reports `lossless`/`lossy`/`under-rate`/`simulated`
based on the counters, not on faith (`path_BY` §2). SoapySDR's contract is
`FINAL_CONTRACT.md`; the device stamp is `CNTVCT` (19.2 MHz) and `timeNs` is a
sample-clock timeline re-anchored only on >2 blocks of drift or a gap.

Offline, this is already green: 36/36 checks, 6900.2 blocks/s, 28.21 MB/s,
6.955 MSa/s, 0 gaps against the mock (`path_BY` §4). Live, the pump still
emits `HSCE`, not IQB1 (`path_BY` §5) — that is an A7-side data-frame change
in the pump (`path_BY` §7, row #45), not a protocol change.

---

## 5. Proven / inferred / unknown

### 5.1 [P]/[L] — proven

| claim | grade | evidence |
|---|---|---|
| SDR105 has no CPU-visible register block; it is a CCS script engine | [P] | `path_BL` §0/§2.1; `svd/maps.json` |
| no SDR105 register offset / script encoding in held bytes; 5/377 RF files resident | [P] | `path_BL` §1/§2.3; `path_BV` §6.4 |
| MTC doorbell `0xEC31FC08` = 2/4; WB mailbox `0xEC3640A4` + bit 5; parameter tuple `0xEC364088/8C/90/98` | [P] | `path_BL` §2.5; `path_CM` §4.2; `path_CW` §0 |
| RXFE chain/bridge offsets and the 328-byte submit body | [P] | `path_CD` §2–§5; `rxfe_nb.yaml`; `rxfe_brdg.yaml` |
| the submit is 3 stores (idle) or 4 + 1 poll; no hardware repeat; no re-arm entry | [P] | `path_CD` §5/§6; `path_CM` §3 |
| `0x0B4` OR `0x10` lands from the FTM task (`0x04` → `0x14`) | [L] | `path_CF` §3.3 (`b4_arm`) |
| the FTM task reads `0xEC37F040`; the AT task cannot touch any `0xEC…` page | [L] | `path_CF` §3.1/§3.26; #72 |
| the RXFE DMA accepts `0xEC525E10` and auto-clears; `0x81E77E10` rejects | [L] | `CURRENT_STATE` 2026-11-29 11:35; `direct_smem_20261129`; `sim/radio` |
| the DMA writes the ring with zeros when the source is idle | [L] | `path_CF` 3.3/3.11; `b3_f2` |
| our ACQUIRE → the FTM loop captures → `buf0` is fresh, non-zero | [L] | `path_CF` §3.15 (`b29`) |
| a CPU copy of `buf0` into the ring works (monitor mode) | [L] | `path_CF` §3.16 (`b32`) |
| ACQUIRE status 0 = queued; the drain happens after the next wake; one record per drain | [L] | `path_CF` 3.15/3.18; `path_AK` |
| no per-capture callback in the held chain | [P] | `path_CF` §3.17 |
| SMEM window (PA/A7/DSP), 76 DSP pages, `0x4c000` A7 trap | [P]/[L] | `path_BN` §1; `path_BZ` §1 |
| the ring at `SMEM+0x25D10` and the 12-word header | [L] | `path_BN` §1.3/§3/§5.2 |
| A7 reads SMEM at 28.1 MB/s; the `0x386` landing copy in SMEM is byte-identical to the host's DIAG reply | [L] | `path_BN` §5 |
| A7 cannot read DSP DDR or the RXFE (post-MMU, per-master) | [L] | `path_CV` §0; `path_CO` §0 |
| HSU `0x202` 28.26 MB/s @4088, 7.78 @1016, 4.68 @8152, ≤4096 | [L] | `path_BO` §0/§2 |
| 29.03 MB/s borrowed payload; 25.51 MB/s ring consumer (6.377 MSa/s, 0 gaps, 59 931/59 931 content) | [L] | `path_CG` §7.1; `path_CK` §4 |
| sample rate 7.6833 MSa/s for the 5 MHz path | [L] | `path_BJ` |
| 15.36/30.72 not selectable; `bw` 3–5 radio-dead; `fs` never moves | [L] | `path_BJ`; `path_CY`; `path_CN` §6.7 |
| IQB1 framing and the offline 6.955 MSa/s reader | [P] offline | `path_BY` §1/§4 |
| the DSP image builds, links at `0x80000000` and runs in the sim; the executor polls `__ring_report_task` and the image writes the IQRN header + a 16-byte `HBIT` every heartbeat — observed by the host via QEMU `pmemsave` (`head 80`/`seq 5` in the quoted and 2 s runs, `head 96`/`seq 6` at 2.5 s; `format = 0`, not IQ) | [P] sim | `custom_firmware/dsp/run_sim.sh`; `dsp/bg95-dsp/README.md`; `rf/tests/conformance.rs` |

### 5.2 [I] — inferred, with the basis

| claim | basis | what would falsify it |
|---|---|---|
| with `MMUEN = 0`, the bridge DMA field is a physical address (or a mapped VA must be installed) | the field is resolved through the DSP MMU under QuRT; MMU off removes the walk | one boot/one sim run that programs `0x81E77E10` with MMU off; `sim/radio` needs an `mmu_en` switch |
| the DSP master may write SMEM at PA `0x81E52000` with MMU off | it is the same master and the same PA that QuRT maps; the XPU checks the master, not the VA | a store fault from a bare-metal image (needs form C) |
| a bare-metal DSP thread has the `0xEC…` device profile | the profile is per task/thread, not per image; the Q6 reset thread is the one SBL1 releases | a first store to `0xEC3700B4` that faults |
| a custom DWC3 stack can exceed 31.2 MB/s | 28.26 MB/s was an A7 submit-loop limit (6900 msg/s, queue never full), not a bus limit | a first bulk-IN measurement below 31.2 MB/s |
| the USB DMA master can read SMEM PA | the stock borrow handed it `0x81E77E10` and 2000/2000 blocks arrived identical | a DWC3 TRB pointed at SMEM that faults (form C) |
| 8-bit packing must be DSP-side | A7 `PACK8` = 3.41 MSa/s; the DSP copy is 28 MB/s | a faster A7 packer |
| the ring can live at `0x25D10` in a from-scratch image | it is the stock heap high-water, free 6/6 dumps; SBL/RPM items are below it | an SBL/RPM SMEM item at that offset |

### 5.3 [U] — unknown

| unknown | why it blocks | where it is tracked |
|---|---|---|
| a self-sustaining producer **clock** | M3/M6; the timer posts, the drain does not run | #65, `path_CX` §5, `path_CZ`, `path_DA` |
| whether the sample path can be made live in a state we own | shape A; every arm-only boot zero-fills | #65, `CURRENT_STATE` 11:35 |
| the SDR105 script/LO from our own code | a from-scratch image cannot tune | #56, `path_BL`, `path_CM` §4.3 |
| the RXFE DMA address convention with `MMUEN = 0` | M3 in form C | this doc §3.3; #93 |
| the DWC3 release (`GSNPSID`) and PHY meaning | product USB | `reports/17_rust_embassy_port.md` §6; `usb_dwc3.yaml` |
| `hw_ctx+0x264` (the ACQUIRE destination) | pre-patching the destination | `path_DD` §0 |
| whether a from-scratch DSP image's thread has the `0xEC…` profile | every RXFE store | `path_CF` §3.26 |
| a 10 s run that does not reset the modem in form A | M6 duration | #78, #81, `path_CU` |

---

## 6. Milestones and acceptance gates

The gates are observations, not code. A gate closes when the observation is
recorded in the repo, with the boot/sim artifact and the counters. "Form"
follows `reimpl/04_plan.md` §0.

| # | gate | what must be observed | form | state (2026-11-30) | evidence / blocker |
|---|---|---|---|---|---|
| **M1** | DSP image runs in the sim | `bg95-dsp` builds, links with `_start`/`e_entry` at `0x80000000`, the QEMU `-M mdm9205` board executes it from `0x80000000` through `rust_entry` and the embassy executor, the first MMIO is the CXM UART init (`0x041A00B0`), no abort; the **last translated PC** resolves inside `bg95_dsp::__ring_report_task` (`embassy_executor::raw::TaskStorage<…>::poll`, `0x80000500`), so the executor and the ring tasks are reached — not just `_start` (the producer's *effect* is M2) | B | **DONE (sim/static)** — 9 616 B image, `e_flags 0x60` to patch to `0x67`; the CXM UART is unimplemented so there is no console (the `sim` feature uses write-nowait); QEMU archlib v73 vs part v67 | `dsp/run_sim.sh`; `dsp/bg95-dsp/README.md`; `rf/tests/conformance.rs` |
| **M2** | DSP writes the IQRN header/heartbeat | an independent reader (A7 or host model) reads `SMEM+0x25D10`: magic/version/base_off/size, `head` advancing by 16 every 500 ms, `seq` incrementing, `format = 0` (not IQ), no `overflow` — for ≥2 s | B done; A/C unobserved | **DONE (sim/static)** — `custom_firmware/dsp/run_sim.sh` boots `-M mdm9205`, `pmemsave`s `0x81E77D10` (header) and `0x81E77E10` (data), and parses them with `sdr_tools/smem_ring.py`: magic `0x4E524951`, version 1, `base_off 0x25E10`, `size 0x10000`, `tail 0`, `format 0`, `overflow 0`, `block_bytes 16`, `valid True`; the quoted run gave **`head 80`, `seq 5`**, first record `magic=0x54494248 seq=1 uptime=506 ms kind=1`; a repeat here at the default `SIM_RUNTIME=2` also read `head 80`/`seq 5`, and `SIM_RUNTIME=2.5` read `head 96`/`seq 6` (QEMU is not wall-clock paced; the invariant is 16 B per heartbeat). Last PC `0x80000500` → `embassy_executor::raw::TaskStorage<bg95_dsp::__ring_report_task…>::poll`. The A7 has **not** co-read it (no A7+DSP co-sim; no single live boot has both halves), so the *cross-core in one boot* form remains A/C | `custom_firmware/dsp/run_sim.sh`; W4 `ring.rs`; `sdr_tools/smem_ring.py` |
| **M3** | RXFE produces a known block into the ring | one published block whose payload is **non-zero and changing** 16SC — either 4096 pairs/16 KiB (shape B) or one 4096-B IQB1 slot with 1008 pairs (shape A/A7 path) — with `head` advanced by the block, `seq` +1, and the source named (RXFE direct or ACQUIRE+copy); a zero block is a **fail** | A/B, then C | **BLOCKED** — destination proven (`0xEC525E10`, auto-clear), source idle in every arm-only boot (zero-fill); the only non-zero data path is ACQUIRE→`buf0`→copy (b29/b32) and its clock is open; the `MMUEN=0` destination is [U] | #65, `path_CF` 3.15/3.16, `path_CM` §11.6, `path_CX` §5, `CURRENT_STATE` 11:35 + 2026-11-30 01:41 |
| **M4** | A7 consumes it | the A7 frames one IQB1 block per published slot, `ring_tail` in the header equals the slot it read, the 4032-byte payload is byte-identical to the ring, ≥2 s, `seq` gaps 0 | A/B | **PARTIAL [L]** — against `RINGMOCK`: 49 920 blocks, 25.51 MB/s, 6.377 MSa/s, 0 seq gaps, 59 931/59 931 content matches, 160.3 µs/block; **not against DSP IQ** (the DSP stage and the ACE stub cannot share a boot, `path_CK` §6) | `path_CK` §4 |
| **M5** | Host receives the stream | `stream_host.py read --transport raw` receives IQB1 for ≥2 s, 0 seq gaps, 0 junk/resync, payload equals the ring, per-second `duty` reported | A/B | **PARTIAL [P offline]** — 36/36 offline checks, 6900.2 blocks/s, 28.21 MB/s, 6.955 MSa/s, 0 gaps against the mock; the live pump still emits `HSCE` | `path_BY` §4/§5; `path_BS` |
| **M6** | 10 s lossless at the chosen decimation | 10 s at `decim=1` (3.8417 MSa/s, 15.36 MB/s): `seq` gaps 0, `ring_ovf` 0, duty ≥99 %, host file + index, content not synthesised/repeated, and the format word declares `decim=1`/3841 kHz | A, then C | **NOT STARTED** — needs M3+M4+M5; form A's 5–15 s window barely covers 10 s and the AT service dies; form C is gated by the RF driver boundary (§2.6) | `path_BO` §4, `path_BY` §1.4, `path_CX` §6, #25 |

Build separation: `run_sim.sh` builds the `--features sim` image into
`custom_firmware/target/sim/` and asserts the device ELF's mtime is unchanged;
packaging consumes the non-sim `target/<target>/release/bg95-dsp`. The
packager's load segments follow the vendor convention (`p_type = 1`), not the
normalizer's rewritten `2` (`reports/reimpl/02_boot_images.md` §3.1; issue #91).

This table's M1–M2 are the build's own rungs (sim image, ring heartbeat); M3
is the `bg95-reimpl` M5/M6 frontier (RF capture + producer clock); M4–M6 are
its M7 (end-to-end). The numbering is **not** the same as
`reports/reimpl/00_index.md`; do not cross-reference by number.

**What "current phase" means.** The DSP image is **M1+M2-done in the sim**: the
executor runs and the image writes the IQRN header + heartbeat, which the host
reads back from guest RAM. The A7 image has an MMU, a ring reader and a UART,
no USB, and has **not** co-read the DSP header in the same run. The live
evidence that M3 is the wall is not a lack of code: it is the clock and the
source. The next boot that changes the milestone state is a clock boot, not a
firmware compile.

---

## 7. Decisions, open items and the issue map

### 7.1 Decisions frozen by this document

1. **The ring is the only DSP→A7 channel** (A7 DDR/RXFE reads are denied). The
   producer writes SMEM, the A7 consumes; there is no second path.
2. **The ring contract is the 12-word IQRN header**, `block_bytes = 4096` for
   the IQB1 slot layout (56 B A7 header + 4032 B DSP payload + 8 B pad), one
   `seq` per slot, drop-newest whole slots.
3. **The wire unit is 4088 bytes** (IQB1), never >4096; one message per
   `hsu_al_ser_transmit` or one TRB in our own stack.
4. **The baseline is 16SC, `decim=1`, 3.8417 MSa/s, 15.36 MB/s**, zero-copy A7.
   CS8 at 7.6833 is the alternative; full 16SC needs a USB measurement that
   does not exist yet.
5. **The USB product path is our own DWC3 + QUSB2 PHY**; the stock HSU `0x202`
   stack is the measurement vehicle and the protocol reference, not a library.
6. **The SDR105 tune is out of scope for a from-scratch DSP image** until #56
   closes. The IQ path must keep the stock RF (shape 1/2) or accept that it
   cannot tune (shape 3).

### 7.2 What must happen next, in order

1. **M2 cross-core:** the sim proof exists (the DSP writes, the host reads it
   from guest RAM via `pmemsave`); the missing half is an A7 (or a co-sim)
   reading the same header in one run. No device.
2. **M3 clock:** close one of the `path_CX` §5 open experiments (U2's
   DS-return → drain, or U1's timer callback as the poster, or U3's thread
   created by the FTM payload). The acceptance is the drain, not the poster:
   `BC`/`cnt`/`seq` advancing with the DSP alive.
3. **M3 source:** after the drain runs, re-run the full source-arm sequence
   *with a live request* and check the ring for non-zero data. If it still
   zero-fills, the source is not ours to start in form A — say so and move to
   the stock-RF shape.
4. **M4/M5 with the DSP:** the one boot where the A7 streams a block it did not
   write (issue #81's step list). This is the first end-to-end proof.
5. **M6:** 10 s at decim=1, then the USB decision for form C.

### 7.3 Issues

Existing and authoritative: **#25** (endgame), **#26** (DSP producer, closed),
**#27** (ring, closed), **#28** (USB ceiling, closed), **#30** (host stream,
closed), **#56** (SDR105 RE, open), **#65** (producer loop, open), **#62**
(no reachable continuous producer, open), **#72** (AT-task RXFE, closed),
**#78** (producer lifetime, open), **#81** (DSP→consumer handoff, open), **#89**
(this firmware tree).

This document opens only the gaps it found and that are not covered:

* **the RXFE bridge DMA destination under `MMUEN = 0`** — the device question
  (does the bridge master translate the field through the DSP MMU?) and its
  model consequence (`sim/radio` currently resolves through the MMU and rejects
  the PA form). The answer decides whether W4's `RxfeConfig.dma` is a physical
  address or the `0xEC…` alias, and the model needs an `mmu_en` switch plus a
  test for both. **#93.**
* **the custom-firmware USB product transport** — #28 decided the stock HSU
  path; the A7 image has no USB at all, and the DWC3/PHY scope, the
  decimation baseline and the first gate are not tracked anywhere.
  **#94.**

The two are real, actionable and do not duplicate #89/#56/#65/#25/#26.

---

## 8. Evidence index

| topic | file |
|---|---|
| SDR105 bus, access layer, paged driver, doors | `reports/exploit/path_BL_sdr105_access.md` §0–§7 |
| SDR105 low-level, field table, door details | `reports/exploit/path_BV_sdr105_low_level.md` §0/§6.4 |
| CCS/script engine, submit body, source arm, no free-run | `reports/exploit/path_CM_ccs_free_run.md` §0–§4, §11 |
| the 328-byte submit, descriptor, 3/4-store recipe | `reports/exploit/path_CD_submit_body.md` §2–§6 |
| the FTM workq vehicle, b29/b32, context rule, no callback | `reports/exploit/path_CF_ftm_ctx_producer.md` §0.1, §3.1–§3.26 |
| ACQUIRE destination (`hw_ctx+0x264`, `0xD02BEDC8`) | `reports/exploit/path_DD_acquire_destination.md` §0 |
| FTM IQ protocol, status codes, sizes | `reports/exploit/path_AK_iq_capture_end_to_end.md`; `reports/exploit/path_AS_dsp_rxfe.md` §3.7/§3.11 |
| sample rate 7.6833 MSa/s | `reports/exploit/path_BJ_hackrf_sample_rate.md` |
| rate table is writable and irrelevant | `reports/exploit/path_CY_rate_not_table.md` |
| bandwidth codes dead | `reports/exploit/path_CN_arbitrary_tuning.md` §6.7 |
| every full-rate path, closure table | `reports/exploit/path_CX_full_rate_paths.md` §0–§6 |
| the clock's latest negatives | `reports/exploit/path_CZ_ds_return_and_drain_clock.md` §0; `reports/exploit/path_DA_timer_poster.md`, `reports/exploit/path_DA_u3_created_thread_profile.md`; `CURRENT_STATE` 2026-11-30 01:41 |
| ring window, header, A7 read | `reports/exploit/path_BN_smem_iq_ring.md` §1–§5 |
| DSP alias / shared PA / `0x4c000` | `reports/exploit/path_BZ_shared_pa_window.md` §1/§3 |
| A7 ring consumer, RINGMOCK, 25.51 MB/s, slot layout | `reports/exploit/path_CK_a7_ring_consumer.md` §0–§7 |
| USB ceiling 28.26, 3-store recipe | `reports/exploit/path_BO_a7_usb_ceiling.md` §0–§7 |
| zero-copy borrow 29.03, DSM ownership | `reports/exploit/path_CG_zero_copy_hsu_tx.md` §0/§7 |
| host protocol, IQB1, offline acceptance | `reports/exploit/path_BY_host_stream.md` §0–§7 |
| A7 durable pump | `reports/exploit/path_BS_a7_durable_pump.md` §0–§2 |
| A7 denied RXFE | `reports/exploit/path_CO_a7_rxfe.md` §0 |
| A7 denied DSP DDR | `reports/exploit/path_CV_a7_ddr_tap.md` §0 |
| DSP image, sim, e_flags | `custom_firmware/dsp/bg95-dsp/README.md` |
| A7 ring reader | `custom_firmware/a7/bg95-a7/src/smem_ring.rs` |
| DWC3 / QUSB2 PHY | `reports/17_rust_embassy_port.md` §3.2 #13/#36, §6; `svd/specs/a7/usb_dwc3.yaml`, `svd/specs/a7/usb2_phy.yaml` |
| RXFE register maps | `svd/specs/mss/rxfe_nb.yaml`, `svd/specs/mss/rxfe_brdg.yaml` |
| the RF control path in one chapter | `reports/reimpl/03_peripherals.md` §2 |
| the plan's forms and milestones | `reports/reimpl/04_plan.md` §0/§2 |
| the ring/bridge register stub model | `sim/radio/registers.json`, `sim/radio/model.py`, `sim/radio/selftest.py` |
| the interfaces and tests | `custom_firmware/rf/README.md`, `custom_firmware/rf/tests/conformance.rs` |
