# `bg95-rf` — the IQ-path interfaces (host-testable, no MMIO)

Status: **design + frozen interfaces + host tests, 2026-11-30.** No device
access, no flash, no `unsafe`, no PAC dependency. This crate is the executable
contract between the RF source, the DSP producer (W4), the A7 consumer (W3) and
the host wire format. The end-to-end design and the milestone table are in
[`../docs/iq_path.md`](../docs/iq_path.md).

```
custom_firmware/rf/
  Cargo.toml            standalone crate (empty [workspace] on purpose)
  src/lib.rs            re-exports, the `smem` address module
  src/error.rs          RfError / RfResult (loss has its own variant)
  src/format.rs         the ring `format` word (16SC / decim / kHz)
  src/ring.rs           12-word IQRN header, producer/consumer, drop-newest
  src/rxfe.rs           RXFE chain/bridge offsets, arm bit, source-arm order
  src/sdr105.rs         CCS/MTC doors + a script builder that refuses to guess
  src/iqb1.rs           56-byte A7→host block header
  src/source.rs         `IqSource` (arm / poll_block) + zero-fill diagnostic
  tests/conformance.rs  byte vectors pinned against the Python definitions
```

Run the tests on the host (no toolchain target, no device):

```sh
cd custom_firmware/rf
cargo test
# 41 tests: 37 unit + 4 conformance byte vectors
```

## 1. What is frozen

| interface | signature (essence) | contract |
|---|---|---|
| `IqSource` | `arm() -> RfResult<()>`, `poll_block(&mut [u8]) -> RfResult<usize>` | one block per arm, never a partial block, zero-fill is `NoSource` |
| `RxfeConfig` | chain/path/count/`dma` + `0x014/0x018/0x020/0x028/0x030/0x034/0x0B4` | `validate()` rejects the six measured mistakes; `descriptor()` is the 16-byte stock layout |
| `AddrView` | `Physical` (MMU off) / `DspVirtual` (QuRT VA) | bases and the DMA-policy check; the A7 is identity PA but **denied** (`path_CO`) |
| `Sdr105Script` | `push(ScriptOp)`, `try_encode(&mut [u32])` | the vocabulary is evidence-backed; the encoding is **[U]** and returns `Unsupported` |
| `RingProducer` / `RingConsumer` | `init`/`adopt`/`publish` and `read`/`read_block` | the 12-word header, `dmb`, drop-newest, `tail` consumer-only |
| `FormatWord` | `bits27:24` format, `23:16` decimation, `15:0` kHz | `0x01001E03` = 16SC / no decim / 7683 kHz |
| `IqB1Header` | 56-byte pack/parse, CRC16/X-25 | one 4088-byte HSU message per ring block |

The ring and IQB1 byte vectors are pinned against
`sdr_tools/smem_ring.py` and `sdr_tools/iq_stream_proto.py` in
`tests/conformance.rs`; a firmware-side reimplementation that disagrees with
them is wrong, not "a variant".

## 2. Address cheat sheet (all three views)

| item | PA | A7 VA | DSP VA (QuRT) |
|---|---|---|---|
| SMEM base | `0x81E52000` | `0x01980000` | `0xEC500000` |
| ring header (SMEM+`0x25D10`) | `0x81E77D10` | `0x019A5D10` | `0xEC525D10` |
| ring data (SMEM+`0x25E10`) | `0x81E77E10` | `0x019A5E10` | `0xEC525E10` |
| RXFE NB0 | `0x04370000` | identity | `0xEC370000` |
| RXFE bridge | `0x0437F000` | identity | `0xEC37F000` |
| RXFE wideband (sample path) | `0x04364000` | identity | `0xEC364000` |
| CCS / MTC / A2 | `0x04300000` / `0x0431FC00` / `0x04322000` | — | `0xEC300000` / `0xEC31FC00` / `0xEC322000` |
| DWC3 / QUSB2 PHY | `0x01A00000` / `0x0006C000` | identity | — |

`PADDR = VADDR - 0xE8000000` for the MSS_TOP window. **The DSP's own image runs
with `MMUEN = 0`** (`dsp/bg95-dsp/README.md`), so it passes the PA column, not
the `0xEC…` column; the `0xEC…` alias exists only under QuRT's page table
(`path_BZ` §1). The A7's device map is identity, but the A7 is refused at the
RXFE post-MMU (`path_CO` §0), so every RXFE access in this crate is a DSP one.

The `#[U]` that matters for `RxfeConfig.dma`: the stock bridge resolves the
destination as a **DSP VA** (`0xEC525E10` completes; `0x81E77E10` is a
synchronous reject — `CURRENT_STATE` 2026-11-29 11:35,
`reports/live/direct_smem_20261129/`). With `MMUEN = 0` the same number is a
physical address and there is no measured rule. `RxfeConfig` therefore accepts
either convention via `AddrView` and only enforces the measured policy for
`DspVirtual`. This is the first question W4's M3 must answer (see
`docs/iq_path.md` §3.3).

## 3. How W3 and W4 adopt it

The runtime implementations stay where they are:

* W4 producer: `dsp/bg95-dsp/src/ring.rs` (`Ring::push`, a 16-byte heartbeat
  with `format = 0`, self-init at `SMEM+0x25D10`);
* W3 consumer: `a7/bg95-a7/src/smem_ring.rs` (`Header::read_volatile`,
  `tail`-only writer, the `0x4c000` bounds check).

To use this crate as the contract, implement `RingMem` over the volatile
pointers (~20 lines) and drive `RingProducer`/`RingConsumer`. Do not replace a
runtime that is already live-tested; the value here is the **test vectors** and
the crossover types (`FormatWord`, `RxfeConfig`, `IqSource`). If a runtime and
a vector disagree, the vector wins and the runtime gets the fix.

The builder is not a runtime: `Sdr105Script::try_encode` always returns
`Unsupported` because the A2 program format is not in any held image
(`path_CM` §4.3: 0 accesses to `A2_MEM` in both DSP images and 83 held `0xD4`
pages). A caller that needs a tune today has one proven route: the stock
`+QRXFTM` chain (cmd 428 → a run-time-registered paged handler), which needs
the stock DSP image.

## 4. Tests and what each one pins

| test | pins |
|---|---|
| `ring::tests::header_is_the_twelve_word_contract` | field order, `base_off = 0x25E10`, `0x30`-byte header in a `0x100` page |
| `ring::tests::wrap_is_byte_exact` | 40 × 256 B blocks over a 4 KiB ring, payload order after two wraps |
| `ring::tests::drop_newest_keeps_a_whole_block` | the 17th block is dropped, `head`/`seq` do not move, `overflow = 1`, the 16 kept blocks intact |
| `ring::tests::a_partial_block_is_never_delivered` | `read_block` returns `NotReady`, never a torn block; `read` may return a partial byte count |
| `ring::tests::the_a7_slot_header_is_never_touched_by_the_producer` | the 4096-byte slot: 56 B A7 header preserved, 4032 B payload written, 8 B padding untouched, `skip_block` advances `tail` without a copy |
| `ring::tests::overrun_resynchronises_and_counts` | tail jumps to `head - size`, one resync, no mixed block |
| `ring::tests::adopt_keeps_counters` | a second producer adopts `head`/`seq` instead of resetting them |
| `format::tests::*` | `0x01001E03`, field masking, `format=0` is not IQ, decim halves the declared rate |
| `rxfe::tests::*` | every proven offset, the `0x04 + 0x10 = 0x14` arm bit, the 7-step source-arm order, the descriptor bytes, the DMA reject policy |
| `sdr105::tests::*` | the five doors, 5-bit read address, `try_encode` → `Unsupported` and no guessed output |
| `iqb1::tests::*` | CRC-16/X-25 check value, 1008 pairs / 4032 B / 4088 = 8×511, bad magic/CRC/nsamples refused |
| `tests/conformance.rs` | the exact 48-byte ring header and the two 56-byte IQB1 headers produced by the Python definitions |

## 5. Evidence

* `../docs/iq_path.md` §1–§4 — the design and the milestone table.
* `reports/exploit/path_BN_smem_iq_ring.md` §1/§3 — the window and the ring.
* `reports/exploit/path_BZ_shared_pa_window.md` §1/§3 — the DSP alias, `0x4c000`.
* `reports/exploit/path_CD_submit_body.md` §3–§5 — the bridge descriptor and the
  3/4-store submit.
* `reports/exploit/path_CM_ccs_free_run.md` §2.3/§4 — the source-arm order and
  the A2/CCS negative.
* `reports/exploit/path_BL_sdr105_access.md` §0/§2 — the SDR105 as a script
  engine, the doors, the paged driver.
* `reports/exploit/path_BY_host_stream.md` §1.1/§1.4 — IQB1 and the rate math.
* `reports/exploit/path_CK_a7_ring_consumer.md` §2–§4 — the live 25.51 MB/s
  consumer and the exact header it writes.
* `reports/reimpl/03_peripherals.md` §2.4/§2.5 — the RF control-path summary.
* `svd/specs/mss/rxfe_nb.yaml`, `svd/specs/mss/rxfe_brdg.yaml`,
  `svd/specs/a7/usb_dwc3.yaml`, `svd/specs/a7/usb2_phy.yaml`.
