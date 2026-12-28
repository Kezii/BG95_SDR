# REPL demo — DSP console on the main UART, A7 via SMEM

Status: design + next rung (2026-11-30). Host-side implementation; no device
access. This is the first cross-core demo and it deliberately mirrors the
stock split: **the DSP owns the wired main UART, the A7 is the application
side**.

## 1. The wire

| item | value | evidence |
|---|---|---|
| port | BLSP1 **UART3** | `reports/exploit/path_AM_uart_channel.md` §5 |
| physical base | `0x078B1000` | DAL sub-region `UART3_UART3_DM +0x32000` |
| pads | SoC GPIO8 (TX) / GPIO9 (RX), flow GPIO10/11 | `path_AM` §5; module pins 36/37 |
| owner in stock | **DSP** (`qdsp6sw` `dal_uart`) | `path_AM` §5 |
| DSP access | PA `0x078B1000` with `MMUEN=0`; the vendor map uses VA `0xE4B32000` → PA `0x078B1000` | `svd/maps.json` `mss_dal` BLSP1 entry (`phys_base 0x07880000`, `va 0xE4B00000`) |
| A7 access | **not used** — the stock A7 faults on BLSP; our A7 owns TLMM + GCC only | `path_AM` §5, `path_CV` |
| baud/format | 115200 8N1 (stock AT default); the UART_DM block has no divisor register, the rate is the RPM/BLSP clock | `svd/specs/a7/uart_dm.yaml` (no divisor), `path_AM` |

The A7 side must (a) mux GPIO8/9 as UART (TLMM `GPIO_CFG`, function 2 as the
unverified default) and (b) leave the BLSP1 AHB branch voted on
(`GCC_BLSP1_AHB_CBCR`, already the branch behind `gcc::enable_uart4()`).
The DSP side programs and reads the UART_DM registers.

Bench caveat: the companion CH340 is not usable on this unit (RX replays a
captured buffer, `uart-control` skill). The demo is verified in QEMU with a
mock UART and host tests; the real wire needs the device.

## 2. SMEM mailbox

Two 0x100-byte blocks **above the IQ ring**, so neither the ring nor the heap
is disturbed:

```
SMEM base            PA 0x81E52000   A7 VA 0x01980000   DSP PA (MMU off)
request  (DSP→A7)    SMEM + 0x36000  (PA 0x81E88000)
response (A7→DSP)    SMEM + 0x36100  (PA 0x81E88100)
```

The IQ ring ends at `0x35E10`; `0x36000` is free and inside the A7's 0x4C000
mapping. Both views are uncached; use volatile 32-bit accesses and a barrier
(`dmb ish` on A7, Hexagon `barrier`) between data and the sequence word.

Header (both blocks, little-endian u32):

| off | field | meaning |
|---|---|---|
| 0x00 | `magic` | `0x51523744` = "D7RQ" request, `0x53523744` = "D7RS" response |
| 0x04 | `version` | 1 |
| 0x08 | `seq` | producer counter; consumer echoes the processed seq |
| 0x0c | `ack` | consumer's last processed `seq` |
| 0x10 | `op` | opcode (table below) |
| 0x14 | `status` | 0 = OK, negative = error |
| 0x18 | `arg0` | op-specific |
| 0x1c | `arg1` | op-specific |
| 0x20 | `len` | payload bytes (≤ 64) |
| 0x24 | `data[64]` | payload |

Producer order: fill `op/arg/len/data` → barrier → `seq += 1` → barrier.
Consumer: read `seq`; if `seq != ack`, process, write `status/arg/len/data` →
barrier → `ack = seq` (request) or response `seq = request.seq` (response).
The DSP waits for `rsp.seq == req.seq` with a 500 ms timeout.

## 3. Opcodes (first demo)

| op | name | request | response |
|---|---|---|---|
| 1 | `PING` | — | `data = "a7-pong"` |
| 2 | `INFO` | — | `arg0 = MIDR`, `arg1 = CNTFRQ`, `data = build id` |
| 3 | `TIME` | — | `arg0:arg1 = CNTPCT` (64-bit) |
| 4 | `COUNTER` | — | `arg0 = monotonic A7 counter` |
| 5 | `ECHO` | `data` | same `data` |
| 6 | `PMIC` | `arg0 = (owner<<16)|channel`, `arg1 = register` | `arg0 = byte` (read-only, `[U]` channel) |

## 4. DSP REPL

Prompt `dsp> `, line-based, `\r`/`\n`, backspace, `help`:

```
help                 this list
ping                 local DSP pong
echo <text>          local echo
info                 DSP build, QTMR counter, ring state
ring                 IQRN header fields (magic/head/tail/seq/ovf)
a7 ping              round-trip to the A7 over SMEM
a7 info              A7 MIDR/CNTFRQ/build
a7 time              A7 CNTPCT (64-bit, hex)
a7 counter           A7 monotonic counter
a7 echo <text>       A7 echo (proves the payload path)
```

Unknown commands answer `? <cmd>`; a mailbox timeout answers `a7: timeout`.
The REPL runs as an embassy task: it polls the UART FIFO, and a `Timer` every
10 ms drives the mailbox timeout. The DSP time base is the polled QTMR driver
already in `bg95-dsp`.

## 5. A7 responder

An embassy task polls the request block every 10 ms, executes the opcode with
the A7's own knowledge (CNTPCT/MIDR/counter/PMIC) and writes the response. It
does not touch the DSP UART. This is the stock split: the DSP is the console,
the A7 is the service.

## 6. Acceptance for this rung

1. `bg95-dsp` builds for `hexagon-unknown-none-elf` with the REPL enabled;
   the REPL parser and mailbox framing have host unit tests (no MMIO).
2. `bg95-a7` answers a synthetic request injected into SMEM by
   `run_sim.sh --mbox-demo` (PING/INFO/TIME/ECHO), and the test prints the
   response fields.
3. A host-side loopback test (DSP parser + A7 responder logic, no hardware)
   runs all commands and checks the replies.
4. The sim/device ELF split stays intact (`target/sim/` vs `target/`), so the
   packaged `apps.mbn`/`qdsp6sw.mbn` remain the non-sim builds.
5. No device access and no flash.

## 7. What is not in this rung

* the real SDR105/RXFE IQ producer (that is `docs/iq_path.md` and #26);
* monitoring/arming the RF from the REPL (no TX, no tune);
* a host-side terminal program for the CH340 (the adapter is negative on this
  unit; the demo is host-model + tests).
