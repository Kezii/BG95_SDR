# Spec schema for `svd/build_svd.py` (one file = one peripheral)

Every value here is fed to the SVD generator verbatim; nothing is inferred or
invented.  Unknown register offsets are simply omitted (the peripheral then
shows up with a base address and a size, no registers).

```yaml
peripheral: UART_DM          # SVD peripheral name: [A-Z0-9_]+
core: a7                     # a7 | mss | rpm
base: 0x0788_2000            # absolute address in that core's address space
size: 0x200
group: serial                # free-form grouping (embassy driver area)
description: >
  Qualcomm UART_DM ("Data Mover") serial port, BLSP1 instance 0.
confidence: high             # high | medium | low  (overall block confidence)
evidence:
  - "apps.elf DAL BaseMap @0x8164758c +0x34*0x14: BLSP1_BLSP phys 0x07880000 size 0x39000"
  - "sub-region @0x81647394 +0x2f000: BLSP1_BLSP_UART0_UART0_DM size 0x200"
interrupts:                  # optional
  - name: UART0
    value: 0                 # GIC SPI number / QuRT int / NVIC line
    confidence: low
    evidence: "unknown; see reports/17 §4"
registers:
  - name: UARTDM_MR1
    offset: 0x00
    size: 32                 # bits; default 32
    access: rw               # r | w | rw | wo ; default rw
    reset: 0x0               # optional
    confidence: high
    evidence: "IP: UART_DM (msm8909 hwio / public driver layout)"
    description: "Mode register 1"
    fields:
      - name: UART_MODE
        bitOffset: 0
        bitWidth: 2
        description: "..."
        values:              # optional -> enumeratedValues
          - name: MODE_4WIRE
            value: 0
  - name: GPIO_CFG
    offset: 0x000
    dim: 157                 # optional array (SVD <dim>)
    dimIncrement: 0x1000     # optional
```

Rules used by the generator:

* `offset + dim*dimIncrement + size/8` must stay inside `size` of the block.
* register names must be unique within a peripheral, peripherals unique within
  a core.
* `confidence` is mandatory for the peripheral and for every register: the SVD
  build script refuses to emit a register without it (so nothing sneaks in as
  "fact").
* `evidence` is mandatory (at least one string) for the peripheral; registers
  inherit the peripheral evidence unless they have their own.

Two optional keys exist so that one YAML can describe a parameterised block
without lying about sizes or interrupt ownership:

```yaml
instances:                    # emit one <peripheral> per entry, same registers
  - name: UART1_DM
    base: 0x078B0000
    size: 0x200              # per-instance size (defaults to the top-level size)
    description: "…"
interrupts_on: UART0_DM       # attach `interrupts:` to this instance only
```

`size` at instance level is required whenever the instances are not all the
top-level size — the overlap check will reject the file otherwise (this caught
the MTC/TX/RXFE/QTimer families during authoring). A block that legitimately
contains another (a "container") must **not** be emitted as a peripheral; emit
its leaves instead. `overlap_ok: true` exists for documented aliases but is
currently unused.
