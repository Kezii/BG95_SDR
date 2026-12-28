//! `_start` — the first instruction of the image, at `0x80000000`.
//!
//! # The ABI this relies on
//!
//! The boot chain enters at the link address with **no** established register
//! state. The Hexagon ABI (v60+) registers we depend on are:
//!
//! * **r29 = SP**, the stack pointer. `allocframe`/`dealloc_return` and every
//!   `memw(r29+#…)` in compiler-generated code use it, and *the frame pair
//!   stored by `allocframe` is 8-byte aligned*, so r29 must be 8-byte aligned.
//!   We set it to `__stack_top` = `0x801F0000` (16 KiB-aligned region
//!   `0x801E0000..0x801F0000`, growing down).
//! * **r30 = FP**, the frame pointer. A function prologue does
//!   `allocframe`, which saves `{r30, r31}` and then sets `r30 = r29`; a
//!   non-zero r30 is needed for `memw(r30+#…)` locals and for the unwinder.
//!   We set `r30 = r29` so the frame chain terminates in `_start`.
//! * **r31 = LR**, the link register. At boot it is undefined; the only reason
//!   it is legal to leave it that way is that `rust_entry` is `-> !` and we
//!   `call` it, so `r31` holds the address of the halt loop below.
//! * **r0..r5 = argument registers** (32-bit args; r1:r0 for 64-bit, r3:r2 for
//!   the second 64-bit argument). Clobbered here before the call, which is
//!   fine: `rust_entry` takes no arguments.
//! * **r28 = GP** is *not* used. The target spec disables small data
//!   (`"features": "-small-data,…"` in
//!   `rustc --print target-spec-json --target hexagon-unknown-none-elf`), so
//!   the compiler never emits `memw(gp+#…)`; verified on the linked ELF with
//!   `hexagon-llvm-objdump -d | grep gp`.
//! * **Only hardware thread 0 runs.** SBL1 releases one thread (the stock boot
//!   proves it: `sim/dsp` starts CPU 0 and the image never asks for another
//!   before its first wall). The other three threads stay powered off; nothing
//!   in this image writes `iassignw`/`swi`/`siad`.
//! * **IMASK = 0 for the whole image.** The Q6 event-vector (EVB) / IMASK
//!   sequence and the L2VIC enable/clear semantics are *not* recovered
//!   (`svd/specs/mss/l2vic.yaml` has only 0x400/0x480/0x500 with unknown
//!   roles, `qdsp6ss_pub.yaml` is empty), so this image runs fully polled —
//!   see `src/main.rs`. Masking interrupts here makes that a property of the
//!   entry code rather than a convention. `imask` is privileged (`A_PRIV` in
//!   `qemu/target/hexagon/imported/system.idef`), so this also assumes the
//!   loader released the core in supervisor mode (`SSR.UM = 0`), which is the
//!   Q6 reset state the stock QuRT kernel starts in.
//!
//! # Ordering
//!
//! 1. SP/FP
//! 2. IMASK = 0
//! 3. clear `.bss` (4-byte stores, `__bss_start`/`__bss_end` are 4-byte
//!    aligned; the linker script rounds the end up)
//! 4. `call rust_entry`; if it ever returns, park forever.
//!
//! Nothing here touches `.data`/`.rodata` (the loader copies them) and nothing
//! programs the TLB: the core runs with translation off, which is why every
//! MMIO base in `src/board.rs` is the physical one.

core::arch::global_asm!(
    r#"
    .section .text.start,"ax",@progbits
    .p2align 2
    .globl _start
    .type _start, @function
_start:
    /* 1. stack: r29 = top of the 64 KiB region, 8-byte aligned; r30 = frame
     *    pointer so the call chain has a valid frame anchor. */
    r29 = ##__stack_top
    r30 = r29

    /* 2. no interrupts + enable L1 Instruction Cache (SYSCFG.ICEN = bit 1).
     *    Keep MMUEN (bit 0) = 0 and DCEN (bit 2) = 0 so all MMIO, Shared
     *    Sample SRAM (0x0460_6200), and SMEM (0x81E7_7C00) remain 100%
     *    uncached and hardware-coherent while instruction fetch runs at full
     *    480 MHz Q6PLL speed out of L1I instead of uncached DDR! */
    r0 = #0
    imask = r0
    dckill
    ickill
    isync
    r0 = syscfg
    r0 = setbit(r0, #1)
    syscfg = r0
    isync

    /* 3. clear .bss: r0 = p, r1 = end, r2 = 0. The image is < 2 MiB, so a
     *    4-byte-at-a-time loop is a few thousand iterations. */
    r0 = ##__bss_start
    r1 = ##__bss_end
    r2 = #0
1:
    p0 = cmp.gtu(r1, r0)
    if (!p0) jump 2f
    memw(r0+#0) = r2
    r0 = add(r0, #4)
    jump 1b
2:
    /* 4. enter Rust. `call` sets r31, so a stray `dealloc_return` in
     *    rust_entry would come back here instead of to garbage. */
    call rust_entry

    /* 5. rust_entry is `-> !`; park if it ever returns. */
    jump __halt
    .size _start, .-_start

    /* `__halt`: the documented stop state. Used by the panic handler too. */
    .globl __halt
    .type __halt, @function
    .p2align 2
__halt:
    jump __halt
    .size __halt, .-__halt
"#
);
