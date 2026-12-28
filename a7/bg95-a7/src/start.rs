//! Reset entry, vector table and exception stubs for the Cortex-A7.
//!
//! # Instruction state (the "thumb bit")
//!
//! The crate is built for `armv7a-none-eabi`, whose rustc target spec does
//! **not** set `+thumb-mode`: Rust emits **A32 (ARM) code**, and every Rust
//! function symbol therefore has bit 0 == 0.  Consequences, and this is the
//! contract the vector table below is written against:
//!
//! * the vector table is a table of 8 **ARM** instructions at the image base
//!   (`b handler`, ±32 MiB range, so it is correct wherever the image lands);
//! * `_start` is entered in ARM state.  The boot chain enters it through a
//!   function pointer whose bit 0 is 0 (a Thumb symbol would have bit 0 == 1
//!   and the same table would have to be 16-bit Thumb `b` entries, a different
//!   layout — see ARM ARM "Exception vectors, ARM state");
//! * the jump into Rust uses `blx` on a literal address rather than `bl`, so
//!   the call is correct even if the target was ever rebuilt as Thumb (LLVM
//!   sets bit 0 for Thumb-defined symbols, `blx` honours it, `bl` does not);
//! * the handlers return with `movs pc, lr`, which restores CPSR from SPSR
//!   and would return to Thumb correctly via the SPSR T bit.
//!
//! `.arm` is asserted so that this file is unaffected by a future
//! `thumbv7a-none-eabi` build of any other translation unit.
//!
//! # Entry state assumed
//!
//! PL1, SVC mode, MMU off, D-cache off (I-cache may be on).  That is the state
//! `apps.elf`'s own boot entry finds on this part (`sim/a7/README.md` §2,
//! reports/17 §3.1) and the state SBL1 hands the A7 over in.
//!
//! # Handlers and modes
//!
//! IRQ and FIQ run on their **own banked stacks** (SP_irq / SP_fiq) and only
//! save the caller-saved registers (r0-r3, r12, lr); the Rust dispatchers are
//! ordinary AAPCS functions, so they preserve r4-r11 themselves.  ABT/UND/SVC
//! are fatal: they print a line over the raw UART and park the core.

use core::arch::global_asm;

// `__vectors`, `__stack_*_top`, `__bss_start` and `__bss_end` are defined by
// link.ld and referenced by name from the assembly below; no Rust declaration
// is needed (and an unused `extern` block would only add dead code).
global_asm!(
    r#"
    .syntax unified
    .arm

/* ------------------------------------------------------------------ */
/* Vector table: 8 ARM entries at the image base (offset 0x00..0x1C).   */
/*                                                                      */
/* `_start` *is* the table, so the ELF entry point (e_entry) and the     */
/* hardware reset vector are the same address, 0x81300000:              */
/*   entry 0x81300000 -> `b reset_body` (the reset vector)              */
/* and VBAR is programmed to the same address.                          */
/* ------------------------------------------------------------------ */
    .section .vectors, "ax"
    .align 5
    .global  _start
    .global  __vectors
    .type    _start, %function
_start:
__vectors:
    b   reset_body              /* 0x00 reset                                  */
    b   _undef                  /* 0x04 undefined instruction                   */
    b   _svc                    /* 0x08 supervisor call (unused: fatal)         */
    b   _pabt                   /* 0x0C prefetch abort                          */
    b   _dabt                   /* 0x10 data abort                              */
    b   _reserved               /* 0x14 reserved                                */
    b   _irq                    /* 0x18 IRQ                                     */
    b   _fiq                    /* 0x1C FIQ                                     */

/* ------------------------------------------------------------------ */
/* reset_body: entered from the reset vector, MMU/caches off, PL1, ARM  */
/* ------------------------------------------------------------------ */
reset_body:
    /* SVC mode, IRQ and FIQ masked (CPSR 0xD3). */
    msr     cpsr_c, #0xD3

    /* VBAR = our vector table (ARMv7-A with the security extensions: the
     * SCTLR.V selector no longer applies, so install VBAR explicitly). */
    ldr     r0, =__vectors
    mcr     p15, 0, r0, c12, c0, 0          /* VBAR */

    /* Clean+invalidate L1 D-cache BEFORE disabling C/M and BEFORE zeroing .bss,
     * so any stale dirty lines left by PBL EDL in SRAM/OCIMEM are flushed first
     * and cannot later overwrite our freshly zeroed .bss or MMU tables. */
    mov     r0, #0
    mcr     p15, 2, r0, c0, c0, 0           /* CSSELR = L1 D-cache */
    isb
    mrc     p15, 1, r1, c0, c0, 0           /* CCSIDR */
    and     r2, r1, #7
    add     r2, r2, #4                      /* r2 = log2(line bytes) */
    ubfx    r3, r1, #3, #10                 /* r3 = max way index */
    clz     r4, r3                          /* r4 = way shift */
    ubfx    r5, r1, #13, #15                /* r5 = max set index */
0:
    mov     r6, r3                          /* way = max_way */
1:
    lsl     r0, r6, r4                      /* way << way_shift */
    lsl     r7, r5, r2                      /* set << line_shift */
    orr     r0, r0, r7
    mcr     p15, 0, r0, c7, c14, 2          /* DCCISW */
    subs    r6, r6, #1
    bge     1b
    subs    r5, r5, #1
    bge     0b
    dsb

    /* SCTLR: MMU (M), alignment check (A), D-cache (C), branch prediction (Z),
     * I-cache (I), high vectors (V), TEX remap (TRE bit 28 set by XBL_SEC!),
     * and Access Flag Enable (AFE bit 29) all off so standard ARMv7-A TEX/C/B
     * short-descriptor attributes apply cleanly when mmu::init() runs. */
    mrc     p15, 0, r0, c1, c0, 0
    ldr     r1, =0x30003807                 /* AFE|TRE|V|I|Z|C|A|M */
    bic     r0, r0, r1
    mcr     p15, 0, r0, c1, c0, 0
    dsb
    isb

    /* Invalidate I-cache, branch predictor, and unified TLB after disabling MMU. */
    mov     r0, #0
    mcr     p15, 0, r0, c7, c5, 0           /* ICIALLU */
    mcr     p15, 0, r0, c7, c5, 6           /* BPIALL */
    mcr     p15, 0, r0, c8, c7, 0           /* TLBIALL */
    dsb
    isb

    /* One stack per mode.  Grows down; the tops come from link.ld. */
    msr     cpsr_c, #0xD3                   /* SVC */
    ldr     sp, =__stack_svc_top
    msr     cpsr_c, #0xD2                   /* IRQ */
    ldr     sp, =__stack_irq_top
    msr     cpsr_c, #0xD1                   /* FIQ */
    ldr     sp, =__stack_fiq_top
    msr     cpsr_c, #0xD7                   /* ABT */
    ldr     sp, =__stack_abt_top
    msr     cpsr_c, #0xDB                   /* UND */
    ldr     sp, =__stack_und_top
    msr     cpsr_c, #0xDF                   /* SYS: the Rust/executor stack */
    ldr     sp, =__stack_sys_top

    /* VFP: CP10/CP11 full access in CPACR, then FPEXC.EN (0x40000000).
     * Rust for armv7a-none-eabi uses the soft-float ABI, so this is for any
     * future float code and to match the stock entry (apps.elf does the same,
     * sim/a7/README.md §2 step 2). */
    mrc     p15, 0, r0, c1, c0, 2           /* CPACR */
    ldr     r1, =0x00F00000                 /* CP10/CP11: full access */
    orr     r0, r0, r1
    mcr     p15, 0, r0, c1, c0, 2
    isb
    ldr     r0, =0x40000000                 /* FPEXC.EN */
    fmxr    fpexc, r0
    isb

    /* Clear .bss (which also holds the stacks and the MMU tables).  Caches
     * and MMU are off, so these stores go straight to RAM. */
    ldr     r0, =__bss_start
    ldr     r1, =__bss_end
    mov     r2, #0
1:
    cmp     r0, r1
    bhs     2f
    str     r2, [r0], #4
    b       1b
2:

    /* Into Rust (A32).  blx honours the symbol's instruction-state bit. */
    ldr     r0, =rust_entry
    blx     r0
3:
    b       3b
    .ltorg

/* ------------------------------------------------------------------ */
/* IRQ: save caller-saved regs on SP_irq, dispatch, restore            */
/* ------------------------------------------------------------------ */
    .section .text.irq, "ax"
    .type    _irq, %function
_irq:
    sub     lr, lr, #4                      /* IRQ return address is lr-4 */
    push    {{r0-r3, r12, lr}}
    and     r0, sp, #4                      /* keep the stack 8-byte aligned */
    sub     sp, sp, r0
    push    {{r0, lr}}
    bl      rust_irq_dispatch
    pop     {{r0, lr}}
    add     sp, sp, r0
    pop     {{r0-r3, r12, lr}}
    movs    pc, lr                          /* restore CPSR from SPSR_irq */
    .ltorg
    .size    _irq, . - _irq

/* ------------------------------------------------------------------ */
/* FIQ                                                                 */
/* ------------------------------------------------------------------ */
    .section .text.fiq, "ax"
    .type    _fiq, %function
_fiq:
    sub     lr, lr, #4
    push    {{r0-r3, r12, lr}}
    and     r0, sp, #4
    sub     sp, sp, r0
    push    {{r0, lr}}
    bl      rust_fiq_dispatch
    pop     {{r0, lr}}
    add     sp, sp, r0
    pop     {{r0-r3, r12, lr}}
    movs    pc, lr
    .ltorg
    .size    _fiq, . - _fiq

/* ------------------------------------------------------------------ */
/* Fault-safe MMIO probe helpers (Linux-style extable fixup in _dabt)  */
/* ------------------------------------------------------------------ */
    .section .bss.probe, "aw", %nobits
    .align 2
    .global __mmio_probe_fixup
__mmio_probe_fixup:
    .space 4

    .section .text.probe, "ax"
    .global probe_mmio_read32
    .type   probe_mmio_read32, %function
/* extern "C" fn probe_mmio_read32(addr: usize, out: *mut u32) -> u32 (1=ok, 0=abort) */
probe_mmio_read32:
    ldr     r2, =__mmio_probe_fixup
    ldr     r3, =1f
    str     r3, [r2]
    dsb     sy
    ldr     r3, [r0]
    dsb     sy
    mov     r0, #0
    str     r0, [r2]
    str     r3, [r1]
    mov     r0, #1
    bx      lr
1:
    mov     r0, #0
    bx      lr
    .ltorg
    .size   probe_mmio_read32, . - probe_mmio_read32

    .global probe_mmio_write32
    .type   probe_mmio_write32, %function
/* extern "C" fn probe_mmio_write32(addr: usize, val: u32) -> u32 (1=ok, 0=abort) */
probe_mmio_write32:
    ldr     r2, =__mmio_probe_fixup
    ldr     r3, =1f
    str     r3, [r2]
    dsb     sy
    str     r1, [r0]
    dsb     sy
    mov     r0, #0
    str     r0, [r2]
    mov     r0, #1
    bx      lr
1:
    mov     r0, #0
    bx      lr
    .ltorg
    .size   probe_mmio_write32, . - probe_mmio_write32

/* ------------------------------------------------------------------ */
/* Fatal exceptions: rust_fault(kind, far, fsr) prints and never returns */
/*   kind: 1 = undefined, 2 = svc, 3 = prefetch abort, 4 = data abort   */
/* ------------------------------------------------------------------ */
    .section .text.fault, "ax"
    .type    _undef, %function
_undef:
    mov     r0, #1
    mov     r1, #0
    mov     r2, #0
    b       _fault

    .type    _svc, %function
_svc:
    mov     r0, #2
    mov     r1, #0
    mov     r2, #0
    b       _fault

    .type    _pabt, %function
_pabt:
    mov     r0, #3
    mrc     p15, 0, r1, c6, c0, 2           /* IFAR */
    mrc     p15, 0, r2, c5, c0, 1           /* IFSR */
    b       _fault

    .type    _dabt, %function
_dabt:
    push    {{r0-r2}}
    ldr     r0, =__mmio_probe_fixup
    ldr     r1, [r0]
    cmp     r1, #0
    beq     2f
    mov     r2, #0
    str     r2, [r0]
    mov     lr, r1
    pop     {{r0-r2}}
    movs    pc, lr
2:
    pop     {{r0-r2}}
    mov     r0, #4
    mrc     p15, 0, r1, c6, c0, 0           /* DFAR */
    mrc     p15, 0, r2, c5, c0, 0           /* DFSR */
    b       _fault

    .type    _reserved, %function
_reserved:
_reserved_loop:
    b       _reserved_loop

    .type    _fault, %function
_fault:
    push    {{r0-r3, r12, lr}}
    bl      rust_fault                      /* never returns */
_fault_loop:
    b       _fault_loop
    .ltorg

/* ------------------------------------------------------------------ */
/* Symbol catalogue: the pointers _start loads, exported for the link.  */
/* ------------------------------------------------------------------ */
    .section .rodata.start_consts, "a"
    .align 2
    .global __start_image_base
__start_image_base:
    .word   __vectors
"#
);

/// Entry point called from `_start` with .bss cleared and stacks live.
///
/// `extern "C"` + `#[no_mangle]`: the reset stub does `ldr r0, =rust_entry;
/// blx r0`, so the symbol must keep its C name.
#[no_mangle]
pub extern "C" fn rust_entry() -> ! {
    crate::main()
}

/// IRQ dispatcher called from `_irq` in IRQ mode with the caller-saved
/// registers already on the IRQ stack.
#[no_mangle]
pub extern "C" fn rust_irq_dispatch() {
    crate::irq_dispatch()
}

/// FIQ dispatcher, same shape.
#[no_mangle]
pub extern "C" fn rust_fiq_dispatch() {
    crate::fiq_dispatch()
}

/// Fatal exception handler.  Runs in the mode that took the fault, on that
/// mode's stack, and never returns.
#[no_mangle]
pub extern "C" fn rust_fault(kind: u32, far: u32, fsr: u32) -> ! {
    crate::fault(kind, far, fsr)
}
