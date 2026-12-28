/* BG95-M3 / MDM9205 Cortex-A7 image.
 *
 * Contract (custom_firmware/CONTRACT.md §2.3):
 *   - .text at 0x81300000, ENTRY(_start);
 *   - exported symbols `_start` and `__image_end`;
 *   - the image is the `apps` payload: link base 0x81300000, entry `_start`
 *     (reports/reimpl/02_boot_images.md §3.3, reports/reimpl/01_soc.md §2.2).
 *
 * Why the base is 0x81300000 and not 0x80000000: the A7 may only map its own
 * DDR half 0x81300000-0x81FFFFFF in the live map (path_CV §1); the DSP half
 * 0x80000000-0x812FFFFF is L1[0x800..0x812] = 0 in 7/7 dumps.
 *
 * Layout note for the packaging workstream (W5):
 *   one PT_LOAD per flag class is produced (.text + .rodata R E, .data RW,
 *   .bss NOBITS RW).  Nothing is loaded outside DDR, there is no dynamic
 *   relocation, no .ARM.exidx (discarded), no build-id note.
 *
 * `__mmu_l1` is 16 KiB aligned by construction (TTBR0[31:14] is the base).
 */

ENTRY(_start)

/* Two load classes, like the vendor image (one RX for code+rodata, one RW for
 * data+bss).  W5 maps these to MBN PHDRs with distinct p_flags, so the loader
 * does not have to guess.
 *
 *   text : R E   file-backed  (.text + .rodata)
 *   data : R W   .data file-backed, .bss zero-filled (p_filesz < p_memsz)
 */
PHDRS
{
    text PT_LOAD FLAGS(5);
    data PT_LOAD FLAGS(6);
}

MEMORY
{
    /* 4 MiB window from the link base; the `apps` partition is 4.375 MiB
     * (0x2540000-0x29A0000, reports/01_partition_map.md), so the image must
     * stay well below this. */
    DDR (rwx) : ORIGIN = 0x81300000, LENGTH = 4M
}

SECTIONS
{
    /* ---- code + read-only data ---------------------------------------- */
    .text ORIGIN(DDR) :
    {
        __vector_base = .;
        KEEP(*(.vectors))               /* 8-entry ARM (A32) vector table   */
        KEEP(*(.text._start))           /* _start must follow the vectors    */
        *(.text .text.*)
        *(.rodata .rodata.*)
        . = ALIGN(4);
        __text_end = .;
    } > DDR :text

    /* ---- initialised data --------------------------------------------- */
    .data : ALIGN(4)
    {
        __data_start = .;
        *(.data .data.*)
        . = ALIGN(4);
        __data_end = .;
    } > DDR :data

    /* ---- zeroed data, per-mode stacks, MMU tables --------------------- */
    .bss (NOLOAD) : ALIGN(16)
    {
        __bss_start = .;
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(16);

        /* Per-mode stacks.  The SYS stack is the Rust/executor stack;
         * IRQ/FIQ hold the exception frames; SVC/ABT/UND exist so that a
         * fault never lands on an uninitialised SP.  Grows down. */
        __stack_svc_bottom = .;
        . += 0x2000;                    /*  8 KiB SVC */
        __stack_svc_top = .;

        __stack_irq_bottom = .;
        . += 0x4000;                    /* 16 KiB IRQ */
        __stack_irq_top = .;

        __stack_fiq_bottom = .;
        . += 0x2000;                    /*  8 KiB FIQ */
        __stack_fiq_top = .;

        __stack_abt_bottom = .;
        . += 0x2000;                    /*  8 KiB ABT */
        __stack_abt_top = .;

        __stack_und_bottom = .;
        . += 0x2000;                    /*  8 KiB UND */
        __stack_und_top = .;

        __stack_sys_bottom = .;
        . += 0x4000;                    /* 16 KiB SYS (Rust main) */
        __stack_sys_top = .;

        /* Short-descriptor page tables (src/mmu.rs).  4096 x u32 L1 needs
         * 16 KiB and a 16 KiB-aligned base; the two coarse L2 tables (SMEM
         * 0x0190_0000 and DDR .dma_buf 1 MiB section) are 256 x u32 = 1 KiB
         * each.  All live in .bss and are cleared by _start. */
        . = ALIGN(0x4000);
        __mmu_l1 = .;
        . += 0x4000;
        . = ALIGN(0x400);
        __mmu_l2 = .;
        . += 0x400;
        . = ALIGN(0x400);
        __mmu_l2_ddr = .;
        . += 0x400;

        /* Dedicated 4 KiB-aligned DMA buffer pages mapped Normal Non-Cacheable
         * (L2_NORM_NC | L2_XN) by mmu::init() for DWC3 evbuf, TRBs, and the
         * 16 x 4 KiB circular Bulk IN ring.  Kept NOLOAD so apps.mbn stays
         * small on NAND; _start clears __bss_start..__bss_end at reset. */
        . = ALIGN(0x1000);
        __dma_buf_start = .;
        KEEP(*(.dma_buf .dma_buf.*))
        . = ALIGN(0x1000);
        __dma_buf_end = .;

        . = ALIGN(16);
        __bss_end = .;
        __image_end = .;
    } > DDR :data

    /* No unwinding in a no_std panic=abort image; dropping these keeps the
     * ELF to the three loadable classes above (and avoids a PT_ARM_EXIDX
     * program header that the sim loader would otherwise have to skip). */
    /DISCARD/ :
    {
        *(.ARM.exidx*)
        *(.ARM.extab*)
        *(.comment)
        *(.note*)
    }

    ASSERT(__image_end <= ORIGIN(DDR) + LENGTH(DDR),
           "bg95-a7 image exceeds the 4 MiB DDR window")
    ASSERT((__mmu_l1 & 0x3FFF) == 0, "__mmu_l1 is not 16 KiB aligned")
    ASSERT((__mmu_l2 & 0x3FF) == 0, "__mmu_l2 is not 1 KiB aligned")
    ASSERT((__mmu_l2_ddr & 0x3FF) == 0, "__mmu_l2_ddr is not 1 KiB aligned")
    ASSERT((__dma_buf_start & 0xFFF) == 0, "__dma_buf_start is not 4 KiB aligned")
    ASSERT((__dma_buf_end & 0xFFF) == 0, "__dma_buf_end is not 4 KiB aligned")
    ASSERT(__dma_buf_start == __dma_buf_end ||
           ((__dma_buf_start & 0xFFF00000) == ((__dma_buf_end - 1) & 0xFFF00000)),
           ".dma_buf must reside within a single 1 MiB DDR section")
}
