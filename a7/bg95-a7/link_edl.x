/* BG95-M3 / MDM9205 Cortex-A7 Volatile EDL/Sahara SRAM image (`feature = "edl"`).
 *
 * Matches `prog_firehose_nand_mdm9x05.elf`'s proven PBL + XBL_SEC on-chip SRAM
 * memory map so PBL EDL (`05c6:9008`) loads this image directly over Sahara
 * (`MODE_IMAGE_TX`) with zero NAND writes:
 *
 *   Boot IMEM (code):   0x08C16000..0x08C2FFFF (104 KiB) -> .text, .rodata, .data
 *   Boot IMEM (bss):    0x08C30000..0x08C5FFFF (192 KiB) -> L1/L2 MMU tables,
 *                                                           uncached .dma_buf (DWC3),
 *                                                           .bss, per-mode stacks
 *   OCIMEM (XBL_SEC):   0x08600000..0x0861FFFF (128 KiB) -> RESERVED for PBL/XBL_SEC
 *   OCIMEM (DSP):       0x08620000..0x08627FFF ( 32 KiB) -> RESERVED for volatile
 *                                                           Hexagon DSP binary
 *                                                           (bg95_dsp_edl.bin)
 *   OCIMEM (IPC):       0x08628000..0x0863FFFF ( 96 KiB) -> RESERVED for SdrSmemCtrl
 *                                                           ("SDRC" @ 0x08628000) +
 *                                                           IQRN ring (@ 0x08628110)
 *
 * `_start` sits at `0x08C16000` in ARM32 mode (e_entry bit 0 == 0), matching
 * PBL's ARM32 branch convention.
 */

ENTRY(_start)

PHDRS
{
    text   PT_LOAD FLAGS(5); /* R E  Boot IMEM: .vectors, .text, .rodata */
    data   PT_LOAD FLAGS(6); /* R W  Boot IMEM: .data                    */
}

MEMORY
{
    IMEM     (rwx) : ORIGIN = 0x08C16000, LENGTH = 104K
    IMEM_BSS (rw)  : ORIGIN = 0x08C30000, LENGTH = 192K
}

SECTIONS
{
    /* ---- Boot IMEM: code + read-only data (file-backed) --------------- */
    .text ORIGIN(IMEM) :
    {
        __vector_base = .;
        KEEP(*(.vectors))               /* 8-entry ARM32 vector table      */
        KEEP(*(.text._start))
        *(.text .text.*)
        *(.rodata .rodata.*)
        . = ALIGN(4);
        __text_end = .;
    } > IMEM :text

    /* ---- Boot IMEM: initialized data (file-backed, page-aligned) ------ */
    .data : ALIGN(0x1000)
    {
        __data_start = .;
        *(.data .data.*)
        . = ALIGN(4);
        __data_end = .;
        __imem_end = .;
        __image_end = .;
    } > IMEM :data

    /* ---- Boot IMEM BSS (0x08C30000..0x08C5FFFF): MMU, DMA, .bss, stacks */
    .imem_bss ORIGIN(IMEM_BSS) (NOLOAD) :
    {
        __bss_start = .;

        /* 16 KiB-aligned L1 MMU table right at 0x08C30000 */
        . = ALIGN(0x4000);
        __mmu_l1 = .;
        . += 0x4000;

        /* 1 KiB-aligned L2 table for Boot IMEM 4 KiB page attributes */
        . = ALIGN(0x400);
        __mmu_l2 = .;
        . += 0x400;

        /* Dedicated 4 KiB page (0x08C3_5000..0x08C3_5FFF) mapped Normal Non-Cacheable
         * for hardware DMA-coherent DWC3 TRBs / event ring / bounce buffers.
         * Everything else in Boot IMEM stays Normal WBWA Non-Shareable so Cortex-A7
         * LDREX/STREX atomics (embassy-executor) execute in the local monitor! */
        . = ALIGN(0x1000);
        __dma_buf_start = .;
        KEEP(*(.dma_buf .dma_buf.*))
        . = ALIGN(0x1000);
        __dma_buf_end = .;

        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(16);

        /* Per-mode ARM stacks (grows down). Fits comfortably inside Boot IMEM. */
        __stack_svc_bottom = .;
        . += 0x1000;                    /*  4 KiB SVC */
        __stack_svc_top = .;

        __stack_irq_bottom = .;
        . += 0x1000;                    /*  4 KiB IRQ */
        __stack_irq_top = .;

        __stack_fiq_bottom = .;
        . += 0x0400;                    /*  1 KiB FIQ */
        __stack_fiq_top = .;

        __stack_abt_bottom = .;
        . += 0x0400;                    /*  1 KiB ABT */
        __stack_abt_top = .;

        __stack_und_bottom = .;
        . += 0x0400;                    /*  1 KiB UND */
        __stack_und_top = .;

        __stack_sys_bottom = .;
        . += 0x3000;                    /* 12 KiB SYS (Rust/Embassy executor) */
        __stack_sys_top = .;

        . = ALIGN(16);
        __bss_end = .;
        __imem_bss_end = .;
    } > IMEM_BSS :NONE

    /DISCARD/ :
    {
        *(.ARM.exidx*)
        *(.ARM.extab*)
        *(.comment)
        *(.note*)
    }

    ASSERT(__imem_end <= ORIGIN(IMEM) + LENGTH(IMEM),
           "bg95-a7 EDL code/data exceeds 0x08C16000..0x08C2FFFF")
    ASSERT(__imem_bss_end <= ORIGIN(IMEM_BSS) + LENGTH(IMEM_BSS),
           "bg95-a7 EDL Boot IMEM .bss/stacks exceed 0x08C30000..0x08C5FFFF")
    ASSERT(__mmu_l1 == 0x08C30000, "__mmu_l1 must sit at 0x08C30000 in EDL build")
    ASSERT((__mmu_l1 & 0x3FFF) == 0, "__mmu_l1 is not 16 KiB aligned")
    ASSERT((__mmu_l2 & 0x3FF) == 0, "__mmu_l2 is not 1 KiB aligned")
}
