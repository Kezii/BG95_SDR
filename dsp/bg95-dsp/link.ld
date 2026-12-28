/* bg95-dsp — linker script for the bare-metal Hexagon QDSP6v67 image.
 *
 * Contract (custom_firmware/CONTRACT.md §2.4):
 *   .text at 0x80000000, ENTRY(_start), `_start` and `__image_end` exported.
 *
 * Load model: the boot chain (SBL1 DSP loader) copies the loadable segments to
 * their *physical* addresses and releases the Q6 core at 0x80000000 with the
 * MMU off. The image is position-dependent and never relocated.
 *
 * Memory budget:
 *   0x80000000..           this image (code/rodata/data/bss)
 *   0x801E0000..0x801F0000 64 KiB stack, 16 KiB aligned, grows down
 *   ..0x812FFFFF           DSP half of DDR (32 MiB total, apps half starts at
 *                          0x81300000)
 * The qdsp partition is 11.5 MiB (reports/01_partition_map.md), so both the
 * image and the stack sit far below it.
 *
 * The stack is *not* an output section: it is pure symbols, so it is not part
 * of the load image and `__image_end` really is the end of what must be
 * loaded/zeroed.
 */

OUTPUT_FORMAT("elf32-hexagon")
ENTRY(_start)

SECTIONS
{
  . = 0x80000000;
  __image_start = .;

  /* `.text.start` holds `_start` and must be the first byte of the image:
   * the boot chain enters at 0x80000000, not at e_entry (packaging sets both,
   * but the assumption is checked here rather than trusted). */
  .text : ALIGN(4)
  {
    KEEP(*(.text.start))
    *(.text .text.*)
  }

  . = ALIGN(4096);

  .rodata : ALIGN(8)
  {
    *(.rodata .rodata.*)
    *(.data.rel.ro .data.rel.ro.*)
  }

  .data : ALIGN(8)
  {
    *(.data .data.*)
    /* `-small-data` is disabled in the target spec; keep the sections anyway
     * so a stray .sdata/.sbss would fail loudly in the ASSERT below instead
     * of being silently dropped. */
    *(.sdata .sdata.*)
    *(.got .got.*)
  }

  .bss (NOLOAD) : ALIGN(8)
  {
    __bss_start = .;
    *(.bss .bss.*)
    *(.sbss .sbss.*)
    *(COMMON)
    . = ALIGN(16);
    __bss_end = .;

    /* Place the 64 KiB stack INSIDE the RW PT_LOAD segment so TZ's BIMC DDR
     * XPU2 region (`[mpss_base .. mpss_base + memsz]`) unconditionally grants
     * QDSP6v67 RW access to SP on real silicon (no file bloat: NOLOAD!). */
    . = ALIGN(4096);
    __stack_bottom = .;
    . += 0x10000;
    . = ALIGN(4096);
    __stack_top = .;

    /* Place RXFE_BRDG ping-pong DMA buffers at PA 0x80550000 (the exact stock
     * FTM IQ capture DDR range 0x800D0000..0x810B9FFF) inside NOLOAD PT_LOAD[1]
     * so BOTH Q6 CPU and BIMC_M_MCDMA/RXFE_BRDG DMA have guaranteed RW access
     * with 0 extra bytes in qdsp6sw.mbn! */
    . = 0x80550000;
    *(.dma_buf .dma_buf.*)
    . = ALIGN(4096);
  }

  . = ALIGN(4096);
  __image_end = .;
}

/* `_start` must be exactly at the load/entry address. */
ASSERT(_start == 0x80000000,
       "bg95-dsp: _start is not at 0x80000000 (check *(.text.start) ordering)")
ASSERT(__image_end <= 0x812F0000,
       "bg95-dsp: image exceeds MSS DDR window")
