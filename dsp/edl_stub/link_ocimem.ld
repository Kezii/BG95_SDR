/* Hexagon QDSP6v67 linker script for volatile OCIMEM DSP binary (0x08620000, max 32 KiB) */
ENTRY(_start)

MEMORY
{
    DSP_OCIMEM (rwx) : ORIGIN = 0x08620000, LENGTH = 32K
}

SECTIONS
{
    .text ORIGIN(DSP_OCIMEM) :
    {
        KEEP(*(.text.start))
        *(.text .text.*)
        *(.rodata .rodata.*)
        . = ALIGN(16);
    } > DSP_OCIMEM

    .data : ALIGN(16)
    {
        *(.data .data.*)
        *(.sdata .sdata.*)
        . = ALIGN(16);
    } > DSP_OCIMEM

    .bss (NOLOAD) : ALIGN(16)
    {
        __bss_start = .;
        *(.bss .bss.*)
        *(.sbss .sbss.*)
        *(COMMON)
        . = ALIGN(16);
        __bss_end = .;
    } > DSP_OCIMEM

    __stack_top = ORIGIN(DSP_OCIMEM) + LENGTH(DSP_OCIMEM) - 16;

    /DISCARD/ :
    {
        *(.comment)
        *(.note*)
        *(.eh_frame*)
    }

    ASSERT(__bss_end + 1024 <= ORIGIN(DSP_OCIMEM) + LENGTH(DSP_OCIMEM),
           "bg95_dsp_edl exceeds 32 KiB OCIMEM budget")
}
