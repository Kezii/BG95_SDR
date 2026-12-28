/* Hexagon QDSP6v67 linker script for QEMU mdm9205 verification ELF (0x80000000) */
ENTRY(_start)

MEMORY
{
    DSP_DDR (rwx) : ORIGIN = 0x80000000, LENGTH = 128K
}

SECTIONS
{
    .text ORIGIN(DSP_DDR) :
    {
        KEEP(*(.text.start))
        *(.text .text.*)
        *(.rodata .rodata.*)
        . = ALIGN(16);
    } > DSP_DDR

    .data : ALIGN(16)
    {
        *(.data .data.*)
        *(.sdata .sdata.*)
        . = ALIGN(16);
    } > DSP_DDR

    .bss (NOLOAD) : ALIGN(16)
    {
        __bss_start = .;
        *(.bss .bss.*)
        *(.sbss .sbss.*)
        *(COMMON)
        . = ALIGN(16);
        __bss_end = .;
    } > DSP_DDR

    __stack_top = ORIGIN(DSP_DDR) + LENGTH(DSP_DDR) - 16;

    /DISCARD/ :
    {
        *(.comment)
        *(.note*)
        *(.eh_frame*)
    }
}
