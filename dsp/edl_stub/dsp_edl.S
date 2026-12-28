/*
 * dsp_edl.S -- Minimal Hexagon QDSP6v67 reset entry for volatile EDL SDR engine.
 *
 * Placed at the exact start of `.text.start` (offset 0 of flat binary):
 *   - Hardware volatile EDL build: base 0x08620000 (OCIMEM, QDSP6SS_RST_EVB = 0x00862000)
 *   - QEMU mdm9205 verification build: base 0x80000000 (DDR)
 *
 * Sets up stack pointer `r29` (`__stack_top`) and frame pointer `r30 = 0`,
 * clears `.bss` (`__bss_start..__bss_end`), and calls `dsp_edl_main()`.
 */

    .section .text.start, "ax", @progbits
    .p2align 4
    .global _start
    .type _start, @function
_start:
    /* Set up stack pointer (16-byte aligned) and clear frame pointer */
    {
        r29 = ##__stack_top
        r30 = #0
    }
    /* Zero .bss if __bss_start < __bss_end */
    {
        r0 = ##__bss_start
        r1 = ##__bss_end
        r2 = #0
    }
.Lbss_loop:
    {
        p0 = cmp.gtu(r1, r0)
        if (!p0.new) jump:nt .Lbss_done
    }
    {
        memw(r0++#4) = r2
        jump .Lbss_loop
    }
.Lbss_done:
    /* Memory barrier before entering C engine */
    {
        syncht
    }
    {
        call dsp_edl_main
    }
.Lhalt:
    {
        pause(#16)
    }
    {
        jump .Lhalt
    }
    .size _start, . - _start
