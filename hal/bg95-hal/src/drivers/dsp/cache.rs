//! Hexagon QDSP6v67 L1/L2 data cache maintenance and synchronization barriers.
//!
//! Safe no-ops on non-Hexagon targets so DMA-aware drivers compile cleanly on host.

/// Full Hexagon memory and instruction synchronization barrier (`syncht; barrier`).
#[inline(always)]
pub fn dmb() {
    crate::mmio::barrier();
}

/// Clean and invalidate L1/L2 D-cache lines covering `words` 32-bit words at `ptr`
/// (`dccleaninva`) before handing a buffer to hardware DMA.
#[inline]
pub fn dccleaninva_words(ptr: *const u32, words: usize) {
    #[cfg(target_arch = "hexagon")]
    {
        let start = (ptr as usize) & !31usize;
        let end = (ptr as usize).wrapping_add(words * 4);
        let mut p = start;
        while p < end {
            // SAFETY: `dccleaninva` is legal in supervisor mode (`SSR.UM=0`) and is
            // a safe no-op when `DCEN=0`.
            unsafe {
                core::arch::asm!(
                    "dccleaninva({0})",
                    in(reg) p,
                    options(nostack, preserves_flags)
                );
            }
            p = p.wrapping_add(32);
        }
        dmb();
    }
    #[cfg(not(target_arch = "hexagon"))]
    {
        let _ = (ptr, words);
    }
}

/// Invalidate L1/L2 D-cache lines covering `words` 32-bit words at `ptr` (`dcinva`)
/// after hardware DMA has written into memory.
#[inline]
pub fn dcinva_words(ptr: *const u32, words: usize) {
    #[cfg(target_arch = "hexagon")]
    {
        let start = (ptr as usize) & !31usize;
        let end = (ptr as usize).wrapping_add(words * 4);
        let mut p = start;
        while p < end {
            // SAFETY: `dcinva` is legal in supervisor mode (`SSR.UM=0`) and is a
            // safe no-op when `DCEN=0`.
            unsafe {
                core::arch::asm!(
                    "dcinva({0})",
                    in(reg) p,
                    options(nostack, preserves_flags)
                );
            }
            p = p.wrapping_add(32);
        }
        dmb();
    }
    #[cfg(not(target_arch = "hexagon"))]
    {
        let _ = (ptr, words);
    }
}
