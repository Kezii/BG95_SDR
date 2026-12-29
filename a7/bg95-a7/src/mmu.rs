//! Board MMU wrapper for `bg95-a7` binding linker-script page-table symbols
//! (`__mmu_l1`, `__mmu_l2`, `__mmu_l2_ddr`, `__dma_buf_start/end`) to the
//! reusable ARMv7-A MMU driver in [`bg95_hal::a7::mmu`].

#![allow(dead_code, unused_imports)]

use core::ptr;

pub use bg95_hal::a7::mmu::{
    cntfrq, cntpct, map_smem, map_smem_window, midr, translate, Kind, MmuInfo, Translation,
    DDR_BASE, DDR_END, DEVICE_BASE, SMEM_HOLE_END, SMEM_HOLE_VA, SMEM_PA, SMEM_SIZE, SMEM_TAIL_PA,
    SMEM_TAIL_VA, SMEM_VA,
};

#[cfg(feature = "edl")]
pub const IMAGE_BASE: usize = bg95_hal::a7::mmu::EDL_IMAGE_BASE;
#[cfg(not(feature = "edl"))]
pub const IMAGE_BASE: usize = bg95_hal::a7::mmu::APPS_IMAGE_BASE;

extern "C" {
    static mut __mmu_l1: [u32; 4096];
    static mut __mmu_l2: [u32; 256];
    static __dma_buf_start: u8;
    static __dma_buf_end: u8;
}

/// Build the board page tables and enable the Cortex-A7 MMU and L1 caches.
pub fn init() -> MmuInfo {
    let l1 = ptr::addr_of_mut!(__mmu_l1) as *mut u32;
    let l2 = ptr::addr_of_mut!(__mmu_l2) as *mut u32;
    let dma_range = Some((
        ptr::addr_of!(__dma_buf_start) as usize,
        ptr::addr_of!(__dma_buf_end) as usize,
    ));

    #[cfg(feature = "edl")]
    // SAFETY: `__mmu_l1` (16 KiB aligned) and `__mmu_l2` (1 KiB aligned) are reserved in `link_edl.x`.
    unsafe {
        bg95_hal::a7::mmu::init_edl_sram(l1, l2, dma_range)
    }

    #[cfg(not(feature = "edl"))]
    {
        extern "C" {
            static mut __mmu_l2_ddr: [u32; 256];
        }
        let l2_ddr = ptr::addr_of_mut!(__mmu_l2_ddr) as *mut u32;
        // SAFETY: `__mmu_l1`, `__mmu_l2`, and `__mmu_l2_ddr` are reserved & aligned in `link.ld`.
        unsafe { bg95_hal::a7::mmu::init_apps_ddr(l1, l2, Some(l2_ddr), dma_range) }
    }
}
