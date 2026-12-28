//! Cortex-A7 MMU: short-descriptor tables, 1 MiB sections + one L2 coarse
//! table for the SMEM window.
//!
//! # The map (this is the whole policy)
//!
//! | VA range | PA | type | why |
//! |---|---|---|---|
//! | `0x0000_0000-0x0FFF_FFFF` | identity | Device, shared (TEX=0 C=0 B=1), XN, PL1 RW | every A7 peripheral is identity-mapped on this part (47/47 `fixed_va == phys`, reports/17 §3.1) |
//! | `0x0190_0000-0x019F_FFFF` | see below | L2 coarse table, 4 KiB pages | the SMEM window sits *inside* the device aperture, so this one 1 MiB section is split |
//! | `0x8000_0000-0x81FF_FFFF` | identity | Normal, write-back write-allocate (TEX=1 C=1 B=1), inner+outer | A7 DDR half; the DSP half `0x8000_0000-0x812F_FFFF` is mapped too (the XPU, not the MMU, is what denies it) |
//!
//! The SMEM overlay (path_BN/path_BZ, `smem-iq-ring` skill):
//!
//! * `0x0198_0000` -> `0x81E5_2000`, 64 KiB, Device/shared, XN.
//! * Everything else in that 1 MiB section keeps its identity device page, so
//!   the overlay introduces no hole.
//!
//! W^X: with 1 MiB sections the image's code, stacks and .bss share a section,
//! so per-page W^X inside the image is **not** expressible at this granularity.
//! What is done: `0x8130_0000-0x816F_FFFF` (image + 4 MiB of room) is
//! executable, and everything above `0x8170_0000` is XN.  The L2 table is used
//! only for the SMEM window.  A finer W^X needs a second L2 table over the
//! image; that is a deliberate non-goal of this rung.
//!
//! Grades: the register bits used here (TTBR0/TTBCR/DACR/SCTLR, TEX/C/B/AP/S/
//! XN, coarse + small-page descriptors) are architectural ARMv7-A short-
//! descriptor formats; the *map* follows the live A7 map in
//! reports/reimpl/01_soc.md §2.2 (`path_CV` §1) and the SMEM window in
//! ARCHITECTURE.md §3.  Nothing here is device-specific guesswork except the
//! SMEM VA/PA/size, which are the live values.

#![cfg_attr(feature = "edl", allow(dead_code))]

use core::ptr;

use aarch32_cpu::asm::{dsb, isb};

// ---------------------------------------------------------------------------
// Map constants
// ---------------------------------------------------------------------------

/// Link base / entry of this image (`0x08C1_6000` in EDL SRAM, `0x8130_0000` in DDR apps).
#[cfg(feature = "edl")]
pub const IMAGE_BASE: usize = 0x08C1_6000;
#[cfg(not(feature = "edl"))]
pub const IMAGE_BASE: usize = 0x8130_0000;

/// Volatile EDL on-chip SRAM sections (`feature = "edl"`).
#[cfg(feature = "edl")]
pub const OCIMEM_SECTION: usize = 0x0860_0000;
#[cfg(feature = "edl")]
pub const IMEM_SECTION: usize = 0x08C0_0000;
#[cfg(feature = "edl")]
const EDL_DEVICE_END: usize = 0x0C00_0000;

/// A7 DDR half base / end (reports/reimpl/01_soc.md §2.2).
pub const DDR_BASE: usize = 0x8000_0000;
pub const DDR_END: usize = 0x8200_0000;
/// Identity device aperture (everything below DDR).
pub const DEVICE_BASE: usize = 0x0000_0000;
#[cfg(not(feature = "edl"))]
pub const DEVICE_END: usize = 0x1000_0000;
/// Section index at which DDR stops being executable (see `W^X` above).
#[cfg(not(feature = "edl"))]
const DDR_EXEC_END: usize = 0x8170_0000;

/// SMEM window: A7 VA -> PA.
///
/// The *usable* window is 0x4c000 bytes, not 64 KiB: the DSP alias and the A7
/// mapping both stop at SMEM+0x4bfff (`sdr_tools/smem_ring.py`
/// `SMEM_DSP_SIZE`, `smem-iq-ring` skill "usable window 0x00000..0x4bfff").
/// The IQ ring's header is at SMEM+0x25d10 and its 64 KiB data area at
/// SMEM+0x25e10..0x35e10, i.e. *outside* a 64 KiB window — that is the
/// correction that made this 0x4c000.
pub const SMEM_VA: usize = 0x0198_0000;
pub const SMEM_PA: usize = 0x81E5_2000;
/// 76 x 4 KiB pages: SMEM+0x00000..0x4bfff.
pub const SMEM_SIZE: usize = 0x0004_C000;

/// The one page above the hole: A7 VA 0x019e_d000 -> PA 0x81eb_f000
/// (SMEM+0x6d000).  The live A7 L2 maps exactly this extra index (`0xED`,
/// `path_BZ` §1.2, `sdr_tools/smem_ring.py`: "plus one page at 0x6d000").
pub const SMEM_TAIL_VA: usize = 0x019E_D000;
pub const SMEM_TAIL_PA: usize = 0x81EB_F000;

/// SMEM+0x4c000..0x6cfff is a **hole**, and it is a measured trap: the live
/// A7 L2 leaves indices 0xCC..0xEC invalid, so 0x019c_c000 is an unmapped VA
/// and an access there resets the A7 (`smem-iq-ring` skill, 2/2).  Those pages
/// are therefore left *faulting* here too — never "completed" for symmetry.
pub const SMEM_HOLE_VA: usize = 0x019C_C000;
/// End of the hole (exclusive): the `0x6d000` page starts here.
#[allow(dead_code)] // documented boundary; the mapping code uses the indices
pub const SMEM_HOLE_END: usize = 0x019E_D000;

/// The 1 MiB section that owns the only L2 coarse table.
const SMEM_SECTION: usize = 0x0190_0000;

const SECTION_SIZE: usize = 0x0010_0000;
const PAGE_SIZE: usize = 0x0000_1000;

// ---------------------------------------------------------------------------
// Descriptor bits (ARMv7-A short-descriptor format)
// ---------------------------------------------------------------------------

// L1
const L1_COARSE: u32 = 0b01;
const L1_SECTION: u32 = 0b10;
const L1_AP_SHIFT: u32 = 10; // AP[1:0]
const L1_AP_PL1_RW: u32 = 0b01 << L1_AP_SHIFT; // PL1 RW, PL0 no access
const L1_TEX_SHIFT: u32 = 12;

// L2 small page (4 KiB): bits differ from the section format on purpose.
const L2_PAGE: u32 = 0b10; // bit1 = 1; bit0 is XN
const L2_XN: u32 = 1 << 0;
const L2_AP_SHIFT: u32 = 4;
const L2_AP_PL1_RW: u32 = 0b01 << L2_AP_SHIFT;
const L2_TEX_SHIFT: u32 = 6;

// B/C bits are shared between section and page descriptors.
const ATTR_B: u32 = 1 << 2;
const ATTR_C: u32 = 1 << 3;

/// Device, shared (`TEX=0 C=0 B=1`): Device-nGnRE.
const DEV_SECTION: u32 = ATTR_B;
/// Normal, write-back write-allocate (`TEX=001 C=1 B=1`).
const NORM_SECTION: u32 = ATTR_B | ATTR_C | (1 << L1_TEX_SHIFT);
/// Normal, non-cacheable, non-shareable (`TEX=001 C=0 B=0 S=0`) — DMA-coherent
/// without asserting AXI exclusive locks on non-cacheable SRAM.
#[cfg(feature = "edl")]
const NORM_NC_SECTION: u32 = 1 << L1_TEX_SHIFT;
/// L2 small page: Normal, write-back write-allocate, non-shareable (`TEX=001 C=1 B=1 S=0`).
/// Keeps Cortex-A7 `LDREX`/`STREX` atomics (embassy-executor) in the local monitor!
const L2_NORM_WBWA: u32 = ATTR_B | ATTR_C | (1 << L2_TEX_SHIFT);
/// L2 small page: Normal, non-cacheable, non-shareable (`TEX=001 C=0 B=0 S=0`) for `.dma_buf`.
const L2_NORM_NC: u32 = 1 << L2_TEX_SHIFT;

/// `DACR`: client for all 16 domains (the live value, path_CO §1.1).
const DACR_CLIENT_ALL: u32 = 0x5555_5555;

const SCTLR_M: u32 = 1 << 0;
const SCTLR_A: u32 = 1 << 1;
const SCTLR_C: u32 = 1 << 2;
const SCTLR_Z: u32 = 1 << 11;
const SCTLR_I: u32 = 1 << 12;

// ---------------------------------------------------------------------------
// Tables (allocated by link.ld in .bss)
// ---------------------------------------------------------------------------

extern "C" {
    static mut __mmu_l1: [u32; 4096];
    static mut __mmu_l2: [u32; 256];
}

fn l1() -> *mut u32 {
    // SAFETY: `__mmu_l1` is a 16 KiB .bss array defined by link.ld (asserted
    // 16 KiB-aligned there).  We take a raw pointer, never a reference, so no
    // aliasing rule is violated; the table is only touched from this module.
    ptr::addr_of_mut!(__mmu_l1) as *mut u32
}

fn l2() -> *mut u32 {
    // SAFETY: `__mmu_l2` is a 1 KiB .bss array defined by link.ld (asserted
    // 1 KiB-aligned there); same raw-pointer discipline as `l1`.
    ptr::addr_of_mut!(__mmu_l2) as *mut u32
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

/// What `init()` installed, for the boot banner.
#[derive(Clone, Copy, Debug)]
pub struct MmuInfo {
    pub l1_pa: usize,
    pub device_sections: usize,
    pub normal_sections: usize,
    pub smem_pages: usize,
}

/// Which descriptor a `translate()` walk landed on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Section,
    SmallPage,
}

/// Result of a debug page-table walk.
#[derive(Clone, Copy, Debug)]
pub struct Translation {
    pub pa: usize,
    pub kind: Kind,
    /// The descriptor that produced the translation (for attribute checks).
    pub descriptor: u32,
}

impl Translation {
    pub fn is_device(&self) -> bool {
        match self.kind {
            Kind::Section => (self.descriptor & (ATTR_B | ATTR_C | (7 << L1_TEX_SHIFT)))
                == DEV_SECTION,
            Kind::SmallPage => {
                (self.descriptor & (ATTR_B | ATTR_C | (7 << L2_TEX_SHIFT))) == DEV_SECTION
            }
        }
    }

    pub fn is_xn(&self) -> bool {
        match self.kind {
            Kind::Section => self.descriptor & (1 << 4) != 0,
            Kind::SmallPage => self.descriptor & L2_XN != 0,
        }
    }
}

/// Build the tables, enable the MMU and the caches.
///
/// Preconditions: MMU and caches off (guaranteed by `_start`), .bss cleared,
/// the stacks in `.bss` (they are, link.ld / link_edl.x).
pub fn init() -> MmuInfo {
    let l1 = l1();

    // 1. Nothing may be cached while the tables are written.
    disable_mmu_caches();

    // 2. Build L1 (and optional L2) descriptors.
    let mut device_sections = 0usize;
    let mut normal_sections = 0usize;
    let smem_pages: usize;

    #[cfg(feature = "edl")]
    {
        extern "C" {
            static __dma_buf_start: u8;
            static __dma_buf_end: u8;
        }
        let l2 = l2();
        // Volatile EDL identity map (L1 at 0x08C3_0000, L2 at 0x08C3_4000):
        //   0x0000_0000..0x0C00_0000 : Device, shared, XN (TCSR, GCC, DWC3, QDSP6SS, GIC, WDT, QTMR)
        //   0x0860_0000 (1 MiB)      : Normal Non-Cacheable Non-Shareable XN (OCIMEM: XBL_SEC/DSP/IPC)
        //   0x08C0_0000 (1 MiB -> L2): 256 x 4 KiB pages:
        //                              - Normal WBWA Non-Shareable (code/data/.bss/stacks -> LDREX/STREX safe!)
        //                              - Normal Non-Cacheable Non-Shareable XN for `.dma_buf` (DWC3 TRBs/evbuf)
        //   0x8000_0000..0x8200_0000 : Normal Non-Cacheable Non-Shareable XN (DDR, optional target_mem=1)
        for va in (DEVICE_BASE..EDL_DEVICE_END).step_by(SECTION_SIZE) {
            let d = (va as u32 & 0xFFF0_0000)
                | L1_SECTION
                | DEV_SECTION
                | (1 << 4) // XN
                | L1_AP_PL1_RW;
            unsafe { ptr::write_volatile(l1.add(va >> 20), d) };
            device_sections += 1;
        }
        // OCIMEM (0x0860_0000): Normal Non-Cacheable Non-Shareable, XN
        let ocimem_d = (OCIMEM_SECTION as u32 & 0xFFF0_0000)
            | L1_SECTION
            | NORM_NC_SECTION
            | (1 << 4)
            | L1_AP_PL1_RW;
        unsafe { ptr::write_volatile(l1.add(OCIMEM_SECTION >> 20), ocimem_d) };
        normal_sections += 1;

        // Boot IMEM (0x08C0_0000): L2 coarse table (256 x 4 KiB pages).
        let dma_start = ptr::addr_of!(__dma_buf_start) as usize;
        let dma_end = ptr::addr_of!(__dma_buf_end) as usize;
        for i in 0..256usize {
            let pa = IMEM_SECTION + i * PAGE_SIZE;
            let is_dma = pa >= dma_start && pa < dma_end;
            let d = if is_dma {
                (pa as u32 & 0xFFFF_F000) | L2_PAGE | L2_NORM_NC | L2_XN | L2_AP_PL1_RW
            } else {
                (pa as u32 & 0xFFFF_F000) | L2_PAGE | L2_NORM_WBWA | L2_AP_PL1_RW
            };
            unsafe { ptr::write_volatile(l2.add(i), d) };
        }
        unsafe {
            let entry = (l2 as u32 & 0xFFFF_FC00) | L1_COARSE;
            ptr::write_volatile(l1.add(IMEM_SECTION >> 20), entry);
        }
        normal_sections += 1;

        // Optional DDR aperture (uncached non-shareable, XN) — never touched at boot
        for va in (DDR_BASE..DDR_END).step_by(SECTION_SIZE) {
            let d = (va as u32 & 0xFFF0_0000)
                | L1_SECTION
                | NORM_NC_SECTION
                | (1 << 4)
                | L1_AP_PL1_RW;
            unsafe { ptr::write_volatile(l1.add(va >> 20), d) };
            normal_sections += 1;
        }
        smem_pages = 0;
    }

    #[cfg(not(feature = "edl"))]
    {
        extern "C" {
            static mut __mmu_l2_ddr: [u32; 256];
            static __dma_buf_start: u8;
            static __dma_buf_end: u8;
        }
        let l2 = l2();
        for va in (DEVICE_BASE..DEVICE_END).step_by(SECTION_SIZE) {
            let d = (va as u32 & 0xFFF0_0000)
                | L1_SECTION
                | DEV_SECTION
                | (1 << 4) // XN: MMIO is not code
                | L1_AP_PL1_RW;
            unsafe { ptr::write_volatile(l1.add(va >> 20), d) };
            device_sections += 1;
        }
        for va in (DDR_BASE..DDR_END).step_by(SECTION_SIZE) {
            let xn = if va < DDR_EXEC_END { 0 } else { 1 << 4 };
            let d = (va as u32 & 0xFFF0_0000) | L1_SECTION | NORM_SECTION | L1_AP_PL1_RW | xn;
            unsafe { ptr::write_volatile(l1.add(va >> 20), d) };
            normal_sections += 1;
        }

        // 2b. L2 coarse table for the 1 MiB DDR section containing `.dma_buf`:
        //     map `[__dma_buf_start..__dma_buf_end]` as Normal Non-Cacheable XN
        //     (`L2_NORM_NC | L2_XN`) for hardware DMA-coherent DWC3 TRBs/evbuf,
        //     while keeping all code/data/bss/stack pages in that section Normal
        //     WBWA Non-Shareable (`L2_NORM_WBWA`, LDREX/STREX local-monitor safe).
        let dma_start = ptr::addr_of!(__dma_buf_start) as usize;
        let dma_end = ptr::addr_of!(__dma_buf_end) as usize;
        if dma_end > dma_start {
            let l2_ddr = ptr::addr_of_mut!(__mmu_l2_ddr) as *mut u32;
            let dma_section = dma_start & 0xFFF0_0000;
            let section_xn = if dma_section < DDR_EXEC_END { 0 } else { L2_XN };
            for i in 0..256usize {
                let pa = dma_section + i * PAGE_SIZE;
                let is_dma = pa >= dma_start && pa < dma_end;
                let d = if is_dma {
                    (pa as u32 & 0xFFFF_F000) | L2_PAGE | L2_NORM_NC | L2_XN | L2_AP_PL1_RW
                } else {
                    (pa as u32 & 0xFFFF_F000)
                        | L2_PAGE
                        | L2_NORM_WBWA
                        | section_xn
                        | L2_AP_PL1_RW
                };
                unsafe { ptr::write_volatile(l2_ddr.add(i), d) };
            }
            unsafe {
                let entry = (l2_ddr as u32 & 0xFFFF_FC00) | L1_COARSE;
                ptr::write_volatile(l1.add(dma_section >> 20), entry);
            }
        }

        // 3. L2 coarse table for the 1 MiB section that contains SMEM.  This one
        //    section is *not* a plain device section: it must reproduce the live
        //    A7 L2 exactly, including the hole.
        for i in 0..0x80 {
            let d = ((SMEM_SECTION + i * PAGE_SIZE) as u32 & 0xFFFF_F000)
                | L2_PAGE
                | DEV_SECTION
                | L2_XN
                | L2_AP_PL1_RW;
            unsafe { ptr::write_volatile(l2.add(i), d) };
        }
        for i in 0xCC..0xED {
            // Explicitly faulting: the hole must never be "helpfully" mapped.
            unsafe { ptr::write_volatile(l2.add(i), 0) };
        }
        for i in 0xEE..0x100 {
            let d = ((SMEM_SECTION + i * PAGE_SIZE) as u32 & 0xFFFF_F000)
                | L2_PAGE
                | DEV_SECTION
                | L2_XN
                | L2_AP_PL1_RW;
            unsafe { ptr::write_volatile(l2.add(i), d) };
        }
        unsafe {
            let entry = (l2 as u32 & 0xFFFF_FC00) | L1_COARSE; // domain 0
            ptr::write_volatile(l1.add(SMEM_SECTION >> 20), entry);
        }
        smem_pages = map_smem();
    }

    // 4. Make the tables visible before the MMU can walk them.
    dsb();

    // 5. TTBCR = 0 (TTBR0 only, 4 GiB, no ASID split), TTBR0 = table base,
    //    DACR = client for every domain.
    unsafe {
        write_ttbcr(0);
        write_ttbr0(l1 as u32);
        write_dacr(DACR_CLIENT_ALL);
    }

    // 6. Stale state from the boot chain: clean+invalidate D-cache, invalidate
    //    I-cache, branch predictor and the whole TLB.
    clean_invalidate_dcache();
    invalidate_icache();
    invalidate_branch_predictor();
    invalidate_tlb();
    dsb();
    isb();

    // 7. Enable the MMU, D-cache, I-cache and the branch predictor.
    unsafe {
        let mut sctlr = read_sctlr();
        sctlr &= !SCTLR_A; // no alignment checking (the image is unaligned-tolerant)
        sctlr |= SCTLR_M | SCTLR_C | SCTLR_I | SCTLR_Z;
        write_sctlr(sctlr);
    }
    isb();

    MmuInfo {
        l1_pa: l1 as usize,
        device_sections,
        normal_sections,
        smem_pages,
    }
}

/// (Re)install the SMEM overlay in the L2 table: the 76 usable pages plus the
/// single `0x6d000` page.  Idempotent; returns the number of 4 KiB pages
/// mapped.  Does the TLB maintenance itself, so it is safe after `init()`.
pub fn map_smem() -> usize {
    let mut pages = map_smem_window(SMEM_VA, SMEM_PA, SMEM_SIZE).unwrap_or(0);
    if map_smem_window(SMEM_TAIL_VA, SMEM_TAIL_PA, PAGE_SIZE).is_ok() {
        pages += 1;
    }
    pages
}

/// Map `len` bytes at `va` to `pa` as Device/shared 4 KiB pages.
///
/// `va` must lie inside the 1 MiB section that owns the L2 table
/// (`0x0190_0000-0x019F_FFFF`); `pa` and `len` must be 4 KiB aligned.  This is
/// the only window in the image that has an L2 table, by design: a second one
/// would be needed for any other sub-section granularity.
pub fn map_smem_window(va: usize, pa: usize, len: usize) -> Result<usize, &'static str> {
    if va < SMEM_SECTION || va >= SMEM_SECTION + SECTION_SIZE {
        return Err("va outside the L2-backed 1 MiB section");
    }
    if pa % PAGE_SIZE != 0 || va % PAGE_SIZE != 0 {
        return Err("pa/va not 4 KiB aligned");
    }
    if len == 0 || len % PAGE_SIZE != 0 || va + len > SMEM_SECTION + SECTION_SIZE {
        return Err("len not a 4 KiB multiple inside the section");
    }
    let l2 = l2();
    let first = (va - SMEM_SECTION) / PAGE_SIZE;
    let pages = len / PAGE_SIZE;
    // Map the IQRN/TXRN/SDRC high-speed ring pages (SMEM+0x25000..+0x46FFF -> VA 0x019A_5000..0x019C_6FFF)
    // as Normal Non-Cacheable (L2_NORM_NC) so Cortex-A7 issues full 64-bit AXI burst reads/writes (>150 MB/s)
    // while keeping SMEM_VA page 0 (0x0198_0000) and all other SMEM pages as Device-nGnRE!
    const IQRN_NC_START: usize = SMEM_VA + 0x25000;
    const IQRN_NC_END: usize = SMEM_VA + 0x47000;
    for i in 0..pages {
        let cur_va = va + i * PAGE_SIZE;
        let attr = if cur_va >= IQRN_NC_START && cur_va < IQRN_NC_END {
            L2_NORM_NC
        } else {
            DEV_SECTION
        };
        let d = ((pa + i * PAGE_SIZE) as u32 & 0xFFFF_F000)
            | L2_PAGE
            | attr
            | L2_XN
            | L2_AP_PL1_RW;
        // SAFETY: `first + i < 256` holds because va + len <= 0x01A0_0000.
        unsafe { ptr::write_volatile(l2.add(first + i), d) };
    }
    dsb();
    invalidate_tlb();
    dsb();
    isb();
    Ok(pages)
}

/// Debug helper: walk the tables for `va` and return PA + attributes.
pub fn translate(va: usize) -> Option<Translation> {
    let l1 = l1();
    let e = unsafe { ptr::read_volatile(l1.add(va >> 20)) };
    match e & 0b11 {
        L1_SECTION => Some(Translation {
            pa: (e as usize & 0xFFF0_0000) | (va & 0x000F_FFFF),
            kind: Kind::Section,
            descriptor: e,
        }),
        L1_COARSE => {
            let base = (e as usize) & 0xFFFF_FC00;
            let idx = (va >> 12) & 0xFF;
            let d = unsafe { ptr::read_volatile((base as *const u32).add(idx)) };
            // A small-page descriptor is 0b1X: bit1 = page, bit0 = XN.  So the
            // test is "bit1 set", not "== 0b10" (an XN page reads 0b11).
            if d & 0b10 != 0 {
                Some(Translation {
                    pa: (d as usize & 0xFFFF_F000) | (va & 0x0000_0FFF),
                    kind: Kind::SmallPage,
                    descriptor: d,
                })
            } else {
                None
            }
        }
        _ => None,
    }
}

/// `CNTFRQ` of the ARM generic timer, as programmed by the boot chain.
///
/// Read here (and not through the HAL) because it describes the CPU and the
/// banner prints it before any driver exists.
pub fn cntfrq() -> u32 {
    let v: u32;
    // SAFETY: CP15 CNTFRQ is always readable at PL1 on ARMv7-A.
    unsafe { core::arch::asm!("mrc p15, 0, {}, c14, c0, 0", out(reg) v) };
    v
}

/// `CNTPCT` — the 64-bit physical counter of the ARM generic timer.
///
/// Read with `mrrc` (one architectural 64-bit read), not two `mrc`s, so the
/// two halves cannot tear.  `CNTFRQ` is [`cntfrq`].
#[allow(dead_code)]
pub fn cntpct() -> u64 {
    let (lo, hi): (u32, u32);
    // SAFETY: CP15 CNTPCT is readable at PL1 on ARMv7-A.
    unsafe { core::arch::asm!("mrrc p15, 0, {}, {}, c14", out(reg) lo, out(reg) hi) };
    ((hi as u64) << 32) | lo as u64
}

/// `MIDR` (for the banner; identifies the core revision).
pub fn midr() -> u32 {
    let v: u32;
    // SAFETY: CP15 MIDR is readable at PL1.
    unsafe { core::arch::asm!("mrc p15, 0, {}, c0, c0, 0", out(reg) v) };
    v
}

// ---------------------------------------------------------------------------
// CP15 helpers
// ---------------------------------------------------------------------------

fn disable_mmu_caches() {
    unsafe {
        let mut sctlr = read_sctlr();
        sctlr &= !(SCTLR_M | SCTLR_C | SCTLR_I | SCTLR_Z);
        write_sctlr(sctlr);
    }
    isb();
}

unsafe fn read_sctlr() -> u32 {
    let v: u32;
    // SAFETY: CP15 SCTLR is readable at PL1.
    unsafe { core::arch::asm!("mrc p15, 0, {}, c1, c0, 0", out(reg) v) };
    v
}

unsafe fn write_sctlr(v: u32) {
    // SAFETY: writing SCTLR at PL1 is architecturally defined; the caller
    // guarantees that the MMU tables are ready before M is set.
    unsafe { core::arch::asm!("mcr p15, 0, {}, c1, c0, 0", in(reg) v) };
}

unsafe fn write_ttbr0(v: u32) {
    // SAFETY: TTBR0[31:14] is the 16 KiB-aligned L1 base, supplied by the
    // linker script.
    unsafe { core::arch::asm!("mcr p15, 0, {}, c2, c0, 0", in(reg) v) };
}

unsafe fn write_ttbcr(v: u32) {
    // SAFETY: TTBCR=0 selects TTBR0 for all addresses (4 GiB, no ASIDs).
    unsafe { core::arch::asm!("mcr p15, 0, {}, c2, c0, 2", in(reg) v) };
}

unsafe fn write_dacr(v: u32) {
    // SAFETY: DACR=0x55555555 makes every domain a client.
    unsafe { core::arch::asm!("mcr p15, 0, {}, c3, c0, 0", in(reg) v) };
}

fn invalidate_tlb() {
    // SAFETY: TLBIALL invalidates every TLB entry; no operand.
    unsafe { core::arch::asm!("mcr p15, 0, {}, c8, c7, 0", in(reg) 0u32) };
}

fn invalidate_icache() {
    // SAFETY: ICIALLU invalidates the whole I-cache.
    unsafe { core::arch::asm!("mcr p15, 0, {}, c7, c5, 0", in(reg) 0u32) };
}

fn invalidate_branch_predictor() {
    // SAFETY: BPIALL invalidates the branch predictor.
    unsafe { core::arch::asm!("mcr p15, 0, {}, c7, c5, 6", in(reg) 0u32) };
}

/// Clean+invalidate the whole L1 D-cache, sized from `CCSIDR` at run time so
/// that no Cortex-A7 cache geometry is assumed.
fn clean_invalidate_dcache() {
    // CSSELR = 0 -> level 1 data cache.
    // SAFETY: CSSELR is a PL1 write-only selector for CCSIDR.
    unsafe { core::arch::asm!("mcr p15, 2, {}, c0, c0, 0", in(reg) 0u32) };
    isb();
    let ccsidr: u32;
    // SAFETY: CCSIDR is readable at PL1 after CSSELR (ARMv7-A).
    unsafe { core::arch::asm!("mrc p15, 1, {}, c0, c0, 0", out(reg) ccsidr) };

    let line_shift = (ccsidr & 0x7) + 4; // log2(bytes per line), 6 on Cortex-A7 (64 B)
    let max_way = (ccsidr >> 3) & 0x3FF;
    let way_shift = max_way.leading_zeros();
    let ways = max_way + 1;
    let sets = ((ccsidr >> 13) & 0x7FFF) + 1;

    for set in 0..sets {
        for way in 0..ways {
            let op = (way << way_shift) | (set << line_shift);
            // SAFETY: DCCISW (c7, c14, 2) with exact Way/Set encoding from the
            // ARMv7-A ARM; the loops cover the exact geometry CCSIDR reports.
            unsafe {
                core::arch::asm!("mcr p15, 0, {}, c7, c14, 2", in(reg) op);
            }
        }
    }
    dsb();
}
