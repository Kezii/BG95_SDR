//! Cortex-A7 ARMv7-A short-descriptor MMU, cache maintenance, and CP15 timer/ID helpers.
//!
//! Supports both standard MDM9205 Cortex-A7 boot profiles without requiring
//! target-specific linker symbols inside `bg95-hal`:
//!
//! * [`init_apps_ddr`] — Standard `apps.mbn` DDR map (`0x0000_0000..0x1000_0000`
//!   identity Device, `0x0190_0000` L2 coarse table with the live SMEM overlay +
//!   `0x4C000..0x6CFFF` faulting hole, `0x8000_0000..0x8200_0000` Normal WBWA DDR
//!   with optional L2 `.dma_buf` Non-Cacheable pages).
//! * [`init_edl_sram`] — Volatile EDL on-chip SRAM map (`0x0000_0000..0x0C00_0000`
//!   Device, `0x0860_0000` Normal NC OCIMEM, `0x08C0_0000` L2 WBWA IMEM + NC
//!   `.dma_buf`, `0x8000_0000..0x8200_0000` Normal NC DDR).

use core::ptr;
use core::sync::atomic::{AtomicUsize, Ordering};

use aarch32_cpu::asm::{dsb, isb};

// ---------------------------------------------------------------------------
// MDM9205 memory map constants
// ---------------------------------------------------------------------------

/// DDR `apps.mbn` link base (`0x8130_0000`).
pub const APPS_IMAGE_BASE: usize = 0x8130_0000;
/// Volatile EDL SRAM link base (`0x08C1_6000`).
pub const EDL_IMAGE_BASE: usize = 0x08C1_6000;

/// On-chip SRAM sections used in volatile EDL mode.
pub const OCIMEM_SECTION: usize = 0x0860_0000;
pub const IMEM_SECTION: usize = 0x08C0_0000;
pub const EDL_DEVICE_END: usize = 0x0C00_0000;

/// MDM9205 DDR aperture (`0x8000_0000..0x8200_0000`).
pub const DDR_BASE: usize = 0x8000_0000;
pub const DDR_END: usize = 0x8200_0000;
/// Identity device aperture in `apps.mbn` (`0x0000_0000..0x1000_0000`).
pub const DEVICE_BASE: usize = 0x0000_0000;
pub const DEVICE_END: usize = 0x1000_0000;
/// Section index at which DDR stops being executable (`W^X` boundary).
pub const DDR_EXEC_END: usize = 0x8170_0000;

/// SMEM window: A7 VA -> PA (`0x0198_0000 -> 0x81E5_2000`, 76 x 4 KiB pages = `0x4C000`).
pub const SMEM_VA: usize = 0x0198_0000;
pub const SMEM_PA: usize = 0x81E5_2000;
pub const SMEM_SIZE: usize = 0x0004_C000;

/// The single extra mapped SMEM page above the hole (`0x019E_D000 -> 0x81EB_F000`).
pub const SMEM_TAIL_VA: usize = 0x019E_D000;
pub const SMEM_TAIL_PA: usize = 0x81EB_F000;

/// Faulting SMEM hole (`SMEM+0x4C000..0x6CFFF`): left unmapped to match live A7 L2.
pub const SMEM_HOLE_VA: usize = 0x019C_C000;
pub const SMEM_HOLE_END: usize = 0x019E_D000;

/// The 1 MiB section that owns the SMEM L2 coarse table (`0x0190_0000`).
pub const SMEM_SECTION: usize = 0x0190_0000;

pub const SECTION_SIZE: usize = 0x0010_0000;
pub const PAGE_SIZE: usize = 0x0000_1000;

// ---------------------------------------------------------------------------
// Descriptor bits (ARMv7-A short-descriptor format)
// ---------------------------------------------------------------------------

const L1_COARSE: u32 = 0b01;
const L1_SECTION: u32 = 0b10;
const L1_AP_SHIFT: u32 = 10;
const L1_AP_PL1_RW: u32 = 0b01 << L1_AP_SHIFT;
const L1_TEX_SHIFT: u32 = 12;

const L2_PAGE: u32 = 0b10;
const L2_XN: u32 = 1 << 0;
const L2_AP_SHIFT: u32 = 4;
const L2_AP_PL1_RW: u32 = 0b01 << L2_AP_SHIFT;
const L2_TEX_SHIFT: u32 = 6;

const ATTR_B: u32 = 1 << 2;
const ATTR_C: u32 = 1 << 3;

/// Device, shared (`TEX=0 C=0 B=1`): Device-nGnRE.
const DEV_SECTION: u32 = ATTR_B;
/// Normal, write-back write-allocate (`TEX=001 C=1 B=1`).
const NORM_SECTION: u32 = ATTR_B | ATTR_C | (1 << L1_TEX_SHIFT);
/// Normal, non-cacheable, non-shareable (`TEX=001 C=0 B=0 S=0`).
const NORM_NC_SECTION: u32 = 1 << L1_TEX_SHIFT;
/// L2 small page: Normal, write-back write-allocate, non-shareable (`LDREX`/`STREX` safe).
const L2_NORM_WBWA: u32 = ATTR_B | ATTR_C | (1 << L2_TEX_SHIFT);
/// L2 small page: Normal, non-cacheable, non-shareable (for `.dma_buf` & fast SMEM rings).
const L2_NORM_NC: u32 = 1 << L2_TEX_SHIFT;

/// `DACR`: client for all 16 domains.
const DACR_CLIENT_ALL: u32 = 0x5555_5555;

const SCTLR_M: u32 = 1 << 0;
const SCTLR_A: u32 = 1 << 1;
const SCTLR_C: u32 = 1 << 2;
const SCTLR_Z: u32 = 1 << 11;
const SCTLR_I: u32 = 1 << 12;

/// Active L1 / SMEM-L2 table addresses recorded by `init_apps_ddr` / `init_edl_sram`.
static ACTIVE_L1: AtomicUsize = AtomicUsize::new(0);
static ACTIVE_L2: AtomicUsize = AtomicUsize::new(0);

// ---------------------------------------------------------------------------
// Public types
// ---------------------------------------------------------------------------

/// Summary of the installed page tables returned by [`init_apps_ddr`] / [`init_edl_sram`].
#[derive(Clone, Copy, Debug)]
pub struct MmuInfo {
    pub l1_pa: usize,
    pub device_sections: usize,
    pub normal_sections: usize,
    pub smem_pages: usize,
}

/// Which descriptor a [`translate`] walk landed on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Section,
    SmallPage,
}

/// Result of a software page-table walk.
#[derive(Clone, Copy, Debug)]
pub struct Translation {
    pub pa: usize,
    pub kind: Kind,
    /// Raw L1/L2 descriptor word.
    pub descriptor: u32,
}

impl Translation {
    pub fn is_device(&self) -> bool {
        match self.kind {
            Kind::Section => {
                (self.descriptor & (ATTR_B | ATTR_C | (7 << L1_TEX_SHIFT))) == DEV_SECTION
            }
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

// ---------------------------------------------------------------------------
// Initialization
// ---------------------------------------------------------------------------

/// Build and activate the standard MDM9205 `apps.mbn` DDR page tables.
///
/// # Safety
/// - `l1` must point to a 16 KiB-aligned, 16 KiB-sized `[u32; 4096]` buffer in identity-mapped memory.
/// - `l2_smem` must point to a 1 KiB-aligned, 1 KiB-sized `[u32; 256]` buffer for section `0x0190_0000`.
/// - `l2_ddr`, when `Some`, must point to a 1 KiB-aligned `[u32; 256]` buffer for splitting the 1 MiB
///   DDR section containing `dma_range` (`Some((start, end))` with `end > start`) into Normal NC pages.
pub unsafe fn init_apps_ddr(
    l1: *mut u32,
    l2_smem: *mut u32,
    l2_ddr: Option<*mut u32>,
    dma_range: Option<(usize, usize)>,
) -> MmuInfo {
    disable_mmu_caches();

    let mut device_sections = 0usize;
    let mut normal_sections = 0usize;

    for va in (DEVICE_BASE..DEVICE_END).step_by(SECTION_SIZE) {
        let d = (va as u32 & 0xFFF0_0000) | L1_SECTION | DEV_SECTION | (1 << 4) | L1_AP_PL1_RW;
        ptr::write_volatile(l1.add(va >> 20), d);
        device_sections += 1;
    }

    for va in (DDR_BASE..DDR_END).step_by(SECTION_SIZE) {
        let xn = if va < DDR_EXEC_END { 0 } else { 1 << 4 };
        let d = (va as u32 & 0xFFF0_0000) | L1_SECTION | NORM_SECTION | L1_AP_PL1_RW | xn;
        ptr::write_volatile(l1.add(va >> 20), d);
        normal_sections += 1;
    }

    if let (Some(l2_ddr_ptr), Some((dma_start, dma_end))) = (l2_ddr, dma_range) {
        if dma_end > dma_start {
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
                ptr::write_volatile(l2_ddr_ptr.add(i), d);
            }
            let entry = (l2_ddr_ptr as u32 & 0xFFFF_FC00) | L1_COARSE;
            ptr::write_volatile(l1.add(dma_section >> 20), entry);
        }
    }

    // L2 coarse table for section `0x0190_0000` (preserves live SMEM faulting hole `0xCC..0xED`).
    for i in 0..0x80 {
        let d = ((SMEM_SECTION + i * PAGE_SIZE) as u32 & 0xFFFF_F000)
            | L2_PAGE
            | DEV_SECTION
            | L2_XN
            | L2_AP_PL1_RW;
        ptr::write_volatile(l2_smem.add(i), d);
    }
    for i in 0xCC..0xED {
        ptr::write_volatile(l2_smem.add(i), 0);
    }
    for i in 0xEE..0x100 {
        let d = ((SMEM_SECTION + i * PAGE_SIZE) as u32 & 0xFFFF_F000)
            | L2_PAGE
            | DEV_SECTION
            | L2_XN
            | L2_AP_PL1_RW;
        ptr::write_volatile(l2_smem.add(i), d);
    }
    let entry = (l2_smem as u32 & 0xFFFF_FC00) | L1_COARSE;
    ptr::write_volatile(l1.add(SMEM_SECTION >> 20), entry);

    let smem_pages = map_smem_with(l2_smem);

    activate_tables(l1);
    ACTIVE_L1.store(l1 as usize, Ordering::Relaxed);
    ACTIVE_L2.store(l2_smem as usize, Ordering::Relaxed);

    MmuInfo {
        l1_pa: l1 as usize,
        device_sections,
        normal_sections,
        smem_pages,
    }
}

/// Build and activate the volatile EDL on-chip SRAM page tables.
///
/// # Safety
/// - `l1` must point to a 16 KiB-aligned `[u32; 4096]` buffer.
/// - `l2_imem` must point to a 1 KiB-aligned `[u32; 256]` buffer for splitting `0x08C0_0000`.
pub unsafe fn init_edl_sram(
    l1: *mut u32,
    l2_imem: *mut u32,
    dma_range: Option<(usize, usize)>,
) -> MmuInfo {
    disable_mmu_caches();

    let mut device_sections = 0usize;
    let mut normal_sections = 0usize;

    for va in (DEVICE_BASE..EDL_DEVICE_END).step_by(SECTION_SIZE) {
        let d = (va as u32 & 0xFFF0_0000) | L1_SECTION | DEV_SECTION | (1 << 4) | L1_AP_PL1_RW;
        ptr::write_volatile(l1.add(va >> 20), d);
        device_sections += 1;
    }

    // OCIMEM (0x0860_0000): Normal Non-Cacheable Non-Shareable, XN
    let ocimem_d = (OCIMEM_SECTION as u32 & 0xFFF0_0000)
        | L1_SECTION
        | NORM_NC_SECTION
        | (1 << 4)
        | L1_AP_PL1_RW;
    ptr::write_volatile(l1.add(OCIMEM_SECTION >> 20), ocimem_d);
    normal_sections += 1;

    // Boot IMEM (0x08C0_0000): L2 coarse table (WBWA for code/data/stacks, NC XN for `.dma_buf`).
    let (dma_start, dma_end) = dma_range.unwrap_or((0, 0));
    for i in 0..256usize {
        let pa = IMEM_SECTION + i * PAGE_SIZE;
        let is_dma = dma_end > dma_start && pa >= dma_start && pa < dma_end;
        let d = if is_dma {
            (pa as u32 & 0xFFFF_F000) | L2_PAGE | L2_NORM_NC | L2_XN | L2_AP_PL1_RW
        } else {
            (pa as u32 & 0xFFFF_F000) | L2_PAGE | L2_NORM_WBWA | L2_AP_PL1_RW
        };
        ptr::write_volatile(l2_imem.add(i), d);
    }
    let entry = (l2_imem as u32 & 0xFFFF_FC00) | L1_COARSE;
    ptr::write_volatile(l1.add(IMEM_SECTION >> 20), entry);
    normal_sections += 1;

    // Optional DDR aperture (Normal NC, XN).
    for va in (DDR_BASE..DDR_END).step_by(SECTION_SIZE) {
        let d = (va as u32 & 0xFFF0_0000) | L1_SECTION | NORM_NC_SECTION | (1 << 4) | L1_AP_PL1_RW;
        ptr::write_volatile(l1.add(va >> 20), d);
        normal_sections += 1;
    }

    activate_tables(l1);
    ACTIVE_L1.store(l1 as usize, Ordering::Relaxed);
    ACTIVE_L2.store(l2_imem as usize, Ordering::Relaxed);

    MmuInfo {
        l1_pa: l1 as usize,
        device_sections,
        normal_sections,
        smem_pages: 0,
    }
}

unsafe fn activate_tables(l1: *mut u32) {
    dsb();
    write_ttbcr(0);
    write_ttbr0(l1 as u32);
    write_dacr(DACR_CLIENT_ALL);

    clean_invalidate_dcache();
    invalidate_icache();
    invalidate_branch_predictor();
    invalidate_tlb();
    dsb();
    isb();

    let mut sctlr = read_sctlr();
    sctlr &= !SCTLR_A;
    sctlr |= SCTLR_M | SCTLR_C | SCTLR_I | SCTLR_Z;
    write_sctlr(sctlr);
    isb();
}

// ---------------------------------------------------------------------------
// SMEM overlay & page-table walk
// ---------------------------------------------------------------------------

/// (Re)install the SMEM overlay into an explicit SMEM L2 table.
///
/// # Safety
/// `l2_smem` must point to the 256-entry L2 coarse table backing section `0x0190_0000`.
pub unsafe fn map_smem_with(l2_smem: *mut u32) -> usize {
    let mut pages = map_smem_window_with(l2_smem, SMEM_VA, SMEM_PA, SMEM_SIZE).unwrap_or(0);
    if map_smem_window_with(l2_smem, SMEM_TAIL_VA, SMEM_TAIL_PA, PAGE_SIZE).is_ok() {
        pages += 1;
    }
    pages
}

/// (Re)install the SMEM overlay into the active L2 table registered by [`init_apps_ddr`].
pub fn map_smem() -> usize {
    let l2 = ACTIVE_L2.load(Ordering::Relaxed) as *mut u32;
    if l2.is_null() {
        return 0;
    }
    unsafe { map_smem_with(l2) }
}

/// Map `len` bytes at `va` to `pa` inside the L2 table for section `0x0190_0000`.
///
/// # Safety
/// `l2_smem` must point to a valid 256-entry L2 coarse table.
pub unsafe fn map_smem_window_with(
    l2_smem: *mut u32,
    va: usize,
    pa: usize,
    len: usize,
) -> Result<usize, &'static str> {
    if va < SMEM_SECTION || va >= SMEM_SECTION + SECTION_SIZE {
        return Err("va outside the L2-backed 1 MiB section");
    }
    if pa % PAGE_SIZE != 0 || va % PAGE_SIZE != 0 {
        return Err("pa/va not 4 KiB aligned");
    }
    if len == 0 || len % PAGE_SIZE != 0 || va + len > SMEM_SECTION + SECTION_SIZE {
        return Err("len not a 4 KiB multiple inside the section");
    }
    let first = (va - SMEM_SECTION) / PAGE_SIZE;
    let pages = len / PAGE_SIZE;
    // Map high-speed ring pages (`SMEM+0x25000..+0x46FFF`) as Normal Non-Cacheable
    // so Cortex-A7 issues full 64-bit AXI bursts (>150 MB/s), keeping page 0 Device-nGnRE.
    const IQRN_NC_START: usize = SMEM_VA + 0x25000;
    const IQRN_NC_END: usize = SMEM_VA + 0x47000;
    for i in 0..pages {
        let cur_va = va + i * PAGE_SIZE;
        let attr = if cur_va >= IQRN_NC_START && cur_va < IQRN_NC_END {
            L2_NORM_NC
        } else {
            DEV_SECTION
        };
        let d = ((pa + i * PAGE_SIZE) as u32 & 0xFFFF_F000) | L2_PAGE | attr | L2_XN | L2_AP_PL1_RW;
        ptr::write_volatile(l2_smem.add(first + i), d);
    }
    dsb();
    invalidate_tlb();
    dsb();
    isb();
    Ok(pages)
}

/// Map `len` bytes at `va` to `pa` inside the active SMEM L2 table.
pub fn map_smem_window(va: usize, pa: usize, len: usize) -> Result<usize, &'static str> {
    let l2 = ACTIVE_L2.load(Ordering::Relaxed) as *mut u32;
    if l2.is_null() {
        return Err("MMU L2 table not initialized");
    }
    unsafe { map_smem_window_with(l2, va, pa, len) }
}

/// Walk `l1` for `va` and return the translated PA and descriptor attributes.
///
/// # Safety
/// `l1` must point to a valid 4096-entry ARMv7-A L1 table.
pub unsafe fn translate_with(l1: *const u32, va: usize) -> Option<Translation> {
    let e = ptr::read_volatile(l1.add(va >> 20));
    match e & 0b11 {
        L1_SECTION => Some(Translation {
            pa: (e as usize & 0xFFF0_0000) | (va & 0x000F_FFFF),
            kind: Kind::Section,
            descriptor: e,
        }),
        L1_COARSE => {
            let base = (e as usize) & 0xFFFF_FC00;
            let idx = (va >> 12) & 0xFF;
            let d = ptr::read_volatile((base as *const u32).add(idx));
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

/// Walk the active L1 table registered by [`init_apps_ddr`] / [`init_edl_sram`].
pub fn translate(va: usize) -> Option<Translation> {
    let l1 = ACTIVE_L1.load(Ordering::Relaxed) as *const u32;
    if l1.is_null() {
        return None;
    }
    unsafe { translate_with(l1, va) }
}

// ---------------------------------------------------------------------------
// CP15 architectural helpers
// ---------------------------------------------------------------------------

/// Read ARM generic timer `CNTFRQ` (`19_200_000` Hz on MDM9205).
pub fn cntfrq() -> u32 {
    let v: u32;
    unsafe { core::arch::asm!("mrc p15, 0, {}, c14, c0, 0", out(reg) v) };
    v
}

/// Read the 64-bit physical counter `CNTPCT` atomically via `mrrc`.
pub fn cntpct() -> u64 {
    let (lo, hi): (u32, u32);
    unsafe { core::arch::asm!("mrrc p15, 0, {}, {}, c14", out(reg) lo, out(reg) hi) };
    ((hi as u64) << 32) | lo as u64
}

/// Read `MIDR` (Main ID Register).
pub fn midr() -> u32 {
    let v: u32;
    unsafe { core::arch::asm!("mrc p15, 0, {}, c0, c0, 0", out(reg) v) };
    v
}

pub fn disable_mmu_caches() {
    unsafe {
        let mut sctlr = read_sctlr();
        sctlr &= !(SCTLR_M | SCTLR_C | SCTLR_I | SCTLR_Z);
        write_sctlr(sctlr);
    }
    isb();
}

unsafe fn read_sctlr() -> u32 {
    let v: u32;
    core::arch::asm!("mrc p15, 0, {}, c1, c0, 0", out(reg) v);
    v
}

unsafe fn write_sctlr(v: u32) {
    core::arch::asm!("mcr p15, 0, {}, c1, c0, 0", in(reg) v);
}

unsafe fn write_ttbr0(v: u32) {
    core::arch::asm!("mcr p15, 0, {}, c2, c0, 0", in(reg) v);
}

unsafe fn write_ttbcr(v: u32) {
    core::arch::asm!("mcr p15, 0, {}, c2, c0, 2", in(reg) v);
}

unsafe fn write_dacr(v: u32) {
    core::arch::asm!("mcr p15, 0, {}, c3, c0, 0", in(reg) v);
}

/// Invalidate the entire unified TLB (`TLBIALL`).
pub fn invalidate_tlb() {
    unsafe { core::arch::asm!("mcr p15, 0, {}, c8, c7, 0", in(reg) 0u32) };
}

/// Invalidate the entire L1 I-cache (`ICIALLU`).
pub fn invalidate_icache() {
    unsafe { core::arch::asm!("mcr p15, 0, {}, c7, c5, 0", in(reg) 0u32) };
}

/// Invalidate the branch predictor array (`BPIALL`).
pub fn invalidate_branch_predictor() {
    unsafe { core::arch::asm!("mcr p15, 0, {}, c7, c5, 6", in(reg) 0u32) };
}

/// Clean+invalidate the entire L1 D-cache, sized dynamically from `CCSIDR`.
pub fn clean_invalidate_dcache() {
    unsafe { core::arch::asm!("mcr p15, 2, {}, c0, c0, 0", in(reg) 0u32) };
    isb();
    let ccsidr: u32;
    unsafe { core::arch::asm!("mrc p15, 1, {}, c0, c0, 0", out(reg) ccsidr) };

    let line_shift = (ccsidr & 0x7) + 4;
    let max_way = (ccsidr >> 3) & 0x3FF;
    let way_shift = max_way.leading_zeros();
    let ways = max_way + 1;
    let sets = ((ccsidr >> 13) & 0x7FFF) + 1;

    for set in 0..sets {
        for way in 0..ways {
            let op = (way << way_shift) | (set << line_shift);
            unsafe {
                core::arch::asm!("mcr p15, 0, {}, c7, c14, 2", in(reg) op);
            }
        }
    }
    dsb();
}
