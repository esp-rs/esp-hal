//! Code in PSRAM: the start-up that copies `.text` and `.rodata` from flash into PSRAM.
//!
//! The start-up runs before `main`, while `.text` is not yet in PSRAM. The panic code is in
//! `.text`, so the start-up's arithmetic uses `panic_free`.
//!
//! `hal_main` calls [`start`], which is in `.init` and runs from flash. `start` calls only inlined
//! code, ROM functions, and `.rwtext.checked`: the link fails if `.init` refers to `.text`,
//! `.rodata`, or `.rwtext`. The link cannot see a call through a pointer or an address made from
//! constants. So the start-up must use neither.
//!
//! The bootloader contract: the last flash MMU entry maps the app's first page. The start-up reads
//! the segment table of the image there, and copies each segment that is linked in PSRAM.

use portable_atomic::{AtomicU32, AtomicUsize, Ordering};

use super::implem as chip;
use crate::{
    peripherals::SPI0,
    private::panic_free::{add, load_word, shl, shr, stop, store_word, sub},
};

/// The PSRAM size the chip reports.
pub(crate) static SIZE: AtomicUsize = AtomicUsize::new(0);
/// The size in bytes of the code, read-only data, and initialized statics at the start of PSRAM.
pub(crate) static CODE_SIZE: AtomicUsize = AtomicUsize::new(0);
/// The flash offset of the booted app, for `flash_mmu_entry_offset`.
pub(crate) static APP_OFFSET: AtomicU32 = AtomicU32::new(0);

const FLASH_ENTRIES: u32 = property!("mmu.entry_num");
const FLASH_WINDOW: u32 = memory_range!("IROM").start;

unsafe extern "C" {
    pub(crate) static _psram_data_start: u8;
    pub(crate) static _psram_bss_start: u8;
    pub(crate) static _psram_bss_end: u8;
}

/// Copies `len` bytes, a multiple of 4, from `src` to `dst`, both mapped and word-aligned.
///
/// The loop moves eight words per pass, then the last words one at a time. It is in assembly so
/// that the words stay in registers.
#[inline(always)]
unsafe fn copy_words(src: *const u32, dst: *mut u32, len: u32) {
    let blocks = len & !31;
    if blocks != 0 {
        unsafe {
            core::arch::asm!(
                "2:",
                "lw {a}, 0({s})",
                "lw {b}, 4({s})",
                "lw {c}, 8({s})",
                "lw {d}, 12({s})",
                "lw {e}, 16({s})",
                "lw {f}, 20({s})",
                "lw {g}, 24({s})",
                "lw {h}, 28({s})",
                "sw {a}, 0({t})",
                "sw {b}, 4({t})",
                "sw {c}, 8({t})",
                "sw {d}, 12({t})",
                "sw {e}, 16({t})",
                "sw {f}, 20({t})",
                "sw {g}, 24({t})",
                "sw {h}, 28({t})",
                "addi {s}, {s}, 32",
                "addi {t}, {t}, 32",
                "bltu {s}, {end}, 2b",
                s = inout(reg) src => _,
                t = inout(reg) dst => _,
                end = in(reg) add(src as u32, blocks),
                a = out(reg) _,
                b = out(reg) _,
                c = out(reg) _,
                d = out(reg) _,
                e = out(reg) _,
                f = out(reg) _,
                g = out(reg) _,
                h = out(reg) _,
                options(nostack),
            )
        };
    }
    let mut done = blocks;
    while done < len {
        unsafe {
            store_word(
                add(dst as u32, done) as *mut u32,
                load_word(add(src as u32, done) as *const u32),
            )
        };
        done = add(done, 4);
    }
}

/// Returns the flash page that entry `i` of the flash MMU maps, or `None` if the entry is not
/// valid.
#[inline(always)]
fn flash_entry(i: u32) -> Option<u32> {
    SPI0::regs()
        .mmu_item_index()
        .write(|w| unsafe { w.bits(i) });
    let content = SPI0::regs().mmu_item_content().read();
    content.valid().bit().then(|| content.paddr().bits() as u32)
}

/// Maps entry `i` of the flash MMU to the flash page `page`, or unmaps it for `None`.
#[inline(always)]
fn set_flash_entry(i: u32, page: Option<u32>, sensitive: bool) {
    SPI0::regs()
        .mmu_item_index()
        .write(|w| unsafe { w.bits(i) });
    SPI0::regs().mmu_item_content().write(|w| match page {
        Some(page) => {
            unsafe { w.paddr().bits(page as _) };
            w.sensitive().bit(sensitive);
            w.valid().set_bit()
        }
        None => w,
    });
}

/// Returns whether flash encryption is on: `SPI_BOOT_CRYPT_CNT` has an odd number of bits set.
///
/// `efuse::flash_encryption` reads through a byte slice with bounds checks, so this function reads
/// the eFuse word itself.
#[inline(always)]
fn flash_encrypted() -> bool {
    const FIELD: crate::efuse::EfuseField = crate::efuse::SPI_BOOT_CRYPT_CNT;
    const OFFSET: u32 = (FIELD.bit_start / 32) * 4;
    const SHIFT: u32 = FIELD.bit_start % 32;
    const MASK: u32 = (1 << FIELD.bit_count) - 1;

    let block0 = crate::peripherals::EFUSE::regs().rd_wr_dis().as_ptr() as u32;
    let word = unsafe { load_word(add(block0, OFFSET) as *const u32) };
    let count = (word >> SHIFT) & MASK;
    count.count_ones() % 2 == 1
}

/// The flash MMU, whose page size the bootloader sets from the image header.
struct FlashMmu {
    page_shift: u32,
    sensitive: bool,
}

impl FlashMmu {
    #[inline(always)]
    fn new() -> Self {
        Self {
            page_shift: crate::flash::mmu::mmu_page_size().trailing_zeros(),
            sensitive: flash_encrypted(),
        }
    }

    #[inline(always)]
    fn page_size(&self) -> u32 {
        shl(1, self.page_shift)
    }

    #[inline(always)]
    fn entry_addr(&self, entry: u32) -> u32 {
        add(FLASH_WINDOW, shl(entry, self.page_shift))
    }

    #[inline(always)]
    fn map(&self, entry: u32, page: u32) {
        set_flash_entry(entry, Some(page), self.sensitive);
        chip::cache_invalidate(self.entry_addr(entry), self.page_size());
    }

    #[inline(always)]
    fn unmap(&self, entry: u32) {
        chip::cache_invalidate(self.entry_addr(entry), self.page_size());
        set_flash_entry(entry, None, false);
    }
}

/// Reads flash words through one spare flash MMU entry, which it moves as reads cross pages.
struct FlashReader<'a> {
    mmu: &'a FlashMmu,
    entry: u32,
    page: u32,
}

impl FlashReader<'_> {
    /// Maps the flash page of `offset`, and returns the address of `offset` in the window.
    #[inline(always)]
    fn map(&mut self, offset: u32) -> u32 {
        let page = shr(offset, self.mmu.page_shift);
        if page != self.page {
            self.mmu.map(self.entry, page);
            self.page = page;
        }
        let in_page = offset & sub(self.mmu.page_size(), 1);
        add(self.mmu.entry_addr(self.entry), in_page)
    }

    #[inline(always)]
    fn read(&mut self, offset: u32) -> u32 {
        unsafe { load_word(self.map(offset) as *const u32) }
    }

    /// Copies `len` bytes, a multiple of 4, from flash at `offset` to `dst`, one flash page at a
    /// time.
    #[cfg(psram_separate_window)]
    #[inline(always)]
    fn copy(&mut self, offset: u32, dst: u32, len: u32) {
        let page_size = self.mmu.page_size();
        let mut done: u32 = 0;
        while done < len {
            let at = add(offset, done);
            let src = self.map(at);
            let mut n = sub(page_size, at & sub(page_size, 1));
            if n > sub(len, done) {
                n = sub(len, done);
            }
            unsafe { copy_words(src as *const u32, add(dst, done) as *mut u32, n) };
            done = add(done, n);
        }
    }
}

/// Starts PSRAM and copies the code into it.
#[unsafe(link_section = ".init")]
#[inline(never)]
pub(crate) fn start() {
    chip::park_other_core();

    let size = chip::start_psram();
    SIZE.store(size, Ordering::Relaxed);

    let mmu = FlashMmu::new();
    let mut spare = None;
    let mut i = FLASH_ENTRIES;
    while i > 0 {
        i = sub(i, 1);
        if flash_entry(i).is_none() {
            spare = Some(i);
            break;
        }
    }
    let Some(spare) = spare else {
        stop();
    };
    let mut flash = FlashReader {
        mmu: &mmu,
        entry: spare,
        page: u32::MAX,
    };
    // The app's first page, see the bootloader contract in the module documentation.
    let Some(page) = flash_entry(sub(FLASH_ENTRIES, 1)) else {
        stop();
    };
    let app = shl(page, mmu.page_shift);

    copy_segments(&mut flash, app, size as u32);

    APP_OFFSET.store(app, Ordering::Relaxed);
}

/// Unmaps every flash page, so that an erase or a write cannot leave old data in the cache.
/// `start_main` calls it from PSRAM, because the start-up runs from flash.
#[inline(never)]
pub(crate) fn unmap_flash() {
    let mmu = FlashMmu::new();
    let mut i = 0;
    while i < FLASH_ENTRIES {
        if flash_entry(i).is_some() {
            mmu.unmap(i);
        }
        i = add(i, 1);
    }
}

/// Copies each image segment that is linked in the PSRAM window from flash to its address.
#[inline(always)]
fn copy_segments(flash: &mut FlashReader<'_>, app: u32, size: u32) {
    const WINDOW_SIZE: u32 = property!("mmu.entry_num") * property!("mmu.page_size");

    let header = flash.read(app);
    let start = super::EXTMEM_ORIGIN as u32;
    let end = add(start, size);
    // An ESP-IDF image: a 24-byte header, then segments of load address, length, and data.
    let mut offset = add(app, 24);
    let mut code_end = start;
    let mut n = 0;
    while n < (header >> 8) & 0xff {
        let load = flash.read(offset);
        let len = flash.read(add(offset, 4));
        offset = add(offset, 8);
        if load >= start && sub(load, start) < WINDOW_SIZE {
            if !len.is_multiple_of(4) || load < code_end || load >= end || len > sub(end, load) {
                stop();
            }
            flash.copy(offset, load, len);
            code_end = add(load, len);
        }
        offset = add(offset, len);
        n = add(n, 1);
    }
    let copied = sub(code_end, start);
    // `start_main` is in PSRAM. Without a copied segment, it is not there.
    if copied == 0 {
        stop();
    }
    chip::cache_writeback(start, copied);
    chip::cache_invalidate_code(start, copied);
    CODE_SIZE.store(copied as usize, Ordering::Relaxed);

    // User code must not see a PSRAM static that is not zeroed.
    let bss_start = &raw const _psram_bss_start as u32;
    let bss_end = &raw const _psram_bss_end as u32;
    if bss_start < bss_end {
        if bss_end > end {
            stop();
        }
        let mut addr = bss_start;
        while addr < bss_end {
            unsafe { store_word(addr as *mut u32, 0) };
            addr = add(addr, 4);
        }
        chip::cache_writeback(bss_start, sub(bss_end, bss_start));
    }
}
