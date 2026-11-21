crate::unstable_module! {
    pub mod clocks;
    pub mod trng;
}

pub(crate) mod cpu_control;
pub(crate) mod regi2c;

pub(crate) use esp32p4 as pac;

#[inline(always)]
#[cfg(feature = "rt")]
pub(crate) fn riscv_preinit() {
    // workaround: this shouldn't be needed - done by the 2nd stage bootloader
    invalidate_cache_addr_unprotected(CACHE_MAP_L1_DCACHE, 0x40000000, 64 * 1024 * 1024);
}

pub(crate) fn pre_init() {
    #[cfg(multi_core)]
    unsafe {
        // Stall Core 1 first (PMU stall), then disable its clock and assert
        // global reset. This undoes any state left by start_core1() that
        // may have survived a software reset, preventing Core 1 from running
        // during the ROM bootloader phase and interfering with espflash.
        cpu_control::internal_park_core(crate::system::Cpu::AppCpu, true);
        cpu_control::disable_core1();
    }
}

pub(crate) const CACHE_MAP_L1_ICACHE_0: u32 = 1 << 0;
pub(crate) const CACHE_MAP_L1_ICACHE_1: u32 = 1 << 1;
pub(crate) const CACHE_MAP_L1_DCACHE: u32 = 1 << 4;
const CACHE_MAP_L2_CACHE: u32 = 1 << 5;

// The ROM cache function table, up to the L2 freeze functions. See `cache_internal_stub_table` in
// ESP-IDF `esp_rom/esp32p4/include/esp32p4/rom/cache.h`.
#[repr(C)]
struct CacheInternalStubTable {
    _unused: [usize; 20],
    freeze_l2_cache_enable: unsafe extern "C" fn(mode: u32),
    freeze_l2_cache_disable: unsafe extern "C" fn(),
}

unsafe extern "C" {
    static rom_cache_internal_table_ptr: *const CacheInternalStubTable;
}

/// Freezes the L2 cache, which caches the external memory. An access to flash or PSRAM stalls
/// until [`unfreeze_ext_mem_cache`].
///
/// The caller must run from RAM, and the other core must not run. The cores share the L1 data
/// cache, which also caches internal RAM, and a stalled miss of the other core can block it.
#[inline(always)]
pub(crate) fn freeze_ext_mem_cache() {
    // `CACHE_FREEZE_ACK_BUSY`: a cache miss stalls the requester.
    const ACK_BUSY: u32 = 0;
    unsafe { ((*rom_cache_internal_table_ptr).freeze_l2_cache_enable)(ACK_BUSY) };
}

#[inline(always)]
pub(crate) fn unfreeze_ext_mem_cache() {
    unsafe { ((*rom_cache_internal_table_ptr).freeze_l2_cache_disable)() };
}

/// Cache buses that back the value at `addr`.
#[inline(always)]
fn cache_l2_bus(addr: u32) -> u32 {
    let internal = memory_range!("DRAM").contains(&addr);
    if internal { 0 } else { CACHE_MAP_L2_CACHE }
}

/// Writes back a specific range of data in the cache.
pub(crate) unsafe fn cache_writeback_addr(addr: u32, size: u32) {
    if size == 0 || crate::soc::is_uncached_ram_address(addr as usize) {
        return;
    }

    super::CACHE_SYNC_LOCK.lock(|| writeback_cache_addr_unprotected(addr, size));
}

/// Writes back the data caches over `addr..addr + size`.
///
/// The function takes no lock and is inlined. The code-in-PSRAM start-up can then call it before
/// the code is in PSRAM.
#[inline(always)]
pub(crate) fn writeback_cache_addr_unprotected(addr: u32, size: u32) {
    if size == 0 {
        return;
    }

    unsafe extern "C" {
        fn Cache_Get_L1_DCache_Line_Size() -> u32;
        fn Cache_Get_L2_Cache_Line_Size() -> u32;
    }

    let l2 = cache_l2_bus(addr);
    let mut line_size = unsafe { Cache_Get_L1_DCache_Line_Size() };
    if l2 != 0 {
        line_size = line_size.max(unsafe { Cache_Get_L2_Cache_Line_Size() });
    }

    super::cache_writeback_range_unprotected(CACHE_MAP_L1_DCACHE | l2, addr, size, line_size);
}

/// Invalidate a specific range of data in the cache.
pub(crate) unsafe fn cache_invalidate_addr(addr: u32, size: u32) {
    if crate::soc::is_uncached_ram_address(addr as usize) {
        return;
    }

    super::CACHE_SYNC_LOCK
        .lock(|| invalidate_cache_addr_unprotected(CACHE_MAP_L1_DCACHE, addr, size));
}

pub(crate) unsafe fn cache_invalidate_icache_addr(addr: u32, size: u32) {
    super::CACHE_SYNC_LOCK.lock(|| {
        invalidate_cache_addr_unprotected(CACHE_MAP_L1_ICACHE_0 | CACHE_MAP_L1_ICACHE_1, addr, size)
    });
}

/// Invalidates the L1 caches in `map` over `addr..addr + size`, and the L2 cache if it backs
/// `addr`.
///
/// The function takes no lock and is inlined. The code-in-PSRAM start-up can then call it before
/// the code is in PSRAM.
#[inline(always)]
pub(crate) fn invalidate_cache_addr_unprotected(map: u32, addr: u32, size: u32) {
    unsafe extern "C" {
        fn Cache_Invalidate_Addr(bus: u32, addr: u32, size: u32);
    }
    unsafe { Cache_Invalidate_Addr(map | cache_l2_bus(addr), addr, size) };
}
