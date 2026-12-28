//! # SOC (System-on-Chip) module (ESP32-C61)
//!
//! ## Overview
//!
//! The `SOC` module provides access, functions and structures that are useful
//! for interacting with various system-related peripherals on `ESP32-C61` chip.

crate::unstable_module! {
    pub mod clocks;
    pub mod trng;
}
pub(crate) mod regi2c;

pub(crate) use esp32c61 as pac;

#[cfg(feature = "rt")]
pub(crate) fn riscv_preinit() {}

pub(crate) fn pre_init() {
    // Reset TEE security modes. This allows unrestricted access to TEE masters, including DMA.
    // FIXME: this is a temporary workaround until we have a proper solution for TEE security modes.
    for m in crate::peripherals::TEE::regs().m_mode_ctrl_iter() {
        m.reset();
    }

    // this is hacky, but for some reason we must reset the output enable register manually
    crate::peripherals::GPIO::regs().enable().reset();

    // Clear bit reset_event_bypass to ensure that the system bus is also reset during a core reset
    // (WDT), preventing bus freezing caused by an incorrect MSPI core reset in ROM. Mirrors
    // ESP-IDF's bootloader_hardware_init.
    crate::peripherals::PCR::regs()
        .reset_event_bypass()
        .modify(|_, w| w.reset_event_bypass().clear_bit());

    // Mirrors ESP-IDF's `init_rng`, see <https://github.com/espressif/esp-idf/blob/8d7d8aef588/components/esp_hw_support/hw_random.c#L114-L120>
    trng::rng_ll_enable();
}

const CACHE_MAP_FLASH_CACHE: u32 = 1 << 4;
const CACHE_LINE_SIZE: u32 = 32;

/// Writes back a specific range of data in the cache.
#[doc(hidden)]
#[crate::ram]
pub unsafe fn cache_writeback_addr(addr: u32, size: u32) {
    if size == 0 {
        return;
    }

    use esp_sync::raw::{RawLock, SingleCoreInterruptLock};

    // SAFETY: Paired with `exit` below; prevents an ISR from clobbering the shared CACHE sync
    // registers between write-back passes.
    let token = unsafe { SingleCoreInterruptLock.enter() };
    super::cache_writeback_range_unprotected(CACHE_MAP_FLASH_CACHE, addr, size, CACHE_LINE_SIZE);
    unsafe { SingleCoreInterruptLock.exit(token) };
}

/// Writes back every dirty line of the cache.
#[crate::ram]
pub(crate) fn cache_writeback_all() {
    super::cache_writeback(CACHE_MAP_FLASH_CACHE, 0, 0);
}

/// Invalidate a specific range of addresses in the cache.
#[doc(hidden)]
#[crate::ram]
pub unsafe fn cache_invalidate_addr(addr: u32, size: u32) {
    unsafe extern "C" {
        fn Cache_Invalidate_Addr(addr: u32, size: u32);
    }
    unsafe {
        Cache_Invalidate_Addr(addr, size);
    }
}
