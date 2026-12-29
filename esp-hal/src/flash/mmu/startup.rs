//! Physical flash access for the bootloader memory setup hook.

use super::{drom_entries, drom_entry_offset, map_flash_page, max_flash_size, unmap_flash_page};
use crate::{flash::check_bounds_within, soc::memory_setup::__esp_bootloader_memory_setup};

unsafe extern "C" {
    #[cfg_attr(riscv, link_name = "_esp_riscv_rt_copy")]
    #[cfg_attr(xtensa, link_name = "_xtensa_lx_rt_copy")]
    fn copy_words(src: u32, dst: u32, end: u32);
}

// Without code in PSRAM, the application descriptor starts 32 bytes into DROM.
// Older bootloaders do not duplicate this page in the last slot.
pub(crate) fn start() {
    let app = drom_entry_offset(drom_entries().start).unwrap_or(u32::MAX);
    unsafe { __esp_bootloader_memory_setup(core::ptr::null_mut(), read, load, app) };
}

unsafe extern "C" fn read(ctx: *mut (), offset: u32) -> u32 {
    let mut word = 0u32;
    unsafe { load(ctx, offset, &raw mut word as u32, 4) };
    word
}

unsafe extern "C" fn load(_: *mut (), mut offset: u32, mut dst: u32, mut len: u32) {
    if check_bounds_within(max_flash_size(), offset, len as usize).is_err() {
        loop {
            core::hint::spin_loop();
        }
    }
    while len != 0 {
        let n = match map_flash_page(offset) {
            Ok(guard) => {
                let (src, available) = guard.window(offset);
                let n = len.min(available);
                unsafe { copy_words(src as u32, dst, dst + n) };
                // Startup has not written flash. Leave existing mappings untouched.
                if guard.owned {
                    unmap_flash_page(guard);
                }
                n
            }
            Err(_) => cfg_select! {
                esp32 => unsafe { esp32::copy_unmapped(offset, dst, len) },
                _ => loop {
                    core::hint::spin_loop();
                },
            },
        };
        offset += n;
        dst += n;
        len -= n;
    }
}

#[cfg(esp32)]
mod esp32 {
    use procmacros::ram;

    use super::super::{flash_page_number, mmu_page_size, table};

    // All 64 DROM slots may contain application data. Borrow slot zero only for the
    // assembly copy, which uses no constants from DROM. Restore it before returning.
    #[ram]
    pub(super) unsafe fn copy_unmapped(offset: u32, dst: u32, len: u32) -> u32 {
        let page_size = mmu_page_size();
        let within = offset & (page_size - 1);
        let n = len.min(page_size - within);
        let entry = table::entry(0);
        let saved = entry.read().bits();
        let addr = entry.as_ptr();
        let src = memory_range!("DROM").start as u32 + within;
        set_startup_entry(addr, flash_page_number(offset));
        unsafe { super::copy_words(src, dst, dst + n) };
        set_startup_entry(addr, saved);
        n
    }

    // At low optimization levels the PAC and CacheGuard can call flash. Only startup can
    // change the MMU then: CPU1 is parked and PSRAM has no dirty lines yet.
    #[ram(unstable(checked))]
    fn set_startup_entry(addr: *mut u32, value: u32) {
        unsafe extern "C" {
            fn Cache_Read_Disable_rom(cpu: u32);
            fn Cache_Flush_rom(cpu: u32);
            fn Cache_Read_Enable_rom(cpu: u32);
        }
        unsafe {
            Cache_Read_Disable_rom(0);
            core::arch::asm!(
                "s32i {value}, {addr}, 0",
                "memw",
                value = in(reg) value,
                addr = in(reg) addr,
                options(nostack),
            );
            Cache_Flush_rom(0);
            Cache_Read_Enable_rom(0);
        }
    }
}
