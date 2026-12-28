#![cfg_attr(not(feature = "rt"), expect(unused))]

use core::{ops::Range, sync::atomic::Ordering};

use portable_atomic::AtomicU32;
use procmacros::ram;

use crate::efuse::ChipRevision;

#[cfg_attr(esp32, path = "esp32/mod.rs")]
#[cfg_attr(esp32c2, path = "esp32c2/mod.rs")]
#[cfg_attr(esp32c3, path = "esp32c3/mod.rs")]
#[cfg_attr(esp32c5, path = "esp32c5/mod.rs")]
#[cfg_attr(esp32c6, path = "esp32c6/mod.rs")]
#[cfg_attr(esp32c61, path = "esp32c61/mod.rs")]
#[cfg_attr(esp32h2, path = "esp32h2/mod.rs")]
#[cfg_attr(esp32h21, path = "esp32h21/mod.rs")]
#[cfg_attr(esp32h4, path = "esp32h4/mod.rs")]
#[cfg_attr(esp32p4, path = "esp32p4/mod.rs")]
#[cfg_attr(esp32s2, path = "esp32s2/mod.rs")]
#[cfg_attr(esp32s3, path = "esp32s3/mod.rs")]
#[cfg_attr(esp32s31, path = "esp32s31/mod.rs")]
mod implementation;

#[cfg(soc_cpu_has_branch_predictor)]
pub(crate) mod branch_predictor;

#[cfg(any(
    all(feature = "unstable", flash_driver_supported),
    cpu_retention = "software"
))]
pub(crate) mod cache;

#[cfg(soc_has_xtal32k_pads)]
pub(crate) mod xtal32k;

#[cfg(all(soc_has_usb_device, gpio_driver_supported))]
pub(crate) mod usb_phy;

/// Applies the CPU root clock and the CPU and bus dividers that the registers already hold.
///
/// The bus can stop when that combination is not valid.
#[cfg(soc_has_bus_clock_update)]
pub(crate) fn update_bus_clocks() {
    cfg_select! {
        soc_has_hp_sys_clkrst => {
            use crate::peripherals::HP_SYS_CLKRST;

            HP_SYS_CLKRST::regs()
                .root_clk_ctrl0()
                .modify(|_, w| w.soc_clk_div_update().set_bit());
            while HP_SYS_CLKRST::regs()
                .root_clk_ctrl0()
                .read()
                .soc_clk_div_update()
                .bit_is_set()
            {
                core::hint::spin_loop();
            }
        }
        _ => {
            use crate::peripherals::PCR;

            PCR::regs()
                .bus_clk_update()
                .write(|w| w.bus_clock_update().set_bit());
            while PCR::regs()
                .bus_clk_update()
                .read()
                .bus_clock_update()
                .bit_is_set()
            {
                core::hint::spin_loop();
            }
        }
    }

    // `ets_delay_us` counts CPU cycles, so the ROM must know the CPU frequency.
    esp_rom_sys::rom::ets_update_cpu_frequency_rom(clocks::cpu_clk_frequency() / 1_000_000);
}

/// Lets the hardware lower APB_CLK while the APB bus is idle.
#[cfg(soc_has_apb_frequency_reduction)]
pub(crate) fn enable_apb_frequency_reduction(enable: bool) {
    const DIVIDER: u16 = esp_config::esp_config_int!(u16, "ESP_HAL_CONFIG_APB_FREQUENCY_REDUCTION");

    // The hardware divides AHB_CLK by the field value + 1. The value 0 disables the reduction.
    let field = if enable { (DIVIDER - 1) as u8 } else { 0 };
    crate::peripherals::PCR::regs()
        .apb_freq_conf()
        .modify(|_, w| unsafe { w.apb_decrease_div_num().bits(field) });
}

cfg_select! {
    all(feature = "unstable", ulp_riscv_driver_supported) => {
        pub use self::implementation::*;
    }
    _ => {
        pub(crate) use self::implementation::*;
    }
}

/// The cores share the cache sync registers. A cache operation from one core while the other
/// core's operation runs can discard either one.
#[cfg(all(multi_core, not(esp32)))]
pub(crate) static CACHE_SYNC_LOCK: esp_sync::RawMutex = esp_sync::RawMutex::new();

#[cfg(soc_cache_writeback_needs_sync_twice)]
#[inline(always)]
fn cache_writeback_range_unprotected(map: u32, addr: u32, size: u32, line_size: u32) {
    // Use wrapping/bitwise arithmetic so this function stays panic-free when inlined into
    // `.init` during `code-in-psram` startup.
    let mask = line_size.wrapping_sub(1);
    let offset = addr & mask;
    // Align up to `line_size`; fall back to a full-cache write-back (`addr = 0, size = 0`) on
    // overflow.
    let (addr, size) = match size.checked_add(offset).and_then(|s| s.checked_add(mask)) {
        Some(aligned) => (addr & !mask, aligned & !mask),
        None => (0, 0),
    };

    cache_writeback(map, addr, size);
}

// Conflicting writes can cause a single write-back pass to miss dirty lines.
// See <https://github.com/espressif/esp-idf/blob/383dda6c182/components/esp_rom/patches/esp_rom_cache_writeback_esp32p4_esp32s31.c#L39-L77>
// and <https://github.com/espressif/esp-idf/blob/383dda6c182/components/esp_rom/patches/esp_rom_cache_writeback_esp32c5_esp32c61_esp32h4.c#L35-L45>.
#[cfg(soc_cache_writeback_needs_sync_twice)]
#[inline(always)]
fn cache_writeback(map: u32, addr: u32, size: u32) {
    let cache = crate::peripherals::CACHE::regs();
    cfg_select! {
        // The ESP32-C61 PAC prefixes these CACHE sync registers and fields with `cache_`.
        esp32c61 => {
            cache.cache_sync_map().write(|w| unsafe { w.bits(map) });
            cache.cache_sync_addr().write(|w| unsafe { w.bits(addr) });
            cache.cache_sync_size().write(|w| unsafe { w.bits(size) });

            for _ in 0..2 {
                // The register resets with `INVALIDATE_ENA` set, and an invalidate drops the dirty
                // lines.
                unsafe {
                    cache
                        .cache_sync_ctrl()
                        .write_with_zero(|w| w.cache_writeback_ena().set_bit())
                };
                while cache
                    .cache_sync_ctrl()
                    .read()
                    .cache_sync_done()
                    .bit_is_clear()
                {}
            }
        }
        _ => {
            cache.sync_map().write(|w| unsafe { w.bits(map) });
            cache.sync_addr().write(|w| unsafe { w.bits(addr) });
            cache.sync_size().write(|w| unsafe { w.bits(size) });

            for _ in 0..2 {
                // The register resets with `INVALIDATE_ENA` set, and an invalidate drops the dirty
                // lines.
                unsafe {
                    cache
                        .sync_ctrl()
                        .write_with_zero(|w| w.writeback_ena().set_bit())
                };
                while cache.sync_ctrl().read().sync_done().bit_is_clear() {}
            }
        }
    }
}

#[allow(unused)]
pub(crate) fn is_valid_ram_address(address: usize) -> bool {
    addr_in_range(address, memory_range!("DRAM")) || is_uncached_ram_address(address)
}

/// Returns whether `address` is in the linked uncached sections.
pub(crate) fn is_uncached_ram_address(address: usize) -> bool {
    let range = cfg_select! {
        esp32p4 => uncached_ram_range(),
        // Other chips have no uncached RAM.
        _ => 0..0,
    };
    range.contains(&address)
}

#[cfg(esp32p4)]
fn uncached_ram_range() -> Range<usize> {
    unsafe extern "C" {
        static _uncached_data_start: u8;
        static _uncached_end: u8;
    }

    let start = &raw const _uncached_data_start as usize;
    let end = &raw const _uncached_end as usize;
    start..end
}

#[allow(unused)]
pub(crate) fn is_slice_in_dram<T>(slice: &[T]) -> bool {
    #[cfg(esp32p4)]
    if slice_in_range(slice, uncached_ram_range()) {
        return true;
    }

    slice_in_range(slice, memory_range!("DRAM"))
}

#[allow(unused)]
#[cfg(soc_has_psram)]
pub(crate) fn is_valid_psram_address(address: usize) -> bool {
    addr_in_range(address, crate::psram::psram_range())
}

#[allow(unused)]
#[cfg(soc_has_psram)]
pub(crate) fn is_slice_in_psram<T>(slice: &[T]) -> bool {
    slice_in_range(slice, crate::psram::psram_range())
}

#[allow(unused)]
pub(crate) fn is_valid_memory_address(address: usize) -> bool {
    cfg_select! {
        soc_has_psram => is_valid_ram_address(address) || is_valid_psram_address(address),
        _ => is_valid_ram_address(address),
    }
}

fn slice_in_range<T>(slice: &[T], range: Range<usize>) -> bool {
    let slice = slice.as_ptr_range();
    let start = slice.start as usize;
    let end = slice.end as usize;
    // `end` is >= `start`, so we don't need to check that `end > range.start`
    // `end` is also one past the last element, so it can be equal to the range's
    // end which is also one past the memory region's last valid address.
    addr_in_range(start, range.clone()) && end <= range.end
}

pub(crate) fn addr_in_range(addr: usize, range: Range<usize>) -> bool {
    range.contains(&addr)
}

// With code in PSRAM, `.init.rust` stays in flash, outside the link check on `.init`: `hal_main`
// calls `.text` after the copy.
#[cfg(feature = "rt")]
#[cfg(riscv)]
#[unsafe(export_name = "hal_main")]
#[unsafe(link_section = ".init.rust")]
fn hal_main(a0: usize, a1: usize, a2: usize) -> ! {
    #[cfg(code_in_psram)]
    crate::psram::code_in_psram::start();
    start_main(a0, a1, a2)
}

/// With code in PSRAM, this is the first function that runs from PSRAM.
#[cfg(feature = "rt")]
#[cfg_attr(xtensa, unsafe(export_name = "hal_main"))]
#[cfg_attr(code_in_psram, inline(never))]
#[cfg_attr(all(riscv, not(code_in_psram)), inline(always))]
fn start_main(#[cfg(riscv)] a0: usize, #[cfg(riscv)] a1: usize, #[cfg(riscv)] a2: usize) -> ! {
    #[cfg(code_in_psram)]
    {
        crate::psram::code_in_psram::unmap_flash();
        // The interrupt handlers are in `.text`, so the trap vector is `_pre_init_trap` until here.
        crate::interrupt::setup_interrupts();
    }

    unsafe { __esp_bootloader_init() };
    cfg_select! {
        riscv => {
            unsafe extern "Rust" {
                fn main(a0: usize, a1: usize, a2: usize) -> !;
            }
            unsafe { main(a0, a1, a2) }
        }
        xtensa => {
            unsafe extern "C" {
                fn main() -> !;
            }
            unsafe { main() }
        }
    }
}

#[cfg(feature = "rt")]
unsafe extern "C" {
    /// Hardware setup a bootloader support crate needs once `.data` and `.bss` are initialized,
    /// just before `main`. `hal-defaults.x` maps it to `__esp_bootloader_default_init` unless the
    /// bootloader support crate defines it.
    fn __esp_bootloader_init();
}

#[cfg(feature = "rt")]
#[unsafe(export_name = "__esp_bootloader_default_init")]
extern "C" fn esp_bootloader_default_init() {}

#[cfg(all(xtensa, feature = "rt"))]
mod xtensa {
    use core::arch::{global_asm, naked_asm};

    extern "C" fn __init_persistent() -> bool {
        matches!(
            crate::system::reset_reason(),
            None | Some(crate::rtc_cntl::SocResetReason::ChipPowerOn)
        )
    }

    unsafe extern "C" {
        static _dram2_uninit_bss_start: u32;
        static _dram2_uninit_bss_end: u32;
        static _rtc_fast_bss_start: u32;
        static _rtc_fast_bss_end: u32;
        static _rtc_fast_persistent_end: u32;
        static _rtc_fast_persistent_start: u32;

        static _rtc_slow_bss_start: u32;
        static _rtc_slow_bss_end: u32;
        static _rtc_slow_persistent_end: u32;
        static _rtc_slow_persistent_start: u32;

        fn _xtensa_lx_rt_zero_fill(s: *mut u32, e: *mut u32);

        static mut __stack_chk_guard: u32;
    }

    // `.literal` goes to the literal pool of the *current* section. With full LTO the
    // module assembly of all crates is one stream, so which section is current here
    // depends on the crate order. Select `.text` explicitly so the table always lands in
    // the bare `.literal` pool in flash, where the linker script puts it next to
    // `__post_init`.
    global_asm!(
        "
        .pushsection .text,\"ax\",@progbits
        .literal sym_init_persistent, {__init_persistent}
        .literal sym_xtensa_lx_rt_zero_fill, {_xtensa_lx_rt_zero_fill}

        .literal sym_dram2_uninit_bss_start, {_dram2_uninit_bss_start}
        .literal sym_dram2_uninit_bss_end, {_dram2_uninit_bss_end}

        .literal sym_rtc_fast_bss_start, {_rtc_fast_bss_start}
        .literal sym_rtc_fast_bss_end, {_rtc_fast_bss_end}
        .literal sym_rtc_fast_persistent_end, {_rtc_fast_persistent_end}
        .literal sym_rtc_fast_persistent_start, {_rtc_fast_persistent_start}

        .literal sym_rtc_slow_bss_start, {_rtc_slow_bss_start}
        .literal sym_rtc_slow_bss_end, {_rtc_slow_bss_end}
        .literal sym_rtc_slow_persistent_end, {_rtc_slow_persistent_end}
        .literal sym_rtc_slow_persistent_start, {_rtc_slow_persistent_start}

        .popsection
        ",
        __init_persistent = sym __init_persistent,
        _xtensa_lx_rt_zero_fill = sym _xtensa_lx_rt_zero_fill,

        _dram2_uninit_bss_end = sym _dram2_uninit_bss_end,
        _dram2_uninit_bss_start = sym _dram2_uninit_bss_start,

        _rtc_fast_bss_end = sym _rtc_fast_bss_end,
        _rtc_fast_bss_start = sym _rtc_fast_bss_start,
        _rtc_fast_persistent_end = sym _rtc_fast_persistent_end,
        _rtc_fast_persistent_start = sym _rtc_fast_persistent_start,

        _rtc_slow_bss_end = sym _rtc_slow_bss_end,
        _rtc_slow_bss_start = sym _rtc_slow_bss_start,
        _rtc_slow_persistent_end = sym _rtc_slow_persistent_end,
        _rtc_slow_persistent_start = sym _rtc_slow_persistent_start,

    );

    #[unsafe(export_name = "__post_init")]
    #[unsafe(naked)]
    #[allow(named_asm_labels)]
    extern "C" fn post_init() {
        naked_asm!(
            "
            entry  a1, 0x10                            // 4 words for callx4 spill area

            l32r   a2, sym_xtensa_lx_rt_zero_fill      // Pre-load address of zero-fill function

            l32r   a6, sym_dram2_uninit_bss_start      // Set input range to .dram2_uninit.bss
            l32r   a7, sym_dram2_uninit_bss_end        //
            callx4 a2                                  // Zero-fill

            l32r   a6, sym_rtc_fast_bss_start          // Set input range to .rtc_fast.bss
            l32r   a7, sym_rtc_fast_bss_end            //
            callx4 a2                                  // Zero-fill

            l32r   a6, sym_rtc_slow_bss_start          // Set input range to .rtc_slow.bss
            l32r   a7, sym_rtc_slow_bss_end            //
            callx4 a2                                  // Zero-fill

            l32r   a3, sym_init_persistent             // Do we need to initialize persistent data?
            callx4 a3
            beqz   a6, .Lpost_init_return              // If not, skip initialization

            l32r   a6, sym_rtc_fast_persistent_start   // Set input range to .rtc_fast.persistent
            l32r   a7, sym_rtc_fast_persistent_end     //
            callx4 a2                                  // Zero-fill

            l32r   a6, sym_rtc_slow_persistent_start   // Set input range to .rtc_slow.persistent
            l32r   a7, sym_rtc_slow_persistent_end     //
            callx4 a2                                  // Zero-fill

        .Lpost_init_return:
            retw.n
        ",
        )
    }

    // The section switch must stay in the same block as the literals: rustc does not emit
    // separate `global_asm!` items in source order.
    global_asm!(
        cfg_select! {
            esp32s3 => ".pushsection .rwtext,\"ax\",@progbits",
            _ => ".pushsection .text,\"ax\",@progbits",
        },
        "
        .literal sym_stack_chk_guard, {__stack_chk_guard}
        .literal stack_guard_value, {stack_guard_value}
        .literal sym_esp32_init, {__esp32_init}
        .popsection
        ",
        __stack_chk_guard = sym __stack_chk_guard,
        stack_guard_value = const esp_config::esp_config_int!(
            u32,
            "ESP_HAL_CONFIG_STACK_GUARD_VALUE"
        ),
        __esp32_init = sym esp32_init,
    );

    #[cfg_attr(esp32s3, unsafe(link_section = ".rwtext"))]
    #[unsafe(export_name = "__pre_init")]
    #[unsafe(naked)]
    unsafe extern "C" fn esp32_reset() {
        // Set up stack protector value before jumping to a rust function
        naked_asm! {
            "
            entry a1, 0x10 // 4 words for callx4 spill area

            // Set up the stack protector value
            l32r   a2, sym_stack_chk_guard
            l32r   a3, stack_guard_value
            s32i.n a3, a2, 0

            l32r   a2, sym_esp32_init
            callx4 a2

            retw.n
            "
        }
    }

    #[cfg_attr(esp32s3, unsafe(link_section = ".rwtext"))]
    fn esp32_init() {
        unsafe {
            super::configure_cpu_caches();
        }
    }

    #[unsafe(no_mangle)]
    extern "C" fn _setup_interrupts() {
        crate::interrupt::setup_interrupts();
    }
}

#[cfg(feature = "rt")]
#[ram(unstable(checked))]
#[unsafe(export_name = "__stack_chk_fail")]
unsafe extern "C" fn stack_chk_fail() -> ! {
    // Instrumented code in `.rwtext.checked` calls this function, so it lives there too, and the
    // link fails if it calls the panic machinery in flash directly. The link check cannot see a
    // call through a pointer, and the volatile read keeps the compiler from turning it back into a
    // direct call. While the caches are suspended, the call cannot fetch its code and the core
    // locks up.
    #[ram]
    static PANIC: fn() -> ! = stack_chk_panic;
    let panic = unsafe { (&raw const PANIC).read_volatile() };
    panic()
}

#[cfg(feature = "rt")]
fn stack_chk_panic() -> ! {
    panic!("Stack corruption detected");
}

#[cfg(all(feature = "rt", riscv))]
unsafe extern "C" {
    static mut __stack_chk_guard: u32;
}

#[cfg(all(feature = "rt", riscv))]
#[unsafe(naked)]
#[unsafe(link_section = ".init")]
#[unsafe(no_mangle)]
unsafe extern "C" fn __esp_hal_pre_init() {
    // A stack-protected prologue would save the old canary and fail on return.
    core::arch::naked_asm!(
        "
        la   t0, {guard}
        li   t1, {value}
        sw   t1, 0(t0)
        tail {init}
        ",
        guard = sym __stack_chk_guard,
        value = const esp_config::esp_config_int!(u32, "ESP_HAL_CONFIG_STACK_GUARD_VALUE"),
        init = sym init_ram,
    );
}

// Before ordinary .bss and .data, this code can only use the stack, linker symbols and ROM.
#[cfg(all(feature = "rt", riscv))]
#[unsafe(link_section = ".init")]
unsafe extern "C" fn init_ram() {
    unsafe extern "C" {
        static _dram2_uninit_bss_start: u8;
        static _dram2_uninit_bss_end: u8;
        static _rtc_fast_bss_start: u8;
        static _rtc_fast_bss_end: u8;
        static _rtc_fast_persistent_start: u8;
        static _rtc_fast_persistent_end: u8;
    }

    #[inline(always)]
    unsafe fn zero(start: *const u8, end: *const u8) {
        // The linker pads each range to a whole word, but the end symbol can precede the padding.
        let mut addr = start as usize;
        while addr < end as usize {
            unsafe { crate::private::panic_free::store_word(addr as *mut u32, 0) };
            addr = addr.wrapping_add(4);
        }
    }

    unsafe {
        zero(
            &raw const _dram2_uninit_bss_start,
            &raw const _dram2_uninit_bss_end,
        );
        zero(&raw const _rtc_fast_bss_start, &raw const _rtc_fast_bss_end);
        if &raw const _rtc_fast_persistent_start < &raw const _rtc_fast_persistent_end
            && crate::rom::rtc_get_reset_reason(0)
                == crate::rtc_cntl::SocResetReason::ChipPowerOn as u32
        {
            zero(
                &raw const _rtc_fast_persistent_start,
                &raw const _rtc_fast_persistent_end,
            );
        }
    }

    #[cfg(esp32p4)]
    unsafe {
        unsafe extern "C" {
            static _uncached_bss_start: u8;
            static _uncached_bss_end: u8;
        }
        zero(&raw const _uncached_bss_start, &raw const _uncached_bss_end);
    }
}

#[cfg(all(init_stack_ptr_range_check, feature = "rt"))]
pub(crate) fn ensure_stack_pointer_in_range() {
    unsafe extern "C" {
        static _stack_end_cpu0: u32;
        static _stack_start_cpu0: u32;
    }
    let current_sp: usize;
    cfg_select! {
        xtensa => unsafe {
            core::arch::asm!("mov {0}, sp", out(reg) current_sp);
        },
        _ => unsafe {
            core::arch::asm!("mv {0}, sp", out(reg) current_sp);
        },
    }
    let stack_bottom = (&raw const _stack_end_cpu0) as usize;
    let stack_top = (&raw const _stack_start_cpu0) as usize;
    assert!(
        current_sp > stack_bottom && current_sp <= stack_top,
        "stack pointer out of range: sp=0x{:x}, bottom=0x{:x}, top=0x{:x}",
        current_sp,
        stack_bottom,
        stack_top
    );
}

#[cfg(all(feature = "rt", stack_guard_monitoring))]
pub(crate) fn enable_main_stack_guard_monitoring() {
    unsafe {
        unsafe extern "C" {
            static mut __stack_chk_guard: u32;
        }

        let guard_addr = core::ptr::addr_of_mut!(__stack_chk_guard) as *mut _ as u32;
        crate::debugger::set_stack_watchpoint(guard_addr as usize);
    }
}

#[cfg(all(riscv, write_vec_table_monitoring))]
pub(crate) fn trap_section_protected() -> bool {
    cfg!(stack_guard_monitoring_with_debugger_connected) || !crate::debugger::debugger_connected()
}

#[cfg(all(riscv, write_vec_table_monitoring))]
pub(crate) fn setup_trap_section_protection() {
    if !trap_section_protected() {
        return;
    }

    unsafe extern "C" {
        static _rwtext_len: u32;
        static _trap_section_origin: u32;
    }

    let rwtext_len = core::ptr::addr_of!(_rwtext_len) as usize;

    // protect as much as possible via NAPOT
    let len = 1 << (usize::BITS - rwtext_len.leading_zeros() - 1) as usize;
    if len == 0 {
        warn!("No trap vector protection available");
        return;
    }

    // protect MTVEC and trap handlers
    // (probably plus some more bytes because of NAPOT)
    // via watchpoint 1.
    //
    // Why not use PMP? On C2/C3 the bootloader locks all available PMP entries.
    // And additionally we write to MTVEC for direct-vectoring and we write
    // to __EXTERNAL_INTERRUPTS when setting an interrupt handler.
    let addr = core::ptr::addr_of!(_trap_section_origin) as usize;

    unsafe {
        crate::debugger::set_watchpoint(1, addr, len);
    }
}

#[cfg(all(feature = "rt", enable_pmp, riscv))]
pub(crate) fn enable_pmp() {
    use core::arch::asm;

    #[derive(Debug, PartialEq, Eq)]
    enum PmpError {
        NoFreeEntries,
        InvalidRange,
    }

    unsafe fn pmp_add_tor_region(
        start_addr: u32,
        end_addr: u32,
        permission: u8,
    ) -> Result<(), PmpError> {
        // The CPU hardwires the address bits below the PMP granularity to zero, rounding both ends
        // of the region down. Round the start up instead, so that the region cannot grow downwards
        // over memory in front of it, such as the trap section and its interrupt handler table.
        let granularity = property!("soc.cpu_pmp_granularity");
        let start_addr = start_addr.next_multiple_of(granularity);
        let end_addr = end_addr & !(granularity - 1);

        if start_addr >= end_addr {
            return Err(PmpError::InvalidRange);
        }

        const MAX_PMP_ENTRIES: usize = 16;
        let mut free_idx = None;

        // 1. Find two consecutive unpopulated PMP entries
        for i in 1..MAX_PMP_ENTRIES {
            unsafe {
                if is_pmp_entry_free(i - 1) && is_pmp_entry_free(i) {
                    free_idx = Some(i);
                    break;
                }
            }
        }

        let idx = free_idx.ok_or(PmpError::NoFreeEntries)?;
        let start_idx = idx - 1;
        let end_idx = idx;

        // 2. Write the addresses to pmpaddr registers
        // For TOR: pmpaddr[idx-1] = start_bits, pmpaddr[idx] = end_bits
        // PMP addresses shift physical addresses down by 2 bits (34-bit physical address support)
        let pmpaddr_start = start_addr >> 2;
        let pmpaddr_end = end_addr >> 2;

        unsafe {
            write_pmpaddr(start_idx, pmpaddr_start);
            write_pmpaddr(end_idx, pmpaddr_end);
        }

        // 3. Configure the PMP settings
        unsafe {
            modify_pmp_config(start_idx, /* 0b00 | */ 1 << 7); // Off, no permissions, locked
            modify_pmp_config(end_idx, 0b01 << 3 | 1 << 7 | permission); // TOR, locked
        }

        // 4. Flush instruction cache / pipeline to ensure PMP takes effect immediately
        unsafe {
            asm!("fence", "fence.i", options(nostack));
        }

        Ok(())
    }

    /// Returns whether a PMP entry is unlocked and disabled (address matching OFF).
    unsafe fn is_pmp_entry_free(idx: usize) -> bool {
        let cfg_reg = idx / 4;
        let byte_offset = idx % 4;

        let cfg_val = unsafe { read_pmpcfg(cfg_reg) };
        let entry_cfg = (cfg_val >> (byte_offset * 8)) & 0xFF;

        // Unlocked and no permissions or address-matching mode configured.
        (entry_cfg & 0x9F) == 0
    }

    /// Helper to read pmpcfgX registers dynamically
    unsafe fn read_pmpcfg(reg: usize) -> u32 {
        let mut val: u32;
        unsafe {
            match reg {
                0 => asm!("csrr {}, pmpcfg0", out(reg) val),
                1 => asm!("csrr {}, pmpcfg1", out(reg) val),
                2 => asm!("csrr {}, pmpcfg2", out(reg) val),
                3 => asm!("csrr {}, pmpcfg3", out(reg) val),
                _ => panic!("Invalid PMP config register"),
            }
        }
        val
    }

    /// Helper to write to a dynamically chosen pmpcfgX register byte slot
    unsafe fn modify_pmp_config(idx: usize, byte_cfg: u8) {
        let reg = idx / 4;
        let byte_offset = idx % 4;
        let bit_shift = byte_offset * 8;

        let mut current_val = unsafe { read_pmpcfg(reg) };
        // Clear old configuration byte
        current_val &= !(0xFF << bit_shift);
        // Set new configuration byte
        current_val |= (byte_cfg as u32) << bit_shift;

        unsafe {
            match reg {
                0 => asm!("csrw pmpcfg0, {}", in(reg) current_val),
                1 => asm!("csrw pmpcfg1, {}", in(reg) current_val),
                2 => asm!("csrw pmpcfg2, {}", in(reg) current_val),
                3 => asm!("csrw pmpcfg3, {}", in(reg) current_val),
                _ => panic!("Invalid PMP config register"),
            }
        }
    }

    /// Helper to write to a pmpaddrX register
    unsafe fn write_pmpaddr(idx: usize, val: u32) {
        unsafe {
            match idx {
                0 => asm!("csrw pmpaddr0, {}", in(reg) val),
                1 => asm!("csrw pmpaddr1, {}", in(reg) val),
                2 => asm!("csrw pmpaddr2, {}", in(reg) val),
                3 => asm!("csrw pmpaddr3, {}", in(reg) val),
                4 => asm!("csrw pmpaddr4, {}", in(reg) val),
                5 => asm!("csrw pmpaddr5, {}", in(reg) val),
                6 => asm!("csrw pmpaddr6, {}", in(reg) val),
                7 => asm!("csrw pmpaddr7, {}", in(reg) val),
                8 => asm!("csrw pmpaddr8, {}", in(reg) val),
                9 => asm!("csrw pmpaddr9, {}", in(reg) val),
                10 => asm!("csrw pmpaddr10, {}", in(reg) val),
                11 => asm!("csrw pmpaddr11, {}", in(reg) val),
                12 => asm!("csrw pmpaddr12, {}", in(reg) val),
                13 => asm!("csrw pmpaddr13, {}", in(reg) val),
                14 => asm!("csrw pmpaddr14, {}", in(reg) val),
                15 => asm!("csrw pmpaddr15, {}", in(reg) val),
                _ => panic!("Invalid PMP address register index"),
            }
        }
    }

    // protect .rwtext
    unsafe {
        unsafe extern "C" {
            static _rwtext_start: u32;
            static _rwtext_end: u32;
        }

        #[allow(clippy::if_same_then_else, reason = "False positive")]
        if pmp_add_tor_region(
            &_rwtext_start as *const _ as u32,
            &_rwtext_end as *const _ as u32,
            0b101, // X-R
        )
        .is_ok()
        {
            debug!("PMP write protection enabled for .rwtext");
        } else {
            debug!("Unable to enable PMP for .rwtext");
        }
    }

    // protect .stack
    unsafe {
        unsafe extern "C" {
            static _stack_end_cpu0: u32;
            static _stack_start_cpu0: u32;
        }

        #[allow(clippy::if_same_then_else, reason = "False positive")]
        if pmp_add_tor_region(
            &_stack_end_cpu0 as *const _ as u32,
            &_stack_start_cpu0 as *const _ as u32,
            0b011, // -WR
        )
        .is_ok()
        {
            debug!("PMP execute protection enabled for .stack");
        } else {
            debug!("Unable to enable PMP for .stack");
        }
    }

    // protect data
    unsafe {
        unsafe extern "C" {
            static _data_start: u32;
            static _noinit_end: u32;
        }

        #[allow(clippy::if_same_then_else, reason = "False positive")]
        if pmp_add_tor_region(
            &_data_start as *const _ as u32,
            &_noinit_end as *const _ as u32,
            0b011, // -WR
        )
        .is_ok()
        {
            debug!("PMP execute protection enabled for data");
        } else {
            debug!("Unable to enable PMP for data");
        }
    }
}

static CHIP_REVISION: AtomicU32 = AtomicU32::new(0);
const LOADED: u32 = 1 << 31;
const MAX_REVISION: ChipRevision = ChipRevision::from_packed(0xFFFF);

#[cold]
fn load_chip_revision_from_efuse() -> u16 {
    let chip_revision = crate::efuse::chip_revision();
    let chip_revision = chip_revision.packed();
    CHIP_REVISION.store(chip_revision as u32 | LOADED, Ordering::Release);
    chip_revision
}

#[ram]
fn load_chip_revision() -> ChipRevision {
    let stored = CHIP_REVISION.load(Ordering::Acquire);
    if stored & LOADED == 0 {
        return ChipRevision::from_packed(load_chip_revision_from_efuse());
    }
    ChipRevision::from_packed((stored & u16::MAX as u32) as u16)
}

fn chip_revision_in_range(range: Range<ChipRevision>) -> bool {
    const BUILD_TIME_MIN_REV: ChipRevision = ChipRevision::from_combined(
        esp_config::esp_config_int!(u16, "ESP_HAL_CONFIG_MIN_CHIP_REVISION"),
    );

    // Check to determine chip is obviously in or out of range, without reading efuse
    #[allow(
        clippy::absurd_extreme_comparisons,
        reason = "Not absurd depending on configuration"
    )]
    if range.end < BUILD_TIME_MIN_REV {
        // Chip will not boot in this range
        return false;
    }

    #[allow(
        clippy::absurd_extreme_comparisons,
        reason = "Not absurd depending on configuration"
    )]
    if range.start <= BUILD_TIME_MIN_REV && range.end == MAX_REVISION {
        return true;
    }

    let chip_revision = load_chip_revision();

    range.start <= chip_revision && chip_revision < range.end
}

/// Returns whether the chip revision is at least the given revision.
#[allow(dead_code)]
pub(crate) fn chip_revision_above(revision: ChipRevision) -> bool {
    chip_revision_in_range(revision..MAX_REVISION)
}

/// Returns whether the chip is at least the given revision, in the same major version.
#[allow(dead_code)]
pub(crate) fn chip_minor_revision_above(revision: ChipRevision) -> bool {
    let next_major = ChipRevision {
        major: revision.major + 1,
        minor: 0,
    };
    chip_revision_in_range(revision..next_major)
}
