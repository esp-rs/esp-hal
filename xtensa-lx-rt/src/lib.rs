//! Minimal startup/runtime for Xtensa LX CPUs.
//!
//! ## Feature Flags
#![doc = document_features::document_features!(feature_label = r#"<span class="stab portability"><code>{feature}</code></span>"#)]
#![doc(html_logo_url = "https://docs.espressif.com/projects/rust/esp-rs-grey-bg.svg")]
#![allow(asm_sub_register, named_asm_labels)]
#![feature(asm_experimental_arch)]
#![no_std]

use core::arch::global_asm;

pub use macros::{entry, exception, interrupt, pre_init};
pub use xtensa_lx;

pub mod exception;
pub mod interrupt;

#[doc(hidden)]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn no_init_hook() {}

#[doc(hidden)]
#[unsafe(export_name = "_start_rust")]
pub unsafe extern "C" fn start_rust() -> ! {
    unsafe extern "C" {
        fn __post_init();
    }
    unsafe extern "Rust" {
        fn _setup_interrupts();
        fn hal_main() -> !;
    }

    unsafe {
        __post_init();
        _setup_interrupts();
        hal_main();
    }
}

#[doc(hidden)]
#[unsafe(export_name = "_default_setup_interrupts")]
pub unsafe fn default_setup_interrupts() {}

#[doc(hidden)]
#[unsafe(export_name = "_default_hal_main")]
pub unsafe fn default_hal_main() -> ! {
    unsafe extern "C" {
        fn main() -> !;
    }

    unsafe { main() }
}

unsafe extern "C" {
    fn __pre_init();

    static __sbss: u32;
    static __ebss: u32;

    static __sdata: u32;
    static __edata: u32;
    static __sidata: u32;

    static _init_start: u32;

    static _stack_start_cpu0: u32;
}

global_asm!(
    "
    // LLVM does not emit `.xtensa.info`. Without an input `.xtensa.info`, GNU ld crashes in
    // `NOCROSSREFS` checks.
    .section .xtensa.info,\"\",@note
    .4byte 12, 32, 1
    .asciz \"Xtensa_Info\"
    .ascii \"USE_ABSOLUTE_LITERALS=0\\nABI=0\\n\"
    .2byte 0

    .section .rwtext,\"ax\",@progbits
    .literal sym__pre_init, {__pre_init}
    .literal sym_start_rust, {_start_rust}

    .literal sym_stack_start_cpu0, {_stack_start_cpu0}

    .literal sym_init_start, {_init_start}
    .literal sym_bss_end, {__ebss}
    .literal sym_bss_start, {__sbss}
    .literal sym_data_start, {__sdata}
    .literal sym_data_end, {__edata}
    .literal sym_sidata, {__sidata}
",
    __pre_init = sym __pre_init,
    _start_rust = sym start_rust,

    _stack_start_cpu0 = sym _stack_start_cpu0,

    __ebss = sym __ebss,
    __sbss = sym __sbss,
    __sdata = sym __sdata,
    __edata = sym __edata,
    __sidata = sym __sidata,

    _init_start = sym _init_start,
);

// `Reset` must be a single item: rustc does not emit separate `global_asm!` items in source
// order.
cfg_global_asm!(
    "
    // _xtensa_lx_rt_zero_fill
    //
    // Input arguments:
    // a2: start address (used as a cursor)
    // a3: end address

    .section .rwtext,\"ax\",@progbits
    .global _xtensa_lx_rt_zero_fill
    .p2align 2
    .type _xtensa_lx_rt_zero_fill,@function
_xtensa_lx_rt_zero_fill:
    entry  a1, 0x10               // 16-byte base save area for the caller's window spill
    bgeu   a2, a3, .Lfill_done    // If start >= end, skip zeroing
    movi.n a5, 0

.Lfill_loop:
    s32i.n a5, a2, 0              // Store the zero at the current cursor
    addi.n a2, a2, 4              // Increment the cursor by 4 bytes
    bltu   a2, a3, .Lfill_loop    // If cursor < end, repeat
.Lfill_done:
    retw.n

    // _xtensa_lx_rt_copy
    //
    // Input arguments:
    // a2: source address
    // a3: destination start address (used as a cursor)
    // a4: destination end address

    .section .rwtext,\"ax\",@progbits
    .global _xtensa_lx_rt_copy
    .p2align 2
    .type _xtensa_lx_rt_copy,@function
_xtensa_lx_rt_copy:
    entry  a1, 0x10              // 16-byte base save area for the caller's window spill
    bgeu   a3, a4, .Lcopy_done   // If start >= end, skip copying
.Lcopy_loop:
    l32i.n a5, a2, 0             // Load word from source pointer
    s32i.n a5, a3, 0             // Store word at destination pointer
    addi.n a3, a3, 4             // Increment destination pointer by 4 bytes
    addi.n a2, a2, 4             // Increment source pointer by 4 bytes
    bltu   a3, a4, .Lcopy_loop   // If cursor < end, repeat
.Lcopy_done:
    retw.n

    .section .rwtext,\"ax\",@progbits
    .global Reset
    .p2align 2
    .type Reset,@function
Reset:
    entry  a1, 0x10                 // We're using call4/callx4, reserve 16 bytes for register spill area
    movi   a0, 0                    // Trash the return address. Debuggers may use this to stop unwinding.

    wsr.intenable a0                // Disable interrupts

    l32r   a2, sym_stack_start_cpu0 // a2 is our temporary value register
    mov    sp, a2                   // Set the stack pointer.

    l32r   a2, sym__pre_init
    callx4 a2                       // Call the pre-initialization function.

    l32r   a6, sym_sidata           // Arguments - source data pointer
    l32r   a7, sym_data_start       //           - destination pointer
    l32r   a8, sym_data_end         //           - destination end pointer
    call4  _xtensa_lx_rt_copy       // Copy .data section

    l32r   a6, sym_bss_start
    l32r   a7, sym_bss_end
    call4  _xtensa_lx_rt_zero_fill

    memw    // Make sure all writes are completed before proceeding. At this point, all static variables have been initialized.
",
    // According to 4.4.7.2 of the xtensa isa, ccount and compare are undefined on
    // reset, set all values to zero to disable. ("timer interrupts are cleared by writing CCOMPARE[i]")
    #[cfg(XCHAL_HAVE_TIMER0)]
    "wsr.ccompare0 a0",
    #[cfg(XCHAL_HAVE_TIMER1)]
    "wsr.ccompare1 a0",
    #[cfg(XCHAL_HAVE_TIMER2)]
    "wsr.ccompare2 a0",
    #[cfg(XCHAL_HAVE_TIMER3)]
    "wsr.ccompare3 a0",
    #[cfg(any(
        XCHAL_HAVE_TIMER0,
        XCHAL_HAVE_TIMER1,
        XCHAL_HAVE_TIMER2,
        XCHAL_HAVE_TIMER3
    ))]
    "isync",
    "
    l32r   a2, sym_init_start // vector table address
    wsr.vecbase a2

    l32r   a2, sym_start_rust
    callx4 a2
    ",
);

// We redefine these functions to avoid pulling in `xtensa-lx` as a dependency:

// CPU Interrupts
unsafe extern "C" {
    #[cfg(XCHAL_HAVE_TIMER0)]
    pub fn Timer0(save_frame: &mut crate::exception::Context);
    #[cfg(XCHAL_HAVE_TIMER1)]
    pub fn Timer1(save_frame: &mut crate::exception::Context);
    #[cfg(XCHAL_HAVE_TIMER2)]
    pub fn Timer2(save_frame: &mut crate::exception::Context);
    #[cfg(XCHAL_HAVE_TIMER3)]
    pub fn Timer3(save_frame: &mut crate::exception::Context);

    #[cfg(XCHAL_HAVE_PROFILING)]
    pub fn Profiling(save_frame: &mut crate::exception::Context);

    #[cfg(XCHAL_HAVE_SOFTWARE0)]
    pub fn Software0(save_frame: &mut crate::exception::Context);
    #[cfg(XCHAL_HAVE_SOFTWARE1)]
    pub fn Software1(save_frame: &mut crate::exception::Context);

    #[cfg(XCHAL_HAVE_NMI)]
    pub fn NMI(save_frame: &mut crate::exception::Context);
}

#[doc(hidden)]
#[macro_export]
macro_rules! cfg_asm {
    (@inner, [$($x:tt)*], [$($opts:tt)*], ) => {
        asm!($($x)* $($opts)*)
    };
    (@inner, [$($x:tt)*], [$($opts:tt)*], #[cfg($meta:meta)] $asm:literal, $($rest:tt)*) => {
        #[cfg($meta)]
        cfg_asm!(@inner, [$($x)* $asm,], [$($opts)*], $($rest)*);
        #[cfg(not($meta))]
        cfg_asm!(@inner, [$($x)*], [$($opts)*], $($rest)*)
    };
    (@inner, [$($x:tt)*], [$($opts:tt)*], $asm:literal, $($rest:tt)*) => {
        cfg_asm!(@inner, [$($x)* $asm,], [$($opts)*], $($rest)*)
    };
    ({$($asms:tt)*}, $($opts:tt)*) => {
        cfg_asm!(@inner, [], [$($opts)*], $($asms)*)
    };
}

#[doc(hidden)]
#[macro_export]
macro_rules! cfg_global_asm {
    {@inner, [$($x:tt)*], } => {
        global_asm!{$($x)*}
    };
    (@inner, [$($x:tt)*], #[cfg($meta:meta)] $asm:literal, $($rest:tt)*) => {
        #[cfg($meta)]
        cfg_global_asm!{@inner, [$($x)* $asm,], $($rest)*}
        #[cfg(not($meta))]
        cfg_global_asm!{@inner, [$($x)*], $($rest)*}
    };
    {@inner, [$($x:tt)*], $asm:literal, $($rest:tt)*} => {
        cfg_global_asm!{@inner, [$($x)* $asm,], $($rest)*}
    };
    {$($asms:tt)*} => {
        cfg_global_asm!{@inner, [], $($asms)*}
    };
}
