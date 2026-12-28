//! Minimal startup/runtime for RISC-V CPUs from Espressif.
//!
//! ## Features
//!
//! This crate provides:
//!
//! - Before main initialization of the `.bss` and `.data` sections controlled by features
//! - `#[entry]` to declare the entry point of the program
//!
//! ## Feature Flags
#![doc = document_features::document_features!(feature_label = r#"<span class="stab portability"><code>{feature}</code></span>"#)]
#![doc(html_logo_url = "https://docs.espressif.com/projects/rust/esp-rs-grey-bg.svg")]
#![deny(missing_docs)]
#![no_std]

use core::arch::global_asm;

pub use riscv;
pub use riscv_rt::{TrapFrame, entry};

#[doc(hidden)]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn _dispatch_exception(trap_frame: &TrapFrame, _code: usize) {
    unsafe extern "C" {
        fn _start_trap_rust_hal(trap_frame: &TrapFrame);
    }

    unsafe {
        _start_trap_rust_hal(trap_frame);
    }
}

/// Parse cfg attributes inside a global_asm call.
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

// Linker ranges can span multiple Rust allocations. Only the assembly loops access the words.
global_asm!(
    r#"
    .pushsection .init, "ax"
    .global _esp_riscv_rt_zero_fill
    .type _esp_riscv_rt_zero_fill, @function
    .balign 4
_esp_riscv_rt_zero_fill:
    bgeu a0, a1, 3f
2:
    sw zero, 0(a0)
    addi a0, a0, 4
    bltu a0, a1, 2b
3:
    ret
    .size _esp_riscv_rt_zero_fill, . - _esp_riscv_rt_zero_fill
    .popsection

    .pushsection .text._esp_riscv_rt_copy, "ax"
    .global _esp_riscv_rt_copy
    .type _esp_riscv_rt_copy, @function
    .balign 4
_esp_riscv_rt_copy:
    bgeu a1, a2, 3f
2:
    lw t0, 0(a0)
    sw t0, 0(a1)
    addi a0, a0, 4
    addi a1, a1, 4
    bltu a1, a2, 2b
3:
    ret
    .size _esp_riscv_rt_copy, . - _esp_riscv_rt_copy
    .popsection
"#
);

cfg_global_asm! {
    r#"
.section .init, "ax"
.weak __pre_init
__pre_init:"#,
    // Zero .rtc_fast.bss
#[cfg(feature = "rtc-ram")]
    r#"
    la a0, _rtc_fast_bss_start
    la a1, _rtc_fast_bss_end
    bge a0, a1, 2f
    mv a3, x0
    1:
    sw a3, 0(a0)
    addi a0, a0, 4
    blt a0, a1, 1b
    2:
"#,
     // Zero .rtc_fast.persistent if the chip just powered on
 #[cfg(feature = "rtc-ram")]
    r#"
    mv a0, zero
    mv t0, ra
    call rtc_get_reset_reason
    mv ra, t0
    addi a1, zero, 1
    bne a0, a1, 2f
    la a0, _rtc_fast_persistent_start
    la a1, _rtc_fast_persistent_end
    bge a0, a1, 2f
    mv a3, x0
    1:
    sw a3, 0(a0)
    addi a0, a0, 4
    blt a0, a1, 1b
    2:
"#,
    // Zero .dram2_uninit.bss
    r#"
    la a0, _dram2_uninit_bss_start
    la a1, _dram2_uninit_bss_end
    bge a0, a1, 2f
    mv a3, x0
    1:
    sw a3, 0(a0)
    addi a0, a0, 4
    blt a0, a1, 1b
    2:
"#,
    // Zero .uncached.bss
#[cfg(feature = "uncached-ram")]
    r#"
    la a0, _uncached_bss_start
    la a1, _uncached_bss_end
    bge a0, a1, 2f
    mv a3, x0
    1:
    sw a3, 0(a0)
    addi a0, a0, 4
    blt a0, a1, 1b
    2:
"#,
r#"
    ret

/*
    Move SP to a valid memory region if needed.
*/

.section .trap.start, "ax"
.extern _pre_default_start_trap_ret
.global _pre_default_start_trap
_pre_default_start_trap:
    // move SP to some safe place if it's pointing below the RAM
    // or into .trap / .rwtext.
    //
    // Otherwise we won't be able to do anything reasonable
    // (since we don't have a working stack)
    //
    // most probably we will just print something and halt in this case
    // we actually can't do anything else
    csrw mscratch, t0
    la t0, _dram_data_start
    bge sp, t0, 1f

    // use the reserved exception cause 14 to signal we detected a stack overflow
    li t0, 14
    csrw mcause, t0

    // set SP to the start of the stack
    la sp, _stack_start
    li t0, 4 // make sure stack start is in RAM
    sub sp, sp, t0
    andi sp, sp, -16 // Force 16-byte alignment

    1:
    csrr t0, mscratch

    j _pre_default_start_trap_ret

/*
    Interrupt vector table (_vector_table)
*/

.section .trap, "ax"
.weak _vector_table
.type _vector_table, @function

.option push
.balign 0x100
.option norelax
.option norvc

_vector_table:
    j _start_trap
    j _start_Trap1_trap
    j _start_Trap2_trap
    j _start_Trap3_trap
    j _start_Trap4_trap
    j _start_Trap5_trap
    j _start_Trap6_trap
    j _start_Trap7_trap
    j _start_Trap8_trap
    j _start_Trap9_trap
    j _start_Trap10_trap
    j _start_Trap11_trap
    j _start_Trap12_trap
    j _start_Trap13_trap
    j _start_Trap14_trap
    j _start_Trap15_trap
    j _start_Trap16_trap
    j _start_Trap17_trap
    j _start_Trap18_trap
    j _start_Trap19_trap
    j _start_Trap20_trap
    j _start_Trap21_trap
    j _start_Trap22_trap
    j _start_Trap23_trap
    j _start_Trap24_trap
    j _start_Trap25_trap
    j _start_Trap26_trap
    j _start_Trap27_trap
    j _start_Trap28_trap
    j _start_Trap29_trap
    j _start_Trap30_trap
    j _start_Trap31_trap
"#,
 #[cfg(feature = "clic-48")]
r#"
    j _start_Trap32_trap
    j _start_Trap33_trap
    j _start_Trap34_trap
    j _start_Trap35_trap
    j _start_Trap36_trap
    j _start_Trap37_trap
    j _start_Trap38_trap
    j _start_Trap39_trap
    j _start_Trap40_trap
    j _start_Trap41_trap
    j _start_Trap42_trap
    j _start_Trap43_trap
    j _start_Trap44_trap
    j _start_Trap45_trap
    j _start_Trap46_trap
    j _start_Trap47_trap
"#,
r#"
    .option pop
"#,
}

#[cfg(not(riscv_has_f))]
macro_rules! interrupt_handler {
    () => {
        "handle_interrupts"
    };
}

#[cfg(all(riscv_has_f, not(feature = "float-save-restore")))]
macro_rules! interrupt_handler {
    () => {
        "handle_interrupts_disable_fpu"
    };
}

#[cfg(all(riscv_has_f, feature = "float-save-restore"))]
macro_rules! interrupt_handler {
    () => {
        "handle_interrupts_save_fpu"
    };
}

/// Calls `handle_interrupts` and keeps `fcsr` and the caller-saved FPU registers.
///
/// The `riscv-rt` trap handler saves the integer registers and executes `mret`. Return to the
/// trap handler with `ret`. Keep `sp` 16-byte aligned.
#[cfg(all(riscv_has_f, feature = "float-save-restore"))]
#[unsafe(naked)]
#[unsafe(no_mangle)]
#[unsafe(link_section = ".trap.start")]
extern "C" fn handle_interrupts_save_fpu() {
    core::arch::naked_asm! {
        "
        .cfi_startproc
        .option push
        .option arch, +f
        addi sp, sp, -96
        .cfi_def_cfa_offset 96
        sw ra, 0(sp)
        .cfi_offset ra, -96
        frcsr t0
        sw t0, 4(sp)
        # `fcsr` is CSR 0x003, DWARF register 0x1003.
        .cfi_offset 0x1003, -92

        fsw ft0, 8(sp)
        .cfi_offset ft0, -88
        fsw ft1, 12(sp)
        .cfi_offset ft1, -84
        fsw ft2, 16(sp)
        .cfi_offset ft2, -80
        fsw ft3, 20(sp)
        .cfi_offset ft3, -76
        fsw ft4, 24(sp)
        .cfi_offset ft4, -72
        fsw ft5, 28(sp)
        .cfi_offset ft5, -68
        fsw ft6, 32(sp)
        .cfi_offset ft6, -64
        fsw ft7, 36(sp)
        .cfi_offset ft7, -60
        fsw ft8, 40(sp)
        .cfi_offset ft8, -56
        fsw ft9, 44(sp)
        .cfi_offset ft9, -52
        fsw ft10, 48(sp)
        .cfi_offset ft10, -48
        fsw ft11, 52(sp)
        .cfi_offset ft11, -44
        fsw fa0, 56(sp)
        .cfi_offset fa0, -40
        fsw fa1, 60(sp)
        .cfi_offset fa1, -36
        fsw fa2, 64(sp)
        .cfi_offset fa2, -32
        fsw fa3, 68(sp)
        .cfi_offset fa3, -28
        fsw fa4, 72(sp)
        .cfi_offset fa4, -24
        fsw fa5, 76(sp)
        .cfi_offset fa5, -20
        fsw fa6, 80(sp)
        .cfi_offset fa6, -16
        fsw fa7, 84(sp)
        .cfi_offset fa7, -12

        jal ra, handle_interrupts

        flw ft0, 8(sp)
        flw ft1, 12(sp)
        flw ft2, 16(sp)
        flw ft3, 20(sp)
        flw ft4, 24(sp)
        flw ft5, 28(sp)
        flw ft6, 32(sp)
        flw ft7, 36(sp)
        flw ft8, 40(sp)
        flw ft9, 44(sp)
        flw ft10, 48(sp)
        flw ft11, 52(sp)
        flw fa0, 56(sp)
        flw fa1, 60(sp)
        flw fa2, 64(sp)
        flw fa3, 68(sp)
        flw fa4, 72(sp)
        flw fa5, 76(sp)
        flw fa6, 80(sp)
        flw fa7, 84(sp)

        lw t0, 4(sp)
        fscsr t0
        lw ra, 0(sp)
        .cfi_restore ra
        addi sp, sp, 96
        .cfi_def_cfa_offset 0
        ret
        .option pop
        .cfi_endproc
        "
    }
}

/// Calls `handle_interrupts` with `mstatus.FS` set to Off.
///
/// An FPU instruction in an interrupt handler then causes an illegal instruction exception. The
/// hardware does not change `mstatus.FS` on a trap or on `mret`, so this routine restores the
/// previous value.
#[cfg(all(riscv_has_f, not(feature = "float-save-restore")))]
#[unsafe(naked)]
#[unsafe(no_mangle)]
#[unsafe(link_section = ".trap.start")]
extern "C" fn handle_interrupts_disable_fpu() {
    core::arch::naked_asm! {
        "
        .cfi_startproc
        addi sp, sp, -16
        .cfi_def_cfa_offset 16
        sw ra, 0(sp)
        .cfi_offset ra, -16
        li t0, 0x6000
        csrrc t0, mstatus, t0
        sw t0, 4(sp)

        jal ra, handle_interrupts

        li t1, 0x6000
        csrc mstatus, t1
        lw t0, 4(sp)
        and t0, t0, t1
        csrs mstatus, t0
        lw ra, 0(sp)
        .cfi_restore ra
        addi sp, sp, 16
        .cfi_def_cfa_offset 0
        ret
        .cfi_endproc
        "
    }
}

macro_rules! define_interrupt {
    ($num:literal, $name:ident, $fname:ident) => {
        #[derive(Copy, Clone)]
        struct $name;

        unsafe impl riscv_rt::InterruptNumber for $name {
            const MAX_INTERRUPT_NUMBER: usize = if cfg!(feature = "clic-48") { 47 } else { 31 };

            fn number(self) -> usize {
                $num
            }

            fn from_number(_value: usize) -> riscv_rt::result::Result<Self> {
                Ok($name)
            }
        }

        unsafe impl riscv_rt::CoreInterruptNumber for $name {}

        #[unsafe(naked)]
        #[unsafe(link_section = ".trap.start")]
        #[riscv_rt::core_interrupt($name)]
        extern "C" fn $fname() {
            core::arch::naked_asm! {
                concat!(
                "
                li a0,",$num,"
                j ", interrupt_handler!(), "
                "
                )
            }
        }
    };
}

define_interrupt!(1, Trap1, trap1);
define_interrupt!(2, Trap2, trap2);
define_interrupt!(3, Trap3, trap3);
define_interrupt!(4, Trap4, trap4);
define_interrupt!(5, Trap5, trap5);
define_interrupt!(6, Trap6, trap6);
define_interrupt!(7, Trap7, trap7);
define_interrupt!(8, Trap8, trap8);
define_interrupt!(9, Trap9, trap9);
define_interrupt!(10, Trap10, trap10);
define_interrupt!(11, Trap11, trap11);
define_interrupt!(12, Trap12, trap12);
define_interrupt!(13, Trap13, trap13);
define_interrupt!(14, Trap14, trap14);
define_interrupt!(15, Trap15, trap15);
define_interrupt!(16, Trap16, trap16);
define_interrupt!(17, Trap17, trap17);
define_interrupt!(18, Trap18, trap18);
define_interrupt!(19, Trap19, trap19);
define_interrupt!(20, Trap20, trap20);
define_interrupt!(21, Trap21, trap21);
define_interrupt!(22, Trap22, trap22);
define_interrupt!(23, Trap23, trap23);
define_interrupt!(24, Trap24, trap24);
define_interrupt!(25, Trap25, trap25);
define_interrupt!(26, Trap26, trap26);
define_interrupt!(27, Trap27, trap27);
define_interrupt!(28, Trap28, trap28);
define_interrupt!(29, Trap29, trap29);
define_interrupt!(30, Trap30, trap30);
define_interrupt!(31, Trap31, trap31);

#[cfg(feature = "clic-48")]
mod clic {
    define_interrupt!(32, Trap32, trap32);
    define_interrupt!(33, Trap33, trap33);
    define_interrupt!(34, Trap34, trap34);
    define_interrupt!(35, Trap35, trap35);
    define_interrupt!(36, Trap36, trap36);
    define_interrupt!(37, Trap37, trap37);
    define_interrupt!(38, Trap38, trap38);
    define_interrupt!(39, Trap39, trap39);
    define_interrupt!(40, Trap40, trap40);
    define_interrupt!(41, Trap41, trap41);
    define_interrupt!(42, Trap42, trap42);
    define_interrupt!(43, Trap43, trap43);
    define_interrupt!(44, Trap44, trap44);
    define_interrupt!(45, Trap45, trap45);
    define_interrupt!(46, Trap46, trap46);
    define_interrupt!(47, Trap47, trap47);
}
