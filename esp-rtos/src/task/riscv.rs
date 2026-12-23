use core::ffi::c_void;

use esp_hal::{interrupt::__rtos_implementation::set_context_switch_handler, system::Cpu};

use crate::{
    SCHEDULER,
    task::{IdleFn, Task},
};

// `fcsr` is at word 32 of `CpuContext`, and `f0..f31` are at words 33 to 64.

/// Saves `fcsr` and `f0..f31` into the `CpuContext` at `tp`. Clobbers `t1`.
#[cfg(float_save_restore)]
macro_rules! fpu_save {
    () => {
        "
        .option push
        .option arch, +f
        frcsr t1
        sw t1, 32*4(tp)
        fsw f0,  33*4(tp)
        fsw f1,  34*4(tp)
        fsw f2,  35*4(tp)
        fsw f3,  36*4(tp)
        fsw f4,  37*4(tp)
        fsw f5,  38*4(tp)
        fsw f6,  39*4(tp)
        fsw f7,  40*4(tp)
        fsw f8,  41*4(tp)
        fsw f9,  42*4(tp)
        fsw f10, 43*4(tp)
        fsw f11, 44*4(tp)
        fsw f12, 45*4(tp)
        fsw f13, 46*4(tp)
        fsw f14, 47*4(tp)
        fsw f15, 48*4(tp)
        fsw f16, 49*4(tp)
        fsw f17, 50*4(tp)
        fsw f18, 51*4(tp)
        fsw f19, 52*4(tp)
        fsw f20, 53*4(tp)
        fsw f21, 54*4(tp)
        fsw f22, 55*4(tp)
        fsw f23, 56*4(tp)
        fsw f24, 57*4(tp)
        fsw f25, 58*4(tp)
        fsw f26, 59*4(tp)
        fsw f27, 60*4(tp)
        fsw f28, 61*4(tp)
        fsw f29, 62*4(tp)
        fsw f30, 63*4(tp)
        fsw f31, 64*4(tp)
        .option pop
        "
    };
}

/// Restores `fcsr` and `f0..f31` from the `CpuContext` at `tp`. Clobbers `t1`.
#[cfg(float_save_restore)]
macro_rules! fpu_restore {
    () => {
        "
        .option push
        .option arch, +f
        lw t1, 32*4(tp)
        fscsr t1
        flw f0,  33*4(tp)
        flw f1,  34*4(tp)
        flw f2,  35*4(tp)
        flw f3,  36*4(tp)
        flw f4,  37*4(tp)
        flw f5,  38*4(tp)
        flw f6,  39*4(tp)
        flw f7,  40*4(tp)
        flw f8,  41*4(tp)
        flw f9,  42*4(tp)
        flw f10, 43*4(tp)
        flw f11, 44*4(tp)
        flw f12, 45*4(tp)
        flw f13, 46*4(tp)
        flw f14, 47*4(tp)
        flw f15, 48*4(tp)
        flw f16, 49*4(tp)
        flw f17, 50*4(tp)
        flw f18, 51*4(tp)
        flw f19, 52*4(tp)
        flw f20, 53*4(tp)
        flw f21, 54*4(tp)
        flw f22, 55*4(tp)
        flw f23, 56*4(tp)
        flw f24, 57*4(tp)
        flw f25, 58*4(tp)
        flw f26, 59*4(tp)
        flw f27, 60*4(tp)
        flw f28, 61*4(tp)
        flw f29, 62*4(tp)
        flw f30, 63*4(tp)
        flw f31, 64*4(tp)
        .option pop
        "
    };
}

#[cfg(float_save_restore)]
macro_rules! cfi_fpu_in_context {
    () => {
        "
        # f0 to f31 are DWARF registers 32 to 63. ft0 is f0, fs0 is f8, fa0 is f10, fs2 is f18,
        # and ft8 is f28.
        .set DWARF_ft0, 32
        .set DWARF_ft1, 33
        .set DWARF_ft2, 34
        .set DWARF_ft3, 35
        .set DWARF_ft4, 36
        .set DWARF_ft5, 37
        .set DWARF_ft6, 38
        .set DWARF_ft7, 39
        .set DWARF_fs0, 40
        .set DWARF_fs1, 41
        .set DWARF_fa0, 42
        .set DWARF_fa1, 43
        .set DWARF_fa2, 44
        .set DWARF_fa3, 45
        .set DWARF_fa4, 46
        .set DWARF_fa5, 47
        .set DWARF_fa6, 48
        .set DWARF_fa7, 49
        .set DWARF_fs2, 50
        .set DWARF_fs3, 51
        .set DWARF_fs4, 52
        .set DWARF_fs5, 53
        .set DWARF_fs6, 54
        .set DWARF_fs7, 55
        .set DWARF_fs8, 56
        .set DWARF_fs9, 57
        .set DWARF_fs10, 58
        .set DWARF_fs11, 59
        .set DWARF_ft8, 60
        .set DWARF_ft9, 61
        .set DWARF_ft10, 62
        .set DWARF_ft11, 63
        .set DWARF_fcsr, 0x1003

        # Task path only. tp holds a CpuContext, and reg is at tp + offset.
        .macro cfi_fpu_in_context reg, offset
        .cfi_escape DW_CFA_expression
        cfi_reg \\reg
        # Length 4: DW_OP_drop (1), DW_OP_breg4 and the offset (3).
        .cfi_escape 4, DW_OP_drop, DW_OP_breg4
        cfi_offset_leb2 \\offset
        .endm

        # On the switch stack, where [sp + 4] holds the tp of the interrupted context:
        # `[sp + 4] != 0 ? [[sp + 4] + offset] : reg`.
        .macro cfi_fpu_on_switch_stack reg, offset
        .cfi_escape DW_CFA_val_expression
        cfi_reg \\reg
        # Length 19 + cfi_reg_bytes: DW_OP_drop (1), DW_OP_breg2 4 (2), DW_OP_deref (1),
        # DW_OP_bra (3), DW_OP_regval_type (2 + cfi_reg_bytes), DW_OP_skip (3),
        # DW_OP_breg2 4 (2), DW_OP_deref (1), DW_OP_plus_uconst and the offset (3),
        # DW_OP_deref (1).
        .cfi_escape 19 + cfi_reg_bytes, DW_OP_drop, \
            DW_OP_breg2, 4, DW_OP_deref, DW_OP_bra, 5 + cfi_reg_bytes, 0, DW_OP_regval_type
        cfi_reg \\reg
        .cfi_escape 0, DW_OP_skip, 7, 0, DW_OP_breg2, 4, DW_OP_deref, DW_OP_plus_uconst
        cfi_offset_leb2 \\offset
        .cfi_escape DW_OP_deref
        .endm

        .macro cfi_fpu_each rule
        \\rule fcsr, 32*4
        \\rule ft0, (33 + 0)*4
        \\rule ft1, (33 + 1)*4
        \\rule ft2, (33 + 2)*4
        \\rule ft3, (33 + 3)*4
        \\rule ft4, (33 + 4)*4
        \\rule ft5, (33 + 5)*4
        \\rule ft6, (33 + 6)*4
        \\rule ft7, (33 + 7)*4
        \\rule fa0, (33 + 10)*4
        \\rule fa1, (33 + 11)*4
        \\rule fa2, (33 + 12)*4
        \\rule fa3, (33 + 13)*4
        \\rule fa4, (33 + 14)*4
        \\rule fa5, (33 + 15)*4
        \\rule fa6, (33 + 16)*4
        \\rule fa7, (33 + 17)*4
        \\rule ft8, (33 + 28)*4
        \\rule ft9, (33 + 29)*4
        \\rule ft10, (33 + 30)*4
        \\rule ft11, (33 + 31)*4
        .endm

        # The callee-saved FPU registers keep their values across the scheduler call, so only a
        # task change makes them differ from the CpuContext.
        .macro cfi_fpu_callee_saved_each rule
        \\rule fs0, (33 + 8)*4
        \\rule fs1, (33 + 9)*4
        \\rule fs2, (33 + 18)*4
        \\rule fs3, (33 + 19)*4
        \\rule fs4, (33 + 20)*4
        \\rule fs5, (33 + 21)*4
        \\rule fs6, (33 + 22)*4
        \\rule fs7, (33 + 23)*4
        \\rule fs8, (33 + 24)*4
        \\rule fs9, (33 + 25)*4
        \\rule fs10, (33 + 26)*4
        \\rule fs11, (33 + 27)*4
        .endm

        cfi_fpu_each cfi_fpu_in_context
        "
    };
}

// Idle saves no FPU register, and nothing before the scheduler uses the FPU.
#[cfg(float_save_restore)]
macro_rules! cfi_fpu_task_or_idle {
    () => {
        "
        cfi_fpu_each cfi_in_context_or_same
        "
    };
}

#[cfg(float_save_restore)]
macro_rules! cfi_fpu_on_switch_stack {
    () => {
        "
        cfi_fpu_each cfi_fpu_on_switch_stack
        "
    };
}

#[cfg(float_save_restore)]
macro_rules! cfi_fpu_back_in_context {
    () => {
        "
        cfi_fpu_each cfi_in_context_or_same
        cfi_fpu_callee_saved_each cfi_in_context_or_same
        .purgem cfi_fpu_in_context
        .purgem cfi_fpu_on_switch_stack
        .purgem cfi_fpu_each
        .purgem cfi_fpu_callee_saved_each
        "
    };
}

#[cfg(not(float_save_restore))]
macro_rules! cfi_fpu_in_context {
    () => {
        ""
    };
}

#[cfg(not(float_save_restore))]
macro_rules! cfi_fpu_task_or_idle {
    () => {
        ""
    };
}

#[cfg(not(float_save_restore))]
macro_rules! cfi_fpu_on_switch_stack {
    () => {
        ""
    };
}

#[cfg(not(float_save_restore))]
macro_rules! cfi_fpu_back_in_context {
    () => {
        ""
    };
}

#[cfg(not(float_save_restore))]
macro_rules! fpu_save {
    () => {
        ""
    };
}
#[cfg(not(float_save_restore))]
macro_rules! fpu_restore {
    () => {
        ""
    };
}

/// Registers saved / restored
#[derive(Debug, Default, Clone)]
#[repr(C)]
pub struct CpuContext {
    /// Return address, stores the address to return to after a function call or
    /// interrupt.
    pub ra: usize,
    /// Temporary register t0, used for intermediate values.
    pub t0: usize,
    /// Temporary register t1, used for intermediate values.
    pub t1: usize,
    /// Temporary register t2, used for intermediate values.
    pub t2: usize,
    /// Temporary register t3, used for intermediate values.
    pub t3: usize,
    /// Temporary register t4, used for intermediate values.
    pub t4: usize,
    /// Temporary register t5, used for intermediate values.
    pub t5: usize,
    /// Temporary register t6, used for intermediate values.
    pub t6: usize,
    /// Argument register a0, typically used to pass the first argument to a
    /// function.
    pub a0: usize,
    /// Argument register a1, typically used to pass the second argument to a
    /// function.
    pub a1: usize,
    /// Argument register a2, typically used to pass the third argument to a
    /// function.
    pub a2: usize,
    /// Argument register a3, typically used to pass the fourth argument to a
    /// function.
    pub a3: usize,
    /// Argument register a4, typically used to pass the fifth argument to a
    /// function.
    pub a4: usize,
    /// Argument register a5, typically used to pass the sixth argument to a
    /// function.
    pub a5: usize,
    /// Argument register a6, typically used to pass the seventh argument to a
    /// function.
    pub a6: usize,
    /// Argument register a7, typically used to pass the eighth argument to a
    /// function.
    pub a7: usize,
    /// Saved register s0, used to hold values across function calls.
    pub s0: usize,
    /// Saved register s1, used to hold values across function calls.
    pub s1: usize,
    /// Saved register s2, used to hold values across function calls.
    pub s2: usize,
    /// Saved register s3, used to hold values across function calls.
    pub s3: usize,
    /// Saved register s4, used to hold values across function calls.
    pub s4: usize,
    /// Saved register s5, used to hold values across function calls.
    pub s5: usize,
    /// Saved register s6, used to hold values across function calls.
    pub s6: usize,
    /// Saved register s7, used to hold values across function calls.
    pub s7: usize,
    /// Saved register s8, used to hold values across function calls.
    pub s8: usize,
    /// Saved register s9, used to hold values across function calls.
    pub s9: usize,
    /// Saved register s10, used to hold values across function calls.
    pub s10: usize,
    /// Saved register s11, used to hold values across function calls.
    pub s11: usize,
    /// Global pointer register, holds the address of the global data area.
    pub gp: usize,
    /// Thread pointer register, holds the address of the thread-local storage
    /// area.
    pub tp: usize,
    /// Stack pointer register, holds the address of the top of the stack.
    pub sp: usize,
    /// Program counter, stores the address of the next instruction to be
    /// executed.
    pub pc: usize,
    /// Floating-point control and status register.
    #[cfg(float_save_restore)]
    pub fcsr: usize,
    /// Floating-point registers `f0..f31`.
    #[cfg(float_save_restore)]
    pub f: [u32; 32],
}

impl CpuContext {
    /// Creates a new, zeroed out context.
    pub const fn new() -> Self {
        unsafe { core::mem::zeroed() }
    }
}

pub(crate) fn set_idle_hook_entry(idle_context: &mut CpuContext, hook_fn: IdleFn) {
    // Point idle context PC at the assembly that calls the idle hook. We need a new stack
    // frame for the idle task on the main stack.
    idle_context.pc = hook_fn as usize;

    // The idle context has no thread-local data
    idle_context.tp = 0;
}

#[inline(always)]
pub(crate) fn read_thread_pointer() -> *mut Task {
    let tp: *mut Task;
    unsafe { core::arch::asm!("c.mv {0}, tp", out(reg) tp, options(nostack)) };
    tp
}

#[inline(always)]
pub(crate) fn write_thread_pointer(task: *mut Task) {
    unsafe { core::arch::asm!("c.mv tp, {0}", in(reg) task, options(nostack)) };
}

pub(crate) fn new_task_context(
    task: extern "C" fn(*mut c_void),
    param: *mut c_void,
    stack_top: *mut (),
) -> CpuContext {
    let stack_top = stack_top as usize;
    let stack_top = stack_top - (stack_top % 16);

    CpuContext {
        pc: super::task_wrapper as *const () as usize,
        a0: task as usize,
        a1: param as usize,
        sp: stack_top,
        ..Default::default()
    }
}

/// Select the new task
///
/// Task switching happens when exiting the interrupt handler. The handler detects that `tp` has
/// changed, and restores registers accordingly.
#[inline]
pub(crate) fn task_switch(_old_ctx: *mut CpuContext, new_ctx: *mut CpuContext) {
    unsafe {
        core::arch::asm!("mv tp, {}", in(reg) new_ctx as *const CpuContext as usize);
    }
}

pub(crate) fn setup_multitasking() {
    super::init_switch_stack();

    // The HAL runs this handler in the lowest-priority interrupt of this CPU.
    unsafe {
        set_context_switch_handler(Cpu::current(), swint_handler_trampoline);
    }
}

/// Moves `t0` to the top of the switch stack of the second CPU, on that CPU. Clobbers `a1`.
macro_rules! second_stack {
    () => {
        cfg_select! {
            multi_core => {
                "
                csrr a1, mhartid
                beqz a1, 3f
                add t0, t0, t1
            3:
                "
            }
            _ => "",
        }
    };
}

/// Direct-bound interrupt handler for the context switch.
///
/// Stores the context into the `CpuContext` behind the current thread pointer, calls the scheduler
/// on the switch stack of the CPU, and restores the context from the `CpuContext` behind the next
/// thread pointer.
///
/// The context is complete before the scheduler runs, and the CPU does not use the stack of the
/// current task after the scheduler selects the next one. Once the scheduler releases its lock, the
/// other CPU can take the current task, and run it on its stack.
///
/// The scheduler itself only changes the thread pointer. The new thread pointer is guaranteed to be non-zero.
///
/// The current task's thread pointer can be zero, if and only if the current task is the
/// idle "task", or the current task is being deleted. The assembly contains jumps to avoid
/// storing these contexts.
///
/// We must not save the state of the idle task, or we'll risk running code with an incorrectly
/// set stack pointer inherited from the last scheduled task. We must not save the state of deleted
/// tasks, or we'll write some of the registers to memory that has been freed.
///
/// The idle "task" has no `CpuContext`, so the trampoline does not save its FPU registers.
#[unsafe(link_section = ".trap.rust")]
#[unsafe(no_mangle)]
#[unsafe(naked)]
#[rustfmt::skip]
unsafe extern "C" fn swint_handler_trampoline() {
    core::arch::naked_asm! {concat!("
        .cfi_startproc
        # A trap enters here: the interrupted code continues at `mepc` (DWARF register 0x1341),
        # and the registers that the CFI does not name keep their values. For the DWARF register
        # numbers, see
        # https://github.com/riscv-non-isa/riscv-elf-psabi-doc/blob/139d8d8e1d8ee8c0c3ee150de709ceaab5c08417/riscv-dwarf.adoc.
        .cfi_signal_frame
        .cfi_return_column 0x1341
        .cfi_same_value 0x1341
        # A DWARF expression has no assembler directive.
        .set DW_CFA_def_cfa_expression, 0x0f
        .set DW_CFA_expression, 0x10
        .set DW_CFA_val_expression, 0x16
        .set DW_OP_deref, 0x06
        .set DW_OP_drop, 0x13
        .set DW_OP_plus_uconst, 0x23
        .set DW_OP_bra, 0x28
        .set DW_OP_skip, 0x2f
        .set DW_OP_breg2, 0x72 # sp + offset
        .set DW_OP_breg4, 0x74 # tp + offset
        .set DW_OP_regval_type, 0xa5 # the value of a register, here of the generic type 0

        .set DWARF_ra, 1
        .set DWARF_gp, 3
        .set DWARF_tp, 4
        .set DWARF_t0, 5
        .set DWARF_t1, 6
        .set DWARF_t2, 7
        .set DWARF_s0, 8
        .set DWARF_s1, 9
        .set DWARF_a0, 10
        .set DWARF_a1, 11
        .set DWARF_a2, 12
        .set DWARF_a3, 13
        .set DWARF_a4, 14
        .set DWARF_a5, 15
        .set DWARF_a6, 16
        .set DWARF_a7, 17
        .set DWARF_s2, 18
        .set DWARF_s3, 19
        .set DWARF_s4, 20
        .set DWARF_s5, 21
        .set DWARF_s6, 22
        .set DWARF_s7, 23
        .set DWARF_s8, 24
        .set DWARF_s9, 25
        .set DWARF_s10, 26
        .set DWARF_s11, 27
        .set DWARF_t3, 28
        .set DWARF_t4, 29
        .set DWARF_t5, 30
        .set DWARF_t6, 31
        .set DWARF_mepc, 0x1341

        # One LEB128 byte holds an unsigned value below 128, or a signed DW_OP_bregN
        # offset below 64.
        .macro cfi_check_byte value, limit
        .if (\\value) >= \\limit
        .error \"the CFI expression needs a longer encoding\"
        .endif
        .endm

        .macro cfi_reg reg
        .if DWARF_\\reg < 128
        .set cfi_reg_bytes, 1
        .cfi_escape DWARF_\\reg
        .else
        .set cfi_reg_bytes, 2
        .cfi_escape (DWARF_\\reg & 0x7f) | 0x80, DWARF_\\reg >> 7
        .endif
        .endm

        # Two-byte signed LEB128 for a DW_OP_bregN offset. One byte holds 0 to 63.
        .macro cfi_offset_leb2 offset
        .if (\\offset) < 64 || (\\offset) >= 8192
        .error \"the CFI expression needs another offset encoding\"
        .endif
        .cfi_escape ((\\offset) & 0x7f) | 0x80, (\\offset) >> 7
        .endm

        # tp != 0 ? [tp + offset] : reg.
        # A task saved reg in its CpuContext. Idle (tp == 0) did not, so reg keeps its value.
        .macro cfi_in_context_or_same reg, offset
        .cfi_escape DW_CFA_val_expression
        cfi_reg \\reg
        # Length 15 + cfi_reg_bytes: DW_OP_drop (1), DW_OP_breg4 0 (2), DW_OP_bra (3),
        # DW_OP_regval_type (2 + cfi_reg_bytes), DW_OP_skip (3), DW_OP_breg4 and the
        # offset (3), DW_OP_deref (1).
        .cfi_escape 15 + cfi_reg_bytes, DW_OP_drop, \
            DW_OP_breg4, 0, DW_OP_bra, 5 + cfi_reg_bytes, 0, DW_OP_regval_type
        cfi_reg \\reg
        .cfi_escape 0, DW_OP_skip, 4, 0, DW_OP_breg4
        cfi_offset_leb2 \\offset
        .cfi_escape DW_OP_deref
        .endm

        # After the scheduler, the CFA is the sp in the CpuContext at tp, and sp + 80 in idle.
        .macro cfi_cfa_after_scheduler
        .cfi_escape DW_CFA_def_cfa_expression, 17, \
            DW_OP_breg4, 0, DW_OP_bra, 7, 0, \
            DW_OP_breg2, 0, DW_OP_plus_uconst, 80, DW_OP_skip, 5, 0, \
            DW_OP_breg4, 0, DW_OP_plus_uconst, 30*4, DW_OP_deref
        .endm

        # Right before `mret`, the registers hold the values of the context it returns to. The
        # rules that use tp stay true: a task's tp is the address of its CpuContext.
        .macro cfi_restored
        .cfi_def_cfa sp, 0
        .cfi_same_value ra
        .cfi_same_value t0
        .cfi_same_value t1
        .cfi_same_value t2
        .cfi_same_value t3
        .cfi_same_value t4
        .cfi_same_value t5
        .cfi_same_value t6
        .cfi_same_value a0
        .cfi_same_value a1
        .cfi_same_value a2
        .cfi_same_value a3
        .cfi_same_value a4
        .cfi_same_value a5
        .cfi_same_value a6
        .cfi_same_value a7
        .endm

        # The CFA is sp in a task, and sp + 80 in idle (tp == 0), which saved registers below it.
        # `DW_OP_bra` pops tp and skips the addition when tp is not 0.
        .macro cfi_cfa_on_task_stack
        .cfi_escape DW_CFA_def_cfa_expression, 9, \
            DW_OP_breg2, 0, DW_OP_breg4, 0, DW_OP_bra, 2, 0, DW_OP_plus_uconst, 80
        .endm

        # `reg` is in the CpuContext at tp + offset. A register rule starts with the CFA on the
        # stack, which this rule does not use.
        .macro cfi_in_context reg, offset
        cfi_check_byte \\offset, 64
        .cfi_escape DW_CFA_expression, DWARF_\\reg, 3, DW_OP_drop, DW_OP_breg4, \\offset
        .endm

        # The saved register `k` (the order of the save area: ra, t0-t6, a0-a7) is at tp + 4k in a
        # task, and at sp + 4 + 4k in idle.
        .macro cfi_saved_on_task_stack reg, k
        cfi_check_byte 4 + 4 * \\k, 128
        cfi_check_byte 4 * \\k, 64
        .cfi_escape DW_CFA_expression, DWARF_\\reg, 15, DW_OP_drop, \
            DW_OP_breg4, 0, DW_OP_bra, 7, 0, \
            DW_OP_breg2, 0, DW_OP_plus_uconst, 4 + 4 * \\k, DW_OP_skip, 2, 0, \
            DW_OP_breg4, 4 * \\k
        .endm

        # On the switch stack, [sp] holds the sp before the switch and [sp + 4] the tp of the
        # interrupted context, which the scheduler can change. The CFA is [sp], and [sp] + 80 in
        # idle.
        .macro cfi_cfa_on_switch_stack
        .cfi_escape DW_CFA_def_cfa_expression, 11, \
            DW_OP_breg2, 0, DW_OP_deref, DW_OP_breg2, 4, DW_OP_deref, \
            DW_OP_bra, 2, 0, DW_OP_plus_uconst, 80
        .endm

        # The saved register `k` is at [sp + 4] + 4k in a task, and at [sp] + 4 + 4k in idle.
        .macro cfi_saved_on_switch_stack reg, k
        cfi_check_byte 4 + 4 * \\k, 128
        .cfi_escape DW_CFA_expression, DWARF_\\reg, 20, DW_OP_drop, \
            DW_OP_breg2, 4, DW_OP_deref, DW_OP_bra, 8, 0, \
            DW_OP_breg2, 0, DW_OP_deref, DW_OP_plus_uconst, 4 + 4 * \\k, DW_OP_skip, 5, 0, \
            DW_OP_breg2, 4, DW_OP_deref, DW_OP_plus_uconst, 4 * \\k
        .endm

        # On entry, `t0` is in `mscratch` (DWARF register 0x1340).
        .cfi_register t0, 0x1340
        csrr t0, mscratch
        .cfi_same_value t0

        .cfi_remember_state
        bnez tp, 1f

        # Idle has no CpuContext (tp == 0), so preserve its caller-saved
        # registers on the interrupted stack. The stack of idle is the main stack,
        # which no other CPU uses.
        addi sp, sp, -80 # RISC-V requires 16-byte alignment
        .cfi_def_cfa_offset 80
        sw ra, 1*4(sp)
        .cfi_offset ra, 4 - 80
        sw t0, 2*4(sp)
        .cfi_offset t0, 8 - 80
        sw t1, 3*4(sp)
        .cfi_offset t1, 12 - 80
        sw t2, 4*4(sp)
        .cfi_offset t2, 16 - 80
        sw t3, 5*4(sp)
        .cfi_offset t3, 20 - 80
        sw t4, 6*4(sp)
        .cfi_offset t4, 24 - 80
        sw t5, 7*4(sp)
        .cfi_offset t5, 28 - 80
        sw t6, 8*4(sp)
        .cfi_offset t6, 32 - 80
        sw a0, 9*4(sp)
        .cfi_offset a0, 36 - 80
        sw a1, 10*4(sp)
        .cfi_offset a1, 40 - 80
        sw a2, 11*4(sp)
        .cfi_offset a2, 44 - 80
        sw a3, 12*4(sp)
        .cfi_offset a3, 48 - 80
        sw a4, 13*4(sp)
        .cfi_offset a4, 52 - 80
        sw a5, 14*4(sp)
        .cfi_offset a5, 56 - 80
        sw a6, 15*4(sp)
        .cfi_offset a6, 60 - 80
        sw a7, 16*4(sp)
        .cfi_offset a7, 64 - 80

        # The scheduler checks the interrupted stack pointer.
        addi a0, sp, 80
        j 2f

1:
        .cfi_restore_state
        # A running task has a CpuContext, so save directly into it.
        sw ra, 0*4(tp)
        sw t0, 1*4(tp)
        sw t1, 2*4(tp)
        sw t2, 3*4(tp)
        sw t3, 4*4(tp)
        sw t4, 5*4(tp)
        sw t5, 6*4(tp)
        sw t6, 7*4(tp)
        sw a0, 8*4(tp)
        sw a1, 9*4(tp)
        sw a2, 10*4(tp)
        sw a3, 11*4(tp)
        sw a4, 12*4(tp)
        sw a5, 13*4(tp)
        sw a6, 14*4(tp)
        sw a7, 15*4(tp)
        cfi_in_context ra, 0*4
        cfi_in_context t0, 1*4
        cfi_in_context t1, 2*4
        cfi_in_context t2, 3*4
        cfi_in_context t3, 4*4
        cfi_in_context t4, 5*4
        cfi_in_context t5, 6*4
        cfi_in_context t6, 7*4
        cfi_in_context a0, 8*4
        cfi_in_context a1, 9*4
        cfi_in_context a2, 10*4
        cfi_in_context a3, 11*4
        cfi_in_context a4, 12*4
        cfi_in_context a5, 13*4
        cfi_in_context a6, 14*4
        cfi_in_context a7, 15*4

        # Save the rest of the context before the scheduler runs. Once the scheduler releases
        # its lock, the other CPU can restore this context.
        sw s0, 16*4(tp)
        sw s1, 17*4(tp)
        sw s2, 18*4(tp)
        sw s3, 19*4(tp)
        sw s4, 20*4(tp)
        sw s5, 21*4(tp)
        sw s6, 22*4(tp)
        sw s7, 23*4(tp)
        sw s8, 24*4(tp)
        sw s9, 25*4(tp)
        sw s10, 26*4(tp)
        sw s11, 27*4(tp)
        sw gp, 28*4(tp)
      # sw tp, 29*4(tp) # No need to save TP, it's set up when the task is created.
        sw sp, 30*4(tp)
        # mepc -> pc
        csrr t1, mepc
        sw t1, 31*4(tp)

        # Save the FPU registers before the scheduler runs. Rust code can change them.
",
        fpu_save!(),
        cfi_fpu_in_context!(),
"
        # The scheduler checks the interrupted stack pointer.
        mv a0, sp

2:
        cfi_cfa_on_task_stack
        cfi_saved_on_task_stack ra, 0
        cfi_saved_on_task_stack t0, 1
        cfi_saved_on_task_stack t1, 2
        cfi_saved_on_task_stack t2, 3
        cfi_saved_on_task_stack t3, 4
        cfi_saved_on_task_stack t4, 5
        cfi_saved_on_task_stack t5, 6
        cfi_saved_on_task_stack t6, 7
        cfi_saved_on_task_stack a0, 8
        cfi_saved_on_task_stack a1, 9
        cfi_saved_on_task_stack a2, 10
        cfi_saved_on_task_stack a3, 11
        cfi_saved_on_task_stack a4, 12
        cfi_saved_on_task_stack a5, 13
        cfi_saved_on_task_stack a6, 14
        cfi_saved_on_task_stack a7, 15
",
        cfi_fpu_task_or_idle!(),
"
        # Run the scheduler on the switch stack of this CPU. Keep the stack pointer to return
        # to if the task does not change, and the current thread pointer.
        mv t2, sp
        la t0, {switch_stacks}
        li t1, {switch_stack_size}
        add t0, t0, t1
",
        second_stack!(),
"
        # The switch-stack CFI reads [sp] and [sp + 4]. Store both words before sp changes.
        sw t2, -16 + 0*4(t0)
        sw tp, -16 + 1*4(t0)
        addi sp, t0, -16
        cfi_cfa_on_switch_stack
        .cfi_escape DW_CFA_expression, DWARF_tp, 3, DW_OP_drop, DW_OP_breg2, 4
        cfi_saved_on_switch_stack ra, 0
        cfi_saved_on_switch_stack t0, 1
        cfi_saved_on_switch_stack t1, 2
        cfi_saved_on_switch_stack t2, 3
        cfi_saved_on_switch_stack t3, 4
        cfi_saved_on_switch_stack t4, 5
        cfi_saved_on_switch_stack t5, 6
        cfi_saved_on_switch_stack t6, 7
        cfi_saved_on_switch_stack a0, 8
        cfi_saved_on_switch_stack a1, 9
        cfi_saved_on_switch_stack a2, 10
        cfi_saved_on_switch_stack a3, 11
        cfi_saved_on_switch_stack a4, 12
        cfi_saved_on_switch_stack a5, 13
        cfi_saved_on_switch_stack a6, 14
        cfi_saved_on_switch_stack a7, 15
",
        cfi_fpu_on_switch_stack!(),
"

        # Let's run the interrupt handler, which runs the scheduler. If the scheduler
        # decides we need to switch context, it will change the thread pointer to the new context.
        la t0, {scheduler_interrupt_handler}
        jalr ra, t0, 0

        # Leave the switch stack. If the task changed, the code below does not use the old
        # stack pointer.
        lw t0, 1*4(sp)
        lw sp, 0*4(sp)
        # The context at tp is the one mret returns to. When the task changes, the registers that
        # the code below loads are still in that CpuContext. The idle hook's saved tp is 0.
        cfi_cfa_after_scheduler
        cfi_in_context_or_same mepc, 31*4
        cfi_in_context_or_same tp, 29*4
        cfi_in_context_or_same gp, 28*4
        cfi_in_context_or_same s0, 16*4
        cfi_in_context_or_same s1, 17*4
        cfi_in_context_or_same s2, 18*4
        cfi_in_context_or_same s3, 19*4
        cfi_in_context_or_same s4, 20*4
        cfi_in_context_or_same s5, 21*4
        cfi_in_context_or_same s6, 22*4
        cfi_in_context_or_same s7, 23*4
        cfi_in_context_or_same s8, 24*4
        cfi_in_context_or_same s9, 25*4
        cfi_in_context_or_same s10, 26*4
        cfi_in_context_or_same s11, 27*4
        cfi_saved_on_task_stack ra, 0
        cfi_saved_on_task_stack t0, 1
        cfi_saved_on_task_stack t1, 2
        cfi_saved_on_task_stack t2, 3
        cfi_saved_on_task_stack t3, 4
        cfi_saved_on_task_stack t4, 5
        cfi_saved_on_task_stack t5, 6
        cfi_saved_on_task_stack t6, 7
        cfi_saved_on_task_stack a0, 8
        cfi_saved_on_task_stack a1, 9
        cfi_saved_on_task_stack a2, 10
        cfi_saved_on_task_stack a3, 11
        cfi_saved_on_task_stack a4, 12
        cfi_saved_on_task_stack a5, 13
        cfi_saved_on_task_stack a6, 14
        cfi_saved_on_task_stack a7, 15
",
        cfi_fpu_back_in_context!(),
"

        # If the thread pointer has not changed, just restore caller-saved registers
        beq t0, tp, 4f

        # Next, load registers from the new context
        lw s0, 16*4(tp)
        lw s1, 17*4(tp)
        lw s2, 18*4(tp)
        lw s3, 19*4(tp)
        lw s4, 20*4(tp)
        lw s5, 21*4(tp)
        lw s6, 22*4(tp)
        lw s7, 23*4(tp)
        lw s8, 24*4(tp)
        lw s9, 25*4(tp)
        lw s10, 26*4(tp)
        lw s11, 27*4(tp)
        lw gp, 28*4(tp)
        # TP will be restored last.
        lw sp, 30*4(tp)

        lw t1, 31*4(tp)
        csrw mepc, t1

4:
        # If idle remains idle, restore its caller-saved registers directly
        # from the interrupted stack. It has no CpuContext to restore from.
        .cfi_remember_state
        bnez tp, 5f

        lw ra, 1*4(sp)
        lw t1, 3*4(sp)
        lw t2, 4*4(sp)
        lw t3, 5*4(sp)
        lw t4, 6*4(sp)
        lw t5, 7*4(sp)
        lw t6, 8*4(sp)
        lw a0, 9*4(sp)
        lw a1, 10*4(sp)
        lw a2, 11*4(sp)
        lw a3, 12*4(sp)
        lw a4, 13*4(sp)
        lw a5, 14*4(sp)
        lw a6, 15*4(sp)
        lw a7, 16*4(sp)
        lw t0, 2*4(sp)
        addi sp, sp, 80
        cfi_restored
        mret

5:
        .cfi_restore_state
        # Restore the FPU registers before the integer registers. The restore changes t1.
",
        fpu_restore!(),
"
        lw ra, 0*4(tp)
        lw t0, 1*4(tp)
        lw t1, 2*4(tp)
        lw t2, 3*4(tp)
        lw t3, 4*4(tp)
        lw t4, 5*4(tp)
        lw t5, 6*4(tp)
        lw t6, 7*4(tp)
        lw a0, 8*4(tp)
        lw a1, 9*4(tp)
        lw a2, 10*4(tp)
        lw a3, 11*4(tp)
        lw a4, 12*4(tp)
        lw a5, 13*4(tp)
        lw a6, 14*4(tp)
        lw a7, 15*4(tp)

        # Restore TP last. For the idle hook, this should write 0, which prevents saving its state.
        lw tp, 29*4(tp)
        cfi_restored

        mret
        .purgem cfi_check_byte
        .purgem cfi_reg
        .purgem cfi_offset_leb2
        .purgem cfi_in_context_or_same
        .purgem cfi_cfa_after_scheduler
        .purgem cfi_restored
        .purgem cfi_cfa_on_task_stack
        .purgem cfi_in_context
        .purgem cfi_saved_on_task_stack
        .purgem cfi_cfa_on_switch_stack
        .purgem cfi_saved_on_switch_stack
        .cfi_endproc
        "),
        switch_stacks = sym super::SWITCH_STACKS,
        switch_stack_size = const super::SWITCH_STACK_SIZE,
        scheduler_interrupt_handler = sym swint_handler,
    }
}

/// Runs the scheduler. `current_sp` is the stack pointer of the interrupted context.
#[esp_hal::ram]
extern "C" fn swint_handler(current_sp: u32) {
    SCHEDULER.with(|scheduler| scheduler.switch_task(current_sp, task_switch));
    super::check_switch_stack();
}
