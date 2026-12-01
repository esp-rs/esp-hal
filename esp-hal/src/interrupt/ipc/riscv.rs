//! The IPC of a dual-core RISC-V chip.
//!
//! A CPU reaches its own CLINT through one alias, and the CLINT of the other CPU through
//! another alias. The machine software interrupt therefore carries the call in both directions.

use esp_sync::raw::{RawLock, SingleCoreInterruptLock};
use portable_atomic::Ordering;

use super::runtime::{CoreState, STATE};
use crate::{
    interrupt::{CpuInterrupt, Priority},
    peripherals::{CLINT, CLINT_OTHER_CORE},
    system::Cpu,
};

/// The CLIC line that serves the machine software interrupt.
const CLINT_INTERRUPT: CpuInterrupt = CpuInterrupt::Interrupt3;

pub(super) fn raise(core: Cpu) {
    // An unpinned task can move to the other CPU between the read of the current CPU and the
    // write to the CLINT alias.
    let token = unsafe { SingleCoreInterruptLock.enter() };
    if core == Cpu::current() {
        CLINT::regs()
    } else {
        CLINT_OTHER_CORE::regs()
    }
    .msip()
    .write(|w| w.msip().set_bit());
    unsafe { SingleCoreInterruptLock.exit(token) };
}

/// Installs the IPC interrupt handler of the PRO CPU.
///
/// [`crate::init`] calls this function.
pub(crate) fn install() {
    install_core(Cpu::ProCpu);
}

/// Installs the IPC interrupt handler of the APP CPU.
///
/// Direct binding writes CPU-local registers. The APP CPU must therefore call this function
/// itself, after it sets up vectoring.
pub(crate) fn install_app() {
    install_core(Cpu::AppCpu);
}

fn install_core(core: Cpu) {
    debug_assert_eq!(core, Cpu::current());

    let handler = match core {
        Cpu::ProCpu => ipc_handler::<0>,
        Cpu::AppCpu => ipc_handler::<1>,
    };

    // The handler clears the request through the alias of its own CLINT.
    STATE[core as usize]
        .request
        .store(CLINT::regs().msip().as_ptr(), Ordering::Relaxed);

    // The CLIC serves the machine software interrupt as interrupt 3, and applies the
    // priority of that line to it. The interrupt is core-local, so it needs no matrix
    // entry.
    crate::interrupt::bind_cpu_interrupt(CLINT_INTERRUPT, handler);
    crate::interrupt::enable_cpu_interrupt(CLINT_INTERRUPT, Priority::min());
}

/// Handles the IPC interrupt of one CPU.
///
/// The handler clears the request, runs the posted requests, then jumps to the context-switch
/// handler. It borrows `ra`, `t0`, and `t1` only. `t0` goes to `mscratch`. That CSR is free,
/// because the hardware clears `mstatus.MIE` on trap entry, and nothing here enables
/// interrupts again.
#[cfg_attr(
    not(interrupt_controller = "clic"),
    unsafe(link_section = ".trap.rust")
)]
#[cfg_attr(interrupt_controller = "clic", unsafe(link_section = ".rwtext"))]
#[unsafe(naked)]
unsafe extern "C" fn ipc_handler<const CORE: usize>() {
    core::arch::naked_asm!(
        "
        .cfi_startproc
        # A trap enters here: the interrupted code continues at `mepc` (DWARF register 0x1341),
        # and the registers that the CFI does not name keep their values.
        .cfi_signal_frame
        .cfi_return_column 0x1341
        .cfi_same_value 0x1341
        csrw mscratch, t0
        # `mscratch` is DWARF register 0x1340.
        .cfi_register t0, 0x1340
        addi sp, sp, -16
        .cfi_def_cfa_offset 16
        sw   t1, 0(sp)
        .cfi_offset t1, -16

        # Load the address of `STATE[CORE]`.
        la t1, {state} + {base}

        # Clear the request before taking the work, so that a request raised for the next
        # run survives.
        lw   t0, {request}(t1)
        sw   zero, 0(t0)

        # The posted requests return here, so they run first. A CPU rarely has one, so they
        # run out of line: a taken branch costs two cycles, and the context switch that the
        # scheduler asks for on every yield must not pay them.
        lw   t0, {head}(t1)
        bnez t0, 3f

    1:
        # A deferred context switch stays in `pending_context_switch`.
        lw   t0, {deferral}(t1)
        bnez t0, 4f

        lw   t0, {pending_context_switch}(t1)
        sw   zero, {pending_context_switch}(t1)

        lw   t1, 0(sp)
        .cfi_remember_state
        .cfi_same_value t1
        addi sp, sp, 16
        .cfi_def_cfa_offset 0

        beqz t0, 2f
        # The context switch handler restores t0 from mscratch and returns with mret.
        jr   t0
    2:
        csrr t0, mscratch
        .cfi_same_value t0
        mret

    3:
        .cfi_restore_state
        # `drain_handler` takes the state from `t1`, and may clobber `ra`, `t0` and `t1`.
        sw   ra, 4(sp)
        .cfi_offset ra, -12
        la   t0, {drain_handler}
        jalr ra, 0(t0)
        lw   ra, 4(sp)
        .cfi_same_value ra
        la   t1, {state} + {base}
        j    1b

    4:
        lw   t1, 0(sp)
        .cfi_same_value t1
        addi sp, sp, 16
        .cfi_def_cfa_offset 0
        j    2b
        .cfi_endproc
        ",
        state = sym STATE,
        base = const CORE * size_of::<CoreState>(),
        head = const core::mem::offset_of!(CoreState, lists.head),
        deferral = const core::mem::offset_of!(CoreState, deferral),
        pending_context_switch = const core::mem::offset_of!(CoreState, pending_context_switch),
        request = const core::mem::offset_of!(CoreState, request),
        drain_handler = sym drain_handler,
    )
}

// The posted requests run Rust code, so `drain_handler` treats the FPU as `esp-riscv-rt` treats it
// around `handle_interrupts`. With `float-save-restore`, it saves `fcsr` and the caller-saved FPU
// registers. Without it, it turns the FPU off, so that an FPU instruction in a request traps. The
// hardware does not change `mstatus.FS` on a trap or on `mret`.

#[cfg(float_save_restore)]
macro_rules! drain_fpu_enter {
    () => {
        "
        frcsr t0
        sw   t0, 56(sp)
        # `fcsr` is CSR 0x003, DWARF register 0x1003.
        .cfi_offset 0x1003, 56 - {frame}
        fsw  ft0, 60(sp)
        .cfi_offset ft0, 60 - {frame}
        fsw  ft1, 64(sp)
        .cfi_offset ft1, 64 - {frame}
        fsw  ft2, 68(sp)
        .cfi_offset ft2, 68 - {frame}
        fsw  ft3, 72(sp)
        .cfi_offset ft3, 72 - {frame}
        fsw  ft4, 76(sp)
        .cfi_offset ft4, 76 - {frame}
        fsw  ft5, 80(sp)
        .cfi_offset ft5, 80 - {frame}
        fsw  ft6, 84(sp)
        .cfi_offset ft6, 84 - {frame}
        fsw  ft7, 88(sp)
        .cfi_offset ft7, 88 - {frame}
        fsw  ft8, 92(sp)
        .cfi_offset ft8, 92 - {frame}
        fsw  ft9, 96(sp)
        .cfi_offset ft9, 96 - {frame}
        fsw  ft10, 100(sp)
        .cfi_offset ft10, 100 - {frame}
        fsw  ft11, 104(sp)
        .cfi_offset ft11, 104 - {frame}
        fsw  fa0, 108(sp)
        .cfi_offset fa0, 108 - {frame}
        fsw  fa1, 112(sp)
        .cfi_offset fa1, 112 - {frame}
        fsw  fa2, 116(sp)
        .cfi_offset fa2, 116 - {frame}
        fsw  fa3, 120(sp)
        .cfi_offset fa3, 120 - {frame}
        fsw  fa4, 124(sp)
        .cfi_offset fa4, 124 - {frame}
        fsw  fa5, 128(sp)
        .cfi_offset fa5, 128 - {frame}
        fsw  fa6, 132(sp)
        .cfi_offset fa6, 132 - {frame}
        fsw  fa7, 136(sp)
        .cfi_offset fa7, 136 - {frame}
        "
    };
}

#[cfg(float_save_restore)]
macro_rules! drain_fpu_exit {
    () => {
        "
        flw  ft0, 60(sp)
        flw  ft1, 64(sp)
        flw  ft2, 68(sp)
        flw  ft3, 72(sp)
        flw  ft4, 76(sp)
        flw  ft5, 80(sp)
        flw  ft6, 84(sp)
        flw  ft7, 88(sp)
        flw  ft8, 92(sp)
        flw  ft9, 96(sp)
        flw  ft10, 100(sp)
        flw  ft11, 104(sp)
        flw  fa0, 108(sp)
        flw  fa1, 112(sp)
        flw  fa2, 116(sp)
        flw  fa3, 120(sp)
        flw  fa4, 124(sp)
        flw  fa5, 128(sp)
        flw  fa6, 132(sp)
        flw  fa7, 136(sp)
        lw   t0, 56(sp)
        fscsr t0
        "
    };
}

#[cfg(fpu_disabled_in_interrupts)]
macro_rules! drain_fpu_enter {
    () => {
        "
        li   t0, 0x6000
        csrrc t0, mstatus, t0
        sw   t0, 56(sp)
        "
    };
}

#[cfg(fpu_disabled_in_interrupts)]
macro_rules! drain_fpu_exit {
    () => {
        "
        li   t1, 0x6000
        csrc mstatus, t1
        lw   t0, 56(sp)
        and  t0, t0, t1
        csrs mstatus, t0
        "
    };
}

#[cfg(not(any(float_save_restore, fpu_disabled_in_interrupts)))]
macro_rules! drain_fpu_enter {
    () => {
        ""
    };
}

#[cfg(not(any(float_save_restore, fpu_disabled_in_interrupts)))]
macro_rules! drain_fpu_exit {
    () => {
        ""
    };
}

/// The stack frame of [`drain_handler`], 16-byte aligned.
const DRAIN_FRAME_SIZE: usize = if cfg!(float_save_restore) { 144 } else { 64 };

/// Runs the posted requests of one CPU, then returns to [`ipc_handler`].
///
/// `t1` holds the address of the `CoreState` of the CPU. This function saves the registers
/// that the RISC-V calling convention lets the callee clobber, except `ra`, `t0`, and `t1`,
/// which [`ipc_handler`] saves. It leaves `mscratch` alone, because the context-switch handler
/// that runs next reads the interrupted `t0` from it.
#[cfg_attr(
    not(interrupt_controller = "clic"),
    unsafe(link_section = ".trap.rust")
)]
#[cfg_attr(interrupt_controller = "clic", unsafe(link_section = ".rwtext"))]
#[unsafe(naked)]
unsafe extern "C" fn drain_handler() {
    core::arch::naked_asm!(
        "
        .cfi_startproc
        addi sp, sp, -{frame}
        .cfi_def_cfa_offset {frame}
        sw   ra, 0(sp)
        .cfi_offset ra, -{frame}
        sw   t2, 4(sp)
        .cfi_offset t2, 4 - {frame}
        sw   t3, 8(sp)
        .cfi_offset t3, 8 - {frame}
        sw   t4, 12(sp)
        .cfi_offset t4, 12 - {frame}
        sw   t5, 16(sp)
        .cfi_offset t5, 16 - {frame}
        sw   t6, 20(sp)
        .cfi_offset t6, 20 - {frame}
        sw   a0, 24(sp)
        .cfi_offset a0, 24 - {frame}
        sw   a1, 28(sp)
        .cfi_offset a1, 28 - {frame}
        sw   a2, 32(sp)
        .cfi_offset a2, 32 - {frame}
        sw   a3, 36(sp)
        .cfi_offset a3, 36 - {frame}
        sw   a4, 40(sp)
        .cfi_offset a4, 40 - {frame}
        sw   a5, 44(sp)
        .cfi_offset a5, 44 - {frame}
        sw   a6, 48(sp)
        .cfi_offset a6, 48 - {frame}
        sw   a7, 52(sp)
        .cfi_offset a7, 52 - {frame}
        ",
        drain_fpu_enter!(),
        "
        mv   a0, t1
        la   t0, {drain}
        jalr ra, 0(t0)
        ",
        drain_fpu_exit!(),
        "
        lw   ra, 0(sp)
        lw   t2, 4(sp)
        lw   t3, 8(sp)
        lw   t4, 12(sp)
        lw   t5, 16(sp)
        lw   t6, 20(sp)
        lw   a0, 24(sp)
        lw   a1, 28(sp)
        lw   a2, 32(sp)
        lw   a3, 36(sp)
        lw   a4, 40(sp)
        lw   a5, 44(sp)
        lw   a6, 48(sp)
        lw   a7, 52(sp)
        .cfi_restore ra
        addi sp, sp, {frame}
        .cfi_def_cfa_offset 0
        ret
        .cfi_endproc
        ",
        drain = sym drain_current_core,
        frame = const DRAIN_FRAME_SIZE,
    )
}

/// Runs the queued requests of the current CPU.
///
/// `func` of a request runs with `mstatus.MIE` clear, and the interrupted `t0` in `mscratch`.
#[cfg_attr(
    not(interrupt_controller = "clic"),
    unsafe(link_section = ".trap.rust")
)]
#[cfg_attr(interrupt_controller = "clic", unsafe(link_section = ".rwtext"))]
extern "C" fn drain_current_core(state: &CoreState) {
    unsafe { super::queue::drain(&state.lists, crate::system::raw_core() as u32) };
}
