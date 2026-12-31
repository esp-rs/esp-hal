use crate::{
    peripherals::{HP_SYS, HP_SYS_CLKRST, LP_AON_CLKRST, PMU},
    system::Cpu,
};

pub(crate) unsafe fn internal_park_core(core: Cpu, park: bool) {
    // 0x86 = stalled, 0xFF = running (matches IDF cpu_utility_ll.h)
    let code: u8 = if park { 0x86 } else { 0xFF };
    PMU::regs().cpu_sw_stall().modify(|_, w| unsafe {
        match core {
            Cpu::ProCpu => w.hpcore0_sw_stall_code().bits(code),
            Cpu::AppCpu => w.hpcore1_sw_stall_code().bits(code),
        }
    });

    // On unstall, wait for the corestalled status bit to drop, matching IDF's
    // cpu_utility_ll_unstall_cpu. We do *not* wait on stall: if the target core
    // was in WFI when the stall took effect, the status bit may never assert,
    // making the check unreliable.
    if !park {
        let st = HP_SYS::regs().cpu_corestalled_st();
        match core {
            Cpu::ProCpu => while st.read().reg_core0_corestalled_st().bit_is_set() {},
            Cpu::AppCpu => while st.read().reg_core1_corestalled_st().bit_is_set() {},
        }
    }
}

pub(crate) fn is_running(core: Cpu) -> bool {
    let stall_reg = PMU::regs().cpu_sw_stall().read();
    let code = match core {
        Cpu::ProCpu => stall_reg.hpcore0_sw_stall_code().bits(),
        Cpu::AppCpu => stall_reg.hpcore1_sw_stall_code().bits(),
    };
    code != 0x86
}

pub(crate) fn reset_core(core: Cpu) {
    LP_AON_CLKRST::regs()
        .lp_aonclkrst_hpcpu_reset_ctrl0()
        .modify(|_, w| match core {
            Cpu::ProCpu => w.lp_aonclkrst_hpcore0_sw_reset().set_bit(),
            Cpu::AppCpu => w.lp_aonclkrst_hpcore1_sw_reset().set_bit(),
        });
}

/// Disables Core 1's CPU clock and hold it in global reset.
///
/// Called from `pre_init` on every boot to undo any state left by a previous
/// run that survived a software reset (HP_SYS_CLKRST registers are not
/// cleared by software-triggered resets, only by a power-on or EN-pin reset).
/// Mirrors IDF's single-core-mode disable sequence for ESP32-P4.
///
/// A caller runs before `.text` is in PSRAM, so the function is inlined.
#[inline(always)]
pub(crate) fn disable_core1() {
    HP_SYS_CLKRST::regs()
        .soc_clk_ctrl0()
        .modify(|_, w| w.core1_cpu_clk_en().clear_bit());
    HP_SYS_CLKRST::regs()
        .hp_rst_en0()
        .modify(|_, w| w.rst_en_core1_global().set_bit());
}

/// Releases core 1 from reset after a CPU-domain power-down wake.
///
/// esp-idf keys this on `core_id == 0` in both the initiator and the helper paths.
#[cfg(all(
    cpu_retention = "software",
    multi_core,
    supports_cpu_power_down,
    feature = "rt"
))]
#[crate::ram(unstable(checked))]
pub(crate) fn restart_core1_after_wake() {
    if Cpu::current() != Cpu::ProCpu {
        return;
    }
    HP_SYS_CLKRST::regs()
        .soc_clk_ctrl0()
        .modify(|_, w| w.core1_cpu_clk_en().set_bit());
    HP_SYS_CLKRST::regs()
        .hp_rst_en0()
        .modify(|_, w| w.rst_en_core1_global().clear_bit());
}

/// Starts Core 1 at `entry_point`. Core 1 stays stalled until the caller unstalls it.
pub(crate) fn start_core1(entry_point: *const u32) {
    // The stall holds Core 1 until the ROM can read the new entry point.
    unsafe { internal_park_core(Cpu::AppCpu, true) };

    // A release from global reset does not restart a core that ran before.
    if HP_SYS_CLKRST::regs()
        .hp_rst_en0()
        .read()
        .rst_en_core1_global()
        .bit_is_clear()
    {
        reset_core(Cpu::AppCpu);
    }

    // Hand the entry point to the ROM, which Core 1 polls after its reset.
    crate::rom::ets_set_appcpu_boot_addr(entry_point as u32);

    // Enable Core 1's CPU clock.
    HP_SYS_CLKRST::regs()
        .soc_clk_ctrl0()
        .modify(|_, w| w.core1_cpu_clk_en().set_bit());

    // Release Core 1 from global reset.
    HP_SYS_CLKRST::regs()
        .hp_rst_en0()
        .modify(|_, w| w.rst_en_core1_global().clear_bit());
}
