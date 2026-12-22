//! ESP32-C5, ESP32-C6, ESP32-H2: LS only, `_high_speed` is ignored. The fade
//! settings live in gamma RAM, a list of fades. The driver uses only entry 0.
//!
//! The ESP32-C6 and the ESP32-H2 write gamma RAM through registers. On the
//! ESP32-C5 it is memory-mapped, and its power is off after a reset.

use crate::{pac::ledc::RegisterBlock, peripherals::PCR, soc::clocks};

/// Enables the LEDC clock and selects the clock of all timers. Runs once,
/// after the peripheral reset.
pub(crate) fn select_global_clock() {
    #[cfg(esp32c5)]
    PCR::regs().ledc_pd_ctrl().modify(|_, w| {
        w.ledc_mem_force_pu().set_bit();
        w.ledc_mem_force_pd().clear_bit()
    });

    PCR::regs().ledc_sclk_conf().write(|w| unsafe {
        w.ledc_sclk_en().set_bit();
        cfg_select! {
            // 1 = PLL_F80M_CLK
            esp32c6 => w.ledc_sclk_sel().bits(1),
            // 0 = XTAL_CLK
            any(esp32c5, esp32h2) => w.ledc_sclk_sel().bits(0),
        }
    });
}

/// Frequency in Hz of the clock from [`select_global_clock`].
pub(crate) fn source_frequency() -> u32 {
    cfg_select! {
        // The PLL_F80M clock node is not requested, so this relies on the PLL being kept running
        // by something else, e.g. the CPU clock.
        esp32c6 => clocks::pll_f80m_frequency(),
        any(esp32c5, esp32h2) => clocks::xtal_clk_frequency(),
    }
}

/// Sets the divider and the duty resolution of a timer, and starts it. There
/// is no REF_TICK, so `_use_ref_tick` is always false.
pub(crate) fn configure_timer(
    ledc: &RegisterBlock,
    number: u8,
    _high_speed: bool,
    divisor: u32,
    duty_res: u8,
    _use_ref_tick: bool,
) {
    let timer = ledc.timer(number as usize);
    timer.conf().modify(|_, w| unsafe {
        w.rst().clear_bit();
        w.pause().clear_bit();
        w.clk_div().bits(divisor);
        w.duty_res().bits(duty_res)
    });
    timer.conf().modify(|_, w| w.para_up().set_bit());
}

/// Reads back the divisor and the duty resolution. REF_TICK is never used.
pub(crate) fn timer_config(ledc: &RegisterBlock, number: u8, _high_speed: bool) -> (u32, u8, bool) {
    let conf = ledc.timer(number as usize).conf().read();
    (conf.clk_div().bits(), conf.duty_res().bits(), false)
}

/// Connects a channel to a timer and enables its output.
pub(crate) fn set_channel(ledc: &RegisterBlock, channel: u8, timer: u8, _high_speed: bool) {
    let cnum = channel as usize;
    let ch = ledc.ch(cnum);
    // Output goes high at counter 0 and low at counter = duty.
    ch.hpoint().write(|w| unsafe { w.hpoint().bits(0x0) });
    ch.conf0().modify(|_, w| {
        w.sig_out_en().set_bit();
        unsafe { w.timer_sel().bits(timer) }
    });
    // this is needed to make low duty-resolutions / high frequencies work
    #[cfg(not(esp32c5))]
    ledc.ch_gamma_wr_addr(cnum).write(|w| unsafe { w.bits(0) });
}

/// Applies the duty from [`set_duty_hw`] with a fade of 1 step that adds 0.
pub(crate) fn start_duty_without_fading(ledc: &RegisterBlock, channel: u8, _high_speed: bool) {
    start_duty_fade_inner(ledc, channel, true, 1, 1, 0);
}

/// Writes the fade settings into gamma entry 0 and starts the fade.
fn start_duty_fade_inner(
    ledc: &RegisterBlock,
    channel: u8,
    duty_inc: bool,
    duty_steps: u16,
    cycles_per_step: u16,
    duty_per_step: u16,
) {
    let cnum = channel as usize;
    // Clear the "fade ended" flag of the previous fade.
    ledc.int_clr()
        .write(|w| w.duty_chng_end_ch(channel).clear_bit_by_one());
    ledc.ch(cnum).conf1().write(|w| w.duty_start().set_bit());
    write_gamma_entry_0(
        ledc,
        cnum,
        duty_inc,
        duty_steps,
        cycles_per_step,
        duty_per_step,
    );
    // Run only entry 0.
    ledc.ch_gamma_conf(cnum)
        .write(|w| unsafe { w.ch_gamma_entry_num().bits(0x1) });
}

/// Writes one fade into entry 0 of the gamma RAM of a channel.
#[cfg(not(esp32c5))]
fn write_gamma_entry_0(
    ledc: &RegisterBlock,
    cnum: usize,
    duty_inc: bool,
    duty_steps: u16,
    cycles_per_step: u16,
    duty_per_step: u16,
) {
    // GAMMA_WR is a buffer. Writing GAMMA_WR_ADDR copies it into that gamma
    // RAM entry.
    ledc.ch_gamma_wr(cnum).write(|w| unsafe {
        w.ch_gamma_duty_inc()
            .variant(duty_inc)
            .ch_gamma_duty_num()
            .bits(duty_steps)
            .ch_gamma_duty_cycle()
            .bits(cycles_per_step)
            .ch_gamma_scale()
            .bits(duty_per_step)
    });
    ledc.ch_gamma_wr_addr(cnum)
        .write(|w| unsafe { w.ch_gamma_wr_addr().bits(0) });
}

/// Writes one fade into entry 0 of the gamma RAM of a channel.
#[cfg(esp32c5)]
fn write_gamma_entry_0(
    ledc: &RegisterBlock,
    cnum: usize,
    duty_inc: bool,
    duty_steps: u16,
    cycles_per_step: u16,
    duty_per_step: u16,
) {
    // The PAC does not have the gamma RAM: 16 entries of 32 bits per channel.
    const GAMMA_RAM_OFFSET: usize = 0x400;
    const ENTRIES_PER_CHANNEL: usize = 16;
    const FIELD_MASK: u32 = 0x3FF;

    let entry = duty_inc as u32
        | (cycles_per_step as u32 & FIELD_MASK) << 1
        | (duty_per_step as u32 & FIELD_MASK) << 11
        | (duty_steps as u32 & FIELD_MASK) << 21;

    // SAFETY: `cnum` is a valid channel, so the address is in the gamma RAM.
    unsafe {
        ledc.as_ptr()
            .cast::<u32>()
            .byte_add(GAMMA_RAM_OFFSET)
            .add(cnum * ENTRIES_PER_CHANNEL)
            .write_volatile(entry);
    }
}

/// Sets PARA_UP of the channel.
pub(crate) fn update_channel(ledc: &RegisterBlock, channel: u8, _high_speed: bool) {
    ledc.ch(channel as usize)
        .conf0()
        .modify(|_, w| w.para_up().set_bit());
}

/// Writes the duty register. The channel reads it when the next fade starts.
pub(crate) fn set_duty_hw(ledc: &RegisterBlock, channel: u8, _high_speed: bool, duty: u32) {
    ledc.ch(channel as usize)
        .duty()
        .write(|w| unsafe { w.duty().bits(duty << 4) });
}

/// Starts a fade from `start_duty`. It also needs [`update_channel`].
#[allow(clippy::too_many_arguments)]
pub(crate) fn start_duty_fade_hw(
    ledc: &RegisterBlock,
    channel: u8,
    _high_speed: bool,
    start_duty: u32,
    duty_inc: bool,
    duty_steps: u16,
    cycles_per_step: u16,
    duty_per_step: u16,
) {
    set_duty_hw(ledc, channel, false, start_duty);
    start_duty_fade_inner(
        ledc,
        channel,
        duty_inc,
        duty_steps,
        cycles_per_step,
        duty_per_step,
    );
}

/// Returns whether the last fade or duty change has not ended yet.
pub(crate) fn is_duty_fade_running_hw(
    ledc: &RegisterBlock,
    channel: u8,
    _high_speed: bool,
) -> bool {
    ledc.int_raw()
        .read()
        .duty_chng_end_ch(channel)
        .bit_is_clear()
}
