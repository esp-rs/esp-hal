//! ESP32-S2, ESP32-S3, ESP32-C2, ESP32-C3: LS only, `_high_speed` is ignored.

use crate::{pac::ledc::RegisterBlock, peripherals::LEDC, soc::clocks};

/// Selects the clock of all timers. Runs once, after the peripheral reset.
pub(crate) fn select_global_clock() {
    // 1 = APB_CLK, or PLL_60M on the ESP32-C2.
    LEDC::regs()
        .conf()
        .write(|w| unsafe { w.apb_clk_sel().bits(1) });
}

/// Frequency in Hz of the clock from [`select_global_clock`].
pub(crate) fn source_frequency() -> u32 {
    cfg_select! {
        // The PLL_60M clock node is not requested, so this relies on the CPU running from the PLL.
        esp32c2 => clocks::pll_60m_frequency(),
        _ => clocks::apb_clk_frequency(),
    }
}

/// Sets the divider and the duty resolution of a timer, and starts it.
/// `use_ref_tick` selects the 1 MHz REF_TICK (ESP32-S2 only), for low
/// frequencies.
pub(crate) fn configure_timer(
    ledc: &RegisterBlock,
    number: u8,
    _high_speed: bool,
    divisor: u32,
    duty_res: u8,
    use_ref_tick: bool,
) {
    let timer = ledc.timer(number as usize);
    timer.conf().modify(|_, w| unsafe {
        // TICK_SEL: 1 = REF_TICK, the opposite of the ESP32.
        #[cfg(soc_has_clock_node_ref_tick)]
        w.tick_sel().bit(use_ref_tick);
        #[cfg(not(soc_has_clock_node_ref_tick))]
        let _ = use_ref_tick;
        w.rst().clear_bit();
        w.pause().clear_bit();
        w.clk_div().bits(divisor);
        w.duty_res().bits(duty_res)
    });
    timer.conf().modify(|_, w| w.para_up().set_bit());
}

/// Reads back the divisor, the duty resolution and whether REF_TICK is used.
pub(crate) fn timer_config(ledc: &RegisterBlock, number: u8, _high_speed: bool) -> (u32, u8, bool) {
    let conf = ledc.timer(number as usize).conf().read();
    let use_ref_tick = cfg_select! {
        soc_has_clock_node_ref_tick => conf.tick_sel().bit(),
        _ => false,
    };
    (conf.clk_div().bits(), conf.duty_res().bits(), use_ref_tick)
}

/// Connects a channel to a timer and enables its output.
pub(crate) fn set_channel(ledc: &RegisterBlock, channel: u8, timer: u8, _high_speed: bool) {
    let ch = ledc.ch(channel as usize);
    // Output goes high at counter 0 and low at counter = duty.
    ch.hpoint().write(|w| unsafe { w.hpoint().bits(0x0) });
    ch.conf0().modify(|_, w| {
        w.sig_out_en().set_bit();
        unsafe { w.timer_sel().bits(timer) }
    });
}

/// Applies the duty from [`set_duty_hw`] with a fade of 1 step that adds 0.
pub(crate) fn start_duty_without_fading(ledc: &RegisterBlock, channel: u8, _high_speed: bool) {
    start_duty_fade_inner(ledc, channel, true, 1, 1, 0);
}

/// Writes the fade settings and starts the fade.
fn start_duty_fade_inner(
    ledc: &RegisterBlock,
    channel: u8,
    duty_inc: bool,
    duty_steps: u16,
    cycles_per_step: u16,
    duty_per_step: u16,
) {
    // Clear the "fade ended" flag of the previous fade.
    ledc.int_clr()
        .write(|w| w.duty_chng_end_ch(channel).clear_bit_by_one());
    ledc.ch(channel as usize).conf1().write(|w| unsafe {
        w.duty_start().set_bit();
        w.duty_inc().variant(duty_inc);
        w.duty_num().bits(duty_steps);
        w.duty_cycle().bits(cycles_per_step);
        w.duty_scale().bits(duty_per_step)
    });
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
