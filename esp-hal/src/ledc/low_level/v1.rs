//! ESP32: every function picks the HS or the LS registers with `high_speed`.

use crate::{
    pac::ledc::{HSCH, HSTIMER, RegisterBlock},
    peripherals::LEDC,
    soc::clocks,
};

/// HS or LS channel registers, as the HS type. Both have the same layout,
/// except PARA_UP (LS only).
fn channel_regs(ledc: &RegisterBlock, channel: u8, high_speed: bool) -> HSCH {
    if high_speed {
        ledc.hsch(channel as usize)
    } else {
        unsafe { HSCH::from_ptr(ledc.lsch(channel as usize).as_ptr()) }
    }
}

/// HS or LS timer registers, as the HS type. Both have the same layout,
/// except PARA_UP (LS only).
fn timer_regs(ledc: &RegisterBlock, number: u8, high_speed: bool) -> HSTIMER {
    if high_speed {
        ledc.hstimer(number as usize)
    } else {
        unsafe { HSTIMER::from_ptr(ledc.lstimer(number as usize).as_ptr()) }
    }
}

/// Selects the clock of all timers. Runs once, after the peripheral reset.
pub(crate) fn select_global_clock() {
    // LS timers count SLOW_CLK, this makes it APB_CLK. HS timers always count APB_CLK.
    LEDC::regs().conf().write(|w| w.apb_clk_sel().set_bit());
}

/// Frequency in Hz of the clock from [`select_global_clock`].
pub(crate) fn source_frequency() -> u32 {
    clocks::apb_clk_frequency()
}

/// Sets the divider and the duty resolution of a timer, and starts it.
/// `use_ref_tick` selects the 1 MHz REF_TICK, for low frequencies.
pub(crate) fn configure_timer(
    ledc: &RegisterBlock,
    number: u8,
    high_speed: bool,
    divisor: u32,
    duty_res: u8,
    use_ref_tick: bool,
) {
    timer_regs(ledc, number, high_speed)
        .conf()
        .modify(|_, w| unsafe {
            // TICK_SEL: 0 = REF_TICK, 1 = APB_CLK or SLOW_CLK.
            w.tick_sel().bit(!use_ref_tick);
            w.rst().clear_bit();
            w.pause().clear_bit();
            w.div_num().bits(divisor);
            w.duty_res().bits(duty_res)
        });
    if !high_speed {
        ledc.lstimer(number as usize)
            .conf()
            .modify(|_, w| w.para_up().set_bit());
    }
}

/// Reads back the divisor, the duty resolution and whether REF_TICK is used.
pub(crate) fn timer_config(ledc: &RegisterBlock, number: u8, high_speed: bool) -> (u32, u8, bool) {
    let conf = timer_regs(ledc, number, high_speed).conf().read();
    (
        conf.div_num().bits(),
        conf.duty_res().bits(),
        !conf.tick_sel().bit(),
    )
}

/// Connects a channel to a timer and enables its output.
pub(crate) fn set_channel(ledc: &RegisterBlock, channel: u8, timer: u8, high_speed: bool) {
    let ch = channel_regs(ledc, channel, high_speed);
    // Output goes high at counter 0 and low at counter = duty.
    ch.hpoint().write(|w| unsafe { w.hpoint().bits(0x0) });
    ch.conf0()
        .modify(|_, w| unsafe { w.sig_out_en().set_bit().timer_sel().bits(timer) });
}

/// Applies the duty from [`set_duty_hw`] with a fade of 1 step that adds 0.
pub(crate) fn start_duty_without_fading(ledc: &RegisterBlock, channel: u8, high_speed: bool) {
    start_duty_fade_inner(ledc, channel, high_speed, true, 1, 1, 0);
}

/// Writes the fade settings and starts the fade.
fn start_duty_fade_inner(
    ledc: &RegisterBlock,
    channel: u8,
    high_speed: bool,
    duty_inc: bool,
    duty_steps: u16,
    cycles_per_step: u16,
    duty_per_step: u16,
) {
    // Clear the "fade ended" flag of the previous fade.
    ledc.int_clr().write(|w| {
        if high_speed {
            w.duty_chng_end_hsch(channel)
        } else {
            w.duty_chng_end_lsch(channel)
        }
        .clear_bit_by_one()
    });
    channel_regs(ledc, channel, high_speed)
        .conf1()
        .write(|w| unsafe {
            w.duty_start().set_bit();
            w.duty_inc().bit(duty_inc);
            w.duty_num().bits(duty_steps);
            w.duty_cycle().bits(cycles_per_step);
            w.duty_scale().bits(duty_per_step)
        });
}

/// Sets PARA_UP of an LS channel. HS channels need nothing.
pub(crate) fn update_channel(ledc: &RegisterBlock, channel: u8, high_speed: bool) {
    if !high_speed {
        ledc.lsch(channel as usize)
            .conf0()
            .modify(|_, w| w.para_up().set_bit());
    }
}

/// Writes the duty register. The channel reads it when the next fade starts.
pub(crate) fn set_duty_hw(ledc: &RegisterBlock, channel: u8, high_speed: bool, duty: u32) {
    channel_regs(ledc, channel, high_speed)
        .duty()
        .write(|w| unsafe { w.duty().bits(duty << 4) });
}

/// Starts a fade from `start_duty`. An LS channel also needs [`update_channel`].
#[allow(clippy::too_many_arguments)]
pub(crate) fn start_duty_fade_hw(
    ledc: &RegisterBlock,
    channel: u8,
    high_speed: bool,
    start_duty: u32,
    duty_inc: bool,
    duty_steps: u16,
    cycles_per_step: u16,
    duty_per_step: u16,
) {
    set_duty_hw(ledc, channel, high_speed, start_duty);
    start_duty_fade_inner(
        ledc,
        channel,
        high_speed,
        duty_inc,
        duty_steps,
        cycles_per_step,
        duty_per_step,
    );
}

/// Returns whether the last fade or duty change has not ended yet.
pub(crate) fn is_duty_fade_running_hw(ledc: &RegisterBlock, channel: u8, high_speed: bool) -> bool {
    let reg = ledc.int_raw().read();
    if high_speed {
        reg.duty_chng_end_hsch(channel)
    } else {
        reg.duty_chng_end_lsch(channel)
    }
    .bit_is_clear()
}
