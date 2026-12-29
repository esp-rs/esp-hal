use super::ClockSource;
use crate::peripherals::{LP_CLKRST, LP_PERI};

pub(super) fn enable_and_reset() {
    LP_PERI::regs()
        .clk_en()
        .modify(|_, w| w.lp_uart_ck_en().set_bit());
    let reset_en = LP_PERI::regs().reset_en();
    reset_en.modify(|_, w| w.lp_uart_reset_en().set_bit());
    reset_en.modify(|_, w| w.lp_uart_reset_en().clear_bit());
}

/// Selects the function clock and returns its frequency.
pub(super) fn configure_clock(source: ClockSource, _baudrate: u32) -> u32 {
    LP_CLKRST::regs().lpperi().modify(|_, w| match source {
        ClockSource::RcFast => w.lp_uart_clk_sel().lp_fast(),
        ClockSource::Xtal => w.lp_uart_clk_sel().xtal_d2(),
    });
    match source {
        ClockSource::RcFast => crate::soc::clocks::rc_fast_clk_frequency(),
        ClockSource::Xtal => crate::soc::clocks::xtal_d2_clk_frequency(),
    }
}
