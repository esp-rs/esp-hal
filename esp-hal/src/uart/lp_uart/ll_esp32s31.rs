use super::ClockSource;
use crate::peripherals::LP_PERI;

pub(super) fn enable_and_reset() {
    let uart_ctrl = LP_PERI::regs().uart_ctrl();
    uart_ctrl.modify(|_, w| w.lp_uart_clk_en().set_bit());
    uart_ctrl.modify(|_, w| w.lp_uart_rst_en().set_bit());
    uart_ctrl.modify(|_, w| w.lp_uart_rst_en().clear_bit());
}

/// Selects the function clock, sets its pre-divider and returns the divided frequency.
pub(super) fn configure_clock(source: ClockSource, baudrate: u32) -> u32 {
    let clk = match source {
        ClockSource::RcFast => crate::soc::clocks::rc_fast_clk_frequency(),
        ClockSource::Xtal => crate::soc::clocks::xtal_clk_frequency(),
    };
    // The 12-bit baud rate divider alone cannot reach low baud rates from XTAL.
    let pre_divider = clk.div_ceil(baudrate).div_ceil(0xFFF).clamp(1, 256);
    LP_PERI::regs().uart_ctrl().modify(|_, w| {
        match source {
            ClockSource::RcFast => w.lp_uart_clk_sel().rc_fast(),
            ClockSource::Xtal => w.lp_uart_clk_sel().xtal(),
        };
        unsafe { w.lp_uart_clk_div_num().bits((pre_divider - 1) as u8) }
    });
    clk / pre_divider
}
