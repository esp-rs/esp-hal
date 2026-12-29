use crate::{
    clock::ll::{ClockTree, SpiFunctionClockConfig, SpiFunctionClockSclk, SpiInstance},
    peripherals::HP_SYS_CLKRST,
};

impl Default for SpiFunctionClockConfig {
    fn default() -> Self {
        // BBPLL / 6, the fastest clock within the 80 MHz limit.
        Self::new(SpiFunctionClockSclk::Bbpll, 5)
    }
}

impl SpiInstance {
    // SPI_FUNCTION_CLOCK

    pub(crate) fn enable_function_clock_impl(self, _clocks: &mut ClockTree, _enable: bool) {
        // SPI clock gates are managed by the peripheral clock infrastructure in system.rs
    }

    pub(crate) fn configure_function_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<SpiFunctionClockConfig>,
        new_config: SpiFunctionClockConfig,
    ) {
        let div_num = new_config.div_num() as u8;

        match self {
            SpiInstance::Spi2 => {
                HP_SYS_CLKRST::regs().gpspi2_ctrl0().modify(|_, w| {
                    match new_config.sclk() {
                        SpiFunctionClockSclk::Xtal => w.clk_src_sel().xtal(),
                        SpiFunctionClockSclk::RcFast => w.clk_src_sel().rc_fast(),
                        SpiFunctionClockSclk::Bbpll => w.clk_src_sel().bbpll(),
                    };
                    unsafe {
                        w.hs_clk_div_num().bits(div_num);
                        w.mst_clk_div_num().bits(0)
                    }
                });
            }
            SpiInstance::Spi3 => {
                HP_SYS_CLKRST::regs().gpspi3_ctrl0().modify(|_, w| {
                    match new_config.sclk() {
                        SpiFunctionClockSclk::Xtal => w.clk_src_sel().xtal(),
                        SpiFunctionClockSclk::RcFast => w.clk_src_sel().rc_fast(),
                        SpiFunctionClockSclk::Bbpll => w.clk_src_sel().bbpll(),
                    };
                    unsafe {
                        w.hs_clk_div_num().bits(div_num);
                        w.mst_clk_div_num().bits(0)
                    }
                });
            }
        }
    }
}
