use crate::{
    clock::ll::{ClockTree, SpiFunctionClockConfig, SpiFunctionClockSclk, SpiInstance},
    peripherals::HP_SYS_CLKRST,
};

impl Default for SpiFunctionClockConfig {
    fn default() -> Self {
        // SPLL / 6, the fastest clock within the 80 MHz limit.
        Self::new(SpiFunctionClockSclk::Spll, 5)
    }
}

impl SpiInstance {
    // SPI_FUNCTION_CLOCK

    pub(crate) fn enable_function_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        match self {
            Self::Spi2 => {
                HP_SYS_CLKRST::regs().peri_clk_ctrl116().modify(|_, w| {
                    w.gpspi2_hs_clk_en().bit(en);
                    w.gpspi2_mst_clk_en().bit(en)
                });
            }
            Self::Spi3 => {
                HP_SYS_CLKRST::regs()
                    .peri_clk_ctrl116()
                    .modify(|_, w| w.gpspi3_hs_clk_en().bit(en));
                HP_SYS_CLKRST::regs()
                    .peri_clk_ctrl117()
                    .modify(|_, w| w.gpspi3_mst_clk_en().bit(en));
            }
        }
    }

    pub(crate) fn configure_function_clock_impl(
        self,
        _clocks: &mut ClockTree,
        old_config: Option<SpiFunctionClockConfig>,
        new_config: SpiFunctionClockConfig,
    ) {
        let div_num = new_config.div_num() as u8;

        match self {
            Self::Spi2 => {
                HP_SYS_CLKRST::regs().peri_clk_ctrl116().modify(|_, w| {
                    match new_config.sclk() {
                        SpiFunctionClockSclk::Xtal => w.gpspi2_clk_src_sel().xtal(),
                        SpiFunctionClockSclk::RcFast => w.gpspi2_clk_src_sel().rc_fast(),
                        SpiFunctionClockSclk::Spll => w.gpspi2_clk_src_sel().spll(),
                    };
                    unsafe {
                        w.gpspi2_hs_clk_div_num().bits(div_num);
                        w.gpspi2_mst_clk_div_num().bits(0)
                    }
                });
            }
            Self::Spi3 => {
                let regs = HP_SYS_CLKRST::regs();
                let set_source = || {
                    regs.peri_clk_ctrl116()
                        .modify(|_, w| match new_config.sclk() {
                            SpiFunctionClockSclk::Xtal => w.gpspi3_clk_src_sel().xtal(),
                            SpiFunctionClockSclk::RcFast => w.gpspi3_clk_src_sel().rc_fast(),
                            SpiFunctionClockSclk::Spll => w.gpspi3_clk_src_sel().spll(),
                        });
                };
                let set_divider = || {
                    regs.peri_clk_ctrl117().modify(|_, w| unsafe {
                        w.gpspi3_hs_clk_div_num().bits(div_num);
                        w.gpspi3_mst_clk_div_num().bits(0)
                    });
                };

                // The source and the divider are in different registers. The intermediate
                // state must not exceed the 80 MHz clock limit, so a larger divider goes out
                // before the source, and a smaller one after it.
                let old_div_num = old_config.map_or(0, |config| config.div_num() as u8);
                if div_num >= old_div_num {
                    set_divider();
                    set_source();
                } else {
                    set_source();
                    set_divider();
                }
            }
        }
    }
}
