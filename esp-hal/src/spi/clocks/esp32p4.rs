use crate::{
    clock::ll::{ClockTree, SpiFunctionClockConfig, SpiFunctionClockSclk, SpiInstance},
    peripherals::HP_SYS_CLKRST,
};

/// SPI clock source.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ClockSource {
    /// The crystal oscillator.
    Xtal,
    /// The internal RC oscillator.
    RcFast,
    /// The 480 MHz SPLL, divided by `divider`.
    ///
    /// The SPI core clock is limited to 160 MHz, so `divider` must be between 3 and 256.
    Spll {
        /// The divider applied to the SPLL clock.
        divider: u16,
    },
}

impl Default for ClockSource {
    fn default() -> Self {
        Self::Spll { divider: 3 }
    }
}

impl From<ClockSource> for SpiFunctionClockConfig {
    fn from(source: ClockSource) -> Self {
        match source {
            ClockSource::Xtal => Self::new(SpiFunctionClockSclk::Xtal, 0),
            ClockSource::RcFast => Self::new(SpiFunctionClockSclk::RcFast, 0),
            ClockSource::Spll { divider } => {
                assert!(
                    (3..=256).contains(&divider),
                    "The SPLL divider must be between 3 and 256"
                );
                Self::new(SpiFunctionClockSclk::Spll, divider as u32 - 1)
            }
        }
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
        let source = match new_config.sclk() {
            SpiFunctionClockSclk::Xtal => 0,
            SpiFunctionClockSclk::RcFast => 1,
            // SDIO_PLL0
            // APLL
            SpiFunctionClockSclk::Spll => 4,
        };
        let div_num = new_config.div_num() as u8;

        match self {
            Self::Spi2 => {
                HP_SYS_CLKRST::regs()
                    .peri_clk_ctrl116()
                    .modify(|_, w| unsafe {
                        w.gpspi2_clk_src_sel().bits(source);
                        w.gpspi2_hs_clk_div_num().bits(div_num)
                    });
            }
            Self::Spi3 => {
                let regs = HP_SYS_CLKRST::regs();
                let set_source = || {
                    regs.peri_clk_ctrl116()
                        .modify(|_, w| unsafe { w.gpspi3_clk_src_sel().bits(source) });
                };
                let set_divider = || {
                    regs.peri_clk_ctrl117()
                        .modify(|_, w| unsafe { w.gpspi3_hs_clk_div_num().bits(div_num) });
                };

                // The source and the divider are in different registers. The intermediate
                // state must not exceed the 160 MHz core clock limit, so a larger divider
                // goes out before the source, and a smaller one after it.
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
