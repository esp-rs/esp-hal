use crate::{
    clock::ll::{ClockTree, SpiFunctionClockConfig, SpiFunctionClockSclk, SpiInstance},
    peripherals::HP_SYS_CLKRST,
};

/// SPI clock source.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ClockSource {
    /// The 480 MHz BBPLL, divided by `divider`.
    ///
    /// The SPI core clock is limited to 160 MHz, so `divider` must be between 3 and 256.
    Bbpll {
        /// The divider applied to the BBPLL clock.
        divider: u16,
    },
    /// The crystal oscillator.
    Xtal,
    /// The internal RC oscillator.
    RcFast,
}

impl Default for ClockSource {
    fn default() -> Self {
        Self::Bbpll { divider: 3 }
    }
}

impl From<ClockSource> for SpiFunctionClockConfig {
    fn from(source: ClockSource) -> Self {
        match source {
            ClockSource::Bbpll { divider } => {
                assert!(
                    (3..=256).contains(&divider),
                    "The BBPLL divider must be between 3 and 256"
                );
                Self::new(SpiFunctionClockSclk::Bbpll, divider as u32 - 1)
            }
            ClockSource::Xtal => Self::new(SpiFunctionClockSclk::Xtal, 0),
            ClockSource::RcFast => Self::new(SpiFunctionClockSclk::RcFast, 0),
        }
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
        let source = match new_config.sclk() {
            SpiFunctionClockSclk::Xtal => 0,
            SpiFunctionClockSclk::RcFast => 1,
            SpiFunctionClockSclk::Bbpll => 2,
        };
        let div_num = new_config.div_num() as u8;

        match self {
            SpiInstance::Spi2 => {
                HP_SYS_CLKRST::regs().gpspi2_ctrl0().modify(|_, w| unsafe {
                    w.clk_src_sel().bits(source);
                    w.hs_clk_div_num().bits(div_num)
                });
            }
            SpiInstance::Spi3 => {
                HP_SYS_CLKRST::regs().gpspi3_ctrl0().modify(|_, w| unsafe {
                    w.clk_src_sel().bits(source);
                    w.hs_clk_div_num().bits(div_num)
                });
            }
        }
    }
}
