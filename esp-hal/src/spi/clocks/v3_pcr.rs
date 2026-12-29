use crate::{
    clock::ll::{ClockTree, SpiFunctionClockConfig, SpiInstance},
    peripherals::PCR,
};

impl SpiInstance {
    // SPI_FUNCTION_CLOCK

    pub(crate) fn enable_function_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        match self {
            SpiInstance::Spi2 => PCR::regs()
                .spi2_clkm_conf()
                .modify(|_, w| w.spi2_clkm_en().bit(en)),
            #[cfg(soc_has_spi3)]
            SpiInstance::Spi3 => PCR::regs()
                .spi3_clkm_conf()
                .modify(|_, w| w.spi3_clkm_en().bit(en)),
        };
    }

    pub(crate) fn configure_function_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<SpiFunctionClockConfig>,
        new_config: SpiFunctionClockConfig,
    ) {
        match self {
            SpiInstance::Spi2 => PCR::regs()
                .spi2_clkm_conf()
                .modify(|_, w| match new_config {
                    SpiFunctionClockConfig::Xtal => w.spi2_clkm_sel().xtal(),
                    #[cfg(esp32c6)]
                    SpiFunctionClockConfig::PllF80m => w.spi2_clkm_sel().pll_f80m(),
                    #[cfg(any(esp32h2, esp32h4))]
                    SpiFunctionClockConfig::PllF48m => w.spi2_clkm_sel().pll_f48m(),
                    #[cfg(any(esp32c5, esp32c61))]
                    SpiFunctionClockConfig::PllF160m => w.spi2_clkm_sel().pll_f160m(),
                    SpiFunctionClockConfig::RcFast => w.spi2_clkm_sel().rc_fast(),
                    #[cfg(esp32c5)]
                    SpiFunctionClockConfig::PllF120m => w.spi2_clkm_sel().pll_f120m(),
                }),
            #[cfg(soc_has_spi3)]
            SpiInstance::Spi3 => PCR::regs()
                .spi3_clkm_conf()
                .modify(|_, w| match new_config {
                    SpiFunctionClockConfig::Xtal => w.spi3_clkm_sel().xtal(),
                    #[cfg(esp32h4)]
                    SpiFunctionClockConfig::PllF48m => w.spi3_clkm_sel().pll_f48m(),
                    SpiFunctionClockConfig::RcFast => w.spi3_clkm_sel().rc_fast(),
                }),
        };
    }
}
