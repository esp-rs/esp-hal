use crate::clock::ll::{ClockTree, SpiFunctionClockConfig, SpiInstance};

impl SpiInstance {
    // SPI_FUNCTION_CLOCK

    pub(crate) fn enable_function_clock_impl(self, _clocks: &mut ClockTree, _en: bool) {}

    pub(crate) fn configure_function_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<SpiFunctionClockConfig>,
        new_config: SpiFunctionClockConfig,
    ) {
        let regs = match self {
            #[cfg(soc_has_spi2)]
            SpiInstance::Spi2 => crate::peripherals::SPI2::regs(),
            #[cfg(soc_has_spi3)]
            SpiInstance::Spi3 => crate::peripherals::SPI3::regs(),
        };
        regs.clk_gate().modify(|_, w| match new_config {
            SpiFunctionClockConfig::Xtal => w.mst_clk_sel().xtal(),
            #[cfg(esp32c2)]
            SpiFunctionClockConfig::Pll40m => w.mst_clk_sel().pll_f40m(),
            #[cfg(esp32c3)]
            SpiFunctionClockConfig::Pll80m => w.mst_clk_sel().pll_f80m(),
            #[cfg(esp32s3)]
            SpiFunctionClockConfig::Apb => w.mst_clk_sel().apb(),
        });
    }
}
