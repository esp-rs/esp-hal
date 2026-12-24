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
        self.regs().clk_gate().modify(|_, w| {
            w.mst_clk_sel()
                .bit(new_config != SpiFunctionClockConfig::Xtal)
        });
    }
}
