#[cfg(soc_clock_node_tsens_sclk_is_configurable)]
use crate::clock::ll::TsensSclkConfig;
use crate::clock::ll::{ClockTree, TsensInstance};

impl TsensInstance {
    pub(crate) fn enable_sclk_impl(self, _clocks: &mut ClockTree, _en: bool) {
        // The TSENS peripheral guard manages the clock gate.
    }

    #[cfg(soc_clock_node_tsens_sclk_is_configurable)]
    pub(crate) fn configure_sclk_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<TsensSclkConfig>,
        new_config: TsensSclkConfig,
    ) {
        let xtal = matches!(new_config, TsensSclkConfig::Xtal);
        cfg_select! {
            // See <https://github.com/espressif/esp-idf/blob/ab95e70748f2eddac6f87217b0cf62533684a6ba/components/esp_hal_ana_conv/esp32c6/include/hal/temperature_sensor_ll.h#L99-L114>.
            esp32c6 => crate::peripherals::PCR::regs()
                .tsens_clk_conf()
                .modify(|_, w| {
                    if xtal {
                        w.tsens_clk_sel().xtal()
                    } else {
                        w.tsens_clk_sel().rc_fast()
                    }
                }),
            // On PCR chips other than the C6, `tsens_clk_sel` = 0 selects XTAL. ESP-IDF writes 1
            // for XTAL on all of them.
            soc_has_pcr => crate::peripherals::PCR::regs()
                .tsens_clk_conf()
                .modify(|_, w| w.tsens_clk_sel().bit(!xtal)),
            _ => crate::peripherals::APB_SARADC::regs()
                .tsens_ctrl2()
                .modify(|_, w| {
                    if xtal {
                        w.clk_sel().xtal()
                    } else {
                        w.clk_sel().rc_fast()
                    }
                }),
        };
    }
}
