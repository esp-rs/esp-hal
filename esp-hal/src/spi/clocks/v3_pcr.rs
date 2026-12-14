#[cfg(spi_master_has_clk_pre_div)]
use crate::clock::ll::SpiFunctionClockSclk;
use crate::{
    clock::ll::{ClockTree, SpiFunctionClockConfig, SpiInstance},
    peripherals::PCR,
};

#[cfg(spi_master_has_clk_pre_div)]
impl Default for SpiFunctionClockConfig {
    fn default() -> Self {
        cfg_select! {
            any(esp32c5, esp32c61) => {
                // PLL_F160M / 2, the fastest clock within the 80 MHz limit.
                Self::new(SpiFunctionClockSclk::PllF160m, 1)
            }
            esp32h4 => Self::new(SpiFunctionClockSclk::PllF48m, 0),
        }
    }
}

impl SpiInstance {
    // SPI_FUNCTION_CLOCK

    pub(crate) fn enable_function_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        // Gating SPI2_CLKM also stops USB Serial/JTAG on ESP32-H21.
        // TODO: this is a ROM bug, fix it in the future.
        #[cfg(all(esp32h21, keep_usb_serial_jtag_enabled))]
        if !en {
            return;
        }

        let regs = PCR::regs();
        match self {
            Self::Spi2 => regs
                .spi2_clkm_conf()
                .modify(|_, w| w.spi2_clkm_en().bit(en)),
            #[cfg(soc_has_spi3)]
            Self::Spi3 => regs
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
        let sel = cfg_select! {
            spi_master_has_clk_pre_div => match new_config.sclk() {
                SpiFunctionClockSclk::Xtal => 0,
                #[cfg(esp32h4)]
                SpiFunctionClockSclk::PllF48m => 1,
                #[cfg(any(esp32c5, esp32c61))]
                SpiFunctionClockSclk::PllF160m => 1,
                SpiFunctionClockSclk::RcFast => 2,
                #[cfg(esp32c5)]
                SpiFunctionClockSclk::PllF120m => 3,
            },
            _ => match new_config {
                SpiFunctionClockConfig::Xtal => 0,
                #[cfg(esp32c6)]
                SpiFunctionClockConfig::PllF80m => 1,
                #[cfg(any(esp32h2, esp32h21))]
                SpiFunctionClockConfig::PllF48m => 1,
                SpiFunctionClockConfig::RcFast => 2,
            },
        };
        #[cfg(spi_master_has_clk_pre_div)]
        let div_num = new_config.div_num() as u8;

        let regs = PCR::regs();
        match self {
            Self::Spi2 => regs.spi2_clkm_conf().modify(|_, w| unsafe {
                w.spi2_clkm_sel().bits(sel);
                #[cfg(spi_master_has_clk_pre_div)]
                w.spi2_clkm_div_num().bits(div_num);
                w
            }),
            #[cfg(soc_has_spi3)]
            Self::Spi3 => regs.spi3_clkm_conf().modify(|_, w| unsafe {
                w.spi3_clkm_sel().bits(sel);
                #[cfg(spi_master_has_clk_pre_div)]
                w.spi3_clkm_div_num().bits(div_num);
                w
            }),
        };
    }
}
