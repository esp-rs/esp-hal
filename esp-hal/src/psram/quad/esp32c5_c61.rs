use super::MspiTimingSpeedMode;
use crate::peripherals::CACHE;

cfg_select! {
    esp32c61 => {
        pub(super) const PSRAM_CS_IO: u8 = 14;
        pub(super) const SPI_CS1_GPIO_NUM: u8 = 14;
        pub(super) const SPICS1_OUT_IDX: u8 = 102;
        pub(super) const PSRAM_SPIWP_SD3_IO: u8 = 17;
    }
    esp32c5 => {
        pub(super) const PSRAM_CS_IO: u8 = 15;
        pub(super) const SPI_CS1_GPIO_NUM: u8 = 15;
        pub(super) const SPICS1_OUT_IDX: u8 = 101;
        pub(super) const PSRAM_SPIWP_SD3_IO: u8 = 18;
    }
}

/// Frequency of flash memory
#[derive(Copy, Clone, Debug, Default, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FlashFreq {
    /// Flash frequency 40 MHz
    FlashFreq40m = 40,
    /// Flash frequency 80 MHz
    #[default]
    FlashFreq80m = 80,
}

impl FlashFreq {
    pub(super) fn mhz(&self) -> u32 {
        match self {
            FlashFreq::FlashFreq40m => 40,
            FlashFreq::FlashFreq80m => 80,
        }
    }
}

/// Frequency of PSRAM memory
#[derive(Copy, Clone, Debug, Default, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SpiRamFreq {
    /// PSRAM frequency 40 MHz
    Freq40m = 40,
    /// PSRAM frequency 80 MHz. Default.
    #[default]
    Freq80m = 80,
}

impl SpiRamFreq {
    pub(super) fn need_timing_tuning(&self) -> bool {
        *self != SpiRamFreq::Freq40m
    }

    pub(super) fn mhz(&self) -> u32 {
        match self {
            SpiRamFreq::Freq40m => 40,
            SpiRamFreq::Freq80m => 80,
        }
    }
}

#[inline(always)]
pub(super) fn core_clock_for_mode(_speed_mode: MspiTimingSpeedMode) -> u32 {
    // in all cases (low and high speed) we use an MSPI clock of 80 MHz on this target
    80
}

pub(super) fn enable_cache_buses() {
    CACHE::regs().cache_ctrl().modify(|_, w| {
        w.cache_shut_bus0().clear_bit();
        w.cache_shut_bus1().clear_bit()
    });
}

/// The MSPI core clock in the clock tree.
pub(super) mod clock_tree {
    use procmacros::ram;

    use crate::{
        peripherals::PCR,
        soc::{
            cache::CacheGuard,
            clocks::{ClockTree, MspiFunctionClockConfig, MspiFunctionClockSclk, MspiInstance},
        },
    };

    /// Configures the MSPI core clock in the clock tree and requests it. PSRAM holds the clock for
    /// the life of the program. The request selects the PLL if the bootloader did not.
    pub(crate) fn request_core_clock() {
        ClockTree::with(|clocks| {
            let mspi = MspiInstance::Spi0;
            let config = MspiFunctionClockConfig::new(MspiFunctionClockSclk::PllF480m, 5);
            mspi.configure_function_clock(clocks, config);
            mspi.request_function_clock(clocks);
        });
    }

    pub(crate) fn set_core_clock(config: MspiFunctionClockConfig) {
        crate::needs_optimized_build("Changing the MSPI clock");
        let sel = match config.sclk() {
            MspiFunctionClockSclk::Xtal => 0,
            MspiFunctionClockSclk::RcFast => 1,
            MspiFunctionClockSclk::PllF480m => 2,
        };
        write_core_clock(sel, config.div_num() as u8);
    }

    // Flash and PSRAM run from this clock, so a change suspends the caches.
    #[ram(unstable(checked))]
    fn write_core_clock(sel: u8, div_num: u8) {
        let conf = PCR::regs().mspi_clk_conf().read();
        if conf.mspi_func_clk_sel().bits() == sel && conf.mspi_fast_div_num().bits() == div_num {
            return;
        }
        let _caches = CacheGuard::suspend();
        PCR::regs().mspi_clk_conf().modify(|_, w| unsafe {
            w.mspi_func_clk_sel().bits(sel);
            w.mspi_fast_div_num().bits(div_num)
        });
    }
}
