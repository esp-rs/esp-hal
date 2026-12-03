use super::MspiTimingSpeedMode;
use crate::peripherals::CACHE;

pub(super) const PSRAM_CS_IO: u8 = 6;
pub(super) const SPI_CS1_GPIO_NUM: u8 = 6;
pub(super) const SPICS1_OUT_IDX: u8 = 102;
pub(super) const PSRAM_SPIWP_SD3_IO: u8 = 9;

/// Frequency of flash memory
#[derive(Copy, Clone, Debug, Default, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FlashFreq {
    /// Flash frequency 32 MHz
    FlashFreq32m = 32,
    /// Flash frequency 64 MHz
    #[default]
    FlashFreq64m = 64,
}

impl FlashFreq {
    pub(super) fn mhz(&self) -> u32 {
        match self {
            FlashFreq::FlashFreq32m => 32,
            FlashFreq::FlashFreq64m => 64,
        }
    }
}

/// Frequency of PSRAM memory
#[derive(Copy, Clone, Debug, Default, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SpiRamFreq {
    /// PSRAM frequency 32 MHz
    Freq32m = 32,
    /// PSRAM frequency 64 MHz. Default.
    #[default]
    Freq64m = 64,
}

impl SpiRamFreq {
    pub(super) fn mhz(&self) -> u32 {
        match self {
            SpiRamFreq::Freq32m => 32,
            SpiRamFreq::Freq64m => 64,
        }
    }
}

// The bootloader sets XTAL_X2_CLK as the MSPI core clock. Flash also uses this clock.
pub(super) fn core_clock_for_mode(_speed_mode: MspiTimingSpeedMode) -> u32 {
    64
}

pub(super) fn enable_cache_buses() {
    // Each core has its own instruction and data bus.
    CACHE::regs().l1_icache_ctrl().modify(|_, w| {
        w.l1_icache_shut_ibus0().clear_bit();
        w.l1_icache_shut_ibus1().clear_bit()
    });
    CACHE::regs().l1_dcache_ctrl().modify(|_, w| {
        w.l1_dcache_shut_dbus0().clear_bit();
        w.l1_dcache_shut_dbus1().clear_bit()
    });
}
