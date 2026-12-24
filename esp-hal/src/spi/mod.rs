//! Serial Peripheral Interface (SPI)
//!
//! ## Overview
//! The Serial Peripheral Interface (SPI) is a synchronous serial interface
//! useful for communication with external peripherals.
//!
//! ## Configuration
//! This peripheral is capable of operating in either master or slave mode. For
//! more information on these modes, please refer to the documentation in their
//! respective modules.

#[cfg(any(spi_master_supports_dma, spi_slave_supports_dma))]
use crate::dma::DmaError;
use crate::{
    clock::ll::{ClockTree, SpiInstance, SpiSckConfig},
    pac::spi2::RegisterBlock,
};

#[cfg(spi_master_driver_supported)]
pub mod master;

crate::unstable_module! {
    #[cfg(spi_slave_driver_supported)]
    pub mod slave;
}

#[cfg_attr(
    any(spi_master_version = "1", spi_master_version = "2"),
    path = "clocks/v1v2.rs"
)]
#[cfg_attr(
    all(spi_master_version = "3", not(any(esp32p4, esp32s31, soc_has_pcr))),
    path = "clocks/v3.rs"
)]
#[cfg_attr(esp32p4, path = "clocks/esp32p4.rs")]
#[cfg_attr(esp32s31, path = "clocks/esp32s31.rs")]
#[cfg_attr(soc_has_pcr, path = "clocks/v3_pcr.rs")]
mod clocks;

impl SpiInstance {
    const fn regs(self) -> &'static RegisterBlock {
        match self {
            #[cfg(soc_has_spi2)]
            Self::Spi2 => crate::peripherals::SPI2::regs(),
            #[cfg(soc_has_spi3)]
            Self::Spi3 => crate::peripherals::SPI3::regs(),
        }
    }

    pub(crate) fn enable_sck_impl(self, _clocks: &mut ClockTree, _enable: bool) {
        // SCK has no independent gate.
    }

    pub(crate) fn configure_sck_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<SpiSckConfig>,
        config: SpiSckConfig,
    ) {
        let n = config.n();
        // SAFETY: SpiSckConfig bounds the divider fields for this chip.
        unsafe {
            self.regs().clock().write_with_zero(|w| {
                if n == 1 {
                    w.clk_equ_sysclk().set_bit();
                } else {
                    let count = (n - 1) as u8;
                    w.clkcnt_l().bits(count);
                    w.clkcnt_h().bits((n / 2 - 1) as u8);
                    w.clkcnt_n().bits(count);
                    w.clkdiv_pre().bits((config.pre() - 1) as _);
                }
                w
            });
        }
    }
}

/// SPI errors
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// Error occurred due to a DMA-related issue.
    #[cfg(feature = "unstable")]
    #[cfg_attr(docsrs, doc(cfg(feature = "unstable")))]
    #[allow(clippy::enum_variant_names, reason = "DMA is unstable")]
    #[cfg(any(spi_master_supports_dma, spi_slave_supports_dma))]
    DmaError(DmaError),
    /// Error indicating that the maximum DMA transfer size was exceeded.
    MaxDmaTransferSizeExceeded,
    /// Error indicating that the FIFO size was exceeded during SPI
    /// communication.
    FifoSizeExeeded,
    /// Error indicating that the operation is unsupported by the current
    /// implementation or for the given arguments.
    Unsupported,
    /// An unknown error occurred during SPI communication.
    Unknown,
}

#[doc(hidden)]
#[cfg(feature = "unstable")]
#[cfg(any(spi_master_supports_dma, spi_slave_supports_dma))]
impl From<DmaError> for Error {
    fn from(value: DmaError) -> Self {
        Error::DmaError(value)
    }
}

#[doc(hidden)]
#[cfg(not(feature = "unstable"))]
#[cfg(any(spi_master_supports_dma, spi_slave_supports_dma))]
impl From<DmaError> for Error {
    fn from(_value: DmaError) -> Self {
        Error::Unknown
    }
}

impl embedded_hal::spi::Error for Error {
    fn kind(&self) -> embedded_hal::spi::ErrorKind {
        embedded_hal::spi::ErrorKind::Other
    }
}

/// SPI communication modes, defined by clock polarity (CPOL) and clock phase
/// (CPHA).
///
/// These modes control the clock signal's idle state and when data is sampled
/// and shifted.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Mode {
    /// Mode 0 (CPOL = 0, CPHA = 0): Clock is low when idle, data is captured on
    /// the rising edge and propagated on the falling edge.
    _0,
    /// Mode 1 (CPOL = 0, CPHA = 1): Clock is low when idle, data is captured on
    /// the falling edge and propagated on the rising edge.
    _1,
    /// Mode 2 (CPOL = 1, CPHA = 0): Clock is high when idle, data is captured
    /// on the falling edge and propagated on the rising edge.
    _2,
    /// Mode 3 (CPOL = 1, CPHA = 1): Clock is high when idle, data is captured
    /// on the rising edge and propagated on the falling edge.
    _3,
}

/// SPI Bit Order
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BitOrder {
    /// Most Significant Bit (MSB) is transmitted first.
    MsbFirst,
    /// Least Significant Bit (LSB) is transmitted first.
    LsbFirst,
}
