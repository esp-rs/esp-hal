#![cfg_attr(docsrs, procmacros::doc_replace(
    "sda" => {
        cfg(lp_i2c_master_version = "rtc_i2c") => gpio_for_signal!(SAR_I2C_SDA_0),
        _ => gpio_for_signal!(LP_I2C_SDA, "GPIO6")
    },
    "scl" => {
        cfg(lp_i2c_master_version = "rtc_i2c") => gpio_for_signal!(SAR_I2C_SCL_1),
        _ => gpio_for_signal!(LP_I2C_SCL, "GPIO7")
    }
))]
//! # Low-power I2C driver
//!
//! ## Overview
//!
//! This is the host driver for the LP_I2C peripheral, which is primarily meant to be driven by
//! the ULP.
//!
//! The driver always sends a slave sub-register address along with the device address. This makes
//! it incompatible with I2C devices or sensors that do not expose sub-registers, and it also means
//! an `embedded_hal::i2c::I2c` implementation cannot be provided.
//!
//! ## Configuration
//!
//! The driver can be configured using the [`Config`] struct. To create a
//! configuration, you can use the [`Config::default()`] method, and then modify
//! the individual settings as needed, by calling `with_*` methods on the
//! [`Config`] struct.
//!
//! ```rust, no_run
//! # {before_snippet}
//! use esp_hal::i2c::lp_i2c::Config;
//!
//! let config = Config::default();
//! # {after_snippet}
//! ```
//!
//! You will then need to pass the configuration to [`LpI2c::new`], and you can
//! also change the configuration later by calling [`LpI2c::apply_config`].
//!
//! You will also need to specify the SDA and SCL pins when you create the
//! driver instance.
//!
//! ```rust, no_run
//! # {before_snippet}
//! use esp_hal::i2c::lp_i2c::{Config, LpI2c};
//! #
//! # let config = Config::default();
//! #
//! let mut i2c = LpI2c::new(
//!     peripherals.LP_I2C0,
//!     config,
//!     peripherals.__sda__,
//!     peripherals.__scl__,
//! )?;
//!
//! // You can change the configuration later:
//! i2c.apply_config(&Config::default())?;
//! # {after_snippet}
//! ```
//!
//! ## Usage
//!
//! ```rust, no_run
//! # {before_snippet}
//! # use esp_hal::i2c::lp_i2c::{Config, LpI2c};
//! # let mut i2c = LpI2c::new(
//! #     peripherals.LP_I2C0,
//! #     Config::default(),
//! #     peripherals.__sda__,
//! #     peripherals.__scl__,
//! # )?;
//! // The device address does not contain the `R/W` bit!
//! const DEVICE_ADDR: u8 = 0x77;
//! const DEVICE_REG: u8 = 0x01;
//! let write_buffer = [0xAA];
//! let mut read_buffer = [0u8; 22];
//!
//! i2c.write(DEVICE_ADDR, DEVICE_REG, &write_buffer)?;
//! i2c.read(DEVICE_ADDR, DEVICE_REG, &mut read_buffer)?;
//! # {after_snippet}
//! ```

use crate::{
    gpio::{InputPin, LpPin, OutputPin},
    peripherals::LP_I2C0,
};

#[cfg_attr(lp_i2c_master_version = "lp_i2c", path = "lp_i2c.rs")]
#[cfg_attr(lp_i2c_master_version = "rtc_i2c", path = "rtc_i2c.rs")]
mod driver;
pub use driver::*;

/// Trait representing the LP_I2C SDA pin.
pub trait Sda: LpPin + OutputPin + InputPin {
    #[doc(hidden)]
    fn connect_sda(&self, _: crate::private::Internal);
}

/// Trait representing the LP_I2C SCL pin.
pub trait Scl: LpPin + OutputPin + InputPin {
    #[doc(hidden)]
    fn connect_scl(&self, _: crate::private::Internal);
}

// Chips with an LP GPIO matrix can route the LP I2C signals to any LP pin.
// Chips without one only expose them on the pads whose LP IO MUX has an LP I2C function. This
// is implemented per-driver.
#[cfg(lp_io_has_gpio_matrix)]
for_each_lp_function! {
    (($_signal:ident, LP_GPIOn, $_pin:literal), $gpio:ident, $_af:ident, $_lp_in:tt $_lp_out:tt) => {
        impl Sda for crate::peripherals::$gpio<'_> {
            fn connect_sda(&self, _: crate::private::Internal) {
                crate::gpio::lp_io::connect_open_drain_signals(
                    self,
                    crate::gpio::lp_io::LpInputSignal::LP_I2C_SDA,
                    crate::gpio::lp_io::LpOutputSignal::LP_I2C_SDA,
                );
            }
        }

        impl Scl for crate::peripherals::$gpio<'_> {
            fn connect_scl(&self, _: crate::private::Internal) {
                crate::gpio::lp_io::connect_open_drain_signals(
                    self,
                    crate::gpio::lp_io::LpInputSignal::LP_I2C_SCL,
                    crate::gpio::lp_io::LpOutputSignal::LP_I2C_SCL,
                );
            }
        }
    };
}

/// I2C-specific transmission errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// The device address exceeds the 7-bit address range.
    AddressInvalid,
    /// The transmission size exceeded the limit.
    TransactionSizeLimitExceeded,
    /// The acknowledgment check failed.
    AckCheckFailed,
    /// A timeout occurred while waiting for the transfer.
    TimeOut,
    /// The arbitration for the bus was lost.
    ArbitrationLost,
    /// The transfer ended before all bytes were transferred.
    #[cfg(lp_i2c_master_version = "rtc_i2c")]
    ExecutionIncomplete,
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::AddressInvalid => "The device address exceeds the 7-bit address range",
            Self::TransactionSizeLimitExceeded => "The transmission size exceeds the limit",
            Self::AckCheckFailed => "The acknowledgment check failed",
            Self::TimeOut => "A timeout occurred while waiting for the transfer",
            Self::ArbitrationLost => "The arbitration for the bus was lost",
            #[cfg(lp_i2c_master_version = "rtc_i2c")]
            Self::ExecutionIncomplete => "The transfer ended before all bytes were transferred",
        })
    }
}

impl core::error::Error for Error {}

#[procmacros::doc_replace(
    "sda" => {
        cfg(lp_i2c_master_version = "rtc_i2c") => gpio_for_signal!(SAR_I2C_SDA_0),
        _ => gpio_for_signal!(LP_I2C_SDA, "GPIO6")
    },
    "scl" => {
        cfg(lp_i2c_master_version = "rtc_i2c") => gpio_for_signal!(SAR_I2C_SCL_1),
        _ => gpio_for_signal!(LP_I2C_SCL, "GPIO7")
    }
)]
/// Low-power I2C driver
///
/// # Examples
///
/// ```rust, no_run
/// # {before_snippet}
/// use esp_hal::i2c::lp_i2c::{Config, LpI2c};
/// # const DEVICE_ADDR: u8 = 0x77;
/// let mut i2c = LpI2c::new(
///     peripherals.LP_I2C0,
///     Config::default(),
///     peripherals.__sda__,
///     peripherals.__scl__,
/// )?;
///
/// let mut data = [0u8; 22];
/// i2c.read(DEVICE_ADDR, 0xaa, &mut data)?;
/// # {after_snippet}
/// ```
#[derive(Debug)]
pub struct LpI2c<'d> {
    i2c: LP_I2C0<'d>,
    /// LP pin numbers, kept so that the pads can be released when the driver is dropped.
    sda: u8,
    scl: u8,
    #[cfg(lp_i2c_master_version = "rtc_i2c")]
    needs_reset: bool,
    #[cfg(lp_i2c_master_version = "rtc_i2c")]
    software_timeout: Option<crate::time::Duration>,
}

impl<'d> LpI2c<'d> {
    #[procmacros::doc_replace(
        "sda" => {
            cfg(lp_i2c_master_version = "rtc_i2c") => gpio_for_signal!(SAR_I2C_SDA_0),
            _ => gpio_for_signal!(LP_I2C_SDA, "GPIO6")
        },
        "scl" => {
            cfg(lp_i2c_master_version = "rtc_i2c") => gpio_for_signal!(SAR_I2C_SCL_1),
            _ => gpio_for_signal!(LP_I2C_SCL, "GPIO7")
        }
    )]
    /// Creates a new instance of the `LpI2c` peripheral.
    ///
    /// # Examples
    ///
    /// ```rust, no_run
    /// # {before_snippet}
    /// use esp_hal::i2c::lp_i2c::{Config, LpI2c};
    /// let i2c = LpI2c::new(
    ///     peripherals.LP_I2C0,
    ///     Config::default(),
    ///     peripherals.__sda__,
    ///     peripherals.__scl__,
    /// )?;
    /// # {after_snippet}
    /// ```
    ///
    /// # Errors
    ///
    /// [`crate::i2c::lp_i2c::ConfigError`] when the provided config is invalid.
    pub fn new(
        i2c: LP_I2C0<'d>,
        config: Config,
        sda: impl Sda + 'd,
        scl: impl Scl + 'd,
    ) -> Result<Self, ConfigError> {
        let mut me = Self {
            i2c,
            sda: sda.lp_number(),
            scl: scl.lp_number(),
            #[cfg(lp_i2c_master_version = "rtc_i2c")]
            needs_reset: false,
            #[cfg(lp_i2c_master_version = "rtc_i2c")]
            software_timeout: None,
        };

        me.init();

        // Initialize SCL before SDA to avoid spurious START conditions.
        scl.connect_scl(crate::private::Internal);
        sda.connect_sda(crate::private::Internal);

        me.apply_config(&config)?;

        Ok(me)
    }

    #[procmacros::doc_replace(
        "sda" => {
            cfg(lp_i2c_master_version = "rtc_i2c") => gpio_for_signal!(SAR_I2C_SDA_0),
            _ => gpio_for_signal!(LP_I2C_SDA, "GPIO6")
        },
        "scl" => {
            cfg(lp_i2c_master_version = "rtc_i2c") => gpio_for_signal!(SAR_I2C_SCL_1),
            _ => gpio_for_signal!(LP_I2C_SCL, "GPIO7")
        }
    )]
    /// Applies a new configuration.
    ///
    /// # Examples
    ///
    /// ```rust, no_run
    /// # {before_snippet}
    /// use esp_hal::i2c::lp_i2c::{Config, LpI2c};
    /// let mut i2c = LpI2c::new(
    ///     peripherals.LP_I2C0,
    ///     Config::default(),
    ///     peripherals.__sda__,
    ///     peripherals.__scl__,
    /// )?;
    ///
    /// i2c.apply_config(&Config::default())?;
    /// # {after_snippet}
    /// ```
    ///
    /// # Errors
    ///
    /// [`crate::i2c::lp_i2c::ConfigError`] when the provided config is invalid.
    pub fn apply_config(&mut self, config: &Config) -> Result<(), ConfigError> {
        self.configure(config)
    }

    #[procmacros::doc_replace(
        "sda" => {
            cfg(lp_i2c_master_version = "rtc_i2c") => gpio_for_signal!(SAR_I2C_SDA_0),
            _ => gpio_for_signal!(LP_I2C_SDA, "GPIO6")
        },
        "scl" => {
            cfg(lp_i2c_master_version = "rtc_i2c") => gpio_for_signal!(SAR_I2C_SCL_1),
            _ => gpio_for_signal!(LP_I2C_SCL, "GPIO7")
        }
    )]
    /// Writes `data` to the `register` of the slave with the given `address`.
    ///
    /// The transfer consists of a single write transaction that sends the device address, the
    /// register address, then `data`. If `data` is empty, the transfer sends only the device
    /// address and register address.
    ///
    /// # Examples
    ///
    /// ```rust, no_run
    /// # {before_snippet}
    /// use esp_hal::i2c::lp_i2c::{Config, LpI2c};
    /// const DEVICE_ADDR: u8 = 0x77;
    /// let mut i2c = LpI2c::new(
    ///     peripherals.LP_I2C0,
    ///     Config::default(),
    ///     peripherals.__sda__,
    ///     peripherals.__scl__,
    /// )?;
    ///
    /// i2c.write(DEVICE_ADDR, 2, &[0xaa])?;
    /// # {after_snippet}
    /// ```
    ///
    /// # Errors
    ///
    /// - [`Error::AddressInvalid`] when `address` exceeds `0x7F`.
    #[cfg_attr(
        lp_i2c_master_version = "rtc_i2c",
        doc = "- [`Error::TransactionSizeLimitExceeded`] when `data` is longer than 253 bytes."
    )]
    /// - [`Error::AckCheckFailed`] when the slave responds with a NACK.
    /// - [`Error::TimeOut`] when the transfer times out.
    /// - [`Error::ArbitrationLost`] when bus arbitration is lost.
    #[cfg_attr(
        lp_i2c_master_version = "rtc_i2c",
        doc = "- [`Error::ExecutionIncomplete`] when the controller stops before sending all bytes."
    )]
    pub fn write(&mut self, address: u8, register: u8, data: &[u8]) -> Result<(), Error> {
        if address > 0x7f {
            return Err(Error::AddressInvalid);
        }
        self.write_bytes(address, register, data)
    }

    #[procmacros::doc_replace(
        "sda" => {
            cfg(lp_i2c_master_version = "rtc_i2c") => gpio_for_signal!(SAR_I2C_SDA_0),
            _ => gpio_for_signal!(LP_I2C_SDA, "GPIO6")
        },
        "scl" => {
            cfg(lp_i2c_master_version = "rtc_i2c") => gpio_for_signal!(SAR_I2C_SCL_1),
            _ => gpio_for_signal!(LP_I2C_SCL, "GPIO7")
        }
    )]
    /// Reads enough bytes from the `register` of the slave with the given `address` to fill
    /// `data`.
    ///
    /// The transfer writes the device address and the register address, then repeats the start
    /// condition to read `data` back. An empty buffer skips the transfer after address validation.
    ///
    /// # Examples
    ///
    /// ```rust, no_run
    /// # {before_snippet}
    /// use esp_hal::i2c::lp_i2c::{Config, LpI2c};
    /// const DEVICE_ADDR: u8 = 0x77;
    /// let mut i2c = LpI2c::new(
    ///     peripherals.LP_I2C0,
    ///     Config::default(),
    ///     peripherals.__sda__,
    ///     peripherals.__scl__,
    /// )?;
    ///
    /// let mut data = [0u8; 22];
    /// i2c.read(DEVICE_ADDR, 7, &mut data)?;
    /// # {after_snippet}
    /// ```
    ///
    /// # Errors
    ///
    /// - [`Error::AddressInvalid`] when `address` exceeds `0x7F`.
    #[cfg_attr(
        lp_i2c_master_version = "rtc_i2c",
        doc = "- [`Error::TransactionSizeLimitExceeded`] when `data` is longer than 255 bytes."
    )]
    /// - [`Error::AckCheckFailed`] when the slave responds with a NACK.
    /// - [`Error::TimeOut`] when the transfer times out.
    /// - [`Error::ArbitrationLost`] when bus arbitration is lost.
    #[cfg_attr(
        lp_i2c_master_version = "rtc_i2c",
        doc = "- [`Error::ExecutionIncomplete`] when the controller stops before receiving all bytes."
    )]
    pub fn read(&mut self, address: u8, register: u8, data: &mut [u8]) -> Result<(), Error> {
        if address > 0x7f {
            return Err(Error::AddressInvalid);
        }
        if data.is_empty() {
            return Ok(());
        }
        self.read_bytes(address, register, data)
    }
}

impl Drop for LpI2c<'_> {
    fn drop(&mut self) {
        self.disable();

        crate::gpio::lp_io::reset_pin(self.sda);
        crate::gpio::lp_io::reset_pin(self.scl);
    }
}
