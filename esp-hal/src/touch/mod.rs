#![cfg_attr(docsrs, procmacros::doc_replace)]
//! # Capacitive Touch Sensor
//!
//! ## Overview
//!
//! The touch sensor measures the capacitance of a pad, such as a copper area on
//! a circuit board. A touch increases the capacitance, which changes the
//! reading of the pad.
//!
//! A timer starts the measurements of all pads again and again.
//!
//! ## Examples
//!
//! ```rust, no_run
//! # {before_snippet}
//! # use esp_hal::touch::{Config, Touch};
//! let touch = Touch::new(peripherals.TOUCH, Config::default())?;
//! let mut touchpad = touch.pad(peripherals.GPIO4);
//! let touch_val = touchpad.read();
//! # {after_snippet}
//! ```

use core::marker::PhantomData;

#[cfg(touch_version = "1")]
use crate::Async;
use crate::{Blocking, DriverMode, gpio::TouchPin, peripherals::TOUCH, private::Internal};

#[cfg_attr(touch_version = "1", path = "v1.rs")]
#[cfg_attr(touch_version = "2", path = "v2.rs")]
mod ll;

/// Whether a pad counts as touched above or below its threshold.
#[cfg(touch_version = "1")]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ThresholdMode {
    /// The pad counts as touched if the reading is greater than the threshold.
    GreaterThan,
    /// The pad counts as touched if the reading is less than the threshold.
    #[default]
    LessThan,
}

/// Touch sensor configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, procmacros::BuilderLite)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub struct Config {
    /// Whether a pad counts as touched above or below its threshold. Defaults
    /// to [`ThresholdMode::LessThan`].
    #[cfg(touch_version = "1")]
    threshold_mode: ThresholdMode,
    /// Duration of one measurement, in cycles of the 8 MHz touch clock.
    /// Defaults to `0x7fff`.
    #[cfg(touch_version = "1")]
    measurement_duration: u16,
    /// Number of times a pad is charged and discharged in one measurement. More
    /// cycles give a finer but slower reading. Defaults to `500`.
    #[cfg(touch_version = "2")]
    charge_cycles: u16,
    /// Pause between measurements, in cycles of the slow clock. Defaults to
    /// `0x1000` on the ESP32 and to `15` on other chips.
    sleep_cycles: u16,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            #[cfg(touch_version = "1")]
            threshold_mode: ThresholdMode::LessThan,
            #[cfg(touch_version = "1")]
            measurement_duration: 0x7fff,
            #[cfg(touch_version = "2")]
            charge_cycles: 500,
            #[cfg(touch_version = "1")]
            sleep_cycles: 0x1000,
            #[cfg(touch_version = "2")]
            sleep_cycles: 15,
        }
    }
}

/// Touch sensor configuration error.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ConfigError {}

/// Stops the touch peripheral when [`Touch`] is dropped.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
struct TouchGuard {
    #[cfg(touch_version = "1")]
    unbind_rtc_core: bool,
}

impl Drop for TouchGuard {
    fn drop(&mut self) {
        #[cfg(touch_version = "1")]
        if self.unbind_rtc_core {
            ll::disable_interrupt();
        }
        ll::deinit();
    }
}

/// Touch sensor driver.
///
/// Create the pads to measure with [`pad`](Self::pad).
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Touch<'d, Dm: DriverMode> {
    _inner: TOUCH<'d>,
    _guard: TouchGuard,
    _mode: PhantomData<Dm>,
}

impl<'d> Touch<'d, Blocking> {
    #[procmacros::doc_replace]
    /// Creates the driver. The timer starts the measurements of the pads that
    /// [`pad`](Touch::pad) adds.
    ///
    /// # Examples
    ///
    /// ```rust, no_run
    /// # {before_snippet}
    /// # use esp_hal::touch::{Config, Touch};
    /// let touch = Touch::new(peripherals.TOUCH, Config::default())?;
    /// # {after_snippet}
    /// ```
    pub fn new(peripheral: TOUCH<'d>, config: Config) -> Result<Self, ConfigError> {
        ll::init();

        let mut touch = Self {
            _inner: peripheral,
            _guard: TouchGuard {
                #[cfg(touch_version = "1")]
                unbind_rtc_core: false,
            },
            _mode: PhantomData,
        };
        touch.apply_config(&config)?;

        Ok(touch)
    }

    /// Binds the interrupt handler that [`TouchPad::wait_for_touch`] needs.
    ///
    /// The handler serves the
    /// [`RTC_CORE`](crate::peripherals::Interrupt::RTC_CORE) interrupt, so
    /// [`Rtc::set_interrupt_handler`](crate::rtc_cntl::Rtc::set_interrupt_handler)
    /// replaces it.
    #[cfg(touch_version = "1")]
    pub fn into_async(self) -> Touch<'d, Async> {
        ll::bind_interrupt_handler();

        Touch {
            _inner: self._inner,
            _guard: TouchGuard {
                unbind_rtc_core: true,
            },
            _mode: PhantomData,
        }
    }
}

#[cfg(touch_version = "1")]
impl<'d> Touch<'d, Async> {
    /// Disables the interrupt handler that [`into_async`](Touch::into_async)
    /// binds.
    pub fn into_blocking(self) -> Touch<'d, Blocking> {
        ll::disable_interrupt();

        Touch {
            _inner: self._inner,
            _guard: TouchGuard {
                unbind_rtc_core: false,
            },
            _mode: PhantomData,
        }
    }
}

impl<Dm: DriverMode> Touch<'_, Dm> {
    /// Changes the configuration.
    ///
    /// The pads borrow the driver, so drop them first.
    pub fn apply_config(&mut self, config: &Config) -> Result<(), ConfigError> {
        ll::apply_config(config);

        Ok(())
    }

    /// Starts the measurement of a pad.
    ///
    /// This can wait for up to one measurement of all pads.
    pub fn pad<'t>(&'t self, pin: impl TouchPin + 't) -> TouchPad<'t, Dm> {
        pin.set_touch(Internal);

        let touch_nr = pin.touch_nr(Internal);
        ll::add_pad(touch_nr);

        TouchPad {
            touch_nr,
            _touch: PhantomData,
        }
    }
}

/// A pin that the touch sensor measures.
///
/// Dropping this struct stops the measurements of the pad.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TouchPad<'t, Dm: DriverMode> {
    touch_nr: u8,
    _touch: PhantomData<&'t Touch<'t, Dm>>,
}

impl<Dm: DriverMode> TouchPad<'_, Dm> {
    /// Reads the latest measurement of the pad.
    ///
    /// On the ESP32, a touch lowers the reading. On other chips, a touch raises
    /// the reading.
    ///
    /// Returns `None` if the pads have not been measured yet since the last
    /// call to [`Touch::pad`].
    pub fn try_read(&mut self) -> Option<u32> {
        ll::try_read(self.touch_nr)
    }

    /// Reads the latest measurement of the pad, and waits if there is none
    /// yet.
    ///
    /// On the ESP32, a touch lowers the reading. On other chips, a touch raises
    /// the reading.
    pub fn read(&mut self) -> u32 {
        loop {
            if let Some(value) = self.try_read() {
                return value;
            }
        }
    }
}

#[cfg(touch_version = "1")]
impl TouchPad<'_, Blocking> {
    /// Enables the touch interrupt of the pad.
    ///
    /// The raised interrupt is
    /// [`RTC_CORE`](crate::peripherals::Interrupt::RTC_CORE). Install a handler
    /// with [`Rtc::set_interrupt_handler`](crate::rtc_cntl::Rtc::set_interrupt_handler).
    ///
    /// The pad counts as touched above or below `threshold`, as
    /// [`Config::threshold_mode`] selects.
    pub fn listen(&mut self, threshold: u16) {
        ll::listen(self.touch_nr, threshold);
    }

    /// Disables the touch interrupt of the pad.
    ///
    /// If no other pad has its interrupt enabled, this disables the touch
    /// interrupt.
    pub fn unlisten(&mut self) {
        ll::unlisten(self.touch_nr);
    }

    /// Clears the touch interrupt.
    ///
    /// All pads share one interrupt, so this clears it for all pads. Use
    /// [`is_interrupt_set`](Self::is_interrupt_set) to check which pads are
    /// touched first.
    pub fn clear_interrupt(&mut self) {
        ll::clear_interrupt();
    }

    /// Returns whether the pad is touched, as its threshold tells.
    pub fn is_interrupt_set(&mut self) -> bool {
        ll::is_interrupt_set(self.touch_nr)
    }
}

#[cfg(touch_version = "1")]
impl TouchPad<'_, Async> {
    /// Waits for the pad to be touched.
    ///
    /// The pad counts as touched above or below `threshold`, as
    /// [`Config::threshold_mode`] selects.
    pub async fn wait_for_touch(&mut self, threshold: u16) {
        ll::wait_for_touch(self.touch_nr, threshold).await;
    }
}

impl<Dm: DriverMode> Drop for TouchPad<'_, Dm> {
    fn drop(&mut self) {
        ll::remove_pad(self.touch_nr);
    }
}
