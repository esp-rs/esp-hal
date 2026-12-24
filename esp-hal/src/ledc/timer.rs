//! # LEDC timer
//!
//! A timer sets the frequency and the duty resolution of the PWM signal. One
//! timer can drive several channels.

use core::{fmt, marker::PhantomData};

use super::low_level;
use crate::{
    peripherals::LEDC,
    system::{GenericPeripheralGuard, Peripheral},
    time::Rate,
};

/// The largest divisor, about 1024. The divisor has 8 fractional bits, so
/// 256 = 1.0.
const DIVISOR_MAX: u64 = 0x3FFFF;

/// A timer singleton compatible with the LEDC timer driver.
#[doc(hidden)]
pub trait Instance: crate::private::Sealed {
    /// Returns the hardware timer index in its speed mode.
    fn number(&self) -> u8;

    /// Returns whether the timer is in the high-speed group (ESP32 only).
    fn is_high_speed(&self) -> bool;
}

impl Instance for AnyLedcTimer<'_> {
    fn number(&self) -> u8 {
        any::delegate!(self, timer => { timer.number() })
    }

    fn is_high_speed(&self) -> bool {
        any::delegate!(self, timer => { timer.is_high_speed() })
    }
}

for_each_ledc_timer! {
    (all $(($num:literal, $peri:ident, $variant:ident, $high_speed:literal)),*) => {
        crate::any_peripheral! {
            /// Any LEDC timer.
            pub peripheral AnyLedcTimer<'d> {
                $(
                    $variant(crate::peripherals::$peri<'d>),
                )*
            }
        }
    };

    ($num:literal, $peri:ident, $variant:ident, $high_speed:literal) => {
        impl Instance for crate::peripherals::$peri<'_> {
            fn number(&self) -> u8 {
                $num
            }

            fn is_high_speed(&self) -> bool {
                $high_speed
            }
        }
    };
}

/// Timer configuration errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ConfigError {
    /// The duty resolution is zero, or wider than the timer counter.
    UnsupportedDutyResolution,
    /// The clock divider cannot produce the frequency at the duty resolution.
    UnreachableFrequency,
}

impl core::error::Error for ConfigError {}

impl fmt::Display for ConfigError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ConfigError::UnsupportedDutyResolution => {
                write!(f, "The duty resolution is not supported by the timer")
            }
            ConfigError::UnreachableFrequency => write!(
                f,
                "The frequency cannot be reached at the configured duty resolution"
            ),
        }
    }
}

/// Timer configuration.
///
/// A higher duty resolution lowers the highest reachable frequency. For
/// example, an 80 MHz clock reaches about 78 kHz at 10 bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, procmacros::BuilderLite)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub struct Config {
    /// The frequency of the PWM signal.
    ///
    /// Default value: 1 kHz.
    frequency: Rate,

    /// The duty resolution in bits. The duty of a channel ranges from 0 to
    /// `2^duty_resolution`.
    #[doc = concat!("The largest value is ", property!("ledc.timer_bit_width", str), ".")]
    /// Default value: 10.
    duty_resolution: u8,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            frequency: Rate::from_khz(1),
            duty_resolution: 10,
        }
    }
}

/// An LEDC timer.
///
/// Dropping the timer does not stop the channels that use it.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Timer<'d> {
    pub(super) number: u8,
    pub(super) high_speed: bool,
    _peripheral: PhantomData<AnyLedcTimer<'d>>,
    _guard: GenericPeripheralGuard<{ Peripheral::Ledc as u8 }>,
}

impl<'d> Timer<'d> {
    /// Creates a new timer and applies the configuration.
    ///
    /// # Errors
    ///
    /// [`ConfigError`] when the hardware cannot produce the configuration.
    pub fn new(timer: impl Instance + 'd, config: Config) -> Result<Self, ConfigError> {
        let mut this = Self {
            number: timer.number(),
            high_speed: timer.is_high_speed(),
            _peripheral: PhantomData,
            // Only the first LEDC user resets the peripheral and selects the clock.
            _guard: GenericPeripheralGuard::new_with(low_level::select_global_clock),
        };
        this.apply_config(&config)?;
        Ok(this)
    }

    /// Applies a new configuration. The channels that use the timer change
    /// their frequency and duty resolution immediately.
    ///
    /// # Errors
    ///
    /// [`ConfigError`] when the hardware cannot produce the configuration. The
    /// previous configuration stays active.
    pub fn apply_config(&mut self, config: &Config) -> Result<(), ConfigError> {
        let max_resolution = property!("ledc.timer_bit_width");
        if config.duty_resolution == 0 || config.duty_resolution > max_resolution {
            return Err(ConfigError::UnsupportedDutyResolution);
        }

        // 1 period = 2^duty_resolution counts, 1 count = divisor / 256 clock cycles.
        let counts = (config.frequency.as_hz() as u64) << config.duty_resolution;
        if counts == 0 {
            return Err(ConfigError::UnreachableFrequency);
        }
        let divisor_for = |source_frequency: u32| ((source_frequency as u64) << 8) / counts;

        let (divisor, use_ref_tick) = match divisor_for(low_level::source_frequency()) {
            // Clock too fast for this frequency: use the slower REF_TICK.
            #[cfg(soc_has_clock_node_ref_tick)]
            divisor if divisor > DIVISOR_MAX => (divisor_for(REF_TICK_FREQUENCY), true),
            divisor => (divisor, false),
        };

        // Below 256 the clock is too slow, above DIVISOR_MAX too fast.
        if !(256..=DIVISOR_MAX).contains(&divisor) {
            return Err(ConfigError::UnreachableFrequency);
        }

        low_level::configure_timer(
            LEDC::regs(),
            self.number,
            self.high_speed,
            divisor as u32,
            config.duty_resolution,
            use_ref_tick,
        );

        Ok(())
    }
}

/// REF_TICK frequency in Hz (ESP32 and ESP32-S2 only).
const REF_TICK_FREQUENCY: u32 = 1_000_000;

/// Reads the duty resolution in bits and the PWM frequency in Hz of a timer
/// from its registers.
pub(super) fn current_config(number: u8, high_speed: bool) -> (u8, u32) {
    let (divisor, duty_resolution, use_ref_tick) =
        low_level::timer_config(LEDC::regs(), number, high_speed);

    let source_frequency = if use_ref_tick {
        REF_TICK_FREQUENCY
    } else {
        low_level::source_frequency()
    };

    // Same formula as in `Timer::apply_config`.
    let frequency = ((source_frequency as u64) << 8) / ((divisor as u64) << duty_resolution);
    (duty_resolution, frequency as u32)
}
