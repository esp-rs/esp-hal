//! # LEDC channel
//!
//! A channel outputs the PWM signal of its timer on a pin. The duty of the
//! channel sets how long the signal stays high in each PWM period.

use core::{fmt, marker::PhantomData};

use super::{
    low_level,
    timer::{self, Timer},
};
use crate::{
    gpio::{
        OutputConfig,
        OutputSignal,
        PinGuard,
        interconnect::{OutputSignal as GpioOutputSignal, PeripheralOutput},
    },
    peripherals::LEDC,
    system::{GenericPeripheralGuard, Peripheral},
    time::Duration,
};

/// The fade settings (steps, periods per step, duty per step) are 10 bits each.
const FADE_FIELD_MAX: u32 = 1023;

/// A channel singleton compatible with the LEDC channel driver.
#[doc(hidden)]
pub trait Instance: crate::private::Sealed {
    /// Returns the hardware channel index in its speed mode.
    fn number(&self) -> u8;

    /// Returns whether the channel is in the high-speed group (ESP32 only).
    fn is_high_speed(&self) -> bool;

    /// Returns the GPIO matrix output signal of the channel.
    fn output_signal(&self) -> OutputSignal;
}

impl Instance for AnyLedcChannel<'_> {
    fn number(&self) -> u8 {
        any::delegate!(self, channel => { channel.number() })
    }

    fn is_high_speed(&self) -> bool {
        any::delegate!(self, channel => { channel.is_high_speed() })
    }

    fn output_signal(&self) -> OutputSignal {
        any::delegate!(self, channel => { channel.output_signal() })
    }
}

for_each_ledc_channel! {
    (all $(($num:literal, $peri:ident, $variant:ident, $signal:ident, $high_speed:literal)),*) => {
        crate::any_peripheral! {
            /// Any LEDC channel.
            pub peripheral AnyLedcChannel<'d> {
                $(
                    $variant(crate::peripherals::$peri<'d>),
                )*
            }
        }
    };

    ($num:literal, $peri:ident, $variant:ident, $signal:ident, $high_speed:literal) => {
        impl Instance for crate::peripherals::$peri<'_> {
            fn number(&self) -> u8 {
                $num
            }

            fn is_high_speed(&self) -> bool {
                $high_speed
            }

            fn output_signal(&self) -> OutputSignal {
                OutputSignal::$signal
            }
        }
    };
}

/// Channel errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// The channel and the timer are in different speed modes.
    TimerSpeedMismatch,
    /// The duty is larger than [`Channel::max_duty`], or the percentage is
    /// larger than 100.
    DutyOutOfRange,
    /// The fade is too slow for the frequency and the duty change of the
    /// timer.
    FadeDurationTooLong,
}

impl core::error::Error for Error {}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::TimerSpeedMismatch => {
                write!(f, "The channel and the timer are in different speed modes")
            }
            Error::DutyOutOfRange => write!(f, "The duty is out of range"),
            Error::FadeDurationTooLong => write!(f, "The fade duration is too long"),
        }
    }
}

/// An LEDC channel.
///
/// The frequency and the duty resolution come from the timer of the channel.
/// Changing the timer configuration changes the channel output too.
///
/// Dropping the channel disconnects its pin.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Channel<'d> {
    number: u8,
    high_speed: bool,
    // Only the index: the timer settings are read from its registers.
    timer: u8,
    _peripheral: PhantomData<AnyLedcChannel<'d>>,
    _pin_guard: PinGuard,
    _guard: GenericPeripheralGuard<{ Peripheral::Ledc as u8 }>,
}

impl<'d> Channel<'d> {
    /// Creates a new channel that outputs the signal of `timer` on `pin`. The
    /// duty starts at 0, so the pin stays low.
    ///
    /// To use an open-drain output, pass a configured
    /// [`Output`](crate::gpio::Output) or [`Flex`](crate::gpio::Flex) driver
    /// as `pin`.
    ///
    /// # Errors
    ///
    /// [`Error::TimerSpeedMismatch`] when the channel and the timer are in
    /// different speed modes.
    pub fn new(
        channel: impl Instance + 'd,
        timer: &Timer<'_>,
        pin: impl PeripheralOutput<'d>,
    ) -> Result<Self, Error> {
        if channel.is_high_speed() != timer.high_speed {
            return Err(Error::TimerSpeedMismatch);
        }

        let number = channel.number();
        let high_speed = channel.is_high_speed();
        let guard = GenericPeripheralGuard::new();

        // Set duty 0 before connecting the pin, so no old duty reaches it.
        let ledc = LEDC::regs();
        low_level::set_duty_hw(ledc, number, high_speed, 0);
        low_level::set_channel(ledc, number, timer.number, high_speed);
        low_level::start_duty_without_fading(ledc, number, high_speed);
        low_level::update_channel(ledc, number, high_speed);

        // No effect on a configured `Output` or `Flex`, it keeps its own mode.
        let pin: GpioOutputSignal<'d> = pin.into();
        pin.apply_output_config(&OutputConfig::default());
        pin.set_output_enable(true);

        Ok(Self {
            number,
            high_speed,
            timer: timer.number,
            _peripheral: PhantomData,
            _pin_guard: pin.connect_with_guard(channel.output_signal()),
            _guard: guard,
        })
    }

    /// Returns the duty that keeps the output high for the whole period. It is
    /// `2^duty_resolution` of the timer.
    pub fn max_duty(&self) -> u32 {
        let (duty_resolution, _) = timer::current_config(self.timer, self.high_speed);
        1 << duty_resolution
    }

    /// Sets the duty. The output stays high for `duty / max_duty()` of each
    /// period.
    ///
    /// # Errors
    ///
    /// [`Error::DutyOutOfRange`] when `duty` is larger than
    /// [`Self::max_duty`].
    pub fn set_duty(&self, duty: u32) -> Result<(), Error> {
        if duty > self.max_duty() {
            return Err(Error::DutyOutOfRange);
        }

        let ledc = LEDC::regs();
        low_level::set_duty_hw(ledc, self.number, self.high_speed, duty);
        low_level::start_duty_without_fading(ledc, self.number, self.high_speed);
        low_level::update_channel(ledc, self.number, self.high_speed);
        Ok(())
    }

    /// Sets the duty in percent, rounded down to the duty resolution.
    ///
    /// # Errors
    ///
    /// [`Error::DutyOutOfRange`] when `percent` is larger than 100.
    pub fn set_duty_percent(&self, percent: u8) -> Result<(), Error> {
        if percent > 100 {
            return Err(Error::DutyOutOfRange);
        }
        self.set_duty(self.max_duty() * percent as u32 / 100)
    }

    /// Starts to change the duty from `start` to `end` in the hardware, over
    /// `duration`. The duty stays at `end` after the fade.
    ///
    /// The hardware changes the duty in at most 1023 steps, so a fade over a
    /// large duty range is not completely smooth. If `duration` is shorter
    /// than one PWM period, or `start` and `end` are equal, the duty changes
    /// to `end` immediately.
    ///
    /// If a fade or a duty change is still running, this function waits until
    /// it ends. To stop a running fade, call [`Self::set_duty`] first.
    ///
    /// # Errors
    ///
    /// - [`Error::DutyOutOfRange`] when `start` or `end` is larger than [`Self::max_duty`].
    /// - [`Error::FadeDurationTooLong`] when one duty step would last longer than 1023 PWM periods.
    ///   Shorten the fade, or lower the frequency of the timer.
    pub fn start_duty_fade(&self, start: u32, end: u32, duration: Duration) -> Result<(), Error> {
        let (duty_resolution, frequency) = timer::current_config(self.timer, self.high_speed);
        let max_duty = 1 << duty_resolution;
        if start > max_duty || end > max_duty {
            return Err(Error::DutyOutOfRange);
        }

        // A fade down from the maximum overflows the duty counter. ESP-IDF
        // also starts it 1 lower.
        let start = if end < start {
            start.min(max_duty - 1)
        } else {
            start
        };

        // As many steps as possible: at most 1 per duty count, 1 per period,
        // and 1023.
        let duty_change = end.abs_diff(start);
        let periods = duration.as_micros().saturating_mul(frequency as u64) / 1_000_000;
        let steps = (duty_change as u64).min(periods).min(FADE_FIELD_MAX as u64) as u32;

        let ledc = LEDC::regs();
        if steps == 0 {
            // Nothing to fade, or shorter than 1 period: jump to `end`.
            low_level::start_duty_fade_hw(ledc, self.number, self.high_speed, end, true, 1, 1, 0);
            low_level::update_channel(ledc, self.number, self.high_speed);
            return Ok(());
        }

        let periods_per_step = periods / steps as u64;
        if periods_per_step > FADE_FIELD_MAX as u64 {
            return Err(Error::FadeDurationTooLong);
        }
        let duty_per_step = (duty_change / steps).min(FADE_FIELD_MAX);

        // The division rounds down, so shift the start to stop exactly at `end`.
        let increasing = end > start;
        let hw_start = if increasing {
            end - steps * duty_per_step
        } else {
            end + steps * duty_per_step
        };

        // A fade that starts while the channel is busy loses its first step.
        while self.is_duty_fade_running() {}

        low_level::start_duty_fade_hw(
            ledc,
            self.number,
            self.high_speed,
            hw_start,
            increasing,
            steps as u16,
            periods_per_step as u16,
            duty_per_step as u16,
        );
        low_level::update_channel(ledc, self.number, self.high_speed);
        Ok(())
    }

    /// Returns whether a fade or a duty change is still running. A duty change
    /// takes up to one PWM period.
    pub fn is_duty_fade_running(&self) -> bool {
        low_level::is_duty_fade_running_hw(LEDC::regs(), self.number, self.high_speed)
    }
}

impl embedded_hal::pwm::Error for Error {
    fn kind(&self) -> embedded_hal::pwm::ErrorKind {
        embedded_hal::pwm::ErrorKind::Other
    }
}

impl embedded_hal::pwm::ErrorType for Channel<'_> {
    type Error = Error;
}

impl embedded_hal::pwm::SetDutyCycle for Channel<'_> {
    /// Returns [`Channel::max_duty`], or `u16::MAX` for a duty resolution of
    /// 16 bits or more.
    fn max_duty_cycle(&self) -> u16 {
        self.max_duty().min(u16::MAX as u32) as u16
    }

    fn set_duty_cycle(&mut self, duty: u16) -> Result<(), Self::Error> {
        let max_duty = self.max_duty();
        // Scale from 0..=u16::MAX back to 0..=max_duty.
        let duty = if max_duty > u16::MAX as u32 {
            (duty as u64 * max_duty as u64 / u16::MAX as u64) as u32
        } else {
            duty as u32
        };
        self.set_duty(duty)
    }
}
