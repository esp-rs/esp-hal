#![cfg_attr(docsrs, procmacros::doc_replace)]
//! # LED PWM controller (LEDC)
//!
//! ## Overview
//!
//! The LEDC peripheral generates PWM signals, for example to set the brightness
//! of LEDs. It can also change the duty of a signal gradually in the hardware
//! (a fade), without CPU activity.
//!
//! A [`Timer`](timer::Timer) sets the frequency and the duty resolution. A
//! [`Channel`](channel::Channel) outputs the signal of one timer on a pin, with
//! its own duty. Several channels can use the same timer.
//!
//! Each timer and channel is a peripheral singleton (`LEDC_TIMER0`,
//! `LEDC_CH0`, …).
#![cfg_attr(
    ledc_has_high_speed_mode,
    doc = "The ESP32 also has high-speed timers and channels (`LEDC_HS_TIMER0`, `LEDC_HS_CH0`, …). A high-speed channel can only use a high-speed timer."
)]
//! ## Examples
//!
//! Output a 24 kHz signal with 10% duty, then fade it from off to fully on
//! over one second.
//!
//! ```rust, no_run
//! # {before_snippet}
//! use esp_hal::{
//!     ledc::{channel::Channel, timer, timer::Timer},
//!     time::{Duration, Rate},
//! };
//!
//! let timer = Timer::new(
//!     peripherals.LEDC_TIMER0,
//!     timer::Config::default()
//!         .with_frequency(Rate::from_khz(24))
//!         .with_duty_resolution(10),
//! )?;
//! let channel = Channel::new(peripherals.LEDC_CH0, &timer, peripherals.GPIO0)?;
//! channel.set_duty_percent(10)?;
//!
//! channel.start_duty_fade(0, channel.max_duty(), Duration::from_secs(1))?;
//! while channel.is_duty_fade_running() {}
//! # {after_snippet}
//! ```
//!
//! ## Implementation State
//!
//! - Clock source selection is not supported.
//! - Interrupts are not supported.

pub mod channel;
mod low_level;
pub mod timer;
