#![cfg_attr(docsrs, procmacros::doc_replace)]
//! # Capacitive Touch Sensor
//!
//! ## Overview
//!
//! The touch sensor measures the capacitance of a pad, such as a copper area on
//! a circuit board. It charges and discharges the pad a fixed number of times
//! and counts how many clock cycles that takes. A touch increases the
//! capacitance, which increases the reading.
//!
//! The sensor measures one pad at a time and scans all enabled pads in turn.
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
//!
//! ## Implementation State
//!
//! Only continuous measurement is supported. Missing:
//!
//! - Software-triggered measurement
//! - Touch thresholds, interrupts and async waiting
//! - Filtering, denoise, shield and proximity functions
//! - Wakeup from sleep

use core::marker::PhantomData;

use esp_sync::RawMutex;

#[cfg(esp32s2)]
use crate::peripherals::RTC_IO;
use crate::{
    Blocking,
    DriverMode,
    gpio::{AnalogPin, TouchPin},
    peripherals::{LPWR, SENS, TOUCH},
    private::Internal,
};

/// Protects the selection of pads, which all [`TouchPad`]s share.
static PADS_LOCK: RawMutex = RawMutex::new();

/// Touch sensor configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, procmacros::BuilderLite)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub struct Config {
    /// Number of times a pad is charged and discharged in one measurement. More
    /// cycles give a finer but slower reading. Must be less than `65535`.
    /// Defaults to `500`.
    charge_cycles: u16,
    /// Pause between measurements, in cycles of the slow clock. Defaults to
    /// `15`.
    sleep_cycles: u16,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            charge_cycles: 500,
            sleep_cycles: 15,
        }
    }
}

/// Touch sensor configuration error.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, strum::Display)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ConfigError {
    /// The number of charge cycles is `65535`. A measurement with this number
    /// never ends.
    ChargeCyclesOutOfRange,
}

impl core::error::Error for ConfigError {}

/// Touch sensor driver.
///
/// Create the pads to measure with [`pad`](Self::pad).
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Touch<'d, Dm: DriverMode> {
    _inner: TOUCH<'d>,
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
    /// let config = Config::default().with_charge_cycles(1000);
    /// let touch = Touch::new(peripherals.TOUCH, config)?;
    /// # {after_snippet}
    /// ```
    pub fn new(peripheral: TOUCH<'d>, config: Config) -> Result<Self, ConfigError> {
        let rtccntl = LPWR::regs();

        // These registers keep their values across a chip reset, so a previous
        // program may have left a measurement running.
        stop_fsm();
        rtccntl
            .touch_ctrl2()
            .modify(|_, w| w.touch_reset().set_bit());
        rtccntl
            .touch_ctrl2()
            .modify(|_, w| w.touch_reset().clear_bit());

        rtccntl.touch_ctrl2().modify(|_, w| unsafe {
            // Longest time for the sensor supply to settle.
            w.touch_xpd_wait().bits(0xff);
            // Charge the pad between 0.5 V and 2.2 V: 2.7 V less 0.5 V attenuation.
            w.touch_drefh().bits(3);
            w.touch_drefl().bits(0);
            w.touch_drange().bits(2);
            // Keep the bias the same in sleep and active mode.
            w.touch_dbias().set_bit();
            // Start measurements by timer, not by software.
            w.touch_start_force().clear_bit()
        });
        // At the reset value, the scan stops at a measurement that takes more than
        // 0x3f_ffff clock cycles, for example a touch with many charge cycles.
        rtccntl
            .touch_timeout_ctrl()
            .modify(|_, w| w.touch_timeout_en().clear_bit());

        // No pads until `pad` adds them.
        select_pads(0);
        // Select the raw measurement.
        SENS::regs().sar_touch_conf().modify(|_, w| unsafe {
            cfg_select! {
                esp32s2 => w.touch_data_sel().bits(0),
                _ => w.sar_touch_data_sel().bits(0),
            }
        });

        let mut touch = Self {
            _inner: peripheral,
            _mode: PhantomData,
        };
        touch.apply_config(&config)?;

        Ok(touch)
    }
}

impl<Dm: DriverMode> Touch<'_, Dm> {
    /// Changes the configuration.
    ///
    /// The pads borrow the driver, so drop them first.
    pub fn apply_config(&mut self, config: &Config) -> Result<(), ConfigError> {
        if config.charge_cycles == u16::MAX {
            return Err(ConfigError::ChargeCyclesOutOfRange);
        }

        LPWR::regs().touch_ctrl1().write(|w| unsafe {
            w.touch_meas_num().bits(config.charge_cycles);
            w.touch_sleep_cycles().bits(config.sleep_cycles)
        });

        Ok(())
    }

    /// Starts the measurement of a pad.
    ///
    /// This restarts the scan of all pads and waits for up to one scan.
    pub fn pad<'t>(&'t self, pin: impl TouchPin + 't) -> TouchPad<'t, Dm> {
        pin.set_touch(Internal);

        let touch_nr = pin.touch_nr(Internal);
        PADS_LOCK.lock(|| {
            stop_fsm();
            LPWR::regs()
                .touch_ctrl2()
                .modify(|_, w| w.touch_clkgate_en().set_bit());

            set_charge_current(touch_nr);
            select_pads(selected_pads() | (1 << touch_nr));
            SENS::regs().sar_touch_chn_st().write(|w| unsafe {
                cfg_select! {
                    esp32s2 => w.touch_channel_clr().bits(1 << touch_nr),
                    _ => w.sar_touch_channel_clr().bits(1 << touch_nr),
                }
            });

            clear_scan_done();
            start_fsm();
        });

        // After a restart, the scan continues at the pad where it stopped and skips the pads
        // before that pad. `try_read` uses the flag to tell when all pads have a measurement, so
        // clear the flag again at the end of this scan.
        while !scan_ended() {}
        clear_scan_done();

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
    /// A higher value means higher capacitance, thus indicating a touch event.
    ///
    /// Returns `None` if the pads have not been scanned yet since the last call
    /// to [`Touch::pad`].
    pub fn try_read(&mut self) -> Option<u32> {
        LPWR::regs()
            .int_raw()
            .read()
            .touch_scan_done()
            .bit_is_set()
            .then(|| {
                SENS::regs()
                    .sar_touch_status(self.touch_nr as usize - 1)
                    .read()
                    .data()
                    .bits()
            })
    }

    /// Blocking read of the latest measurement of the pad.
    ///
    /// A higher value means higher capacitance, thus indicating a touch event.
    ///
    /// Only waits if the pads have not been scanned yet since the last call to
    /// [`Touch::pad`].
    pub fn read(&mut self) -> u32 {
        loop {
            if let Some(value) = self.try_read() {
                return value;
            }
        }
    }
}

impl<Dm: DriverMode> Drop for TouchPad<'_, Dm> {
    fn drop(&mut self) {
        PADS_LOCK.lock(|| {
            stop_fsm();

            let pads = selected_pads() & !(1 << self.touch_nr);
            select_pads(pads);

            if pads == 0 {
                LPWR::regs()
                    .touch_ctrl2()
                    .modify(|_, w| w.touch_clkgate_en().clear_bit());
            } else {
                start_fsm();
            }
        });
    }
}

for_each_analog_function! {
    (($ch_name:ident, TOUCHn, $touch_nr:literal), $gpio:ident) => {
        impl TouchPin for $crate::peripherals::$gpio<'_> {
            fn set_touch(&self, _: Internal) {
                self.set_analog(Internal);
            }

            fn touch_nr(&self, _: Internal) -> u8 {
                $touch_nr
            }
        }
    };
}

/// Sets the charge current of a pad to its maximum.
fn set_charge_current(touch_nr: u8) {
    const MAX_CURRENT: u8 = 7;

    cfg_select! {
        esp32s2 => {
            RTC_IO::regs()
                .touch_pad(touch_nr as usize)
                .modify(|_, w| unsafe { w.dac().bits(MAX_CURRENT) });
        }
        _ => {
            // At the reset value of 0 the pad is not charged.
            let current = u32::from(MAX_CURRENT);
            let rtccntl = LPWR::regs();
            // Each register holds 3-bit fields, from the top down.
            if touch_nr < 10 {
                let shift = 29 - 3 * touch_nr;
                rtccntl
                    .touch_dac()
                    .modify(|r, w| unsafe { w.bits(r.bits() | (current << shift)) });
            } else {
                let shift = 29 - 3 * (touch_nr - 10);
                rtccntl
                    .touch_dac1()
                    .modify(|r, w| unsafe { w.bits(r.bits() | (current << shift)) });
            }
        }
    }
}

fn selected_pads() -> u16 {
    LPWR::regs()
        .touch_scan_ctrl()
        .read()
        .touch_scan_pad_map()
        .bits()
}

/// Selects the pads to scan. The selection must not change during a scan.
fn select_pads(pads: u16) {
    LPWR::regs()
        .touch_scan_ctrl()
        .modify(|_, w| unsafe { w.touch_scan_pad_map().bits(pads) });
    SENS::regs().sar_touch_conf().modify(|_, w| unsafe {
        cfg_select! {
            esp32s2 => w.touch_outen().bits(pads),
            _ => w.sar_touch_outen().bits(pads),
        }
    });
}

fn clear_scan_done() {
    LPWR::regs()
        .int_clr()
        .write(|w| w.touch_scan_done().clear_bit_by_one());
}

/// Returns whether the scan-done flag is set and the scan has ended.
fn scan_ended() -> bool {
    let scan_done = LPWR::regs().int_raw().read().touch_scan_done().bit_is_set();

    // If pad 14 is selected, the flag is also set at the end of the pad before pad 14. Only the
    // end of the measurement of pad 14 ends the scan. After the scan in `TouchPad::new`, pad 14
    // has a measurement, so `try_read` can use the early flag.
    // See <https://github.com/espressif/esp-idf/blob/63cfb033de58a1436ca6311704ac0d6b4269fe99/components/esp_driver_touch_sens/hw_ver2/touch_version_specific.c#L124-L136>.
    #[cfg(esp32s2)]
    if scan_done && selected_pads() & (1 << 14) != 0 {
        let sens = SENS::regs();
        // Read the pad before the done bit, so that the done bit of an earlier pad never pairs
        // with pad 14.
        return sens.sar_touch_scan_status().read().touch_scan_curr().bits() == 14
            && sens
                .sar_touch_chn_st()
                .read()
                .touch_meas_done()
                .bit_is_set();
    }

    scan_done
}

fn start_fsm() {
    force_measurement_done();
    LPWR::regs()
        .touch_ctrl2()
        .modify(|_, w| w.touch_slp_timer_en().set_bit());
}

fn stop_fsm() {
    LPWR::regs().touch_ctrl2().modify(|_, w| {
        w.touch_start_en().clear_bit();
        w.touch_slp_timer_en().clear_bit()
    });
    force_measurement_done();
}

/// Ends the current measurement. The timer waits for the end of a measurement
/// before it starts the next one.
fn force_measurement_done() {
    let touch_ctrl2 = LPWR::regs().touch_ctrl2();
    touch_ctrl2.modify(|_, w| unsafe { w.touch_timer_force_done().bits(3) });
    touch_ctrl2.modify(|_, w| unsafe { w.touch_timer_force_done().bits(0) });
}
