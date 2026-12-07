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
//! # use esp_hal::touch::{Touch, TouchPad};
//! let touch = Touch::continuous_mode(peripherals.TOUCH, None);
//! let mut touchpad = TouchPad::new(peripherals.GPIO4, &touch);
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
    private::{Internal, Sealed},
};

/// Protects the selection of pads, which all [`TouchPad`]s share.
static PADS_LOCK: RawMutex = RawMutex::new();

/// A marker trait describing the mode the touch pad is set to.
pub trait TouchMode: Sealed {}

/// Marker struct for the touch peripherals continuous reading mode. In the
/// technical reference manual, this is referred to as "start FSM via timer".
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Continuous;

impl TouchMode for Continuous {}
impl Sealed for Continuous {}

/// Configurations for the touch pad driver
#[derive(Debug, Copy, Clone, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TouchConfig {
    /// Number of times a pad is charged and discharged in one measurement. More
    /// cycles give a finer but slower reading. Defaults to `500`
    pub charge_cycles: Option<u16>,
    /// Pause between measurements, in cycles of the slow clock. Defaults to
    /// `15`
    pub sleep_cycles: Option<u16>,
}

/// Marks a successfully initialized touch peripheral.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Touch<'d, Tm: TouchMode, Dm: DriverMode> {
    _inner: TOUCH<'d>,
    _touch_mode: PhantomData<Tm>,
    _mode: PhantomData<Dm>,
}

impl<'d> Touch<'d, Continuous, Blocking> {
    #[procmacros::doc_replace]
    /// Initializes the touch peripheral in continuous mode and returns this
    /// marker struct. Optionally accepts configuration options.
    ///
    /// # Examples
    ///
    /// ```rust, no_run
    /// # {before_snippet}
    /// # use esp_hal::touch::{Touch, TouchConfig};
    /// let touch_cfg = Some(TouchConfig {
    ///     charge_cycles: Some(1000),
    ///     ..Default::default()
    /// });
    /// let touch = Touch::continuous_mode(peripherals.TOUCH, touch_cfg);
    /// # {after_snippet}
    /// ```
    pub fn continuous_mode(touch_peripheral: TOUCH<'d>, config: Option<TouchConfig>) -> Self {
        let config = config.unwrap_or_default();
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

        rtccntl.touch_ctrl1().write(|w| unsafe {
            w.touch_meas_num().bits(config.charge_cycles.unwrap_or(500));
            w.touch_sleep_cycles()
                .bits(config.sleep_cycles.unwrap_or(15))
        });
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

        // No pads until `TouchPad::new` adds them.
        select_pads(0);
        // Select the raw measurement.
        SENS::regs().sar_touch_conf().modify(|_, w| unsafe {
            cfg_select! {
                esp32s2 => w.touch_data_sel().bits(0),
                _ => w.sar_touch_data_sel().bits(0),
            }
        });

        Self {
            _inner: touch_peripheral,
            _mode: PhantomData,
            _touch_mode: PhantomData,
        }
    }
}

/// A pin that is configured as a TouchPad.
///
/// Dropping this struct stops the measurements of the pad.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TouchPad<'t, P: TouchPin, Tm: TouchMode, Dm: DriverMode> {
    pin: P,
    _touch: PhantomData<&'t Touch<'t, Tm, Dm>>,
}

impl<'t, P: TouchPin, Tm: TouchMode, Dm: DriverMode> TouchPad<'t, P, Tm, Dm> {
    /// Creates a new instance of [`TouchPad`].
    ///
    /// This restarts the scan of all pads and waits for up to one scan.
    ///
    /// ## Parameters:
    /// - `pin`: The pin that gets configured as touch pad
    /// - `touch`: The [`Touch`] struct indicating that touch is configured.
    pub fn new(pin: P, _touch: &'t Touch<'t, Tm, Dm>) -> Self {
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

        Self {
            pin,
            _touch: PhantomData,
        }
    }

    /// Reads the latest measurement of the pad.
    ///
    /// A higher value means higher capacitance, thus indicating a touch event.
    ///
    /// Returns `None` if the pads have not been scanned yet since the last call
    /// to [`new`](Self::new).
    pub fn try_read(&mut self) -> Option<u32> {
        LPWR::regs()
            .int_raw()
            .read()
            .touch_scan_done()
            .bit_is_set()
            .then(|| {
                SENS::regs()
                    .sar_touch_status(self.pin.touch_nr(Internal) as usize - 1)
                    .read()
                    .data()
                    .bits()
            })
    }
}

impl<P: TouchPin, Tm: TouchMode, Dm: DriverMode> Drop for TouchPad<'_, P, Tm, Dm> {
    fn drop(&mut self) {
        PADS_LOCK.lock(|| {
            stop_fsm();

            let pads = selected_pads() & !(1 << self.pin.touch_nr(Internal));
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

impl<P: TouchPin, Tm: TouchMode> TouchPad<'_, P, Tm, Blocking> {
    /// Blocking read of the latest measurement of the pad.
    ///
    /// A higher value means higher capacitance, thus indicating a touch event.
    ///
    /// Only waits if the pads have not been scanned yet since the last call to
    /// [`new`](Self::new).
    pub fn read(&mut self) -> u32 {
        loop {
            if let Some(value) = self.try_read() {
                return value;
            }
        }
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
