//! # GPIO configuration module (ESP32)
//!
//! ## Overview
//!
//! The `GPIO` module provides functions and configurations for controlling the
//! `General Purpose Input/Output` pins on the `ESP32` chip. It configures pins
//! as inputs or outputs, sets their state, and reads their state.
//!
//! Let's get through the functionality and configurations provided by this GPIO
//! module:
//!   - `errata36(pin_num: u8, pull_up: bool, pull_down: bool)`:
//!       * Handles the configuration of pull-up and pull-down resistors for specific GPIO pins
//!   - `gpio` block:
//!       * Defines the pin configurations for various GPIO pins. Each line represents a pin and its
//!         associated options such as input/output mode, analog capability, and corresponding
//!         functions.
//!   - `analog` block:
//!       * Block defines the analog capabilities of various GPIO pins. Each line represents a pin
//!         and its associated options such as mux selection, function selection, and input enable.
//!   - `enum InputSignal`:
//!       * This enumeration defines input signals for the GPIO mux. Each input signal is assigned a
//!         specific value.
//!   - `enum OutputSignal`:
//!       * This enumeration defines output signals for the GPIO mux. Each output signal is assigned
//!         a specific value.
//!
//! This trait provides functions to read the interrupt status and NMI status
//! registers for both the `PRO CPU` and `APP CPU`. The implementation uses the
//! `gpio` peripheral to access the appropriate registers.

// Each SAR_TOUCH_THRESn register holds two touch pads, and the array starts at SAR_TOUCH_THRES1.
#[cfg(feature = "unstable")]
macro_rules! touch_thres_reg {
    ($regs:expr, $touch_num:tt) => {
        $regs.sar_touch_thres($touch_num / 2)
    };
}

#[cfg(feature = "unstable")]
#[rustfmt::skip]
macro_rules! touch_pad_reg {
    ($regs:expr, 0) => { $regs.touch_pad0() };
    ($regs:expr, 1) => { $regs.touch_pad1() };
    ($regs:expr, 2) => { $regs.touch_pad2() };
    ($regs:expr, 3) => { $regs.touch_pad3() };
    ($regs:expr, 4) => { $regs.touch_pad4() };
    ($regs:expr, 5) => { $regs.touch_pad5() };
    ($regs:expr, 6) => { $regs.touch_pad6() };
    ($regs:expr, 7) => { $regs.touch_pad7() };
    ($regs:expr, 8) => { $regs.touch_pad8() };
    ($regs:expr, 9) => { $regs.touch_pad9() };
}

#[cfg(feature = "unstable")]
#[rustfmt::skip]
macro_rules! touch_out_th_field {
    ($accessor:expr, 0) => { $accessor.touch_out_th0() };
    ($accessor:expr, 1) => { $accessor.touch_out_th1() };
    ($accessor:expr, 2) => { $accessor.touch_out_th0() };
    ($accessor:expr, 3) => { $accessor.touch_out_th1() };
    ($accessor:expr, 4) => { $accessor.touch_out_th0() };
    ($accessor:expr, 5) => { $accessor.touch_out_th1() };
    ($accessor:expr, 6) => { $accessor.touch_out_th0() };
    ($accessor:expr, 7) => { $accessor.touch_out_th1() };
    ($accessor:expr, 8) => { $accessor.touch_out_th0() };
    ($accessor:expr, 9) => { $accessor.touch_out_th1() };
}

/// Common functionality for all touch pads
macro_rules! touch {
    (
        $(
            ($touch_num:tt, $pin_peri:ident)
        )+
    ) => {
        $(
        #[instability::unstable]
        impl $crate::gpio::TouchPin for $crate::peripherals::$pin_peri<'_> {
            fn set_touch(&self, _: $crate::private::Internal) {
                use $crate::peripherals::{RTC_IO, SENS};

                let sens = SENS::regs();

                // Connect the pad to the RTC module, without output and pull resistors.
                self.set_analog_impl();

                touch_thres_reg!(sens, $touch_num).modify(|_, w| unsafe {
                    touch_out_th_field!(w, $touch_num).bits(
                        0b0 // Default: 0 for esp32 gets overridden later anyway.
                    )
                });

                touch_pad_reg!(RTC_IO::regs(), $touch_num).modify(|_, w| {
                    w.xpd().set_bit();
                    w.tie_opt().clear_bit()
                });
            }

            fn touch_nr(&self, _: $crate::private::Internal) -> u8 {
                $touch_num
            }
        })+
    };
}

touch! {
    // touch_nr, pin_nr
    (0, GPIO4)
    (1, GPIO0)
    (2, GPIO2)
    (3, GPIO15)
    (4, GPIO13)
    (5, GPIO12)
    (6, GPIO14)
    (7, GPIO27)
    // ESP32 swaps channels 8 and 9 in SENS/RTCIO (IDF `TOUCH_LL_CHAN_SWAP` /
    // `TOUCH_LL_BITS_SWAP`). The number here is that hardware index, not the IDF logical
    // channel: IDF `TOUCH_PAD_NUM8` is GPIO33 (hardware 9), `NUM9` is GPIO32 (hardware 8).
    // See https://github.com/espressif/esp-idf/blob/63cfb033de58a1436ca6311704ac0d6b4269fe99/components/esp_hal_touch_sens/esp32/include/hal/touch_sensor_ll.h#L35-L38.
    (8, GPIO32)
    (9, GPIO33)
}
