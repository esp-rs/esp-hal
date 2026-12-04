//! Checks the serial test runner: logs a line and passes.
//!
//! Only on the chips where it passed on the CI runners. Not on ESP32: a JTAG adapter pulls MTDI
//! (GPIO12) high, so after a reset the ROM powers the flash at 1.8 V and can't boot. Not on
//! ESP32-C2 until https://github.com/esp-rs/esp-hal/issues/7029 is fixed.

//% CHIP_FILTER: esp32c6 || esp32s3
//% FEATURES: unstable serial-test

#![no_std]
#![no_main]

use esp_hal::main;

#[main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    hil_test::init_logger!(peripherals);

    defmt::info!("Hello from the serial test runner");
    hil_test::pass()
}
