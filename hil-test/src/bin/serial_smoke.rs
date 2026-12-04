//! Checks the serial test runner: the test only logs a line and reports a pass.
//!
//! Only on the chips where the runner has worked on the CI runners. Never on ESP32: a JTAG adapter
//! pulls MTDI (GPIO12) high, so after the reset of the runner the ROM powers the flash at 1.8 V and
//! can't boot. Not on ESP32-C2 until https://github.com/esp-rs/esp-hal/issues/7029 is fixed:
//! espflash reads a 26 MHz ESP32-C2 at 74880 baud, and the logger sends at 115200.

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
