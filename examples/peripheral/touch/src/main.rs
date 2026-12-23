//! This example shows how to configure pins as touch pads.
//!
//! The touch pad readings for GPIO pins 2 and 4 are read twice a second.
//!
//! GPIO pins 2 and 4 must be connected to a touch pad (usually a larger copper
//! pad on a PCB).

//% CHIP_FILTER: touch_driver_supported

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::{
    delay::Delay,
    main,
    touch::{Config, Touch},
};

esp_bootloader_esp_idf::esp_app_desc!();

#[main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());

    esp_log::init_uart!(peripherals);

    let touch = Touch::new(peripherals.TOUCH, Config::default()).unwrap();
    let mut touch0 = touch.pad(peripherals.GPIO2);
    let mut touch1 = touch.pad(peripherals.GPIO4);

    let delay = Delay::new();

    loop {
        log::info!(
            "touch pad measurements: {} {}",
            touch0.read(),
            touch1.read()
        );
        delay.delay_millis(500);
    }
}
