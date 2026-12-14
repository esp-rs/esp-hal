//! embassy-usb device driver tests.
//!
//! Runs embassy's USB device test battery (`tests/usb-client` in the embassy repository) against
//! the USB OTG driver. The host side is embassy's `usb-server` (`tests/usb-server`): run it as root
//! on the Linux machine the board's USB OTG port is plugged into. USB/IP, for example usbipd-win
//! with WSL, drops zero-length OUT packets, so the bulk tests fail through it. The test prints "all
//! USB tests passed" when it is done.
//!
//! On the ESP32-S3, the USB OTG port is the connector that USB Serial/JTAG uses, so the log goes to
//! the UART.
//!
//! The test uses the FS port, except on the ESP32-S31, which only has the HS port. On the
//! ESP32-P4, build with `USB_PORT=hs` to test the HS port.
//!
//! The following wiring is assumed for the FS port:
//! - DP => GPIO20 (GPIO22 on ESP32-H4, GPIO27 on ESP32-P4)
//! - DM => GPIO19 (GPIO21 on ESP32-H4, GPIO26 on ESP32-P4)

//% CHIP_FILTER: usb_otg_driver_supported || usb_otg_hs_driver_supported

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use esp_backtrace as _;
use esp_hal::{
    timer::timg::TimerGroup,
    usb::otg::{
        Usb,
        embassy_usb_device::{Config, Driver},
    },
};
use usb_client::{Caps, DriverFactory};

esp_bootloader_esp_idf::esp_app_desc!();

cfg_select! {
    feature = "esp32s31" => {
        const HIGH_SPEED: bool = true;
    }
    feature = "esp32p4" => {
        const HIGH_SPEED: bool = match option_env!("USB_PORT") {
            Some(port) => matches!(port.as_bytes(), b"hs"),
            None => false,
        };
    }
    _ => {
        const HIGH_SPEED: bool = false;
    }
}

const CAPS: Caps = Caps {
    name: if HIGH_SPEED {
        "esp-hal-hs"
    } else {
        "esp-hal-fs"
    },
    high_speed: HIGH_SPEED,
    min_bulk_kbytes_per_sec: if HIGH_SPEED { 2000 } else { 500 },
    bulk_max_packet_size: None,
    interrupt_max_packet_size: 64,
    iso_max_packet_size: Some(if HIGH_SPEED { 512 } else { 192 }),
};

#[cfg(not(feature = "esp32s31"))]
mod fs {
    use esp_hal::peripherals::*;

    pub type UsbFs = USB_FS<'static>;

    cfg_select! {
        feature = "esp32h4" => {
            pub type Dp = GPIO22<'static>;
            pub type Dm = GPIO21<'static>;
        }
        feature = "esp32p4" => {
            pub type Dp = GPIO27<'static>;
            pub type Dm = GPIO26<'static>;
        }
        _ => {
            pub type Dp = GPIO20<'static>;
            pub type Dm = GPIO19<'static>;
        }
    }
}

struct Factory {
    #[cfg(not(feature = "esp32s31"))]
    fs: (fs::UsbFs, fs::Dp, fs::Dm),
    #[cfg(any(feature = "esp32p4", feature = "esp32s31"))]
    hs: esp_hal::peripherals::USB_HS<'static>,
    ep_out_buffer: [u8; 2048],
}

impl DriverFactory for Factory {
    type Driver<'a> = Driver<'a>;

    fn create(&mut self) -> Self::Driver<'_> {
        let usb = cfg_select! {
            feature = "esp32s31" => Usb::new_hs(self.hs.reborrow()),
            feature = "esp32p4" => {
                if HIGH_SPEED {
                    Usb::new_hs(self.hs.reborrow())
                } else {
                    Usb::new_fs(
                        self.fs.0.reborrow(),
                        self.fs.1.reborrow(),
                        self.fs.2.reborrow(),
                    )
                }
            }
            _ => Usb::new_fs(
                self.fs.0.reborrow(),
                self.fs.1.reborrow(),
                self.fs.2.reborrow(),
            ),
        };
        Driver::new(usb, &mut self.ep_out_buffer, Config::default())
    }
}

#[esp_hal::main]
async fn main(_spawner: Spawner) {
    let peripherals = esp_hal::init(esp_hal::Config::default());

    esp_log::init_uart!(peripherals);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

    let mut factory = Factory {
        #[cfg(not(feature = "esp32s31"))]
        fs: cfg_select! {
            feature = "esp32h4" => (peripherals.USB_FS, peripherals.GPIO22, peripherals.GPIO21),
            feature = "esp32p4" => (peripherals.USB_FS, peripherals.GPIO27, peripherals.GPIO26),
            _ => (peripherals.USB_FS, peripherals.GPIO20, peripherals.GPIO19),
        },
        #[cfg(any(feature = "esp32p4", feature = "esp32s31"))]
        hs: peripherals.USB_HS,
        ep_out_buffer: [0; 2048],
    };

    usb_client::run(&mut factory, &CAPS).await;

    core::future::pending().await
}
