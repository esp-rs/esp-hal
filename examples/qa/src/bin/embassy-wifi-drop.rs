//! Check that trying to send after drop doesn't crash

//% FEATURES: esp-radio esp-radio/wifi esp-radio/unstable esp-hal/unstable
//% CHIP_FILTER: wifi_driver_supported

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use esp_alloc as _;
use esp_backtrace as _;
use esp_bootloader_esp_idf::RECLAIMED_MEMORY_SIZE;
use esp_hal::{clock::CpuClock, timer::timg::TimerGroup};
use esp_radio::wifi::{AuthenticationMethodConfig, Config, ControllerConfig, sta::StationConfig};

esp_bootloader_esp_idf::esp_app_desc!();

const SSID: &str = env!("SSID");
const PASSWORD: &str = env!("PASSWORD");

#[esp_hal::main]
async fn main(_spawner: Spawner) {
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);
    esp_log::init_uart!(peripherals);

    esp_alloc::heap_allocator!(size: 32 * 1024);
    // add some more RAM
    esp_alloc::heap_allocator!(#[esp_bootloader_esp_idf::reclaimed] size: RECLAIMED_MEMORY_SIZE);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

    let mut wifi = peripherals.WIFI;
    {
        let station_config = Config::Station(
            StationConfig::default()
                .with_ssid(SSID.try_into().unwrap())
                .with_authentication(AuthenticationMethodConfig::Wpa2Personal(
                    PASSWORD.try_into().unwrap(),
                )),
        );

        let mut wifi_interface = esp_radio::wifi::Interface::station();
        let mut controller = esp_radio::wifi::WifiController::new(
            wifi.reborrow(),
            ControllerConfig::default().with_initial_config(station_config),
        )
        .unwrap();

        let token = wifi_interface.transmit();
        assert!(matches!(token, None));

        controller.connect_async().await.unwrap();

        let token = wifi_interface.transmit();

        log::info!("got token {}", token.is_some());

        core::mem::drop(controller);

        if let Some(token) = token {
            token.consume_token(10, |tx| tx.fill(0));
            log::info!("survived consumer_token");
        } else {
            log::info!("no token");
        }

        let token = wifi_interface.transmit();
        assert!(matches!(token, None));
    }

    {
        let station_config = Config::Station(
            StationConfig::default()
                .with_ssid(SSID.try_into().unwrap())
                .with_authentication(AuthenticationMethodConfig::Wpa2Personal(
                    PASSWORD.try_into().unwrap(),
                )),
        );

        let mut wifi_interface = esp_radio::wifi::Interface::station();
        let mut controller = esp_radio::wifi::WifiController::new(
            wifi.reborrow(),
            ControllerConfig::default().with_initial_config(station_config),
        )
        .unwrap();
        controller.connect_async().await.unwrap();

        let token = wifi_interface.transmit();

        log::info!("got token {}", token.is_some());

        if let Some(token) = token {
            token.consume_token(10, |tx| tx.fill(0));
            log::info!("tx done");
        } else {
            log::info!("no token");
        }
    }

    log::info!("Done");
}
