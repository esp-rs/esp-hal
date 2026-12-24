//! This example stress-tests esp-radio and esp-rtos's ability to deal with repeatedly
//! disconnecting and reconnecting to networks.

//% CHIP_FILTER: wifi_driver_supported
//% FEATURES: esp-radio esp-radio/wifi

#![no_std]
#![no_main]

extern crate alloc;

use embassy_executor::Spawner;
use embassy_time::{Duration, Timer, WithTimeout};
use esp_backtrace as _;
use esp_bootloader_esp_idf::RECLAIMED_MEMORY_SIZE;
use esp_hal::{
    Config as EspConfig,
    clock::CpuClock,
    init as initialize_esp_hal,
    timer::timg::TimerGroup,
};
use esp_radio::wifi::{
    AuthenticationMethod,
    AuthenticationMethodConfig,
    Config,
    scan::{ScanConfig, ScanTypeConfig},
    sta::StationConfig,
};

esp_bootloader_esp_idf::esp_app_desc!();

const SSID: &str = env!("SSID");
const PASSWORD: &str = env!("PASSWORD");

#[esp_hal::main]
async fn main(_spawner: Spawner) {
    let mut peripherals = initialize_esp_hal(EspConfig::default().with_cpu_clock(CpuClock::max()));
    esp_log::init_uart!(peripherals);

    // only have one memory region to make it easier to spot leaks
    esp_alloc::heap_allocator!(#[esp_bootloader_esp_idf::reclaimed] size: RECLAIMED_MEMORY_SIZE);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

    let mut i = 0;
    loop {
        log::info!("{}", esp_alloc::HEAP.stats());

        i += 1;
        log::info!(
            "==================================CONNECTION ATTEMPT=================================="
        );
        log::info!(
            "===========================================#{}=========================================",
            i
        );

        log::info!("Wifi stack setup (STA)");
        let mut controller =
            esp_radio::wifi::WifiController::new(peripherals.WIFI.reborrow(), Default::default())
                .unwrap();

        {
            log::info!("Connecting to WiFi SSID: {}", SSID);
            let scan_config = ScanConfig::default()
                .with_ssid(SSID.try_into().unwrap())
                .with_scan_type(ScanTypeConfig::Active {
                    min: esp_hal::time::Duration::from_millis(50),
                    max: esp_hal::time::Duration::from_millis(200),
                });
            log::info!("Scanning for WiFi networks");
            let aps = controller
                .scan_async(&scan_config)
                .with_timeout(Duration::from_secs(5))
                .await;
            if aps.is_err() {
                log::info!("Failed to scan wifi networks, timeout hit!");
                Timer::after(Duration::from_secs(2)).await;
                continue;
            }

            let mut aps = aps.unwrap().unwrap();
            log::info!("Found {} access points", aps.len());
            if aps.is_empty() {
                log::info!("No access points found.");
                Timer::after(Duration::from_secs(2)).await;
                continue;
            }
            aps.sort_by(|x, y| y.signal_strength.cmp(&x.signal_strength));
            let best_one = aps.first().unwrap();
            log::info!("Best AP found: {:?}", best_one);
            log::info!("Connecting to WiFi SSID: {}", SSID);

            let station_config = Config::Station(
                StationConfig::default()
                    .with_ssid(best_one.ssid)
                    .with_bssid(best_one.bssid)
                    .with_authentication(match best_one.auth_method {
                        Some(AuthenticationMethod::Wpa) => {
                            AuthenticationMethodConfig::Wpa(PASSWORD.try_into().unwrap())
                        }
                        Some(AuthenticationMethod::Wpa2Personal) => {
                            AuthenticationMethodConfig::Wpa2Personal(PASSWORD.try_into().unwrap())
                        }
                        Some(AuthenticationMethod::WpaWpa2Personal) => {
                            AuthenticationMethodConfig::WpaWpa2Personal(
                                PASSWORD.try_into().unwrap(),
                            )
                        }
                        Some(AuthenticationMethod::None) => AuthenticationMethodConfig::Open,
                        _ => {
                            panic!(
                                "Unsupported authentication method: {:?}",
                                best_one.auth_method
                            );
                        }
                    })
                    .with_channel(best_one.channel),
            );
            controller.set_config(&station_config).unwrap();

            let err = controller
                .connect_async()
                .with_timeout(Duration::from_secs(10))
                .await;

            if err.is_err() {
                log::info!("Failed to connect to Wifi, timeout hit!");
                Timer::after(Duration::from_secs(2)).await;
                continue;
            }
            let err = err.unwrap();
            if err.is_err() {
                log::info!("Failed to connect to WiFi: {:?}", err);
                Timer::after(Duration::from_secs(2)).await;
            } else {
                log::info!("Connect OK");
            }
        }
    }
}
