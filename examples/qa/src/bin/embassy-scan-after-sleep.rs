//% FEATURES: esp-radio esp-radio/wifi esp-hal/unstable
//% CHIP_FILTER: wifi_driver_supported && sleep_driver_supported
//% ENV-IF(esp32c3 || esp32s3): ESP_HAL_CONFIG_KEEP_USB_SERIAL_JTAG_CONNECTED=false

#![no_std]
#![no_main]

extern crate alloc;

use embassy_executor::Spawner;
use esp_alloc;
use esp_backtrace as _;
use esp_bootloader_esp_idf::RECLAIMED_MEMORY_SIZE;
use esp_hal::{
    rtc_cntl::sleep::{LowPower, RtcSleepConfig},
    time::{Duration, Instant},
    timer::timg::TimerGroup,
};

esp_bootloader_esp_idf::esp_app_desc!();

#[esp_hal::main]
async fn main(_spawner: Spawner) {
    // Enable logging from the ESP_LOG environment variable (set at build time)
    // Example: ESP_LOG=warn,esp_rtos=trace,esp_radio=info
    let peripherals = esp_hal::init(esp_hal::Config::default());
    esp_log::init_uart!(peripherals);

    // Provide a heap for components that allocate (esp-rtos/esp-radio, etc.)
    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: RECLAIMED_MEMORY_SIZE);

    // Preempt scheduler (WiFi)
    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

    let delay = esp_hal::delay::Delay::new();
    delay.delay_millis(100);

    // Sleep for one second
    let mut lpwr = LowPower::new(peripherals.LPWR);
    lpwr.set_wakeup_deadline(Instant::now() + Duration::from_secs(1));

    log::info!("Start sleep");
    delay.delay_millis(100);

    lpwr.sleep_light(RtcSleepConfig::default());
    delay.delay_millis(100);

    log::info!("Done sleeping");

    // WiFi
    let mut controller =
        esp_radio::wifi::WifiController::new(peripherals.WIFI, Default::default()).unwrap();

    let res = controller
        .scan_async(&esp_radio::wifi::scan::ScanConfig::default())
        .await
        .unwrap();

    log::info!("Found {:?}", res);

    if res.len() == 0 {
        log::info!("No networks found - might indicate there is a problem");
    }

    log::info!("Test done");
}
