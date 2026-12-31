//! Demonstrates entering/waking from deep sleep with timer, when the WiFi radio is enabled.

//% FEATURES: esp-radio esp-radio/wifi esp-hal/unstable esp-radio/unstable
//% CHIP_FILTER: sleep_driver_supported && wifi_driver_supported

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use esp_backtrace as _;
use esp_bootloader_esp_idf::RECLAIMED_MEMORY_SIZE;
use esp_hal::{
    delay::Delay,
    main,
    rtc_cntl::{
        SocResetReason,
        reset_reason,
        sleep::{LowPower, RtcSleepConfig},
        wakeup_cause,
    },
    system::Cpu,
    time::{Duration, Instant},
    timer::timg::TimerGroup,
};
use esp_radio::wifi::{
    self,
    AuthenticationMethodConfig,
    ControllerConfig,
    Interface,
    WifiController,
    scan::ScanConfig,
    sta::StationConfig,
};

esp_bootloader_esp_idf::esp_app_desc!();

#[main]
async fn main(_spawner: Spawner) -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    esp_log::init_uart!(peripherals);

    esp_alloc::heap_allocator!(#[esp_bootloader_esp_idf::reclaimed] size: RECLAIMED_MEMORY_SIZE);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

    let delay = Delay::new();
    let mut lpwr = LowPower::new(peripherals.LPWR);

    log::info!("up and running!");
    let reason = reset_reason(Cpu::ProCpu).unwrap_or(SocResetReason::ChipPowerOn);
    log::info!("reset reason: {:?}", reason);
    let wake_reason = wakeup_cause();
    log::info!("wake reason: {:?}", wake_reason);

    log::info!("Starting wifi");

    let station_config = wifi::Config::Station(
        StationConfig::default()
            .with_ssid("FakeNetwork".try_into().unwrap())
            .with_authentication(AuthenticationMethodConfig::Wpa2Personal(
                "password".try_into().unwrap(),
            )),
    );
    let _wifi_interface = Interface::station();
    let mut controller = WifiController::new(
        peripherals.WIFI,
        ControllerConfig::default().with_initial_config(station_config),
    )
    .unwrap();

    log::info!("Scan");
    let scan_config = ScanConfig::default().with_max(10);
    let result = controller.scan_async(&scan_config).await.unwrap();
    for ap in result {
        log::info!("{:?}", ap);
    }

    log::info!("Wifi configured and started!");

    // The deadline is absolute, so the delay below does not shorten the sleep.
    lpwr.set_wakeup_deadline(Instant::now() + Duration::from_secs(5));

    log::info!("sleeping!");
    delay.delay_millis(100);
    lpwr.sleep_deep(RtcSleepConfig::deep());
}
