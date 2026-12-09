//! Embassy DHCP Example
//!
//!
//! Set SSID and PASSWORD env variable before running this example.
//!
//! This gets an IP address via DHCP and performs an HTTP GET request
//! using the reqwless HTTP client.
//!
//! The example also shows how to save power. Change these constants to compare:
//!
//! - `POWER_SAVE` selects the Wi-Fi modem power save mode. With power save, the radio is off
//!   between beacons.
//! - `LIGHT_SLEEP` lets the chip enter automatic light sleep when all tasks are idle. The chip
//!   sleeps only while the station is in power save.
//! - `CPU_POWERDOWN` lets light sleep power the CPU down, and retains its state in RAM. This saves
//!   more current, but it makes the sleep and the wake slower. Only the ESP32-C3, -C5, -C6, -C61,
//!   -S3 and -S31 support this. On other chips the constant has no effect.
//! - `MAC_BB_POWERDOWN` lets light sleep power the Wi-Fi MAC and baseband down, and retains their
//!   state in RAM. Only the ESP32-C3, -C5, -C6, -C61, -S3 and -S31 support this. On other chips the
//!   constant has no effect.
//! - `ENHANCED_LIGHT_SLEEP` lets the modem receive beacons while the CPU stays in light sleep. Only
//!   the ESP32-C5, -C6, -C61 and -S31 support this.
//!
//! While a USB host is connected to USB Serial/JTAG, the ESP32-C3 and ESP32-S3 do not enter light
//! sleep by default, so `LIGHT_SLEEP` saves no current there. Use the UART port, or pass a
//! configuration with `keep_usb_serial_jtag_connected` off to `sleep::configure_with`, to
//! measure the saving.

//% CHIP_FILTER: wifi_driver_supported

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_net::{
    Runner,
    StackResources,
    dns::DnsSocket,
    tcp::client::{TcpClient, TcpClientState},
};
use embassy_time::{Duration, Timer};
use esp_alloc as _;
use esp_backtrace as _;
use esp_hal::{clock::CpuClock, ram, rng::Rng, timer::timg::TimerGroup};
use esp_radio::wifi::{
    AuthenticationMethodConfig,
    Config,
    ControllerConfig,
    Interface,
    PowerSaveMode,
    WifiController,
    scan::ScanConfig,
    sta::StationConfig,
};
use reqwless::{
    client::HttpClient,
    request::{Method, RequestBuilder},
};

esp_bootloader_esp_idf::esp_app_desc!();

#[cfg(feature = "alloc-hooks")]
use enumset::EnumSet;
#[cfg(feature = "alloc-hooks")]
use esp_alloc::{EspHeap, MemoryCapability};

#[cfg(feature = "alloc-hooks")]
#[unsafe(no_mangle)]
unsafe extern "Rust" fn _esp_alloc_alloc(
    _heap: &EspHeap,
    _caps: EnumSet<MemoryCapability>,
    ptr: usize,
    size: usize,
) {
    log::info!("Allocated {} bytes: {:x}", size, ptr);
}

#[cfg(feature = "alloc-hooks")]
#[unsafe(no_mangle)]
unsafe extern "Rust" fn _esp_alloc_dealloc(_heap: &EspHeap, ptr: usize, size: usize) {
    log::info!("Deallocated {} bytes: {:x}", size, ptr);
}

// When you are okay with using a nightly compiler it's better to use https://docs.rs/static_cell/2.1.0/static_cell/macro.make_static.html
macro_rules! mk_static {
    ($t:ty,$val:expr) => {{
        static STATIC_CELL: static_cell::StaticCell<$t> = static_cell::StaticCell::new();
        #[deny(unused_attributes)]
        let x = STATIC_CELL.uninit().write(($val));
        x
    }};
}

const SSID: &str = env!("SSID");
const PASSWORD: &str = env!("PASSWORD");

/// The Wi-Fi modem power save mode. [`PowerSaveMode::None`] keeps the radio on and prevents
/// light-sleep.
const POWER_SAVE: PowerSaveMode = PowerSaveMode::Minimum;
/// Whether the chip enters automatic light sleep when all tasks are idle. Requires [`POWER_SAVE`]
/// to be enabled. The chip sleeps only while the station is in power save.
const LIGHT_SLEEP: bool = true;
/// Whether light sleep powers the CPU down. Requires [`LIGHT_SLEEP`] to be enabled.
const CPU_POWERDOWN: bool = true;
/// Whether light sleep powers the Wi-Fi MAC and baseband down. Requires [`LIGHT_SLEEP`] to be
/// enabled.
const MAC_BB_POWERDOWN: bool = true;
/// Whether the modem receives beacons while the CPU stays in light sleep. Requires
/// [`MAC_BB_POWERDOWN`] to be enabled.
#[cfg(any(
    feature = "esp32c5",
    feature = "esp32c6",
    feature = "esp32c61",
    feature = "esp32s31"
))]
const ENHANCED_LIGHT_SLEEP: bool = false;

// An example reads no chip capability, so this condition lists the chips that support CPU
// power-down.
cfg_select! {
    any(
        feature = "esp32c3",
        feature = "esp32c5",
        feature = "esp32c6",
        feature = "esp32c61",
        feature = "esp32s3",
        feature = "esp32s31",
    ) => {
        use esp_hal::rtc_cntl::CpuRetentionStorage;

        // The memory that the bootloader used is otherwise unused after boot.
        #[ram(reclaimed, unstable(zeroed))]
        static CPU_RETENTION_MEMORY: CpuRetentionStorage = CpuRetentionStorage::new();

        // Keeping the cache tags makes the wake faster, because the cache stays warm.
        #[cfg(feature = "esp32s3")]
        #[ram(reclaimed, unstable(zeroed))]
        static CACHE_TAGMEM: esp_hal::rtc_cntl::CacheTagRetentionStorage =
            esp_hal::rtc_cntl::CacheTagRetentionStorage::new();

        /// The reclaimed RAM that CPU power-down takes from the heap. The 16 bytes per buffer
        /// cover its alignment.
        const CPU_POWERDOWN_RAM: usize = size_of::<CpuRetentionStorage>()
            + 16
            + cfg_select! {
                feature = "esp32s3" => {
                    size_of::<esp_hal::rtc_cntl::CacheTagRetentionStorage>() + 16
                }
                _ => 0,
            };

        fn enable_cpu_powerdown(sleep: &mut esp_rtos::sleep::Sleep) {
            sleep
                .enable_cpu_powerdown(CPU_RETENTION_MEMORY.take())
                .unwrap();

            #[cfg(feature = "esp32s3")]
            sleep.keep_cache_tags(CACHE_TAGMEM.take()).unwrap();
        }
    }
    _ => {
        const CPU_POWERDOWN_RAM: usize = 0;

        fn enable_cpu_powerdown(_sleep: &mut esp_rtos::sleep::Sleep) {}
    }
}

cfg_select! {
    any(
        feature = "esp32c3",
        feature = "esp32c5",
        feature = "esp32c6",
        feature = "esp32c61",
        feature = "esp32s3",
        feature = "esp32s31",
    ) => {
        use esp_radio::wifi::{RetentionStorage, install_retention_memory};

        #[ram(reclaimed, unstable(zeroed))]
        static WIFI_RETENTION_MEMORY: RetentionStorage = RetentionStorage::new();

        /// The reclaimed RAM that MAC and baseband power-down takes from the heap. The 16 bytes
        /// cover its alignment.
        const MAC_BB_POWERDOWN_RAM: usize = size_of::<RetentionStorage>() + 16;

        fn enable_mac_bb_powerdown() {
            install_retention_memory(WIFI_RETENTION_MEMORY.take()).unwrap();
        }
    }
    _ => {
        const MAC_BB_POWERDOWN_RAM: usize = 0;

        fn enable_mac_bb_powerdown() {}
    }
}

/// The reclaimed RAM that the retention memories take from the heap.
const RETENTION_RAM: usize = CPU_POWERDOWN_RAM + MAC_BB_POWERDOWN_RAM;

#[esp_hal::main]
async fn main(spawner: Spawner) -> ! {
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    esp_log::init_uart!(peripherals);

    esp_alloc::heap_allocator!(#[ram(reclaimed)] size: esp_bootloader_esp_idf::RECLAIMED_MEMORY_SIZE - RETENTION_RAM);
    esp_alloc::heap_allocator!(size: 36 * 1024 + RETENTION_RAM);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    if LIGHT_SLEEP {
        let mut sleep = esp_rtos::sleep::configure(peripherals.LPWR);
        if CPU_POWERDOWN {
            enable_cpu_powerdown(&mut sleep);
        }
        if MAC_BB_POWERDOWN {
            enable_mac_bb_powerdown();
        }
        esp_rtos::start_with_idle_hook(timg0.timer0, sleep.light_sleep_hook);
    } else {
        esp_rtos::start(timg0.timer0);
    }

    let station_config = Config::Station(
        StationConfig::default()
            .with_ssid(SSID.try_into().unwrap())
            .with_authentication(AuthenticationMethodConfig::Wpa2Personal(
                PASSWORD.try_into().unwrap(),
            )),
    );

    log::info!("Starting wifi");
    let wifi_interface = esp_radio::wifi::Interface::station();
    let controller_config = ControllerConfig::default().with_initial_config(station_config);
    #[cfg(any(
        feature = "esp32c5",
        feature = "esp32c6",
        feature = "esp32c61",
        feature = "esp32s31"
    ))]
    let controller_config = controller_config.with_enhanced_light_sleep(ENHANCED_LIGHT_SLEEP);
    let mut controller =
        esp_radio::wifi::WifiController::new(peripherals.WIFI, controller_config).unwrap();
    controller.set_power_saving(POWER_SAVE).unwrap();
    log::info!("Wifi configured and started!");

    let config = embassy_net::Config::dhcpv4(Default::default());

    let rng = Rng::new();
    let seed = (rng.random() as u64) << 32 | rng.random() as u64;

    // Init network stack
    let (stack, runner) = embassy_net::new(
        wifi_interface,
        config,
        mk_static!(StackResources<3>, StackResources::<3>::new()),
        seed,
    );

    log::info!("Scan");
    let scan_config = ScanConfig::default().with_max(10);
    let result = controller.scan_async(&scan_config).await.unwrap();
    for ap in result {
        log::info!("{:?}", ap);
    }

    spawner.spawn(connection(controller).unwrap());
    spawner.spawn(net_task(runner).unwrap());

    stack.wait_config_up().await;

    if let Some(config) = stack.config_v4() {
        log::info!("Got IP: {}", config.address);
    }

    // Init HTTP client
    let tcp_client = TcpClient::new(
        stack,
        mk_static!(
            TcpClientState<1, 1500, 1500>,
            TcpClientState::<1, 1500, 1500>::new()
        ),
    );
    let dns_client = DnsSocket::new(stack);

    loop {
        Timer::after(Duration::from_millis(1000)).await;

        let mut client = HttpClient::new(&tcp_client, &dns_client);
        let mut rx_buf = [0u8; 4096];

        let builder = client
            .request(Method::GET, "http://httpbin.org/get?hello=Hello+esp-hal")
            .await
            .unwrap();

        let mut builder = builder.headers(&[("Host", "httpbin.org"), ("Connection", "close")]);

        let response = builder.send(&mut rx_buf).await.unwrap();

        match response.body().read_to_end().await {
            Ok(data) => {
                if let Ok(st) = core::str::from_utf8(data) {
                    log::info!("Body: {}", st);
                }
            }
            Err(e) => log::info!("Body error: {:?}", e),
        }
        Timer::after(Duration::from_millis(10000)).await;
    }
}

#[embassy_executor::task]
async fn connection(mut controller: WifiController<'static>) {
    log::info!("start connection task");

    loop {
        log::info!("About to connect...");

        match controller.connect_async().await {
            Ok(info) => {
                log::info!("Wifi connected to {:?}", info);

                // wait until we're no longer connected
                let info = controller.wait_for_disconnect_async().await.ok();
                log::info!("Disconnected: {:?}", info);
            }
            Err(e) => {
                log::info!("Failed to connect to wifi: {e:?}");
            }
        }

        Timer::after(Duration::from_millis(5000)).await
    }
}

#[embassy_executor::task]
async fn net_task(mut runner: Runner<'static, Interface>) {
    runner.run().await
}
