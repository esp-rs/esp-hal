#![cfg_attr(
    all(docsrs, not(not_really_docsrs)),
    doc = "<div style='padding:30px;background:#810;color:#fff;text-align:center;'><p>You might want to <a href='https://docs.espressif.com/projects/rust/'>browse the <code>esp-radio</code> documentation on the esp-rs website</a> instead.</p><p>The documentation here on <a href='https://docs.rs'>docs.rs</a> is built for a single chip only (ESP32-C3, in particular), while on the esp-rs website you can select your exact chip from the list of supported devices. Available peripherals and their APIs might change depending on the chip.</p></div>\n\n<br/>\n\n"
)]
//! # Wireless support for Espressif ESP32 devices.
//!
//! This documentation is built for the
#![doc = concat!("**", chip_pretty!(), "**")]
//! . Please ensure you are reading the correct [documentation] for your target
//! device.
//!
//! ## Overview
#![doc = cfg_select! {
    all(
        wifi_driver_supported,
        bt_driver_supported,
        ieee802154_driver_supported
    ) => {
        "esp-radio provides Wi-Fi, Bluetooth Low Energy (BLE), ESP-NOW, and IEEE 802.15.4 \
         drivers for Espressif microcontrollers."
    }
    all(wifi_driver_supported, bt_driver_supported) => {
        "esp-radio provides Wi-Fi, Bluetooth Low Energy (BLE), and ESP-NOW drivers for \
         Espressif microcontrollers."
    }
    wifi_driver_supported => {
        "esp-radio provides Wi-Fi and ESP-NOW drivers for Espressif microcontrollers."
    }
    all(bt_driver_supported, ieee802154_driver_supported) => {
        "esp-radio provides Bluetooth Low Energy (BLE) and IEEE 802.15.4 drivers for \
         Espressif microcontrollers."
    }
    bt_driver_supported => {
        "esp-radio provides Bluetooth Low Energy (BLE) drivers for Espressif microcontrollers."
    }
    _ => ""
}]
//! It builds on top of [esp-hal] and vendor binary blobs to provide wireless connectivity in a
//! `no_std` environment.
#![doc = ""]
#![doc = cfg_select! {
    all(wifi_driver_supported, bt_driver_supported) => {
        "Wi-Fi and BLE require a dynamic memory allocator and a preemptive task scheduler at \
         runtime."
    }
    wifi_driver_supported => {
        "Wi-Fi requires a dynamic memory allocator and a preemptive task scheduler at runtime."
    }
    bt_driver_supported => {
        "BLE requires a dynamic memory allocator and a preemptive task scheduler at runtime."
    }
    _ => ""
}]
//! [`esp-alloc`] and [`esp-rtos`] are recommended for this, though any allocator or RTOS
//! (such as Ariel OS) that implements the required interfaces can be used.
#![doc = ""]
#![cfg_attr(
    ieee802154_driver_supported,
    doc = "<div class=\"warning\"><b>Hint:</b> The scheduler is not required for IEEE 802.15.4 \
           by itself. A build that also includes Wi-Fi or BLE must start the scheduler before \
           the IEEE 802.15.4 driver.</div>\n\n"
)]
//! Drivers that do not currently have a stable API are marked as `unstable` in
//! the documentation. Enabling the `unstable` feature on `esp-radio` requires
//! enabling the `unstable` feature on `esp-hal` in the final binary crate.
//!
//! ### Quick start
//!
//! ```rust, no_run
#![doc = esp_hal::before_snippet!()]
//! use esp_hal::interrupt::software::SoftwareInterrupt;
//! use esp_hal::ram;
//! use esp_hal::timer::timg::TimerGroup;
//!
//! esp_alloc::heap_allocator!(#[ram(reclaimed)] size: 64 * 1024);
//! esp_alloc::heap_allocator!(size: 36 * 1024);
//!
//! let timg0 = TimerGroup::new(peripherals.TIMG0);
//!
//! // THIS IS IMPORTANT FOR WIFI AND BLE: You MUST start the scheduler
//! // before initializing the radio!
//! esp_rtos::start(timg0.timer0);
#![cfg_attr(
    wifi_driver_supported,
    doc = r#"

if let Ok(controller) = esp_radio::wifi::WifiController::new(
    peripherals.WIFI,
    Default::default(),
) {}
"#
)]
#![cfg_attr(
    all(bt_driver_supported, not(wifi_driver_supported)),
    doc = r#"

# use esp_radio::ble::controller::BleConnector;
if let Ok(controller) = BleConnector::new(peripherals.BT, Default::default()) {}
"#
)]
#![doc = esp_hal::after_snippet!()]
//! ```
//! ```toml
//! [dependencies.esp-radio]
//! # A supported chip needs to be specified, as well as specific use-case features
#![cfg_attr(wifi_driver_supported, doc = concat!(r#"features = [""#, chip!(), r#"", "wifi", "esp-now", "esp-alloc"]"#))]
#![cfg_attr(not(wifi_driver_supported), doc = concat!(r#"features = [""#, chip!(), r#"", "ble", "esp-alloc"]"#))]
//! [dependencies.esp-rtos]
#![doc = concat!(r#"features = [""#, chip!(), r#"", "esp-radio", "esp-alloc"]"#)]
//! [dependencies.esp-alloc]
#![doc = concat!(r#"features = [""#, chip!(), r#""]"#)]
//! ```
//! 
//! ## Examples
//!
//! We have a number of [examples] in the esp-hal repository. We use
//! an [xtask] to automate the building, running, and testing of code and
//! examples within esp-hal.
//!
//! Invoke the following command in the root of the esp-hal repository to get
//! started:
//! ```bash
//! cargo xtask help
//! ```
//! 
//! We have a [book] that explains the full esp-hal ecosystem
//! and how to get started, and a [training] that covers some common
//! scenarios with examples.
//!
//! ## Optimization level
//!
//! The radio blobs require optimization level 2 or 3 to function correctly.
//! Without it, Wi-Fi may fail to connect and BLE may fail to advertise.
//!
//! To apply this only to esp-radio in debug builds, add to your `Cargo.toml`:
//! ```toml
//! [profile.dev.package.esp-radio]
//! opt-level = 3
//! ```
//! 
//! ## Heap size
//!
//! The radio drivers allocate most of their buffers at runtime from the same heap as the rest of
//! the application. With [`esp-alloc`] this is the global heap.
#![cfg_attr(
    soc_has_psram,
    doc = "Allocations that require internal memory use only the internal-memory regions of the \
           heap. Other allocations use the first region with available space, which can be PSRAM."
)]
#![cfg_attr(
    all(soc_has_psram, wifi_driver_supported),
    doc = "Wi-Fi data buffers require internal memory. Adding PSRAM to the heap does not reduce \
           the internal memory that Wi-Fi requires at peak load."
)]
#![doc = cfg_select! {
    all(wifi_driver_supported, bt_driver_supported) => {
        "Radio memory usage is not constant. A Wi-Fi transmit burst or a burst of BLE traffic \
         can temporarily require significantly more buffers than when idle."
    }
    wifi_driver_supported => {
        "Radio memory usage is not constant. A Wi-Fi transmit burst can temporarily require \
         significantly more buffers than when idle."
    }
    bt_driver_supported => {
        "Radio memory usage is not constant. A burst of BLE traffic can temporarily require \
         significantly more buffers than when idle."
    }
    _ => ""
}]
//!
#![cfg_attr(
    bt_driver_supported,
    doc = "When an allocation fails, BLE panics with an `out of memory` message that reports the \
           free internal heap. The driver cannot drop the packet and continue, because losing an \
           HCI packet leaves the host and controller out of synchronization until a reboot.\n\n"
)]
//! The heap must be sized for the peak usage of all components that allocate from it
//! simultaneously: the radio drivers and the application. No single size fits every application,
//! because peak memory consumption depends on the enabled radios, their configuration, network
//! traffic, and application allocations. Peak usage can be measured under realistic load using
//! the `internal-heap-stats` feature of [`esp-alloc`]. Applications must reserve additional
//! headroom above the measured peak.
#![cfg_attr(
    all(wifi_driver_supported, feature = "wifi"),
    doc = concat!(
        "\n\n",
        "Peak Wi-Fi memory consumption increases with the dynamic RX and TX buffer counts in ",
        "[`wifi::ControllerConfig`]. The ",
        "[Wi-Fi buffer usage](https://docs.espressif.com/projects/esp-idf/en/latest/",
        chip!(),
        "/api-guides/wifi-driver/wifi-performance-and-power-save.html#wifi-buffer-usage) ",
        "section of the ESP-IDF documentation explains how to estimate it."
    )
)]
#![cfg_attr(
    all(wifi_driver_supported, feature = "wifi"),
    doc = concat!(
        "\n\nBy default, the parts of the Wi-Fi driver that matter most for throughput run from ",
        "RAM. Setting esp-hal's `ESP_HAL_CONFIG_PLACE_WIFI_FAST_PATH_IN_FLASH` to `true` keeps ",
        "them in flash, ",
        cfg_select! {
            esp32 => {
                "which frees RAM for code. The heap and the stack do not gain from it, as they \
                 use a separate RAM for data. "
            }
            _ => "which leaves more RAM for the heap and the stack. "
        },
        "The cost is lower Wi-Fi throughput.\n\n"
    )
)]
//! ## Disabling logging
//!
//! `esp-radio` contains trace-level logging statements that may impact
//! performance. To disable them, use the `log` crate's compile-time
//! [filters](https://docs.rs/log/latest/log/#compile-time-filters) and set
//! `release_max_level_off`.
//!
//! [documentation]: https://docs.espressif.com/projects/rust/esp-radio/latest/
//! [esp-hal]: https://docs.espressif.com/projects/rust/esp-hal/latest/
//! [`esp-alloc`]: https://docs.espressif.com/projects/rust/esp-alloc/latest/
//! [`esp-rtos`]: https://docs.espressif.com/projects/rust/esp-rtos/latest/
//! [examples]: https://github.com/esp-rs/esp-hal/tree/main/examples
//! [xtask]: https://github.com/matklad/cargo-xtask
//! [book]: https://docs.espressif.com/projects/rust/book/
//! [training]: https://docs.espressif.com/projects/rust/no_std-training/
#![cfg_attr(
    multi_core,
    doc = concat!(
        "## Running on the second core",
        "\n\n",
        "BLE and Wi-Fi can also be run on the second core.",
        "\n\n",
        "`esp_radio::init` is recommended to be called on the first core. The tasks ",
        "created by `esp-radio` are pinned to the first core.",
        "\n\n",
        "It's also important to allocate adequate stack for the second core; in many ",
        "cases 8kB is not enough, and 16kB or more may be required depending on your ",
        "use case. Failing to allocate adequate stack may result in strange behaviour, ",
        "such as your application silently failing at some point during execution."
    )
)]
//! ## Feature flags
//!
//! Note that not all features are available on every MCU. For example, `ble`
//! (and thus, `coex`) is not available on ESP32-S2.
//!
//! When using the `dump_packets` config you can use the extcap in
//! `extras/esp-wifishark` to analyze the frames in Wireshark.
//! For more information see
//! [extras/esp-wifishark/README.md](../extras/esp-wifishark/README.md)
#![doc = document_features::document_features!(feature_label = r#"<span class="stab portability"><code>{feature}</code></span>"#)]
//! ## Additional configuration
//!
//! We've exposed some configuration options that don't fit into cargo
//! features. These can be set via environment variables, or via cargo's `[env]`
//! section inside `.cargo/config.toml`. Below is a table of tunable parameters
//! for this crate:
#![doc = ""]
#![doc = include_str!(concat!(env!("OUT_DIR"), "/esp_radio_config_table.md"))]
#![doc(html_logo_url = "https://docs.espressif.com/projects/rust/esp-rs-grey-bg.svg")]
#![no_std]
#![deny(missing_docs, rust_2018_idioms, rustdoc::all)]
#![cfg_attr(
    not(any(feature = "wifi", feature = "ble")),
    allow(
        unused,
        reason = "There are a number of places where code is needed for either wifi or ble,
        and cfg-ing them out would make the code less readable just to avoid warnings in the
        less common case. Truly unused code will be flagged by the check that enables either
        ble or wifi."
    )
)]
#![cfg_attr(docsrs, feature(doc_cfg, custom_inner_attributes, proc_macro_hygiene))]

#[macro_use]
extern crate esp_metadata_generated;

extern crate alloc;

// These modules rely on `#[macro_use]` so they must be the first ones declared
mod coex_utils;
mod fmt;
pub(crate) mod reg_access;

use esp_hal as hal;
#[instability::unstable]
pub use esp_phy::CalibrationResult;
use esp_radio_rtos_driver as preempt;
#[cfg(any(feature = "wifi", all(feature = "ble", supports_modem_power_down)))]
use hal::{after_snippet, before_snippet};
use sys::include::esp_phy_calibration_data_t;
pub(crate) mod sys {
    #[cfg(esp32)]
    pub use esp_wifi_sys_esp32::*;
    #[cfg(esp32c2)]
    pub use esp_wifi_sys_esp32c2::*;
    #[cfg(esp32c3)]
    pub use esp_wifi_sys_esp32c3::*;
    #[cfg(esp32c5)]
    pub use esp_wifi_sys_esp32c5::*;
    #[cfg(esp32c6)]
    pub use esp_wifi_sys_esp32c6::*;
    #[cfg(esp32c61)]
    pub use esp_wifi_sys_esp32c61::*;
    #[cfg(esp32h2)]
    pub use esp_wifi_sys_esp32h2::*;
    #[cfg(esp32h4)]
    pub use esp_wifi_sys_esp32h4::*;
    #[cfg(esp32s2)]
    pub use esp_wifi_sys_esp32s2::*;
    #[cfg(esp32s3)]
    pub use esp_wifi_sys_esp32s3::*;
    #[cfg(esp32s31)]
    pub use esp_wifi_sys_esp32s31::*;
}

use crate::refcount::Refcount;
#[cfg(feature = "wifi")]
use crate::wifi::WifiError;

// can't use instability on inline module definitions, see https://github.com/rust-lang/rust/issues/54727
#[doc(hidden)]
macro_rules! unstable_module {
    ($(
        $(#[$meta:meta])*
        pub mod $module:ident;
    )*) => {
        $(
            $(#[$meta])*
            #[cfg(feature = "unstable")]
            #[cfg_attr(docsrs, doc(cfg(feature = "unstable")))]
            pub mod $module;

            $(#[$meta])*
            #[cfg(not(feature = "unstable"))]
            #[cfg_attr(docsrs, doc(cfg(feature = "unstable")))]
            #[allow(unused)]
            pub(crate) mod $module;
        )*
    };
}

mod asynch;
mod compat;
#[cfg(any(esp32h4, esp32s31))]
mod compiler_rt_abi;
mod interrupt_dispatch;
#[cfg(all(
    supports_modem_power_down,
    feature = "unstable",
    any(feature = "ble", feature = "wifi", feature = "ieee802154"),
))]
mod modem_power;
mod radio_clocks;
mod refcount;
mod time;

#[cfg(feature = "wifi")]
pub mod wifi;

unstable_module! {
    #[cfg(feature = "esp-now")]
    #[cfg_attr(docsrs, doc(cfg(feature = "esp-now")))]
    pub mod esp_now;
    #[cfg(feature = "ble")]
    #[cfg_attr(docsrs, doc(cfg(feature = "ble")))]
    pub mod ble;
    #[cfg(feature = "ieee802154")]
    #[cfg_attr(docsrs, doc(cfg(feature = "ieee802154")))]
    pub mod ieee802154;
}

pub(crate) mod common_adapter;

// this is just to verify that we use the correct defaults in `build.rs`
#[allow(clippy::assertions_on_constants)] // TODO: try assert_eq once it's usable in const context
const _: () = {
    #[cfg(wifi_driver_supported)]
    {
        core::assert!(sys::include::CONFIG_ESP_WIFI_STATIC_RX_BUFFER_NUM == 10);
        core::assert!(sys::include::CONFIG_ESP_WIFI_DYNAMIC_RX_BUFFER_NUM == 32);
        core::assert!(sys::include::WIFI_STATIC_TX_BUFFER_NUM == 0);
        core::assert!(sys::include::CONFIG_ESP_WIFI_DYNAMIC_TX_BUFFER_NUM == 32);
        core::assert!(sys::include::CONFIG_ESP_WIFI_AMPDU_RX_ENABLED == 1);
        core::assert!(sys::include::CONFIG_ESP_WIFI_AMPDU_TX_ENABLED == 1);
        core::assert!(sys::include::WIFI_AMSDU_TX_ENABLED == 0);
        core::assert!(sys::include::CONFIG_ESP32_WIFI_RX_BA_WIN == 6);
    };
};

#[procmacros::doc_replace]
/// Initialize for using Wi-Fi and or BLE.
///
/// Wi-Fi and BLE require a preemptive scheduler to be present. Without one, the underlying firmware
/// can't operate. The scheduler must implement the interfaces in the `esp-radio-rtos-driver`
/// crate. If you are using an embedded RTOS like Ariel OS, it needs to provide an appropriate
/// implementation.
///
/// If you are not using an embedded RTOS, use the `esp-rtos` crate which provides the
/// necessary functionality.
///
/// Make sure to **not** call this function while interrupts are disabled.
///
/// ## Errors
///
/// - The function may return an error if the scheduler is not initialized.
#[cfg_attr(
    esp32,
    doc = " - The function may return an error if ADC2 is already in use."
)]
/// - The function may return an error if interrupts are disabled.
/// - The function may return an error if initializing the underlying driver fails.
pub(crate) fn init() {
    esp_hal::if_unstable_hal! {
        #[cfg(esp32)]
        if hal::analog::adc::try_claim_adc2(unsafe { hal::Internal::conjure() }).is_err() {
            panic!(
                "ADC2 is currently in use by esp-hal, but esp-radio requires it for Wi-Fi operation."
            );
        }
    }

    if !preempt::initialized() {
        panic!("The scheduler must be initialized before initializing the radio.");
    }

    // A minimum clock of 80MHz is required to operate Wi-Fi module.
    const MIN_CLOCK: u32 = 80;
    let cpu_clock = esp_hal::clock::cpu_clock().as_mhz();
    if cpu_clock < MIN_CLOCK {
        panic!(
            "CPU clock {} MHz is too slow for Wi-Fi operation, minimum required is {} MHz",
            cpu_clock, MIN_CLOCK
        );
    }

    acquire_modem_domain();

    wifi_set_log_verbose();

    #[cfg(feature = "coex")]
    match crate::wifi::coex_initialize() {
        0 => {}
        error => panic!("Failed to initialize coexistence, error code: {}", error),
    }

    debug!("Radio initialized");
}

pub(crate) fn deinit() {
    // Disable coexistence
    #[cfg(feature = "coex")]
    {
        unsafe { crate::wifi::os_adapter::coex_disable() };
        unsafe { crate::wifi::os_adapter::coex_deinit() };
    }

    #[cfg(feature = "wifi")]
    wifi::shutdown_wifi_isr();
    #[cfg(feature = "ble")]
    ble::shutdown_ble_isr();

    // Gate the BT clocks (the Wi-Fi driver gates its own clocks during
    // `wifi_deinit`), then let go of the modem power domain.
    #[cfg(feature = "ble")]
    crate::radio_clocks::enable_bt(false);
    release_modem_domain();

    esp_hal::if_unstable_hal! {
        // Allow using `ADC2` again
        #[cfg(esp32)]
        hal::analog::adc::release_adc2(unsafe { esp_hal::Internal::conjure() });
    }

    debug!("Radio deinitialized");
}

/// The modem power domain, held by every radio that is up.
///
/// Powering the domain up pulses a reset over the modem subsystems the radios share (the RF
/// frontend, the basebands and the MACs), so it must happen before the first radio initializes
/// and never again while any radio is live; powering it down gates clocks that every radio needs.
/// Hence the count: whichever radio comes up first powers the domain up, whichever goes last
/// powers it down. Wi-Fi and BLE hold it through [`RadioRefGuard`]; the IEEE 802.15.4 driver
/// holds it on its own, as it needs nothing else of [`init`] (the scheduler, coexistence).
static MODEM_DOMAIN_REFCOUNT: Refcount = Refcount::new();

/// Take a reference to the modem power domain, powering it up if this is the first one.
pub(crate) fn acquire_modem_domain() {
    MODEM_DOMAIN_REFCOUNT.increment(|| {
        set_phy_calibration_lock();

        // Ungate the modem clocks first: `enable_wifi_power_domain` pulses the
        // modem reset, which is ineffective while the clocks are gated — and
        // esp-phy's clock guard has gated them again by the time we re-init.
        // (ESP-IDF never gates these clocks, so its power-up reset always lands.)
        radio_clocks::init_radio_clocks();

        crate::common_adapter::enable_wifi_power_domain();
    });
}

/// Sets the mutex that serializes the PHY calibration.
///
/// Builds with Wi-Fi or BLE use an OS mutex, so that a waiting thread sleeps while a
/// lower-priority thread calibrates. Builds without Wi-Fi and BLE have no scheduler driver, and a
/// spin lock serializes the calibration.
///
/// # Panics
///
/// Panics when the build has Wi-Fi or BLE and the scheduler is not initialized.
fn set_phy_calibration_lock() {
    let mutex: &'static dyn esp_phy::PhyMutex = cfg_select! {
        any(feature = "wifi", feature = "ble") => {{
            use embassy_sync::lazy_lock::LazyLock;
            use preempt::semaphore::{SemaphoreHandle, SemaphoreKind};

            struct OsPhyMutex(SemaphoreHandle);

            impl esp_phy::PhyMutex for OsPhyMutex {
                fn with_lock(&self, f: &mut dyn FnMut()) {
                    self.0.take(None);
                    f();
                    self.0.give();
                }
            }

            static OS_MUTEX: LazyLock<OsPhyMutex> =
                LazyLock::new(|| OsPhyMutex(SemaphoreHandle::new(SemaphoreKind::Mutex)));

            assert!(
                preempt::initialized(),
                "The scheduler must be initialized before initializing the radio."
            );
            OS_MUTEX.get()
        }}
        _ => {{
            static SPIN_MUTEX: esp_phy::SpinMutex = esp_phy::SpinMutex::new();
            &SPIN_MUTEX
        }}
    };
    esp_phy::set_calibration_lock(mutex);
}

/// Release a reference to the modem power domain, powering it down if this was the last one.
pub(crate) fn release_modem_domain() {
    MODEM_DOMAIN_REFCOUNT.decrement(|| {
        // Power down the modem power domain and gate the remaining modem clocks,
        // mirroring ESP-IDF's fixed-mask clock control
        // (`periph_ll_wifi_module_disable_clk_set_rst` and friends). This must
        // only run once all radios are off: PHY teardown still needs the modem
        // clocks.
        crate::common_adapter::disable_wifi_power_domain();
        radio_clocks::deinit_radio_clocks();

        // After the modem power domain has been powered down, the PHY driver's
        // internal init flag must be reset, otherwise the next `phy_wakeup_init`
        // assumes retained PHY registers that the power-down wiped (mirrors
        // ESP-IDF's `esp_phy_modem_deinit`, "Fix the issue caused by the power
        // domain off. This issue is only on ESP32C3.").
        #[cfg(esp32c3)]
        unsafe {
            crate::sys::include::phy_init_flag()
        };
    });
}

/// The BT baseband, shared by BLE and IEEE 802.15.4.
///
/// Whichever radio comes up first initializes it, and the one that follows leaves it alone
/// (ESP-IDF's `esp_btbb_enable`) rather than re-initializing it under the first one's feet.
/// A power-up of the modem domain resets the baseband, and no radio holds this count without
/// holding the domain, so the two counts reach zero together and the next radio re-initializes.
///
/// The `btdm2` controller (ESP32-S31) still initializes the baseband on its own.
#[cfg(any(feature = "ieee802154", all(feature = "ble", bt_controller = "npl")))]
static BTBB_REFCOUNT: Refcount = Refcount::new();

/// Take a reference to the BT baseband, initializing it if this is the first one.
#[cfg(any(feature = "ieee802154", all(feature = "ble", bt_controller = "npl")))]
pub(crate) fn btbb_enable() {
    unsafe extern "C" {
        fn bt_bb_v2_init_cmplx(print_version: u8); // from libbtbb.a
    }

    const PRINT_VERSION: u8 = 1;

    BTBB_REFCOUNT.increment(|| unsafe { bt_bb_v2_init_cmplx(PRINT_VERSION) });
}

/// Release a reference to the BT baseband. There is nothing to undo on the last one: the
/// baseband goes down with the modem power domain.
#[cfg(any(feature = "ieee802154", all(feature = "ble", bt_controller = "npl")))]
pub(crate) fn btbb_disable() {
    BTBB_REFCOUNT.decrement(|| {});
}

#[cfg(any(feature = "ieee802154", all(feature = "ble", bt_controller = "btdm2")))]
static BTBB_TX_PWR_TABLE_LOCK: esp_sync::NonReentrantMutex<()> =
    esp_sync::NonReentrantMutex::new(());

#[cfg(any(feature = "ieee802154", all(feature = "ble", bt_controller = "btdm2")))]
unsafe extern "C" {
    fn bt_bb_get_tx_pwr_table(length: *mut u8) -> *const i8; // from libbtbb.a
}

/// Calls `bt_bb_get_tx_pwr_table` under [`BTBB_TX_PWR_TABLE_LOCK`] so concurrent callers across
/// BLE and IEEE 802.15.4 cannot race on the internal static buffer populated by `libbtbb.a`.
///
/// # Safety
///
/// `length` must be valid for writes of a `u8`.
#[cfg(all(feature = "ble", bt_controller = "btdm2"))]
pub(crate) unsafe fn btbb_get_tx_pwr_table_raw(length: *mut u8) -> *const i8 {
    BTBB_TX_PWR_TABLE_LOCK.with(|_| unsafe { bt_bb_get_tx_pwr_table(length) })
}

/// Runs `f` with the TX power table from `libbtbb.a`, or returns `default` if unavailable.
///
/// `bt_bb_get_tx_pwr_table` populates and returns a pointer to an internal static buffer, so
/// [`BTBB_TX_PWR_TABLE_LOCK`] is held for the lifetime of the borrowed slice.
#[cfg(feature = "ieee802154")]
pub(crate) fn with_btbb_tx_pwr_table<T>(default: T, f: impl FnOnce(&[i8]) -> T) -> T {
    BTBB_TX_PWR_TABLE_LOCK.with(|_| {
        let mut length = 0u8;
        let table = unsafe { bt_bb_get_tx_pwr_table(&mut length) };
        if table.is_null() || length == 0 {
            error!("Failed to get tx power table");
            return default;
        }
        // SAFETY: `bt_bb_get_tx_pwr_table` returned a non-null pointer to `length` initialized
        // `i8` entries in its static buffer, and `BTBB_TX_PWR_TABLE_LOCK` prevents any concurrent
        // call to `bt_bb_get_tx_pwr_table` from overwriting the buffer while `table` is borrowed.
        let table = unsafe { core::slice::from_raw_parts(table, length as usize) };
        f(table)
    })
}

/// Set while Wi-Fi or IEEE 802.15.4 is up.
///
/// Both drivers can be built into one firmware, but only one of them can run at a time, as their
/// coexistence is not supported.
#[cfg(all(feature = "wifi", feature = "ieee802154"))]
static EXCLUSIVE_RADIO_UP: portable_atomic::AtomicBool = portable_atomic::AtomicBool::new(false);

/// Keeps the other one of Wi-Fi and IEEE 802.15.4 from starting while it exists.
#[cfg(all(feature = "wifi", feature = "ieee802154"))]
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(crate) struct ExclusiveRadioGuard(());

#[cfg(all(feature = "wifi", feature = "ieee802154"))]
impl ExclusiveRadioGuard {
    /// Returns `None` if the other radio is up.
    pub(crate) fn try_new() -> Option<Self> {
        use core::sync::atomic::Ordering;

        EXCLUSIVE_RADIO_UP
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .ok()
            .map(|_| Self(()))
    }

    /// Lets the other radio start again.
    ///
    /// Call this only for a guard that was forgotten, once its radio is down.
    pub(crate) fn release() {
        EXCLUSIVE_RADIO_UP.store(false, core::sync::atomic::Ordering::Release);
    }
}

#[cfg(all(feature = "wifi", feature = "ieee802154"))]
impl Drop for ExclusiveRadioGuard {
    fn drop(&mut self) {
        Self::release();
    }
}

/// Management of the global reference count
/// and conditional hardware initialization/deinitialization.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(crate) struct RadioRefGuard {
    wake_lock: bool,
}

static RADIO_REFCOUNT: Refcount = Refcount::new();

impl RadioRefGuard {
    /// Increments the refcount. If the old count was 0, it performs hardware init.
    /// If hardware init fails, it rolls back the refcount only once.
    ///
    /// The guard keeps the chip out of automatic light sleep while it exists.
    #[cfg(feature = "ble")]
    pub(crate) fn new() -> Self {
        Self::create(true)
    }

    /// Like [`Self::new`], but the chip can sleep while the guard exists.
    ///
    /// The driver must refuse the sleeps that are not safe for it.
    #[cfg(any(feature = "ble", feature = "wifi"))]
    pub(crate) fn without_wake_lock() -> Self {
        Self::create(false)
    }

    fn create(wake_lock: bool) -> Self {
        debug!("Creating RadioRefGuard");

        RADIO_REFCOUNT.increment(init);
        if wake_lock {
            esp_hal::if_unstable_hal! {
                esp_hal::rtc_cntl::WakeLock::acquire();
            }
        }
        RadioRefGuard { wake_lock }
    }
}

impl Drop for RadioRefGuard {
    /// Decrements the refcount. If the count drops to 0, it performs hardware de-init.
    fn drop(&mut self) {
        debug!("Dropping RadioRefGuard");

        RADIO_REFCOUNT.decrement(deinit);
        if self.wake_lock {
            esp_hal::if_unstable_hal! {
                esp_hal::rtc_cntl::WakeLock::release();
            }
        }
    }
}

/// Enable verbose logging within the Wi-Fi driver
/// Does nothing unless the `print-logs-from-driver` feature is enabled.
#[instability::unstable]
pub fn wifi_set_log_verbose() {
    #[cfg(all(feature = "print-logs-from-driver", not(any(esp32h2, esp32h4))))]
    unsafe {
        use crate::sys::include::{
            esp_wifi_internal_set_log_level,
            wifi_log_level_t_WIFI_LOG_VERBOSE,
        };

        esp_wifi_internal_set_log_level(wifi_log_level_t_WIFI_LOG_VERBOSE);
    }
}

/// Get calibration data.
///
/// Returns the last calibration result.
///
/// If [last_calibration_result] returns [CalibrationResult::DataCheckFailed], consider persisting
/// the new data.
#[instability::unstable]
pub fn phy_calibration_data(data: &mut [u8; esp_phy::PHY_CALIBRATION_DATA_LENGTH]) {
    let _ = esp_phy::backup_phy_calibration_data(data);
}

/// Set calibration data.
///
/// This will be used next time the phy gets initialized.
#[instability::unstable]
pub fn set_phy_calibration_data(data: &[u8; core::mem::size_of::<esp_phy_calibration_data_t>()]) {
    // Although we're ignoring the result here, this doesn't change the behavior, as this just
    // doesn't do anything in case an error is returned.
    let _ = esp_phy::set_phy_calibration_data(data);
}

/// Get the last calibration result.
///
/// This can be used to know if any previously persisted calibration data is outdated/invalid and
/// needs to get updated.
#[instability::unstable]
pub fn last_calibration_result() -> Option<CalibrationResult> {
    esp_phy::last_calibration_result()
}
