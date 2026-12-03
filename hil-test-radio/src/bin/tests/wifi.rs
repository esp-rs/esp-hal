//! Wi-Fi HIL tests.
//!
//! Each radio domain gets its own entry binary under `src/bin/tests/`
//! (`wifi`, future `ble`, and `esp_radio` for mixed/coex tests), so domains
//! stay independent instead of everything being folded into a single binary.

//% CHIP_FILTER(has_wifi_ble, wifi_in_flash): esp32c6 || esp32s3
//% HARNESS-FIRMWARE(has_wifi_ble, wifi_in_flash): wifi_ap_support

//% FEATURES: unstable esp-alloc embassy
//% FEATURES(has_wifi_ble, wifi_in_flash): esp-radio/wifi esp-radio/ble esp-radio esp-radio-unstable

// The same tests with the Wi-Fi fast path in flash.
//% ENV(wifi_in_flash): ESP_HAL_CONFIG_PLACE_WIFI_FAST_PATH_IN_FLASH=true

// Even if the defaults change, keep this at a low-ish value for
// the esp_rtos/moving_data_to_second_core test
//% ENV: ESP_HAL_CONFIG_STACK_GUARD_OFFSET=4

#![no_std]
#![no_main]

#[cfg(multi_core)]
use esp_hal::system::Stack;
use hil_test as _;

extern crate alloc;

fn init_heap() {
    cfg_select! {
        any(esp32, esp32s2, esp32s3, esp32c3, esp32c2, esp32c6) => {
            use esp_hal::ram;
            esp_alloc::heap_allocator!(#[ram(reclaimed)] size: 64 * 1024);
            esp_alloc::heap_allocator!(size: 36 * 1024);
        }
        any(esp32c5, esp32h2) => {
            esp_alloc::heap_allocator!(size: 72 * 1024);
        }
        _ => {}
    }
}

#[cfg(multi_core)]
static mut APP_CORE_STACK: Stack<8192> = Stack::new();

#[cfg(soc_has_wifi)]
#[path = "wifi/dhcp.rs"]
mod wifi_dhcp;
