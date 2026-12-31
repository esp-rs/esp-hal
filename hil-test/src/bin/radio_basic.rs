//% CHIP_FILTER(no_wifi):      bt_driver_supported && !wifi_driver_supported
//% CHIP_FILTER(no_ble):       wifi_driver_supported && !bt_driver_supported
//% CHIP_FILTER(no_radio):     !wifi_driver_supported && !bt_driver_supported
//% CHIP_FILTER(stable_wifi):  wifi_driver_supported
//% CHIP_FILTER(has_wifi_ble): wifi_driver_supported && bt_driver_supported
//% CHIP_FILTER(has_wifi_bredr): wifi_driver_supported && bt_bredr

//% FEATURES: unstable esp-alloc embassy
//% FEATURES(no_radio): rtos-radio-driver
//% FEATURES(no_ble): esp-radio/wifi esp-radio/esp-now esp-radio/sniffer esp-radio
//% FEATURES(no_ble): esp-radio-unstable
//% FEATURES(no_wifi): esp-radio/ble esp-radio esp-radio-unstable trouble-host
//% FEATURES(has_wifi_ble, has_wifi_bredr): esp-radio/wifi esp-radio/ble esp-radio/coex
//% FEATURES(has_wifi_ble, has_wifi_bredr): esp-radio-unstable trouble-host esp-radio/esp-now
//% FEATURES(has_wifi_ble, has_wifi_bredr): esp-radio/sniffer
//% FEATURES(has_wifi_bredr): esp-radio-bredr
//% FEATURES(stable_wifi): esp-radio/wifi esp-radio
//% ENV(stable_wifi, no_ble, has_wifi_ble, has_wifi_bredr): ESP_RADIO_CONFIG_WIFI_TX_RETRY=true

// Even if the defaults change, keep this at a low-ish value for
// the esp_rtos/moving_data_to_second_core test
//% ENV: ESP_HAL_CONFIG_STACK_GUARD_OFFSET=4

#![no_std]
#![no_main]
#![cfg_attr(all(xtensa, float_save_restore), feature(asm_experimental_arch))]

#[cfg(multi_core)]
use esp_hal::system::Stack;
use hil_test as _;

extern crate alloc;

fn init_heap() {
    cfg_select! {
        esp32h2 => {
            esp_alloc::heap_allocator!(size: 72 * 1024);
        }
        // The reclaimed region is smaller on the H4 and the P4, so the main heap is larger.
        any(esp32h4, esp32p4) => {
            use esp_hal::ram;
            esp_alloc::heap_allocator!(#[ram(reclaimed)] size: esp_bootloader_esp_idf::RECLAIMED_MEMORY_SIZE);
            esp_alloc::heap_allocator!(size: 56 * 1024);
        }
        _ => {
            use esp_hal::ram;
            esp_alloc::heap_allocator!(#[ram(reclaimed)] size: esp_bootloader_esp_idf::RECLAIMED_MEMORY_SIZE);
            esp_alloc::heap_allocator!(size: 48 * 1024);
        }
    }
}

#[cfg(multi_core)]
static mut APP_CORE_STACK: Stack<8192> = Stack::new();

#[path = "radio_basic/esp_rtos.rs"]
mod esp_rtos;

#[cfg(soc_has_wifi)]
#[path = "radio_basic/init_tests.rs"]
#[cfg(feature = "esp-radio")]
mod init_tests;

#[cfg(bt_driver_supported)]
#[path = "radio_basic/ble_controller.rs"]
#[cfg(feature = "esp-radio-unstable")]
mod ble_controller;

#[cfg(soc_has_wifi)]
#[path = "radio_basic/wifi_controller.rs"]
#[cfg(feature = "esp-radio")]
mod wifi_controller;

#[cfg(any(esp32c5, esp32c6, esp32c61, esp32h2))]
#[path = "radio_basic/adc.rs"]
#[cfg(feature = "esp-radio-unstable")]
mod adc;

#[cfg(soc_has_wifi)]
#[path = "radio_basic/esp_now_config.rs"]
#[cfg(feature = "esp-radio-unstable")]
mod esp_now_config;

#[cfg(soc_has_wifi)]
#[path = "radio_basic/sniffer.rs"]
#[cfg(feature = "esp-radio-unstable")]
mod sniffer;

#[cfg(any(xtensa, float_save_restore))]
#[path = "radio_basic/fpu.rs"]
mod fpu;
