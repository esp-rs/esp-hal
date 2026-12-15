//! Wi-Fi and IEEE 802.15.4 built into one firmware: either radio runs, but not both at once.

//% CHIP_FILTER: wifi_driver_supported && ieee802154_driver_supported
//% FEATURES: unstable esp-alloc esp-radio esp-radio/wifi esp-radio/ieee802154 esp-radio-unstable

#![no_std]
#![no_main]

use hil_test as _;

extern crate alloc;

#[embedded_test::tests(default_timeout = 6)]
mod tests {
    use esp_hal::{clock::CpuClock, peripherals::Peripherals, timer::timg::TimerGroup};
    use esp_radio::{
        ieee802154::{Ieee802154, Ieee802154Error},
        wifi::{WifiController, WifiError},
    };

    #[init]
    fn init() -> Peripherals {
        esp_alloc::heap_allocator!(#[esp_bootloader_esp_idf::reclaimed] size: esp_bootloader_esp_idf::RECLAIMED_MEMORY_SIZE);
        esp_alloc::heap_allocator!(size: 48 * 1024);

        let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
        esp_hal::init(config)
    }

    #[test]
    fn radios_run_one_after_the_other(mut p: Peripherals) {
        hil_test::init_logger!(p);
        let timg0 = TimerGroup::new(p.TIMG0);
        esp_rtos::start(timg0.timer0);

        let wifi = WifiController::new(p.WIFI.reborrow(), Default::default()).unwrap();
        core::mem::drop(wifi);

        let ieee802154 = Ieee802154::new(p.IEEE802154).unwrap();
        core::mem::drop(ieee802154);

        WifiController::new(p.WIFI, Default::default()).unwrap();
    }

    #[test]
    fn ieee802154_fails_while_wifi_runs(mut p: Peripherals) {
        hil_test::init_logger!(p);
        let timg0 = TimerGroup::new(p.TIMG0);
        esp_rtos::start(timg0.timer0);

        let wifi = WifiController::new(p.WIFI, Default::default()).unwrap();
        assert!(matches!(
            Ieee802154::new(p.IEEE802154.reborrow()),
            Err(Ieee802154Error::InUse)
        ));
        core::mem::drop(wifi);

        Ieee802154::new(p.IEEE802154).unwrap();
    }

    #[test]
    fn wifi_fails_while_ieee802154_runs(mut p: Peripherals) {
        hil_test::init_logger!(p);
        let timg0 = TimerGroup::new(p.TIMG0);
        esp_rtos::start(timg0.timer0);

        let ieee802154 = Ieee802154::new(p.IEEE802154).unwrap();
        assert!(matches!(
            WifiController::new(p.WIFI.reborrow(), Default::default()),
            Err(WifiError::InUse)
        ));
        core::mem::drop(ieee802154);

        WifiController::new(p.WIFI, Default::default()).unwrap();
    }
}
