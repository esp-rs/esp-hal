//! Light sleep with a timer wakeup.
//!
//! A light sleep stops the JTAG link of probe-rs, so the test reports on UART0.
//!
//! Not on ESP32: a JTAG adapter pulls MTDI (GPIO12) high, so after a reset the ROM powers the
//! flash at 1.8 V and can't boot.

// Off until the serial test runner works on the CI runners. Then the filter is:
// sleep_light_sleep && sleep_has_wakeup_source_timer && !esp32
//% CHIP_FILTER: false
//% SERIAL-TEST: true
//% FEATURES: unstable

#![no_std]
#![no_main]

use esp_hal::{
    debugger::debugger_connected,
    main,
    rtc_cntl::{
        WakeupSource,
        sleep::{LightSleep, LowPower, RtcSleepConfig},
        wakeup_cause,
    },
    time::{Duration, Instant},
};

const SLEEPS: u32 = 10;
const SLEEP_LENGTH: Duration = Duration::from_millis(100);

#[main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    hil_test::init_logger!(peripherals);
    let mut lpwr = LowPower::new(peripherals.LPWR);

    // An attached debugger changes what the sleep powers down.
    defmt::info!("Debugger connected: {}", debugger_connected());

    for n in 0..SLEEPS {
        lpwr.set_wakeup_deadline(Instant::now() + SLEEP_LENGTH);
        let start = Instant::now();
        let result = lpwr.sleep_light(RtcSleepConfig::default());
        let slept = Instant::now() - start;

        hil_test::assert_eq!(result, LightSleep::Ended, "light sleep {}", n);
        hil_test::assert!(
            SLEEP_LENGTH * 9 / 10 <= slept && slept <= SLEEP_LENGTH * 3 / 2,
            "light sleep {} returned after {} of {}",
            n,
            slept,
            SLEEP_LENGTH
        );
        let cause = wakeup_cause();
        hil_test::assert!(
            cause.contains(WakeupSource::Timer),
            "light sleep {} woke on {}",
            n,
            cause
        );
    }

    hil_test::pass()
}
