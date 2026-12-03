//! Deep sleep with a timer wakeup.
//!
//! The first boot enters deep sleep. The wake resets the chip, and the second boot checks the
//! wakeup. probe-rs loses the chip at the reset, so the test reports on the serial port.
//!
//! Not on ESP32: a JTAG adapter pulls MTDI (GPIO12) high, so after a reset the ROM powers the
//! flash at 1.8 V and can't boot.

// Off until the serial test runner works on the CI runners. Then the filter is:
// sleep_deep_sleep && sleep_has_wakeup_source_timer && !esp32
//% CHIP_FILTER: false
//% FEATURES: unstable serial-test

#![no_std]
#![no_main]

use esp_hal::{
    debugger::debugger_connected,
    main,
    rtc_cntl::{
        Rtc,
        SocResetReason,
        WakeupSource,
        reset_reason,
        sleep::{LowPower, RtcSleepConfig},
        wakeup_cause,
    },
    system::Cpu,
    time::{Duration, Instant},
};

const SLEEP_LENGTH: Duration = Duration::from_secs(1);

#[main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    hil_test::init_logger!(peripherals);
    let mut lpwr = LowPower::new(peripherals.LPWR);
    let rtc = Rtc::new(peripherals.RTC_TIMER);

    // An attached debugger changes what the sleep powers down.
    defmt::info!("Debugger connected: {}", debugger_connected());

    if reset_reason(Cpu::ProCpu) != Some(SocResetReason::CoreDeepSleep) {
        lpwr.set_wakeup_deadline(Instant::now() + SLEEP_LENGTH);
        lpwr.sleep_deep(RtcSleepConfig::deep());
    }

    let cause = wakeup_cause();
    assert!(
        cause.contains(WakeupSource::Timer),
        "deep sleep woke on {cause:?}"
    );
    // The runner starts the test with a chip reset, which restarts the RTC timer, and the sleep
    // does not stop it. So the time covers both boots and the sleep.
    let since_reset = rtc.time_since_power_up();
    assert!(
        since_reset >= SLEEP_LENGTH,
        "deep sleep woke {since_reset} after the reset, the sleep was {SLEEP_LENGTH}"
    );

    hil_test::pass()
}
