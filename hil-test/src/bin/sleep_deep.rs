//! Deep sleep with a timer wakeup.
//!
//! The first boot sleeps, the wakeup resets the chip, and the second boot checks the wakeup.
//! probe-rs loses the chip at the reset, so the test reports on UART0.
//!
//! Not on ESP32: a JTAG adapter pulls MTDI (GPIO12) high, so after a reset the ROM powers the
//! flash at 1.8 V and can't boot.
//!
//! Not on ESP32-C3 and ESP32-P4: their CI boards have no UART bridge.

//% CHIP_FILTER: sleep_deep_sleep && sleep_has_wakeup_source_timer && !esp32 && !esp32c3 && !esp32p4
//% SERIAL-TEST: true
//% FEATURES: unstable

#![no_std]
#![no_main]

use esp_hal::{
    debugger::debugger_connected,
    delay::Delay,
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
/// The time awake before the sleep. probe-rs can reach the chip over USB only while it's awake,
/// so it can still reflash a chip that sleeps at each boot.
const AWAKE_BEFORE_SLEEP: Duration = Duration::from_secs(5);

#[main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    hil_test::init_logger!(peripherals);
    let mut lpwr = LowPower::new(peripherals.LPWR);
    let rtc = Rtc::new(peripherals.RTC_TIMER);

    // An attached debugger changes what the sleep powers down.
    defmt::info!("Debugger connected: {}", debugger_connected());

    if reset_reason(Cpu::ProCpu) != Some(SocResetReason::CoreDeepSleep) {
        Delay::new().delay(AWAKE_BEFORE_SLEEP);
        lpwr.set_wakeup_deadline(Instant::now() + SLEEP_LENGTH);
        lpwr.sleep_deep(RtcSleepConfig::deep());
    }

    let cause = wakeup_cause();
    hil_test::assert!(
        cause.contains(WakeupSource::Timer),
        "deep sleep woke on {}",
        cause
    );
    // The RTC timer starts at the reset of the runner and runs through the sleep.
    let since_reset = rtc.time_since_power_up();
    hil_test::assert!(
        since_reset >= SLEEP_LENGTH,
        "deep sleep woke {} after the reset, the sleep was {}",
        since_reset,
        SLEEP_LENGTH
    );

    hil_test::pass()
}
