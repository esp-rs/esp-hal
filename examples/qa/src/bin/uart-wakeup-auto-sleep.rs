//! Waits for UART input, and lets the chip enter light sleep until a character arrives.
//!
//! Open a serial monitor on UART0. Type characters. The chip sleeps when no character arrives.
//! The characters that wake the chip are lost. The next read can start with a corrupted byte.
//! The log shows the characters that arrive after the wake. The read stops when 1 s passes with
//! no input.
//!
//! From 20 s to 30 s after start, a `WakeLock` keeps the chip awake. Characters sent in that
//! window are not lost. The log shows `Data` instead of `Wakeup`.

//% CHIP_FILTER: sleep_light_sleep && uart_has_wakeup_interrupt

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use esp_backtrace as _;
use esp_hal::{
    Async,
    main,
    rtc_cntl::WakeLock,
    system::wakeup_cause,
    timer::timg::TimerGroup,
    uart::{UartRx, WakeupConfig},
};

esp_bootloader_esp_idf::esp_app_desc!();

#[embassy_executor::task]
async fn reader(mut rx: UartRx<'static, Async>) {
    let mut buf = [0u8; 64];
    loop {
        let activity = rx.wait_for_wakeup().await;
        log::info!("{:?} (wakeup cause: {:?})", activity, wakeup_cause());

        while let Ok(result) = with_timeout(Duration::from_secs(1), rx.read_async(&mut buf)).await {
            match result {
                Ok(n) => log::info!("received {:02x?}", &buf[..n]),
                Err(e) => log::info!("receive error: {:?}", e),
            }
        }
        log::info!("no input for 1 s");
    }
}

#[embassy_executor::task]
async fn wake_lock_window() {
    Timer::at(Instant::from_secs(20)).await;
    let lock = WakeLock::new();
    log::info!("wake lock held");
    Timer::after(Duration::from_secs(10)).await;
    drop(lock);
    log::info!("wake lock released");
}

#[main]
async fn main(spawner: Spawner) {
    let p = esp_hal::init(esp_hal::Config::default());
    let mut rx = esp_log::init_uart_split!(p);

    let timg0 = TimerGroup::new(p.TIMG0);
    let sleep = esp_rtos::sleep::configure(p.LPWR);
    esp_rtos::start_with_idle_hook(timg0.timer0, sleep.light_sleep_hook);

    rx.enable_wakeup(&WakeupConfig::default()).unwrap();

    log::info!("type to wake the chip");

    spawner.spawn(reader(rx.into_async()).unwrap());
    spawner.spawn(wake_lock_window().unwrap());
}
