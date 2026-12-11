//! Waits for UART input with a blocking driver in a thread, and lets the chip enter light sleep
//! until a character arrives.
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

use esp_backtrace as _;
use esp_hal::{
    main,
    rtc_cntl::WakeLock,
    system::wakeup_cause,
    time::{Duration, Instant},
    timer::timg::TimerGroup,
    uart::WakeupConfig,
};
use esp_rtos::{
    CurrentThreadHandle,
    thread::{Stack, ThreadSpawner},
    uart::UartRxExt,
};
use static_cell::ConstStaticCell;

esp_bootloader_esp_idf::esp_app_desc!();

static WAKE_LOCK_STACK: ConstStaticCell<Stack<4096>> = ConstStaticCell::new(Stack::new());

#[main]
fn main() -> ! {
    let p = esp_hal::init(esp_hal::Config::default());
    let mut rx = esp_log::init_uart_split!(p);

    let timg0 = TimerGroup::new(p.TIMG0);
    let sleep = esp_rtos::sleep::configure(p.LPWR);
    esp_rtos::start_with_idle_hook(timg0.timer0, sleep.light_sleep_hook);

    rx.enable_wakeup(&WakeupConfig::default()).unwrap();

    ThreadSpawner::from_static(WAKE_LOCK_STACK.take())
        .spawn(|| {
            let thread = CurrentThreadHandle::get();
            thread.delay_until(Instant::EPOCH + Duration::from_secs(20));
            let lock = WakeLock::new();
            log::info!("wake lock held");
            thread.delay(Duration::from_secs(10));
            drop(lock);
            log::info!("wake lock released");
        })
        .detach();

    log::info!("type to wake the chip");

    let thread = CurrentThreadHandle::get();
    let mut buf = [0u8; 64];
    loop {
        let activity = rx.wait_for_wakeup();
        log::info!("{:?} (wakeup cause: {:?})", activity, wakeup_cause());

        let mut last_input = Instant::now();
        while last_input.elapsed() < Duration::from_secs(1) {
            match rx.read_buffered(&mut buf) {
                Ok(0) => thread.delay(Duration::from_millis(10)),
                Ok(n) => {
                    log::info!("received {:02x?}", &buf[..n]);
                    last_input = Instant::now();
                }
                Err(e) => {
                    log::info!("receive error: {:?}", e);
                    last_input = Instant::now();
                }
            }
        }
        log::info!("no input for 1 s");
    }
}
