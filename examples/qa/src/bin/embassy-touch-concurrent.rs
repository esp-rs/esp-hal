//! Touch: concurrent `wait_for_touch` on two pads (ESP32)
//!
//! Exercises concurrent async touch waits on two pads:
//! 1. `select`: one pad triggers (`u16::MAX`) while the other stays pending (`0`).
//! 2. `join`: both pads trigger concurrently.
//! 3. Setup churn: `pad_a` waits on `u16::MAX` while `pad_b` repeatedly cancels `wait_for_touch(0)`
//!    (exercises the `already_touched` harvest path).
//! 4. Cross-core cancel/restart race: `pad_a` runs on core 1, cancelling `wait_for_touch(u16::MAX)`
//!    across the measured touch period and immediately awaiting `wait_for_touch(0)`, while a
//!    priority-2 `PeriodicTimer` on core 0 widens the `LOCK` -> `wake_touched` window.
//!
//! Prints `PASS` if all checks succeed, `FAIL: ...` otherwise.
//!
//! The following pins are used (leave both unconnected):
//! - Pad A => GPIO4
//! - Pad B => GPIO27

//% CHIP_FILTER: touch_driver_supported && touch_version == "1" && multi_core

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_futures::{
    join::join,
    select::{Either, select},
    yield_now,
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};
use embassy_time::{Duration, Timer, with_timeout};
use esp_backtrace as _;
use esp_hal::{
    Async,
    Blocking,
    interrupt::Priority,
    peripherals::TIMG1,
    system::Stack,
    time::{Duration as HalDuration, Instant},
    timer::{OneShotTimer, PeriodicTimer, timg::TimerGroup},
    touch::{Config, Touch, TouchPad},
};
use esp_rtos::embassy::Executor;
use esp_sync::NonReentrantMutex;
use static_cell::StaticCell;

esp_bootloader_esp_idf::esp_app_desc!();

const WAIT_TIMEOUT: Duration = Duration::from_millis(500);
const WAIT_TIMEOUT_US: u32 = 500_000;

static TOUCH: StaticCell<Touch<'static, Async>> = StaticCell::new();
static APP_CORE_STACK: StaticCell<Stack<8192>> = StaticCell::new();
static CORE0_TIMER: NonReentrantMutex<Option<PeriodicTimer<'static, Blocking>>> =
    NonReentrantMutex::new(None);
static START_CHURN: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static RACE_DONE: Signal<CriticalSectionRawMutex, Result<(), &'static str>> = Signal::new();

#[esp_hal::handler(priority = Priority::Priority2)]
fn core0_preempt_handler() {
    CORE0_TIMER.with(|slot| {
        if let Some(t) = slot.as_mut() {
            t.clear_interrupt();
        }
    });
    // Hold core 0 briefly to widen any preemption between `LOCK` release and `wake_touched`.
    let start = Instant::now();
    while start.elapsed() < HalDuration::from_micros(15) {}
}

async fn wait_for(
    pad: &mut TouchPad<'static, Async>,
    threshold: u16,
    timer: &mut OneShotTimer<'static, Async>,
    timeout_us: u32,
) -> bool {
    matches!(
        select(
            pad.wait_for_touch(threshold),
            timer.delay_micros_async(timeout_us.max(5)),
        )
        .await,
        Either::First(())
    )
}

async fn run_basic_checks(
    pad_a: &mut TouchPad<'static, Async>,
    pad_b: &mut TouchPad<'static, Async>,
) -> Result<(), &'static str> {
    async fn select_one(
        ready: &mut TouchPad<'static, Async>,
        idle: &mut TouchPad<'static, Async>,
    ) -> Result<(), &'static str> {
        match with_timeout(
            WAIT_TIMEOUT,
            select(ready.wait_for_touch(u16::MAX), idle.wait_for_touch(0)),
        )
        .await
        {
            Ok(Either::First(())) => Ok(()),
            Ok(Either::Second(())) => Err("select: idle pad woke at threshold 0"),
            Err(_) => Err("select: active pad timed out"),
        }
    }

    for _ in 0..10 {
        select_one(pad_b, pad_a).await?;
        select_one(pad_a, pad_b).await?;
    }

    for _ in 0..20 {
        with_timeout(
            WAIT_TIMEOUT,
            join(
                pad_a.wait_for_touch(u16::MAX),
                pad_b.wait_for_touch(u16::MAX),
            ),
        )
        .await
        .map_err(|_| "join: timed out")?;
    }

    let waiter = async {
        for _ in 0..20 {
            with_timeout(WAIT_TIMEOUT, pad_a.wait_for_touch(u16::MAX))
                .await
                .map_err(|_| "churn: pad_a timed out")?;
        }
        Ok(())
    };
    let churner = async {
        loop {
            if with_timeout(Duration::from_millis(2), pad_b.wait_for_touch(0))
                .await
                .is_ok()
            {
                return Err("churn: pad_b woke at threshold 0");
            }
        }
    };
    match select(waiter, churner).await {
        Either::First(res) | Either::Second(res) => res,
    }
}

async fn run_race_sweep(
    pad_a: &mut TouchPad<'static, Async>,
    timer: &mut OneShotTimer<'static, Async>,
    period_us: u32,
    err_msg: &'static str,
) -> Result<(), &'static str> {
    for _ in 0..6 {
        for delay_us in period_us.saturating_sub(40).max(10)..=period_us + 30 {
            if !wait_for(pad_a, u16::MAX, timer, WAIT_TIMEOUT_US).await {
                return Err("multicore: phase-lock timed out");
            }
            let _ = wait_for(pad_a, u16::MAX, timer, delay_us).await;
            if wait_for(pad_a, 0, timer, 200).await {
                return Err(err_msg);
            }
        }
    }
    Ok(())
}

#[embassy_executor::task]
async fn core1_race_task(mut pad_a: TouchPad<'static, Async>, timg1: TIMG1<'static>) {
    let mut timer = OneShotTimer::new(TimerGroup::new(timg1).timer0).into_async();

    let res = async {
        if !wait_for(&mut pad_a, u16::MAX, &mut timer, WAIT_TIMEOUT_US).await {
            return Err("multicore: period measurement timed out");
        }
        let start = Instant::now();
        for _ in 0..8 {
            if !wait_for(&mut pad_a, u16::MAX, &mut timer, WAIT_TIMEOUT_US).await {
                return Err("multicore: period measurement timed out");
            }
        }
        let period_us = (start.elapsed().as_micros() as u32 / 8).max(50);

        run_race_sweep(
            &mut pad_a,
            &mut timer,
            period_us,
            "multicore (isr): pad_a woke at threshold 0 after cancel",
        )
        .await?;

        START_CHURN.signal(());
        run_race_sweep(
            &mut pad_a,
            &mut timer,
            period_us,
            "multicore (churn): pad_a woke at threshold 0 after cancel",
        )
        .await
    }
    .await;

    RACE_DONE.signal(res);
}

#[esp_hal::main]
async fn main(_spawner: Spawner) {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    esp_log::init_uart!(peripherals);
    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

    let config = Config::default()
        .with_measurement_duration(0x0800)
        .with_sleep_cycles(0x0020);
    let touch = TOUCH.init(Touch::new(peripherals.TOUCH, config).unwrap().into_async());
    let mut pad_a = touch.pad(peripherals.GPIO4);
    let mut pad_b = touch.pad(peripherals.GPIO27);

    let result: Result<(), &'static str> = async {
        run_basic_checks(&mut pad_a, &mut pad_b).await?;

        let mut core0_timer = PeriodicTimer::new(timg0.timer1);
        core0_timer.set_interrupt_handler(core0_preempt_handler);
        core0_timer.listen();
        CORE0_TIMER.with(|slot| {
            core0_timer.start(HalDuration::from_micros(35)).unwrap();
            *slot = Some(core0_timer);
        });

        let timg1 = peripherals.TIMG1;
        let stack = APP_CORE_STACK.init(Stack::new());
        esp_rtos::start_second_core(peripherals.CPU_CTRL, stack, move || {
            static EXECUTOR: StaticCell<Executor> = StaticCell::new();
            EXECUTOR.init(Executor::new()).run(|spawner| {
                spawner.spawn(core1_race_task(pad_a, timg1).unwrap());
            });
        });

        let res = match select(RACE_DONE.wait(), START_CHURN.wait()).await {
            Either::First(res) => res,
            Either::Second(()) => {
                let churn = async {
                    loop {
                        if matches!(
                            select(pad_b.wait_for_touch(0), yield_now()).await,
                            Either::First(())
                        ) {
                            return Err("multicore: pad_b woke at threshold 0");
                        }
                    }
                };
                match select(RACE_DONE.wait(), churn).await {
                    Either::First(res) | Either::Second(res) => res,
                }
            }
        };

        CORE0_TIMER.with(|slot| {
            if let Some(t) = slot.as_mut() {
                let _ = t.cancel();
                t.clear_interrupt();
            }
        });
        res
    }
    .await;

    match result {
        Ok(()) => log::info!("PASS"),
        Err(reason) => log::info!("FAIL: {}", reason),
    }

    loop {
        Timer::after(Duration::from_secs(1)).await;
    }
}
