//! This example runs embassy executors in esp-rtos threads of different priorities.
//!
//! The example starts three threads:
//!  - A low-priority thread that blocks: it prints a message every 2 seconds.
//!  - An executor thread at priority 2, set up by hand: a thread runs `Executor::run`.
//!  - An executor thread at priority 3, set up by `ThreadSpawner::spawn_executor`.
//!
//! The main thread locks a `Mutex` before it starts the executors, and spawns one task on each.
//! Both tasks wait for the mutex. The task on the priority-2 executor starts to wait first. When
//! the main thread unlocks the mutex, the mutex goes to the highest-priority waiter, so the task on
//! the priority-3 executor prints first.

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::{main, time::Duration, timer::timg::TimerGroup};
use esp_rtos::{
    embassy::Executor,
    sync::Mutex,
    thread::{CurrentThreadHandle, Stack, ThreadSpawner},
};
use static_cell::{ConstStaticCell, StaticCell};

esp_bootloader_esp_idf::esp_app_desc!();

static MUTEX: Mutex<u32> = Mutex::new(0);

#[embassy_executor::task(pool_size = 2)]
async fn wait_for_mutex(executor: &'static str) {
    log::info!("{executor}: waiting for the mutex");

    let mut turn = MUTEX.lock().await;
    *turn += 1;
    log::info!("{executor}: got the mutex as number {}", *turn);
}

#[main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());

    esp_log::init_uart!(peripherals);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

    // The executors start while the main thread holds the mutex, so both tasks have to wait.
    let guard = MUTEX.try_lock().unwrap();

    static BLOCKING_STACK: ConstStaticCell<Stack<2048>> = ConstStaticCell::new(Stack::new());
    ThreadSpawner::from_static(BLOCKING_STACK.take())
        .with_name("blocking")
        .with_priority(1)
        .spawn(|| {
            loop {
                log::info!("Blocking thread: still running");
                CurrentThreadHandle::get().delay(Duration::from_secs(2));
            }
        })
        .detach();

    // Set up by hand: the `Executor` must run in the thread it serves, so the thread creates it.
    // This lets the executor run tasks that are not `Send`.
    static MANUAL_STACK: ConstStaticCell<Stack<4096>> = ConstStaticCell::new(Stack::new());
    ThreadSpawner::from_static(MANUAL_STACK.take())
        .with_name("manual executor")
        .with_priority(2)
        .spawn(|| {
            static EXECUTOR: StaticCell<Executor> = StaticCell::new();
            EXECUTOR.init(Executor::new()).run(|spawner| {
                spawner.spawn(wait_for_mutex("Priority-2 executor").unwrap());
            })
        })
        .detach();

    // Set up by `spawn_executor`: the thread runs the executor, and the caller gets a spawner.
    static SPAWNED_STACK: ConstStaticCell<Stack<4096>> = ConstStaticCell::new(Stack::new());
    let spawner = ThreadSpawner::from_static(SPAWNED_STACK.take())
        .with_name("spawned executor")
        .with_priority(3)
        .spawn_executor();
    spawner.spawn(wait_for_mutex("Priority-3 executor").unwrap());

    // While the tasks wait, the main thread runs at the priority of its highest-priority waiter.
    CurrentThreadHandle::get().delay(Duration::from_secs(1));
    log::info!("Main thread: unlocking the mutex");
    drop(guard);

    loop {
        CurrentThreadHandle::get().delay(Duration::from_secs(10));
    }
}
