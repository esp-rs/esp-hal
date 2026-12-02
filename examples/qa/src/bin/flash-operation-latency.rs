//! Measures how long interrupts and threads wait during flash operations, as the worst case in
//! microseconds:
//!
//! - interrupt and thread latency on the core that runs the operation;
//! - interrupt and thread latency on the other core;
//! - the longest stall of a bare loop on the other core.
//!
//! The program measures with no operation, and during a read, a write, a sector erase, and a block
//! erase. Part 1 runs a bare loop on the other core, and part 2 runs esp-rtos there.
//!
//! The probes' handlers run at the lowest priority. So an interrupt figure includes the other
//! handlers and critical sections of esp-hal and esp-rtos.
//!
//! Build it with and without `ESP_HAL_CONFIG_CODE_IN_PSRAM=true` to compare. Without code in PSRAM,
//! the figures during an operation are about as long as the operation.
//!
//! The program prints a table for each part and ends with `DONE`.

//% CHIP_FILTER: psram_supports_code_in_psram

#![no_std]
#![no_main]

#[cfg(multi_core)]
use core::ptr::addr_of_mut;
use core::{
    cell::{RefCell, UnsafeCell},
    sync::atomic::{AtomicBool, AtomicU32, Ordering},
};

use esp_backtrace as _;
#[cfg(multi_core)]
use esp_hal::system::{CpuControl, Stack as CoreStack};
use esp_hal::{
    Blocking,
    flash::{Config as FlashConfig, Flash},
    handler,
    interrupt::InterruptHandler,
    system::Cpu,
    time::{Duration, Instant},
    timer::{
        PeriodicTimer,
        systimer::{SystemTimer, Unit},
        timg::TimerGroup,
    },
};
use esp_rtos::{
    CurrentThreadHandle,
    thread::{Stack, ThreadSpawner},
};
use esp_sync::raw::{RawLock, SingleCoreInterruptLock};
use qa_test::{code_in_psram, report, scratch_blocks};
use static_cell::ConstStaticCell;

esp_bootloader_esp_idf::esp_app_desc!();

/// The period of the timer alarms and of the threads' delays.
const PERIOD: Duration = Duration::from_micros(200);
/// The wait after each operation, so that a late alarm or thread records its sample.
const SETTLE: Duration = Duration::from_millis(5);
const SECTOR: u32 = 0x1000;
const BLOCK: u32 = 0x1_0000;
const READ_WORDS: usize = 0x1000;

#[derive(Clone, Copy)]
enum Figure {
    InterruptSameCore,
    ThreadSameCore,
    #[cfg(multi_core)]
    InterruptOtherCore,
    #[cfg(multi_core)]
    ThreadOtherCore,
    #[cfg(multi_core)]
    BareLoopOtherCore,
}

const FIGURES: usize = 5;
const NAMES: [&str; FIGURES] = [
    "interrupt same core",
    "thread same core",
    "interrupt other core",
    "thread other core",
    "bare-loop stall other core",
];

/// The worst case of each figure, in microseconds, and its number of samples.
static WORST: [AtomicU32; FIGURES] = [const { AtomicU32::new(0) }; FIGURES];
static SAMPLES: [AtomicU32; FIGURES] = [const { AtomicU32::new(0) }; FIGURES];

/// The measured time: from `WINDOW_START` to `WINDOW_END`, or while `WINDOW_OPEN` is set. The times
/// are the low 32 bits of the microseconds since boot.
static WINDOW_START: AtomicU32 = AtomicU32::new(0);
static WINDOW_END: AtomicU32 = AtomicU32::new(0);
static WINDOW_OPEN: AtomicBool = AtomicBool::new(false);

fn now_us() -> u32 {
    Instant::now().duration_since_epoch().as_micros() as u32
}

fn in_window(time: u32) -> bool {
    let after_start = time.wrapping_sub(WINDOW_START.load(Ordering::Acquire)) as i32 >= 0;
    let before_end = WINDOW_OPEN.load(Ordering::Acquire)
        || WINDOW_END.load(Ordering::Acquire).wrapping_sub(time) as i32 >= 0;
    after_start && before_end
}

/// Records a sample of `figure` that was due at `due` and ran at `ran`.
fn record(figure: Figure, due: u32, ran: u32) {
    record_late(figure, due, ran.wrapping_sub(due));
}

fn record_late(figure: Figure, due: u32, late: u32) {
    if in_window(due) {
        WORST[figure as usize].fetch_max(late, Ordering::Relaxed);
        SAMPLES[figure as usize].fetch_add(1, Ordering::Relaxed);
    }
}

fn ticks() -> u64 {
    SystemTimer::unit_value(Unit::Unit0)
}

/// Ticks of SYSTIMER unit 0 in one microsecond. `Probe::start` sets it.
static TICKS_PER_US: AtomicU32 = AtomicU32::new(1);

/// Returns `REAL_TARGET` of comparator `n`: in period mode, the time of the next alarm, in ticks.
/// LO can change between the reads, so the function reads LO, HI, and LO until the LO values agree.
fn real_target(n: usize) -> u64 {
    let target = esp_hal::peripherals::SYSTIMER::regs().real_target(n);
    let mut lo = target.lo().read().bits();
    loop {
        let hi = target.hi().read().bits() & 0xF_FFFF;
        let again = target.lo().read().bits();
        if again == lo {
            return ((hi as u64) << 32) | lo as u64;
        }
        lo = again;
    }
}

/// A timer alarm in hardware period mode that records the latency of its handler. The due times
/// come from `REAL_TARGET`, so a late entry does not move them. The probe counts early entries and
/// alarms off the grid of the period. It also counts alarms that the clear of the interrupt loses.
struct Probe {
    timer: UnsafeCell<Option<PeriodicTimer<'static, Blocking>>>,
    comparator: usize,
    /// The first due time, and the due time of the next entry, in ticks.
    first: UnsafeCell<u64>,
    due: UnsafeCell<u64>,
    early: AtomicU32,
    off_grid: AtomicU32,
    lost: AtomicU32,
    figure: Figure,
}

// SAFETY: `start` stores the timer and the due times with interrupts masked, before the first
// alarm. Then only the handler uses them.
unsafe impl Sync for Probe {}

impl Probe {
    const fn new(figure: Figure, comparator: usize) -> Self {
        Self {
            timer: UnsafeCell::new(None),
            comparator,
            first: UnsafeCell::new(0),
            due: UnsafeCell::new(0),
            early: AtomicU32::new(0),
            off_grid: AtomicU32::new(0),
            lost: AtomicU32::new(0),
            figure,
        }
    }

    fn start(&self, mut timer: PeriodicTimer<'static, Blocking>, handler: InterruptHandler) {
        TICKS_PER_US.store(
            (SystemTimer::ticks_per_second() / 1_000_000) as u32,
            Ordering::Relaxed,
        );
        let period = period_ticks();
        timer.set_interrupt_handler(handler);
        // Masked on this core only, so that the handler does not run before the due times are
        // stored.
        let token = unsafe { SingleCoreInterruptLock.enter() };
        timer.listen();
        // SAFETY: see the `Sync` implementation.
        let timer = unsafe { (*self.timer.get()).insert(timer) };
        let before = ticks();
        timer.start(PERIOD).unwrap();
        let next = real_target(self.comparator);
        // The hardware sets the first alarm one period after a count inside `start()`. So the
        // first alarm is the first time at or after `before + period` on the grid of `next`.
        let first = next - next.saturating_sub(before + period) / period * period;
        // SAFETY: see the `Sync` implementation.
        unsafe {
            *self.first.get() = first;
            *self.due.get() = first;
        }
        unsafe { SingleCoreInterruptLock.exit(token) };
    }

    fn run(&self) {
        let ran = ticks();
        // SAFETY: see the `Sync` implementation.
        unsafe { (*self.timer.get()).as_mut() }
            .unwrap()
            .clear_interrupt();
        // The interrupt can be pending again after the clear. The next entry then serves an alarm
        // that is one period before `REAL_TARGET`.
        let period = period_ticks();
        let mut next = real_target(self.comparator);
        if esp_hal::peripherals::SYSTIMER::regs()
            .int_raw()
            .read()
            .target(self.comparator as u8)
            .bit_is_set()
        {
            next = real_target(self.comparator) - period;
        }
        // SAFETY: see the `Sync` implementation.
        let (first, due) = unsafe { (*self.first.get(), &mut *self.due.get()) };
        if (next - first) % period != 0 {
            self.off_grid.fetch_add(1, Ordering::Relaxed);
        }
        if ran < *due {
            self.early.fetch_add(1, Ordering::Relaxed);
            return;
        }
        let per_us = TICKS_PER_US.load(Ordering::Relaxed) as u64;
        record_late(
            self.figure,
            (*due / per_us) as u32,
            ((ran - *due) / per_us) as u32,
        );
        // This entry serves the alarms from `due` to `ran`. A later alarm before the clear is lost.
        let served = (ran - *due) / period + 1;
        if next > *due + served * period {
            self.lost.fetch_add(1, Ordering::Relaxed);
        }
        *due = next;
    }
}

fn period_ticks() -> u64 {
    PERIOD.as_micros() * TICKS_PER_US.load(Ordering::Relaxed) as u64
}

static PROBE_SAME: Probe = Probe::new(Figure::InterruptSameCore, 0);
#[cfg(multi_core)]
static PROBE_OTHER: Probe = Probe::new(Figure::InterruptOtherCore, 1);

#[handler]
fn probe_same_handler() {
    PROBE_SAME.run();
}

#[cfg(multi_core)]
#[handler]
fn probe_other_handler() {
    PROBE_OTHER.run();
}

/// Delays the current thread by [`PERIOD`] in a loop, and records each delay's latency in `figure`.
fn measure_thread(figure: Figure) -> ! {
    loop {
        let due = Instant::now() + PERIOD;
        CurrentThreadHandle::get().delay_until(due);
        record(
            figure,
            due.duration_since_epoch().as_micros() as u32,
            now_us(),
        );
    }
}

const ROWS: [&str; 5] = [
    "no operation",
    "read 16 KiB",
    "write 4 KiB",
    "erase 4 KiB",
    "erase 64 KiB",
];

const HEADS: [(&str, &str); FIGURES] = [
    ("interrupt", "same"),
    ("thread", "same"),
    ("interrupt", "other"),
    ("thread", "other"),
    ("bare loop", "other"),
];

/// One line of a table. The logger prints whole lines, so a row is written here first.
struct Line {
    text: [u8; 128],
    len: usize,
}

impl Line {
    const fn new() -> Self {
        Self {
            text: [0; 128],
            len: 0,
        }
    }

    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.text[..self.len]).unwrap_or("")
    }
}

impl core::fmt::Write for Line {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let end = self.len + s.len();
        let Some(text) = self.text.get_mut(self.len..end) else {
            return Err(core::fmt::Error);
        };
        text.copy_from_slice(s.as_bytes());
        self.len = end;
        Ok(())
    }
}

/// The worst case of each figure in each row, and the longest operation, in one part.
struct Summary {
    worst: [[Option<u32>; FIGURES]; ROWS.len()],
    longest: [u32; ROWS.len()],
}

impl Summary {
    const fn new() -> Self {
        Self {
            worst: [[None; FIGURES]; ROWS.len()],
            longest: [0; ROWS.len()],
        }
    }

    fn add(&mut self, row: usize, worst: [Option<u32>; FIGURES], longest: u32) {
        for (cell, new) in self.worst[row].iter_mut().zip(worst) {
            *cell = (*cell).max(new);
        }
        self.longest[row] = self.longest[row].max(longest);
    }

    fn print(&self, title: &str, figures: &[Figure]) {
        use core::fmt::Write;

        report!("{title}");
        for head in [0, 1] {
            let mut line = Line::new();
            let _ = write!(line, "  {:<24}", "");
            for figure in figures {
                let (top, bottom) = HEADS[*figure as usize];
                let text = if head == 0 { top } else { bottom };
                let _ = write!(line, "{text:>10}");
            }
            let text = if head == 0 { "operation" } else { "longest" };
            let _ = write!(line, "{text:>11}");
            report!("{}", line.as_str());
        }
        for (row, name) in ROWS.iter().enumerate() {
            let mut line = Line::new();
            let _ = write!(line, "  {:<24}", name);
            for figure in figures {
                match self.worst[row][*figure as usize] {
                    Some(value) => {
                        let _ = write!(line, "{value:>10}");
                    }
                    None => {
                        let _ = write!(line, "{:>10}", "none");
                    }
                }
            }
            let _ = write!(line, "{:>11}", self.longest[row]);
            report!("{}", line.as_str());
        }
    }
}

/// Runs `operation` `times` times in the measured time, after `prepare` outside it, and prints the
/// figures. Returns the worst cases, and the longest operation in microseconds.
fn measure(
    part: &str,
    name: &str,
    times: u32,
    mut prepare: impl FnMut(),
    mut operation: impl FnMut(),
) -> ([Option<u32>; FIGURES], u32) {
    for figure in 0..FIGURES {
        WORST[figure].store(0, Ordering::Relaxed);
        SAMPLES[figure].store(0, Ordering::Relaxed);
    }
    let mut longest = Duration::ZERO;
    for _ in 0..times {
        prepare();
        WINDOW_START.store(now_us(), Ordering::Release);
        WINDOW_OPEN.store(true, Ordering::Release);
        let started = Instant::now();
        operation();
        let took = Instant::now() - started;
        longest = longest.max(took);
        WINDOW_END.store(now_us(), Ordering::Release);
        WINDOW_OPEN.store(false, Ordering::Release);
        busy_wait(SETTLE);
    }
    report!("{part} {name}: longest {} µs", longest.as_micros());
    let mut worst = [None; FIGURES];
    for figure in 0..FIGURES {
        let samples = SAMPLES[figure].load(Ordering::Relaxed);
        if samples != 0 {
            let value = WORST[figure].load(Ordering::Relaxed);
            report!("  {}: {} µs, {} samples", NAMES[figure], value, samples);
            worst[figure] = Some(value);
        }
    }
    (worst, longest.as_micros() as u32)
}

fn busy_wait(duration: Duration) {
    let end = Instant::now() + duration;
    while Instant::now() < end {}
}

/// Writes a word to each sector of `range`, so that an erase of the range has data to erase.
fn fill_sectors(flash: &mut Flash<'static, Blocking>, range: core::ops::Range<u32>) {
    for sector in range.step_by(SECTOR as usize) {
        // SAFETY: the range is in the booted partition, after the image.
        unsafe { flash.write(sector, &[0x5AA5_C33C]).unwrap() };
    }
}

fn assert_erased(flash: &mut Flash<'static, Blocking>, range: core::ops::Range<u32>) {
    for sector in range.step_by(SECTOR as usize) {
        let mut word = [0u32];
        flash.read(sector, &mut word).unwrap();
        assert_eq!(word[0], u32::MAX, "the erase left data at {sector:#x}");
    }
}

/// Measures during each operation. `block` is a free 64 KiB block of flash.
fn measure_operations(
    part: &str,
    flash: &mut Flash<'static, Blocking>,
    block: u32,
    buffer: &mut [u32; READ_WORDS],
    summary: &mut Summary,
) {
    let data = [0x5AA5_C33Cu32; (SECTOR / 4) as usize];
    let flash = RefCell::new(flash);

    let (worst, longest) = measure(
        part,
        ROWS[0],
        5,
        || {},
        || busy_wait(Duration::from_millis(20)),
    );
    summary.add(0, worst, longest);
    let (worst, longest) = measure(
        part,
        ROWS[1],
        20,
        || {},
        || flash.borrow_mut().read(block, &mut buffer[..]).unwrap(),
    );
    summary.add(1, worst, longest);
    // SAFETY, for each erase and write: the block is in the booted partition, after the image.
    let (worst, longest) = measure(
        part,
        ROWS[2],
        5,
        || unsafe { flash.borrow_mut().erase(block, block + SECTOR).unwrap() },
        || unsafe { flash.borrow_mut().write(block, &data).unwrap() },
    );
    summary.add(2, worst, longest);
    for (row, len, times) in [(3, SECTOR, 5), (4, BLOCK, 2)] {
        let range = block..block + len;
        let (worst, longest) = measure(
            part,
            ROWS[row],
            times,
            || fill_sectors(&mut flash.borrow_mut(), range.clone()),
            || unsafe { flash.borrow_mut().erase(range.start, range.end).unwrap() },
        );
        summary.add(row, worst, longest);
        assert_erased(&mut flash.borrow_mut(), range);
    }
}

/// Runs a bare loop on the other core in part 1, and records its stalls.
#[cfg(multi_core)]
fn bare_loop() -> ! {
    let mut last = now_us();
    loop {
        let now = now_us();
        if in_window(now) || in_window(last) {
            WORST[Figure::BareLoopOtherCore as usize]
                .fetch_max(now.wrapping_sub(last), Ordering::Relaxed);
            SAMPLES[Figure::BareLoopOtherCore as usize].fetch_add(1, Ordering::Relaxed);
        }
        last = now;
    }
}

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    esp_log::init_uart!(peripherals);
    report!(
        "flash-operation-latency: code in PSRAM {}",
        if code_in_psram() { "yes" } else { "no" }
    );

    let mut flash = Flash::new(peripherals.FLASH, FlashConfig::default()).unwrap();
    let block = scratch_blocks(&mut flash, 1);

    static BUFFER: ConstStaticCell<[u32; READ_WORDS]> = ConstStaticCell::new([0; READ_WORDS]);
    let buffer = BUFFER.take();

    let mut part_1 = Summary::new();
    #[cfg(multi_core)]
    let mut part_2 = Summary::new();

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

    let systimer = SystemTimer::new(peripherals.SYSTIMER);
    PROBE_SAME.start(PeriodicTimer::new(systimer.alarm0), probe_same_handler);

    static THREAD_STACK: ConstStaticCell<Stack<4096>> = ConstStaticCell::new(Stack::new());
    CurrentThreadHandle::get().set_priority(1);
    ThreadSpawner::from_static(THREAD_STACK.take())
        .with_priority(2)
        .with_pinned_to(Cpu::ProCpu)
        .spawn(|| measure_thread(Figure::ThreadSameCore));

    #[cfg(not(multi_core))]
    {
        measure_operations("part 1", &mut flash, block, buffer, &mut part_1);
        part_1.print(
            "worst case in µs",
            &[Figure::InterruptSameCore, Figure::ThreadSameCore],
        );
    }

    #[cfg(multi_core)]
    {
        {
            static mut CORE1_STACK: CoreStack<8192> = CoreStack::new();
            // SAFETY: part 2 uses `CPU_CTRL` only after the guard of part 1 drops.
            let mut cpu_control =
                CpuControl::new(unsafe { peripherals.CPU_CTRL.clone_unchecked() });
            // SAFETY: the other core has not started, so it does not use the stack.
            let _guard = cpu_control
                .start_app_core(unsafe { &mut *addr_of_mut!(CORE1_STACK) }, || bare_loop())
                .unwrap();
            measure_operations("part 1", &mut flash, block, buffer, &mut part_1);
        }

        static mut CORE1_RTOS_STACK: CoreStack<8192> = CoreStack::new();
        let alarm = PeriodicTimer::new(systimer.alarm1);
        esp_rtos::start_second_core(
            peripherals.CPU_CTRL,
            unsafe { &mut *addr_of_mut!(CORE1_RTOS_STACK) },
            move || {
                PROBE_OTHER.start(alarm, probe_other_handler);
                measure_thread(Figure::ThreadOtherCore)
            },
        );
        report!("part 2: the other core starts esp-rtos");
        measure_operations("part 2", &mut flash, block, buffer, &mut part_2);

        part_1.print(
            "part 1: worst case in µs, the other core runs a bare loop",
            &[
                Figure::InterruptSameCore,
                Figure::ThreadSameCore,
                Figure::BareLoopOtherCore,
            ],
        );
        part_2.print(
            "part 2: worst case in µs, both cores run esp-rtos",
            &[
                Figure::InterruptSameCore,
                Figure::ThreadSameCore,
                Figure::InterruptOtherCore,
                Figure::ThreadOtherCore,
            ],
        );
    }

    let probes: &[(&str, &Probe)] = &[
        ("same core", &PROBE_SAME),
        #[cfg(multi_core)]
        ("other core", &PROBE_OTHER),
    ];
    for (name, probe) in probes {
        let early = probe.early.load(Ordering::Relaxed);
        let off_grid = probe.off_grid.load(Ordering::Relaxed);
        if early != 0 || off_grid != 0 {
            report!(
                "the interrupt figures are not valid: the {} probe saw {} entries before the due \
                 time and {} alarms off the grid",
                name,
                early,
                off_grid
            );
        }
        let lost = probe.lost.load(Ordering::Relaxed);
        if lost != 0 {
            report!(
                "the {} probe lost {} alarms that fired before the clear of its interrupt",
                name,
                lost
            );
        }
    }
    report!("DONE");
    loop {}
}
