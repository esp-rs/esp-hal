//! Signals from interrupt handlers to threads.
//!
//! A [`Signal`] wakes a thread from an interrupt handler. The handler calls [`Signal::signal`],
//! and the thread blocks in [`Signal::wait`] until then. The signal remembers a `signal` that
//! comes before the `wait`, so a thread can check its condition, and then wait, without missing
//! an event that arrives in between.
//!
//! ## Example
//!
//! ```rust, no_run
#![doc = esp_hal::before_snippet!()]
//! use esp_hal::{handler, timer::timg::TimerGroup};
//! use esp_rtos::signal::Signal;
//!
//! static DATA_READY: Signal = Signal::new();
//!
//! #[handler]
//! fn data_ready_handler() {
//!     // Clear the interrupt of the peripheral here, then wake the thread.
//!     DATA_READY.signal();
//! }
//!
//! let timg0 = TimerGroup::new(peripherals.TIMG0);
//! esp_rtos::start(timg0.timer0);
//!
//! // Bind `data_ready_handler` to the peripheral, and enable its interrupt.
//! DATA_READY.wait();
#![doc = esp_hal::after_snippet!()]
//! ```

use core::{
    cell::UnsafeCell,
    task::{RawWaker, RawWakerVTable, Waker},
};

use esp_hal::time::{Duration, Instant};

use crate::{SCHEDULER, wait_queue::WaitQueue};

/// A flag that an interrupt handler or a thread sets, and that wakes the threads that wait for it.
///
/// [`Signal::wait`] returns when the flag is set, and clears it. A `signal` that comes before the
/// `wait` is not lost. More `signal` calls before a `wait` count once.
///
/// Every waiting thread wakes, but only one of them sees the flag. The others wait again. Use one
/// signal per waiting thread.
pub struct Signal {
    state: UnsafeCell<SignalState>,
}

struct SignalState {
    signaled: bool,
    waiters: WaitQueue,
}

// The state is only accessed with the scheduler lock held.
unsafe impl Send for Signal {}
unsafe impl Sync for Signal {}

impl Default for Signal {
    fn default() -> Self {
        Self::new()
    }
}

impl Signal {
    /// Creates a signal that is not set.
    pub const fn new() -> Self {
        Self {
            state: UnsafeCell::new(SignalState {
                signaled: false,
                waiters: WaitQueue::new(),
            }),
        }
    }

    /// Sets the signal, and wakes the waiting threads.
    ///
    /// Interrupt handlers can call this function.
    pub fn signal(&self) {
        SCHEDULER.with(|scheduler| {
            let state = unsafe { &mut *self.state.get() };
            state.signaled = true;
            state.waiters.notify(scheduler);
        });
    }

    /// Clears the signal.
    pub fn reset(&self) {
        SCHEDULER.with(|_scheduler| unsafe { (*self.state.get()).signaled = false });
    }

    /// Blocks the current thread until the signal is set, then clears it.
    ///
    /// Returns at once if the signal is already set.
    ///
    /// This function panics if it is called from an interrupt handler.
    pub fn wait(&self) {
        crate::assert_thread_mode("Signal::wait");

        loop {
            let signaled = SCHEDULER.with(|scheduler| {
                let state = unsafe { &mut *self.state.get() };
                if state.signaled {
                    state.signaled = false;
                    true
                } else {
                    state
                        .waiters
                        .wait_with_deadline(scheduler, Instant::EPOCH + Duration::MAX);
                    false
                }
            });

            if signaled {
                break;
            }
        }
    }

    /// Returns a waker that sets the signal.
    ///
    /// The waker lets an async API, for example a driver that wakes a waker from its interrupt
    /// handler, wake a thread.
    pub fn waker(&'static self) -> Waker {
        unsafe { self.waker_unchecked() }
    }

    /// Returns a waker that sets the signal.
    ///
    /// # Safety
    ///
    /// The waker, and its clones, must not be used after the signal is dropped.
    pub(crate) unsafe fn waker_unchecked(&self) -> Waker {
        unsafe { Waker::from_raw(raw_waker(self)) }
    }
}

fn raw_waker(signal: *const Signal) -> RawWaker {
    RawWaker::new(signal.cast(), &VTABLE)
}

static VTABLE: RawWakerVTable = RawWakerVTable::new(
    |signal| raw_waker(signal.cast()),
    |signal| unsafe { (*signal.cast::<Signal>()).signal() },
    |signal| unsafe { (*signal.cast::<Signal>()).signal() },
    |_| {},
);
