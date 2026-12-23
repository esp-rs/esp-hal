//! Asynchronous utilities.
use core::{cell::Cell, task::Waker};

use esp_sync::NonReentrantMutex;

// Keep this list in sync with the drivers that wait for a deadline.
#[cfg(any(
    i2c_master_driver_supported,
    sdmmc_driver_supported,
    ethernet_driver_supported
))]
mod deadline {
    use core::{
        future::poll_fn,
        task::{Context, Poll},
    };

    use crate::time::Instant;

    /// Arranges for the task behind `cx` to be polled again no later than `deadline`.
    ///
    /// With the `embassy-time-05` feature this schedules a timer wake-up. Without it, the task is
    /// woken immediately, so it keeps busy-polling until the deadline.
    pub(crate) fn wake_at(deadline: Instant, cx: &mut Context<'_>) {
        cfg_select! {
            feature = "embassy-time-05" => {
                use core::future::Future;

                let remaining = deadline.saturating_sub(Instant::now());
                let mut timer = embassy_time_05::Timer::after_micros(remaining.as_micros());
                let _ = core::pin::Pin::new(&mut timer).poll(cx);
            }
            _ => {
                let _ = deadline;
                cx.waker().wake_by_ref();
            }
        }
    }

    /// Waits until `deadline`. See [`wake_at`].
    pub(crate) async fn wait_until(deadline: Instant) {
        poll_fn(|cx| {
            if Instant::now() >= deadline {
                Poll::Ready(())
            } else {
                wake_at(deadline, cx);
                Poll::Pending
            }
        })
        .await
    }
}

#[cfg(any(
    i2c_master_driver_supported,
    sdmmc_driver_supported,
    ethernet_driver_supported
))]
pub(crate) use deadline::{wait_until, wake_at};

/// Utility struct to register and wake a waker.
pub struct AtomicWaker {
    waker: NonReentrantMutex<Cell<Option<Waker>>>,
}

impl core::panic::RefUnwindSafe for AtomicWaker {}

impl AtomicWaker {
    /// Creates a new `AtomicWaker`.
    #[allow(clippy::new_without_default)]
    pub const fn new() -> Self {
        Self {
            waker: NonReentrantMutex::new(Cell::new(None)),
        }
    }

    /// Registers a waker. Overwrites the previous waker, if any.
    #[inline]
    pub fn register(&self, w: &Waker) {
        self.waker.with(|cell| {
            cell.set(match cell.replace(None) {
                Some(w2) if (w2.will_wake(w)) => Some(w2),
                _ => Some(w.clone()),
            })
        })
    }

    /// Wakes the registered waker, if any.
    #[crate::ram]
    pub fn wake(&self) {
        self.waker.with(|cell| {
            if let Some(w) = cell.replace(None) {
                w.wake_by_ref();
                cell.set(Some(w));
            }
        })
    }
}
