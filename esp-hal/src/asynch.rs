//! Asynchronous utilities.
use core::task::Waker;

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

/// Waker slots for drivers that synchronize access to the whole array.
pub(crate) struct Wakers<const N: usize>([Option<Waker>; N]);

impl<const N: usize> Wakers<N> {
    pub(crate) const fn new() -> Self {
        Self([const { None }; N])
    }

    pub(crate) fn register(&mut self, index: usize, waker: &Waker) {
        match &mut self.0[index] {
            Some(current) => current.clone_from(waker),
            slot @ None => *slot = Some(waker.clone()),
        }
    }

    pub(crate) fn take(&mut self, index: usize) -> Option<Waker> {
        self.0.get_mut(index).and_then(Option::take)
    }

    fn wake_by_ref(&self, index: usize) {
        if let Some(waker) = &self.0[index] {
            waker.wake_by_ref();
        }
    }
}

/// Utility struct to register and wake a waker.
///
/// Waker callbacks must not reenter the same `AtomicWaker`.
pub struct AtomicWaker {
    waker: NonReentrantMutex<Wakers<1>>,
}

impl core::panic::RefUnwindSafe for AtomicWaker {}

impl AtomicWaker {
    /// Creates a new `AtomicWaker`.
    #[allow(clippy::new_without_default)]
    pub const fn new() -> Self {
        Self {
            waker: NonReentrantMutex::new(Wakers::new()),
        }
    }

    /// Registers a waker. Overwrites the previous waker, if any.
    #[inline]
    pub fn register(&self, w: &Waker) {
        self.waker.with(|wakers| wakers.register(0, w));
    }

    /// Wakes the registered waker, if any, and keeps it registered.
    #[crate::ram]
    pub fn wake(&self) {
        self.waker.with(|wakers| wakers.wake_by_ref(0));
    }
}
