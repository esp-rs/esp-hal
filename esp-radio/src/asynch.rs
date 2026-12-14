//! Asynchronous utilities.
use core::task::Waker;

use embassy_sync::waitqueue::AtomicWaker as EmbassyAtomicWaker;

/// Utility struct to register and wake a waker.
pub struct AtomicWaker {
    waker: EmbassyAtomicWaker,
}

impl AtomicWaker {
    /// Create a new `AtomicWaker`.
    #[allow(clippy::new_without_default)]
    pub const fn new() -> Self {
        Self {
            waker: EmbassyAtomicWaker::new(),
        }
    }

    /// Register a waker. Overwrites the previous waker, if any.
    #[inline]
    pub fn register(&self, w: &Waker) {
        self.waker.register(w);
    }

    /// Wake the registered waker, if any.
    #[esp_hal::ram]
    pub fn wake(&self) {
        self.waker.wake();
    }
}
