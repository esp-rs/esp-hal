use core::{
    sync::atomic::Ordering,
    task::{Context, Poll},
};

use crate::gpio::{Event, Flex, GpioBank, Input, Pin, WAKERS};

impl Flex<'_> {
    /// Waits until the pin experiences a particular [`Event`].
    ///
    /// The GPIO driver will disable listening for the event once it occurs,
    /// or if the `Future` is dropped - which also means this method is **not**
    /// cancellation-safe, it will always wait for a future event.
    ///
    /// Calling this method overwrites previous [`listen`][Self::listen] operations
    /// for this pin.
    ///
    /// A wait continues through a light sleep, and a pin that waits also ends the sleep, like a
    /// listening pin. There is one exception: a wait for an edge on a pin that is already at the
    /// level at the end of that edge. See [`listen`][Self::listen].
    #[inline]
    #[instability::unstable]
    pub async fn wait_for(&mut self, event: Event) {
        // Make sure this pin is not being processed by an interrupt handler. We need to
        // always take a critical section even if the pin is not listening, because the
        // interrupt handler may be running on another core and the interrupt handler
        // may be in the process of processing the pin if the interrupt status is set -
        // regardless of the pin actually listening or not.
        if self.is_listening() || self.is_interrupt_set() {
            self.unlisten_and_clear();
        }

        // At this point the pin is no longer listening, and not being processed, so we
        // can safely do our setup.

        // Mark pin as async. The interrupt handler clears this bit before processing a
        // pin and unlistens it, so this call will not race with the interrupt
        // handler (because it must have finished before `unlisten` above, or the
        // handler no longer )
        self.pin
            .bank()
            .async_operations()
            .fetch_or(self.pin.mask(), Ordering::Relaxed);

        // Start listening for the event. We only need to do this once, as disabling
        // the interrupt will signal the future to complete.
        self.pin.listen(event);

        PinFuture { pin: self }.await;
    }

    /// Waits until the pin is high.
    ///
    /// See [Self::wait_for] for more information.
    #[inline]
    #[instability::unstable]
    pub async fn wait_for_high(&mut self) {
        self.wait_for(Event::HighLevel).await
    }

    /// Waits until the pin is low.
    ///
    /// See [Self::wait_for] for more information.
    #[inline]
    #[instability::unstable]
    pub async fn wait_for_low(&mut self) {
        self.wait_for(Event::LowLevel).await
    }

    /// Waits for the pin to undergo a transition from low to high.
    ///
    /// See [Self::wait_for] for more information.
    #[inline]
    #[instability::unstable]
    pub async fn wait_for_rising_edge(&mut self) {
        self.wait_for(Event::RisingEdge).await
    }

    /// Waits for the pin to undergo a transition from high to low.
    ///
    /// See [Self::wait_for] for more information.
    #[inline]
    #[instability::unstable]
    pub async fn wait_for_falling_edge(&mut self) {
        self.wait_for(Event::FallingEdge).await
    }

    /// Waits for the pin to undergo any transition, i.e. low to high or high
    /// to low.
    ///
    /// See [Self::wait_for] for more information.
    #[inline]
    #[instability::unstable]
    pub async fn wait_for_any_edge(&mut self) {
        self.wait_for(Event::AnyEdge).await
    }
}

impl Input<'_> {
    #[procmacros::doc_replace]
    /// Waits until the pin experiences a particular [`Event`].
    ///
    /// # Examples
    ///
    /// ```rust, no_run
    /// # {before_snippet}
    /// use esp_hal::gpio::{Event, Input, InputConfig};
    /// let mut input_pin = Input::new(peripherals.GPIO4, InputConfig::default());
    ///
    /// input_pin.wait_for(Event::LowLevel).await;
    /// # {after_snippet}
    /// ```
    ///
    /// # Cancellation Safety
    ///
    /// Not cancellation-safe.
    ///
    /// - Calling this method overwrites previous [`listen`][Self::listen] operations for this pin,
    ///   making it side-effectful.
    /// - Dropping the [`Future`] returned by this method cancels the wait operation. If the event
    ///   occurs after the future is dropped, a subsequent wait operation ignores the event.
    ///
    /// A wait continues through a light sleep, and a pin that waits also ends the sleep, like a
    /// listening pin. There is one exception: a wait for an edge on a pin that is already at the
    /// level at the end of that edge. See [`listen`][Self::listen].
    #[inline]
    #[instability::unstable]
    pub async fn wait_for(&mut self, event: Event) {
        self.pin.wait_for(event).await
    }

    #[procmacros::doc_replace]
    /// Waits until the pin is high.
    ///
    /// See [Self::wait_for] for more information.
    ///
    /// # Examples
    ///
    /// ```rust, no_run
    /// # {before_snippet}
    /// use esp_hal::gpio::{Event, Input, InputConfig};
    /// let mut input_pin = Input::new(peripherals.GPIO4, InputConfig::default());
    ///
    /// input_pin.wait_for_high().await;
    /// # {after_snippet}
    /// ```
    #[inline]
    pub async fn wait_for_high(&mut self) {
        self.pin.wait_for_high().await
    }

    #[procmacros::doc_replace]
    /// Waits until the pin is low.
    ///
    /// See [Self::wait_for] for more information.
    ///
    /// # Examples
    ///
    /// ```rust, no_run
    /// # {before_snippet}
    /// use esp_hal::gpio::{Event, Input, InputConfig};
    /// let mut input_pin = Input::new(peripherals.GPIO4, InputConfig::default());
    ///
    /// input_pin.wait_for_low().await;
    /// # {after_snippet}
    /// ```
    #[inline]
    pub async fn wait_for_low(&mut self) {
        self.pin.wait_for_low().await
    }

    #[procmacros::doc_replace]
    /// Waits for the pin to undergo a transition from low to high.
    ///
    /// See [Self::wait_for] for more information.
    ///
    /// # Examples
    ///
    /// ```rust, no_run
    /// # {before_snippet}
    /// use esp_hal::gpio::{Event, Input, InputConfig};
    /// let mut input_pin = Input::new(peripherals.GPIO4, InputConfig::default());
    ///
    /// input_pin.wait_for_rising_edge().await;
    /// # {after_snippet}
    /// ```
    #[inline]
    pub async fn wait_for_rising_edge(&mut self) {
        self.pin.wait_for_rising_edge().await
    }

    #[procmacros::doc_replace]
    /// Waits for the pin to undergo a transition from high to low.
    ///
    /// See [Self::wait_for] for more information.
    ///
    /// # Examples
    ///
    /// ```rust, no_run
    /// # {before_snippet}
    /// use esp_hal::gpio::{Event, Input, InputConfig};
    /// let mut input_pin = Input::new(peripherals.GPIO4, InputConfig::default());
    ///
    /// input_pin.wait_for_falling_edge().await;
    /// # {after_snippet}
    /// ```
    #[inline]
    pub async fn wait_for_falling_edge(&mut self) {
        self.pin.wait_for_falling_edge().await
    }

    #[procmacros::doc_replace]
    /// Waits for the pin to undergo any transition, i.e. low to high or high
    /// to low.
    ///
    /// See [Self::wait_for] for more information.
    ///
    /// # Examples
    ///
    /// ```rust, no_run
    /// # {before_snippet}
    /// use esp_hal::gpio::{Event, Input, InputConfig};
    /// let mut input_pin = Input::new(peripherals.GPIO4, InputConfig::default());
    ///
    /// input_pin.wait_for_any_edge().await;
    /// # {after_snippet}
    /// ```
    #[inline]
    pub async fn wait_for_any_edge(&mut self) {
        self.pin.wait_for_any_edge().await
    }
}

#[must_use = "futures do nothing unless you `.await` or poll them"]
struct PinFuture<'f, 'd> {
    pin: &'f mut Flex<'d>,
}

impl PinFuture<'_, '_> {
    fn bank(&self) -> GpioBank {
        self.pin.pin.bank()
    }

    fn mask(&self) -> u32 {
        self.pin.pin.mask()
    }

    fn is_done(&self) -> bool {
        // Only the interrupt handler should clear the async bit, and only if the
        // specific pin is handling an interrupt. This way the user may clear the
        // interrupt status without worrying about the async bit being cleared.
        self.bank().async_operations().load(Ordering::Acquire) & self.mask() == 0
    }
}

impl core::future::Future for PinFuture<'_, '_> {
    type Output = ();

    fn poll(self: core::pin::Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
        // Clone and drop outside the mutex. Waker callbacks can call GPIO methods.
        let mut waker = Some(cx.waker().clone());
        WAKERS
            .try_lock(|wakers| {
                if self.is_done() {
                    return Poll::Ready(());
                }

                core::mem::swap(&mut wakers[self.pin.pin.number() as usize], &mut waker);
                Poll::Pending
            })
            .unwrap_or_else(|| {
                // A wake callback on the other core may need a lock held by this task.
                cx.waker().wake_by_ref();
                Poll::Pending
            })
    }
}

impl Drop for PinFuture<'_, '_> {
    fn drop(&mut self) {
        if !self.is_done() {
            self.pin.unlisten_and_clear();
        }
    }
}
