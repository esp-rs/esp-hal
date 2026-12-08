//! Blocking waits on the UART that let the chip enter light sleep.

use esp_hal::{
    Blocking,
    uart::{RxActivity, UartRx},
};

use crate::signal::Signal;

/// Extends the blocking [`UartRx`] with waits that block the current thread.
pub trait UartRxExt {
    /// Blocks the current thread until activity on the RX line, and lets the chip enter light
    /// sleep meanwhile.
    ///
    /// The driver holds a `WakeLock` for its whole life, except during this wait. When the wait
    /// returns, the driver holds the lock again, so the chip stays awake for the next read.
    ///
    /// Returns [`RxActivity::Wakeup`] when the RX line ends a light sleep, and
    /// [`RxActivity::Data`] when the FIFO holds data. See
    /// [`SuspendedUartRx::activity`][esp_hal::uart::SuspendedUartRx::activity].
    ///
    /// The wait binds the interrupt handler of the driver, which replaces the one that
    /// `Uart::set_interrupt_handler` installs. The wait unbinds it when it returns, so a handler
    /// that was installed before has to be installed again.
    ///
    /// This function panics if it is called from an interrupt handler.
    fn wait_for_wakeup(&mut self) -> RxActivity;
}

impl UartRxExt for UartRx<'_, Blocking> {
    fn wait_for_wakeup(&mut self) -> RxActivity {
        let signal = Signal::new();
        let mut suspended = self.suspend();
        suspended.set_interrupt_handler(suspended.interrupt_handler());
        // Dropping `suspended` unregisters the waker, before `signal` is dropped.
        suspended.register_waker(&unsafe { signal.waker_unchecked() });
        suspended.listen();

        loop {
            if let Some(activity) = suspended.activity() {
                return activity;
            }
            signal.wait();
        }
    }
}
