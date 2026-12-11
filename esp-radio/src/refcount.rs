use core::sync::atomic::Ordering;

use portable_atomic::AtomicU32;

// Refcount of 1 is special, indicating that the radio is being initialized or deinitialized. If a
// caller encounters this state, it must wait until the refcount changes.

/// A resource guard that uses a lock-free reference count to track usage.
///
/// A caller that finds the resource being initialized or deinitialized sleeps, so that the thread
/// doing it runs even if it has a lower priority. Interrupt handlers and code with interrupts
/// masked spin instead. Only a caller that holds no reference can find the resource in that state.
pub(crate) struct Refcount(AtomicU32);

impl Refcount {
    pub const fn new() -> Self {
        Self(AtomicU32::new(0))
    }

    fn wait() {
        // Builds with only the IEEE 802.15.4 driver have no scheduler to sleep with.
        #[cfg(any(feature = "wifi", feature = "ble"))]
        if !interrupts_masked() && crate::preempt::initialized() {
            crate::preempt::usleep(1000);
        }
    }

    pub fn increment(&self, on_first: impl FnOnce()) {
        loop {
            let op = self
                .0
                .fetch_update(Ordering::Release, Ordering::Acquire, |old| {
                    if old == 1 { None } else { Some(old + 1) }
                });

            match op {
                Ok(0) => {
                    on_first();
                    self.0.store(2, Ordering::Release);
                    break;
                }
                Ok(_) => break,
                Err(_) => Self::wait(),
            }
        }
    }

    /// Runs `on_first` and takes the first reference if nobody holds the resource.
    ///
    /// Returns `Ok(false)` without changing the count if the resource is already in use.
    #[cfg(feature = "wifi")]
    pub fn increment_if_unused<E>(
        &self,
        on_first: impl FnOnce() -> Result<(), E>,
    ) -> Result<bool, E> {
        loop {
            match self
                .0
                .compare_exchange(0, 1, Ordering::Acquire, Ordering::Acquire)
            {
                Ok(_) => {
                    return match on_first() {
                        Ok(()) => {
                            self.0.store(2, Ordering::Release);
                            Ok(true)
                        }
                        Err(e) => {
                            self.0.store(0, Ordering::Release);
                            Err(e)
                        }
                    };
                }
                Err(1) => Self::wait(),
                Err(_) => return Ok(false),
            }
        }
    }

    /// Returns whether more than one user holds the resource.
    #[cfg(feature = "wifi")]
    pub fn is_shared(&self) -> bool {
        // A single user is stored as 2, see the note on refcount 1 above.
        self.0.load(Ordering::Acquire) > 2
    }

    pub fn decrement(&self, on_last: impl FnOnce()) {
        loop {
            let op = self
                .0
                .fetch_update(Ordering::Release, Ordering::Acquire, |old| {
                    if old == 1 { None } else { Some(old - 1) }
                });

            match op {
                Ok(2) => {
                    on_last();
                    self.0.store(0, Ordering::Release);
                    break;
                }
                Ok(_) => break,
                Err(_) => Self::wait(),
            }
        }
    }
}

/// Returns whether the caller runs in an interrupt handler or with interrupts masked, where the
/// scheduler cannot switch to another thread.
#[cfg(any(feature = "wifi", feature = "ble"))]
fn interrupts_masked() -> bool {
    !crate::hal::interrupt::RunLevel::current().is_thread()
        || cfg_select! {
            riscv => !crate::hal::riscv::register::mstatus::read().mie(),
            // `PS.INTLEVEL` is the run level.
            xtensa => false,
        }
}
