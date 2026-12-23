//! Synchronization primitives for ESP32 devices
//!
//! ## Feature Flags
#![doc = document_features::document_features!(feature_label = r#"<span class="stab portability"><code>{feature}</code></span>"#)]
#![doc(html_logo_url = "https://docs.espressif.com/projects/rust/esp-rs-grey-bg.svg")]
#![cfg_attr(xtensa, feature(asm_experimental_arch))]
#![deny(missing_docs, rust_2018_idioms, rustdoc::all)]
// Don't trip up on broken/private links when running semver-checks
#![cfg_attr(
    semver_checks,
    allow(rustdoc::private_intra_doc_links, rustdoc::broken_intra_doc_links)
)]
#![no_std]

// MUST be the first module
mod fmt;

use core::{
    cell::UnsafeCell,
    marker::PhantomData,
    sync::atomic::{AtomicU32, Ordering},
};

// The macros exist and can use log-04, but they aren't used currently. To keep
// fmt.rs copy-paste friendly, we just ignore the unused dependency.
#[cfg(feature = "log-04")]
use log_04 as _;

pub mod raw;

use raw::{RawLock, SingleCoreInterruptLock};

/// Opaque token that can be used to release a lock.
// The interpretation of this value depends on the lock type that created it,
// but bit #31 is reserved for the reentry flag.
//
// Xtensa: PS has 15 useful bits. Bits 12..16 and 19..32 are unused, so we can
// use bit #31 as our reentry flag.
// We can assume the reserved bit is 0 otherwise rsil - wsr pairings would be
// undefined behavior: Quoting the ISA summary, table 64:
// Writing a non-zero value to these fields results in undefined processor
// behavior.
//
// Risc-V: we either get the restore state from bit 3 of mstatus, or
// we create the restore state from the current Priority, which is at most 31.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RestoreState(u32, PhantomData<*const ()>);

impl RestoreState {
    const REENTRY_FLAG: u32 = 1 << 31;

    /// Creates a new RestoreState from a raw inner state.
    ///
    /// # Safety
    ///
    /// The `inner` value must be appropriate for the [RawMutex] implementation that creates it.
    #[inline]
    pub const unsafe fn new(inner: u32) -> Self {
        Self(inner, PhantomData)
    }

    /// Returns an invalid RestoreState.
    ///
    /// Note that due to the safety contract of [`RawLock::enter`]/[`RawLock::exit`], you must not
    /// pass a `RestoreState` obtained from this method to [`RawLock::exit`].
    #[inline]
    pub const fn invalid() -> Self {
        Self(0, PhantomData)
    }

    #[inline]
    fn mark_reentry(&mut self) {
        self.0 |= Self::REENTRY_FLAG;
    }

    #[inline]
    fn is_reentry(self) -> bool {
        self.0 & Self::REENTRY_FLAG != 0
    }

    /// Returns the raw value used to create this RestoreState.
    #[inline]
    pub fn inner(self) -> u32 {
        self.0
    }
}

#[cfg(single_core)]
mod single_core {
    use core::cell::Cell;

    #[repr(transparent)]
    pub(super) struct LockedState {
        locked: Cell<bool>,
    }

    impl LockedState {
        #[inline]
        pub const fn new() -> Self {
            Self {
                locked: Cell::new(false),
            }
        }

        #[inline]
        pub fn lock(&self, lock: &impl crate::RawLock, reentrant: bool) -> crate::RestoreState {
            let mut tkn = unsafe { lock.enter() };
            let was_locked = self.locked.replace(true);
            if was_locked {
                if !reentrant {
                    crate::panic_lock_not_reentrant();
                }
                tkn.mark_reentry();
            }
            tkn
        }

        #[inline]
        pub fn try_lock(&self, lock: &impl crate::RawLock) -> Option<crate::RestoreState> {
            let tkn = unsafe { lock.enter() };
            if self.locked.replace(true) {
                unsafe { lock.exit(tkn) };
                None
            } else {
                Some(tkn)
            }
        }

        #[inline]
        pub fn is_locked(&self, lock: &impl crate::RawLock) -> bool {
            let tkn = unsafe { lock.enter() };
            let locked = self.locked.get();
            unsafe { lock.exit(tkn) };
            locked
        }

        /// # Safety:
        ///
        /// This function must only be called if the lock was acquired by the
        /// current thread.
        #[inline]
        pub unsafe fn unlock(&self) {
            self.locked.set(false)
        }
    }
}

#[cfg(multi_core)]
mod multi_core {
    use core::sync::atomic::{AtomicUsize, Ordering};

    // Zero, so that a static mutex is placed in `.bss`.
    const UNUSED_THREAD_ID_VALUE: usize = 0;

    #[inline]
    fn thread_id() -> usize {
        // This method must never return UNUSED_THREAD_ID_VALUE
        cfg_select! {
            // `mhartid` is 0 on the first core.
            all(multi_core, riscv) => riscv::register::mhartid::read() + 1,
            // `PRID` is 0xCDCD on the PRO CPU and 0xABAB on the APP CPU.
            all(multi_core, xtensa) => xtensa_lx::get_processor_id() as usize,
        }
    }

    #[repr(transparent)]
    pub(super) struct LockedState {
        owner: AtomicUsize,
    }

    impl LockedState {
        #[inline]
        pub const fn new() -> Self {
            Self {
                owner: AtomicUsize::new(UNUSED_THREAD_ID_VALUE),
            }
        }

        #[inline]
        pub fn lock(&self, lock: &impl crate::RawLock, reentrant: bool) -> crate::RestoreState {
            // We acquire the lock inside an interrupt-free context to prevent a subtle
            // race condition:
            // In case an interrupt handler tries to lock the same resource, it could win if
            // the current thread is holding the lock but isn't yet in interrupt-free context.
            // If we maintain non-reentrant semantics, this situation would panic.
            // If we allow reentrancy, the interrupt handler would technically be a different
            // context with the same `current_thread_id`, so it would be allowed to lock the
            // resource in a theoretically incorrect way.
            let tkn = unsafe { lock.enter() };
            let current_thread_id = thread_id();

            match self.owner.compare_exchange(
                UNUSED_THREAD_ID_VALUE,
                current_thread_id,
                Ordering::Acquire,
                Ordering::Relaxed,
            ) {
                Ok(_) => tkn,
                Err(owner) => self.lock_contended(lock, tkn, owner, current_thread_id, reentrant),
            }
        }

        #[inline]
        pub fn try_lock(&self, lock: &impl crate::RawLock) -> Option<crate::RestoreState> {
            let tkn = unsafe { lock.enter() };

            match self.owner.compare_exchange(
                UNUSED_THREAD_ID_VALUE,
                thread_id(),
                Ordering::Acquire,
                Ordering::Relaxed,
            ) {
                Ok(_) => Some(tkn),
                Err(_) => {
                    unsafe { lock.exit(tkn) };
                    None
                }
            }
        }

        #[inline]
        pub fn is_locked(&self, _lock: &impl crate::RawLock) -> bool {
            self.owner.load(Ordering::Relaxed) != UNUSED_THREAD_ID_VALUE
        }

        // Code in RAM takes locks, so this function must be in RAM, too.
        #[cold]
        #[procmacros::ram]
        fn lock_contended(
            &self,
            lock: &impl crate::RawLock,
            mut tkn: crate::RestoreState,
            mut owner: usize,
            mut current_thread_id: usize,
            reentrant: bool,
        ) -> crate::RestoreState {
            loop {
                if owner == current_thread_id {
                    if !reentrant {
                        crate::panic_lock_not_reentrant();
                    }
                    tkn.mark_reentry();
                    return tkn;
                }

                unsafe { lock.exit(tkn) };
                tkn = unsafe { lock.enter() };
                // The thread may have been resumed on the other core while interrupts were enabled.
                current_thread_id = thread_id();

                match self.owner.compare_exchange(
                    UNUSED_THREAD_ID_VALUE,
                    current_thread_id,
                    Ordering::Acquire,
                    Ordering::Relaxed,
                ) {
                    Ok(_) => return tkn,
                    Err(o) => owner = o,
                }
            }
        }

        /// # Safety:
        ///
        /// This function must only be called if the lock was acquired by the
        /// current thread.
        #[inline]
        pub unsafe fn unlock(&self) {
            #[cfg(debug_assertions)]
            if self.owner.load(Ordering::Relaxed) != thread_id() {
                panic_attempt_unlock_not_owned();
            }
            self.owner.store(UNUSED_THREAD_ID_VALUE, Ordering::Release);
        }
    }

    #[cfg(debug_assertions)]
    #[inline(never)]
    #[cold]
    fn panic_attempt_unlock_not_owned() -> ! {
        panic!("tried to unlock a mutex locked on a different thread");
    }
}

cfg_select! {
    multi_core => {
        use multi_core::LockedState;
    }
    _ => {
        use single_core::LockedState;
    }
}

/// A generic lock that wraps a [`RawLock`] implementation and tracks
/// whether the caller has locked recursively.
pub struct GenericRawMutex<L: RawLock> {
    lock: L,
    inner: LockedState,
}

// Safety: LockedState ensures thread-safety
unsafe impl<L: RawLock> Sync for GenericRawMutex<L> {}

impl<L: RawLock> GenericRawMutex<L> {
    /// Create a new lock.
    pub const fn new(lock: L) -> Self {
        Self {
            lock,
            inner: LockedState::new(),
        }
    }

    /// Acquires the lock.
    ///
    /// # Safety
    ///
    /// - Each release call must be paired with an acquire call.
    /// - The returned token must be passed to the corresponding `release` call.
    /// - The caller must ensure to release the locks in the reverse order they were acquired.
    #[inline]
    unsafe fn acquire(&self, reentrant: bool) -> RestoreState {
        self.inner.lock(&self.lock, reentrant)
    }

    /// Releases the lock.
    ///
    /// # Safety
    ///
    /// - This function must only be called if the lock was acquired by the current thread.
    /// - The caller must ensure to release the locks in the reverse order they were acquired.
    /// - Each release call must be paired with an acquire call.
    #[inline]
    unsafe fn release(&self, token: RestoreState) {
        if !token.is_reentry() {
            unsafe {
                self.inner.unlock();

                self.lock.exit(token)
            }
        }
    }

    /// Runs the callback with this lock locked.
    ///
    /// Note that this function is not reentrant, calling it reentrantly will
    /// panic.
    #[inline]
    pub fn lock_non_reentrant<R>(&self, f: impl FnOnce() -> R) -> R {
        let _token = LockGuard::new_non_reentrant(self);
        f()
    }

    /// Runs the callback with this lock locked.
    #[inline]
    pub fn lock<R>(&self, f: impl FnOnce() -> R) -> R {
        let _token = LockGuard::new_reentrant(self);
        f()
    }

    #[inline]
    fn try_lock_non_reentrant<R>(&self, f: impl FnOnce() -> R) -> Option<R> {
        let _token = LockGuard::try_new(self)?;
        Some(f())
    }

    #[inline]
    fn is_locked(&self) -> bool {
        self.inner.is_locked(&self.lock)
    }
}

// Safety: `LockedState` lets only one context hold the lock at a time.
unsafe impl<L: RawLock> mutex_traits::ScopedRawMutex for GenericRawMutex<L> {
    #[inline]
    fn try_with_lock<R>(&self, f: impl FnOnce() -> R) -> Option<R> {
        self.try_lock_non_reentrant(f)
    }

    /// Locks this mutex, runs `f`, and unlocks it.
    ///
    /// # Panics
    ///
    /// Panics if the current context already holds the lock.
    #[inline]
    fn with_lock<R>(&self, f: impl FnOnce() -> R) -> R {
        self.lock_non_reentrant(f)
    }

    #[inline]
    fn is_locked(&self) -> bool {
        GenericRawMutex::is_locked(self)
    }
}

/// A mutual exclusion primitive.
///
/// This lock disables interrupts on the current core while locked.
#[cfg_attr(
    multi_core,
    doc = r#"It needs a bit of memory, but it does not take a global critical
    section, making it preferable for use in multi-core systems."#
)]
pub struct RawMutex {
    inner: GenericRawMutex<SingleCoreInterruptLock>,
}

impl Default for RawMutex {
    #[inline]
    fn default() -> Self {
        Self::new()
    }
}

impl RawMutex {
    /// Create a new lock.
    #[inline]
    pub const fn new() -> Self {
        Self {
            inner: GenericRawMutex::new(SingleCoreInterruptLock),
        }
    }

    /// Acquires the lock.
    ///
    /// # Safety
    ///
    /// - Each release call must be paired with an acquire call.
    /// - The returned token must be passed to the corresponding `release` call.
    /// - The caller must ensure to release the locks in the reverse order they were acquired.
    #[inline]
    pub unsafe fn acquire(&self) -> RestoreState {
        unsafe { self.inner.acquire(true) }
    }

    /// Releases the lock.
    ///
    /// # Safety
    ///
    /// - This function must only be called if the lock was acquired by the current thread.
    /// - The caller must ensure to release the locks in the reverse order they were acquired.
    /// - Each release call must be paired with an acquire call.
    #[inline]
    pub unsafe fn release(&self, token: RestoreState) {
        unsafe {
            self.inner.release(token);
        }
    }

    /// Runs the callback with this lock locked.
    ///
    /// Note that this function is not reentrant, calling it reentrantly will
    /// panic.
    #[inline]
    pub fn lock_non_reentrant<R>(&self, f: impl FnOnce() -> R) -> R {
        self.inner.lock_non_reentrant(f)
    }

    /// Runs the callback with this lock locked.
    #[inline]
    pub fn lock<R>(&self, f: impl FnOnce() -> R) -> R {
        self.inner.lock(f)
    }
}

unsafe impl embassy_sync_08::blocking_mutex::raw::RawMutex for RawMutex {
    #[allow(clippy::declare_interior_mutable_const)]
    const INIT: Self = Self::new();

    fn lock<R>(&self, f: impl FnOnce() -> R) -> R {
        self.inner.lock(f)
    }
}

impl mutex_traits::ConstInit for RawMutex {
    #[allow(clippy::declare_interior_mutable_const)]
    const INIT: Self = Self::new();
}

// Safety: `LockedState` lets only one context hold the lock at a time.
unsafe impl mutex_traits::ScopedRawMutex for RawMutex {
    #[inline]
    fn try_with_lock<R>(&self, f: impl FnOnce() -> R) -> Option<R> {
        self.inner.try_lock_non_reentrant(f)
    }

    /// Locks this mutex, runs `f`, and unlocks it.
    ///
    /// # Panics
    ///
    /// Panics if the current context already holds the lock.
    #[inline]
    fn with_lock<R>(&self, f: impl FnOnce() -> R) -> R {
        self.inner.lock_non_reentrant(f)
    }

    #[inline]
    fn is_locked(&self) -> bool {
        self.inner.is_locked()
    }
}

/// A [`RawMutex`] that keeps its restore state, and counts nested acquisitions.
///
/// This lock is meant for C code that does not pass the restore state from the acquire to the
/// release. Only the outermost release gives the mutex back.
pub struct CountingLock {
    lock: RawMutex,
    nesting: AtomicU32,
    token: AtomicU32,
}

impl Default for CountingLock {
    #[inline]
    fn default() -> Self {
        Self::new()
    }
}

impl CountingLock {
    /// Creates a new lock.
    #[inline]
    pub const fn new() -> Self {
        Self {
            lock: RawMutex::new(),
            nesting: AtomicU32::new(0),
            token: AtomicU32::new(0),
        }
    }

    /// Acquires the lock.
    ///
    /// # Safety
    ///
    /// - Each acquisition must be paired with a [`Self::release`] on the same core.
    /// - The caller must ensure to release the locks in the reverse order they were acquired.
    #[inline(always)]
    pub unsafe fn acquire(&self) {
        // The counters are only accessed with the mutex held, so they need no read-modify-write
        // atomics, which some chips lack.
        let token = unsafe { self.lock.acquire() };
        let nesting = self.nesting();
        self.nesting.store(nesting + 1, Ordering::Relaxed);
        if nesting == 0 {
            self.token.store(token.inner(), Ordering::Relaxed);
        } else {
            // A nested acquisition gets a reentry token, and its release keeps the mutex.
            unsafe { self.lock.release(token) };
        }
    }

    /// Releases the lock.
    ///
    /// # Panics
    ///
    /// Panics if the lock is not acquired.
    ///
    /// # Safety
    ///
    /// - Each release must be paired with an earlier [`Self::acquire`] on the same core.
    /// - The caller must ensure to release the locks in the reverse order they were acquired.
    #[inline(always)]
    pub unsafe fn release(&self) {
        let nesting = self.nesting();
        if nesting == 0 {
            panic_release_not_acquired();
        }
        self.nesting.store(nesting - 1, Ordering::Relaxed);
        if nesting == 1 {
            let token = self.token.load(Ordering::Relaxed);
            unsafe { self.lock.release(RestoreState::new(token)) };
        }
    }

    /// Returns the number of acquisitions that are not released yet.
    #[inline(always)]
    pub fn nesting(&self) -> u32 {
        self.nesting.load(Ordering::Relaxed)
    }

    /// Runs the callback with this lock locked.
    ///
    /// The callback may run inside a [`Self::acquire`]/[`Self::release`] pair on the same core.
    #[inline(always)]
    pub fn lock<R>(&self, f: impl FnOnce() -> R) -> R {
        self.lock.lock(f)
    }
}

#[inline(never)]
#[cold]
fn panic_release_not_acquired() -> ! {
    panic!("CountingLock released without being acquired");
}

/// A non-reentrant (panicking) mutex.
///
/// This is largely equivalent to a `critical_section::Mutex<RefCell<T>>`, but accessing the inner
/// data doesn't hold a critical section on multi-core systems.
pub struct NonReentrantMutex<T> {
    lock_state: RawMutex,
    data: UnsafeCell<T>,
}

impl<T> NonReentrantMutex<T> {
    /// Create a new instance
    pub const fn new(data: T) -> Self {
        Self {
            lock_state: RawMutex::new(),
            data: UnsafeCell::new(data),
        }
    }

    /// Provide exclusive access to the protected data to the given closure.
    ///
    /// Calling this reentrantly will panic.
    pub fn with<R>(&self, f: impl FnOnce(&mut T) -> R) -> R {
        self.lock_state
            .lock_non_reentrant(|| f(unsafe { self.data.as_mut_unchecked() }))
    }

    /// Returns a mutable reference to the protected data without taking the lock.
    ///
    /// # Safety
    ///
    /// The caller must have exclusive access to the data while the reference is live. During that
    /// time, [`Self::with`] must not run on any core or in an interrupt handler.
    #[inline(always)]
    #[allow(clippy::mut_from_ref)]
    pub unsafe fn as_mut_unchecked(&self) -> &mut T {
        unsafe { &mut *self.data.get() }
    }
}

unsafe impl<T: Send> Send for NonReentrantMutex<T> {}
unsafe impl<T: Send> Sync for NonReentrantMutex<T> {}

struct LockGuard<'a, L: RawLock> {
    lock: &'a GenericRawMutex<L>,
    token: RestoreState,
}

impl<'a, L: RawLock> LockGuard<'a, L> {
    #[inline]
    fn new_non_reentrant(lock: &'a GenericRawMutex<L>) -> Self {
        Self::new(lock, false)
    }

    #[inline]
    fn new_reentrant(lock: &'a GenericRawMutex<L>) -> Self {
        Self::new(lock, true)
    }

    #[inline]
    fn new(lock: &'a GenericRawMutex<L>, reentrant: bool) -> Self {
        let token = unsafe {
            // SAFETY: the same lock will be released when dropping the guard.
            // This ensures that the lock is released on the same thread, in the reverse
            // order it was acquired.
            lock.acquire(reentrant)
        };

        Self { lock, token }
    }

    #[inline]
    fn try_new(lock: &'a GenericRawMutex<L>) -> Option<Self> {
        let token = lock.inner.try_lock(&lock.lock)?;

        Some(Self { lock, token })
    }
}

impl<L: RawLock> Drop for LockGuard<'_, L> {
    fn drop(&mut self) {
        unsafe { self.lock.release(self.token) };
    }
}

#[inline(never)]
#[cold]
fn panic_lock_not_reentrant() -> ! {
    panic!("lock is not reentrant");
}
