//! Synchronization primitives.
//!
//! [`Mutex`] is an async mutex for embassy tasks that run on different executors. Its waiters lend
//! their priority to the thread that holds the lock (priority inheritance), so a task on a
//! high-priority executor does not wait behind threads of a middle priority. [`RawMutex`] is the
//! same lock without data, for blocking threads, through the `mutex-traits` traits.

use core::{
    cell::UnsafeCell,
    future::Future,
    marker::PhantomPinned,
    ops::{Deref, DerefMut},
    pin::Pin,
    ptr::NonNull,
    task::{Context, Poll, Waker},
};

use esp_hal::{
    interrupt::RunLevel,
    time::{Duration, Instant},
};

use crate::{
    SCHEDULER,
    run_queue::{MaxPriority, Priority, RunSchedulerOn},
    scheduler::SchedulerState,
    task::{self, TaskPtr},
};

/// The mutexes that refer to a task: the ones it holds, counted by the priority they lend to it,
/// and the ones it waits for.
pub(crate) struct MutexRefs {
    held: [u8; MaxPriority::MAX_PRIORITY + 1],
    waiting: u8,
}

impl MutexRefs {
    pub(crate) const fn new() -> Self {
        Self {
            held: [0; MaxPriority::MAX_PRIORITY + 1],
            waiting: 0,
        }
    }

    /// Returns the highest priority the held mutexes lend, or zero.
    pub(crate) fn highest(&self) -> Priority {
        let level = self.held.iter().rposition(|count| *count != 0).unwrap_or(0);
        Priority::new(level)
    }

    /// Returns whether no mutex refers to the task.
    pub(crate) fn is_empty(&self) -> bool {
        self.waiting == 0 && self.held.iter().all(|count| *count == 0)
    }

    fn add(&mut self, priority: Priority) {
        let count = &mut self.held[priority.get()];
        *count = unwrap!(count.checked_add(1), "A thread holds too many Mutexes");
    }

    fn remove(&mut self, priority: Priority) {
        self.held[priority.get()] -= 1;
    }
}

impl Locker {
    /// Counts a waiter of this locker in its thread.
    fn add_waiter(self) {
        if let Locker::Thread(mut task) = self {
            let waiting = &mut unsafe { task.as_mut() }.mutex_refs.waiting;
            *waiting = unwrap!(
                waiting.checked_add(1),
                "A thread waits for too many Mutexes"
            );
        }
    }

    fn remove_waiter(self) {
        if let Locker::Thread(mut task) = self {
            unsafe { task.as_mut() }.mutex_refs.waiting -= 1;
        }
    }
}

/// The code that locks or waits for a mutex.
#[derive(Clone, Copy, PartialEq)]
enum Locker {
    Thread(TaskPtr),
    /// An interrupt handler, such as an `InterruptExecutor`, at the given run level.
    Interrupt(usize),
}

impl Locker {
    /// # Panics
    ///
    /// In thread mode, panics if the scheduler is not running.
    fn current() -> Self {
        match RunLevel::current() {
            RunLevel::Interrupt(level) => Self::Interrupt(level as usize),
            _ => Self::Thread(SCHEDULER.current_task()),
        }
    }

    /// The order in which waiters get the mutex. Interrupt handlers come before every thread,
    /// because they cannot run while a thread holds the CPU.
    fn rank(self) -> usize {
        match self {
            Self::Thread(task) => unsafe { task.as_ref() }.priority.get(),
            Self::Interrupt(level) => MaxPriority::MAX_PRIORITY + level,
        }
    }
}

/// The state of a pending [`Lock`] or `RawMutex::lock`.
#[derive(Clone, Copy, PartialEq)]
enum WaiterState {
    Idle,
    Queued,
    /// The previous owner handed the mutex to this waiter.
    Granted,
    Done,
}

struct Waiter {
    next: Option<NonNull<Waiter>>,
    locker: Locker,
    /// `None` for a thread that sleeps in `RawMutex::lock`.
    waker: Option<Waker>,
    state: WaiterState,
}

/// The work that follows a change of the lock state, after the scheduler lock is released.
#[must_use]
struct AfterUnlock {
    /// The waker of the next owner, if it is a task.
    waker: Option<Waker>,
    /// The CPU whose task lost its boost.
    run_scheduler: RunSchedulerOn,
}

impl AfterUnlock {
    fn run(self) {
        // Waking an executor takes the scheduler lock, which is not reentrant. The wake comes
        // first: a CPU that selects a task before it would skip the next owner.
        if let Some(waker) = self.waker {
            waker.wake();
        }
        task::trigger_scheduler(self.run_scheduler);
    }
}

/// The lock state. The scheduler lock protects it.
struct State {
    owner: Option<Locker>,
    /// The priority this mutex lends to its owner thread.
    lent: Priority,
    /// The waiters, in the order they started to wait.
    waiters: Option<NonNull<Waiter>>,
}

impl State {
    const fn new() -> Self {
        Self {
            owner: None,
            lent: Priority::ZERO,
            waiters: None,
        }
    }

    fn set_owner(&mut self, scheduler: &mut SchedulerState, owner: Locker) {
        self.owner = Some(owner);
        self.lent = Priority::ZERO;
        if let Locker::Thread(mut task) = owner {
            unsafe { task.as_mut() }.mutex_refs.add(self.lent);
            // A new owner can only gain priority, so no CPU has to select again.
            _ = self.update_boost(scheduler);
        }
    }

    /// Recomputes the priority the waiters lend to the owner thread. Returns the CPU that must
    /// select a task again, as `SchedulerState::update_priority` does.
    fn update_boost(&mut self, scheduler: &mut SchedulerState) -> RunSchedulerOn {
        let Some(Locker::Thread(mut owner)) = self.owner else {
            return RunSchedulerOn::DontRun;
        };

        let mut boost = Priority::ZERO;
        let mut waiter = self.waiters;
        while let Some(current) = waiter {
            let current = unsafe { current.as_ref() };
            // A waiter on the owner's own thread cannot make the owner run sooner.
            if current.locker != Locker::Thread(owner) {
                boost = boost.max(Priority::new(current.locker.rank()));
            }
            waiter = current.next;
        }

        if boost == self.lent {
            return RunSchedulerOn::DontRun;
        }

        let boosts = &mut unsafe { owner.as_mut() }.mutex_refs;
        boosts.remove(self.lent);
        boosts.add(boost);
        self.lent = boost;
        scheduler.update_priority(owner)
    }

    /// Clears the owner and the priority this mutex lends to it.
    fn release_owner(&mut self, scheduler: &mut SchedulerState) -> RunSchedulerOn {
        let Some(Locker::Thread(mut owner)) = self.owner.take() else {
            return RunSchedulerOn::DontRun;
        };
        unsafe { owner.as_mut() }.mutex_refs.remove(self.lent);
        scheduler.update_priority(owner)
    }

    /// Unlocks the mutex, and hands it to the highest-priority waiter.
    fn unlock(&mut self, scheduler: &mut SchedulerState) -> AfterUnlock {
        let run_scheduler = self.release_owner(scheduler);

        let waker = self.pop_highest().and_then(|mut next| {
            let next = unsafe { next.as_mut() };
            next.state = WaiterState::Granted;
            self.set_owner(scheduler, next.locker);
            let waker = next.waker.take();
            if waker.is_none()
                && let Locker::Thread(thread) = next.locker
            {
                scheduler.resume_task(thread);
            }
            waker
        });

        AfterUnlock {
            waker,
            run_scheduler,
        }
    }

    /// Removes the waiter with the highest rank. Of equal ranks, the one that waited longest wins.
    fn pop_highest(&mut self) -> Option<NonNull<Waiter>> {
        let mut best = self.waiters?;
        let mut best_rank = unsafe { best.as_ref() }.locker.rank();

        let mut waiter = unsafe { best.as_ref() }.next;
        while let Some(current) = waiter {
            let rank = unsafe { current.as_ref() }.locker.rank();
            if rank > best_rank {
                best = current;
                best_rank = rank;
            }
            waiter = unsafe { current.as_ref() }.next;
        }

        self.remove(best);
        Some(best)
    }

    fn push(&mut self, mut waiter: NonNull<Waiter>) {
        let waiter_ref = unsafe { waiter.as_mut() };
        waiter_ref.next = None;
        waiter_ref.locker.add_waiter();

        let mut link = &mut self.waiters;
        while let Some(current) = link {
            link = unsafe { &mut current.as_mut().next };
        }
        *link = Some(waiter);
    }

    fn remove(&mut self, waiter: NonNull<Waiter>) {
        let mut link = &mut self.waiters;
        while let Some(mut current) = *link {
            if current == waiter {
                let current = unsafe { current.as_ref() };
                *link = current.next;
                current.locker.remove_waiter();
                return;
            }
            link = unsafe { &mut current.as_mut().next };
        }
    }
}

/// A mutex with priority inheritance that holds no data.
///
/// Use it through [`mutex_traits::RawMutex`], for example as the raw mutex of
/// `mutex::BlockingMutex`. For async code, use [`Mutex`], which has the same ordering and
/// priority rules.
///
/// [`lock`](mutex_traits::RawMutex::lock) puts the calling thread to sleep until the mutex is
/// handed to it. In an executor thread, this blocks every task of that executor.
///
/// # Panics
///
/// `lock` panics in an interrupt handler if the mutex is locked: the owner cannot run until the
/// handler returns. `lock`, `try_lock`, `unlock` and `is_locked` panic in thread mode before the
/// scheduler starts.
pub struct RawMutex {
    state: UnsafeCell<State>,
}

// The scheduler lock protects the state.
unsafe impl Send for RawMutex {}
unsafe impl Sync for RawMutex {}

impl RawMutex {
    /// Creates a new, unlocked mutex.
    pub const fn new() -> Self {
        Self {
            state: UnsafeCell::new(State::new()),
        }
    }

    /// Runs `f` with the lock state, under the scheduler lock.
    fn with_state<R>(&self, f: impl FnOnce(&mut State, &mut SchedulerState) -> R) -> R {
        SCHEDULER.with(|scheduler| {
            // A nested call takes the scheduler lock again, and the `RefCell` around the
            // scheduler state panics. So this is the only reference to the state.
            let state = unsafe { &mut *self.state.get() };
            f(state, scheduler)
        })
    }

    fn try_lock_as(&self, locker: Locker) -> bool {
        self.with_state(|state, scheduler| {
            if state.owner.is_some() {
                return false;
            }
            state.set_owner(scheduler, locker);
            true
        })
    }

    fn unlock_and_wake(&self) {
        self.with_state(|state, scheduler| state.unlock(scheduler))
            .run();
    }
}

impl Default for RawMutex {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for RawMutex {
    fn drop(&mut self) {
        // A guard that was leaked with `mem::forget` leaves the mutex locked, and its owner thread
        // keeps the boost. A leaked `Lock` future leaves its waiter linked. Its memory stays valid,
        // but it can never take the mutex, so it is unlinked, not handed the mutex.
        let state = self.state.get_mut();
        if state.owner.is_none() {
            return;
        }

        let run_scheduler = SCHEDULER.with(|scheduler| {
            while let Some(waiter) = state.waiters {
                state.remove(waiter);
            }
            state.release_owner(scheduler)
        });
        task::trigger_scheduler(run_scheduler);
    }
}

impl mutex_traits::ConstInit for RawMutex {
    const INIT: Self = Self::new();
}

unsafe impl mutex_traits::RawMutex for RawMutex {
    // The guard can move to another thread, as `MutexGuard` can.
    type GuardMarker = ();

    fn lock(&self) {
        let locker = Locker::current();
        let mut waiter = Waiter {
            next: None,
            locker,
            waker: None,
            state: WaiterState::Idle,
        };
        let waiter_ptr = NonNull::from(&mut waiter);

        // The thread wakes up when the mutex is handed to it. The loop also covers a wake-up
        // for another reason.
        loop {
            let locked = self.with_state(|state, scheduler| {
                let waiter = unsafe { &mut *waiter_ptr.as_ptr() };
                match waiter.state {
                    WaiterState::Granted => return true,
                    WaiterState::Idle if state.owner.is_none() => {
                        state.set_owner(scheduler, locker);
                        return true;
                    }
                    WaiterState::Idle => {
                        let Locker::Thread(_) = locker else {
                            panic!("A locked RawMutex cannot be locked in an interrupt handler");
                        };
                        waiter.state = WaiterState::Queued;
                        state.push(waiter_ptr);
                        // A new waiter can only raise the owner, so no CPU has to select again.
                        _ = state.update_boost(scheduler);
                    }
                    WaiterState::Queued | WaiterState::Done => {}
                }

                if let Locker::Thread(thread) = locker
                    && scheduler.sleep_task_until(thread, Instant::EPOCH + Duration::MAX)
                {
                    task::yield_task();
                }
                false
            });

            if locked {
                return;
            }
        }
    }

    fn try_lock(&self) -> bool {
        self.try_lock_as(Locker::current())
    }

    unsafe fn unlock(&self) {
        self.unlock_and_wake();
    }

    fn is_locked(&self) -> bool {
        self.with_state(|state, _scheduler| state.owner.is_some())
    }
}

/// An async mutex with priority inheritance.
///
/// The mutex orders the code that waits for it by priority, not by arrival: when the mutex
/// unlocks, it goes to the highest-priority waiter. The priority of a task is the priority of the
/// thread that runs its executor. Waiters in an interrupt handler, such as an `InterruptExecutor`,
/// come before all threads, ordered by interrupt priority.
///
/// While a thread holds the mutex, it runs at least at the priority of its highest-priority waiter
/// on another thread. A waiter in an interrupt handler raises it to the highest thread priority.
/// A holder in an interrupt handler gets no raise.
///
/// The thread that locks the mutex must not exit before the mutex unlocks.
///
/// # Examples
///
/// ```rust, no_run
#[doc = esp_hal::before_snippet!()]
/// # struct FakeHeap;
/// # unsafe impl core::alloc::GlobalAlloc for FakeHeap {
/// #     unsafe fn alloc(&self, _: core::alloc::Layout) -> *mut u8 {
/// #         unimplemented!()
/// #     }
/// #     unsafe fn dealloc(&self, _: *mut u8, _: core::alloc::Layout) {
/// #         unimplemented!()
/// #     }
/// # }
/// # #[global_allocator]
/// # static ALLOCATOR: FakeHeap = FakeHeap;
/// use esp_rtos::sync::Mutex;
///
/// static COUNTER: Mutex<u32> = Mutex::new(0);
///
/// async fn increment() {
///     *COUNTER.lock().await += 1;
/// }
#[doc = esp_hal::after_snippet!()]
/// ```
pub struct Mutex<T: ?Sized> {
    raw: RawMutex,
    value: UnsafeCell<T>,
}

unsafe impl<T: ?Sized + Send> Send for Mutex<T> {}
unsafe impl<T: ?Sized + Send> Sync for Mutex<T> {}

impl<T> Mutex<T> {
    /// Creates a new, unlocked mutex.
    pub const fn new(value: T) -> Self {
        Self {
            raw: RawMutex::new(),
            value: UnsafeCell::new(value),
        }
    }

    /// Consumes the mutex and returns the protected value.
    pub fn into_inner(self) -> T {
        self.value.into_inner()
    }
}

impl<T: ?Sized> Mutex<T> {
    /// Returns a future that resolves to a [`MutexGuard`] when the mutex is locked.
    ///
    /// # Panics
    ///
    /// The future panics if it is polled in thread mode before the scheduler starts.
    ///
    /// # Cancellation Safety
    ///
    /// Dropping the future before it completes is safe. A waiting future stops waiting. A future
    /// that the mutex was already handed to unlocks it again, and the mutex goes to the next
    /// waiter.
    pub fn lock(&self) -> Lock<'_, T> {
        Lock {
            mutex: self,
            linked: false,
            waiter: UnsafeCell::new(Waiter {
                next: None,
                locker: Locker::Interrupt(0),
                waker: None,
                state: WaiterState::Idle,
            }),
            _pinned: PhantomPinned,
        }
    }

    /// Locks the mutex if it is unlocked, and returns `None` if it is locked.
    ///
    /// # Panics
    ///
    /// This function panics if it is called in thread mode before the scheduler starts.
    pub fn try_lock(&self) -> Option<MutexGuard<'_, T>> {
        self.raw
            .try_lock_as(Locker::current())
            .then_some(MutexGuard { mutex: self })
    }

    /// Returns a mutable reference to the protected value. No lock is needed, because the mutable
    /// borrow guarantees that no other code uses the mutex.
    pub fn get_mut(&mut self) -> &mut T {
        self.value.get_mut()
    }
}

/// The future that [`Mutex::lock`] returns.
#[must_use = "futures do nothing unless you `.await` or poll them"]
pub struct Lock<'a, T: ?Sized> {
    mutex: &'a Mutex<T>,
    /// Whether the mutex links the waiter. Only `poll` changes it, so `drop` reads it without the
    /// scheduler lock.
    linked: bool,
    // The mutex links the waiter while the future waits, so the future must not move.
    waiter: UnsafeCell<Waiter>,
    _pinned: PhantomPinned,
}

// The waiter only refers to the mutex, which is `Sync`, and to a waker, which is `Send`.
unsafe impl<T: ?Sized + Send> Send for Lock<'_, T> {}

impl<'a, T: ?Sized> Future for Lock<'a, T> {
    type Output = MutexGuard<'a, T>;

    fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
        // The future does not move: the waiter stays where the mutex links it.
        let this = unsafe { self.get_unchecked_mut() };
        let mutex = this.mutex;
        let waiter_ptr = unsafe { NonNull::new_unchecked(this.waiter.get()) };
        let locker = Locker::current();

        let (locked, run_scheduler) = mutex.raw.with_state(|state, scheduler| {
            let waiter = unsafe { &mut *waiter_ptr.as_ptr() };
            match waiter.state {
                WaiterState::Granted => {
                    waiter.state = WaiterState::Done;
                    (true, RunSchedulerOn::DontRun)
                }
                WaiterState::Idle if state.owner.is_none() => {
                    waiter.state = WaiterState::Done;
                    state.set_owner(scheduler, locker);
                    (true, RunSchedulerOn::DontRun)
                }
                WaiterState::Idle => {
                    waiter.locker = locker;
                    waiter.waker = Some(cx.waker().clone());
                    waiter.state = WaiterState::Queued;
                    state.push(waiter_ptr);
                    // A new waiter can only raise the owner, so no CPU has to select again.
                    _ = state.update_boost(scheduler);
                    (false, RunSchedulerOn::DontRun)
                }
                WaiterState::Queued => {
                    if !waiter
                        .waker
                        .as_ref()
                        .is_some_and(|w| w.will_wake(cx.waker()))
                    {
                        waiter.waker = Some(cx.waker().clone());
                    }
                    // The future can move to another thread between polls. The waiter must
                    // refer to the thread that polls it, which can exit only after it stops
                    // waiting.
                    let mut run_scheduler = RunSchedulerOn::DontRun;
                    if waiter.locker != locker {
                        waiter.locker.remove_waiter();
                        locker.add_waiter();
                        waiter.locker = locker;
                        run_scheduler = state.update_boost(scheduler);
                    }
                    (false, run_scheduler)
                }
                WaiterState::Done => panic!("`Lock` polled after completion"),
            }
        });

        task::trigger_scheduler(run_scheduler);
        this.linked = !locked;

        if locked {
            Poll::Ready(MutexGuard { mutex })
        } else {
            Poll::Pending
        }
    }
}

impl<T: ?Sized> Drop for Lock<'_, T> {
    fn drop(&mut self) {
        if !self.linked {
            return;
        }

        let mutex = self.mutex;
        let waiter_ptr = unsafe { NonNull::new_unchecked(self.waiter.get()) };

        mutex
            .raw
            .with_state(|state, scheduler| {
                let waiter = unsafe { &mut *waiter_ptr.as_ptr() };
                match waiter.state {
                    WaiterState::Queued => {
                        state.remove(waiter_ptr);
                        AfterUnlock {
                            waker: None,
                            run_scheduler: state.update_boost(scheduler),
                        }
                    }
                    // The mutex was handed to this future, which nobody polls any more.
                    _ => state.unlock(scheduler),
                }
            })
            .run();
    }
}

/// A locked [`Mutex`]. Dropping the guard unlocks the mutex.
///
/// The guard can move to another thread. The thread that locked the mutex keeps the priority its
/// waiters lend to it until the guard drops.
pub struct MutexGuard<'a, T: ?Sized> {
    mutex: &'a Mutex<T>,
}

unsafe impl<T: ?Sized + Send> Send for MutexGuard<'_, T> {}
unsafe impl<T: ?Sized + Sync> Sync for MutexGuard<'_, T> {}

impl<T: ?Sized> Deref for MutexGuard<'_, T> {
    type Target = T;

    fn deref(&self) -> &T {
        unsafe { &*self.mutex.value.get() }
    }
}

impl<T: ?Sized> DerefMut for MutexGuard<'_, T> {
    fn deref_mut(&mut self) -> &mut T {
        unsafe { &mut *self.mutex.value.get() }
    }
}

impl<T: ?Sized> Drop for MutexGuard<'_, T> {
    fn drop(&mut self) {
        self.mutex.raw.unlock_and_wake();
    }
}
