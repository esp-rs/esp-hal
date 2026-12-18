//! esp-radio support

use core::{ffi::c_void, ptr::NonNull};

use allocator_api2::boxed::Box;
use esp_hal::{
    system::Cpu,
    time::{Duration, Instant},
};
use esp_radio_rtos_driver::{
    ThreadPtr,
    queue::CompatQueue,
    register_queue_implementation,
    register_semaphore_implementation,
    register_timer_implementation,
    register_wait_queue_implementation,
    semaphore::{CompatSemaphore, SemaphoreHandle, SemaphoreKind, SemaphorePtr},
    timer::CompatTimer,
    wait_queue::{WaitQueueImplementation, WaitQueuePtr},
};

use crate::{
    SCHEDULER,
    run_queue::{MaxPriority, Priority},
    scheduler::Scheduler,
    task::{self, Task},
    thread::ThreadSpawner,
    wait_queue::WaitQueue,
};

impl esp_radio_rtos_driver::SchedulerImplementation for Scheduler {
    fn initialized(&self) -> bool {
        self.with(|scheduler| {
            if scheduler.time_driver.is_none() {
                error!("Trying to initialize esp-radio before starting esp-rtos");
                return false;
            }

            let current_cpu = Cpu::current();
            if !scheduler.active_cores.contains(current_cpu) {
                error!(
                    "Trying to initialize esp-radio on {:?} but esp-rtos is not running on this core",
                    current_cpu
                );
                return false;
            }

            true
        })
    }

    fn yield_task(&self) {
        task::yield_task();
    }

    fn yield_task_from_isr(&self) {
        task::yield_task();
    }

    fn max_task_priority(&self) -> u32 {
        MaxPriority::MAX_PRIORITY as u32
    }

    fn task_create(
        &self,
        name: &str,
        task: extern "C" fn(*mut c_void),
        param: *mut c_void,
        priority: u32,
        pin_to_core: Option<u32>,
        task_stack_size: usize,
    ) -> ThreadPtr {
        debug!(
            "task_create {} {:?}({:?}) stack_size = {} priority = {}",
            name, task, param, task_stack_size, priority
        );

        // Debug builds use a lot more stack than release builds do.
        #[cfg(debug_build)]
        let task_stack_size = task_stack_size + 6 * 1024;

        let mut spawner = ThreadSpawner::new(task_stack_size)
            .with_priority(priority.min(self.max_task_priority()) as usize);

        let pin_to_core = pin_to_core.and_then(|core| match core {
            0 => Some(Cpu::ProCpu),
            #[cfg(multi_core)]
            1 => Some(Cpu::AppCpu),
            _ => {
                warn!("Invalid core number: {}", core);
                None
            }
        });
        if let Some(cpu) = pin_to_core {
            spawner = spawner.with_pinned_to(cpu);
        }

        spawner.spawn_extern(task, param).cast()
    }

    fn current_task(&self) -> ThreadPtr {
        self.current_task().cast()
    }

    fn schedule_task_deletion(&self, task_handle: Option<ThreadPtr>) {
        task::schedule_task_deletion(task_handle.map(|t| t.cast::<Task>()))
    }

    fn current_task_thread_semaphore(&self) -> SemaphorePtr {
        // SAFETY: `current_task` always returns a valid pointer to the current task.
        let task = unsafe { self.current_task().as_mut() };
        *task.thread_local.thread_semaphore.get_or_insert_with(|| {
            SemaphoreHandle::new(SemaphoreKind::Counting { max: 1, initial: 0 }).leak()
        })
    }

    // `task_priority` leaves out the `sync::Mutex` boost, and `set_task_priority` sets a boost on
    // top of the base priority. A radio mutex saves the priority when it locks and restores it
    // when it unlocks, so the restore must not keep or remove a `sync::Mutex` boost. The radio
    // boost stays in `task_priority`: a radio mutex raises its owner only if the waiter's priority
    // is above it, so a second, lower waiter does not lower the owner.

    unsafe fn task_priority(&self, task: ThreadPtr) -> u32 {
        self.with(|_scheduler| {
            let task = unsafe { task.cast::<Task>().as_ref() };
            task.base_priority.max(task.radio_boost).get() as u32
        })
    }

    unsafe fn set_task_priority(&self, task: ThreadPtr, priority: u32) {
        let mut task = task.cast::<Task>();
        let priority = Priority::new(priority as usize);
        self.with(|scheduler| {
            let task_ref = unsafe { task.as_mut() };
            task_ref.radio_boost = if priority > task_ref.base_priority {
                priority
            } else {
                Priority::ZERO
            };
            // The radio mutex lowers the owner before it wakes the next owner. A task switch now
            // would run a third task before that one. The wake selects the next task.
            _ = scheduler.update_priority(task);
        })
    }

    fn usleep(&self, us: u32) {
        self.usleep_until(crate::now() + us as u64);
    }

    fn usleep_until(&self, target: u64) {
        self.sleep_until(Instant::EPOCH + Duration::from_micros(target));
    }

    fn now(&self) -> u64 {
        // We're using a SingleShotTimer as the time driver, which lets us use the system timer's
        // timestamps.
        crate::now()
    }
}

impl WaitQueue {
    unsafe fn from_ptr<'a>(ptr: WaitQueuePtr) -> &'a mut Self {
        // This is fine because the methods will both hold a scheduler lock.
        unsafe { ptr.cast::<Self>().as_mut() }
    }
}

impl WaitQueueImplementation for WaitQueue {
    fn create() -> WaitQueuePtr {
        let wait_queue = Box::new(WaitQueue::new());
        NonNull::from(Box::leak(wait_queue)).cast()
    }

    unsafe fn delete(queue: WaitQueuePtr) {
        let wait_queue = unsafe { Box::from_raw(queue.cast::<Self>().as_ptr()) };
        core::mem::drop(wait_queue);
    }

    unsafe fn wait_until(queue: WaitQueuePtr, deadline_instant: Option<u64>) {
        let deadline = Instant::EPOCH
            + deadline_instant
                .map(Duration::from_micros)
                .unwrap_or(Duration::MAX);

        SCHEDULER.with(|scheduler| {
            let wait_queue = unsafe { Self::from_ptr(queue) };
            wait_queue.wait_with_deadline(scheduler, deadline)
        })
    }

    unsafe fn notify(queue: WaitQueuePtr) {
        SCHEDULER.with(|scheduler| {
            let wait_queue = unsafe { Self::from_ptr(queue) };
            wait_queue.notify(scheduler)
        })
    }

    unsafe fn notify_from_isr(queue: WaitQueuePtr, _higher_prio_task_waken: Option<&mut bool>) {
        unsafe { <Self as WaitQueueImplementation>::notify(queue) };
    }
}

register_semaphore_implementation!(CompatSemaphore);
register_timer_implementation!(
    CompatTimer<
        { esp_config::esp_config_int!(u32, "ESP_RTOS_CONFIG_RADIO_TIMER_THREAD_PRIORITY") },
        { Cpu::ProCpu as u32 },
    >
);
register_queue_implementation!(CompatQueue);
register_wait_queue_implementation!(WaitQueue);
