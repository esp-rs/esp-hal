//! Power management utilities.

use core::mem::MaybeUninit;

#[cfg(supports_tagmem_power_down)]
use esp_hal::rtc_cntl::{CacheTagRetentionMemory, CacheTagRetentionMemoryError};
#[cfg(supports_cpu_power_down)]
use esp_hal::rtc_cntl::{CpuRetentionMemory, CpuRetentionMemoryError};
#[cfg(multi_core)]
use esp_hal::system::Cpu;
use esp_hal::{
    peripherals::LPWR,
    rtc_cntl::{
        WakeLock,
        sleep::{LightSleep, LowPower, RtcSleepConfig},
    },
    time::{Duration, Instant},
};
use esp_sync::raw::{RawLock, SingleCoreInterruptLock};

use crate::{SCHEDULER, task::IdleFn};
#[cfg(multi_core)]
use crate::{run_queue::RunSchedulerOn, task};

const LIGHT_SLEEP_MIN_US: u64 =
    esp_config::esp_config_int!(u32, "ESP_RTOS_CONFIG_LIGHT_SLEEP_MIN_US") as u64;

/// The configuration of the automatic light sleep.
static mut LIGHT_SLEEP_CONFIG: MaybeUninit<RtcSleepConfig> = MaybeUninit::uninit();

/// Sleep handles.
pub struct Sleep {
    /// The handle that allows you to enter deep sleep.
    #[cfg(sleep_deep_sleep)]
    pub deep_sleep: DeepSleep,

    /// The idle hook to use for light sleep.
    pub light_sleep_hook: IdleFn,
}

#[cfg(supports_cpu_power_down)]
impl Sleep {
    /// Lets automatic light sleep power the CPU domain down.
    ///
    /// A light sleep keeps the CPU state in `memory` while the CPU domain has no power, which
    /// draws less current than a light sleep that keeps the domain powered. The saving costs the
    /// memory, and it adds the save and the restore to the sleep and the wake.
    ///
    /// After this call, light sleep powers the CPU domain down. Nothing turns it off again, because
    /// the memory stays with the driver for the life of the program.
    #[cfg_attr(
        sleep_keeps_cpu_powered_for_usb_serial_jtag,
        doc = "Only a light sleep that keeps USB Serial/JTAG connected to a host keeps the CPU domain powered. See the `ESP_HAL_CONFIG_KEEP_USB_SERIAL_JTAG_CONNECTED` option of esp-hal."
    )]
    #[cfg_attr(
        all(
            sleep_keeps_usb_serial_jtag,
            not(sleep_keeps_cpu_powered_for_usb_serial_jtag)
        ),
        doc = "Only a light sleep that keeps USB Serial/JTAG connected to a host while a debugger is attached keeps the CPU domain powered. See the `ESP_HAL_CONFIG_KEEP_USB_SERIAL_JTAG_CONNECTED` option of esp-hal."
    )]
    /// # Errors
    ///
    /// Returns [`CpuRetentionMemoryError`] if a buffer is installed already, or if `memory` is
    /// outside the range that the retention hardware reaches. See
    /// [`LowPower::install_cpu_retention_memory`] for how to place the static.
    pub fn enable_cpu_powerdown(
        &mut self,
        memory: &'static mut CpuRetentionMemory,
    ) -> Result<(), CpuRetentionMemoryError> {
        // `configure` took `LPWR`, so this is the only driver, and the idle hook takes it the same
        // way for every sleep.
        LowPower::new(unsafe { LPWR::steal() }).install_cpu_retention_memory(memory)
    }

    /// Keeps the cache tag memory across a light sleep that powers the CPU domain down.
    ///
    /// This shortens the wake, because the caches keep what they held before the sleep. Without
    /// it, the wake path invalidates both caches, and the code that runs next takes a miss for
    /// every line it needs. The memory it costs buys latency only, never correctness.
    ///
    /// This does nothing on its own: the tag memory is lost only when the CPU domain powers down,
    /// which needs [`enable_cpu_powerdown`][Self::enable_cpu_powerdown].
    ///
    /// # Errors
    ///
    /// Returns [`CacheTagRetentionMemoryError`] if a buffer is installed already, or if `memory`
    /// is outside the range that the retention hardware reaches.
    #[cfg(supports_tagmem_power_down)]
    pub fn keep_cache_tags(
        &mut self,
        memory: &'static mut CacheTagRetentionMemory,
    ) -> Result<(), CacheTagRetentionMemoryError> {
        LowPower::new(unsafe { LPWR::steal() }).install_cache_tag_retention_memory(memory)
    }
}

/// A handle you can use to enter deep sleep.
#[cfg(sleep_deep_sleep)]
pub struct DeepSleep {
    lpwr: LPWR<'static>,
}

#[cfg(sleep_deep_sleep)]
impl DeepSleep {
    /// Puts the system into deep sleep.
    ///
    /// The sleep ends when one of the wakeup sources that the drivers enabled becomes active. The
    /// wake from deep sleep resets the chip, so this function does not return.
    ///
    /// # Panics
    ///
    /// Panics if no wakeup source is enabled, because nothing could end the sleep.
    pub fn deep_sleep(&mut self) -> ! {
        let mut lpwr = LowPower::new(self.lpwr.reborrow());
        lpwr.sleep_deep(RtcSleepConfig::deep())
    }
}

/// Creates resources for managing light/deep sleep with `esp-rtos`.
///
/// The returned [`Sleep`] struct contains the idle hook and a deep sleep handle,
/// if deep sleep is supported.
///
/// Pass the idle hook to [`start_with_idle_hook`] to enable automatic light sleep.
///
/// Each time the scheduler runs out of ready tasks, the hook disables interrupts on this core,
/// takes the scheduler lock, and checks that:
/// - no [`WakeLock`] is held
/// - all cores are idle
/// - the next wakeup is at least `ESP_RTOS_CONFIG_LIGHT_SLEEP_MIN_US` microseconds away
#[cfg_attr(
    all(soc_has_usb_device, not(sleep_keeps_usb_serial_jtag)),
    doc = "- no USB host is connected to USB Serial/JTAG, unless `ESP_HAL_CONFIG_KEEP_USB_SERIAL_JTAG_CONNECTED` is `false`"
)]
/// If all hold, it releases the lock and enters light sleep with interrupts still disabled. The
/// sleep path keeps interrupts disabled, and parks every other running core for the duration of
/// the sleep. Then it checks the first two conditions again, and a failed check refuses the sleep.
/// After the sleep, the hook takes the scheduler lock again to rearm the time driver and to wake
/// the scheduler on the other cores, then it enables interrupts and falls back to `WFI`.
///
/// A wakeup source can refuse the sleep. The hook then falls back to `WFI`, as it does when a
/// check above fails. With more than one core, the hook makes no new attempt until the scheduler
/// runs again. A wakeup source can also bound the sleep. The driver clamps the wake timer
/// inside the sleep call, after this hook has armed the next scheduler wakeup. The sooner of the
/// two wins.
///
/// The minimum-residency threshold is configurable via the
/// `ESP_RTOS_CONFIG_LIGHT_SLEEP_MIN_US` build-time option (default `1000`). The light sleep uses
/// `RtcSleepConfig::default()`. Use [`configure_with`] for another configuration.
#[doc = ""]
#[doc = cfg_select! {
    supports_cpu_power_down => "Light sleep keeps the CPU domain powered, unless the program calls [`Sleep::enable_cpu_powerdown`].",
    _ => "Light sleep keeps the CPU domain powered.",
}]
#[doc = ""]
/// See [`WakeLock`] for the wake-lock contract that governs when sleeping is safe.
///
/// [`start_with_idle_hook`]: crate::start_with_idle_hook
pub fn configure(lpwr: LPWR<'static>) -> Sleep {
    configure_with(lpwr, RtcSleepConfig::default())
}

/// Creates resources for managing light/deep sleep with `esp-rtos`, with the configuration that
/// the automatic light sleep uses.
///
/// See [`configure`] for how the automatic light sleep works.
pub fn configure_with(lpwr: LPWR<'static>, config: RtcSleepConfig) -> Sleep {
    #[cfg(not(sleep_deep_sleep))]
    let _ = lpwr;

    // SAFETY: `lpwr` is a singleton, so this runs once, and the idle hook that reads the config
    // does not exist before this returns.
    unsafe { LIGHT_SLEEP_CONFIG = MaybeUninit::new(config) };

    Sleep {
        #[cfg(sleep_deep_sleep)]
        deep_sleep: DeepSleep { lpwr },
        light_sleep_hook: auto_light_sleep_hook,
    }
}

/// Answers whether the sleep that the idle hook decided on may start.
///
/// esp-hal calls this after it parked the other cores. Until the sleep ends, no other core can then
/// take a [`WakeLock`] or make a task ready.
fn may_sleep() -> bool {
    cfg_select! {
        multi_core => {
            !WakeLock::is_active()
                && SCHEDULER.with(|scheduler| {
                    !scheduler.run_queue.has_ready_tasks()
                        && Cpu::all().all(|cpu| scheduler.cpu_idle(cpu))
                })
        }
        _ => !WakeLock::is_active(),
    }
}

extern "C" fn auto_light_sleep_hook() -> ! {
    loop {
        // Interrupts stay off from the decision until the sleep is over. A handler on this core
        // can take a `WakeLock`, and a sleep must not start after that.
        let irq_token = unsafe { SingleCoreInterruptLock.enter() };

        let sleep = SCHEDULER.with(|scheduler| {
            if WakeLock::is_active() {
                return false;
            }

            #[cfg(all(soc_has_usb_device, not(sleep_keeps_usb_serial_jtag)))]
            if esp_hal::rtc_cntl::sleep::__rtos_implementation::usb_serial_jtag_blocks_light_sleep()
            {
                return false;
            }

            #[cfg(multi_core)]
            {
                if scheduler.light_sleep_refused {
                    return false;
                }
                if scheduler.run_queue.has_ready_tasks() {
                    return false;
                }
                for cpu in Cpu::all() {
                    if !scheduler.cpu_idle(cpu) {
                        return false;
                    }
                }
            }

            let Some(time_driver) = scheduler.time_driver.as_mut() else {
                return false;
            };
            let next_wakeup = time_driver.next_wakeup();

            let mut lpwr = LowPower::new(unsafe { LPWR::steal() });

            // The deadline stays until other code clears it, so each pass writes it, also a pass
            // that makes no sleep. A deadline from an earlier pass expires, and the
            // next sleep then returns immediately. A wakeup source can shorten this deadline
            // inside `sleep_light_if`, or arm the timer when this hook cleared it. This call stays
            // the scheduler's request. `sleep_light_if` restores it.
            if next_wakeup == u64::MAX {
                lpwr.clear_wakeup_deadline();
            } else {
                lpwr.set_wakeup_deadline(Instant::EPOCH + Duration::from_micros(next_wakeup));

                if next_wakeup.saturating_sub(crate::now()) < LIGHT_SLEEP_MIN_US {
                    return false;
                }
            }

            true
        });

        if sleep {
            // SAFETY: the idle hook setup guarantees that the config is initialized before the
            // first call to this hook.
            let config = unsafe { LIGHT_SLEEP_CONFIG.assume_init() };

            // Each driver enables the wakeup source it owns. This hook does not know which
            // sources are enabled. `sleep_light_if` returns immediately when none are enabled.
            // It also returns immediately when a source refuses the sleep. Do not call it
            // again here. The refusal is still true, and a retry would spin. `WFI` below
            // waits for an interrupt.
            let result = LowPower::new(unsafe { LPWR::steal() }).sleep_light_if(config, may_sleep);

            SCHEDULER.with(|scheduler| {
                #[cfg(multi_core)]
                {
                    scheduler.light_sleep_refused = result == LightSleep::Refused;
                }

                let Some(time_driver) = scheduler.time_driver.as_mut() else {
                    return;
                };

                // The alarm timer was gated during light sleep, so its pre-armed alarm is
                // stale. Force a re-arm against the restored time base so the tick handler
                // fires promptly and drains the timer queue. A refusal leaves the timer
                // running, so its alarm is still valid.
                if result == LightSleep::Ended {
                    time_driver.rearm(crate::now());

                    // Trigger the scheduler on the other core to prevent it from putting
                    // the system back to sleep immediately. Not after a refusal: the cores would
                    // wake each other until the refusal ends.
                    #[cfg(multi_core)]
                    for cpu in Cpu::other() {
                        if scheduler.active_cores.contains(cpu) {
                            task::trigger_scheduler(RunSchedulerOn::RunOnCore(cpu));
                        }
                    }
                }
            });
        }

        unsafe { SingleCoreInterruptLock.exit(irq_token) };

        esp_hal::interrupt::wait_for_interrupt();
    }
}
