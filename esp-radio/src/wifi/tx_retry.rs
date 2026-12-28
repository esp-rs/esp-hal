use alloc::{boxed::Box, vec::Vec};
use core::{ffi::c_void, num::NonZeroU32, ptr};

use esp_radio_rtos_driver::timer::TimerHandle;
use portable_atomic::{AtomicBool, Ordering};

use super::{InterfaceType, MTU, WifiError, send_data_locked, state, wake_transmit};

static RETRY_READY: AtomicBool = AtomicBool::new(false);

// The radio callback cannot take the Wi-Fi mutex. Retry from the next stack poll.
#[inline(always)]
pub(super) fn notify() {
    RETRY_READY.store(true, Ordering::Relaxed);
    wake_transmit();
}

extern "C" fn timeout(_: *mut c_void) {
    notify();
}

enum Slot {
    Free(Box<[u8]>),
    Reserved,
    Pending {
        data: Box<[u8]>,
        mode: InterfaceType,
        len: usize,
        delay_us: u64,
    },
}

pub(super) struct Queue {
    slot: Slot,
    timer: TimerHandle,
    waiting: bool,
}

impl Queue {
    pub(super) fn new() -> Result<Self, WifiError> {
        let mut data = Vec::new();
        data.try_reserve_exact(MTU)
            .map_err(|_| WifiError::OutOfMemory)?;
        data.resize(MTU, 0);
        // SAFETY: The callback only accesses statics and ignores its argument.
        let timer = unsafe { TimerHandle::new(timeout, ptr::null_mut()) };
        Ok(Self {
            slot: Slot::Free(data.into_boxed_slice()),
            timer,
            waiting: false,
        })
    }

    fn take(&mut self) -> Option<Box<[u8]>> {
        if !self.available() {
            return None;
        }
        let Slot::Free(data) = core::mem::replace(&mut self.slot, Slot::Reserved) else {
            unreachable!()
        };
        Some(data)
    }

    fn submit(
        &mut self,
        mode: InterfaceType,
        mut data: Box<[u8]>,
        len: usize,
        delay_us: u64,
        external: Option<&mut [u8]>,
    ) {
        RETRY_READY.store(false, Ordering::Relaxed);
        let mut external = external;
        if send_data_locked(mode, external.as_deref_mut().unwrap_or(&mut data[..len])) {
            self.slot = Slot::Free(data);
        } else {
            if let Some(src) = external {
                data[..len].copy_from_slice(src);
            }
            self.slot = Slot::Pending {
                data,
                mode,
                len,
                delay_us,
            };
            self.timer.arm(delay_us, false);
        }
    }

    fn available(&mut self) -> bool {
        if matches!(self.slot, Slot::Pending { .. }) && RETRY_READY.swap(false, Ordering::Relaxed) {
            let Slot::Pending {
                data,
                mode,
                len,
                delay_us,
            } = core::mem::replace(&mut self.slot, Slot::Reserved)
            else {
                unreachable!()
            };
            self.timer.disarm();
            self.submit(mode, data, len, (delay_us * 2).min(32_000), None);
        }
        if matches!(self.slot, Slot::Free(_)) {
            return true;
        }
        self.waiting = true;
        false
    }
}

fn with_queue<R>(f: impl FnOnce(&mut Queue, NonZeroU32) -> R) -> Option<R> {
    let (result, wake) = state::locked(|state| {
        let queue = state.tx.as_mut()?;
        let result = f(queue, state.tx_generation);
        let wake = matches!(queue.slot, Slot::Free(_)) && core::mem::take(&mut queue.waiting);
        Some((result, wake))
    })?;
    if wake {
        wake_transmit();
    }
    Some(result)
}

pub(super) fn available() -> bool {
    with_queue(|queue, _| queue.available()).unwrap_or(false)
}

/// Returns the controller generation if xarxa must retain its buffer for a later poll.
pub(super) fn send_external(
    mode: InterfaceType,
    buffer: &mut [u8],
    pending_generation: Option<NonZeroU32>,
) -> Option<NonZeroU32> {
    with_queue(|queue, generation| {
        if pending_generation.is_some_and(|previous| previous != generation) {
            return None;
        }
        let Some(data) = queue.take() else {
            return Some(generation);
        };
        queue.submit(mode, data, buffer.len(), 1_000, Some(buffer));
        None
    })?
}

pub(super) struct Reservation {
    data: Option<Box<[u8]>>,
    generation: NonZeroU32,
}

impl Reservation {
    pub(super) fn take() -> Option<Self> {
        with_queue(|queue, generation| {
            let data = queue.take()?;
            Some(Self {
                data: Some(data),
                generation,
            })
        })?
    }

    pub(super) fn consume<R>(
        mut self,
        mode: InterfaceType,
        len: usize,
        f: impl FnOnce(&mut [u8]) -> R,
    ) -> R {
        let buf = &mut unwrap!(self.data.as_mut())[..len];
        buf.fill(0);
        let result = f(buf);
        let data = unwrap!(self.data.take());
        with_queue(|queue, generation| {
            if self.generation == generation {
                queue.submit(mode, data, len, 1_000, None);
            }
        });
        result
    }
}

impl Drop for Reservation {
    fn drop(&mut self) {
        if let Some(data) = self.data.take() {
            with_queue(|queue, generation| {
                if self.generation == generation {
                    queue.slot = Slot::Free(data);
                }
            });
        }
    }
}
