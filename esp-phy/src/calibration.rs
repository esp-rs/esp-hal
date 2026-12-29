use core::cell::UnsafeCell;

use esp_hal::{interrupt::RunLevel, system::Cpu};
use esp_sync::NonReentrantMutex;
use mutex_traits::ScopedRawMutex;

use crate::{PhyCalibrationData, phy_clocks, phy_init_data, sys};

/// A mutex that serializes the PHY calibration.
///
/// Every [`mutex_traits::ScopedRawMutex`] implements it, for example `esp_sync::RawMutex`, which
/// masks interrupts while it is locked.
pub trait PhyMutex: Sync {
    /// Runs `f` with the mutex locked.
    fn with_lock(&self, f: &mut dyn FnMut());
}

impl<M: ScopedRawMutex + Sync> PhyMutex for M {
    fn with_lock(&self, f: &mut dyn FnMut()) {
        ScopedRawMutex::with_lock(self, f)
    }
}

/// A [`PhyMutex`] for systems without a scheduler. Interrupts stay enabled while it is locked.
///
/// A thread on another core waits until the holder unlocks it.
///
/// # Panics
///
/// Locking it panics instead of waiting in an interrupt handler, or for a holder on the same
/// core. Without a scheduler, that holder never runs again.
pub struct SpinMutex {
    owner: NonReentrantMutex<Option<Cpu>>,
}

impl SpinMutex {
    /// Creates a new, unlocked mutex.
    pub const fn new() -> Self {
        Self {
            owner: NonReentrantMutex::new(None),
        }
    }

    /// Returns whether this core took the mutex.
    fn try_take(&self) -> bool {
        let cpu = Cpu::current();
        self.owner.with(|owner| match *owner {
            None => {
                *owner = Some(cpu);
                true
            }
            Some(holder) => {
                assert!(
                    holder != cpu,
                    "A second thread on this core waits for the PHY calibration. Set an OS mutex with `esp_phy::set_calibration_lock`."
                );
                false
            }
        })
    }
}

impl Default for SpinMutex {
    fn default() -> Self {
        Self::new()
    }
}

impl PhyMutex for SpinMutex {
    fn with_lock(&self, f: &mut dyn FnMut()) {
        while !self.try_take() {
            assert!(
                RunLevel::current().is_thread(),
                "An interrupt handler waits for the PHY calibration."
            );
            core::hint::spin_loop();
        }
        f();
        self.owner.with(|owner| *owner = None);
    }
}

static CALIBRATION_LOCK: NonReentrantMutex<Option<&'static dyn PhyMutex>> =
    NonReentrantMutex::new(None);

/// Sets the mutex that serializes the PHY calibration.
///
/// The first call stores `mutex`, and later calls do nothing. Every library that enables the PHY
/// must call this before its first [`enable_phy`](crate::enable_phy).
///
/// The calibration runs in thread context with `mutex` locked. With a scheduler, `mutex` must let
/// a waiting thread sleep, so that a lower-priority thread that calibrates can finish. Without a
/// scheduler, [`SpinMutex`] is enough.
pub fn set_calibration_lock(mutex: &'static dyn PhyMutex) {
    CALIBRATION_LOCK.with(|lock| {
        lock.get_or_insert(mutex);
    });
}

#[derive(Clone, Copy)]
enum CalibrationState {
    NotCalibrated,
    Calibrating,
    Calibrated(CalibrationResult),
}

static CALIBRATION_STATE: NonReentrantMutex<CalibrationState> =
    NonReentrantMutex::new(CalibrationState::NotCalibrated);

/// The calibration data. It is not part of [`CALIBRATION_STATE`], because the PHY library writes
/// it during the whole calibration, and that critical section cannot stay locked that long.
struct CalibrationData(UnsafeCell<Option<PhyCalibrationData>>);

// SAFETY: `set_phy_calibration_data` writes the data only before the calibration, with
// `CALIBRATION_STATE` locked. While the state is `Calibrating`, only the calibrating caller
// accesses it. After the calibration, nothing writes it.
unsafe impl Sync for CalibrationData {}

static CALIBRATION_DATA: CalibrationData = CalibrationData(UnsafeCell::new(None));

/// Calibrates the PHY, unless it is calibrated. Returns whether this call calibrated it.
///
/// `take_ref` runs right before the calibration, which leaves the PHY on.
///
/// # Panics
///
/// Panics when the PHY is not calibrated and no calibration lock is set.
pub(crate) fn calibrate_once(take_ref: impl FnOnce()) -> bool {
    if last_calibration_result().is_some() {
        return false;
    }

    debug_assert!(
        RunLevel::current().is_thread(),
        "The PHY calibration must run in thread context."
    );
    let lock = unwrap!(
        CALIBRATION_LOCK.with(|lock| *lock),
        "No PHY calibration lock is set. Call `esp_phy::set_calibration_lock` first."
    );

    let mut take_ref = Some(take_ref);
    let mut calibrated = false;
    lock.with_lock(&mut || {
        let start = CALIBRATION_STATE.with(|state| match state {
            CalibrationState::NotCalibrated => {
                *state = CalibrationState::Calibrating;
                true
            }
            _ => false,
        });
        if !start {
            return;
        }
        let Some(take_ref) = take_ref.take() else {
            return;
        };

        // On the ESP32, this updates the MAC time, which ESP-IDF does before the calibration.
        take_ref();
        // SAFETY: in the `Calibrating` state, only this caller accesses the data.
        let result = calibrate(unsafe { &mut *CALIBRATION_DATA.0.get() });
        CALIBRATION_STATE.with(|state| *state = CalibrationState::Calibrated(result));
        calibrated = true;
    });
    calibrated
}

/// Calibrates the PHY from `data`, and writes the new calibration data to it.
fn calibrate(data: &mut Option<PhyCalibrationData>) -> CalibrationResult {
    #[cfg(esp32s2)]
    unsafe {
        sys::include::phy_eco_version_sel(esp_hal::efuse::chip_revision().major);
    }
    // For a combo module, PHY enable will not put the
    // radio into the Wi-Fi RX state by default; the Wi-Fi driver is then responsible for
    // turning Wi-Fi RX on/off via `set_wifi_rx_enabled` when it enables/disables the PHY.
    // This mirrors `esp_phy_load_cal_and_init` in ESP-IDF.
    cfg_select! {
        phy_combo_module => unsafe {
            sys::include::phy_init_param_set(1);
        },
        _ => {}
    }

    #[cfg(phy_enable_usb)]
    unsafe {
        // FIXME: we should be using from esp-wifi-sys, but the function is missing for C6
        // (CONFIG_ESP_PHY_ENABLE_USB is not defined)
        unsafe extern "C" {
            fn phy_bbpll_en_usb(param: bool);
        }
        phy_bbpll_en_usb(true);
    }

    let calibration_mode = if data.is_some() {
        // If the SOC just woke up from deep sleep and
        // `phy_skip_calibration_after_deep_sleep` is enabled, no calibration will be
        // performed.
        if cfg!(phy_skip_calibration_after_deep_sleep) && is_reset_from_deepsleep() {
            sys::include::esp_phy_calibration_mode_t_PHY_RF_CAL_NONE
        } else if cfg!(phy_full_calibration) {
            sys::include::esp_phy_calibration_mode_t_PHY_RF_CAL_FULL
        } else {
            sys::include::esp_phy_calibration_mode_t_PHY_RF_CAL_PARTIAL
        }
    } else {
        sys::include::esp_phy_calibration_mode_t_PHY_RF_CAL_FULL
    };
    let init_data = &phy_init_data::PHY_INIT_DATA_DEFAULT;
    let calibration_data = data.get_or_insert([0u8; crate::PHY_CALIBRATION_DATA_LENGTH])
        as *mut PhyCalibrationData as *mut _;

    // The clocks stay on after the calibration: a radio can enable them while the calibration
    // runs, and restoring them would gate them under it. The radio drivers change other bits of
    // the same registers with interrupts masked, so this read-modify-write masks them too.
    crate::PHY_STATE.with(|_| phy_clocks::enable_calibration_clocks());

    // The ESP32 and ESP32-S2 PHY libraries do not call `phy_i2c_enter_critical`, so the whole
    // calibration holds the lock.
    let result = cfg_select! {
        any(esp32, esp32s2) => crate::common_adapter::with_regi2c_lock(|| unsafe {
            sys::include::register_chipv7_phy(init_data, calibration_data, calibration_mode)
        }),
        _ => unsafe {
            sys::include::register_chipv7_phy(init_data, calibration_data, calibration_mode)
        },
    };

    if result == sys::include::ESP_CAL_DATA_CHECK_FAIL as i32 {
        CalibrationResult::DataCheckFailed
    } else {
        CalibrationResult::Ok
    }
}

fn is_reset_from_deepsleep() -> bool {
    // feature gated to avoid forgetting to double check the correct value for future chips
    #[cfg(any(
        esp32, esp32c2, esp32c3, esp32c5, esp32c6, esp32c61, esp32h2, esp32h4, esp32h21, esp32s2,
        esp32s3, esp32s31
    ))]
    const CORE_DEEP_SLEEP: u32 = 5;

    unsafe extern "C" {
        fn rtc_get_reset_reason(cpu_num: u32) -> u32;
    }

    let reason = unsafe { rtc_get_reset_reason(Cpu::current() as u32) };

    reason == CORE_DEEP_SLEEP
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
/// Calibration data was already set.
pub struct CalibrationDataAlreadySetError;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
/// No calibration data is available.
pub struct NoCalibrationDataError;

/// Result of the PHY calibration.
#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum CalibrationResult {
    /// The calibration data was valid and was used for calibration.
    Ok,

    /// The calibration data checksum check failed, or the calibration data was outdated.
    DataCheckFailed,
}

/// Loads saved PHY calibration data, for example from flash.
///
/// # Errors
///
/// [`CalibrationDataAlreadySetError`] when calibration data is already set, or the PHY
/// calibration has started.
pub fn set_phy_calibration_data(
    calibration_data: &PhyCalibrationData,
) -> Result<(), CalibrationDataAlreadySetError> {
    CALIBRATION_STATE.with(|state| {
        if !matches!(state, CalibrationState::NotCalibrated) {
            return Err(CalibrationDataAlreadySetError);
        }

        // SAFETY: before the calibration, only code that holds the state's lock accesses the data.
        let data = unsafe { &mut *CALIBRATION_DATA.0.get() };
        if data.is_some() {
            return Err(CalibrationDataAlreadySetError);
        }
        *data = Some(*calibration_data);
        Ok(())
    })
}

/// Copies the PHY calibration data to `buffer`.
///
/// # Errors
///
/// [`NoCalibrationDataError`] until the PHY calibration ends.
pub fn backup_phy_calibration_data(
    buffer: &mut PhyCalibrationData,
) -> Result<(), NoCalibrationDataError> {
    CALIBRATION_STATE.with(|state| {
        if !matches!(state, CalibrationState::Calibrated(_)) {
            return Err(NoCalibrationDataError);
        }

        // SAFETY: after the calibration, nothing writes the data.
        let data = unsafe { &*CALIBRATION_DATA.0.get() };
        buffer.copy_from_slice(unwrap!(data.as_ref(), "The calibration stores its data."));
        Ok(())
    })
}

/// Returns the result of the PHY calibration, or `None` before the calibration ends.
///
/// [`CalibrationResult::DataCheckFailed`] means that the loaded calibration data was outdated or
/// invalid. [`backup_phy_calibration_data`] then returns new data to save.
pub fn last_calibration_result() -> Option<CalibrationResult> {
    CALIBRATION_STATE.with(|state| match *state {
        CalibrationState::Calibrated(result) => Some(result),
        _ => None,
    })
}
