//! PHY initialization handling for chips with a radio.
//!
//! This should be considered an implementation detail of `esp-radio` and similar 3rd party crates.
//!
//! # Usage
//! ## Enabling and Disabling the PHY
//! Use [enable_phy] to enable the PHY. Drop the returned [PhyInitGuard] to disable the PHY.
//! Enabling / disabling the PHY is ref-counted so these actions need to be balanced.
//!
//! ## Calibration
//! The first [`enable_phy`] calibrates the PHY. The calibration runs in thread context with
//! interrupts enabled, except on the ESP32 and ESP32-S2. A mutex serializes the calibration.
//! Every library that enables the PHY sets one with [`set_calibration_lock`] before its first
//! [`enable_phy`], and the first call sets the mutex for all libraries.
//!
//! ## Backing Up and Restoring PHY Calibration Data
//! If the PHY has already been calibrated, you can use [backup_phy_calibration_data] to persist
//! calibration data elsewhere (e.g. in flash). Using [set_phy_calibration_data] you can restore
//! previously persisted calibration data.
//! ## Config Options
#![doc = include_str!(concat!(env!("OUT_DIR"), "/esp_phy_config_table.md"))]
//! ## Feature Flags
#![doc = document_features::document_features!(feature_label = r#"<span class="stab portability"><code>{feature}</code></span>"#)]
#![doc(html_logo_url = "https://docs.espressif.com/projects/rust/esp-rs-grey-bg.svg")]
#![no_std]
#![deny(missing_docs)]

// MUST be the first module
mod fmt;
pub(crate) mod reg_access;

use core::marker::PhantomData;

#[cfg(esp32)]
use esp_hal::time::{Duration, Instant};
use esp_sync::{NonReentrantMutex, RawMutex};

/// Tracks the number of references to the PHY clock.
static PHY_CLOCK_REF_COUNTER: NonReentrantMutex<u8> = NonReentrantMutex::new(0);

fn increase_phy_clock_ref_count_internal() {
    PHY_CLOCK_REF_COUNTER.with(|refcount| {
        let count = *refcount;

        if count == 0 {
            phy_clocks::enable_phy(true);
        }

        *refcount = unwrap!(count.checked_add(1), "PHY clock ref count overflowed.");
    })
}

fn decrease_phy_clock_ref_count_internal() {
    PHY_CLOCK_REF_COUNTER.with(|refcount| {
        let count = unwrap!(
            refcount.checked_sub(1),
            "PHY clock ref count underflowed. Either you forgot a PhyClockGuard, or used PhyController::decrease_phy_clock_ref_count incorrectly."
        );

        if count == 0 {
            phy_clocks::enable_phy(false);
        }

        *refcount = count;
    })
}

#[derive(Debug)]
/// Prevents the PHY clock from being disabled.
///
/// As long as at least one [PhyClockGuard] exists, the PHY clock will remain
/// active. To release this guard, you can either let it go out of scope or use
/// [PhyClockGuard::release] to explicitly release it.
pub struct PhyClockGuard<'d> {
    _phantom: PhantomData<&'d ()>,
}

impl PhyClockGuard<'_> {
    #[inline]
    /// Release the clock guard.
    ///
    /// The PHY clock will be disabled, if this is the last clock guard.
    pub fn release(self) {
        // Runs the Drop implementation
    }
}

impl Drop for PhyClockGuard<'_> {
    fn drop(&mut self) {
        decrease_phy_clock_ref_count_internal();
    }
}
pub(crate) mod sys {
    #[cfg(esp32)]
    pub use esp_wifi_sys_esp32::*;
    #[cfg(esp32c2)]
    pub use esp_wifi_sys_esp32c2::*;
    #[cfg(esp32c3)]
    pub use esp_wifi_sys_esp32c3::*;
    #[cfg(esp32c5)]
    pub use esp_wifi_sys_esp32c5::*;
    #[cfg(esp32c6)]
    pub use esp_wifi_sys_esp32c6::*;
    #[cfg(esp32c61)]
    pub use esp_wifi_sys_esp32c61::*;
    #[cfg(esp32h2)]
    pub use esp_wifi_sys_esp32h2::*;
    #[cfg(esp32h4)]
    pub use esp_wifi_sys_esp32h4::*;
    #[cfg(esp32h21)]
    pub use esp_wifi_sys_esp32h21::*;
    #[cfg(esp32s2)]
    pub use esp_wifi_sys_esp32s2::*;
    #[cfg(esp32s3)]
    pub use esp_wifi_sys_esp32s3::*;
    #[cfg(esp32s31)]
    pub use esp_wifi_sys_esp32s31::*;
}

mod calibration;
mod common_adapter;
mod phy_clocks;
mod phy_init_data;

pub use calibration::{
    CalibrationDataAlreadySetError,
    CalibrationResult,
    NoCalibrationDataError,
    PhyMutex,
    SpinMutex,
    backup_phy_calibration_data,
    last_calibration_result,
    set_calibration_lock,
    set_phy_calibration_data,
};

/// Length of the PHY calibration data.
pub const PHY_CALIBRATION_DATA_LENGTH: usize =
    core::mem::size_of::<sys::include::esp_phy_calibration_data_t>();

/// Type alias for opaque calibration data.
pub type PhyCalibrationData = [u8; PHY_CALIBRATION_DATA_LENGTH];

#[cfg(phy_backed_up_digital_register_count_is_set)]
type PhyDigRegsBackup =
    [u32; esp_metadata_generated::property!("phy.backed_up_digital_register_count")];

#[cfg(esp32)]
/// Callback to update the MAC time.
///
/// The duration is the delta, that has been accumulated between the PHY clock and the normal
/// system timers, since the last time this callback was called. This accounts for the PHY being
/// enabled and disabled, before this callback was set.
pub type MacTimeUpdateCb = fn(Duration);

static ESP_PHY_LOCK: RawMutex = RawMutex::new();

/// PHY initialization state
struct PhyState {
    /// Number of references to the PHY.
    ref_count: usize,

    #[cfg(phy_backed_up_digital_register_count_is_set)]
    /// Backup of the digital PHY registers.
    phy_digital_register_backup: Option<PhyDigRegsBackup>,

    // Chip specific.
    #[cfg(esp32)]
    /// Timestamp at which the modem clock domain state transitioned.
    phy_clock_state_transition_timestamp: Instant,
    #[cfg(esp32)]
    /// The accumulated delta since the last time the callback was called.
    mac_clock_delta_since_last_call: Duration,
    #[cfg(esp32)]
    /// Callback to update the MAC time.
    mac_time_update_cb: Option<MacTimeUpdateCb>,

    /// Hooks of a radio driver around the RF of the calibrated PHY.
    rf_hooks: Option<RfHooks>,
}

/// Hooks of a radio driver that turn the RF of a calibrated PHY on and off instead of the PHY
/// library.
///
/// A radio driver installs them with [set_rf_hooks], for example when the hardware can turn the RF
/// on by itself.
#[doc(hidden)]
#[derive(Clone, Copy, Debug)]
pub struct RfHooks {
    /// Turns the RF on. Returns `false` if the PHY library must wake the PHY up instead.
    pub turn_on: fn() -> bool,
    /// Turns the RF off. Returns `false` if the PHY library must turn it off instead.
    pub turn_off: fn() -> bool,
}

impl PhyState {
    /// Initialize the PHY state.
    pub const fn new() -> Self {
        Self {
            ref_count: 0,
            rf_hooks: None,

            #[cfg(phy_backed_up_digital_register_count_is_set)]
            phy_digital_register_backup: None,

            #[cfg(esp32)]
            phy_clock_state_transition_timestamp: Instant::EPOCH,
            #[cfg(esp32)]
            mac_clock_delta_since_last_call: Duration::ZERO,
            #[cfg(esp32)]
            mac_time_update_cb: None,
        }
    }

    #[cfg(phy_backed_up_digital_register_count_is_set)]
    /// Backup the digital PHY register into memory.
    fn backup_digital_regs(&mut self) {
        unsafe {
            sys::include::phy_dig_reg_backup(
                true,
                self.phy_digital_register_backup.get_or_insert_default() as *mut u32,
            );
        }
    }

    #[cfg(phy_backed_up_digital_register_count_is_set)]
    /// Restore the digital PHY registers from memory.
    ///
    /// This panics if the registers weren't previously backed up.
    fn restore_digital_regs(&mut self) {
        unsafe {
            sys::include::phy_dig_reg_backup(
                false,
                self.phy_digital_register_backup
                    .as_mut()
                    .expect("Can't restore digital PHY registers from backup, without a backup.")
                    as *mut u32,
            );
            self.phy_digital_register_backup = None;
        }
    }

    /// Increase the number of references to the PHY.
    ///
    /// If the reference count was zero, `power_up` says how the PHY comes up.
    pub fn increase_ref_count(&mut self, power_up: PowerUp) {
        if self.ref_count == 0 {
            #[cfg(esp32)]
            {
                let now = Instant::now();
                let delta = now - self.phy_clock_state_transition_timestamp;
                self.phy_clock_state_transition_timestamp = now;
                self.mac_clock_delta_since_last_call += delta;
            }
            if let PowerUp::Wake = power_up {
                phy_clocks::with_calibration_clocks(|| {
                    if !self.rf_hooks.is_some_and(|hooks| (hooks.turn_on)()) {
                        unsafe {
                            sys::include::phy_wakeup_init();
                        }
                    }
                    #[cfg(phy_backed_up_digital_register_count_is_set)]
                    self.restore_digital_regs();
                });
            }
        }
        #[cfg(esp32)]
        if let Some(cb) = self.mac_time_update_cb {
            (cb)(self.mac_clock_delta_since_last_call);
            self.mac_clock_delta_since_last_call = Duration::ZERO;
        }

        self.ref_count += 1;
    }

    /// Decrease the number of reference to the PHY.
    ///
    /// If the ref count hits zero, the PHY will be deinitialized.
    ///
    /// # Panics
    /// This panics, if the PHY ref count is already at zero.
    pub fn decrease_ref_count(&mut self) {
        self.ref_count = self
            .ref_count
            .checked_sub(1)
            .expect("PHY init ref count dropped below zero.");
        if self.ref_count == 0 {
            #[cfg(phy_backed_up_digital_register_count_is_set)]
            self.backup_digital_regs();
            if !self.rf_hooks.is_some_and(|hooks| (hooks.turn_off)()) {
                power_down_rf();
            }
            #[cfg(phy_hw_freq_hop)]
            unsafe {
                sys::include::phy_wait_freq_hw_hop_done();
            }
            #[cfg(esp32)]
            {
                self.phy_clock_state_transition_timestamp = Instant::now();
            }
            // The PHY clock guard will get released in the drop code of the PhyInitGuard. Note
            // that this accepts a slight skewing of the delta, since the clock will be disabled
            // after we record the value. This shouldn't be too bad though.
        }
    }
}

/// What brings the PHY up when its reference count leaves zero.
#[derive(Clone, Copy)]
enum PowerUp {
    /// The PHY library wakes the PHY up (`phy_wakeup_init`), or the [`RfHooks`] turn the RF on.
    Wake,
    /// The calibration that runs next brings the PHY up.
    Calibrated,
}

/// Disables the PHY and the RF, and powers down the PHY temperature sensor.
fn power_down_rf() {
    unsafe {
        sys::include::phy_close_rf();
        #[cfg(not(esp32))]
        sys::include::phy_xpd_tsens();
    }
}

/// Powers down the RF before a deep sleep, if a radio still uses the PHY.
///
/// esp-hal calls this at deep-sleep entry, because the sleep configuration does not power down the
/// RF. The reference count stays as it is, because the wake resets the chip.
///
/// See <https://github.com/espressif/esp-idf/blob/ad20ded62a2d67a26e501fdc1905f43ba7ad6c81/components/esp_phy/src/phy_init.c#L887-L896>.
#[cfg(soc_has_wifi)]
#[unsafe(no_mangle)]
extern "C" fn __esp_phy_deep_sleep_prepare() {
    PHY_STATE.with(|phy_state| {
        if phy_state.ref_count > 0 {
            power_down_rf();
        }
    });
}

/// Global PHY initialization state
static PHY_STATE: NonReentrantMutex<PhyState> = NonReentrantMutex::new(PhyState::new());

/// Prevents the PHY from being deinitialized.
///
/// As long as at least one [PhyInitGuard] exists, the PHY will remain initialized. To release this
/// guard, you can either let it go out of scope, or use [PhyInitGuard::release] to explicitly
/// release it.
#[derive(Debug)]
pub struct PhyInitGuard<'d> {
    _phy_clock_guard: PhyClockGuard<'d>,
}

impl PhyInitGuard<'_> {
    #[inline]
    /// Release the init guard.
    ///
    /// The PHY will be disabled, if this is the last init guard.
    pub fn release(self) {
        // Runs the Drop implementation
    }
}

impl Drop for PhyInitGuard<'_> {
    fn drop(&mut self) {
        PHY_STATE.with(|phy_state| phy_state.decrease_ref_count());
    }
}

/// Enables the PHY.
///
/// The first call calibrates the PHY. The calibration is a full RF calibration, unless
/// [`set_phy_calibration_data`] loaded saved calibration data. A call while the PHY calibrates
/// waits for the calibration, so it must run in thread context.
///
/// # Panics
///
/// Panics when the PHY is not calibrated and no calibration lock is set (see
/// [`set_calibration_lock`]).
pub fn enable_phy<'d>() -> PhyInitGuard<'d> {
    // In esp-idf, this is done after calculating the MAC time delta, but it shouldn't make
    // much of a difference.
    let _phy_clock_guard = enable_phy_clock();

    let calibrated = calibration::calibrate_once(|| {
        PHY_STATE.with(|phy_state| phy_state.increase_ref_count(PowerUp::Calibrated))
    });
    if !calibrated {
        PHY_STATE.with(|phy_state| phy_state.increase_ref_count(PowerUp::Wake));
    }

    PhyInitGuard { _phy_clock_guard }
}

/// Manually disable the PHY.
///
/// This is only useful if you [core::mem::forget] the [PhyInitGuard].
pub fn disable_phy() {
    PHY_STATE.with(|phy_state| phy_state.decrease_ref_count());
    // Balance the PhyClockGuard that was mem::forget'd with PhyInitGuard.
    // Without this, PHY_CLOCK_REF_COUNTER (u8) leaks on every phy_enable/phy_disable
    // cycle from the WiFi blob C-callback interface, overflowing after ~9 TCP connects.
    decrease_phy_clock_ref_count_internal();
}

/// Enable the PHY for Wi-Fi: enables the PHY ([enable_phy]) and turns Wi-Fi RX on.
///
/// Wi-Fi must use this instead of [enable_phy] so that combo modules (which do not power up in the
/// Wi-Fi RX state) actually receive.
pub fn enable_phy_with_wifi_rx() {
    core::mem::forget(enable_phy());
    set_wifi_rx_enabled(true);
}

/// Disable the PHY for Wi-Fi: turns Wi-Fi RX off and disables the PHY ([disable_phy]).
///
/// Counterpart to [enable_phy_with_wifi_rx]. Mirrors ESP-IDF's `esp_phy_disable_wrapper`.
pub fn disable_phy_with_wifi_rx() {
    set_wifi_rx_enabled(false);
    disable_phy();
}

/// Set the Wi-Fi RX state of the radio.
///
/// On combo modules the PHY does not power up in the Wi-Fi RX state, so Wi-Fi RX has to be enabled
/// explicitly whenever the PHY is brought up, and disabled again when it is torn down. This
/// mirrors the `phy_wifi_enable_set` calls ESP-IDF performs in its PHY enable/disable
/// wrappers.
///
/// On non-combo modules this is a no-op.
fn set_wifi_rx_enabled(enabled: bool) {
    cfg_select! {
        phy_combo_module => unsafe {
            sys::include::phy_wifi_enable_set(enabled as u8);
        },
        _ => {
            let _ = enabled;
        }
    }
}

/// Enable the PHY clock and acquire a [PhyClockGuard].
///
/// The PHY clock will only be disabled once all [PhyClockGuard]s are dropped.
pub fn enable_phy_clock<'d>() -> PhyClockGuard<'d> {
    increase_phy_clock_ref_count_internal();
    PhyClockGuard {
        _phantom: PhantomData,
    }
}

/// Set the MAC time update callback.
///
/// See [MacTimeUpdateCb] for details.
#[cfg(esp32)]
pub fn set_mac_time_update_cb(mac_time_update_cb: MacTimeUpdateCb) {
    PHY_STATE.with(|phy_state| phy_state.mac_time_update_cb = Some(mac_time_update_cb));
}

/// Installs or removes the [RfHooks].
///
/// The hooks run inside the lock of the PHY state, so they must not enable or disable the PHY.
#[doc(hidden)]
pub fn set_rf_hooks(rf_hooks: Option<RfHooks>) {
    PHY_STATE.with(|phy_state| phy_state.rf_hooks = rf_hooks);
}
