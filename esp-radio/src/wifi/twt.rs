//! Target Wake Time (TWT) types and configuration.
//!
//! TWT is a Wi-Fi 6 (802.11ax) feature that lets a station negotiate wake
//! intervals with an access point (AP). This can save much power.
//!
//! This module provides types to configure individual TWT (iTWT) agreements.
//!
//! ## Packet Buffering
//!
//! When TWT is active, the Wi-Fi firmware buffers outgoing packets and transmits
//! them only during TWT wake windows. A packet sent outside a wake window does
//! **not** wake up the modem. The firmware holds the packet until the next
//! scheduled window.
//!
//! For the lowest latency, send packets when
//! [`WifiController::wait_for_next_twt_wakeup`] returns. An independent timer
//! can drift from the TWT wakeups, and packets then miss their window.
//!
//! ## Event Subscribers
//!
//! The async TWT methods on [`WifiController`] wait for driver events. Each
//! pending call holds one event channel subscriber and needs queue capacity in
//! the event channel. For concurrent calls, or other tasks that wait for
//! events, increase the `ESP_RADIO_CONFIG_EVENT_CHANNEL_SUBSCRIBERS` and
//! `ESP_RADIO_CONFIG_EVENT_CHANNEL_CAPACITY` configuration options. The calls
//! panic when no subscriber is available. The calls apply no timeouts.
//!
//! ## Multiple Flows
//!
//! Up to eight iTWT flows (flow IDs 0–7) can be active at the same time. When
//! the wake window of any flow opens, the firmware sends **all** buffered
//! packets.

use core::fmt;

use docsplay::Display;
use enumset::{EnumSet, EnumSetType};
use esp_hal::time::Duration;
use portable_atomic::Ordering;
use procmacros::BuilderLite;

use super::{WifiController, WifiError, WifiEvent, esp_wifi_result, event, event::EVENT_CHANNEL};
use crate::sys::include::{
    wifi_itwt_probe_status_t,
    wifi_itwt_probe_status_t_ITWT_PROBE_FAIL,
    wifi_itwt_probe_status_t_ITWT_PROBE_STA_DISCONNECTED,
    wifi_itwt_probe_status_t_ITWT_PROBE_SUCCESS,
    wifi_itwt_probe_status_t_ITWT_PROBE_TIMEOUT,
    wifi_itwt_teardown_status_t,
    wifi_itwt_teardown_status_t_ITWT_TEARDOWN_FAIL,
    wifi_itwt_teardown_status_t_ITWT_TEARDOWN_SUCCESS,
    wifi_twt_config_t,
    wifi_twt_setup_cmds_t,
    wifi_twt_setup_cmds_t_TWT_ACCEPT,
    wifi_twt_setup_cmds_t_TWT_ALTERNATE,
    wifi_twt_setup_cmds_t_TWT_DEMAND,
    wifi_twt_setup_cmds_t_TWT_DICTATE,
    wifi_twt_setup_cmds_t_TWT_GROUPING,
    wifi_twt_setup_cmds_t_TWT_REJECT,
    wifi_twt_setup_cmds_t_TWT_REQUEST,
    wifi_twt_setup_cmds_t_TWT_SUGGEST,
    wifi_twt_setup_config_t,
    wifi_twt_type_t,
    wifi_twt_type_t_TWT_TYPE_BROADCAST,
    wifi_twt_type_t_TWT_TYPE_INDIVIDUAL,
};

/// TWT setup command type.
///
/// Indicates the type of TWT command used during negotiation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub enum SetupCommand {
    /// Station requests a TWT agreement.
    Request   = 0,
    /// Station suggests TWT parameters.
    Suggest   = 1,
    /// Station demands specific TWT parameters.
    Demand    = 2,
    /// TWT grouping.
    Grouping  = 3,
    /// AP accepts the TWT agreement.
    Accept    = 4,
    /// AP suggests alternate TWT parameters.
    Alternate = 5,
    /// AP dictates TWT parameters.
    Dictate   = 6,
    /// AP rejects the TWT agreement.
    Reject    = 7,
}

impl SetupCommand {
    #[allow(non_upper_case_globals)]
    fn from_raw(val: wifi_twt_setup_cmds_t) -> Self {
        match val {
            wifi_twt_setup_cmds_t_TWT_REQUEST => Self::Request,
            wifi_twt_setup_cmds_t_TWT_SUGGEST => Self::Suggest,
            wifi_twt_setup_cmds_t_TWT_DEMAND => Self::Demand,
            wifi_twt_setup_cmds_t_TWT_GROUPING => Self::Grouping,
            wifi_twt_setup_cmds_t_TWT_ACCEPT => Self::Accept,
            wifi_twt_setup_cmds_t_TWT_ALTERNATE => Self::Alternate,
            wifi_twt_setup_cmds_t_TWT_DICTATE => Self::Dictate,
            wifi_twt_setup_cmds_t_TWT_REJECT => Self::Reject,
            _ => panic!("Invalid TWT setup command: {}", val),
        }
    }
}

/// TWT flow type.
///
/// Determines whether the station must announce its wakeup to the AP.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub enum FlowType {
    /// The station sends a trigger frame to the AP when it wakes up.
    Announced   = 0,
    /// The station does not need to announce its wakeup.
    Unannounced = 1,
}

/// The on-air encoding of the TWT wake interval.
///
/// The interval is `mantissa * 2^exponent` microseconds. One interval can have
/// several encodings.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct RawWakeInterval {
    exponent: u8,
    mantissa: u16,
}

impl RawWakeInterval {
    /// Creates a new encoding of `mantissa * 2^exponent` microseconds.
    ///
    /// `exponent` must be at most 31, and `mantissa` must be nonzero.
    ///
    /// # Panics
    ///
    /// In debug builds, panics if `exponent` is greater than 31 or `mantissa` is 0.
    #[instability::unstable]
    pub fn new(exponent: u8, mantissa: u16) -> Self {
        debug_assert!(exponent <= 31, "wake interval exponent must be <= 31");
        debug_assert!(mantissa >= 1, "wake interval mantissa must be > 0");
        Self { exponent, mantissa }
    }

    /// Returns the exponent of the encoding.
    #[instability::unstable]
    pub fn exponent(&self) -> u8 {
        self.exponent
    }

    /// Returns the mantissa of the encoding.
    #[instability::unstable]
    pub fn mantissa(&self) -> u16 {
        self.mantissa
    }

    /// The wake interval in microseconds.
    fn as_micros(&self) -> u64 {
        (self.mantissa as u64) << self.exponent
    }
}

/// The on-air encoding of the nominal minimum TWT wake duration.
///
/// Each variant holds the number of units. The number must be nonzero.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub enum RawWakeDuration {
    /// A number of 256 µs units.
    Us256(u8),
    /// A number of time units (TU). One TU is 1024 µs.
    Tu(u8),
}

impl RawWakeDuration {
    /// The wake duration in microseconds.
    fn as_micros(&self) -> u64 {
        match *self {
            Self::Us256(units) => units as u64 * 256,
            Self::Tu(units) => units as u64 * 1024,
        }
    }

    fn units(&self) -> u8 {
        match *self {
            Self::Us256(units) | Self::Tu(units) => units,
        }
    }
}

/// A TWT flow identifier (0–7).
///
/// A flow ID in the range 0–7 identifies each individual TWT agreement.
/// A [`FlowId`] always refers to exactly one flow. To address all flows in a
/// request, use [`FlowTarget::All`].
#[derive(Debug, EnumSetType, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
#[enumset(repr = "u8")]
pub enum FlowId {
    /// Flow 0.
    Flow0 = 0,
    /// Flow 1.
    Flow1 = 1,
    /// Flow 2.
    Flow2 = 2,
    /// Flow 3.
    Flow3 = 3,
    /// Flow 4.
    Flow4 = 4,
    /// Flow 5.
    Flow5 = 5,
    /// Flow 6.
    Flow6 = 6,
    /// Flow 7.
    Flow7 = 7,
}

impl FlowId {
    /// Returns the numeric flow ID (0–7).
    #[instability::unstable]
    pub fn as_u8(self) -> u8 {
        self as u8
    }

    pub(crate) fn from_raw(val: u8) -> Self {
        match val {
            0 => Self::Flow0,
            1 => Self::Flow1,
            2 => Self::Flow2,
            3 => Self::Flow3,
            4 => Self::Flow4,
            5 => Self::Flow5,
            6 => Self::Flow6,
            7 => Self::Flow7,
            _ => panic!("Invalid TWT flow ID: {}", val),
        }
    }
}

/// Raw flow ID meaning "all flows" in teardown/suspend operations and events.
pub(crate) const FLOW_ID_ALL: u8 = 8;

/// Target for a TWT operation — either a specific flow or all active flows.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub enum FlowTarget {
    /// A single flow identified by its [`FlowId`].
    Id(FlowId),
    /// All active flows.
    All,
}

impl From<FlowId> for FlowTarget {
    fn from(id: FlowId) -> Self {
        FlowTarget::Id(id)
    }
}

impl FlowTarget {
    pub(crate) fn as_raw(self) -> u8 {
        match self {
            FlowTarget::Id(id) => id.as_u8(),
            FlowTarget::All => FLOW_ID_ALL,
        }
    }
}

#[procmacros::doc_replace]
/// Configuration for an individual TWT (iTWT) setup.
///
/// To create a configuration, start from [`ITwtConfig::default`] and use the
/// builder methods:
///
/// ```rust,no_run
/// # {before_snippet}
/// # use core::default::Default;
/// # use esp_hal::time::Duration;
/// # use esp_radio::wifi::twt::*;
/// let config = ITwtConfig::default()
///     .with_setup_cmd(SetupCommand::Request)
///     .with_trigger(true)
///     .with_flow_type(FlowType::Announced)
///     .with_wake_interval(Duration::from_millis(20))
///     .with_min_wake_duration(Duration::from_micros(2048))
///     .with_timeout(Duration::from_secs(5));
/// # {after_snippet}
/// ```
#[derive(BuilderLite, Clone, Copy, PartialEq, Eq, Hash)]
#[instability::unstable]
pub struct ITwtConfig {
    /// The type of TWT command.
    setup_cmd: SetupCommand,

    /// Whether this is a trigger-enabled TWT.
    trigger: bool,

    /// The flow type (announced or unannounced).
    flow_type: FlowType,

    /// The flow ID.
    ///
    /// The AP assigns the flow ID and usually ignores the value in a setup
    /// request. Read the assigned flow ID from the negotiated configuration.
    #[builder_lite(skip_setter)]
    flow_id: FlowId,

    /// Internal correlation ID that matches setup responses to requests.
    ///
    /// [`WifiController::itwt_setup`] assigns it.
    #[builder_lite(skip_setter, skip_getter)]
    twt_id: u16,

    /// How often the station wakes up.
    #[builder_lite(skip_setter, skip_getter)]
    wake_interval: RawWakeInterval,

    /// The nominal minimum time the station stays awake in each service period.
    #[builder_lite(skip_setter, skip_getter)]
    min_wake_duration: RawWakeDuration,

    /// Timeout for receiving the setup action frame response.
    timeout: Duration,
}

impl Default for ITwtConfig {
    fn default() -> Self {
        Self {
            setup_cmd: SetupCommand::Request,
            trigger: true,
            flow_type: FlowType::Announced,
            flow_id: FlowId::Flow0,
            twt_id: 0,
            wake_interval: RawWakeInterval::new(0, 1),
            min_wake_duration: RawWakeDuration::Us256(1),
            timeout: Duration::from_millis(5000),
        }
    }
}

impl fmt::Debug for ITwtConfig {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("ITwtConfig")
            .field("setup_cmd", &self.setup_cmd)
            .field("trigger", &self.trigger)
            .field("flow_type", &self.flow_type)
            .field("flow_id", &self.flow_id)
            .field("wake_interval", &self.wake_interval())
            .field("wake_duration", &self.wake_duration())
            .field("timeout", &self.timeout)
            .finish()
    }
}

#[cfg(feature = "defmt")]
impl defmt::Format for ITwtConfig {
    fn format(&self, fmt: defmt::Formatter<'_>) {
        defmt::write!(
            fmt,
            "ITwtConfig {{ \
            setup_cmd: {}, trigger: {}, flow_type: {}, flow_id: {}, \
            wake_interval: {}, wake_duration: {}, \
            timeout: {} }}",
            self.setup_cmd,
            self.trigger,
            self.flow_type,
            self.flow_id,
            self.wake_interval(),
            self.wake_duration(),
            self.timeout,
        );
    }
}

impl ITwtConfig {
    /// Sets the on-air encoding of the wake interval.
    ///
    /// Prefer [`with_wake_interval`](Self::with_wake_interval). Use this method
    /// only to work around AP bugs. One interval can have several encodings, and
    /// some APs handle only some of them.
    #[instability::unstable]
    pub fn with_raw_wake_interval(mut self, interval: RawWakeInterval) -> Self {
        self.wake_interval = interval;
        self
    }

    /// Sets the on-air encoding of the nominal minimum wake duration.
    ///
    /// Prefer [`with_min_wake_duration`](Self::with_min_wake_duration). Use this
    /// method only to work around AP bugs, for example APs that change the unit.
    ///
    /// # Panics
    ///
    /// In debug builds, panics if the number of units is 0.
    #[instability::unstable]
    pub fn with_raw_min_wake_duration(mut self, duration: RawWakeDuration) -> Self {
        debug_assert!(duration.units() >= 1, "wake duration must be > 0");
        self.min_wake_duration = duration;
        self
    }

    /// Returns the on-air encoding of the wake interval.
    #[instability::unstable]
    pub fn raw_wake_interval(&self) -> RawWakeInterval {
        self.wake_interval
    }

    /// Returns the on-air encoding of the nominal minimum wake duration.
    #[instability::unstable]
    pub fn raw_min_wake_duration(&self) -> RawWakeDuration {
        self.min_wake_duration
    }

    pub(crate) fn twt_id(&self) -> u16 {
        self.twt_id
    }

    /// Sets the TWT wake interval.
    ///
    /// The wake interval is how often the station wakes up. The protocol encodes
    /// it as `mantissa * 2^exponent` microseconds. This method selects the
    /// encoding.
    ///
    /// The interval must be nonzero. The firmware rejects very small and very
    /// large values. Some APs silently change very large values (hours).
    ///
    /// # Panics
    ///
    /// In debug builds, panics if `interval` is zero.
    #[instability::unstable]
    pub fn with_wake_interval(mut self, interval: Duration) -> Self {
        let us = interval.as_micros();
        debug_assert!(us > 0, "wake interval must be > 0");

        let mut exponent = 0u8;
        let mut mantissa = us;
        while mantissa > 65535 && exponent < 31 {
            exponent += 1;
            mantissa = us >> exponent;
        }

        self.wake_interval = RawWakeInterval::new(exponent, mantissa as u16);
        self
    }

    /// Sets the nominal minimum wake duration.
    ///
    /// The wake duration is the minimum time the station stays awake in each
    /// TWT service period. The protocol encodes it in 256 µs or 1024 µs units.
    /// This method selects the unit.
    ///
    /// The duration must be nonzero. The firmware rejects very small and very
    /// large values. Some APs silently change the unit, which limits the
    /// duration to approximately 65 ms.
    ///
    /// # Panics
    ///
    /// In debug builds, panics if `duration` is zero or longer than 255 TU
    /// (261,120 µs).
    #[instability::unstable]
    pub fn with_min_wake_duration(mut self, duration: Duration) -> Self {
        let us = duration.as_micros();
        debug_assert!(us > 0, "wake duration must be > 0");

        // Try 256µs units first (finer granularity)
        let units_256 = us.div_ceil(256);
        self.min_wake_duration = if units_256 <= 255 {
            RawWakeDuration::Us256(units_256 as u8)
        } else {
            // Fall back to TU (1024µs) units
            let units_tu = us.div_ceil(1024);
            debug_assert!(
                units_tu <= 255,
                "wake duration exceeds maximum possible value"
            );
            RawWakeDuration::Tu(units_tu.min(255) as u8)
        };
        self
    }

    /// Returns the wake interval as a [`Duration`].
    #[instability::unstable]
    pub fn wake_interval(&self) -> Duration {
        Duration::from_micros(self.wake_interval.as_micros())
    }

    /// Returns the nominal minimum wake duration as a [`Duration`].
    #[instability::unstable]
    pub fn wake_duration(&self) -> Duration {
        Duration::from_micros(self.min_wake_duration.as_micros())
    }

    pub(crate) fn to_raw(self) -> wifi_twt_setup_config_t {
        debug_assert!(self.wake_interval.exponent <= 31);
        debug_assert!(self.wake_interval.mantissa >= 1);
        debug_assert!(self.min_wake_duration.units() >= 1);
        let wake_duration_unit = match self.min_wake_duration {
            RawWakeDuration::Us256(_) => 0,
            RawWakeDuration::Tu(_) => 1,
        };
        let raw = wifi_twt_setup_config_t {
            setup_cmd: self.setup_cmd as wifi_twt_setup_cmds_t,
            _bitfield_align_1: Default::default(),
            _bitfield_1: wifi_twt_setup_config_t::new_bitfield_1(
                self.trigger as u16,
                self.flow_type as u16,
                self.flow_id.as_u8() as u16,
                self.wake_interval.exponent as u16,
                wake_duration_unit,
                0, // reserved
            ),
            min_wake_dura: self.min_wake_duration.units(),
            wake_invl_mant: self.wake_interval.mantissa,
            twt_id: self.twt_id,
            timeout_time_ms: self.timeout.as_millis() as u16,
        };
        trace!(
            "to_raw: setup_cmd={} trigger={} flow_type={} flow_id={} wake_invl_expn={} wake_duration_unit={} min_wake_dura={} wake_invl_mant={} twt_id={} timeout_time_ms={}",
            raw.setup_cmd,
            raw.trigger(),
            raw.flow_type(),
            raw.flow_id(),
            raw.wake_invl_expn(),
            raw.wake_duration_unit(),
            raw.min_wake_dura,
            raw.wake_invl_mant,
            raw.twt_id,
            raw.timeout_time_ms
        );
        raw
    }

    pub(crate) fn from_raw(raw: &wifi_twt_setup_config_t) -> Self {
        trace!(
            "from_raw: setup_cmd={} trigger={} flow_type={} flow_id={} wake_invl_expn={} wake_duration_unit={} min_wake_dura={} wake_invl_mant={} twt_id={} timeout_time_ms={}",
            raw.setup_cmd,
            raw.trigger(),
            raw.flow_type(),
            raw.flow_id(),
            raw.wake_invl_expn(),
            raw.wake_duration_unit(),
            raw.min_wake_dura,
            raw.wake_invl_mant,
            raw.twt_id,
            raw.timeout_time_ms
        );
        Self {
            setup_cmd: SetupCommand::from_raw(raw.setup_cmd),
            trigger: raw.trigger() != 0,
            flow_type: if raw.flow_type() != 0 {
                FlowType::Unannounced
            } else {
                FlowType::Announced
            },
            flow_id: FlowId::from_raw(raw.flow_id() as u8),
            twt_id: raw.twt_id,
            wake_interval: RawWakeInterval {
                exponent: raw.wake_invl_expn() as u8,
                mantissa: raw.wake_invl_mant,
            },
            min_wake_duration: if raw.wake_duration_unit() != 0 {
                RawWakeDuration::Tu(raw.min_wake_dura)
            } else {
                RawWakeDuration::Us256(raw.min_wake_dura)
            },
            timeout: Duration::from_millis(raw.timeout_time_ms as u64),
        }
    }
}

/// Status value used by the iTWT setup event to indicate success.
pub(crate) const ITWT_SETUP_SUCCESS: i32 = 1;

/// Status of an iTWT teardown operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub enum ITwtTeardownStatus {
    /// Teardown failed (station failed to send teardown frame).
    Fail    = 0,
    /// Teardown succeeded (station sent teardown frame or received one from AP).
    Success = 1,
}

impl ITwtTeardownStatus {
    #[allow(non_upper_case_globals)]
    pub(crate) fn from_raw(val: wifi_itwt_teardown_status_t) -> Self {
        match val {
            wifi_itwt_teardown_status_t_ITWT_TEARDOWN_SUCCESS => Self::Success,
            wifi_itwt_teardown_status_t_ITWT_TEARDOWN_FAIL => Self::Fail,
            _ => panic!("Invalid iTWT teardown status: {}", val),
        }
    }
}

/// Status of an iTWT probe operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub enum ITwtProbeStatus {
    /// Probe failed.
    Fail         = 0,
    /// Probe succeeded.
    Success      = 1,
    /// Probe timed out.
    Timeout      = 2,
    /// Station disconnected during probe.
    Disconnected = 3,
}

impl ITwtProbeStatus {
    #[allow(non_upper_case_globals)]
    pub(crate) fn from_raw(val: wifi_itwt_probe_status_t) -> Self {
        match val {
            wifi_itwt_probe_status_t_ITWT_PROBE_SUCCESS => Self::Success,
            wifi_itwt_probe_status_t_ITWT_PROBE_TIMEOUT => Self::Timeout,
            wifi_itwt_probe_status_t_ITWT_PROBE_STA_DISCONNECTED => Self::Disconnected,
            wifi_itwt_probe_status_t_ITWT_PROBE_FAIL => Self::Fail,
            _ => panic!("Invalid iTWT probe status: {}", val),
        }
    }
}

#[cfg(feature = "unstable")]
fn teardown_result(status: ITwtTeardownStatus) -> Result<(), WifiError> {
    match status {
        ITwtTeardownStatus::Success => Ok(()),
        ITwtTeardownStatus::Fail => Err(WifiError::Twt(Error::TeardownFailed)),
    }
}

#[cfg(feature = "unstable")]
fn probe_result(status: ITwtProbeStatus) -> Result<(), WifiError> {
    match status {
        ITwtProbeStatus::Success => Ok(()),
        ITwtProbeStatus::Fail => Err(WifiError::Twt(Error::ProbeFailed)),
        ITwtProbeStatus::Timeout => Err(WifiError::Twt(Error::ProbeTimeout)),
        ITwtProbeStatus::Disconnected => Err(WifiError::NotConnected),
    }
}

/// Errors specific to Target Wake Time (TWT) operations.
#[derive(Display, Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub enum Error {
    /// All TWT flow IDs are in use.
    Full,
    /// TWT setup action frame response timed out.
    SetupTimeout,
    /// TWT setup action frame transmission failed.
    SetupTxFail,
    /// TWT setup was rejected by the AP.
    SetupRejected,
    /// The station failed to send the teardown frame.
    TeardownFailed,
    /// Suspending the TWT agreement failed.
    SuspendFailed,
    /// The probe request failed.
    ProbeFailed,
    /// The probe request timed out.
    ProbeTimeout,
}

impl core::error::Error for Error {}

/// TWT kind (individual or broadcast).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub enum Kind {
    /// Individual TWT agreement.
    Individual = 0,
    /// Broadcast TWT agreement.
    Broadcast  = 1,
}

impl Kind {
    #[allow(non_upper_case_globals)]
    pub(crate) fn from_raw(val: wifi_twt_type_t) -> Self {
        match val {
            wifi_twt_type_t_TWT_TYPE_BROADCAST => Self::Broadcast,
            wifi_twt_type_t_TWT_TYPE_INDIVIDUAL => Self::Individual,
            _ => panic!("Invalid TWT type: {}", val),
        }
    }
}

/// General TWT configuration options.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, BuilderLite)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct Config {
    /// Whether to post a wakeup event when TWT wakes up.
    post_wakeup_event: bool,
    /// Whether to send QoS Null frames to keep the connection alive.
    enable_keep_alive: bool,
}

impl Config {
    pub(crate) fn to_raw(self) -> wifi_twt_config_t {
        wifi_twt_config_t {
            post_wakeup_event: self.post_wakeup_event,
            twt_enable_keep_alive: self.enable_keep_alive,
        }
    }
}

/// Information about a TWT wakeup event.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct WakeupInfo {
    /// The TWT type (individual or broadcast).
    pub twt_type: Kind,
    /// The flow ID that woke up.
    pub flow_id: FlowId,
}

/// Error returned by [`WifiController::wait_for_next_twt_wakeup`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub enum WaitError {
    /// An active TWT flow was torn down (by the station or the AP).
    FlowTornDown {
        /// The flow that was torn down.
        flow_id: FlowId,
        /// Teardown status.
        status: ITwtTeardownStatus,
    },
    /// The station disconnected from the AP.
    Disconnected,
}

impl fmt::Display for WaitError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::FlowTornDown { flow_id, .. } => {
                write!(f, "TWT flow {:?} torn down", flow_id)
            }
            Self::Disconnected => write!(f, "station disconnected"),
        }
    }
}

impl core::error::Error for WaitError {}

/// Information about a successfully negotiated iTWT agreement.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub struct ITwtSetupInfo {
    /// The negotiated iTWT setup configuration (may differ from requested).
    pub config: ITwtConfig,
    /// TWT service period start time.
    pub target_wake_time: u64,
}

/// Information about a failed iTWT setup.
///
/// `config` holds the AP's response (`setup_cmd` and the proposed
/// parameters), which can be used to re-request a setup with the AP's
/// parameters.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub struct ITwtSetupFailedInfo {
    /// The configuration returned in the failure event.
    pub config: ITwtConfig,
    /// Setup status code (non-1 value indicates failure).
    pub status: i32,
    /// Failure reason code.
    pub reason: u8,
}

/// Errors that can occur during an iTWT setup.
#[derive(Display, Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub enum ITwtSetupError {
    /// The AP responded with a non-success status.
    Rejected(ITwtSetupFailedInfo),

    /// A Wi-Fi error occurred.
    Wifi(WifiError),
}

impl From<WifiError> for ITwtSetupError {
    fn from(error: WifiError) -> Self {
        ITwtSetupError::Wifi(error)
    }
}

impl core::error::Error for ITwtSetupError {}

#[cfg(feature = "unstable")]
impl WifiController<'_> {
    #[procmacros::doc_replace]
    /// Negotiates an individual Target Wake Time (iTWT) agreement with the AP.
    ///
    /// The AP can accept, change, or reject the requested parameters. On
    /// success, the returned [`ITwtSetupInfo`] holds the negotiated
    /// configuration. Up to eight agreements can be active at the same time.
    ///
    /// Each call gets a unique `twt_id` that matches the response to the
    /// request. The driver applies no timeout.
    ///
    /// Each pending call holds one event channel subscriber and needs queue
    /// capacity in the event channel. To run several TWT calls at the same
    /// time, or next to other tasks that wait for events, increase the
    /// `ESP_RADIO_CONFIG_EVENT_CHANNEL_SUBSCRIBERS` and
    /// `ESP_RADIO_CONFIG_EVENT_CHANNEL_CAPACITY` configuration options.
    ///
    /// # Examples
    ///
    /// ```rust,no_run
    /// # {before_snippet}
    /// # use esp_hal::time::Duration;
    /// # use esp_radio::wifi::twt::ITwtConfig;
    /// # let controller =
    /// #   esp_radio::wifi::WifiController::new(peripherals.WIFI, Default::default())?;
    /// let setup = ITwtConfig::default()
    ///     .with_wake_interval(Duration::from_millis(500))
    ///     .with_min_wake_duration(Duration::from_millis(65));
    ///
    /// let info = controller.itwt_setup(setup).await?;
    /// println!(
    ///     "flow_id={:?}, interval={:?}",
    ///     info.config.flow_id(),
    ///     info.config.wake_interval()
    /// );
    /// # {after_snippet}
    /// ```
    ///
    /// # Panics
    ///
    /// Panics if no event channel subscriber is available.
    ///
    /// # Errors
    ///
    /// - [`ITwtSetupError::Rejected`] when the AP rejects the request.
    /// - [`ITwtSetupError::Wifi`] with [`WifiError::NotConnected`] when the station is not
    ///   connected or disconnects while the call waits.
    /// - [`ITwtSetupError::Wifi`] with another [`WifiError`] when the driver rejects the request.
    ///
    /// # Cancellation Safety
    ///
    /// Dropping the future stops the wait, but it does not cancel the setup request. The AP can
    /// still accept the agreement.
    #[instability::unstable]
    pub async fn itwt_setup(
        &self,
        mut config: ITwtConfig,
    ) -> Result<ITwtSetupInfo, ITwtSetupError> {
        use portable_atomic::AtomicU16;
        /// Monotonic counter for assigning unique `twt_id` values to iTWT setup
        /// requests.
        static NEXT_TWT_ID: AtomicU16 = AtomicU16::new(0);
        const TWT_ID_MASK: u16 = 0x7FFF;

        event::enable_wifi_events(
            WifiEvent::IndividualTargetWakeTimeSetup | WifiEvent::StationDisconnected,
        );

        let mut subscriber = EVENT_CHANNEL
            .subscriber()
            .expect("Unable to subscribe to events - consider increasing ESP_RADIO_CONFIG_EVENT_CHANNEL_SUBSCRIBERS (esp-radio config option `event_channel_subscribers`)");

        if !self.is_connected() {
            return Err(WifiError::NotConnected.into());
        }

        // ESP-IDF accepts a `twt_id` in [0, 32767]. Wrap within 15 bits.
        let twt_id = NEXT_TWT_ID.fetch_add(1, Ordering::Relaxed) & TWT_ID_MASK;
        config.twt_id = twt_id;

        let mut raw = config.to_raw();
        esp_wifi_result!(unsafe { crate::sys::include::esp_wifi_sta_itwt_setup(&mut raw) })?;

        loop {
            match subscriber.next_message_pure().await {
                event::EventInfo::IndividualTargetWakeTimeSetup {
                    config: negotiated_config,
                    status,
                    reason,
                    target_wake_time,
                } => {
                    if negotiated_config.twt_id() != twt_id {
                        continue;
                    }
                    if status == ITWT_SETUP_SUCCESS {
                        break Ok(ITwtSetupInfo {
                            config: negotiated_config,
                            target_wake_time,
                        });
                    } else {
                        break Err(ITwtSetupError::Rejected(ITwtSetupFailedInfo {
                            config: negotiated_config,
                            status,
                            reason,
                        }));
                    }
                }
                event::EventInfo::StationDisconnected { .. } => {
                    break Err(WifiError::NotConnected.into());
                }
                _ => {}
            }
        }
    }

    #[procmacros::doc_replace]
    /// Tears down an individual TWT agreement.
    ///
    /// To tear down all active agreements, use [`FlowTarget::All`].
    ///
    /// The call completes on the first teardown event that covers the flow. A
    /// teardown of the same flow by the AP also completes the call. A
    /// [`FlowTarget::All`] request completes on an event that covers all flows.
    /// The driver applies no timeout.
    ///
    /// Concurrent calls must use different flow IDs. Otherwise, the results can
    /// be incorrect.
    ///
    /// Each pending call holds one event channel subscriber and needs queue
    /// capacity in the event channel. For concurrent calls, or other tasks that
    /// wait for events, increase the `ESP_RADIO_CONFIG_EVENT_CHANNEL_SUBSCRIBERS`
    /// and `ESP_RADIO_CONFIG_EVENT_CHANNEL_CAPACITY` configuration options.
    ///
    /// # Examples
    ///
    /// ```rust,no_run
    /// # {before_snippet}
    /// # use esp_radio::wifi::twt::FlowId;
    /// # let controller =
    /// #   esp_radio::wifi::WifiController::new(peripherals.WIFI, Default::default())?;
    /// controller.itwt_teardown(FlowId::Flow0).await?;
    /// # {after_snippet}
    /// ```
    ///
    /// # Panics
    ///
    /// Panics if no event channel subscriber is available.
    ///
    /// # Errors
    ///
    /// - [`WifiError::Twt`] with [`Error::TeardownFailed`] when the station cannot send the
    ///   teardown frame.
    /// - [`WifiError::NotConnected`] when the station is not connected or disconnects while the
    ///   call waits.
    ///
    /// # Cancellation Safety
    ///
    /// Dropping the future stops the wait, but it does not cancel the teardown request.
    #[instability::unstable]
    pub async fn itwt_teardown(&self, target: impl Into<FlowTarget>) -> Result<(), WifiError> {
        self.itwt_teardown_internal(target.into()).await
    }
    async fn itwt_teardown_internal(&self, target: FlowTarget) -> Result<(), WifiError> {
        event::enable_wifi_events(
            WifiEvent::IndividualTargetWakeTimeTeardown | WifiEvent::StationDisconnected,
        );

        let mut subscriber = EVENT_CHANNEL
            .subscriber()
            .expect("Unable to subscribe to events - consider increasing ESP_RADIO_CONFIG_EVENT_CHANNEL_SUBSCRIBERS (esp-radio config option `event_channel_subscribers`)");

        if !self.is_connected() {
            return Err(WifiError::NotConnected);
        }

        esp_wifi_result!(unsafe {
            crate::sys::include::esp_wifi_sta_itwt_teardown(target.as_raw() as i32)
        })?;

        loop {
            match subscriber.next_message_pure().await {
                event::EventInfo::IndividualTargetWakeTimeTeardown { flows, status } => {
                    match target {
                        // A "teardown all" completes when the event covers all flows.
                        FlowTarget::All => {
                            if flows != EnumSet::all() {
                                continue;
                            }
                        }
                        FlowTarget::Id(id) => {
                            if !flows.contains(id) {
                                continue;
                            }
                        }
                    }
                    break teardown_result(status);
                }
                event::EventInfo::StationDisconnected { .. } => {
                    break Err(WifiError::NotConnected);
                }
                _ => {}
            }
        }
    }

    #[procmacros::doc_replace]
    /// Suspends an individual TWT agreement for the given duration.
    ///
    /// The station stops following the TWT schedule for `suspend_time`, then
    /// resumes it. To suspend all active agreements, use [`FlowTarget::All`].
    ///
    /// The call completes on the first suspend event that covers the flow. A
    /// suspend of the same flow by the AP also completes the call. The driver
    /// applies no timeout.
    ///
    /// Concurrent calls must use different flow IDs. Otherwise, the results can
    /// be incorrect.
    ///
    /// Each pending call holds one event channel subscriber and needs queue
    /// capacity in the event channel. For concurrent calls, or other tasks that
    /// wait for events, increase the `ESP_RADIO_CONFIG_EVENT_CHANNEL_SUBSCRIBERS`
    /// and `ESP_RADIO_CONFIG_EVENT_CHANNEL_CAPACITY` configuration options.
    ///
    /// # Examples
    ///
    /// ```rust,no_run
    /// # {before_snippet}
    /// # use esp_hal::time::Duration;
    /// # use esp_radio::wifi::twt::FlowId;
    /// # let controller =
    /// #   esp_radio::wifi::WifiController::new(peripherals.WIFI, Default::default())?;
    /// // Suspend flow 0 for 5 seconds
    /// controller
    ///     .itwt_suspend(FlowId::Flow0, Duration::from_secs(5))
    ///     .await?;
    /// # {after_snippet}
    /// ```
    ///
    /// # Panics
    ///
    /// Panics if no event channel subscriber is available.
    ///
    /// # Errors
    ///
    /// - [`WifiError::Twt`] with [`Error::SuspendFailed`] when the driver reports a failed suspend.
    /// - [`WifiError::NotConnected`] when the station is not connected or disconnects while the
    ///   call waits.
    ///
    /// # Cancellation Safety
    ///
    /// Dropping the future stops the wait, but it does not cancel the suspend request.
    #[instability::unstable]
    pub async fn itwt_suspend(
        &self,
        target: impl Into<FlowTarget>,
        suspend_time: Duration,
    ) -> Result<(), WifiError> {
        self.itwt_suspend_internal(target.into(), suspend_time)
            .await
    }
    async fn itwt_suspend_internal(
        &self,
        target: FlowTarget,
        suspend_time: Duration,
    ) -> Result<(), WifiError> {
        event::enable_wifi_events(
            WifiEvent::IndividualTargetWakeTimeSuspend | WifiEvent::StationDisconnected,
        );

        let mut subscriber = EVENT_CHANNEL
            .subscriber()
            .expect("Unable to subscribe to events - consider increasing ESP_RADIO_CONFIG_EVENT_CHANNEL_SUBSCRIBERS (esp-radio config option `event_channel_subscribers`)");

        if !self.is_connected() {
            return Err(WifiError::NotConnected);
        }

        esp_wifi_result!(unsafe {
            crate::sys::include::esp_wifi_sta_itwt_suspend(
                target.as_raw() as i32,
                suspend_time.as_millis() as i32,
            )
        })?;

        loop {
            match subscriber.next_message_pure().await {
                event::EventInfo::IndividualTargetWakeTimeSuspend {
                    status,
                    suspended_flows,
                    actual_suspend_time_ms: _,
                } => {
                    match target {
                        FlowTarget::All => {}
                        FlowTarget::Id(id) => {
                            if !suspended_flows.contains(id) {
                                continue;
                            }
                        }
                    }
                    if status == 0 {
                        break Ok(());
                    } else {
                        break Err(WifiError::Twt(Error::SuspendFailed));
                    }
                }
                event::EventInfo::StationDisconnected { .. } => {
                    break Err(WifiError::NotConnected);
                }
                _ => {}
            }
        }
    }

    #[procmacros::doc_replace]
    /// Sends a probe request to synchronize the timing synchronization function
    /// (TSF) clock of the station with the AP.
    ///
    /// During iTWT, the station misses beacons while it sleeps, so its local
    /// clock drifts. Periodic probes keep the clocks aligned, and they prevent
    /// the AP from tearing down the agreement.
    ///
    /// `timeout` is the estimated time to send the probe request and receive the
    /// probe response. The driver applies no other timeout.
    ///
    /// Probe events carry no identifier. Do not send a probe while another
    /// probe is in progress.
    ///
    /// Each pending call holds one event channel subscriber and needs queue
    /// capacity in the event channel. For concurrent calls, or other tasks that
    /// wait for events, increase the `ESP_RADIO_CONFIG_EVENT_CHANNEL_SUBSCRIBERS`
    /// and `ESP_RADIO_CONFIG_EVENT_CHANNEL_CAPACITY` configuration options.
    ///
    /// # Examples
    ///
    /// ```rust,no_run
    /// # {before_snippet}
    /// # use esp_hal::time::Duration;
    /// # let controller =
    /// #   esp_radio::wifi::WifiController::new(peripherals.WIFI, Default::default())?;
    /// // Send a probe with a 50 ms timeout
    /// controller
    ///     .itwt_send_probe(Duration::from_millis(50))
    ///     .await?;
    /// # {after_snippet}
    /// ```
    ///
    /// # Panics
    ///
    /// Panics if no event channel subscriber is available.
    ///
    /// # Errors
    ///
    /// - [`WifiError::Twt`] with [`Error::ProbeTimeout`] or [`Error::ProbeFailed`] when the probe
    ///   does not succeed.
    /// - [`WifiError::NotConnected`] when the station is not connected or disconnects while the
    ///   call waits.
    ///
    /// # Cancellation Safety
    ///
    /// Dropping the future stops the wait, but it does not cancel the probe.
    #[instability::unstable]
    pub async fn itwt_send_probe(&self, timeout: Duration) -> Result<(), WifiError> {
        event::enable_wifi_events(
            WifiEvent::IndividualTargetWakeTimeProbe | WifiEvent::StationDisconnected,
        );

        let mut subscriber = EVENT_CHANNEL
            .subscriber()
            .expect("Unable to subscribe to events - consider increasing ESP_RADIO_CONFIG_EVENT_CHANNEL_SUBSCRIBERS (esp-radio config option `event_channel_subscribers`)");

        if !self.is_connected() {
            return Err(WifiError::NotConnected);
        }

        esp_wifi_result!(unsafe {
            crate::sys::include::esp_wifi_sta_itwt_send_probe_req(timeout.as_millis() as i32)
        })?;

        loop {
            match subscriber.next_message_pure().await {
                event::EventInfo::IndividualTargetWakeTimeProbe { status, reason: _ } => {
                    break probe_result(status);
                }
                event::EventInfo::StationDisconnected { .. } => {
                    break Err(WifiError::NotConnected);
                }
                _ => {}
            }
        }
    }

    #[procmacros::doc_replace]
    /// Waits for the next TWT wakeup event on one of the given flows.
    ///
    /// The call completes when the station wakes up for a TWT service period on
    /// one of the given flows. The driver generates wakeup events only when
    /// [`Config::post_wakeup_event`] is `true`.
    ///
    /// For latency-sensitive applications, send outgoing packets when this event
    /// occurs, not on an independent timer. The Wi-Fi firmware buffers transmit
    /// packets until the next wake window. A packet queued just after a window
    /// closes waits for the next window.
    ///
    /// Each concurrent caller receives every wakeup event.
    ///
    /// Each pending call holds one event channel subscriber and needs queue
    /// capacity in the event channel. For concurrent calls, or other tasks that
    /// wait for events, increase the `ESP_RADIO_CONFIG_EVENT_CHANNEL_SUBSCRIBERS`
    /// and `ESP_RADIO_CONFIG_EVENT_CHANNEL_CAPACITY` configuration options.
    ///
    /// # Examples
    ///
    /// ```rust,no_run
    /// # {before_snippet}
    /// # use esp_radio::wifi::twt::FlowId;
    /// # let controller =
    /// #   esp_radio::wifi::WifiController::new(peripherals.WIFI, Default::default())?;
    /// loop {
    ///     match controller.wait_for_next_twt_wakeup(FlowId::Flow0).await {
    ///         Ok(wakeup) => {
    ///             println!(
    ///                 "woke up: type={:?}, flow={:?}",
    ///                 wakeup.twt_type, wakeup.flow_id
    ///             );
    ///             // ... do work during the service period ...
    ///         }
    ///         Err(e) => {
    ///             println!("TWT wait failed: {e:?}");
    ///             break;
    ///         }
    ///     }
    /// }
    /// # {after_snippet}
    /// ```
    ///
    /// # Panics
    ///
    /// Panics if `flows` is empty or if no event channel subscriber is available.
    ///
    /// # Errors
    ///
    /// - [`WaitError::FlowTornDown`] when none of the given flows is active, or when one of them is
    ///   torn down while the call waits.
    /// - [`WaitError::Disconnected`] when the station is not connected or disconnects while the
    ///   call waits.
    ///
    /// # Cancellation Safety
    ///
    /// This function is cancellation safe. Dropping the future loses no wakeup event for other
    /// callers.
    #[instability::unstable]
    pub async fn wait_for_next_twt_wakeup(
        &self,
        flows: impl Into<EnumSet<FlowId>>,
    ) -> Result<WakeupInfo, WaitError> {
        self.wait_for_next_twt_wakeup_internal(flows.into()).await
    }
    async fn wait_for_next_twt_wakeup_internal(
        &self,
        flows: EnumSet<FlowId>,
    ) -> Result<WakeupInfo, WaitError> {
        assert!(!flows.is_empty(), "no TWT flow to wait for");

        event::enable_wifi_events(
            WifiEvent::TargetWakeTimeWakeup
                | WifiEvent::IndividualTargetWakeTimeTeardown
                | WifiEvent::StationDisconnected,
        );

        let mut subscriber = EVENT_CHANNEL
            .subscriber()
            .expect("Unable to subscribe to events - consider increasing ESP_RADIO_CONFIG_EVENT_CHANNEL_SUBSCRIBERS (esp-radio config option `event_channel_subscribers`)");

        if !self.is_connected() {
            return Err(WaitError::Disconnected);
        }

        if let Ok(active) = self.itwt_flow_id_status()
            && active.intersection(flows).is_empty()
        {
            return Err(WaitError::FlowTornDown {
                flow_id: flows.iter().next().unwrap(),
                status: ITwtTeardownStatus::Success,
            });
        }

        loop {
            let event = subscriber.next_message_pure().await;
            match event {
                event::EventInfo::TargetWakeTimeWakeup { twt_type, flow_id }
                    if flows.contains(flow_id) =>
                {
                    break Ok(WakeupInfo { twt_type, flow_id });
                }
                event::EventInfo::IndividualTargetWakeTimeTeardown {
                    flows: torn_down,
                    status,
                } if !torn_down.is_disjoint(flows) => {
                    break Err(WaitError::FlowTornDown {
                        // Not empty, checked by the guard above.
                        flow_id: (torn_down & flows).iter().next().unwrap(),
                        status,
                    });
                }
                event::EventInfo::StationDisconnected { .. } => {
                    break Err(WaitError::Disconnected);
                }
                _ => {}
            }
        }
    }

    #[procmacros::doc_replace]
    /// Returns the set of active iTWT flow IDs.
    ///
    /// # Examples
    ///
    /// ```rust,no_run
    /// # {before_snippet}
    /// # let controller =
    /// #   esp_radio::wifi::WifiController::new(peripherals.WIFI, Default::default())?;
    /// let active = controller.itwt_flow_id_status()?;
    /// println!("active flows: {:?}", active);
    /// # {after_snippet}
    /// ```
    #[instability::unstable]
    pub fn itwt_flow_id_status(&self) -> Result<EnumSet<FlowId>, WifiError> {
        let mut bitmap: i32 = 0;
        esp_wifi_result!(unsafe {
            crate::sys::include::esp_wifi_sta_itwt_get_flow_id_status(&mut bitmap)
        })?;
        Ok(EnumSet::from_repr(bitmap as u8))
    }

    /// Sets the target wake time offset for later iTWT setup requests.
    ///
    /// The offset is relative to the target beacon transmission time (TBTT). It
    /// applies to the target wake time field of each later setup request, not to
    /// active agreements. The valid range is 0–102400 µs.
    ///
    /// # Errors
    ///
    /// [`WifiError::InvalidArguments`] when `offset_us` is out of range.
    #[instability::unstable]
    pub fn itwt_set_target_wake_time_offset(&self, offset_us: u32) -> Result<(), WifiError> {
        esp_wifi_result!(unsafe {
            crate::sys::include::esp_wifi_sta_itwt_set_target_wake_time_offset(offset_us as i32)
        })
    }

    #[procmacros::doc_replace]
    /// Applies the general TWT configuration.
    ///
    /// # Examples
    ///
    /// ```rust,no_run
    /// # {before_snippet}
    /// # use esp_radio::wifi::twt::Config;
    /// # let controller =
    /// #   esp_radio::wifi::WifiController::new(peripherals.WIFI, Default::default())?;
    /// controller.twt_config(&Config::default().with_post_wakeup_event(true))?;
    /// # {after_snippet}
    /// ```
    #[instability::unstable]
    pub fn twt_config(&self, config: &Config) -> Result<(), WifiError> {
        let mut raw = config.to_raw();
        esp_wifi_result!(unsafe { crate::sys::include::esp_wifi_sta_twt_config(&mut raw) })
    }
}
