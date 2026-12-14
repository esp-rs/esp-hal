#![cfg_attr(docsrs, procmacros::doc_replace)]
//! # Event Task Matrix (ETM)
//!
//! ## Overview
//!
//! Normally, if a peripheral X needs to notify peripheral Y of a particular
//! event, this could only be done via a CPU interrupt from peripheral X, where
//! the CPU notifies peripheral Y on behalf of peripheral X. However, in
//! time-critical applications, the latency introduced by CPU interrupts is
//! non-negligible.
//!
//! With the help of the Event Task Matrix (ETM) module, some peripherals can
//! directly notify other peripherals of events through pre-set connections
//! without the intervention of CPU interrupts. This allows precise and low
//! latency synchronization between peripherals, and lessens the CPU’s workload
//! as the CPU no longer needs to handle these events.
//!
//! The ETM module has multiple programmable channels, they are used to connect
//! a particular Event to a particular Task. When an event is activated, the ETM
//! channel will trigger the corresponding task automatically.
//!
//! For more information, please refer to the
#![doc = concat!("[ESP-IDF documentation](https://docs.espressif.com/projects/esp-idf/en/latest/", chip!(), "/api-reference/peripherals/etm.html)")]
#![doc = concat!(
    "\n\nThe chip has ",
    property!("etm.channel_count", str),
    " channels. Each channel is a peripheral singleton (`ETM_CH0`, `ETM_CH1`, and so on).",
)]
//! ## Configuration
//!
//! The variants of [`Event`] and [`Task`] have the names of the events and tasks
//! in the ETM chapter of the
#![doc = concat!(crate::trm_markdown_link!("evntaskmatrix"), ".")]
//! The channel only connects the event to the task. Some peripherals must also
//! enable ETM in their own registers. Their TRM chapters describe how.
//!
//! ## Examples
//!
//! ### Control LED by the button via ETM
//! ```rust, no_run
//! # {before_snippet}
//! # use esp_hal::gpio::etm::{Channels, InputConfig, OutputConfig};
//! # use esp_hal::etm::Channel;
//! # use esp_hal::gpio::Pull;
//! # use esp_hal::gpio::Level;
//!
//! let led = peripherals.GPIO1;
//! let button = peripherals.GPIO9;
//!
//! // setup ETM
//! let gpio_ext = Channels::new(peripherals.GPIO_SD);
//! let led_task = gpio_ext.channel0_task.toggle(
//!     led,
//!     OutputConfig {
//!         open_drain: false,
//!         pull: Pull::None,
//!         initial_state: Level::Low,
//!     },
//! );
//! let button_event = gpio_ext
//!     .channel0_event
//!     .falling_edge(button, InputConfig { pull: Pull::Down });
//!
//! let channel0 = Channel::new(peripherals.ETM_CH0);
//!
//! // make sure the configured channel doesn't get dropped - dropping it will
//! // disable the channel
//! let _configured_channel = channel0.setup(&button_event, &led_task);
//!
//! // the LED is controlled by the button without involving the CPU
//! loop {}
//! # }
//! ```
//!
//! ### Connect any Event to any Task
//!
//! Toggle an LED each time the system timer alarm fires.
//! ```rust, no_run
//! # {before_snippet}
//! use esp_hal::{
//!     etm::{Channel, Event, Task},
//!     gpio::etm::{Channels, OutputConfig},
//!     timer::{PeriodicTimer, systimer::SystemTimer},
//! };
//!
//! // Connect the LED to GPIO task channel 0.
//! let gpio_ext = Channels::new(peripherals.GPIO_SD);
//! let _led_task = gpio_ext
//!     .channel0_task
//!     .toggle(peripherals.GPIO1, OutputConfig::default());
//!
//! let mut channel = Channel::new(peripherals.ETM_CH0);
//! channel.set_event(Event::SYSTIMER_EVT_CNT_CMP0);
//! // SAFETY: Toggling GPIO1 does not affect other drivers.
//! unsafe { channel.set_task(Task::GPIO_TASK_CH0_TOGGLE) };
//! channel.enable();
//!
//! // `SystemTimer::new` enables the ETM events of the system timer.
//! let syst = SystemTimer::new(peripherals.SYSTIMER);
//! let mut timer = PeriodicTimer::new(syst.alarm0);
//! timer.start(Duration::from_secs(1))?;
//! # {after_snippet}
//! ```

use core::marker::PhantomData;

use crate::{
    peripherals::ETM,
    system::{GenericPeripheralGuard, Peripheral},
};

for_each_etm_event! {
    (all $(($name:ident, $id:literal)),*) => {
        /// An event that can trigger an ETM channel.
        #[allow(
            missing_docs,
            non_camel_case_types,
            clippy::upper_case_acronyms,
            reason = "The variants have the names of the TRM."
        )]
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        #[cfg_attr(feature = "defmt", derive(defmt::Format))]
        pub enum Event {
            $($name = $id,)*
        }
    };
}

for_each_etm_task! {
    (all $(($name:ident, $id:literal)),*) => {
        /// A task that an ETM channel can trigger.
        #[allow(
            missing_docs,
            non_camel_case_types,
            clippy::upper_case_acronyms,
            reason = "The variants have the names of the TRM."
        )]
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        #[cfg_attr(feature = "defmt", derive(defmt::Format))]
        pub enum Task {
            $($name = $id,)*
        }
    };
}

/// A peripheral singleton compatible with the ETM channel driver.
// Public constructor bound; implementations are sealed.
#[doc(hidden)]
pub trait Instance: crate::private::Sealed {
    /// Returns the hardware channel index.
    fn number(&self) -> u8;
}

impl Instance for AnyEtmChannel<'_> {
    fn number(&self) -> u8 {
        any::delegate!(self, channel => { channel.number() })
    }
}

for_each_etm_channel! {
    (channels $(($num:literal, $peri:ident, $variant:ident)),*) => {
        crate::any_peripheral! {
            /// Any ETM channel.
            pub peripheral AnyEtmChannel<'d> {
                $(
                    $variant(crate::peripherals::$peri<'d>),
                )*
            }
        }
    };

    ($num:literal, $peri:ident, $variant:ident) => {
        impl Instance for crate::peripherals::$peri<'_> {
            fn number(&self) -> u8 {
                $num
            }
        }
    };
}

/// An ETM channel.
///
/// The channel triggers one task when one event occurs. Dropping the channel
/// disables it.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Channel<'d> {
    number: u8,
    _peripheral: PhantomData<AnyEtmChannel<'d>>,
    _guard: GenericPeripheralGuard<{ Peripheral::Etm as u8 }>,
}

impl<'d> Channel<'d> {
    /// Creates a new disabled channel that has no event and no task.
    pub fn new(channel: impl Instance + 'd) -> Self {
        let mut this = Self {
            number: channel.number(),
            _peripheral: PhantomData,
            _guard: GenericPeripheralGuard::new(),
        };
        this.disable();
        this.set_event_id(0);
        // SAFETY: Task 0 is no task.
        unsafe { this.set_task_id(0) };
        this
    }

    /// Selects the event that triggers the channel.
    pub fn set_event(&mut self, event: Event) {
        self.set_event_id(event as u8);
    }

    /// Selects the task that the channel triggers.
    ///
    /// # Safety
    ///
    /// Triggering the task must not cause undefined behavior while the channel
    /// is enabled with this task, which lasts until the task is replaced, the
    /// channel is disabled, or the channel is dropped. For example, a GDMA
    /// start task can start a transfer into memory that a DMA driver no longer
    /// owns.
    pub unsafe fn set_task(&mut self, task: Task) {
        unsafe { self.set_task_id(task as u8) };
    }

    fn set_event_id(&mut self, id: u8) {
        ETM::regs()
            .ch(self.index())
            .evt_id()
            .write(|w| unsafe { w.evt_id().bits(id) });
    }

    /// # Safety
    ///
    /// Same as [`Self::set_task`].
    unsafe fn set_task_id(&mut self, id: u8) {
        ETM::regs()
            .ch(self.index())
            .task_id()
            .write(|w| unsafe { w.task_id().bits(id) });
    }

    /// Enables the channel.
    pub fn enable(&mut self) {
        let etm = ETM::regs();
        let channel = self.number;
        if channel < 32 {
            etm.ch_ena_ad0_set().write(|w| w.ch_set(channel).set_bit());
        } else {
            etm.ch_ena_ad1_set()
                .write(|w| w.ch_set(channel - 32).set_bit());
        }
    }

    /// Disables the channel.
    pub fn disable(&mut self) {
        let etm = ETM::regs();
        let channel = self.number;
        if channel < 32 {
            etm.ch_ena_ad0_clr().write(|w| w.ch_clr(channel).set_bit());
        } else {
            etm.ch_ena_ad1_clr()
                .write(|w| w.ch_clr(channel - 32).set_bit());
        }
    }

    /// Returns whether the channel is enabled.
    pub fn is_enabled(&self) -> bool {
        let etm = ETM::regs();
        let channel = self.number;
        if channel < 32 {
            etm.ch_ena_ad0().read().ch_ena(channel).bit_is_set()
        } else {
            etm.ch_ena_ad1().read().ch_ena(channel - 32).bit_is_set()
        }
    }

    /// Connects the event to the task and enables the channel.
    ///
    /// Returns an [`EtmConfiguredChannel`] that keeps the channel enabled until
    /// it is dropped. The event and the task stay borrowed until then.
    pub fn setup<E, T>(mut self, event: &'d E, task: &'d T) -> EtmConfiguredChannel<'d>
    where
        E: EtmEvent,
        T: EtmTask,
    {
        self.set_event_id(event.id());
        // SAFETY: `EtmTask` only provides tasks that cannot cause undefined behavior.
        unsafe { self.set_task_id(task.id()) };
        self.enable();

        EtmConfiguredChannel { _channel: self }
    }

    fn index(&self) -> usize {
        self.number as usize
    }
}

impl Drop for Channel<'_> {
    fn drop(&mut self) {
        debug!("Drop ETM channel {}", self.number);
        self.disable();
    }
}

/// A readily configured channel.
///
/// The channel is enabled and event and task are configured.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct EtmConfiguredChannel<'d> {
    _channel: Channel<'d>,
}

#[doc(hidden)]
pub trait EtmEvent: crate::private::Sealed {
    fn id(&self) -> u8;
}

/// Implementors only provide tasks that cannot cause undefined behavior.
#[doc(hidden)]
pub trait EtmTask: crate::private::Sealed {
    fn id(&self) -> u8;
}
