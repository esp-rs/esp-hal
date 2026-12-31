//! # Secure Digital / MultiMedia Card host (SDMMC / SDIO)
//!
//! ## Overview
//!
//! Driver for the SDMMC/SDIO host controller (`SDHOST`). The controller exposes
//! up to two card slots that share a single transfer engine. Each slot is a
//! peripheral singleton (`SDMMC_SLOT0`, `SDMMC_SLOT1`).
//!
//! Blocking engine operations return [`BlockingError`]; [`BlockingError::Busy`]
//! if another slot or an async transfer holds the engine. Async ops await the
//! engine mutex instead. Bus width and card clock are cached and applied on
//! engine acquire (lock order: engine, then settings).
//!
//! ## Configuration
//!
//! [`SdHostController::new`] takes a [`Config`] for the shared module clock.
//! [`SdHostController::slot`] takes a slot singleton and a [`SlotConfig`].
//! `with_clk`, `with_cmd` and `with_data*` connect the slot pins. Card-detect
//! and write-protect pins are optional.
//!
//! ## Usage
//!
//! Blocking commands and block transfers are available on [`Slot`] in
//! [`Blocking`] mode. [`Slot::into_async`] enables interrupt-driven operation
//! and implements [`sdio::MmcBus`] for the `sdio` crate stack.
//!
//! ## Implementation State
//!
//! SDIO device (I/O) mode is supported via [`sdio::MmcBus`], and the UHS-I
//! 1.8 V voltage switch (CMD11) with the SDR50 signalling mode is implemented
//! for the ESP32-P4 -- currently the only supported chip with the 1.8 V switch
//! and the 200 MHz SDIO PLL. SPI mode is not implemented.

use core::{
    cell::UnsafeCell,
    future::poll_fn,
    marker::PhantomData,
    mem::DropGuard,
    pin::Pin,
    sync::atomic::Ordering,
    task::{Context, Poll},
};

use embassy_sync::{mutex::MutexGuard, waitqueue::WakerRegistration};
use esp_sync::{NonReentrantMutex, RawMutex};
use portable_atomic::AtomicBool;
use procmacros::{BuilderLite, handler};
use sdio::{self as _, MmcError};

#[cfg(sdmmc_has_gpio_matrix)]
use crate::gpio::{OutputSignal, PinGuard, Pull};
use crate::{
    Async,
    Blocking,
    DriverMode,
    asynch::{AtomicWaker, wait_until},
    clock::CpuFrequencyLock,
    dma::{
        DmaBufError,
        aligned::{DmaAlignedMut, DmaAlignedRef, InternalMemory},
    },
    gpio::{
        InputSignal,
        OutputConfig,
        interconnect::{self, PeripheralInput, PeripheralOutput},
    },
    peripherals::{Interrupt, SDHOST},
    system::{Peripheral, PeripheralGuard},
    time::{Duration, Instant},
};

#[cfg_attr(esp32, path = "esp32.rs")]
#[cfg_attr(esp32s3, path = "esp32s3.rs")]
#[cfg_attr(esp32p4, path = "esp32p4.rs")]
#[cfg_attr(esp32s31, path = "esp32s31.rs")]
mod chip_specific;

#[cfg(sdmmc_uhs)]
mod uhs;

/// Enables or removes power from the SD IO rail on the ESP32-P4 (`LDO_VO4` ->
/// `VDDPST_5`/SD_VREF). See `set_io_power`.
#[cfg(esp32p4)]
pub use chip_specific::set_io_power;
#[cfg(sdmmc_uhs)]
use uhs::{UHS_1V8_ACTIVE, cmd11_voltage_switch, set_uhs_volt};

#[cfg(any(soc_internal_memory_cached, dma_can_access_psram))]
mod bounce;

/// Card clock source feeding the controller's divider.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ClockSource {
    /// 160 MHz PLL.
    #[cfg(not(esp32s31))]
    Pll160m,
    /// 200 MHz SDIO PLL (ESP32-P4). Required to reach SDR50 (100 MHz); the
    /// default PLL tops out below it.
    #[cfg(esp32p4)]
    SdioPll,
    /// Configured MPLL clock.
    #[cfg(esp32s31)]
    Mpll,
    /// Crystal oscillator.
    #[cfg(not(esp32p4))]
    Xtal,
}

/// Clocks input sampling phase used for high-speed tuning.
#[cfg(sdmmc_delay_phase_num_is_set)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DelayPhase {
    /// 0°.
    #[default]
    _0,
    /// 90°.
    _1,
    /// 180°.
    _2,
    /// 270°.
    _3,
}

/// Card data bus width.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BusWidth {
    /// 1-bit bus (DAT0 only).
    #[default]
    Bit1,
    /// 4-bit bus (DAT0–DAT3).
    Bit4,
    /// 8-bit bus (DAT0–DAT7, Card slot 0 only).
    Bit8,
}

/// Controller-wide (engine) configuration.
///
/// These settings select the module clock: its source, which the whole
/// controller shares, and the *smallest* divider the driver uses, which sets
/// the fastest card clock any slot can be programmed to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, BuilderLite)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub struct Config {
    /// The clock source for the module clock.
    clock_source: ClockSource,

    /// The smallest module-clock divider (valid range `2..=16`).
    ///
    /// A slot that asks for a lower frequency divides further: in the module
    /// clock's first stage where the driver can reprogram it per slot
    /// (ESP32-P4), in the controller's card divider otherwise.
    module_div: u8,
}

impl Default for Config {
    fn default() -> Self {
        Self::const_default()
    }
}

impl Config {
    pub(crate) const fn const_default() -> Self {
        cfg_select! {
            esp32s31 => Self {
                clock_source: ClockSource::Mpll,
                module_div: 8,
            },
            _ => Self {
                clock_source: ClockSource::Pll160m,
                module_div: 2,
            },
        }
    }

    /// Validates field ranges.
    fn validate(&self) -> Result<(), ConfigError> {
        if !(2..=16).contains(&self.module_div) {
            return Err(ConfigError::InvalidModuleDivider);
        }
        Ok(())
    }
}

/// Per-slot configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, BuilderLite)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub struct SlotConfig {
    /// Input sampling delay phase used for high-speed tuning.
    #[cfg(sdmmc_delay_phase_num_is_set)]
    input_delay_phase: DelayPhase,

    /// Write-protect signal polarity (active-high or active-low).
    wp_active_high: bool,

    /// Advertise and perform the UHS-I 1.8 V signalling switch on card slot 0.
    ///
    /// When set, the slot reports 1.8 V support to the SD stack, and a
    /// `VOLTAGE_SWITCH` (CMD11) moves the SD I/O rail to 1.8 V. Only
    /// meaningful when the board feeds the SD I/O rail from a switchable
    /// regulator and the controller uses [`ClockSource::SdioPll`]; with the
    /// default 160 MHz PLL the driver reports the normal 40 MHz ceiling and
    /// never selects a UHS mode.
    ///
    /// Only slot 0 is supported. The rail is shared by the controller, so do
    /// not enable this while another slot uses 3.3 V signalling on the same
    /// IO rail.
    ///
    /// If initialization fails after CMD11, the driver keeps the rail at
    /// 1.8 V and a retry keeps it there; returning it to 3.3 V requires a card
    /// power cycle (VDD and the IO rail).
    ///
    /// Warm-reset and card-swap caveats: if the MCU resets while the card
    /// stays powered, the driver restarts at 3.3 V and relies on the card
    /// accepting identification at 3.3 V until CMD6 selects a UHS mode again;
    /// cards that do not must be power-cycled externally. Inserting a 3.3 V
    /// card while the rail is still at 1.8 V also needs a card-detect or
    /// power-cycle path, because the driver cannot infer that event.
    #[cfg(sdmmc_uhs)]
    uhs_1v8: bool,
}

/// Length of the response a command expects.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ResponseLen {
    /// No response.
    None,
    /// Short 48-bit response (`resp[0]`).
    Short,
    /// Long 136-bit response (`resp[0..4]`).
    Long,
}

/// Per-command engine flags.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CommandFlags {
    /// Waits for the data line to be free before issuing.
    pub wait_complete: bool,
    /// Stop/abort command (CMD12, CMD52 abort).
    pub stop_abort: bool,
    /// Polls DAT0 until the card releases busy (R1b).
    pub busy: bool,
}

/// Error returned by host operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[expect(clippy::enum_variant_names)]
pub enum Error {
    /// A hardware operation did not complete in time.
    Timeout,
    /// Response CRC check failed.
    ResponseCrc,
    /// Data CRC or end-bit error.
    DataCrc,
    /// Card did not respond to the command.
    ResponseTimeout,
    /// Data transfer timed out.
    DataTimeout,
    /// FIFO under- or overrun during a transfer.
    FifoOverrun,
    /// Data start-bit error.
    StartBitError,
    /// Command could not be loaded (hardware locked).
    HardwareLocked,
    /// Controller flagged a response error.
    ResponseError,
    /// IDMAC transfer error.
    DmaError,
    /// No card present in the slot.
    NoCard,
    /// Buffer lies in a region the IDMAC cannot reach.
    BufferNotDmaCapable,
    /// Operation not supported.
    Unsupported,
}

impl core::error::Error for Error {}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Timeout => write!(f, "A hardware operation did not complete in time"),
            Error::ResponseCrc => write!(f, "Response CRC check failed"),
            Error::DataCrc => write!(f, "Data CRC or end-bit error"),
            Error::ResponseTimeout => write!(f, "Card did not respond to the command"),
            Error::DataTimeout => write!(f, "Data transfer timed out"),
            Error::FifoOverrun => write!(f, "FIFO under- or overrun during a transfer"),
            Error::StartBitError => write!(f, "Data start-bit error"),
            Error::HardwareLocked => write!(f, "Command could not be loaded (hardware locked)"),
            Error::ResponseError => write!(f, "Controller flagged a response error"),
            Error::DmaError => write!(f, "IDMAC transfer error"),
            Error::NoCard => write!(f, "No card present in the slot"),
            Error::BufferNotDmaCapable => {
                write!(f, "Buffer lies in a region the IDMAC cannot reach")
            }
            Error::Unsupported => write!(f, "Operation not supported"),
        }
    }
}

/// Error returned when applying a [`Config`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ConfigError {
    /// Module-clock divider is outside `2..=16`.
    InvalidModuleDivider,
    /// The clock or command pin was not connected.
    MissingClkOrCmd,
    /// Data line 0 was not connected.
    NoData0,
}

impl core::error::Error for ConfigError {}

impl core::fmt::Display for ConfigError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            ConfigError::InvalidModuleDivider => {
                write!(f, "Module-clock divider is outside 2..=16")
            }
            ConfigError::MissingClkOrCmd => write!(f, "The clock or command pin was not connected"),
            ConfigError::NoData0 => write!(f, "Data line 0 was not connected"),
        }
    }
}

/// Error from blocking engine operations ([`BlockingError::Busy`] is mutex contention, not CIU
/// HLE).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum BlockingError {
    /// The shared engine is held by another slot or an async transfer.
    Busy,
    /// The operation failed after the engine was acquired.
    Op(Error),
}

impl core::error::Error for BlockingError {}

impl core::fmt::Display for BlockingError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            BlockingError::Busy => write!(f, "The shared SDMMC engine is busy"),
            BlockingError::Op(e) => write!(f, "{e}"),
        }
    }
}

impl From<Error> for BlockingError {
    fn from(error: Error) -> Self {
        BlockingError::Op(error)
    }
}

impl From<BlockingError> for MmcError {
    fn from(error: BlockingError) -> Self {
        match error {
            BlockingError::Busy => MmcError::Other,
            BlockingError::Op(e) => e.into(),
        }
    }
}

impl From<Error> for MmcError {
    fn from(error: Error) -> Self {
        warn!("{:?}", error);
        match error {
            Error::ResponseTimeout | Error::DataTimeout | Error::Timeout | Error::NoCard => {
                MmcError::Timeout
            }
            Error::ResponseCrc | Error::DataCrc | Error::StartBitError => MmcError::Crc,
            Error::FifoOverrun
            | Error::DmaError
            | Error::ResponseError
            | Error::BufferNotDmaCapable => MmcError::Io,
            Error::HardwareLocked => MmcError::Other,
            Error::Unsupported => MmcError::Unsupported,
        }
    }
}

impl From<DmaBufError> for MmcError {
    fn from(error: DmaBufError) -> Self {
        warn!("{:?}", error);
        match error {
            DmaBufError::InvalidAlignment(_) => MmcError::Other,
            _ => MmcError::Io,
        }
    }
}

/// Spin-poll bound for self-clearing hardware bits.
const POLL_LIMIT: u32 = 1_000_000;

/// Upper bound for the card to release DAT0 after an R1b command in async mode.
///
/// Generous because `CMD38` (erase) is R1b and may keep the card busy for seconds.
const BUSY_TIMEOUT: Duration = Duration::from_secs(5);

/// Interval between DAT0 busy checks in async mode.
const BUSY_POLL_INTERVAL: Duration = Duration::from_micros(100);

// `rintsts` event bits (see `sdmmc_ll.h` `SDMMC_LL_EVENT_*`).
const EVT_RESP_ERR: u32 = 1 << 1;
const EVT_CMD_DONE: u32 = 1 << 2;
const EVT_DATA_OVER: u32 = 1 << 3;
const EVT_RCRC: u32 = 1 << 6;
const EVT_DCRC: u32 = 1 << 7;
const EVT_RTO: u32 = 1 << 8;
const EVT_DTO: u32 = 1 << 9;
const EVT_HTO: u32 = 1 << 10;
const EVT_FRUN: u32 = 1 << 11;
const EVT_HLE: u32 = 1 << 12;
const EVT_SBE: u32 = 1 << 13;
const EVT_ACD: u32 = 1 << 14;
const EVT_EBE: u32 = 1 << 15;

// `ctrl` IDMAC-enable bits not modeled by the PAC (raw writes only).
const CTRL_DMA_ENABLE: u32 = 1 << 5;
const CTRL_USE_INTERNAL_DMA: u32 = 1 << 25;

/// IDMAC descriptor count in the driver-owned ring.
const RING_LEN: usize = 4;
/// Maximum bytes per descriptor (`SDMMC_DMA_MAX_BUF_LEN`).
const DMA_MAX_BUF_LEN: usize = 4096;

// `Desc.flags` bits (see `sdmmc_desc_t`).
const DESC_LAST: u32 = 1 << 2;
const DESC_FIRST: u32 = 1 << 3;
const DESC_CHAINED: u32 = 1 << 4;
const DESC_OWN: u32 = 1 << 31;

/// One 16-byte IDMAC linked-list descriptor.
#[repr(C, align(4))]
#[derive(Clone, Copy)]
struct Desc {
    flags: u32,
    sizes: u32,
    buf1: u32,
    next: u32,
}

impl Desc {
    const ZERO: Self = Desc {
        flags: 0,
        sizes: 0,
        buf1: 0,
        next: 0,
    };
}

/// One contiguous DMA segment: `(buffer address, remaining bytes)`.
type Seg = (u32, usize);

/// Tracks progress while filling the descriptor ring.
///
/// A transfer is described as up to three back-to-back segments so that a
/// cache-unaligned caller buffer can still be DMA'd: the aligned middle is
/// transferred in place, while the unaligned head and tail are bounced
/// through an aligned scratch buffer. A fully aligned buffer uses a single
/// segment ([`Transfer::single`]) and the other two are left empty.
#[derive(Clone, Copy)]
struct Transfer {
    segs: [Seg; 3],
    /// Index of the segment currently being linked into descriptors.
    seg: usize,
    next_desc: usize,
}

impl Transfer {
    /// A single, already-DMA-capable contiguous segment.
    fn single(ptr: u32, len: usize) -> Self {
        Transfer {
            segs: [(ptr, len), (0, 0), (0, 0)],
            seg: 0,
            next_desc: 0,
        }
    }

    /// Head / middle / tail segments; any zero-length entry is skipped while
    /// filling descriptors.
    #[cfg(any(soc_internal_memory_cached, dma_can_access_psram))]
    fn split(head: Seg, middle: Seg, tail: Seg) -> Self {
        Transfer {
            segs: [head, middle, tail],
            seg: 0,
            next_desc: 0,
        }
    }

    /// Bytes not yet linked into a descriptor. Before any descriptor is
    /// filled this equals the total transfer length.
    fn remaining(&self) -> usize {
        self.segs.iter().map(|(_, len)| *len).sum()
    }
}

/// Driver-owned descriptor ring in internal DMA-capable RAM.
struct DescRing(UnsafeCell<InternalMemory<[Desc; RING_LEN]>>);
// Access only while `ENGINE` is held.
unsafe impl Sync for DescRing {}

static DESC_RING: DescRing = DescRing(UnsafeCell::new(InternalMemory::new([Desc::ZERO; RING_LEN])));

fn ring() -> DmaAlignedMut<'static, [Desc; RING_LEN]> {
    unsafe { DESC_RING.0.as_mut_unchecked() }.get_mut()
}

/// Exclusive engine session: bounce scratch and last HW-programmed slot.
struct EngineSession {
    #[cfg(any(soc_internal_memory_cached, dma_can_access_psram))]
    bounce: bounce::Bounce,
    active_slot: Option<SlotId>,
}

impl EngineSession {
    const INIT: Self = EngineSession {
        #[cfg(any(soc_internal_memory_cached, dma_can_access_psram))]
        bounce: bounce::Bounce::INIT,
        active_slot: None,
    };

    fn select_and_apply(&mut self, slot: SlotId) -> Result<(), Error> {
        let wait = SETTINGS.with(|s| {
            let idx = slot.index() as usize;
            let cached = &mut s.slots[idx];
            if self.active_slot == Some(slot) && !cached.dirty {
                return Ok(false);
            }
            self.program_slot_hw(slot, cached, s.module)?;
            cached.dirty = false;
            self.active_slot = Some(slot);
            Ok(true)
        })?;

        if wait {
            crate::rom::ets_delay_us(10);
        }
        Ok(())
    }

    /// Returns whether a deferred 1.8 V rail move is still owed for `slot`.
    #[cfg(sdmmc_uhs)]
    fn pending_rail_move(&self, slot: SlotId) -> bool {
        SETTINGS.with(|s| s.slots[slot.index() as usize].uhs_pending)
            && !UHS_1V8_ACTIVE.load(Ordering::Relaxed)
    }

    /// Clears the deferred move once it has been handled (or is unnecessary).
    #[cfg(sdmmc_uhs)]
    fn clear_pending_rail_move(&self, slot: SlotId) {
        SETTINGS.with(|s| s.slots[slot.index() as usize].uhs_pending = false);
    }

    /// Stops `slot`'s card clock and moves the shared SD IO rail to 1.8 V.
    ///
    /// The clock stays gated until `select_and_apply` re-programs it, so the
    /// rail changes while the card is not being clocked, as in
    /// `cmd11_voltage_switch`. The caller is responsible for the LDO settle
    /// delay: async paths yield, blocking paths use a ROM delay.
    #[cfg(sdmmc_uhs)]
    fn move_rail_to_1v8(&mut self, slot: SlotId) -> Result<(), Error> {
        self.disable_card_clock(slot)?;
        // Match the CMD11 sequence: let the card see the stopped clock before
        // the rail changes.
        crate::rom::ets_delay_us(100);
        chip_specific::set_io_voltage_1v8();
        // Inert on the P4, but keep the controller's per-slot bit in sync for
        // parity with CMD11 and for future `sdmmc_uhs` chips.
        set_uhs_volt(slot, true);
        Ok(())
    }

    /// Gates `slot`'s card clock off and commits the clock update.
    fn disable_card_clock(&mut self, id: SlotId) -> Result<(), Error> {
        let r = SDHOST::regs();
        r.clkena().modify(|rd, w| unsafe {
            w.cclk_enable()
                .bits(rd.cclk_enable().bits() & !(1 << id.index()))
        });
        self.apply_clock_update(id)
    }

    fn program_slot_hw(
        &mut self,
        slot: SlotId,
        cached: &SlotSettings,
        module: Config,
    ) -> Result<(), Error> {
        self.set_card_width(slot, cached.width);
        // Which stage divides the card clock, and by how much. Chips whose
        // first stage can be reprogrammed per slot prefer it and keep the
        // controller's card divider bypassed -- the arrangement the host->card
        // drive clock edge is calibrated for; the others keep the module clock
        // as configured and divide the rest out in the controller.
        // Re-apply the 3.3 V ceiling at programming time. `set_slot_bus` does
        // this when caching the request, but the rail can be powered off (or a
        // staged move discarded) between that call and the next engine
        // acquire, leaving a cached UHS frequency behind.
        #[cfg(sdmmc_uhs)]
        let hz = if cached.uhs && !UHS_1V8_ACTIVE.load(Ordering::Relaxed) {
            cached.hz.min(50_000_000)
        } else {
            cached.hz
        };
        #[cfg(not(sdmmc_uhs))]
        let hz = cached.hz;

        let (first_div, card_div) = cfg_select! {
            sdmmc_uhs => chip_specific::clock_dividers(module, hz),
            _ => (
                module.module_div,
                freq_to_card_div(module_hz(module.clock_source, module.module_div), hz),
            ),
        };
        self.set_card_clock(slot, first_div, card_div)?;
        #[cfg(sdmmc_delay_phase_num_is_set)]
        if hz > 25_000_000 {
            chip_specific::set_input_delay_phase(cached.input_delay_phase, hz);
        }
        Ok(())
    }

    fn set_card_width(&mut self, id: SlotId, width: BusWidth) {
        let slot = id.index();
        SDHOST::regs().ctype().modify(|rd, w| unsafe {
            let mut w4 = rd.card_width4().bits() & !(1 << slot);
            let mut w8 = rd.card_width8().bits() & !(1 << slot);
            match width {
                BusWidth::Bit8 => w8 |= 1 << slot,
                BusWidth::Bit4 => w4 |= 1 << slot,
                BusWidth::Bit1 => {}
            }
            w.card_width4().bits(w4);
            w.card_width8().bits(w8)
        });
    }

    /// Programs the slot's card clock.
    ///
    /// `first_div` is the module clock's first-stage divider, `card_div` the
    /// controller's card divider. Both are programmed with this slot's card
    /// clock gated off, so neither changes mid-cycle. The first stage feeds
    /// every slot, so reprogramming it for this slot's frequency also disturbs
    /// the other slot's idle clock; no transfer can be in flight here, because
    /// the engine guard is held.
    fn set_card_clock(&mut self, id: SlotId, first_div: u8, card_div: u8) -> Result<(), Error> {
        let slot = id.index();
        let r = SDHOST::regs();

        self.disable_card_clock(id)?;

        r.clksrc().modify(|rd, w| unsafe {
            let mut v = rd.clksrc().bits();
            match id {
                SlotId::_0 => v &= !0b11,
                SlotId::_1 => {
                    v &= !0b1100;
                    v |= 1 << 2;
                }
            }
            w.clksrc().bits(v)
        });
        r.clkdiv().modify(|_, w| unsafe {
            match id {
                SlotId::_0 => w.clk_divider0().bits(card_div),
                SlotId::_1 => w.clk_divider1().bits(card_div),
            }
        });

        #[cfg(sdmmc_uhs)]
        chip_specific::set_clock_div(first_div);
        #[cfg(not(sdmmc_uhs))]
        let _ = first_div;

        r.clkena().modify(|rd, w| unsafe {
            w.cclk_enable().bits(rd.cclk_enable().bits() | (1 << slot));
            w.lp_enable().bits(rd.lp_enable().bits() | (1 << slot))
        });
        self.apply_clock_update(id)
    }

    fn apply_clock_update(&mut self, id: SlotId) -> Result<(), Error> {
        let r = SDHOST::regs();
        r.cmdarg().write(|w| unsafe { w.bits(0) });
        r.cmd().write(|w| unsafe {
            w.update_clock_registers_only().set_bit();
            w.wait_prvdata_complete().set_bit();
            w.card_number().bits(id.index());
            w.start_cmd().set_bit()
        });
        wait_command_accepted()
    }

    fn send_init_sequence(&mut self, slot: SlotId) -> Result<(), Error> {
        let r = SDHOST::regs();
        r.rintsts().write(|w| unsafe { w.bits(EVT_CMD_DONE) });
        r.cmdarg().write(|w| unsafe { w.bits(0) });
        r.cmd().write(|w| unsafe {
            w.send_initialization().set_bit();
            w.wait_prvdata_complete().set_bit();
            w.card_number().bits(slot.index());
            w.start_cmd().set_bit()
        });
        wait_command_accepted()?;

        let result = poll_until(|| r.rintsts().read().bits() & EVT_CMD_DONE != 0);
        if result.is_ok() {
            r.rintsts().write(|w| unsafe { w.bits(EVT_CMD_DONE) });
        }
        result
    }

    fn send_command_blocking(
        &mut self,
        slot: SlotId,
        index: u8,
        arg: u32,
        resp_len: ResponseLen,
        check_crc: bool,
        flags: CommandFlags,
    ) -> Result<[u32; 4], Error> {
        let r = SDHOST::regs();
        let consume = EVT_CMD_DONE | EVT_RTO | EVT_RCRC | EVT_RESP_ERR | EVT_HLE;

        r.rintsts().write(|w| unsafe { w.bits(consume) });

        self.issue_command(slot, index, arg, resp_len, check_crc, flags)?;

        let done = EVT_CMD_DONE | EVT_RTO | EVT_RCRC | EVT_RESP_ERR;
        let mut sts = 0;
        poll_until(|| {
            sts = r.rintsts().read().bits();
            sts & done != 0
        })?;
        map_rintsts(sts)?;

        let resp = read_response(resp_len);
        r.rintsts().write(|w| unsafe { w.bits(consume) });

        if flags.busy {
            wait_busy_cleared()?;
        }
        Ok(resp)
    }

    #[allow(clippy::too_many_arguments)]
    fn transfer_blocking(
        &mut self,
        slot: SlotId,
        index: u8,
        arg: u32,
        write: bool,
        mut t: Transfer,
        block_size: u16,
        block_count: u32,
    ) -> Result<[u32; 4], Error> {
        let r = SDHOST::regs();

        reset_transfer()?;
        let total_len = t.remaining();
        r.blksiz().write(|w| unsafe { w.bits(block_size as u32) });
        r.bytcnt().write(|w| unsafe { w.bits(total_len as u32) });

        let mut ring = ring();
        *ring.reborrow().into_inner() = [Desc::ZERO; RING_LEN];
        ring[0].flags |= DESC_FIRST;
        fill_descriptors(ring.reborrow(), &mut t, RING_LEN);
        enable_idmac(ring.as_ptr() as u32);
        r.pldmnd().write(|w| unsafe { w.bits(1) });

        let auto_stop = needs_auto_stop(index, block_count);
        self.issue_data_command(slot, index, arg, write, auto_stop)?;

        let result = run_data_phase(&mut t, ring, write, auto_stop);

        disable_idmac();
        r.rintsts().write(|w| unsafe { w.bits(0xFFFF_FFFF) });
        r.idsts().write(|w| unsafe { w.bits(0xFFFF_FFFF) });

        result?;
        Ok(read_response(ResponseLen::Short))
    }

    fn issue_command(
        &mut self,
        slot: SlotId,
        index: u8,
        arg: u32,
        resp_len: ResponseLen,
        check_crc: bool,
        flags: CommandFlags,
    ) -> Result<(), Error> {
        let r = SDHOST::regs();
        r.cmdarg().write(|w| unsafe { w.bits(arg) });
        r.cmd().write(|w| unsafe {
            w.index().bits(index);
            w.response_expect()
                .bit(!matches!(resp_len, ResponseLen::None));
            w.response_length()
                .bit(matches!(resp_len, ResponseLen::Long));
            w.check_response_crc().bit(check_crc);
            w.wait_prvdata_complete().bit(flags.wait_complete);
            w.stop_abort_cmd().bit(flags.stop_abort);
            w.use_hole().set_bit();
            w.card_number().bits(slot.index());
            // CMD11 (VOLTAGE_SWITCH) never reaches here: `Slot::send_command`
            // routes it through [`cmd11_voltage_switch`], which sets
            // `volt_switch` (bit 28) and writes the CMD register itself. A
            // plain CMD11 *without* bit 28 (what this path would send) does not
            // start the controller's voltage-switch handshake and leaves the
            // card holding DAT low forever, so it is deliberately not
            // supported.
            w.start_cmd().set_bit()
        });

        wait_command_accepted()
    }

    fn issue_data_command(
        &mut self,
        slot: SlotId,
        index: u8,
        arg: u32,
        write: bool,
        auto_stop: bool,
    ) -> Result<(), Error> {
        let r = SDHOST::regs();
        r.cmdarg().write(|w| unsafe { w.bits(arg) });
        r.cmd().write(|w| unsafe {
            w.index().bits(index);
            w.response_expect().set_bit();
            w.check_response_crc().set_bit();
            w.data_expected().set_bit();
            w.read_write().bit(write);
            w.send_auto_stop().bit(auto_stop);
            w.wait_prvdata_complete().set_bit();
            w.use_hole().set_bit();
            w.card_number().bits(slot.index());
            w.start_cmd().set_bit()
        });
        wait_command_accepted()
    }

    async fn send_command_async(
        &mut self,
        slot: SlotId,
        index: u8,
        arg: u32,
        resp_len: ResponseLen,
        check_crc: bool,
        flags: CommandFlags,
    ) -> Result<[u32; 4], Error> {
        let r = SDHOST::regs();
        let guard = DropGuard::new((), |()| abort_transfer());

        r.rintsts().write(|w| unsafe { w.bits(INTMASK_CMD) });
        arm_transfer(false, false, None);
        r.intmask()
            .write(|w| unsafe { w.bits(idle_intmask() | INTMASK_CMD) });

        self.issue_command(slot, index, arg, resp_len, check_crc, flags)?;
        wait_result().await?;
        let resp = read_response(resp_len);
        if flags.busy {
            wait_busy_poll().await?;
        }
        DropGuard::dismiss(guard);
        Ok(resp)
    }

    #[allow(clippy::too_many_arguments)]
    async fn transfer_async(
        &mut self,
        slot: SlotId,
        index: u8,
        arg: u32,
        write: bool,
        mut t: Transfer,
        block_size: u16,
        auto_stop: bool,
    ) -> Result<[u32; 4], Error> {
        let _cpu_frequency_lock = CpuFrequencyLock::new();
        let guard = DropGuard::new((), |()| abort_transfer());
        let r = SDHOST::regs();

        reset_transfer()?;
        let total_len = t.remaining();
        r.blksiz().write(|w| unsafe { w.bits(block_size as u32) });
        r.bytcnt().write(|w| unsafe { w.bits(total_len as u32) });

        let mut ring = ring();
        *ring.reborrow().into_inner() = [Desc::ZERO; RING_LEN];
        ring[0].flags |= DESC_FIRST;
        fill_descriptors(ring.reborrow(), &mut t, RING_LEN);
        enable_idmac(ring.as_ptr() as u32);
        r.pldmnd().write(|w| unsafe { w.bits(1) });

        arm_transfer(true, auto_stop, Some(t));
        r.idinten().write(|w| unsafe { w.bits(IDINTEN_ALL) });
        r.intmask()
            .write(|w| unsafe { w.bits(idle_intmask() | INTMASK_DATA) });

        self.issue_data_command(slot, index, arg, write, auto_stop)?;
        wait_result().await?;
        if write {
            wait_busy_async().await?;
        }
        disable_idmac();
        let resp = read_response(ResponseLen::Short);
        DropGuard::dismiss(guard);
        Ok(resp)
    }

    async fn read_async(
        &mut self,
        slot: SlotId,
        index: u8,
        arg: u32,
        buf: &mut [u8],
        block_size: u16,
        auto_stop: bool,
    ) -> Result<[u32; 4], MmcError> {
        #[cfg(any(soc_internal_memory_cached, dma_can_access_psram))]
        if let Some(split) = bounce::Bounce::split(buf) {
            let transfer = self
                .bounce
                .read_dma_setup(buf, split)
                .map_err(MmcError::from)?;

            let resp = self
                .transfer_async(slot, index, arg, false, transfer, block_size, auto_stop)
                .await?;

            self.bounce.read_finish(buf, split);
            return Ok(resp);
        }

        let mut dma = DmaAlignedMut::new(buf)?;
        let ptr = dma_ptr(dma.reborrow())?;
        let total = dma.len();
        let resp = self
            .transfer_async(
                slot,
                index,
                arg,
                false,
                Transfer::single(ptr, total),
                block_size,
                auto_stop,
            )
            .await?;
        #[cfg(any(soc_internal_memory_cached, dma_can_access_psram))]
        dma.invalidate();
        Ok(resp)
    }

    async fn write_async(
        &mut self,
        slot: SlotId,
        index: u8,
        arg: u32,
        buf: &[u8],
        block_size: u16,
        auto_stop: bool,
    ) -> Result<[u32; 4], MmcError> {
        #[cfg(any(soc_internal_memory_cached, dma_can_access_psram))]
        if let Some(split) = bounce::Bounce::split(buf) {
            let transfer = self
                .bounce
                .write_dma_setup(buf, split)
                .map_err(MmcError::from)?;

            return Ok(self
                .transfer_async(slot, index, arg, true, transfer, block_size, auto_stop)
                .await?);
        }

        let dma = DmaAlignedRef::new(buf)?;

        // Flush the caller's buffer before the IDMAC reads it, else stale
        // memory is written to the card. Reached only when `Bounce::split`
        // returned `None`, so `buf` is region-aligned in address and length.
        #[cfg(any(soc_internal_memory_cached, dma_can_access_psram))]
        dma.writeback();

        let total = dma.len();
        let ptr = dma_ptr_ref(dma)?;
        Ok(self
            .transfer_async(
                slot,
                index,
                arg,
                true,
                Transfer::single(ptr, total),
                block_size,
                auto_stop,
            )
            .await?)
    }
}

// `rintsts` card-detect change bit.
const EVT_CD: u32 = 1 << 0;
// `rintsts` SDIO card-interrupt bits (one per slot).
const EVT_IO_SLOT0: u32 = 1 << 16;
const EVT_IO_SLOT1: u32 = 1 << 17;

// `idsts` fatal DMA bits (fatal bus error / descriptor unavailable).
const IDSTS_FBE: u32 = 1 << 2;
const IDSTS_DU: u32 = 1 << 4;

/// Interrupt mask kept armed while idle (card-detect only).
const INTMASK_IDLE: u32 = EVT_CD;
/// Command-phase interrupt mask.
const INTMASK_CMD: u32 = EVT_CMD_DONE | EVT_RTO | EVT_RCRC | EVT_RESP_ERR | EVT_HLE;
/// Data-phase interrupt mask (command bits plus data events).
const INTMASK_DATA: u32 = INTMASK_CMD
    | EVT_DATA_OVER
    | EVT_DCRC
    | EVT_DTO
    | EVT_HTO
    | EVT_SBE
    | EVT_EBE
    | EVT_FRUN
    | EVT_ACD;

// `idinten` bits: TX/RX done, fatal/unavailable, normal/abnormal summaries.
const IDINTEN_ALL: u32 = (1 << 0) | (1 << 1) | (1 << 2) | (1 << 4) | (1 << 8) | (1 << 9);

/// ISR/task transfer handshake (distinct from CIU access via `EngineSession`).
struct TransferState {
    transfer: Option<Transfer>,
    result: Option<Result<(), Error>>,
    expect_data: bool,
    multiblock: bool,
    over_seen: bool,
    acd_seen: bool,
    wait_busy: bool,
    waker: WakerRegistration,
}

impl TransferState {
    const IDLE: Self = TransferState {
        transfer: None,
        result: None,
        expect_data: false,
        multiblock: false,
        over_seen: false,
        acd_seen: false,
        wait_busy: false,
        waker: WakerRegistration::new(),
    };
}

/// Persistent controller/slot settings consulted on slot selection.
struct Settings {
    module: Config,
    slots: [SlotSettings; SLOT_COUNT],
}

impl Settings {
    const INIT: Self = Settings {
        module: Config::const_default(),
        slots: [SlotSettings::INIT; SLOT_COUNT],
    };

    fn set_slot_bus(&mut self, slot: SlotId, width: BusWidth, hz: u32) -> Result<(), Error> {
        let idx = slot.index() as usize;
        // Non-UHS slots keep the classic 40 MHz ceiling. UHS-I slots may run up
        // to the module clock, because the card divider can be bypassed down
        // to 1:1.
        let cap = if self.slots[idx].uhs {
            module_hz(self.module.clock_source, self.module.module_div)
        } else {
            40_000_000
        };
        // UHS-I modes (SDR50 and up) are only legal at 1.8 V. `sdio` derives
        // the CMD6 mode from the *requested* frequency and `supports_frequency`
        // now honestly reports the bus capability, so a card that has not
        // completed the CMD11 switch (warm/legacy, or S18A refused) can arrive
        // here asking for 100 MHz at 3.3 V -- clamp to legal High Speed
        // instead of erroring. After CMD11 the full module clock is fair game.
        let mut hz = hz;
        let uhs_at_3v3 = cfg_select! {
            sdmmc_uhs => {
                self.slots[idx].uhs
                    && !self.slots[idx].uhs_pending
                    && hz > 50_000_000
                    && !UHS_1V8_ACTIVE.load(Ordering::Relaxed)
            }
            _ => false,
        };
        if uhs_at_3v3 {
            hz = 50_000_000;
        }
        // A frequency that does not need the rail clears a stale stage, so a
        // request lowered before the next engine acquire does not move the
        // rail anyway.
        #[cfg(sdmmc_uhs)]
        if hz <= 50_000_000 {
            self.slots[idx].uhs_pending = false;
        }
        if hz == 0 || hz > cap {
            return Err(Error::Unsupported);
        }
        self.slots[idx].hz = hz;
        self.slots[idx].width = width;
        self.slots[idx].dirty = true;
        Ok(())
    }
}

/// Drops any staged rail move, e.g. when the IO rail is powered off and the
/// card is no longer in 1.8 V mode.
#[cfg(sdmmc_uhs)]
pub(super) fn clear_pending_rail_moves() {
    SETTINGS.with(|s| {
        for slot in &mut s.slots {
            slot.uhs_pending = false;
        }
    });
}

/// Clears the controller's per-slot 1.8 V bits.
#[cfg(sdmmc_uhs)]
pub(super) fn clear_uhs_volt() {
    uhs::clear_uhs_volt_all();
}

/// Forces the next engine acquire to re-program every slot, e.g. after the
/// shared rail was powered off and its cached clock is no longer valid.
#[cfg(sdmmc_uhs)]
pub(super) fn invalidate_slots() {
    SETTINGS.with(|s| {
        for slot in &mut s.slots {
            slot.dirty = true;
        }
    });
}

#[derive(Clone, Copy)]
struct SlotSettings {
    hz: u32,
    width: BusWidth,
    dirty: bool,
    /// Whether this slot opted into UHS-I (raises the clock ceiling).
    uhs: bool,
    /// A UHS clock was requested while the card is already in 1.8 V signalling;
    /// the host rail move is deferred to the next engine acquire, where it runs
    /// under the engine guard (the rail is controller-wide, not per-slot).
    #[cfg(sdmmc_uhs)]
    uhs_pending: bool,
    #[cfg(sdmmc_delay_phase_num_is_set)]
    input_delay_phase: DelayPhase,
}

impl SlotSettings {
    const INIT: Self = SlotSettings {
        hz: 25_000_000,
        width: BusWidth::Bit1,
        dirty: true,
        uhs: false,
        #[cfg(sdmmc_uhs)]
        uhs_pending: false,
        #[cfg(sdmmc_delay_phase_num_is_set)]
        input_delay_phase: DelayPhase::_0,
    };
}

static ENGINE: embassy_sync::mutex::Mutex<RawMutex, EngineSession> =
    embassy_sync::mutex::Mutex::new(EngineSession::INIT);
static SETTINGS: NonReentrantMutex<Settings> = NonReentrantMutex::new(Settings::INIT);
static TRANSFER: NonReentrantMutex<TransferState> = NonReentrantMutex::new(TransferState::IDLE);

fn with_engine_try<R>(
    slot: SlotId,
    f: impl FnOnce(&mut EngineSession) -> Result<R, Error>,
) -> Result<R, BlockingError> {
    let mut session = ENGINE.try_lock().map_err(|_| BlockingError::Busy)?;
    #[cfg(sdmmc_uhs)]
    if session.pending_rail_move(slot) {
        session.move_rail_to_1v8(slot).map_err(BlockingError::Op)?;
        // Blocking callers cannot yield; asynchronous paths use
        // `wait_rail_settle` instead.
        crate::rom::ets_delay_us(10_000);
        UHS_1V8_ACTIVE.store(true, Ordering::Relaxed);
    }
    #[cfg(sdmmc_uhs)]
    session.clear_pending_rail_move(slot);
    session.select_and_apply(slot).map_err(BlockingError::Op)?;
    f(&mut session).map_err(BlockingError::Op)
}

#[cfg(sdmmc_uhs)]
async fn wait_rail_settle() {
    wait_until(Instant::now() + Duration::from_millis(10)).await;
}

async fn lock_engine(slot: SlotId) -> Result<MutexGuard<'static, RawMutex, EngineSession>, Error> {
    let mut guard = ENGINE.lock().await;
    #[cfg(sdmmc_uhs)]
    if guard.pending_rail_move(slot) {
        guard.move_rail_to_1v8(slot)?;
        wait_rail_settle().await;
        UHS_1V8_ACTIVE.store(true, Ordering::Relaxed);
    }
    #[cfg(sdmmc_uhs)]
    guard.clear_pending_rail_move(slot);
    guard.select_and_apply(slot)?;
    Ok(guard)
}

/// Matrix-routed pin guards owned by the slot for its whole lifetime.
///
/// Held here (rather than leaked) so re-running a `with_*` builder method
/// drops the previous routing. IO_MUX chips drive fixed pads and need none.
#[cfg(sdmmc_has_gpio_matrix)]
struct SlotPins {
    clk: PinGuard,
    cmd: PinGuard,
    data: [PinGuard; 4],
}

#[cfg(sdmmc_has_gpio_matrix)]
impl SlotPins {
    const fn new() -> Self {
        Self {
            clk: PinGuard::new_unconnected(),
            cmd: PinGuard::new_unconnected(),
            data: [const { PinGuard::new_unconnected() }; 4],
        }
    }
}

/// Mutable per-slot runtime state.
struct SlotState {
    io_waker: AtomicWaker,
    cd_waker: AtomicWaker,
    /// Edge latch: set by the ISR when a card interrupt fires, consumed
    /// (swapped to `false`) by the waiter. Decouples the edge from the await.
    io_pending: AtomicBool,
    #[cfg(sdmmc_has_gpio_matrix)]
    pins: UnsafeCell<SlotPins>,
}

// `pins` is only touched while building or dropping a slot (never by the ISR);
// the slot value owns its `State`, mirroring the SPI driver.
#[cfg(sdmmc_has_gpio_matrix)]
unsafe impl Sync for SlotState {}

impl SlotState {
    const fn new() -> Self {
        Self {
            io_waker: AtomicWaker::new(),
            cd_waker: AtomicWaker::new(),
            io_pending: AtomicBool::new(false),
            #[cfg(sdmmc_has_gpio_matrix)]
            pins: UnsafeCell::new(SlotPins::new()),
        }
    }
}

static SLOT_STATE: [SlotState; SLOT_COUNT] = [const { SlotState::new() }; SLOT_COUNT];

/// Mutable runtime state for a slot.
#[cfg(sdmmc_has_gpio_matrix)]
fn slot_state(id: SlotId) -> &'static SlotState {
    &SLOT_STATE[id.index() as usize]
}

/// Exclusive access to a slot's pin guards (builder-time and drop only).
#[cfg(sdmmc_has_gpio_matrix)]
fn slot_pins(id: SlotId) -> &'static mut SlotPins {
    unsafe { slot_state(id).pins.as_mut_unchecked() }
}

/// Drops the pin guards of a slot when the slot is dropped.
#[cfg(sdmmc_has_gpio_matrix)]
struct SlotPinsGuard(SlotId);

#[cfg(sdmmc_has_gpio_matrix)]
impl Drop for SlotPinsGuard {
    fn drop(&mut self) {
        *slot_pins(self.0) = SlotPins::new();
    }
}

/// Immutable per-slot routing: SDIO card-interrupt bit plus the input/output
/// signals the slot's pins connect to through the GPIO matrix.
///
/// Signals a slot does not route through the matrix (IO_MUX-routed bus
/// signals, or chips without a GPIO matrix at all) are `None`/empty, so one
/// table shape serves every chip. On IO_MUX-only chips none of the signal
/// fields are read, hence the conditional `allow(dead_code)`.
///
/// Populated from chip metadata by the `for_each_sdmmc!` invocation below.
struct SlotInfo {
    io_event: u32,
    #[cfg(sdmmc_has_gpio_matrix)]
    clk_out: Option<OutputSignal>,
    #[cfg(sdmmc_has_gpio_matrix)]
    cmd_in: Option<InputSignal>,
    #[cfg(sdmmc_has_gpio_matrix)]
    cmd_out: Option<OutputSignal>,
    #[cfg(sdmmc_has_gpio_matrix)]
    data_in: &'static [InputSignal],
    #[cfg(sdmmc_has_gpio_matrix)]
    data_out: &'static [OutputSignal],
    cd_in: Option<InputSignal>,
    wp_in: Option<InputSignal>,
}

// Wrap an optional metadata signal name in `Some(..)`, or yield `None` when
// the slot does not route that signal through the GPIO matrix.
macro_rules! opt_in {
    () => {
        None
    };
    ($signal:ident) => {
        Some(InputSignal::$signal)
    };
}

#[cfg(sdmmc_has_gpio_matrix)]
macro_rules! opt_out {
    () => {
        None
    };
    ($signal:ident) => {
        Some(OutputSignal::$signal)
    };
}

// The SDIO card-interrupt bit is positional (`rintsts` bit `16 + slot`); the
// signal names come straight from chip metadata.
for_each_sdmmc! {
    (all $( (
        $slot:ident, $idx:literal, $iomux:literal,
        [$($clk:ident)?], [$($cmd_in:ident)?], [$($cmd_out:ident)?],
        [$($data_in:ident),*], [$($data_out:ident),*],
        [$($cd:ident)?], [$($wp:ident)?], [$($card_int:ident)?],
        [$($data_strobe:ident)?], [$($rst:ident)?]
    ) ),*) => {
        const SLOT_COUNT: usize = 0 $(+ { crate::ignore!($slot); 1 })*;
        static SLOT_INFO: [SlotInfo; SLOT_COUNT] = [ $(
            SlotInfo {
                io_event: 1u32 << (16 + $idx),

                #[cfg(sdmmc_has_gpio_matrix)]
                clk_out: opt_out!($($clk)?),
                #[cfg(sdmmc_has_gpio_matrix)]
                cmd_in: opt_in!($($cmd_in)?),
                #[cfg(sdmmc_has_gpio_matrix)]
                cmd_out: opt_out!($($cmd_out)?),
                #[cfg(sdmmc_has_gpio_matrix)]
                data_in: &[ $(InputSignal::$data_in),* ],
                #[cfg(sdmmc_has_gpio_matrix)]
                data_out: &[ $(OutputSignal::$data_out),* ],

                cd_in: opt_in!($($cd)?),
                wp_in: opt_in!($($wp)?),
            }
        ),* ];

        paste::paste! {
            /// Selects one of the controller's card slots.
            #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
            #[cfg_attr(feature = "defmt", derive(defmt::Format))]
            pub enum SlotId {
                $(
                    #[doc = concat!("Slot ", stringify!($idx), ".")]
                    [<_ $idx>],
                )*
            }

            impl SlotId {
                /// Zero-based slot index.
                fn index(self) -> u8 {
                    match self {
                        $(
                            SlotId::[<_ $idx >] => $idx,
                        )*
                    }
                }
            }

            /// Maps a const slot index to its [`SlotId`].
            const fn slot_id(s: u8) -> SlotId {
                match s {
                    $($idx => SlotId::[<_ $idx>],)*
                    _ => ::core::unreachable!(),
                }
            }

            crate::any_peripheral! {
                /// Any SDMMC slot.
                pub peripheral AnySdmmcSlot<'d> {
                    $(
                        [<Slot $idx>](crate::peripherals::[<SDMMC_SLOT $idx>]<'d>),
                    )*
                }
            }

            $(
                impl SlotInstance<$idx> for crate::peripherals::[<SDMMC_SLOT $idx>]<'_> {
                    fn into_any<'a>(self) -> AnySdmmcSlot<'a>
                    where
                        Self: 'a,
                    {
                        any::Degrade::degrade(self)
                    }
                }
            )*
        }
    };
}

/// A slot singleton. `S` is the slot index (`SDMMC_SLOT0` is `0`).
#[doc(hidden)]
pub trait SlotInstance<const S: u8>: crate::private::Sealed {
    /// Erases the singleton and shortens its lifetime to `'a`.
    #[doc(hidden)]
    fn into_any<'a>(self) -> AnySdmmcSlot<'a>
    where
        Self: 'a;
}

/// Static routing data for a slot.
fn slot_info(id: SlotId) -> &'static SlotInfo {
    &SLOT_INFO[id.index() as usize]
}

/// Interrupt mask kept armed while idle: card-detect plus the SDIO card
/// interrupt of any slot that is listening. Preserves listening across
/// transfers (the transfer paths OR their bits onto this base).
fn idle_intmask() -> u32 {
    SDHOST::regs().intmask().read().bits() & (EVT_IO_SLOT0 | EVT_IO_SLOT1) | INTMASK_IDLE
}

/// Arms `TRANSFER` for a new operation and clears stale status.
fn arm_transfer(expect_data: bool, multiblock: bool, transfer: Option<Transfer>) {
    TRANSFER.with(|ts| {
        *ts = TransferState {
            transfer,
            result: None,
            expect_data,
            multiblock,
            over_seen: false,
            acd_seen: false,
            wait_busy: false,
            waker: WakerRegistration::new(),
        };
    });
}

/// SDMMC interrupt handler: refills the IDMAC ring and wakes the task.
#[handler]
fn on_interrupt() {
    let r = SDHOST::regs();
    let pending = r.mintsts().read().bits();
    let idsts = r.idsts().read().bits();

    TRANSFER.with(|ts| {
        if ts.wait_busy {
            // For an R1b/no-data command the SBE bit doubles as the Busy
            // Clear Interrupt, fired when the card releases DAT0.
            if pending & EVT_SBE != 0 {
                ts.result = Some(Ok(()));
            }
        } else {
            // Refill descriptors the engine has released mid-transfer.
            if let Some(t) = ts.transfer.as_mut()
                && t.remaining() > 0
            {
                let mut ring = ring();
                let free = free_descriptors(ring.reborrow(), t.next_desc);
                if free > 0 {
                    fill_descriptors(ring.reborrow(), t, free);
                    r.pldmnd().write(|w| unsafe { w.bits(1) });
                }
            }

            if ts.result.is_none() {
                let err = map_rintsts(pending)
                    .err()
                    .or(if idsts & (IDSTS_FBE | IDSTS_DU) != 0 {
                        Some(Error::DmaError)
                    } else {
                        None
                    });
                if let Some(e) = err {
                    ts.result = Some(Err(e));
                } else if ts.expect_data {
                    if pending & EVT_DATA_OVER != 0 {
                        ts.over_seen = true;
                    }
                    if pending & EVT_ACD != 0 {
                        ts.acd_seen = true;
                    }
                    if ts.over_seen && (!ts.multiblock || ts.acd_seen) {
                        ts.result = Some(Ok(()));
                    }
                } else if pending & EVT_CMD_DONE != 0 {
                    ts.result = Some(Ok(()));
                }
            }
        }

        if ts.result.is_some() {
            ts.wait_busy = false;
            ts.transfer = None;
            r.intmask().write(|w| unsafe { w.bits(idle_intmask()) });
            r.idinten().write(|w| unsafe { w.bits(0) });
            ts.waker.wake();
        }
    });

    // SDIO card interrupt (edge-triggered): latch it and wake. The write-1-clear
    // of `rintsts` below disarms the edge, so it won't refire until the card
    // signals again; no need to mask. The waiter consumes the latch on wake.
    if pending & EVT_IO_SLOT0 != 0 {
        SLOT_STATE[0].io_pending.store(true, Ordering::Release);
        SLOT_STATE[0].io_waker.wake();
    }
    if pending & EVT_IO_SLOT1 != 0 {
        SLOT_STATE[1].io_pending.store(true, Ordering::Release);
        SLOT_STATE[1].io_waker.wake();
    }

    // Card-detect change: wake both slot listeners.
    if pending & EVT_CD != 0 {
        SLOT_STATE[0].cd_waker.wake();
        SLOT_STATE[1].cd_waker.wake();
    }

    // Write-1-clear the bits handled this pass.
    r.rintsts().write(|w| unsafe { w.bits(pending) });
    r.idsts().write(|w| unsafe { w.bits(idsts) });
}

/// SDMMC / SDIO host controller driver.
///
/// Owns the shared transfer engine and hands out per-slot handles.
pub struct SdHostController<'d> {
    _peri: SDHOST<'d>,
    _guard: PeripheralGuard,
}

impl<'d> SdHostController<'d> {
    /// Creates the controller, enabling its bus clock and configuring the
    /// shared (engine-wide) module clock from `config`.
    pub fn new(peri: SDHOST<'d>, config: Config) -> Result<Self, ConfigError> {
        config.validate()?;
        let guard = PeripheralGuard::new(Peripheral::SdioHost);
        chip_specific::chip_setup();
        let this = Self {
            _peri: peri,
            _guard: guard,
        };

        // Module clock first, then the DesignWare reset, then quiesce
        // interrupts. The clock source is engine-wide and is set up once here;
        // `module_div` is the smallest divider the driver uses, and slots
        // derive their per-frequency divider from it (see
        // `chip_specific::clock_dividers`). The clock setup must precede
        // `reset_engine` because the module clock drives the FIFO reset.
        chip_specific::set_module_clock(config.clock_source, config.module_div);
        this.reset_engine();

        // The SDHOST clock is running now. `set_io_power(false)` may have run
        // before this point (while the peripheral clock was gated), so sync the
        // controller's per-slot 1.8 V bit to the rail state here. Inert on the
        // P4, but keeps the register coherent for parity.
        #[cfg(sdmmc_uhs)]
        {
            clear_uhs_volt();
            set_uhs_volt(SlotId::_0, UHS_1V8_ACTIVE.load(Ordering::Relaxed));
        }

        SETTINGS.with(|s| {
            s.module = config;
            // Per-slot state is controller-instance state even though the
            // storage is static: do not let `hz`, `width`, `uhs` or a staged
            // rail move leak from a previous controller.
            s.slots = [SlotSettings::INIT; SLOT_COUNT];
        });
        let r = SDHOST::regs();
        r.tmout().write(|w| unsafe {
            w.response_timeout().bits(0xFF);
            w.data_timeout().bits(0xFF_FFFF)
        });
        r.rintsts().write(|w| unsafe { w.bits(0xFFFF_FFFF) });
        r.ctrl().modify(|_, w| w.int_enable().clear_bit());

        Ok(this)
    }

    /// Resets the controller, FIFO and DMA blocks, waiting for self-clear.
    fn reset_engine(&self) {
        let r = SDHOST::regs();
        r.ctrl().modify(|_, w| {
            w.controller_reset().set_bit();
            w.fifo_reset().set_bit();
            w.dma_reset().set_bit()
        });

        // A reset timeout means the controller never left reset; there is no
        // matching `ConfigError` and the first card command would surface it
        // as a timeout regardless, so this is best-effort.
        let _ = poll_until_timeout(Duration::from_millis(100), || {
            let c = r.ctrl().read();
            !c.controller_reset().bit_is_set()
                && !c.fifo_reset().bit_is_set()
                && !c.dma_reset().bit_is_set()
        });
    }

    /// Creates a new blocking slot.
    ///
    /// `slot` is a slot singleton (`SDMMC_SLOT0` or `SDMMC_SLOT1`). The slot
    /// holds that singleton until drop. After the drop, `reborrow` on the
    /// singleton creates the slot again.
    pub fn slot<'a, const S: u8>(
        &'a self,
        slot: impl SlotInstance<S> + 'a,
        config: SlotConfig,
    ) -> Slot<'a, S, Blocking> {
        let idx = S as usize;
        SETTINGS.with(|s| {
            s.slots[idx].dirty = true;
            s.slots[idx].uhs = cfg_select! {
                sdmmc_uhs => config.uhs_1v8 && S == 0,
                _ => false,
            };
            #[cfg(sdmmc_delay_phase_num_is_set)]
            {
                s.slots[idx].input_delay_phase = config.input_delay_phase;
            }
        });
        Slot {
            config,
            data_pins: 0,
            clk_connected: false,
            cmd_connected: false,
            cd_connected: false,
            wp_connected: false,
            _guard: PeripheralGuard::new(Peripheral::SdioHost),
            #[cfg(sdmmc_has_gpio_matrix)]
            _pins: SlotPinsGuard(slot_id(S)),
            _token: slot.into_any(),
            power: None,
            _pd: PhantomData,
        }
    }
}

/// Card-clock output pin for slot `S`.
pub trait SlotClk<'d, const S: u8> {
    #[doc(hidden)]
    fn configure(self);
}

/// Command (bidirectional) pin for slot `S`.
pub trait SlotCmd<'d, const S: u8> {
    #[doc(hidden)]
    fn configure(self);
}

/// Data line `L` (bidirectional) for slot `S`.
pub trait SlotData<'d, const S: u8, const L: u8> {
    #[doc(hidden)]
    fn configure(self);
}

// GPIO-matrix-routed slots (all of S3; slot 1 on P4): any pin can carry any of
// the slot's signals, routed through the interconnect matrix. The impls accept
// any GPIO and stash the routing guard in the slot's `State` for its lifetime.
//
// Generated per matrix slot (`iomux = false`) rather than blanket over the slot
// index: on P4 the IO_MUX slot's bus signals are implemented for fixed pins
// below, and a blanket `impl<const S>` would collide with those.
#[cfg(sdmmc_has_gpio_matrix)]
for_each_sdmmc! {
    (
        $slot:ident, $idx:literal, false,
        [$($clk:ident)?], [$($cmd_in:ident)?], [$($cmd_out:ident)?],
        [$($data_in:ident),*], [$($data_out:ident),*],
        [$($cd:ident)?], [$($wp:ident)?], [$($card_int:ident)?],
        [$($data_strobe:ident)?], [$($rst:ident)?]
    ) => {
        impl<'d, P: PeripheralOutput<'d>> SlotClk<'d, $idx> for P {
            fn configure(self) {
                let pin = self.into();
                pin.apply_output_config(&OutputConfig::default());
                pin.set_output_enable(true);
                slot_pins(slot_id($idx)).clk = interconnect::OutputSignal::connect_with_guard(
                    pin,
                    slot_info(slot_id($idx)).clk_out.unwrap(),
                );
            }
        }

        impl<'d, P: PeripheralInput<'d> + PeripheralOutput<'d>> SlotCmd<'d, $idx> for P {
            fn configure(self) {
                slot_pins(slot_id($idx)).cmd = connect_bidir(
                    self.into(),
                    slot_info(slot_id($idx)).cmd_in.unwrap(),
                    slot_info(slot_id($idx)).cmd_out.unwrap(),
                );
            }
        }

        impl<'d, const L: u8, P: PeripheralInput<'d> + PeripheralOutput<'d>>
            SlotData<'d, $idx, L> for P
        {
            fn configure(self) {
                slot_pins(slot_id($idx)).data[L as usize] = connect_bidir(
                    self.into(),
                    slot_info(slot_id($idx)).data_in[L as usize],
                    slot_info(slot_id($idx)).data_out[L as usize],
                );
            }
        }
    };

    // IO_MUX-routed slots (P4 slot 0) get their bus impls from the fixed-pin
    // block below; nothing to generate here.
    (
        $slot:ident, $idx:literal, true,
        [$($clk:ident)?], [$($cmd_in:ident)?], [$($cmd_out:ident)?],
        [$($data_in:ident),*], [$($data_out:ident),*],
        [$($cd:ident)?], [$($wp:ident)?], [$($card_int:ident)?],
        [$($data_strobe:ident)?], [$($rst:ident)?]
    ) => {};
}

// IO_MUX-routed slots (both slots on ESP32; slot 0 on P4): each bus signal
// lives on a fixed pad selected by an IO_MUX function. The traits are
// implemented only for the mandated `(gpio, af)` pairs, so a wrong pin is a
// compile error. ESP32 names them `HS1_*` (slot 0) / `HS2_*` (slot 1); P4
// names slot 0's pads `SD1_*`.
#[cfg(sdmmc_has_iomux)]
fn configure_iomux_pad(pin: u8, af: crate::gpio::AlternateFunction) {
    crate::gpio::io_mux_reg(pin).modify(|_, w| {
        unsafe { w.mcu_sel().bits(af as u8) };
        w.fun_ie().set_bit();
        w.fun_wpu().set_bit();
        // esp-idf bumps the SD pads to the strongest drive on every chip
        // except ESP32 (where the default of 2 is sufficient). Matches
        // `configure_pin_iomux`.
        #[cfg(not(esp32))]
        unsafe {
            w.fun_drv().bits(3)
        };
        w
    });
}

#[cfg(sdmmc_has_iomux)]
macro_rules! impl_signal_trait {
    ($gpio:ident, $trait:ident, $af:ident, $s:literal) => {
        impl<'d> $trait<'d, $s> for crate::peripherals::$gpio<'d> {
            fn configure(self) {
                configure_iomux_pad(
                    crate::gpio::Pin::number(&self),
                    crate::gpio::AlternateFunction::$af,
                );
            }
        }
    };

    ($gpio:ident, $trait:ident, $af:ident, $s:literal, $l:literal) => {
        impl<'d> $trait<'d, $s, $l> for crate::peripherals::$gpio<'d> {
            fn configure(self) {
                configure_iomux_pad(
                    crate::gpio::Pin::number(&self),
                    crate::gpio::AlternateFunction::$af,
                );
            }
        }
    };
}

// Arms for functions absent on a given chip simply never match (the generated macro ignores
// unmatched functions). P4 wires only slot 0 (`SD1_*`) to fixed pads; slot 1 is matrix.
#[cfg(sdmmc_has_iomux)]
for_each_iomux_function! {
    (SD1_CLK, $gpio:ident, $af:ident) => { impl_signal_trait!($gpio, SlotClk, $af, 0); };
    (SD1_CMD, $gpio:ident, $af:ident) => { impl_signal_trait!($gpio, SlotCmd, $af, 0); };
    (SD1_DATA0, $gpio:ident, $af:ident) => { impl_signal_trait!($gpio, SlotData, $af, 0, 0); };
    (SD1_DATA1, $gpio:ident, $af:ident) => { impl_signal_trait!($gpio, SlotData, $af, 0, 1); };
    (SD1_DATA2, $gpio:ident, $af:ident) => { impl_signal_trait!($gpio, SlotData, $af, 0, 2); };
    (SD1_DATA3, $gpio:ident, $af:ident) => { impl_signal_trait!($gpio, SlotData, $af, 0, 3); };
    (SD1_DATA4, $gpio:ident, $af:ident) => { impl_signal_trait!($gpio, SlotData, $af, 0, 4); };
    (SD1_DATA5, $gpio:ident, $af:ident) => { impl_signal_trait!($gpio, SlotData, $af, 0, 5); };
    (SD1_DATA6, $gpio:ident, $af:ident) => { impl_signal_trait!($gpio, SlotData, $af, 0, 6); };
    (SD1_DATA7, $gpio:ident, $af:ident) => { impl_signal_trait!($gpio, SlotData, $af, 0, 7); };

    (SD2_CLK, $gpio:ident, $af:ident) => { impl_signal_trait!($gpio, SlotClk, $af, 1); };
    (SD2_CMD, $gpio:ident, $af:ident) => { impl_signal_trait!($gpio, SlotCmd, $af, 1); };
    (SD2_DATA0, $gpio:ident, $af:ident) => { impl_signal_trait!($gpio, SlotData, $af, 1, 0); };
    (SD2_DATA1, $gpio:ident, $af:ident) => { impl_signal_trait!($gpio, SlotData, $af, 1, 1); };
    (SD2_DATA2, $gpio:ident, $af:ident) => { impl_signal_trait!($gpio, SlotData, $af, 1, 2); };
    (SD2_DATA3, $gpio:ident, $af:ident) => { impl_signal_trait!($gpio, SlotData, $af, 1, 3); };
}

/// A configured card slot, generic over the slot index and driver mode.
#[cfg_attr(
    sdmmc_has_gpio_matrix,
    doc = "\n\nWhen the slot is dropped, the controller stops driving the pins that the slot uses through the GPIO matrix. The pins stay configured as outputs."
)]
pub struct Slot<'d, const S: u8, Dm: DriverMode> {
    config: SlotConfig,
    data_pins: u8,
    clk_connected: bool,
    cmd_connected: bool,
    cd_connected: bool,
    wp_connected: bool,
    _guard: PeripheralGuard,
    #[cfg(sdmmc_has_gpio_matrix)]
    _pins: SlotPinsGuard,
    _token: AnySdmmcSlot<'d>,
    power: Option<interconnect::OutputSignal<'d>>,
    _pd: PhantomData<(&'d mut (), Dm)>,
}

impl<'d, const S: u8, Dm: DriverMode> Slot<'d, S, Dm> {
    /// Connects the card clock output.
    pub fn with_clk(mut self, clk: impl SlotClk<'d, S>) -> Self {
        clk.configure();
        self.clk_connected = true;
        self
    }

    /// Connects the bidirectional command line.
    pub fn with_cmd(mut self, cmd: impl SlotCmd<'d, S>) -> Self {
        cmd.configure();
        self.cmd_connected = true;
        self
    }

    /// Connects data line 0 (required for any transfer).
    pub fn with_data0(mut self, d0: impl SlotData<'d, S, 0>) -> Self {
        d0.configure();
        self.note_data_pin(1);
        self
    }

    /// Connects data line 1.
    pub fn with_data1(mut self, d1: impl SlotData<'d, S, 1>) -> Self {
        d1.configure();
        self.note_data_pin(2);
        self
    }

    /// Connects data line 2.
    pub fn with_data2(mut self, d2: impl SlotData<'d, S, 2>) -> Self {
        d2.configure();
        self.note_data_pin(3);
        self
    }

    /// Connects data line 3 (completes the 4-bit bus).
    pub fn with_data3(mut self, d3: impl SlotData<'d, S, 3>) -> Self {
        d3.configure();
        self.note_data_pin(4);
        self
    }

    /// Connects data line 4.
    pub fn with_data4(mut self, d4: impl SlotData<'d, S, 4>) -> Self {
        d4.configure();
        self.note_data_pin(5);
        self
    }

    /// Connects data line 5.
    pub fn with_data5(mut self, d5: impl SlotData<'d, S, 5>) -> Self {
        d5.configure();
        self.note_data_pin(6);
        self
    }

    /// Connects data line 6.
    pub fn with_data6(mut self, d6: impl SlotData<'d, S, 6>) -> Self {
        d6.configure();
        self.note_data_pin(7);
        self
    }

    /// Connects data line 7 (completes the 8-bit bus).
    pub fn with_data7(mut self, d7: impl SlotData<'d, S, 7>) -> Self {
        d7.configure();
        self.note_data_pin(8);
        self
    }

    /// Connects the card-detect input.
    pub fn with_card_detect(mut self, cd: impl PeripheralInput<'d>) -> Self {
        let pin = cd.into();
        pin.set_input_enable(true);
        slot_info(slot_id(S)).cd_in.unwrap().connect_to(&pin);
        self.cd_connected = true;
        self
    }

    /// Connects the write-protect input.
    pub fn with_write_protect(mut self, wp: impl PeripheralInput<'d>) -> Self {
        let pin = wp.into();
        pin.set_input_enable(true);
        slot_info(slot_id(S)).wp_in.unwrap().connect_to(&pin);
        self.wp_connected = true;
        self
    }

    /// Connects a GPIO used to switch card power. Driven high here.
    pub fn with_power_enable(mut self, power: impl PeripheralOutput<'d>) -> Self {
        let pin = power.into();
        pin.set_output_high(true);
        pin.apply_output_config(&OutputConfig::default());
        pin.set_output_enable(true);
        self.power = Some(pin);
        self
    }

    /// Returns whether a card is detected. If no card-detect pin is wired,
    /// assumes the card is present.
    pub fn is_card_present(&self) -> bool {
        if !self.cd_connected {
            return true;
        }
        (SDHOST::regs().cdetect().read().card_detect_n().bits() & (1 << S)) == 0
    }

    /// Returns whether the card reports write protection. Returns `false`
    /// if no write-protect pin is wired. Polarity follows
    /// [`SlotConfig::with_wp_active_high`].
    pub fn is_write_protected(&self) -> bool {
        if !self.wp_connected {
            return false;
        }
        let level = (SDHOST::regs().wrtprt().read().write_protect().bits() & (1 << S)) != 0;
        level == self.config.wp_active_high
    }

    /// Caches bus width and card clock; HW is programmed on the next engine op.
    ///
    /// On a UHS-capable slot, a request above 50 MHz is clamped to 50 MHz until
    /// the 1.8 V rail is active, unless the `sdio` path staged a deferred rail
    /// move first.
    pub fn set_bus_low_level(&mut self, width: BusWidth, hz: u32) -> Result<(), Error> {
        SETTINGS.with(|s| s.set_slot_bus(slot_id(S), width, hz))
    }

    /// Checks that the mandatory pins for a transfer were connected.
    fn validate_pins(&self) -> Result<(), ConfigError> {
        if !self.clk_connected || !self.cmd_connected {
            return Err(ConfigError::MissingClkOrCmd);
        }
        if self.data_pins < 1 {
            return Err(ConfigError::NoData0);
        }
        Ok(())
    }

    /// Issues the 80-clock SD init sequence (no command index).
    pub fn send_init_sequence(&mut self) -> Result<(), BlockingError> {
        with_engine_try(slot_id(S), |session| session.send_init_sequence(slot_id(S)))
    }

    /// Issues a no-data command and returns its raw response words.
    pub fn command_blocking(
        &mut self,
        index: u8,
        arg: u32,
        resp_len: ResponseLen,
        check_crc: bool,
        flags: CommandFlags,
    ) -> Result<[u32; 4], BlockingError> {
        if !self.is_card_present() {
            return Err(BlockingError::Op(Error::NoCard));
        }
        // CMD11 must run through the DesignWare `volt_switch` handshake; a
        // plain CMD11 leaves the card holding DAT low (see `send_command`).
        if index == 11 {
            return Err(BlockingError::Op(Error::Unsupported));
        }
        let slot = slot_id(S);
        with_engine_try(slot, |session| {
            session.send_command_blocking(slot, index, arg, resp_len, check_crc, flags)
        })
    }

    /// Reads `block_count` blocks into a DMA-capable buffer (CMD17/CMD18).
    pub fn read_blocks_blocking(
        &mut self,
        cmd_index: u8,
        arg: u32,
        mut buf: DmaAlignedMut<'_, [u8]>,
        block_size: u16,
        block_count: u32,
    ) -> Result<[u32; 4], BlockingError> {
        let slot = slot_id(S);
        with_engine_try(slot, |session| {
            let total = buf.len();
            let ptr = dma_ptr(buf.reborrow())?;
            let resp = session.transfer_blocking(
                slot,
                cmd_index,
                arg,
                false,
                Transfer::single(ptr, total),
                block_size,
                block_count,
            )?;
            #[cfg(any(soc_internal_memory_cached, dma_can_access_psram))]
            buf.invalidate();
            Ok(resp)
        })
    }

    /// Writes `block_count` blocks from a DMA-capable buffer (CMD24/CMD25).
    pub fn write_blocks_blocking(
        &mut self,
        cmd_index: u8,
        arg: u32,
        mut buf: DmaAlignedMut<'_, [u8]>,
        block_size: u16,
        block_count: u32,
    ) -> Result<[u32; 4], BlockingError> {
        let slot = slot_id(S);
        with_engine_try(slot, |session| {
            #[cfg(any(soc_internal_memory_cached, dma_can_access_psram))]
            buf.writeback();
            let total = buf.len();
            let ptr = dma_ptr(buf.reborrow())?;
            session.transfer_blocking(
                slot,
                cmd_index,
                arg,
                true,
                Transfer::single(ptr, total),
                block_size,
                block_count,
            )
        })
    }

    fn note_data_pin(&mut self, count: u8) {
        self.data_pins = self.data_pins.max(count);
    }
}

impl<'d, const S: u8> Slot<'d, S, Blocking> {
    /// Reconfigures the slot to operate in [`Async`] mode.
    ///
    /// Binds the `SDHOST` interrupt handler and enables interrupt delivery.
    pub fn into_async(self) -> Slot<'d, S, Async> {
        let r = SDHOST::regs();
        r.rintsts().write(|w| unsafe { w.bits(0xFFFF_FFFF) });
        r.idsts().write(|w| unsafe { w.bits(0xFFFF_FFFF) });
        r.intmask().write(|w| unsafe { w.bits(idle_intmask()) });
        r.idinten().write(|w| unsafe { w.bits(0) });
        r.ctrl().modify(|_, w| w.int_enable().set_bit());
        crate::interrupt::bind_handler(Interrupt::SDIO_HOST, on_interrupt);

        Slot {
            config: self.config,
            data_pins: self.data_pins,
            clk_connected: self.clk_connected,
            cmd_connected: self.cmd_connected,
            _guard: self._guard,
            #[cfg(sdmmc_has_gpio_matrix)]
            _pins: self._pins,
            _token: self._token,
            power: self.power,
            cd_connected: self.cd_connected,
            wp_connected: self.wp_connected,
            _pd: PhantomData,
        }
    }
}

impl<'d, const S: u8> Slot<'d, S, Async> {
    /// Reconfigures the slot back to [`Blocking`] mode.
    pub fn into_blocking(self) -> Slot<'d, S, Blocking> {
        let r = SDHOST::regs();
        r.ctrl().modify(|_, w| w.int_enable().clear_bit());
        r.intmask().write(|w| unsafe { w.bits(0) });
        r.idinten().write(|w| unsafe { w.bits(0) });
        crate::interrupt::disable(crate::system::Cpu::current(), Interrupt::SDIO_HOST);

        Slot {
            config: self.config,
            data_pins: self.data_pins,
            clk_connected: self.clk_connected,
            cmd_connected: self.cmd_connected,
            _guard: self._guard,
            #[cfg(sdmmc_has_gpio_matrix)]
            _pins: self._pins,
            _token: self._token,
            power: self.power,
            cd_connected: self.cd_connected,
            wp_connected: self.wp_connected,
            _pd: PhantomData,
        }
    }

    /// Waits for the SDIO card interrupt (card pulls DAT1 low).
    #[must_use = "futures do nothing unless you `.await` or poll them"]
    pub fn wait_for_sdio_interrupt(&mut self) -> impl Future<Output = ()> {
        let slot_id = slot_id(S);
        let slot = slot_id.index() as usize;
        let bit = slot_info(slot_id).io_event;

        WaitForInterruptFuture { slot, bit }
    }

    /// Issues a control command, mapping protocol types to the engine core.
    ///
    /// One attempt only: the retry policy for unanswered commands lives in the
    /// `MmcBus::send_command` implementation below, which owns the engine lock
    /// around every attempt.
    async fn cmd_async<'a, C: sdio::ControlCommand + 'a>(
        &mut self,
        session: &mut EngineSession,
        cmd: &C,
    ) -> Result<C::Resp<'a>, Error> {
        // The generic path must never send CMD11: the callers that support it
        // dispatch to `cmd11_voltage_switch` first.
        if C::INDEX == 11 {
            return Err(Error::Unsupported);
        }
        let slot = slot_id(S);
        let resp_len = match <C::Resp<'a> as sdio::Response>::LEN {
            sdio::ResponseLen::Zero => ResponseLen::None,
            sdio::ResponseLen::R48 => ResponseLen::Short,
            sdio::ResponseLen::R136 => ResponseLen::Long,
        };
        let flags = CommandFlags {
            // VOLTAGE_SWITCH (CMD11) is issued without waiting for the data
            // lines to be free, matching esp-idf's `make_hw_cmd`.
            wait_complete: !is_stop_or_abort(C::INDEX) && C::INDEX != 11,
            stop_abort: is_stop_or_abort(C::INDEX),
            busy: <C::Resp<'a> as sdio::Response>::BUSY,
        };
        let crc = <C::Resp<'a> as sdio::Response>::CRC;
        let words = session
            .send_command_async(slot, C::INDEX, cmd.arg(), resp_len, crc, flags)
            .await?;
        Ok(<C::Resp<'a> as sdio::Response>::from_words(&words))
    }
}

impl<'d, const S: u8> sdio::MmcBus for Slot<'d, S, Async> {
    async fn wait_for_event(&mut self) -> Result<(), MmcError> {
        self.wait_for_sdio_interrupt().await;
        Ok(())
    }

    async fn send_command<'a, C>(&mut self, cmd: C) -> Result<C::Resp<'a>, MmcError>
    where
        C: sdio::ControlCommand + 'a,
    {
        let mut session = lock_engine(slot_id(S)).await?;

        // UHS-I: CMD11 (VOLTAGE_SWITCH) is driven by the DesignWare
        // `volt_switch` (CMD bit 28) hardware handshake, which the controller
        // sequences through the VOLT_SW interrupt -- it raises no CDONE while
        // `volt_switch` is set, so it cannot go through the generic command
        // path above (`cmd_async` would wait for CDONE forever). See
        // [`cmd11_voltage_switch`] for the full esp-idf port.
        #[cfg(sdmmc_uhs)]
        if C::INDEX == 11 && S == 0 && self.config.uhs_1v8 {
            let slot = slot_id(S);
            let words = cmd11_voltage_switch(slot).await.map_err(MmcError::from)?;
            return Ok(<C::Resp<'a> as sdio::Response>::from_words(&words));
        }

        // A card that missed the first commands after a cold power-up leaves
        // them unanswered; the spec has the host keep repeating identification,
        // so retry a command that shows no response at all (a timeout means
        // nothing was executed, which makes this safe for CMD0/8/55/41 -- unlike
        // a CRC error, where the card did act).
        //
        // The backoff releases the engine instead of spinning inside it: the
        // next attempt re-locks after a bounded `Instant` deadline.
        let mut attempt = 0u8;
        loop {
            let result = self.cmd_async(&mut session, &cmd).await;
            match result {
                Ok(resp) => return Ok(resp),
                Err(e)
                    if attempt < 3
                        && matches!(C::INDEX, 0 | 8 | 55 | 41)
                        && matches!(e, Error::ResponseTimeout | Error::DataTimeout) =>
                {
                    attempt += 1;
                    drop(session);

                    wait_until(Instant::now() + Duration::from_micros(2_000)).await;

                    session = lock_engine(slot_id(S)).await?;
                }
                Err(e) => return Err(MmcError::from(e)),
            }
        }
    }

    async fn read_blocks<'a, C>(
        &mut self,
        mut cmd: C,
        auto_stop: bool,
    ) -> Result<C::Resp<'a>, MmcError>
    where
        C: sdio::BlockReadCommand + 'a,
    {
        let mut session = lock_engine(slot_id(S)).await?;
        let slot = slot_id(S);
        let (bs, arg) = (cmd.block_size().len() as u16, cmd.arg());
        let words = session
            .read_async(slot, C::INDEX, arg, cmd.buf(), bs, auto_stop)
            .await?;
        Ok(<C::Resp<'a> as sdio::Response>::from_words(&words))
    }

    async fn write_blocks<'a, C>(
        &mut self,
        cmd: C,
        auto_stop: bool,
    ) -> Result<C::Resp<'a>, MmcError>
    where
        C: sdio::BlockWriteCommand + 'a,
    {
        let mut session = lock_engine(slot_id(S)).await?;
        let slot = slot_id(S);
        let (bs, arg) = (cmd.block_size().len() as u16, cmd.arg());
        let words = session
            .write_async(slot, C::INDEX, arg, cmd.buf(), bs, auto_stop)
            .await?;
        Ok(<C::Resp<'a> as sdio::Response>::from_words(&words))
    }

    async fn read_bytes<'a, C>(&mut self, mut cmd: C) -> Result<C::Resp<'a>, MmcError>
    where
        C: sdio::ByteReadCommand + 'a,
    {
        let mut session = lock_engine(slot_id(S)).await?;
        let slot = slot_id(S);
        let (n, arg) = (cmd.byte_count(), cmd.arg());
        let words = session
            .read_async(slot, C::INDEX, arg, cmd.buf(), n as u16, false)
            .await?;
        Ok(<C::Resp<'a> as sdio::Response>::from_words(&words))
    }

    async fn write_bytes<'a, C>(&mut self, cmd: C) -> Result<C::Resp<'a>, MmcError>
    where
        C: sdio::ByteWriteCommand + 'a,
    {
        let mut session = lock_engine(slot_id(S)).await?;
        let slot = slot_id(S);
        let (n, arg) = (cmd.byte_count(), cmd.arg());
        let words = session
            .write_async(slot, C::INDEX, arg, cmd.buf(), n as u16, false)
            .await?;
        Ok(<C::Resp<'a> as sdio::Response>::from_words(&words))
    }

    async fn init_idle(&mut self, hz: u32) -> Result<(), MmcError> {
        let mut session = ENGINE.lock().await;
        self.validate_pins().map_err(|_| MmcError::Other)?;
        // Keep the rail where the previous session left it. A card that was
        // not power-cycled stays in 1.8 V signalling and does not re-advertise
        // S18A, so forcing 3.3 V here makes identification impossible.
        //
        // A card that lost power comes back in 3.3 V mode: `set_io_power(false)`
        // clears the rail state when the LDO is cut, and the rail is re-enabled
        // at 3.3 V. The case this does not cover is a card swapped in while the
        // rail stays up -- the new card is in 3.3 V mode but the rail is still
        // at 1.8 V. Boards that wire card-detect can clear the state on insert;
        // this driver has no other signal.
        //
        // One hole remains: the flag lives in RAM, so after an MCU reset it is
        // false while the card may still be in 1.8 V mode. Identification then
        // runs at 3.3 V until the CMD6-selected mode brings the rail back.
        // Covering that needs a power-control API that guarantees a cold card,
        // or a CMD6 probe.
        //
        // With the flag false the rail should already be at 3.3 V (host
        // creation ties it there); the call is a guard, not a transition.
        #[cfg(sdmmc_uhs)]
        if S == 0 && self.config.uhs_1v8 && !UHS_1V8_ACTIVE.load(Ordering::Relaxed) {
            chip_specific::set_io_voltage_3v3();
            set_uhs_volt(slot_id(S), false);
        }
        self.set_bus_low_level(BusWidth::Bit1, hz)?;
        // Normally `hz` is the 400 kHz probe and `set_bus_low_level` has
        // already cleared any stale stage. Handle the >50 MHz case too, so a
        // direct `init_idle` caller still gets the rail moved under the guard.
        #[cfg(sdmmc_uhs)]
        if session.pending_rail_move(slot_id(S)) {
            session
                .move_rail_to_1v8(slot_id(S))
                .map_err(MmcError::from)?;
            wait_rail_settle().await;
            UHS_1V8_ACTIVE.store(true, Ordering::Relaxed);
        }
        #[cfg(sdmmc_uhs)]
        session.clear_pending_rail_move(slot_id(S));
        session.select_and_apply(slot_id(S))?;
        session.send_init_sequence(slot_id(S))?;
        Ok(())
    }

    fn set_bus(&mut self, width: sdio::BusWidth, hz: u32) -> Result<(), MmcError> {
        let w = match width {
            sdio::BusWidth::W1 => BusWidth::Bit1,
            sdio::BusWidth::W4 => BusWidth::Bit4,
            sdio::BusWidth::W8 => BusWidth::Bit8,
        };
        if matches!(w, BusWidth::Bit4) && self.data_pins < 4 {
            return Err(MmcError::Unsupported);
        }
        if matches!(w, BusWidth::Bit8) && self.data_pins < 8 {
            return Err(MmcError::Unsupported);
        }
        // `sdio` requests a UHS frequency only after CMD6 selected a UHS mode,
        // so the card is already in 1.8 V signalling even if the rail is not
        // (it survived a reset in that mode and does not re-advertise S18A,
        // which is why CMD11 cannot run again). Stage the rail move for the
        // next engine acquire: this method is called without the engine guard,
        // and the rail is a controller-wide resource, so writing it here could
        // change it under a transfer in flight. Public callers of
        // `set_bus_low_level` never stage it and keep the 3.3 V clamp.
        //
        // UHS-I is slot 0 only, like `supports_1v8`/`supports_frequency`.
        // Require the same predicate as `supports_1v8`: a slot that cannot
        // actually switch to 1.8 V must not stage a rail move just because the
        // requested frequency is above 50 MHz.
        #[cfg(sdmmc_uhs)]
        let stage_rail_move = S == 0 && self.supports_1v8() && hz > 50_000_000;
        #[cfg(sdmmc_uhs)]
        if stage_rail_move {
            SETTINGS.with(|s| s.slots[0].uhs_pending = true);
        }
        let result = self.set_bus_low_level(w, hz);
        // If the request is rejected, do not leave a rail move staged for the
        // next engine acquire.
        #[cfg(sdmmc_uhs)]
        if stage_rail_move && result.is_err() {
            SETTINGS.with(|s| s.slots[0].uhs_pending = false);
        }
        result?;
        Ok(())
    }

    fn supports_mmc(&self) -> bool {
        // Native parallel SD/MMC host (not SPI mode).
        true
    }

    fn supports_auto_stop(&self) -> bool {
        true
    }

    fn supports_bus_width(&self) -> sdio::BusWidth {
        if self.data_pins >= 8 {
            sdio::BusWidth::W8
        } else if self.data_pins >= 4 {
            sdio::BusWidth::W4
        } else {
            sdio::BusWidth::W1
        }
    }

    fn supports_frequency(&self) -> u32 {
        // Without the UHS-I 1.8 V switch, keep the conservative 40 MHz ceiling.
        //
        // A UHS-capable slot reports its **capability** (the module clock --
        // the card divider can be bypassed down to 1:1), NOT the runtime UHS
        // state: `sdio` clamps the requested frequency against this value
        // *before* `Card::acquire` runs CMD11, so gating on `UHS_1V8_ACTIVE`
        // capped every request at 50 MHz, `Signalling::from_freq` then picked
        // SDR25 and CMD6 never asked for SDR50 (same trap embassy-stm32 hit --
        // see its `supports_frequency` comment). The electrical limit at
        // 3.3 V is enforced where the clock is actually programmed:
        // `Settings::set_slot_bus` clamps to 50 MHz while the switch is not
        // active.
        cfg_select! {
            sdmmc_uhs => {
                // Report >50 MHz only when the slot can actually complete the
                // 1.8 V switch. In particular, `uhs_1v8` with the default
                // `Pll160m` source must not make `sdio` ask for SDR50 while
                // CMD11 is unavailable.
                if self.config.uhs_1v8 && S == 0 && self.supports_1v8() {
                    let (source, div) =
                        SETTINGS.with(|s| (s.module.clock_source, s.module.module_div));
                    return module_hz(source, div);
                }
            }
            _ => {}
        }
        40_000_000
    }

    fn supports_1v8(&self) -> bool {
        // UHS-I is a slot-0-only feature, and only when the caller opted in
        // (the board must feed the SD I/O rail from a switchable regulator) and
        // the module clock can reach the UHS-I speeds.
        cfg_select! {
            sdmmc_uhs => {
                self.config.uhs_1v8
                    && S == 0
                    && matches!(
                        SETTINGS.with(|s| s.module.clock_source),
                        ClockSource::SdioPll
                    )
            }
            _ => false,
        }
    }

    async fn tune_bus<O>(
        &mut self,
        _width: sdio::BusWidth,
        hz: u32,
        mut op: O,
    ) -> Result<(), MmcError>
    where
        O: sdio::TuningOp,
    {
        // Only the UHS-I modes need input sampling-point tuning.
        #[cfg(sdmmc_delay_phase_num_is_set)]
        {
            let uhs = cfg_select! {
                sdmmc_uhs => self.supports_1v8(),
                _ => false,
            };
            if uhs && hz > 50_000_000 {
                const TAPS: usize = 4;
                let phases = [
                    DelayPhase::_0,
                    DelayPhase::_1,
                    DelayPhase::_2,
                    DelayPhase::_3,
                ];

                // Probe every coarse sampling phase with the card's CMD19
                // tuning block and record which taps read back correctly. The
                // phase is published through `SETTINGS` and marked dirty, so
                // `program_slot_hw` applies it under the engine guard; writing
                // the shared phase register here would race another slot.
                let mut good = [false; TAPS];
                let idx = slot_id(S).index() as usize;
                for (i, phase) in phases.iter().enumerate() {
                    SETTINGS.with(|s| {
                        s.slots[idx].input_delay_phase = *phase;
                        s.slots[idx].dirty = true;
                    });
                    good[i] = op.exec(&mut *self).await.unwrap_or(false);
                }

                // Lock in the centre of the longest run of consecutive good
                // taps (mirrors esp-idf's find_max_consecutive_success_points).
                let (mut best_end, mut best_len, mut cur_len) = (0usize, 0usize, 0usize);
                for (i, ok) in good.iter().enumerate() {
                    if *ok {
                        cur_len += 1;
                        if cur_len > best_len {
                            best_len = cur_len;
                            best_end = i;
                        }
                    } else {
                        cur_len = 0;
                    }
                }
                // No good tap leaves the default phase (as esp-idf does); the
                // caller cannot distinguish this from a successful tune, so a
                // marginal UHS-I link should be validated by the user.
                let chosen = if best_len == 0 {
                    DelayPhase::_0
                } else {
                    phases[best_end - best_len / 2]
                };
                // Publish and apply the tuned phase under the engine guard.
                // Otherwise a later re-program would revert it to the
                // configured default, and the final register write would happen
                // outside the lock.
                SETTINGS.with(|s| {
                    s.slots[idx].input_delay_phase = chosen;
                    s.slots[idx].dirty = true;
                });
                drop(lock_engine(slot_id(S)).await.map_err(MmcError::from)?);
            }
        }
        #[cfg(not(sdmmc_delay_phase_num_is_set))]
        {
            let _ = (hz, &mut op);
        }
        Ok(())
    }
}

/// Maps the engine's [`ResponseLen`] from the crate's typed response.
/// CMD12 (and SDIO abort) are stop/abort commands.
fn is_stop_or_abort(index: u8) -> bool {
    index == 12
}

/// Whether the controller should auto-issue CMD12 (STOP_TRANSMISSION) after the
/// data phase.
///
/// Auto-stop is only valid for the open-ended SD/MMC memory multi-block
/// transfers (CMD18 `READ_MULTIPLE_BLOCK` / CMD25 `WRITE_MULTIPLE_BLOCK`).
/// SDIO CMD53 (`IO_RW_EXTENDED`) carries its own block count in the command and
/// must NOT be followed by CMD12: the card would not respond to it, surfacing as
/// a spurious `ResponseTimeout` at the end of the data phase.
fn needs_auto_stop(index: u8, block_count: u32) -> bool {
    block_count > 1 && matches!(index, 18 | 25)
}

#[cfg(sdmmc_has_gpio_matrix)]
fn connect_bidir(
    pin: interconnect::OutputSignal<'_>,
    input: InputSignal,
    output: OutputSignal,
) -> PinGuard {
    pin.set_output_high(true);
    pin.apply_output_config(&OutputConfig::default().with_pull(Pull::Up));
    pin.set_output_enable(true);
    pin.set_input_enable(true);
    input.connect_to(&pin);
    interconnect::OutputSignal::connect_with_guard(pin, output)
}

/// Spins until `ready` holds, bounded by both a spin count and a wall-clock
/// limit.
fn poll_until(mut ready: impl FnMut() -> bool) -> Result<(), Error> {
    let start = Instant::now();
    const LIMIT: Duration = Duration::from_millis(4_000);
    for _ in 0..POLL_LIMIT {
        if ready() {
            return Ok(());
        }
        if start.elapsed() > LIMIT {
            break;
        }
    }
    Err(Error::Timeout)
}

fn poll_until_timeout(timeout: Duration, mut ready: impl FnMut() -> bool) -> Result<(), Error> {
    let start = Instant::now();
    while !ready() {
        if start.elapsed() > timeout {
            return Err(Error::Timeout);
        }
    }
    Ok(())
}

/// Spins until the CIU accepts the command (`start_cmd` self-clears).
fn wait_command_accepted() -> Result<(), Error> {
    let r = SDHOST::regs();
    for _ in 0..POLL_LIMIT {
        if !r.cmd().read().start_cmd().bit_is_set() {
            return Ok(());
        }
        // Hardware-locked error: clear and report.
        const HW_LOCKED: u32 = 1 << 12;
        if (r.rintsts().read().bits() & HW_LOCKED) != 0 {
            r.rintsts().write(|w| unsafe { w.bits(HW_LOCKED) });
            return Err(Error::Timeout);
        }
    }
    Err(Error::Timeout)
}

/// Masks interrupts, tears down the IDMAC and clears transfer state.
fn abort_transfer() {
    let r = SDHOST::regs();
    r.intmask().write(|w| unsafe { w.bits(idle_intmask()) });
    r.idinten().write(|w| unsafe { w.bits(0) });
    disable_idmac();
    let _ = reset_transfer();
    TRANSFER.with(|ts| *ts = TransferState::IDLE);
}

/// Awaits the terminal result the interrupt handler records.
#[must_use = "futures do nothing unless you `.await` or poll them"]
fn wait_result() -> impl Future<Output = Result<(), Error>> {
    poll_fn(|cx| {
        TRANSFER.with(|ts| match ts.result.take() {
            Some(res) => Poll::Ready(res),
            None => {
                ts.waker.register(cx.waker());
                Poll::Pending
            }
        })
    })
}

/// Waits for the card to release DAT0 after a write via the Busy Clear
/// Interrupt.
///
/// The controller only raises the BCI (which shares the SBE status bit) for
/// data-write commands, and only when generation is enabled in `cardthrctl`;
/// the bit is left enabled solely for the duration of the wait so it cannot
/// be mistaken for a start-bit error during a multi-block transfer.
async fn wait_busy_async() -> Result<(), Error> {
    let r = SDHOST::regs();

    // Fast path: the card may already be ready.
    if !r.status().read().data_busy().bit_is_set() {
        return Ok(());
    }

    // Enable Busy Clear Interrupt generation, then arm and unmask it.
    r.cardthrctl().modify(|_, w| w.cardclrinten().set_bit());
    TRANSFER.with(|ts| {
        *ts = TransferState {
            wait_busy: true,
            ..TransferState::IDLE
        };
    });
    r.rintsts().write(|w| unsafe { w.bits(EVT_SBE) });
    r.intmask()
        .write(|w| unsafe { w.bits(idle_intmask() | EVT_SBE) });

    // Close the arm race: if busy cleared between the check above and the
    // unmask, the rising edge is already gone, so bail out instead of
    // waiting for an interrupt that will never fire.
    let res = if !r.status().read().data_busy().bit_is_set() {
        TRANSFER.with(|ts| *ts = TransferState::IDLE);
        Ok(())
    } else {
        wait_result().await
    };

    // Restore: stop generating the BCI and re-mask the shared SBE bit.
    r.cardthrctl().modify(|_, w| w.cardclrinten().clear_bit());
    r.intmask().write(|w| unsafe { w.bits(idle_intmask()) });
    res
}

/// Polls DAT0 while the card signals busy (R1b).
///
/// Used after no-data commands (e.g. `CMD7`, `MMC_SWITCH`): the controller
/// does not generate a Busy Clear Interrupt for those, so polling is the
/// only option, mirroring ESP-IDF's `wait_for_busy_cleared`.
async fn wait_busy_poll() -> Result<(), Error> {
    let deadline = Instant::now() + BUSY_TIMEOUT;
    while SDHOST::regs().status().read().data_busy().bit_is_set() {
        let now = Instant::now();
        if now > deadline {
            return Err(Error::Timeout);
        }
        wait_until(now + BUSY_POLL_INTERVAL).await;
    }
    Ok(())
}

/// Reads response registers into spec word order (`words[3]` is the MSW).
fn read_response(resp_len: ResponseLen) -> [u32; 4] {
    let r = SDHOST::regs();
    match resp_len {
        ResponseLen::None => [0; 4],
        ResponseLen::Short => [r.resp0().read().bits(), 0, 0, 0],
        ResponseLen::Long => [
            r.resp0().read().bits(),
            r.resp1().read().bits(),
            r.resp2().read().bits(),
            r.resp3().read().bits(),
        ],
    }
}

/// Maps `rintsts` error bits to an [`Error`]; errors take priority.
fn map_rintsts(sts: u32) -> Result<(), Error> {
    if sts & EVT_HLE != 0 {
        return Err(Error::HardwareLocked);
    }
    if sts & EVT_RTO != 0 {
        return Err(Error::ResponseTimeout);
    }
    if sts & EVT_RCRC != 0 {
        return Err(Error::ResponseCrc);
    }
    if sts & EVT_RESP_ERR != 0 {
        return Err(Error::ResponseError);
    }
    if sts & (EVT_DTO | EVT_HTO) != 0 {
        return Err(Error::DataTimeout);
    }
    if sts & (EVT_DCRC | EVT_EBE) != 0 {
        return Err(Error::DataCrc);
    }
    if sts & EVT_SBE != 0 {
        return Err(Error::StartBitError);
    }
    if sts & EVT_FRUN != 0 {
        return Err(Error::FifoOverrun);
    }
    Ok(())
}

/// Polls DAT0 until the card releases the busy signal.
fn wait_busy_cleared() -> Result<(), Error> {
    poll_until(|| !SDHOST::regs().status().read().data_busy().bit_is_set())
}

/// Validates a buffer address for the SDMMC IDMAC and returns its DMA pointer.
///
/// The IDMAC reaches PSRAM only on chips with `sdmmc_psram_dma`.
fn dma_ptr(buf: DmaAlignedMut<'_, [u8]>) -> Result<u32, Error> {
    dma_ptr_from_raw(buf.as_ptr())
}

/// Validates a buffer address for the SDMMC IDMAC and returns its DMA pointer.
///
/// The IDMAC reaches PSRAM only on chips with `sdmmc_psram_dma`.
fn dma_ptr_ref(buf: DmaAlignedRef<'_, [u8]>) -> Result<u32, Error> {
    dma_ptr_from_raw(buf.as_ptr())
}

fn dma_ptr_from_raw(addr: *const u8) -> Result<u32, Error> {
    // Not in some weird region like flash or RTC memory.
    if crate::soc::is_valid_ram_address(addr as usize) {
        return Ok(addr as u32);
    }
    #[cfg(all(soc_has_psram, sdmmc_psram_dma))]
    if crate::soc::is_valid_psram_address(addr as usize) {
        return Ok(addr as u32);
    }

    Err(Error::BufferNotDmaCapable)
}

/// Waits for the command response then the data phase, refilling the ring.
fn run_data_phase(
    t: &mut Transfer,
    mut ring: DmaAlignedMut<'_, [Desc; RING_LEN]>,
    write: bool,
    auto_stop: bool,
) -> Result<(), Error> {
    let r = SDHOST::regs();
    let consume = EVT_CMD_DONE | EVT_RTO | EVT_RCRC | EVT_RESP_ERR | EVT_HLE;

    // Command response phase.
    let done = EVT_CMD_DONE | EVT_RTO | EVT_RCRC | EVT_RESP_ERR;
    let mut sts = 0;
    poll_until(|| {
        sts = r.rintsts().read().bits();
        sts & done != 0
    })?;
    map_rintsts(sts)?;
    r.rintsts().write(|w| unsafe { w.bits(consume) });

    // Data phase: wait for completion, refilling descriptors as the engine
    // frees them. No CPU-side iteration cap: a stalled card or host-side
    // FIFO starvation is terminated by the controller's data timeout
    // (DRTO/HTO), and a DMA fault by IDMAC FBE/DU, so the loop can only spin
    // while the transfer is genuinely making progress.
    let data_err = EVT_DCRC | EVT_DTO | EVT_HTO | EVT_SBE | EVT_EBE | EVT_FRUN;
    loop {
        let sts = r.rintsts().read().bits();
        if sts & data_err != 0 {
            map_rintsts(sts)?;
        }
        let id_sts = r.idsts().read();
        if id_sts.fbe().bit_is_set() || id_sts.du().bit_is_set() {
            return Err(Error::DmaError);
        }
        if t.remaining() > 0 {
            let free = free_descriptors(ring.reborrow(), t.next_desc);
            if free > 0 {
                fill_descriptors(ring.reborrow(), t, free);
                r.pldmnd().write(|w| unsafe { w.bits(1) });
            }
        }
        if sts & EVT_DATA_OVER != 0 {
            break;
        }
    }

    // Open-ended memory multi-block transfers append an auto-stop (CMD12);
    // wait for its completion. This follows DATA_OVER promptly, so a bounded
    // wait is fine, but a missing completion must be reported rather than
    // silently ignored. SDIO CMD53 sends no CMD12, so there is nothing to wait
    // for.
    if auto_stop {
        poll_until(|| r.rintsts().read().bits() & EVT_ACD != 0)?;
    }
    if write {
        wait_busy_cleared()?;
    }
    Ok(())
}

/// Counts descriptors the engine has released, starting at `next`.
fn free_descriptors(ring: DmaAlignedMut<'_, [Desc; RING_LEN]>, next: usize) -> usize {
    let mut count = 0;
    for i in 0..RING_LEN {
        let d = &ring[(next + i) % RING_LEN];
        if d.flags & DESC_OWN != 0 {
            break;
        }
        count += 1;
        if d.next == 0 {
            break;
        }
    }
    count
}

/// Fills up to `count` descriptors from the remaining transfer (shared
/// blocking/async refill; mirrors `sd_host_fill_dma_descriptors`).
fn fill_descriptors(mut ring: DmaAlignedMut<'_, [Desc; RING_LEN]>, t: &mut Transfer, count: usize) {
    for _ in 0..count {
        // Skip exhausted (or empty) segments to find the next bytes to link.
        while t.seg < t.segs.len() && t.segs[t.seg].1 == 0 {
            t.seg += 1;
        }
        if t.seg >= t.segs.len() {
            break;
        }

        let (ptr, rem) = t.segs[t.seg];
        let i = t.next_desc;
        let size = rem.min(DMA_MAX_BUF_LEN);
        // The transfer ends here only if this chunk drains the current segment
        // and no later segment still has data to link.
        let exhausts_seg = size == rem;
        let later_data = t.segs[t.seg + 1..].iter().any(|(_, len)| *len > 0);
        let last = exhausts_seg && !later_data;
        let next_ptr = if last {
            0
        } else {
            &ring[(i + 1) % RING_LEN] as *const Desc as u32
        };
        let first = ring[i].flags & DESC_FIRST;
        let d = &mut ring[i];
        d.flags = DESC_OWN | DESC_CHAINED | first | if last { DESC_LAST } else { 0 };
        d.sizes = ((size + 3) & !3) as u32;
        d.buf1 = ptr;
        d.next = next_ptr;
        t.segs[t.seg].0 = ptr + size as u32;
        t.segs[t.seg].1 = rem - size;
        t.next_desc = (i + 1) % RING_LEN;
    }

    #[cfg(soc_internal_memory_cached)]
    ring.writeback();
}

fn reset_transfer() -> Result<(), Error> {
    let r = SDHOST::regs();
    r.ctrl().modify(|_, w| w.fifo_reset().set_bit());
    let res = poll_until(|| !r.ctrl().read().fifo_reset().bit_is_set());

    r.rintsts()
        .write(|w| unsafe { w.bits(!(EVT_IO_SLOT0 | EVT_IO_SLOT1)) });
    r.idsts().write(|w| unsafe { w.bits(0xFFFF_FFFF) });

    res
}

/// Enables the IDMAC engine for a transfer and programs the descriptor base.
///
/// `BMOD.SWR` resets the IDMAC's internal registers (including `DBADDR`) on
/// this IP, so the descriptor base must be written *after* the reset,
/// matching the ordering ESP-IDF uses in `sdmmc_host_dma_prepare`.
fn enable_idmac(dbaddr: u32) {
    let r = SDHOST::regs();
    r.ctrl()
        .modify(|rd, w| unsafe { w.bits(rd.bits() | CTRL_DMA_ENABLE | CTRL_USE_INTERNAL_DMA) });
    r.bmod().modify(|_, w| w.swr().set_bit());
    r.idinten().write(|w| unsafe { w.bits(0) });
    r.dbaddr().write(|w| unsafe { w.bits(dbaddr) });
    r.bmod().modify(|_, w| {
        w.de().set_bit();
        w.fb().set_bit()
    });
}

/// Disables the IDMAC engine after a transfer.
fn disable_idmac() {
    let r = SDHOST::regs();
    r.ctrl()
        .modify(|rd, w| unsafe { w.bits(rd.bits() & !CTRL_USE_INTERNAL_DMA) });
    r.bmod().modify(|_, w| {
        w.de().clear_bit();
        w.fb().clear_bit()
    });
    r.ctrl().modify(|_, w| w.dma_reset().set_bit());
}

/// Rate of the clock source that feeds the module clock, before dividing.
fn source_hz(source: ClockSource) -> u32 {
    match source {
        #[cfg(esp32s31)]
        ClockSource::Mpll => crate::clock::ll::mpll_clk_frequency(),
        #[cfg(not(esp32s31))]
        ClockSource::Pll160m => 160_000_000,
        #[cfg(esp32p4)]
        ClockSource::SdioPll => 200_000_000,
        //#[cfg(esp32p4)]
        // ClockSource::Apll => unimplemented!(),
        #[cfg(not(esp32p4))]
        ClockSource::Xtal => 40_000_000,
    }
}

/// Module clock in Hz for a given source and divider.
fn module_hz(source: ClockSource, div: u8) -> u32 {
    source_hz(source) / (div as u32)
}

/// Computes the per-card divider for a target frequency.
///
/// `card_clk = module / (2 * div)`; `div == 0` bypasses the divider.
fn freq_to_card_div(module_hz: u32, target_hz: u32) -> u8 {
    if target_hz == 0 || module_hz <= target_hz {
        return 0;
    }
    let div = module_hz.div_ceil(2 * target_hz);
    div.clamp(1, 255) as u8
}

#[must_use = "futures do nothing unless you `.await` or poll them"]
struct WaitForInterruptFuture {
    slot: usize,
    bit: u32,
}

impl Future for WaitForInterruptFuture {
    type Output = ();
    fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
        // Register before consuming so an edge racing the check wakes us.
        SLOT_STATE[self.slot].io_waker.register(cx.waker());

        SDHOST::regs()
            .intmask()
            .modify(|rd, w| unsafe { w.bits(rd.bits() | self.bit) });

        if SLOT_STATE[self.slot]
            .io_pending
            .swap(false, Ordering::AcqRel)
        {
            Poll::Ready(())
        } else {
            Poll::Pending
        }
    }
}

impl Drop for WaitForInterruptFuture {
    fn drop(&mut self) {
        SDHOST::regs()
            .intmask()
            .modify(|rd, w| unsafe { w.bits(rd.bits() & !self.bit) });
    }
}
