//! Low-level register access for the CTU CAN FD core.
//!
//! Ported from ESP-IDF's [`twaifd_ll.h`](https://github.com/espressif/esp-idf/blob/96f54947e08c196cf71c0588243dfc8e33807acc/components/esp_hal_twai/esp32c5/include/hal/twaifd_ll.h).
//! "TRM" below means the ESP32-C5 TRM v1.1, chapter 38.

use embedded_can::{ExtendedId, Id, StandardId};
use esp_sync::raw::{RawLock, SingleCoreInterruptLock};

use crate::{pac::twai0::RegisterBlock, ram};

/// Words in a frame buffer: 1 format + 1 identifier + 2 timestamp + 16 data.
pub(super) const FRAME_WORDS: usize = 20;
/// Largest data length code of CAN FD.
pub(super) const MAX_DLC: u8 = 15;
/// Largest payload of a CAN FD frame, in bytes.
pub(super) const MAX_DATA_LEN: usize = 64;
/// Largest payload of a classic CAN frame, in bytes.
pub(super) const CLASSIC_MAX_DATA_LEN: usize = 8;

/// Mask of the 11-bit base identifier.
pub(super) const STD_ID_MASK: u32 = 0x0000_07FF;
/// Mask of the 29-bit extended identifier.
pub(super) const EXT_ID_MASK: u32 = 0x1FFF_FFFF;
/// Bit position of the base identifier inside the identifier word.
const IDENTIFIER_BASE_SHIFT: u32 = 18;

/// Largest value a register field of `width` bits can hold.
const fn field_max(width: u8) -> u8 {
    ((1u16 << width) - 1) as u8
}

/// Largest retransmission limit the 4-bit `RTRTH` field can hold.
pub const MAX_RETRANSMIT_LIMIT: u8 = field_max(4);

/// Largest TX buffer priority the 3-bit `TXTnP` fields can hold.
pub const MAX_TX_PRIORITY: u8 = field_max(3);

/// Hardware limits for one set of bit timing parameters.
///
/// The maxima are the register field widths from TRM 38.7; the minima come from
/// ESP-IDF's `twaifd_ll.h`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TimingLimits {
    /// Smallest value of each parameter, included.
    pub min: Timing,
    /// Largest value of each parameter, included.
    pub max: Timing,
}

/// Limits for the nominal (arbitration phase) bit timing.
pub const NOMINAL_TIMING_LIMITS: TimingLimits = TimingLimits {
    min: Timing {
        baud_rate_prescaler: 1,
        propagation_segment: 1,
        phase_segment_1: 0,
        phase_segment_2: 1,
        sync_jump_width: 1,
    },
    max: Timing {
        baud_rate_prescaler: 255,
        propagation_segment: 127,
        phase_segment_1: 63,
        phase_segment_2: 63,
        sync_jump_width: 31,
    },
};

/// Limits for the data phase bit timing.
pub const FD_TIMING_LIMITS: TimingLimits = TimingLimits {
    min: Timing {
        baud_rate_prescaler: 1,
        propagation_segment: 1,
        phase_segment_1: 0,
        phase_segment_2: 1,
        sync_jump_width: 1,
    },
    max: Timing {
        baud_rate_prescaler: 255,
        propagation_segment: 63,
        phase_segment_1: 31,
        phase_segment_2: 31,
        sync_jump_width: 31,
    },
};

/// Bit timing parameters for one phase (nominal or data).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Timing {
    /// Bit rate prescaler. Divides the function clock to produce the time quantum.
    pub baud_rate_prescaler: u8,
    /// Propagation segment, in time quanta.
    pub propagation_segment: u8,
    /// Phase segment 1, in time quanta.
    pub phase_segment_1: u8,
    /// Phase segment 2, in time quanta.
    pub phase_segment_2: u8,
    /// Synchronization jump width, in time quanta.
    pub sync_jump_width: u8,
}

impl Timing {
    /// Returns whether every parameter fits the given limits.
    ///
    /// Also checks the two constraints of TRM 38.3.7.7, which are expressed in
    /// system clock periods and therefore include the prescaler.
    pub const fn is_valid(&self, limits: &TimingLimits) -> bool {
        // Phase_Seg2 >= 2 minimal time quanta.
        if (self.baud_rate_prescaler as u32) * (self.phase_segment_2 as u32) < 2 {
            return false;
        }
        // Sync_Seg + Prop_Seg + Phase_Seg1 > 2 minimal time quanta.
        if (self.baud_rate_prescaler as u32)
            * (1 + self.propagation_segment as u32 + self.phase_segment_1 as u32)
            <= 2
        {
            return false;
        }

        let (min, max) = (&limits.min, &limits.max);
        self.baud_rate_prescaler >= min.baud_rate_prescaler
            && self.baud_rate_prescaler <= max.baud_rate_prescaler
            && self.propagation_segment >= min.propagation_segment
            && self.propagation_segment <= max.propagation_segment
            && self.phase_segment_1 >= min.phase_segment_1
            && self.phase_segment_1 <= max.phase_segment_1
            && self.phase_segment_2 >= min.phase_segment_2
            && self.phase_segment_2 <= max.phase_segment_2
            && self.sync_jump_width >= min.sync_jump_width
            && self.sync_jump_width <= max.sync_jump_width
    }

    /// Returns the total bit time in time quanta, including the sync segment.
    pub const fn total_quanta(&self) -> u32 {
        1 + self.propagation_segment as u32
            + self.phase_segment_1 as u32
            + self.phase_segment_2 as u32
    }

    /// Returns the bit rate in bits per second for a given function clock.
    pub const fn bit_rate(&self, clock_hz: u32) -> u32 {
        clock_hz / (self.baud_rate_prescaler as u32 * self.total_quanta())
    }

    /// Returns the sample point in per mille of the bit time.
    pub const fn sample_point_permille(&self) -> u32 {
        (1 + self.propagation_segment as u32 + self.phase_segment_1 as u32) * 1000
            / self.total_quanta()
    }
}

/// Source used to place the secondary sample point (TRM 38.3.7.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum SspSource {
    /// Measured transmitter delay plus the configured offset.
    MeasuredPlusOffset = 0,
    /// Secondary sampling is disabled.
    Disabled           = 1,
    /// The configured offset alone. Not used by the driver.
    #[allow(dead_code)]
    OffsetOnly         = 2,
}

/// State of a single TX buffer (TRM figure 38.3-8).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TxBufferState {
    /// The buffer is not implemented by this core.
    NotExist,
    /// Armed for transmission.
    Ready,
    /// Currently being transmitted.
    InProgress,
    /// Abort requested while a transmission was in progress.
    AbortInProgress,
    /// Last transmission succeeded.
    Ok,
    /// Last transmission failed.
    Failed,
    /// Last transmission was aborted.
    Aborted,
    /// Ready to be filled by software.
    Empty,
    /// Hardware reported a state this driver does not model.
    Unknown(u8),
}

impl TxBufferState {
    fn from_bits(bits: u8) -> Self {
        // Codes from TRM 38.22; ESP-IDF's header only names 0x4/0x6/0x7.
        match bits {
            0x0 => Self::NotExist,
            0x1 => Self::Ready,
            0x2 => Self::InProgress,
            0x3 => Self::AbortInProgress,
            0x4 => Self::Ok,
            0x6 => Self::Failed,
            0x7 => Self::Aborted,
            0x8 => Self::Empty,
            other => Self::Unknown(other),
        }
    }

    /// Returns whether software can write to a buffer in this state (TRM 38.3.8).
    pub fn is_writable(self) -> bool {
        matches!(self, Self::Empty | Self::Ok | Self::Failed | Self::Aborted)
    }
}

/// Fault confinement state (TRM 38.3.10).
///
/// The error warning limit is not a state of its own; see
/// [`super::CanFd::error_warning`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ErrorState {
    /// Takes part in the bus normally and signals errors actively.
    Active,
    /// Still communicates, but signals errors passively.
    Passive,
    /// Off the bus after TEC passed 255.
    BusOff,
}

/// Point in the frame at which a received frame is timestamped.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum TimestampPoint {
    /// Sixth bit of the end-of-frame field, when the frame becomes valid.
    EndOfFrame   = 0,
    /// Start-of-frame bit.
    StartOfFrame = 1,
}

/// Every bit of `MODE_SETTINGS` the driver configures, applied in one write.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub(super) struct ModeSettings {
    pub listen_only: bool,
    pub self_test: bool,
    pub loopback: bool,
    pub fd_enabled: bool,
    pub protocol_exception: bool,
    pub rx_auto_increment: bool,
    pub filters_enabled: bool,
    pub bus_off_tx_fail: bool,
    pub drop_request_frames: bool,
    pub time_triggered_tx: bool,
    /// Retransmission attempts, or `None` to retry forever.
    pub retransmit_limit: Option<u8>,
}

/// One of the three mask filter instances.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MaskFilter {
    /// Filter A.
    A,
    /// Filter B.
    B,
    /// Filter C.
    C,
}

/// One filter instance, as `FILTER_CONTROL` addresses it.
#[derive(Clone, Copy)]
pub(super) enum FilterSlot {
    Mask(MaskFilter),
    Range,
}

impl FilterSlot {
    /// Position of the four frame kind bits of this filter in `FILTER_CONTROL`.
    fn shift(self) -> u32 {
        match self {
            Self::Mask(MaskFilter::A) => 0,
            Self::Mask(MaskFilter::B) => 4,
            Self::Mask(MaskFilter::C) => 8,
            Self::Range => 12,
        }
    }

    /// Mask of the four frame kind bits of this filter in `FILTER_CONTROL`.
    fn kinds_mask(self) -> u32 {
        0xF << self.shift()
    }
}

/// Mask of the frame kind bits of all four filters: the lower half of
/// `FILTER_CONTROL`. The upper half is read-only status.
const ALL_KINDS_MASK: u32 = 0xFFFF;

/// Frame formats a filter accepts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FrameFormats {
    /// Classic CAN frames only.
    Classic,
    /// CAN FD frames only.
    Fd,
    /// Both classic CAN and CAN FD frames.
    #[default]
    Both,
}

/// Which kinds of frame a filter accepts, as the hardware encodes it.
///
/// A filter with none of these set is disabled (TRM 38.3.9.8).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct FrameKinds {
    classic_standard: bool,
    classic_extended: bool,
    fd_standard: bool,
    fd_extended: bool,
}

impl FrameKinds {
    /// Accepts every kind of frame.
    pub(super) const ALL: Self = Self {
        classic_standard: true,
        classic_extended: true,
        fd_standard: true,
        fd_extended: true,
    };

    /// Accepts the given frame formats, with identifiers of one format only.
    ///
    /// The identifier format decides between base and extended, and only
    /// classic and FD vary, as in ESP-IDF's
    /// [`twai_hal_configure_mask_filter`](https://github.com/espressif/esp-idf/blob/96f54947e08c196cf71c0588243dfc8e33807acc/components/esp_hal_twai/twai_hal_v2.c#L118-L131).
    pub(super) fn new(extended: bool, formats: FrameFormats) -> Self {
        let classic = formats != FrameFormats::Fd;
        let fd = formats != FrameFormats::Classic;
        Self {
            classic_standard: classic && !extended,
            classic_extended: classic && extended,
            fd_standard: fd && !extended,
            fd_extended: fd && extended,
        }
    }

    fn bits(self) -> u32 {
        (self.classic_standard as u32)
            | ((self.classic_extended as u32) << 1)
            | ((self.fd_standard as u32) << 2)
            | ((self.fd_extended as u32) << 3)
    }
}

/// Reason the core last flagged a bus error (TRM 38.3.13.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BusErrorKind {
    /// The transmitted bit did not match the bit sampled back.
    Bit,
    /// The frame's CRC did not match.
    Crc,
    /// A fixed-form field held an illegal value.
    Form,
    /// No node acknowledged the frame.
    Ack,
    /// A stuffing rule was violated.
    Stuff,
    /// Hardware reported a code this driver does not model.
    Unknown(u8),
}

/// Where in a frame the core last flagged an error (TRM 38.3.13.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ErrorPosition {
    /// Start of frame.
    StartOfFrame,
    /// Arbitration field.
    Arbitration,
    /// Control field.
    Control,
    /// Data field.
    Data,
    /// CRC field.
    Crc,
    /// CRC delimiter, ACK field or ACK delimiter.
    Ack,
    /// End-of-frame field.
    EndOfFrame,
    /// During an error frame.
    ErrorFrame,
    /// During an overload frame.
    OverloadFrame,
    /// Somewhere else. Also what the register reads out of reset.
    Other,
    /// Hardware reported a code this driver does not model.
    Unknown(u8),
}

/// Details of the last bus error the core captured.
///
/// The registers behind this are not cleared, so the value is only meaningful
/// after a bus error. Out of reset it reads as [`BusErrorKind::Bit`] at
/// [`ErrorPosition::Other`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ErrorCapture {
    /// What went wrong.
    pub kind: BusErrorKind,
    /// Where in the frame it happened.
    pub position: ErrorPosition,
}

/// The format and identifier fields of a frame to transmit.
#[derive(Debug, Clone, Copy)]
pub(super) struct FrameHeader {
    pub id: Id,
    pub request: bool,
    pub fd: bool,
    pub bit_rate_switch: bool,
    pub dlc: u8,
}

/// A frame in the layout the hardware TX and RX buffers use.
///
/// Word 0 is the format word, word 1 the identifier, words 2 and 3 the
/// timestamp, and words 4..20 the payload.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) struct FrameBuffer {
    words: [u32; FRAME_WORDS],
}

// The payload is viewed as bytes in place, which relies on the word layout
// matching the wire order.
const _: () = core::assert!(cfg!(target_endian = "little"));

impl FrameBuffer {
    const DATA_WORD_OFFSET: usize = 4;

    pub(super) const fn new() -> Self {
        Self {
            words: [0; FRAME_WORDS],
        }
    }

    pub(super) fn dlc(&self) -> u8 {
        (self.words[0] & 0xF) as u8
    }

    pub(super) fn is_request(&self) -> bool {
        self.words[0] & (1 << 5) != 0
    }

    pub(super) fn is_extended(&self) -> bool {
        self.words[0] & (1 << 6) != 0
    }

    pub(super) fn is_fd(&self) -> bool {
        self.words[0] & (1 << 7) != 0
    }

    pub(super) fn is_bit_rate_switched(&self) -> bool {
        self.words[0] & (1 << 9) != 0
    }

    pub(super) fn error_state_indicator(&self) -> bool {
        self.words[0] & (1 << 10) != 0
    }

    /// Number of words that follow word 0 for this frame.
    ///
    /// The RWCNT field. ESP-IDF's `twaifd_struct.h` mislabels it as a
    /// retransmission counter; its own RX loop uses it as a word count.
    fn word_count(&self) -> u8 {
        ((self.words[0] >> 11) & 0x1F) as u8
    }

    pub(super) fn id(&self) -> Id {
        if self.is_extended() {
            // Masked to the field width, so the value is always in range.
            Id::Extended(unsafe { ExtendedId::new_unchecked(self.words[1] & EXT_ID_MASK) })
        } else {
            let raw = (self.words[1] >> IDENTIFIER_BASE_SHIFT) & STD_ID_MASK;
            Id::Standard(unsafe { StandardId::new_unchecked(raw as u16) })
        }
    }

    pub(super) fn timestamp(&self) -> u64 {
        (self.words[2] as u64) | ((self.words[3] as u64) << 32)
    }

    /// Returns the payload length in bytes.
    ///
    /// Only CAN FD frames use the extended data length codes; a classic frame
    /// with a DLC above 8 still carries 8 bytes. A request frame carries none.
    pub(super) fn data_len(&self) -> usize {
        if self.is_request() {
            return 0;
        }
        let len = dlc_to_len(self.dlc()) as usize;
        if self.is_fd() {
            len
        } else {
            len.min(CLASSIC_MAX_DATA_LEN)
        }
    }

    /// Returns the payload length a request frame asks for, in bytes.
    pub(super) fn requested_len(&self) -> usize {
        (dlc_to_len(self.dlc()) as usize).min(CLASSIC_MAX_DATA_LEN)
    }

    /// Returns the payload.
    pub(super) fn data(&self) -> &[u8] {
        let words = &self.words[Self::DATA_WORD_OFFSET..];
        // Little-endian words hold the payload in wire order, checked above.
        let bytes =
            unsafe { core::slice::from_raw_parts(words.as_ptr().cast::<u8>(), words.len() * 4) };
        &bytes[..self.data_len()]
    }

    /// Builds a frame buffer ready to be written to a TX buffer.
    pub(super) fn build(header: FrameHeader, data: &[u8]) -> Self {
        debug_assert!(header.dlc <= MAX_DLC);
        debug_assert!(data.len() <= MAX_DATA_LEN);

        let mut frame = Self::new();

        let (id, extended) = match header.id {
            Id::Standard(id) => ((u32::from(id.as_raw())) << IDENTIFIER_BASE_SHIFT, false),
            Id::Extended(id) => (id.as_raw(), true),
        };

        frame.words[0] = (header.dlc as u32 & 0xF)
            | ((header.request as u32) << 5)
            | ((extended as u32) << 6)
            | ((header.fd as u32) << 7)
            | ((header.bit_rate_switch as u32) << 9);
        frame.words[1] = id;
        // Words 2 and 3 are the trigger time; zero transmits as soon as the
        // bus is idle (TRM 38.3.8.2).

        for (i, &byte) in data.iter().enumerate() {
            frame.words[Self::DATA_WORD_OFFSET + i / 4] |= (byte as u32) << (8 * (i % 4));
        }

        frame
    }
}

/// Converts a data length code to a payload length in bytes.
pub(super) const fn dlc_to_len(dlc: u8) -> u8 {
    match dlc {
        0..=8 => dlc,
        9..=12 => (dlc - 8) * 4 + 8,
        13 => 32,
        14 => 48,
        _ => 64,
    }
}

/// Converts a payload length in bytes to the smallest data length code that
/// can carry it.
pub(super) const fn len_to_dlc(len: u8) -> u8 {
    match len {
        0..=8 => len,
        9..=24 => (len - 8).div_ceil(4) + 8,
        25..=32 => (len - 24).div_ceil(8) + 12,
        33..=64 => (len - 32).div_ceil(16) + 13,
        _ => MAX_DLC,
    }
}

/// Register access for one CAN FD controller.
pub(super) struct Driver {
    regs: *const RegisterBlock,
}

// The pointer addresses a memory-mapped register block.
unsafe impl Send for Driver {}
unsafe impl Sync for Driver {}

impl Driver {
    pub(super) fn new(regs: *const RegisterBlock) -> Self {
        Self { regs }
    }

    fn r(&self) -> &RegisterBlock {
        unsafe { &*self.regs }
    }

    pub(super) fn device_id(&self) -> u16 {
        self.r().device_id_version().read().device_id().bits()
    }

    /// IP core version as `(major, minor)`.
    pub(super) fn version(&self) -> (u8, u8) {
        let r = self.r().device_id_version().read();
        (r.ver_major().bits(), r.ver_minor().bits())
    }

    /// Issues a soft reset. No wait is required afterwards (TRM 38.3.2).
    pub(super) fn reset(&self) {
        self.r().mode_settings().modify(|_, w| w.rst().set_bit());
    }

    pub(super) fn enable(&self, enable: bool) {
        self.r().mode_settings().modify(|_, w| w.ena().bit(enable));
    }

    pub(super) fn is_enabled(&self) -> bool {
        self.r().mode_settings().read().ena().bit_is_set()
    }

    /// Applies every mode setting in one write. Only valid while disabled.
    pub(super) fn apply_mode_settings(&self, settings: &ModeSettings) {
        debug_assert!(!self.is_enabled(), "mode may only change while disabled");

        self.r().mode_settings().modify(|_, w| {
            // Listen-only needs `rom` alongside `bmm`, and `acf` too on the
            // ESP32-C5 (errata 0v2 issue 5, esp-idf#17461).
            w.bmm().bit(settings.listen_only);
            w.rom().bit(settings.listen_only);
            w.acf().bit(cfg!(esp32c5) && settings.listen_only);
            w.stm().bit(settings.self_test);
            w.ilbp().bit(settings.loopback);
            w.fde().bit(settings.fd_enabled);
            w.pex().bit(settings.protocol_exception);
            w.rxbam().bit(settings.rx_auto_increment);
            w.afm().bit(settings.filters_enabled);
            w.tbfbo().bit(settings.bus_off_tx_fail);
            w.fdrf().bit(settings.drop_request_frames);
            w.tttm().bit(settings.time_triggered_tx);
            match settings.retransmit_limit {
                Some(limit) => {
                    w.rtrle().set_bit();
                    unsafe { w.rtrth().bits(limit) }
                }
                None => w.rtrle().clear_bit(),
            }
        });
    }

    pub(super) fn set_nominal_timing(&self, timing: &Timing) {
        self.r().btr().write(|w| unsafe {
            w.brp().bits(timing.baud_rate_prescaler);
            w.prop().bits(timing.propagation_segment);
            w.ph1().bits(timing.phase_segment_1);
            w.ph2().bits(timing.phase_segment_2);
            w.sjw().bits(timing.sync_jump_width)
        });
    }

    pub(super) fn set_fd_timing(&self, timing: &Timing) {
        self.r().btr_fd().write(|w| unsafe {
            w.brp_fd().bits(timing.baud_rate_prescaler);
            w.prop_fd().bits(timing.propagation_segment);
            w.ph1_fd().bits(timing.phase_segment_1);
            w.ph2_fd().bits(timing.phase_segment_2);
            w.sjw_fd().bits(timing.sync_jump_width)
        });
    }

    /// Places the secondary sample point. `offset` is in function clock cycles.
    pub(super) fn set_secondary_sample_point(&self, source: SspSource, offset: u8) {
        self.r().trv_delay_ssp_cfg().modify(|_, w| {
            match source {
                SspSource::MeasuredPlusOffset => w.ssp_src().measured_and_offset(),
                SspSource::Disabled => w.ssp_src().disabled(),
                SspSource::OffsetOnly => w.ssp_src().offset_only(),
            };
            unsafe { w.ssp_offset().bits(offset) }
        });
    }

    /// Transmitter delay measured by the hardware, in function clock cycles.
    pub(super) fn transmitter_delay(&self) -> u8 {
        self.r().trv_delay_ssp_cfg().read().trv_delay_value().bits()
    }

    pub(super) fn tx_buffer_count(&self) -> u8 {
        self.r()
            .tx_command_txtb_info()
            .read()
            .txt_buffer_count()
            .bits()
    }

    /// State of one TX buffer. `index` must be below [`Self::tx_buffer_count`].
    pub(super) fn tx_buffer_state(&self, index: u8) -> TxBufferState {
        debug_assert!(index < self.tx_buffer_count());

        let raw = self.r().tx_status().read().bits();
        TxBufferState::from_bits(((raw >> (4 * index as u32)) & 0xF) as u8)
    }

    /// Writes a frame into a TX buffer, which must be writable.
    pub(super) fn write_tx_buffer(&self, index: u8, frame: &FrameBuffer) {
        debug_assert!(index < 4, "the PAC models four TX buffers");
        let regs = self.r();
        for (i, &word) in frame.words.iter().enumerate() {
            match index {
                0 => regs.txtb1_data(i).write(|w| unsafe { w.data().bits(word) }),
                1 => regs.txtb2_data(i).write(|w| unsafe { w.data().bits(word) }),
                2 => regs.txtb3_data(i).write(|w| unsafe { w.data().bits(word) }),
                _ => regs.txtb4_data(i).write(|w| unsafe { w.data().bits(word) }),
            };
        }
    }

    pub(super) fn set_tx_ready(&self, index: u8) {
        self.tx_command(index, |w| w.txcr().set_bit());
    }

    pub(super) fn set_tx_abort(&self, index: u8) {
        self.tx_command(index, |w| w.txca().set_bit());
    }

    pub(super) fn set_tx_empty(&self, index: u8) {
        self.tx_command(index, |w| w.txce().set_bit());
    }

    fn tx_command<F>(&self, index: u8, cmd: F)
    where
        F: FnOnce(
            &mut crate::pac::twai0::tx_command_txtb_info::W,
        ) -> &mut crate::pac::twai0::tx_command_txtb_info::W,
    {
        self.r().tx_command_txtb_info().write(|w| {
            cmd(w);
            match index {
                0 => w.txb1().set_bit(),
                1 => w.txb2().set_bit(),
                2 => w.txb3().set_bit(),
                3 => w.txb4().set_bit(),
                4 => w.txb5().set_bit(),
                5 => w.txb6().set_bit(),
                6 => w.txb7().set_bit(),
                _ => w.txb8().set_bit(),
            }
        });
    }

    pub(super) fn set_tx_priority(&self, index: u8, priority: u8) {
        self.r().tx_priority().modify(|_, w| unsafe {
            match index {
                0 => w.txt1p().bits(priority),
                1 => w.txt2p().bits(priority),
                2 => w.txt3p().bits(priority),
                3 => w.txt4p().bits(priority),
                4 => w.txt5p().bits(priority),
                5 => w.txt6p().bits(priority),
                6 => w.txt7p().bits(priority),
                _ => w.txt8p().bits(priority),
            }
        });
    }

    /// Size of the RX buffer, in 32-bit words.
    pub(super) fn rx_buffer_size(&self) -> u16 {
        self.r().rx_mem_info().read().rx_buff_size().bits()
    }

    /// Free space in the RX buffer, in 32-bit words.
    pub(super) fn rx_free_words(&self) -> u16 {
        self.r().rx_mem_info().read().rx_free().bits()
    }

    pub(super) fn rx_frame_count(&self) -> u16 {
        self.r().rx_status_rx_settings().read().rxfrc().bits()
    }

    /// Whether the RX buffer has dropped a frame for lack of space (TRM 38.3.9.4).
    pub(super) fn rx_overrun(&self) -> bool {
        self.r().status().read().dor().bit_is_set()
    }

    /// Whether an error counter has reached the error warning limit.
    pub(super) fn error_warning(&self) -> bool {
        self.r().status().read().ewl().bit_is_set()
    }

    pub(super) fn set_timestamp_point(&self, point: TimestampPoint) {
        self.r().rx_status_rx_settings().modify(|_, w| {
            if point == TimestampPoint::StartOfFrame {
                w.rtsop().sof()
            } else {
                w.rtsop().eof()
            }
        });
    }

    /// Reads one frame out of the RX buffer. Requires RX auto-increment mode.
    pub(super) fn read_rx_frame(&self) -> FrameBuffer {
        let mut frame = FrameBuffer::new();
        let rx_data = self.r().rx_data();

        frame.words[0] = rx_data.read().bits();
        let remaining = (frame.word_count() as usize).min(FRAME_WORDS - 1);
        for word in frame.words[1..=remaining].iter_mut() {
            *word = rx_data.read().bits();
        }

        frame
    }

    pub(super) fn flush_rx(&self) {
        self.r().command().write(|w| w.rrb().set_bit());
    }

    pub(super) fn clear_overrun(&self) {
        self.r().command().write(|w| w.cdo().set_bit());
    }

    /// Requests error counter reset, which is how a bus-off node rejoins.
    ///
    /// TRM register 38.3 says this has no effect outside bus-off. Measured on an
    /// ESP32-C5, a request made while error-active is remembered and
    /// reintegrates the controller the next time it goes bus-off, so callers
    /// must check the state themselves.
    pub(super) fn request_bus_off_recovery(&self) {
        self.r().command().write(|w| w.ercrst().set_bit());
    }

    pub(super) fn reset_traffic_counters(&self) {
        self.r()
            .command()
            .write(|w| w.rxfcrst().set_bit().txfcrst().set_bit());
    }

    pub(super) fn rec(&self) -> u16 {
        self.r().rec_tec().read().rec_val().bits()
    }

    pub(super) fn tec(&self) -> u16 {
        self.r().rec_tec().read().tec_val().bits()
    }

    pub(super) fn error_state(&self) -> ErrorState {
        let r = self.r().ewl_erp_fault_state().read();
        // More than one bit can be set while a transition settles.
        if r.bof().bit_is_set() {
            ErrorState::BusOff
        } else if r.erp().bit_is_set() {
            ErrorState::Passive
        } else {
            ErrorState::Active
        }
    }

    /// Sets the error warning limit. Only writable in test mode (TRM 38.3.10).
    pub(super) fn set_error_warning_limit(&self, limit: u8) {
        debug_assert!(self.r().mode_settings().read().tstm().bit_is_set());
        self.r()
            .ewl_erp_fault_state()
            .modify(|_, w| unsafe { w.ew_limit().bits(limit) });
    }

    /// Enables test mode. Only valid while the controller is disabled.
    pub(super) fn enable_test_mode(&self, enable: bool) {
        debug_assert!(!self.is_enabled());
        self.r().mode_settings().modify(|_, w| w.tstm().bit(enable));
    }

    pub(super) fn enable_interrupts(&self, mask: u32) {
        self.r().int_ena_set().write(|w| unsafe { w.bits(mask) });
    }

    pub(super) fn disable_interrupts(&self, mask: u32) {
        self.r().int_ena_clr().write(|w| unsafe { w.bits(mask) });
    }

    pub(super) fn interrupt_status(&self) -> u32 {
        self.r().int_stat().read().bits()
    }

    pub(super) fn clear_interrupts(&self, mask: u32) {
        self.r().int_stat().write(|w| unsafe { w.bits(mask) });
    }

    pub(super) fn rx_traffic_counter(&self) -> u32 {
        self.r().rx_fr_ctr().read().val().bits()
    }

    pub(super) fn tx_traffic_counter(&self) -> u32 {
        self.r().tx_fr_ctr().read().tx_ctr_val().bits()
    }

    /// Gives a mask filter its identifier, its mask and the frame kinds it
    /// accepts.
    ///
    /// The identifier word holds a base identifier in bits 28..18 and an
    /// extended one in bits 28..0 (TRM 38.3.9.9).
    pub(super) fn set_mask_filter(
        &self,
        filter: MaskFilter,
        extended: bool,
        code: u32,
        mask: u32,
        kinds: FrameKinds,
    ) {
        let (code, mask) = if extended {
            (code & EXT_ID_MASK, mask & EXT_ID_MASK)
        } else {
            (
                (code & STD_ID_MASK) << IDENTIFIER_BASE_SHIFT,
                (mask & STD_ID_MASK) << IDENTIFIER_BASE_SHIFT,
            )
        };

        let r = self.r();
        let (mask_register, code_register) = match filter {
            MaskFilter::A => (r.filter_a_mask().as_ptr(), r.filter_a_val().as_ptr()),
            MaskFilter::B => (r.filter_b_mask().as_ptr(), r.filter_b_val().as_ptr()),
            MaskFilter::C => (r.filter_c_mask().as_ptr(), r.filter_c_val().as_ptr()),
        };
        let slot = FilterSlot::Mask(filter);
        self.change_filters(
            &[(mask_register, mask), (code_register, code)],
            slot.kinds_mask(),
            kinds.bits() << slot.shift(),
        );
    }

    /// Gives the range filter its bounds and the frame kinds it accepts.
    ///
    /// For a base identifier range the low 18 bits of the upper bound are set,
    /// so the whole base identifier is covered (TRM 38.3.9.10).
    pub(super) fn set_range_filter(&self, extended: bool, low: u32, high: u32, kinds: FrameKinds) {
        let (low, high) = if extended {
            (low & EXT_ID_MASK, high & EXT_ID_MASK)
        } else {
            (
                (low & STD_ID_MASK) << IDENTIFIER_BASE_SHIFT,
                ((high & STD_ID_MASK) << IDENTIFIER_BASE_SHIFT) | 0x3FFFF,
            )
        };

        let r = self.r();
        self.change_filters(
            &[
                (r.filter_ran_low().as_ptr(), low),
                (r.filter_ran_high().as_ptr(), high),
            ],
            FilterSlot::Range.kinds_mask(),
            kinds.bits() << FilterSlot::Range.shift(),
        );
    }

    /// Disables one filter and leaves the others alone.
    pub(super) fn disable_filter(&self, filter: FilterSlot) {
        self.change_filters(&[], filter.kinds_mask(), 0);
    }

    /// Makes filter A accept every frame and disables the other filters, which
    /// is the reset state of the filters.
    pub(super) fn accept_all(&self) {
        // A zero mask passes any identifier word, of either format.
        let r = self.r();
        self.change_filters(
            &[
                (r.filter_a_mask().as_ptr(), 0),
                (r.filter_a_val().as_ptr(), 0),
            ],
            ALL_KINDS_MASK,
            FrameKinds::ALL.bits() << FilterSlot::Mask(MaskFilter::A).shift(),
        );
    }

    /// Applies one change of the acceptance filters between two frames.
    ///
    /// `words` lists the identifier registers of the change with their new
    /// values. They are raw pointers so that the code that writes them, which
    /// runs from RAM, has no branch per filter. `kinds` then replaces the
    /// `kinds_mask` bits of `FILTER_CONTROL`. That register is the only record
    /// of the frame kinds, so the receiving half of a split driver and the
    /// driver itself change them the same way.
    ///
    /// The filters must not change while a frame is being received. The core
    /// evaluates them on every clock cycle, not once per frame, and the result
    /// gates each step of storing the frame in the RX buffer: its header at
    /// the end of the control field, each data word, and the commit in the end
    /// of frame field. A frame that passed when its header was stored and no
    /// longer passes before the commit stays in the buffer unfinished, and the
    /// data of the next frame that passes is appended to it.
    /// See <https://github.com/Logic-Design-Services/CTU-CAN-FD/blob/dd8eda9975b493c2162a78a239fce25bff9e5dfd/src/frame_filters/frame_filters.vhd#L418-L447>
    /// and <https://github.com/Logic-Design-Services/CTU-CAN-FD/blob/dd8eda9975b493c2162a78a239fce25bff9e5dfd/src/rx_buffer/rx_buffer_fsm.vhd#L219-L224>.
    ///
    /// ESP-IDF rules this out by refusing to change the filters of a node that
    /// is enabled.
    /// See <https://github.com/espressif/esp-idf/blob/4d80c1b29aeabc8e735ffc6e1be9bb23e95d1d5d/components/esp_driver_twai/esp_twai_onchip.c#L557>.
    ///
    /// This driver allows the change on the bus, for receivers whose filters
    /// follow an address that changes at runtime. So it waits until no frame is
    /// on the bus, and then writes every register of the change at once. The
    /// wait ends with the frame on the bus: no frame is longer than its format
    /// allows, and the controller is clocked for as long as the driver exists.
    fn change_filters(&self, words: &[(*mut u32, u32)], kinds_mask: u32, kinds: u32) {
        while !self.try_change_filters(words, kinds_mask, kinds) {
            core::hint::spin_loop();
        }
    }

    /// Applies the change of [`Self::change_filters`] unless a frame is on the
    /// bus, and returns whether it did.
    ///
    /// Once no frame is on the bus, the header of the next one is stored at
    /// least 16 bit times later: its start of frame bit, identifier and
    /// control field come first. The writes have to land within that time, so
    /// this runs from RAM with interrupts masked. Neither an interrupt nor a
    /// flash cache miss can then come between the check and the last write.
    #[ram]
    fn try_change_filters(&self, words: &[(*mut u32, u32)], kinds_mask: u32, kinds: u32) -> bool {
        // SAFETY: the token is returned below, before any other one is taken.
        let interrupts = unsafe { SingleCoreInterruptLock.enter() };

        let idle = !self.frame_on_bus();
        if idle {
            for &(register, value) in words {
                // SAFETY: the callers pass identifier registers of this controller, and every
                // value is valid for their 29 bits.
                unsafe { register.write_volatile(value) };
            }
            self.r()
                .filter_control_filter_status()
                .modify(|r, w| unsafe { w.bits(r.bits() & ALL_KINDS_MASK & !kinds_mask | kinds) });
        }

        // SAFETY: the token comes from the matching `enter` above.
        unsafe { SingleCoreInterruptLock.exit(interrupts) };
        idle
    }

    /// Whether the protocol state machine is inside a frame, anywhere from its
    /// start of frame bit to the last bit of its end of frame field (TRM
    /// 38.3.13.4).
    ///
    /// Between frames, in an error frame and while the controller is off the
    /// bus, none of these fields is active.
    #[inline(always)]
    fn frame_on_bus(&self) -> bool {
        let debug = self.r().debug().read();
        debug.pc_sof().bit()
            | debug.pc_arb().bit()
            | debug.pc_con().bit()
            | debug.pc_dat().bit()
            | debug.pc_stc().bit()
            | debug.pc_crc().bit()
            | debug.pc_crcd().bit()
            | debug.pc_ack().bit()
            | debug.pc_ackd().bit()
            | debug.pc_eof().bit()
    }

    pub(super) fn error_capture(&self) -> ErrorCapture {
        use crate::pac::twai0::err_capt_retr_ctr_alc_ts_info::{ERR_POS, ERR_TYPE};
        let r = self.r().err_capt_retr_ctr_alc_ts_info().read();
        let kind = match r.err_type().variant() {
            Some(ERR_TYPE::BitError) => BusErrorKind::Bit,
            Some(ERR_TYPE::CrcError) => BusErrorKind::Crc,
            Some(ERR_TYPE::FormError) => BusErrorKind::Form,
            Some(ERR_TYPE::AckError) => BusErrorKind::Ack,
            Some(ERR_TYPE::StuffError) => BusErrorKind::Stuff,
            None => BusErrorKind::Unknown(r.err_type().bits()),
        };
        let position = match r.err_pos().variant() {
            Some(ERR_POS::Sof) => ErrorPosition::StartOfFrame,
            Some(ERR_POS::Arbitration) => ErrorPosition::Arbitration,
            Some(ERR_POS::Control) => ErrorPosition::Control,
            Some(ERR_POS::Data) => ErrorPosition::Data,
            Some(ERR_POS::Crc) => ErrorPosition::Crc,
            Some(ERR_POS::Ack) => ErrorPosition::Ack,
            Some(ERR_POS::Eof) => ErrorPosition::EndOfFrame,
            Some(ERR_POS::ErrorFrame) => ErrorPosition::ErrorFrame,
            Some(ERR_POS::OverloadFrame) => ErrorPosition::OverloadFrame,
            Some(ERR_POS::Other) => ErrorPosition::Other,
            None => ErrorPosition::Unknown(r.err_pos().bits()),
        };
        ErrorCapture { kind, position }
    }

    pub(super) fn retransmit_count(&self) -> u8 {
        self.r()
            .err_capt_retr_ctr_alc_ts_info()
            .read()
            .retr_ctr_val()
            .bits()
    }

    pub(super) fn nominal_error_count(&self) -> u16 {
        self.r().err_norm_err_fd().read().err_norm_val().bits()
    }

    pub(super) fn fd_error_count(&self) -> u16 {
        self.r().err_norm_err_fd().read().err_fd_val().bits()
    }

    pub(super) fn timer_bit_width(&self) -> u8 {
        self.r()
            .err_capt_retr_ctr_alc_ts_info()
            .read()
            .ts_bits()
            .bits()
            + 1
    }

    pub(super) fn timer_enable_config_clock(&self, enable: bool) {
        self.r()
            .timer_clk_en()
            .modify(|_, w| w.clk_en().bit(enable));
    }

    pub(super) fn timer_enable(&self, enable: bool) {
        self.r().timer_cfg().modify(|_, w| w.timer_ce().bit(enable));
    }

    pub(super) fn timer_count_up(&self, up: bool) {
        self.r().timer_cfg().modify(|_, w| {
            if up {
                w.timer_up_dn().count_up()
            } else {
                w.timer_up_dn().count_down()
            }
        });
    }

    /// Sets the timer prescaler to `divider` function clock cycles per tick.
    ///
    /// TRM 38.13 describes `TIMER_STEP` as a count step; measured on an
    /// ESP32-C5 it is a divider of `TIMER_STEP + 1`.
    pub(super) fn timer_set_divider(&self, divider: u16) {
        debug_assert!(divider >= 1);
        self.r()
            .timer_cfg()
            .modify(|_, w| unsafe { w.timer_step().bits(divider - 1) });
    }

    pub(super) fn timer_clear(&self) {
        self.r().timer_cfg().modify(|_, w| w.timer_clr().set_bit());
    }

    /// Makes the counter free-running over its whole width (TRM 38.14 to 38.17).
    pub(super) fn timer_set_free_running(&self) {
        self.r()
            .timer_ld_val_l()
            .write(|w| unsafe { w.timer_ld_val_l().bits(0) });
        self.r()
            .timer_ld_val_h()
            .write(|w| unsafe { w.timer_ld_val_h().bits(0) });
        self.r()
            .timer_ct_val_l()
            .write(|w| unsafe { w.timer_ct_val_l().bits(u32::MAX) });
        self.r()
            .timer_ct_val_h()
            .write(|w| unsafe { w.timer_ct_val_h().bits(u32::MAX) });
    }

    pub(super) fn timer_count(&self) -> u64 {
        // Re-read the high word if the low word wrapped between the reads.
        loop {
            let high = self.r().timestamp_high().read().bits();
            let low = self.r().timestamp_low().read().bits();
            if self.r().timestamp_high().read().bits() == high {
                return ((high as u64) << 32) | low as u64;
            }
        }
    }
}
