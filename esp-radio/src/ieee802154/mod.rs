//! # Low-level [IEEE 802.15.4] driver
//!
//! Implements the PHY/MAC layers of the IEEE 802.15.4 protocol stack, and
//! supports sending and receiving of raw frames.
//!
//! This module is intended to be used to implement support for higher-level
//! communication protocols, for example [openthread].
//!
//! Note that this module requires the `unstable` feature on both `esp-radio`
//! and `esp-hal`.
//!
//! NOTE: Coexistence with Wi-Fi is currently not supported.
//!
//! [IEEE 802.15.4]: https://en.wikipedia.org/wiki/IEEE_802.15.4
//! [openthread]: https://github.com/esp-rs/openthread

#![allow(missing_docs)]

use byte::{BytesExt, TryRead};
use docsplay::Display;
use esp_hal::peripherals::IEEE802154;
use esp_phy::PhyClockGuard;
use esp_sync::NonReentrantMutex;
use ieee802154::mac::{self, FooterMode, FrameSerDesContext};

use self::{
    frame::{FRAME_SIZE, MAX_PSDU_SIZE, frame_is_security_enabled},
    pib::{CONFIG_IEEE802154_CCA_THRESHOLD, IEEE802154_FRAME_EXT_ADDR_SIZE},
    raw::*,
};
pub use self::{
    frame::{Frame, ReceivedFrame},
    pib::{CcaMode, PendingMode},
    raw::RawReceived,
};
mod frame;
mod hal;
mod pib;
mod raw;

/// IEEE 802.15.4 errors
#[derive(Display, Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub enum Ieee802154Error {
    /// The requested data is bigger than available range, and/or the offset is
    /// invalid.
    Incomplete,

    /// The requested data content is invalid.
    BadInput,

    /// The radio is in use by Wi-Fi.
    #[cfg(feature = "wifi")]
    InUse,
}

impl core::error::Error for Ieee802154Error {}

impl From<byte::Error> for Ieee802154Error {
    fn from(err: byte::Error) -> Self {
        match err {
            byte::Error::Incomplete | byte::Error::BadOffset(_) => Ieee802154Error::Incomplete,
            byte::Error::BadInput { .. } => Ieee802154Error::BadInput,
        }
    }
}

/// IEEE 802.15.4 driver configuration
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct Config {
    pub auto_ack_tx: bool,
    pub auto_ack_rx: bool,
    pub enhance_ack_tx: bool,
    pub promiscuous: bool,
    pub coordinator: bool,
    pub rx_when_idle: bool,
    /// Gives the PHY reference back while the radio sleeps.
    ///
    /// The radio sleeps after [`Ieee802154::sleep`], and also after every operation when
    /// `rx_when_idle` is false. With this option, the RF is then closed unless another radio still
    /// uses it, and the next `transmit` or `start_receive` opens it again. Off by default: a
    /// sleeping radio stops, but the RF stays on.
    pub modem_sleep: bool,
    pub txpower: i8,
    pub channel: u8,
    pub cca_threshold: i8,
    pub cca_mode: CcaMode,
    pub pan_id: Option<u16>,
    pub short_addr: Option<u16>,
    pub ext_addr: Option<u64>,
    pub rx_queue_size: usize,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            auto_ack_tx: Default::default(),
            auto_ack_rx: Default::default(),
            enhance_ack_tx: Default::default(),
            promiscuous: Default::default(),
            coordinator: Default::default(),
            rx_when_idle: Default::default(),
            modem_sleep: Default::default(),
            txpower: 20,
            channel: 15,
            cca_threshold: CONFIG_IEEE802154_CCA_THRESHOLD,
            cca_mode: CcaMode::Ed,
            pan_id: None,
            short_addr: None,
            ext_addr: None,
            rx_queue_size: 10,
        }
    }
}

/// The key and the address with which the hardware secures a transmitted frame.
///
/// See [`Ieee802154::transmit_raw_secured`].
#[derive(Clone, Copy)]
#[instability::unstable]
pub struct TransmitSecurity {
    /// The AES-128 key.
    pub key: [u8; 16],
    /// The extended address of the device that secures the frame. It is part of the CCM* nonce, so
    /// the receiver needs it to decrypt the frame.
    ///
    /// The address is in the nonce in big-endian byte order: `0x1122_3344_5566_7788` is the byte
    /// sequence `11 22 33 44 55 66 77 88`.
    pub ext_addr: u64,
}

// Implemented by hand to keep the key out of logs.
impl core::fmt::Debug for TransmitSecurity {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("TransmitSecurity")
            .field("ext_addr", &self.ext_addr)
            .finish_non_exhaustive()
    }
}

#[cfg(feature = "defmt")]
impl defmt::Format for TransmitSecurity {
    fn format(&self, f: defmt::Formatter<'_>) {
        defmt::write!(f, "TransmitSecurity {{ ext_addr: {}, .. }}", self.ext_addr)
    }
}

/// IEEE 802.15.4 driver
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct Ieee802154<'a> {
    _align: u32,
    transmit_buffer: [u8; FRAME_SIZE],
    // Fields drop in declaration order. The entropy count falls first, while the PHY is still
    // enabled.
    _entropy_source_guard: EntropySourceGuard,
    _radio_stop_guard: RadioStopGuard<'a>,
    _phy_clock_guard: PhyClockGuard<'a>,
    // This guard must come after the PHY guards so the PHY is torn down (which still needs the
    // modem clocks) before the clocks are gated off.
    _radio_clock_guard: RadioClockGuard,
    // Lets Wi-Fi start only once the radio is down.
    #[cfg(feature = "wifi")]
    _exclusive_radio_guard: crate::ExclusiveRadioGuard,
}

impl<'a> Ieee802154<'a> {
    /// Construct a new driver, enabling the IEEE 802.15.4 radio in the process
    ///
    /// NOTE: Coexistence with Wi-Fi is currently not supported.
    #[cfg_attr(
        any(feature = "wifi", feature = "ble"),
        doc = "
# Panics

Panics when the scheduler is not initialized."
    )]
    #[cfg_attr(
        feature = "wifi",
        doc = "\n# Errors\n\n[`Ieee802154Error::InUse`] when Wi-Fi is running."
    )]
    #[instability::unstable]
    pub fn new(radio: IEEE802154<'a>) -> Result<Self, Ieee802154Error> {
        #[cfg(feature = "wifi")]
        let _exclusive_radio_guard =
            crate::ExclusiveRadioGuard::try_new().ok_or(Ieee802154Error::InUse)?;

        let (_entropy_source_guard, _radio_stop_guard, _phy_clock_guard, _radio_clock_guard) =
            esp_ieee802154_enable(radio);
        Ok(Self {
            _align: 0,
            transmit_buffer: [0u8; FRAME_SIZE],
            _entropy_source_guard,
            _radio_stop_guard,
            _phy_clock_guard,
            _radio_clock_guard,
            #[cfg(feature = "wifi")]
            _exclusive_radio_guard,
        })
    }

    /// Set the configuration for the driver
    #[instability::unstable]
    pub fn set_config(&mut self, cfg: Config) {
        set_auto_ack_tx(cfg.auto_ack_tx);
        set_auto_ack_rx(cfg.auto_ack_rx);
        set_enhance_ack_tx(cfg.enhance_ack_tx);
        set_promiscuous(cfg.promiscuous);
        set_coordinator(cfg.coordinator);
        set_rx_when_idle(cfg.rx_when_idle);
        raw::set_modem_sleep(cfg.modem_sleep);
        set_tx_power(cfg.txpower);
        set_channel(cfg.channel);
        set_cca_threshold(cfg.cca_threshold);
        set_cca_mode(cfg.cca_mode);

        if let Some(pan_id) = cfg.pan_id {
            set_panid(0, pan_id);
        }

        if let Some(short_addr) = cfg.short_addr {
            set_short_address(0, short_addr);
        }

        if let Some(ext_addr) = cfg.ext_addr {
            let mut address = [0u8; IEEE802154_FRAME_EXT_ADDR_SIZE];
            address.copy_from_slice(&ext_addr.to_le_bytes());

            set_extended_address(0, address);
        }

        raw::set_queue_size(cfg.rx_queue_size);
    }

    /// Start receiving frames
    #[instability::unstable]
    pub fn start_receive(&mut self) {
        ieee802154_receive();
    }

    /// Put the radio to sleep: stop whatever it is doing and stop receiving frames.
    ///
    /// A transmission that is not complete fails, and the TX-failed callback is called. A frame
    /// that is being received is lost. A received frame whose ACK is being sent is delivered, but
    /// the ACK is not sent.
    ///
    /// `transmit` and `start_receive` wake the radio up, so with `rx_when_idle` set the radio
    /// receives again after the next `transmit`.
    ///
    /// While asleep, the radio does not keep the CPU clock at its configured frequency, so idle
    /// frequency scaling can lower it. With [`Config::modem_sleep`], the PHY reference is given
    /// back too, so the RF is closed unless another radio still uses it. The radio is then not a
    /// source of true random numbers.
    #[instability::unstable]
    pub fn sleep(&mut self) {
        ieee802154_sleep();
    }

    /// Return the raw data of a received frame
    #[instability::unstable]
    pub fn raw_received(&mut self) -> Option<RawReceived> {
        raw::ensure_receive_enabled();
        ieee802154_poll()
    }

    /// Get the ACK frame received in response to the last transmission.
    ///
    /// When a transmitted frame requires acknowledgment, the peer sends back
    /// an ACK frame. This method returns that ACK frame data, which includes
    /// the Frame Pending bit and other information needed by upper layers
    /// like OpenThread.
    ///
    /// Returns `None` if no ACK was received (frame didn't require ACK,
    /// ACK timed out, or no transmission has occurred).
    ///
    /// The ACK frame is cleared at the start of each new transmission.
    #[instability::unstable]
    pub fn get_ack_frame(&self) -> Option<RawReceived> {
        raw::get_ack_frame()
    }

    /// Get a received frame, if available
    #[instability::unstable]
    pub fn received(&mut self) -> Option<Result<ReceivedFrame, Ieee802154Error>> {
        raw::ensure_receive_enabled();
        if let Some(raw) = ieee802154_poll() {
            let maybe_decoded = if raw.data[0] as usize >= raw.data.len() {
                // try to decode up to data.len() - 1 (since we skip byte 0)
                mac::Frame::try_read(&raw.data[1..][..raw.data.len() - 1], FooterMode::Explicit)
            } else {
                mac::Frame::try_read(&raw.data[1..][..raw.data[0] as usize], FooterMode::Explicit)
            };

            let result = match maybe_decoded {
                Ok((decoded, _)) => {
                    // crc is not written to rx buffer
                    let rssi = if (raw.data[0] as usize >= raw.data.len()) || (raw.data[0] == 0) {
                        raw.data[raw.data.len() - 1] as i8
                    } else {
                        raw.data[raw.data[0] as usize - 1] as i8
                    };

                    Ok(ReceivedFrame {
                        frame: Frame {
                            header: decoded.header,
                            content: decoded.content,
                            payload: decoded.payload.to_vec(),
                            footer: decoded.footer,
                        },
                        channel: raw.channel,
                        rssi,
                        lqi: rssi_to_lqi(rssi),
                    })
                }
                Err(err) => Err(err.into()),
            };

            Some(result)
        } else {
            None
        }
    }

    /// Transmit a frame
    ///
    /// If `cca` is true, a Clear Channel Assessment is performed before
    /// transmitting. The transmission is aborted if the channel is busy.
    #[instability::unstable]
    pub fn transmit(&mut self, frame: &Frame, cca: bool) -> Result<(), Ieee802154Error> {
        let frm = mac::Frame {
            header: frame.header,
            content: frame.content,
            payload: &frame.payload,
            footer: frame.footer,
        };

        let mut offset = 1usize;
        self.transmit_buffer
            .write_with(
                &mut offset,
                frm,
                &mut FrameSerDesContext::no_security(FooterMode::Explicit),
            )
            .unwrap();
        self.transmit_buffer[0] = (offset - 1) as u8;

        ieee802154_transmit(self.transmit_buffer.as_ptr(), cca, None);

        Ok(())
    }

    /// Transmit a raw frame
    ///
    /// If `cca` is true, a Clear Channel Assessment is performed before
    /// transmitting. The transmission is aborted if the channel is busy.
    #[instability::unstable]
    pub fn transmit_raw(&mut self, frame: &[u8], cca: bool) -> Result<(), Ieee802154Error> {
        self.transmit_buffer[1..][..frame.len()].copy_from_slice(frame);
        self.transmit_buffer[0] = frame.len() as u8;

        ieee802154_transmit(self.transmit_buffer.as_ptr(), cca, None);

        Ok(())
    }

    /// Transmits a raw frame that the hardware secures with AES-CCM*.
    ///
    /// The hardware encrypts the payload and adds the message integrity code (MIC). It reads the
    /// security level and the frame counter from the auxiliary security header of the frame.
    /// The hardware does not decrypt received frames.
    ///
    /// `frame` contains, in this order:
    /// - The MAC header, with the Security Enabled bit set
    /// - The auxiliary security header
    /// - The payload, not encrypted
    /// - Space for the MIC: 4, 8, or 16 bytes, as the security level requires
    /// - Space for the frame check sequence: 2 bytes
    ///
    /// `payload_offset` is the index in `frame` of the first byte to encrypt. The hardware
    /// authenticates the bytes before it, but does not encrypt them.
    ///
    /// Do not use a frame counter value more than once with the same key and extended address.
    /// Otherwise, the encryption is not secure.
    ///
    /// If `cca` is true, the radio does a clear channel assessment (CCA) before the transmission.
    /// If the channel is busy, the radio does not transmit the frame.
    ///
    /// # Errors
    ///
    /// - [`Ieee802154Error::Incomplete`] when `frame` is longer than 127 bytes, or when
    ///   `payload_offset` is not in `frame`.
    /// - [`Ieee802154Error::BadInput`] when the Security Enabled bit is not set.
    #[instability::unstable]
    pub fn transmit_raw_secured(
        &mut self,
        frame: &[u8],
        payload_offset: usize,
        security: &TransmitSecurity,
        cca: bool,
    ) -> Result<(), Ieee802154Error> {
        if frame.len() > MAX_PSDU_SIZE || payload_offset >= frame.len() {
            return Err(Ieee802154Error::Incomplete);
        }
        if !frame_is_security_enabled(frame) {
            return Err(Ieee802154Error::BadInput);
        }

        self.transmit_buffer[1..][..frame.len()].copy_from_slice(frame);
        self.transmit_buffer[0] = frame.len() as u8;

        ieee802154_transmit(
            self.transmit_buffer.as_ptr(),
            cca,
            Some(TxSecurity {
                key: security.key,
                ext_addr: security.ext_addr.to_le_bytes(),
                payload_offset: payload_offset as u8,
            }),
        );

        Ok(())
    }

    /// Set the transmit done callback function.
    #[instability::unstable]
    pub fn set_tx_done_callback(&mut self, callback: &'a mut (dyn FnMut() + Send)) {
        CALLBACKS.with(|cbs| {
            let cb: &'static mut (dyn FnMut() + Send) = unsafe { core::mem::transmute(callback) };
            cbs.tx_done = Some(cb);
        });
    }

    /// Clear the transmit done callback function.
    #[instability::unstable]
    pub fn clear_tx_done_callback(&mut self) {
        CALLBACKS.with(|cbs| cbs.tx_done = None);
    }

    /// Set the receive available callback function.
    #[instability::unstable]
    pub fn set_rx_available_callback(&mut self, callback: &'a mut (dyn FnMut() + Send)) {
        CALLBACKS.with(|cbs| {
            let cb: &'static mut (dyn FnMut() + Send) = unsafe { core::mem::transmute(callback) };
            cbs.rx_available = Some(cb);
        });
    }

    /// Clear the receive available callback function.
    #[instability::unstable]
    pub fn clear_rx_available_callback(&mut self) {
        CALLBACKS.with(|cbs| cbs.rx_available = None);
    }

    /// Set the transmit done callback function.
    #[instability::unstable]
    pub fn set_tx_done_callback_fn(&mut self, callback: fn()) {
        CALLBACKS.with(|cbs| cbs.tx_done_fn = Some(callback));
    }

    /// Clear the transmit done callback function.
    #[instability::unstable]
    pub fn clear_tx_done_callback_fn(&mut self) {
        CALLBACKS.with(|cbs| cbs.tx_done_fn = None);
    }

    /// Set the receive available callback function.
    #[instability::unstable]
    pub fn set_rx_available_callback_fn(&mut self, callback: fn()) {
        CALLBACKS.with(|cbs| cbs.rx_available_fn = Some(callback));
    }

    /// Clear the receive available callback function.
    #[instability::unstable]
    pub fn clear_rx_available_callback_fn(&mut self) {
        CALLBACKS.with(|cbs| cbs.rx_available_fn = None);
    }

    /// Set the transmit failed callback function.
    #[instability::unstable]
    pub fn set_tx_failed_callback(&mut self, callback: &'a mut (dyn FnMut() + Send)) {
        CALLBACKS.with(|cbs| {
            let cb: &'static mut (dyn FnMut() + Send) = unsafe { core::mem::transmute(callback) };
            cbs.tx_failed = Some(cb);
        });
    }

    /// Clear the transmit failed callback function.
    #[instability::unstable]
    pub fn clear_tx_failed_callback(&mut self) {
        CALLBACKS.with(|cbs| cbs.tx_failed = None);
    }

    /// Set the transmit failed callback function pointer.
    #[instability::unstable]
    pub fn set_tx_failed_callback_fn(&mut self, callback: fn()) {
        CALLBACKS.with(|cbs| cbs.tx_failed_fn = Some(callback));
    }

    /// Clear the transmit failed callback function.
    #[instability::unstable]
    pub fn clear_tx_failed_callback_fn(&mut self) {
        CALLBACKS.with(|cbs| cbs.tx_failed_fn = None);
    }
}

impl Drop for Ieee802154<'_> {
    fn drop(&mut self) {
        self.clear_tx_done_callback();
        self.clear_tx_done_callback_fn();
        self.clear_rx_available_callback();
        self.clear_rx_available_callback_fn();
        self.clear_tx_failed_callback();
        self.clear_tx_failed_callback_fn();
    }
}

/// Convert from RSSI (Received Signal Strength Indicator) to LQI (Link Quality
/// Indication)
///
/// RSSI is a measure of incoherent (raw) RF power in a channel. LQI is a
/// cumulative value used in multi-hop networks to assess the cost of a link.
#[instability::unstable]
pub fn rssi_to_lqi(rssi: i8) -> u8 {
    if rssi < -80 {
        0
    } else if rssi > -30 {
        0xff
    } else {
        let lqi_convert = ((rssi as u32).wrapping_add(80)) * 255;
        (lqi_convert / 50) as u8
    }
}

struct Callbacks {
    tx_done: Option<&'static mut (dyn FnMut() + Send)>,
    rx_available: Option<&'static mut (dyn FnMut() + Send)>,
    tx_failed: Option<&'static mut (dyn FnMut() + Send)>,
    // TODO: remove these - Box<dyn FnMut> should be good enough
    tx_done_fn: Option<fn()>,
    rx_available_fn: Option<fn()>,
    tx_failed_fn: Option<fn()>,
}

impl Callbacks {
    fn call_tx_done(&mut self) {
        if let Some(cb) = self.tx_done.as_mut() {
            cb();
        }
        if let Some(cb) = self.tx_done_fn.as_mut() {
            cb();
        }
    }

    fn call_rx_available(&mut self) {
        if let Some(cb) = self.rx_available.as_mut() {
            cb();
        }
        if let Some(cb) = self.rx_available_fn.as_mut() {
            cb();
        }
    }

    fn call_tx_failed(&mut self) {
        if let Some(cb) = self.tx_failed.as_mut() {
            cb();
        }
        if let Some(cb) = self.tx_failed_fn.as_mut() {
            cb();
        }
    }
}

static CALLBACKS: NonReentrantMutex<Callbacks> = NonReentrantMutex::new(Callbacks {
    tx_done: None,
    rx_available: None,
    tx_failed: None,
    tx_done_fn: None,
    rx_available_fn: None,
    tx_failed_fn: None,
});

fn tx_done() {
    trace!("tx_done callback");

    CALLBACKS.with(|cbs| cbs.call_tx_done());
}

fn tx_failed() {
    trace!("tx_failed callback");

    CALLBACKS.with(|cbs| cbs.call_tx_failed());
}

fn rx_available() {
    trace!("rx available callback");

    CALLBACKS.with(|cbs| cbs.call_rx_available());
}
