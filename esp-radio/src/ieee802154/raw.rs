use alloc::collections::VecDeque as Queue;

use esp_hal::{clock::CpuFrequencyLock, handler, interrupt::Priority, peripherals::IEEE802154};
use esp_phy::{PhyClockGuard, PhyInitGuard};
use esp_sync::NonReentrantMutex;

use super::{
    frame::{
        FRAME_SIZE,
        FRAME_VERSION_1,
        FRAME_VERSION_2,
        frame_get_version,
        frame_is_ack_required,
    },
    hal::*,
    pib::*,
};
use crate::{
    radio_clocks::enable_ieee802154,
    sys::include::{
        ieee802154_coex_event_t,
        ieee802154_coex_event_t_IEEE802154_IDLE,
        ieee802154_coex_event_t_IEEE802154_LOW,
        ieee802154_coex_event_t_IEEE802154_MIDDLE,
    },
};

/// ACK receive timeout in microseconds (200ms), matching the C driver's
/// `receive_ack_timeout_timer_start(200000)`.
const ACK_TIMEOUT_US: u32 = 200_000;

static mut RX_BUFFER: [u8; FRAME_SIZE] = [0u8; FRAME_SIZE];

struct PendingTx {
    frame: *const u8,
    cca: bool,
    security: Option<TxSecurity>,
}

/// The security parameters of one transmission.
#[derive(Clone, Copy)]
pub struct TxSecurity {
    pub key: [u8; 16],
    /// Least significant byte first. A `u64` here adds padding to `STATE`.
    pub ext_addr: [u8; IEEE802154_FRAME_EXT_ADDR_SIZE],
    pub payload_offset: u8,
}

// Safety: PendingTx holds a raw pointer to a caller-managed buffer that remains
// valid for the lifetime of the pending operation (transmit_buffer in Ieee802154).
unsafe impl Send for PendingTx {}

struct IeeeState {
    state: Ieee802154State,
    rx_queue: Queue<RawReceived>,
    rx_queue_size: usize,
    pending_tx: Option<PendingTx>,
    /// Stores the last received ACK frame (populated during
    /// isr_handle_ack_rx_done and stop_rx_ack). Cleared at the start of
    /// each transmit.
    ack_frame: Option<RawReceived>,
    /// A received frame whose ACK is being sent. It is copied out of the single RX buffer as soon
    /// as it is received, but, only delivered (queued and notified) once the
    /// ACK is sent or aborted - see [`deliver_pending_rx`].
    pending_rx: Option<RawReceived>,
    /// Whether the PHY reference is given back while asleep (`Config::modem_sleep`).
    modem_sleep: bool,
    /// The driver's PHY reference. `None` while it is given back - the C driver's `s_rf_closed`.
    phy: Option<PhyInitGuard<'static>>,
    /// Keeps the CPU clock at its configured frequency, which the modem needs, while the radio is
    /// awake. `None` while asleep.
    cpu_frequency_lock: Option<CpuFrequencyLock>,
}

impl IeeeState {
    const fn new() -> Self {
        Self {
            state: Ieee802154State::Idle,
            rx_queue: Queue::new(),
            rx_queue_size: 10,
            pending_tx: None,
            ack_frame: None,
            pending_rx: None,
            modem_sleep: false,
            phy: None,
            cpu_frequency_lock: None,
        }
    }
}

static STATE: NonReentrantMutex<IeeeState> = NonReentrantMutex::new(IeeeState::new());

unsafe extern "C" {
    fn bt_bb_set_zb_tx_on_delay(time: u16); // from libbtbb.a

    fn esp_coex_ieee802154_ack_pti_set(event: ieee802154_coex_event_t); // from ???

    fn esp_coex_ieee802154_txrx_pti_set(event: ieee802154_coex_event_t); // from ???

    fn esp_coex_ieee802154_coex_break_notify(); // from coex lib
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Ieee802154State {
    Idle,
    Sleep,
    Receive,
    Transmit,
    TxAck,
    RxAck,
    TxEnhAck,
}

#[allow(unused)]
#[derive(Debug, Clone, Copy, PartialEq)]
enum Ieee802154TxRxScene {
    Idle,
    Tx,
    Rx,
    TxAt,
    RxAt,
}

/// A raw payload received on some channel
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct RawReceived {
    /// Payload
    pub data: [u8; FRAME_SIZE],
    /// Receiver channel
    pub channel: u8,
}

/// Releases what [`esp_ieee802154_enable`] took, in reverse order, when dropped: gates off the
/// 802.15.4 modem clocks, and lets go of the BT baseband and of the modem power domain - which
/// stay up for as long as another radio (BLE) holds them.
///
/// Must be dropped only after the PHY guards: PHY teardown still requires the
/// modem clocks.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(crate) struct RadioClockGuard;

impl Drop for RadioClockGuard {
    fn drop(&mut self) {
        enable_ieee802154(false);
        crate::btbb_disable();
        #[cfg(supports_modem_power_down)]
        crate::modem_power::stop(crate::modem_power::Radio::Ieee802154);
        crate::release_modem_domain();
    }
}

/// Counts the radio as a TRNG entropy source while the PHY is enabled.
///
/// Must be dropped before [`RadioStopGuard`]: the count must fall before the entropy source is
/// disabled.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(crate) struct EntropySourceGuard;

impl EntropySourceGuard {
    fn new() -> Self {
        // The PHY enables the high-speed ADC that feeds the RNG.
        #[cfg(rng_trng_supported)]
        unsafe {
            esp_hal::rng::TrngSource::increase_entropy_source_counter()
        };
        Self
    }
}

impl Drop for EntropySourceGuard {
    fn drop(&mut self) {
        #[cfg(rng_trng_supported)]
        esp_hal::rng::TrngSource::decrease_entropy_source_counter(unsafe {
            esp_hal::Internal::conjure()
        });
    }
}

/// Stops the radio and gives the PHY reference back when dropped - the C driver's
/// `esp_ieee802154_disable`.
///
/// The interrupt is disabled first, so that the handler cannot run `next_operation` on a radio
/// that is being stopped. The PHY reference has one owner, the driver state, and is given back
/// exactly once, whatever happened before.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(crate) struct RadioStopGuard<'a> {
    radio: IEEE802154<'a>,
}

impl Drop for RadioStopGuard<'_> {
    fn drop(&mut self) {
        // The driver may be dropped on another core than the one it was created on.
        self.radio.disable_mac_interrupt_on_all_cores();

        let phy = STATE.with(|state| {
            sleep_inner(state);
            // Nothing handles these any more, and the next driver instance should not find them.
            clear_events(Event::mask());
            state.phy.take()
        });
        drop(phy);
    }
}

pub(crate) fn esp_ieee802154_enable<'a>(
    radio: IEEE802154<'a>,
) -> (
    EntropySourceGuard,
    RadioStopGuard<'a>,
    PhyClockGuard<'a>,
    RadioClockGuard,
) {
    // The modem power domain (and, with it, the modem reset) and the BT baseband are shared with
    // BLE: taken here so that a BLE controller created later does not reset the MAC configured
    // below, and so that the baseband is initialized once, by whichever radio comes first.
    crate::acquire_modem_domain();
    #[cfg(supports_modem_power_down)]
    crate::modem_power::start(crate::modem_power::Radio::Ieee802154);
    let phy_clock_guard = esp_phy::enable_phy_clock();
    enable_ieee802154(true);

    let phy = esp_phy::enable_phy();
    // Whatever a previous driver instance left behind is of no use: start over, holding the PHY.
    STATE.with(|state| {
        *state = IeeeState::new();
        state.phy = Some(phy);
        // The radio starts out idle, not asleep.
        wake(state);
    });
    let entropy_source_guard = EntropySourceGuard::new();

    crate::btbb_enable();
    ieee802154_mac_init(&radio);

    info!("date={:x}", mac_date());
    (
        entropy_source_guard,
        RadioStopGuard { radio },
        phy_clock_guard,
        RadioClockGuard,
    )
}

fn ieee802154_mac_init(radio: &IEEE802154<'_>) {
    #[cfg(soc_has_wifi)]
    unsafe {
        unsafe extern "C" {
            static mut coex_pti_tab_ptr: u32;
            static coex_pti_tab: u8;
        }

        // Manually set `coex_pti_tab_ptr` pointing to `coex_pti_tab`
        core::ptr::addr_of_mut!(coex_pti_tab_ptr).write_volatile(&coex_pti_tab as *const _ as u32);
    }

    ieee802154_pib_init();

    enable_events(Event::mask());
    disable_events(Event::Timer0Overflow | Event::Timer1Overflow);

    enable_tx_abort_events(
        TxAbortReason::RxAckTimeout
            | TxAbortReason::TxCoexBreak
            | TxAbortReason::TxSecurityError
            | TxAbortReason::CcaFailed
            | TxAbortReason::CcaBusy,
    );
    enable_rx_abort_events(RxAbortReason::TxAckTimeout | RxAbortReason::TxAckCoexBreak);

    set_ed_sample_mode(EdSampleMode::Avg);

    unsafe { esp_coex_ieee802154_ack_pti_set(ieee802154_coex_event_t_IEEE802154_MIDDLE) };
    ieee802154_set_txrx_pti(Ieee802154TxRxScene::Idle);

    unsafe {
        bt_bb_set_zb_tx_on_delay(50); // set tx on delay for libbtbb.a
    }
    set_rx_on_delay(50);

    // memset(s_rx_frame, 0, sizeof(s_rx_frame));
    // s_ieee802154_state = IEEE802154_STATE_IDLE;

    radio.bind_mac_interrupt(zb_mac_handler);
}

fn ieee802154_set_txrx_pti(txrx_scene: Ieee802154TxRxScene) {
    match txrx_scene {
        Ieee802154TxRxScene::Idle => {
            unsafe { esp_coex_ieee802154_txrx_pti_set(ieee802154_coex_event_t_IEEE802154_IDLE) };
        }
        Ieee802154TxRxScene::Tx | Ieee802154TxRxScene::Rx => {
            unsafe { esp_coex_ieee802154_txrx_pti_set(ieee802154_coex_event_t_IEEE802154_LOW) };
        }
        Ieee802154TxRxScene::TxAt | Ieee802154TxRxScene::RxAt => {
            unsafe { esp_coex_ieee802154_txrx_pti_set(ieee802154_coex_event_t_IEEE802154_MIDDLE) };
        }
    }
}

fn tx_init(state: &mut IeeeState, frame: *const u8, security: Option<TxSecurity>) {
    stop_current_operation_inner(state);

    ieee802154_pib_update();

    // The previous operation is stopped, so the key of a frame on the air cannot change.
    if let Some(TxSecurity {
        key,
        ext_addr,
        payload_offset,
    }) = security
    {
        set_security_ext_addr(&ext_addr);
        set_security_key(&key);
        set_security_payload_offset(payload_offset);
    }
    set_transmit_security(security.is_some());

    state.ack_frame = None;

    set_tx_addr(frame);

    if frame_is_ack_required(unsafe { core::slice::from_raw_parts(frame.add(1), *frame as usize) })
    {
        // set rx pointer for ack frame
        set_next_rx_buffer();
    }
}

pub(crate) fn set_queue_size(rx_queue_size: usize) {
    STATE.with(|state| {
        state.rx_queue_size = rx_queue_size;
    });
}

/// Pointer to the current TX frame (stored for ACK handling)
static mut TX_FRAME: *const u8 = core::ptr::null();

pub fn ieee802154_transmit(frame: *const u8, cca: bool, security: Option<TxSecurity>) -> i32 {
    STATE.with(|state| {
        wake(state);

        // TX deferral: don't abort in-flight frame reception or ACK transmission.
        // Matches the C driver's ieee802154_transmit() which defers to pending_tx.
        if state.state == Ieee802154State::TxAck
            || state.state == Ieee802154State::TxEnhAck
            || (state.state == Ieee802154State::Receive && is_current_rx_frame())
        {
            // Defer: store pending TX and enable all RX abort events so we
            // know when the current operation finishes.
            state.pending_tx = Some(PendingTx {
                frame,
                cca,
                security,
            });
            enable_rx_abort_events(RxAbortReason::all());
            return;
        }

        state.pending_tx = None;
        transmit_internal(state, frame, cca, security);
    });

    0 // ESP_OK
}

fn transmit_internal(
    state: &mut IeeeState,
    frame: *const u8,
    cca: bool,
    security: Option<TxSecurity>,
) {
    unsafe { TX_FRAME = frame };

    tx_init(state, frame, security);

    ieee802154_set_txrx_pti(Ieee802154TxRxScene::Tx);

    if cca {
        set_cmd(Command::CcaTxStart);
    } else {
        set_cmd(Command::TxStart);
    }
    state.state = Ieee802154State::Transmit;
}

pub fn ieee802154_receive() -> i32 {
    STATE.with(|state| {
        wake(state);

        if state.state == Ieee802154State::Receive || state.state == Ieee802154State::TxAck {
            // already in rx or tx_ack state, don't abort current operation
            return;
        }

        rx_init(state);
        enable_rx();

        state.state = Ieee802154State::Receive;
    });

    0 // ESP-OK
}

/// Stops the current operation, whatever it is, and puts the radio to sleep - the C driver's
/// `ieee802154_sleep`.
///
/// As there, the operation is stopped even with a frame on the air: a frame being received is
/// lost, the ACK of a received frame is aborted (the frame itself is delivered), and a
/// transmission fails. The CPU frequency lock is released. With modem sleep on, the PHY reference
/// is given back too, so the RF is closed unless another radio still uses it.
pub fn ieee802154_sleep() -> i32 {
    STATE.with(sleep_inner);

    0 // ESP-OK
}

fn sleep_inner(state: &mut IeeeState) {
    if state.state == Ieee802154State::Sleep {
        return;
    }

    stop_current_operation_inner(state);

    if state.pending_tx.take().is_some() {
        restore_rx_abort_events();
        super::tx_failed();
    }

    state.state = Ieee802154State::Sleep;
    state.cpu_frequency_lock = None;

    if state.modem_sleep {
        rf_disable(state);
    }
}

/// Takes back what the radio gives up while asleep: the CPU frequency lock, and the PHY reference
/// if modem sleep gave it back.
fn wake(state: &mut IeeeState) {
    rf_enable(state);

    if cfg!(ieee802154_requires_fast_cpu) && state.cpu_frequency_lock.is_none() {
        state.cpu_frequency_lock = Some(CpuFrequencyLock::new());
    }
}

/// Takes the PHY reference back - the C driver's `ieee802154_rf_enable`.
fn rf_enable(state: &mut IeeeState) {
    if state.phy.is_none() {
        state.phy = Some(esp_phy::enable_phy());
    }
}

/// Gives the PHY reference back - the C driver's `ieee802154_rf_disable`.
fn rf_disable(state: &mut IeeeState) {
    state.phy = None;
}

pub fn ieee802154_poll() -> Option<RawReceived> {
    STATE.with(|state| state.rx_queue.pop_front())
}

/// Get the ACK frame received in response to the last transmission.
/// Returns `None` if no ACK was received (e.g., frame didn't require ACK,
/// or ACK was not received before timeout).
/// The C driver passes this via `esp_ieee802154_transmit_done(frame, ack, ack_info)`.
pub fn get_ack_frame() -> Option<RawReceived> {
    STATE.with(|state| state.ack_frame)
}

fn rx_init(state: &mut IeeeState) {
    stop_current_operation_inner(state);
    ieee802154_pib_update();
}

fn enable_rx() {
    set_next_rx_buffer();
    ieee802154_set_txrx_pti(Ieee802154TxRxScene::Rx);

    set_cmd(Command::RxStart);

    // ieee802154_state = IEEE802154_STATE_RX;
}

fn stop_current_operation_inner(state: &mut IeeeState) {
    event_end_process();
    match state.state {
        Ieee802154State::Idle => {
            set_cmd(Command::Stop);
        }
        Ieee802154State::Sleep => {
            // Do nothing
        }
        Ieee802154State::Receive => {
            stop_rx(state);
        }
        Ieee802154State::TxAck => {
            stop_tx_ack(state);
        }
        Ieee802154State::Transmit | Ieee802154State::TxEnhAck => {
            stop_tx(state);
        }
        Ieee802154State::RxAck => {
            stop_rx_ack(state);
        }
    }
}

fn stop_rx(state: &mut IeeeState) {
    set_cmd(Command::Stop);

    let evts = events();
    if evts & Event::RxDone != 0 {
        receive_done(state);
    }

    clear_events(Event::RxDone | Event::RxAbort | Event::RxSfdDone);
}

fn stop_tx_ack(state: &mut IeeeState) {
    set_cmd(Command::Stop);

    // The ACK is aborted, but the frame it acknowledges was received: deliver it.
    deliver_pending_rx(state);

    clear_events(Event::AckTxDone | Event::RxAbort | Event::TxSfdDone);
}

fn stop_tx(state: &mut IeeeState) {
    set_cmd(Command::Stop);

    let evts = events();

    if state.state == Ieee802154State::TxEnhAck {
        // If the current operation is sending an Enh-Ack, deliver the frame it acknowledges.
        deliver_pending_rx(state);
        clear_events(Event::AckTxDone as u16);
    } else if (evts & Event::TxDone != 0)
        && (!frame_is_ack_required(unsafe {
            core::slice::from_raw_parts(TX_FRAME.add(1), *TX_FRAME as usize)
        }) || !rx_auto_ack())
    {
        // tx is done, no ack needed
        super::tx_done();
    } else {
        super::tx_failed();
    }

    clear_events(Event::TxDone | Event::TxAbort | Event::TxSfdDone);
}

fn stop_rx_ack(state: &mut IeeeState) {
    set_cmd(Command::Stop);

    let evts = events();

    timer0_stop();
    disable_events(Event::Timer0Overflow as u16);

    if evts & Event::AckRxDone != 0 {
        // Capture the received ACK frame
        state.ack_frame = Some(RawReceived {
            data: unsafe { RX_BUFFER },
            channel: freq_to_channel(freq()),
        });
        super::tx_done();
    } else {
        super::tx_failed();
    }

    clear_events(Event::AckRxDone | Event::RxSfdDone | Event::TxAbort);
}

/// Copies the frame out of the RX buffer.
fn rx_buffer_frame() -> RawReceived {
    RawReceived {
        data: unsafe { RX_BUFFER },
        channel: freq_to_channel(freq()),
    }
}

/// Delivers the frame in the RX buffer - the C driver's `ieee802154_receive_done`.
fn receive_done(state: &mut IeeeState) {
    deliver(state, rx_buffer_frame());
}

/// Delivers the frame whose ACK was being sent, if any, once that ACK is sent or aborted.
fn deliver_pending_rx(state: &mut IeeeState) {
    if let Some(frame) = state.pending_rx.take() {
        deliver(state, frame);
    }
}

/// Queues a received frame, and notifies the upper layer.
///
/// A frame is visible to [`ieee802154_poll`] only from here on,
/// so the upper layer never sees a frame whose ACK is still being sent.
fn deliver(state: &mut IeeeState, frame: RawReceived) {
    if state.rx_queue.len() < state.rx_queue_size {
        state.rx_queue.push_back(frame);
    } else {
        warn!("Receive queue full");
    }

    super::rx_available();
}

fn set_next_rx_buffer() {
    set_rx_addr(core::ptr::addr_of_mut!(RX_BUFFER).cast());
}

pub fn set_promiscuous(enable: bool) {
    ieee802154_pib_set_promiscuous(enable);
}

pub fn set_auto_ack_tx(enable: bool) {
    ieee802154_pib_set_auto_ack_tx(enable);
}

pub fn set_auto_ack_rx(enable: bool) {
    ieee802154_pib_set_auto_ack_rx(enable);
}

pub fn set_enhance_ack_tx(enable: bool) {
    ieee802154_pib_set_enhance_ack_tx(enable);
}

pub fn set_coordinator(enable: bool) {
    ieee802154_pib_set_coordinator(enable);
}

pub fn set_rx_when_idle(enable: bool) {
    ieee802154_pib_set_rx_when_idle(enable);
}

/// Sets whether the PHY reference is given back while asleep. Applies at once if the radio is
/// asleep.
pub fn set_modem_sleep(enable: bool) {
    STATE.with(|state| {
        state.modem_sleep = enable;

        if state.state == Ieee802154State::Sleep {
            if enable {
                rf_disable(state);
            } else {
                rf_enable(state);
            }
        }
    });
}

pub fn set_tx_power(power: i8) {
    ieee802154_pib_set_tx_power(power);
}

pub fn set_channel(channel: u8) {
    ieee802154_pib_set_channel(channel);
}

#[allow(unused)]
pub fn set_pending_mode(mode: PendingMode) {
    ieee802154_pib_set_pending_mode(mode);
}

#[allow(unused)]
pub fn set_multipan_enable(mask: u8) {
    set_multipan_enable_mask(mask);
}

pub fn set_short_address(index: u8, address: u16) {
    ieee802154_pib_set_short_address(index, address);
}

pub fn set_extended_address(index: u8, address: [u8; IEEE802154_FRAME_EXT_ADDR_SIZE]) {
    ieee802154_pib_set_extended_address(index, address);
}

pub fn set_cca_threshold(cca_threshold: i8) {
    ieee802154_pib_set_cca_threshold(cca_threshold);
}

pub fn set_cca_mode(mode: CcaMode) {
    ieee802154_pib_set_cca_mode(mode);
}

pub fn set_panid(index: u8, id: u16) {
    ieee802154_pib_set_panid(index, id);
}

/// Stop timers and clear security at the start of event processing,
/// matching C driver 5.5.2's event_end_process.
#[inline(always)]
fn event_end_process() {
    set_transmit_security(false);
    timer0_stop();
    // timer1 is not currently used; would be stopped here if we add timed TX/RX
}

fn next_operation_inner(state: &mut IeeeState) {
    // Set state to Idle before dispatching the next operation.
    // This prevents stop_current_operation_inner (called from tx_init)
    // from seeing a stale TxAck state and stopping an ACK that is
    // already done.
    state.state = Ieee802154State::Idle;

    if let Some(pending) = state.pending_tx.take() {
        restore_rx_abort_events();
        transmit_internal(state, pending.frame, pending.cca, pending.security);
    } else if ieee802154_pib_get_rx_when_idle() {
        enable_rx();
        state.state = Ieee802154State::Receive;
    } else {
        sleep_inner(state);
    }
}

/// Restores the RX abort events that a deferred transmission enabled.
fn restore_rx_abort_events() {
    disable_rx_abort_events(RxAbortReason::all());
    enable_rx_abort_events(RxAbortReason::TxAckTimeout | RxAbortReason::TxAckCoexBreak);
    // Clear any stale RX abort events created during deferral
    clear_events(Event::RxAbort as u16);
}

fn next_operation() {
    STATE.with(next_operation_inner);
}

// FIXME: we shouldn't need this - we need to re-align the original driver with our port
pub(crate) fn ensure_receive_enabled() {
    // shouldn't be necessary but avoids a problem with rx stopping
    // unexpectedly when used together with BLE
    STATE.with(|state| {
        if state.state == Ieee802154State::Receive {
            set_cmd(Command::RxStart);
        }
    });
}

#[handler(priority = Priority::Priority1)]
fn zb_mac_handler() {
    trace!("ZB_MAC interrupt");

    let events = events();
    let rx_abort_reason = get_rx_abort_reason();
    let tx_abort_reason = get_tx_abort_reason();

    clear_events(events);

    trace!("events = {:032b}", events);

    let mut needs_next_operation = false;

    // First phase RX abort processing (handles RX-state aborts)
    if events & Event::RxAbort != 0 {
        trace!("RxAbort phase 1");
        isr_handle_rx_phase_rx_abort(rx_abort_reason, &mut needs_next_operation);
    }

    if events & Event::RxSfdDone != 0 {
        trace!("rx sfd done");
    }

    if events & Event::TxSfdDone != 0 {
        trace!("tx sfd done");
    }

    if events & Event::TxDone != 0 {
        trace!("tx done");
        isr_handle_tx_done(&mut needs_next_operation);
    }

    if events & Event::RxDone != 0 {
        trace!("rx done");
        isr_handle_rx_done(&mut needs_next_operation);
    }

    if events & Event::AckTxDone != 0 {
        trace!("AckTxDone");
        isr_handle_ack_tx_done(&mut needs_next_operation);
    }

    if events & Event::AckRxDone != 0 {
        trace!("AckRxDone");
        isr_handle_ack_rx_done(&mut needs_next_operation);
    }

    // Second phase RX abort processing (handles TX-ACK-state aborts)
    if events & Event::RxAbort != 0 {
        trace!("RxAbort phase 2");
        isr_handle_tx_ack_phase_rx_abort(rx_abort_reason, &mut needs_next_operation);
    }

    if events & Event::TxAbort != 0 {
        trace!("TxAbort");
        isr_handle_tx_abort(tx_abort_reason, &mut needs_next_operation);
    }

    if events & Event::Timer0Overflow != 0 {
        trace!("Timer0Overflow");
        isr_handle_timer0_done(&mut needs_next_operation);
    }

    if needs_next_operation {
        next_operation();
    }
}

/// Handle TX done in ISR - matches C driver's isr_handle_tx_done
fn isr_handle_tx_done(needs_next_op: &mut bool) {
    event_end_process();

    STATE.with(|state| {
        if state.state == Ieee802154State::Transmit {
            let tx_frame = unsafe { TX_FRAME };
            let frame_data =
                unsafe { core::slice::from_raw_parts(tx_frame.add(1), *tx_frame as usize) };

            if frame_is_ack_required(frame_data) && rx_auto_ack() {
                // Wait for ACK - start 200ms timeout timer matching C driver
                state.state = Ieee802154State::RxAck;
                receive_ack_timeout_timer_start(ACK_TIMEOUT_US);
                *needs_next_op = false;
            } else {
                // TX complete, no ACK needed
                super::tx_done();
                *needs_next_op = true;
            }
        }
    });
}

/// Handle RX done in ISR - matches C driver's isr_handle_rx_done
fn isr_handle_rx_done(needs_next_op: &mut bool) {
    event_end_process();
    unsafe {
        trace!(
            "Received raw {:?}",
            crate::fmt::Bytes(&*core::ptr::addr_of!(RX_BUFFER))
        );

        STATE.with(|state| {
            let frm = if RX_BUFFER[0] >= FRAME_SIZE as u8 {
                warn!("RX_BUFFER[0] {} is larger than frame size", RX_BUFFER[0]);
                &RX_BUFFER[1..][..FRAME_SIZE - 1]
            } else {
                &RX_BUFFER[1..][..RX_BUFFER[0] as usize]
            };

            // Always copy RX_BUFFER immediately — we only have one buffer,
            // and the hardware may overwrite it during auto-ACK or later RX.
            // The C driver can defer because it has multiple RX buffers and
            // advances the index in isr_handle_rx_done via next_rx_buffer().
            let frame = rx_buffer_frame();

            if will_auto_send_ack(frm) {
                // auto tx ack for frame version 0b00 and 0b01
                // Like the C driver, deliver the frame only once the ACK is
                // sent or aborted (isr_handle_ack_tx_done and friends).
                ack_config_pending_bit(frm);
                stage_pending_rx(state, frame);
                state.state = Ieee802154State::TxAck;
                *needs_next_op = false;
            } else if should_send_enhanced_ack(frm) {
                // Enhanced ACK for frame version 0b10 - TODO: full enh-ack support
                stage_pending_rx(state, frame);
                state.state = Ieee802154State::TxEnhAck;
                *needs_next_op = false;
            } else {
                // No ACK needed, deliver immediately
                deliver(state, frame);
                *needs_next_op = true;
            }
        });
    }
}

/// Handle ACK TX done in ISR - matches C driver's isr_handle_ack_tx_done
fn isr_handle_ack_tx_done(needs_next_op: &mut bool) {
    STATE.with(deliver_pending_rx);
    *needs_next_op = true;
}

/// Holds a received frame back until its ACK is sent or aborted.
fn stage_pending_rx(state: &mut IeeeState, frame: RawReceived) {
    // Every way out of the ACK states delivers the staged frame, so there is none left here.
    // Should one be, deliver it rather than lose it.
    deliver_pending_rx(state);
    state.pending_rx = Some(frame);
}

/// Handle ACK RX done in ISR - matches C driver's isr_handle_ack_rx_done
fn isr_handle_ack_rx_done(needs_next_op: &mut bool) {
    timer0_stop();
    disable_events(Event::Timer0Overflow as u16);
    // Capture the received ACK frame before RX buffer is reused
    STATE.with(|state| {
        state.ack_frame = Some(RawReceived {
            data: unsafe { RX_BUFFER },
            channel: freq_to_channel(freq()),
        });
    });
    // ACK received for our transmitted frame
    super::tx_done();
    *needs_next_op = true;
}

/// First phase RX abort - handles aborts while in RX state
/// Matches C driver's isr_handle_rx_phase_rx_abort
fn isr_handle_rx_phase_rx_abort(rx_abort_reason: u32, needs_next_op: &mut bool) {
    event_end_process();
    match rx_abort_reason {
        // Stop reasons - do nothing
        r if r == RxAbortReason::RxStop as u32
            || r == RxAbortReason::TxAckStop as u32
            || r == RxAbortReason::EdStop as u32 => {}

        // RX errors while receiving - just need next operation
        r if r == RxAbortReason::SfdTimeout as u32
            || r == RxAbortReason::CrcError as u32
            || r == RxAbortReason::InvalidLen as u32
            || r == RxAbortReason::FilterFail as u32
            || r == RxAbortReason::NoRss as u32
            || r == RxAbortReason::UnexpectedAck as u32
            || r == RxAbortReason::RxRestart as u32
            || r == RxAbortReason::CoexBreak as u32 =>
        {
            *needs_next_op = true;
        }
        // TX ACK timeout/coex break/enhack error - handled in phase 2
        r if r == RxAbortReason::TxAckTimeout as u32
            || r == RxAbortReason::TxAckCoexBreak as u32
            || r == RxAbortReason::EnhackSecurityError as u32 => {}

        _ => {
            warn!("Unexpected rx abort reason: {}", rx_abort_reason);
            *needs_next_op = true;
        }
    }
}

/// Second phase RX abort - handles aborts while in TX_ACK state
/// Matches C driver's isr_handle_tx_ack_phase_rx_abort
fn isr_handle_tx_ack_phase_rx_abort(rx_abort_reason: u32, needs_next_op: &mut bool) {
    event_end_process();

    match rx_abort_reason {
        // Most abort reasons during TX_ACK phase - do nothing
        r if r == RxAbortReason::TxAckStop as u32
            || r == RxAbortReason::RxStop as u32
            || r == RxAbortReason::EdStop as u32
            || r == RxAbortReason::SfdTimeout as u32
            || r == RxAbortReason::CrcError as u32
            || r == RxAbortReason::InvalidLen as u32
            || r == RxAbortReason::FilterFail as u32
            || r == RxAbortReason::NoRss as u32
            || r == RxAbortReason::UnexpectedAck as u32
            || r == RxAbortReason::RxRestart as u32
            || r == RxAbortReason::CoexBreak as u32
            || r == RxAbortReason::EdAbort as u32
            || r == RxAbortReason::EdCoexReject as u32 => {}

        // TX ACK timeout or coex break while sending ACK - notify upper layer
        r if r == RxAbortReason::TxAckTimeout as u32
            || r == RxAbortReason::TxAckCoexBreak as u32 =>
        {
            STATE.with(deliver_pending_rx);
            *needs_next_op = true;
        }
        // Enhanced ACK security error - notify upper layer
        r if r == RxAbortReason::EnhackSecurityError as u32 => {
            STATE.with(deliver_pending_rx);
            *needs_next_op = true;
        }
        _ => {
            warn!(
                "Unexpected rx abort reason in tx_ack phase: {}",
                rx_abort_reason
            );
        }
    }
}

/// Handle Timer0 overflow (ACK receive timeout) - matches C driver's isr_handle_timer0_done
/// which calls ieee802154_rx_ack_timeout_callback
fn isr_handle_timer0_done(needs_next_op: &mut bool) {
    // Timer0 fired while waiting for ACK - TX failed with no ACK
    timer0_stop();
    disable_events(Event::Timer0Overflow as u16);
    super::tx_failed();
    *needs_next_op = true;
}

/// Handle TX abort - matches C driver's isr_handle_tx_abort
fn isr_handle_tx_abort(tx_abort_reason: u32, needs_next_op: &mut bool) {
    event_end_process();

    match tx_abort_reason {
        // RX ACK stop or TX stop - do nothing (handled by stop_current_operation)
        r if r == TxAbortReason::RxAckStop as u32 || r == TxAbortReason::TxStop as u32 => {
            // do nothing
        }
        // RX ACK errors while waiting for ACK - invalid ACK, need next_op
        r if r == TxAbortReason::RxAckSfdTimeout as u32
            || r == TxAbortReason::RxAckCrcError as u32
            || r == TxAbortReason::RxAckInvalidLen as u32
            || r == TxAbortReason::RxAckFilterFail as u32
            || r == TxAbortReason::RxAckNoRss as u32
            || r == TxAbortReason::RxAckCoexBreak as u32
            || r == TxAbortReason::RxAckTypeNotAck as u32
            || r == TxAbortReason::RxAckRestart as u32 =>
        {
            super::tx_failed();
            *needs_next_op = true;
        }
        // RX ACK timeout - no ACK received
        r if r == TxAbortReason::RxAckTimeout as u32 => {
            timer0_stop();
            disable_events(Event::Timer0Overflow as u16);
            super::tx_failed();
            *needs_next_op = true;
        }
        // TX coex break - notify coex manager
        r if r == TxAbortReason::TxCoexBreak as u32 => {
            unsafe { esp_coex_ieee802154_coex_break_notify() };
            super::tx_failed();
            *needs_next_op = true;
        }
        // TX security error
        r if r == TxAbortReason::TxSecurityError as u32 => {
            super::tx_failed();
            *needs_next_op = true;
        }
        // CCA failed
        r if r == TxAbortReason::CcaFailed as u32 => {
            super::tx_failed();
            *needs_next_op = true;
        }
        // CCA busy
        r if r == TxAbortReason::CcaBusy as u32 => {
            super::tx_failed();
            *needs_next_op = true;
        }
        _ => {
            warn!("Unexpected tx abort reason: {}", tx_abort_reason);
        }
    }
}

fn freq_to_channel(freq: u8) -> u8 {
    (freq - 3) / 5 + 11
}

/// Provide the hardware with the frame-pending bit for the ACK it is about
/// to send.
///
/// TODO: Revisit once a pending-address table is exposed by the driver.
fn ack_config_pending_bit(frame: &[u8]) {
    // The hardware inserts this value only into acks of version 0b00/0b01
    // frames; 2015 enhanced ACKs carry it inside the software-built frame.
    if frame_get_version(frame) <= FRAME_VERSION_1 {
        // Until the driver exposes the pending-address table, claim pending
        // for every poller in every mode: a spurious "pending" costs a
        // sleepy device one idle receive window, while a wrong "nothing
        // pending" makes it sleep through a frame queued for it.
        set_pending_bit(true);
    }
}

fn will_auto_send_ack(frame: &[u8]) -> bool {
    frame_is_ack_required(frame) && frame_get_version(frame) <= FRAME_VERSION_1 && tx_auto_ack()
}

fn should_send_enhanced_ack(frame: &[u8]) -> bool {
    frame_is_ack_required(frame) && frame_get_version(frame) <= FRAME_VERSION_2 && tx_enhance_ack()
}

/// Start the ACK receive timeout timer.
/// Duration is in microseconds. The C driver uses 200000 (200ms).
fn receive_ack_timeout_timer_start(duration: u32) {
    enable_events(Event::Timer0Overflow as u16);
    timer0_set_threshold(duration);
    timer0_start();
}
