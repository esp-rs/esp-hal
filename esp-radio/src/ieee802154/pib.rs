use esp_sync::NonReentrantMutex;

use super::hal::{
    set_cca_mode,
    set_cca_threshold,
    set_coordinator,
    set_freq,
    set_multipan_enable_mask,
    set_multipan_ext_addr,
    set_multipan_panid,
    set_multipan_short_addr,
    set_pending_mode,
    set_power,
    set_promiscuous,
    set_rx_auto_ack,
    set_tx_auto_ack,
    set_tx_enhance_ack,
};

pub(crate) const CONFIG_IEEE802154_CCA_THRESHOLD: i8 = -60;
pub(crate) const IEEE802154_FRAME_EXT_ADDR_SIZE: usize = 8;

const IEEE802154_MULTIPAN_0: u8 = 0;
const IEEE802154_MULTIPAN_MAX: usize = 4;
const TX_PWR_TABLE_LEN: usize = 16;

/// Frame pending mode
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub enum PendingMode {
    /// Frame pending bit always set to 1 in the ack to Data Request
    #[default]
    Disable  = 0,
    /// Frame pending bit set to 1 if src address matches, in the ack to Data
    /// Request
    Enable   = 1,
    /// Frame pending bit set to 1 if src address matches, in all ack frames
    Enhanced = 2,
    /// Frame pending bit set to 0 only if src address is short address and
    /// matches in table, in the ack to Data Request
    Zigbee   = 3,
}

/// CCA mode
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub enum CcaMode {
    /// Carrier only
    #[default]
    Carrier      = 0x00,
    /// Energy Detect only
    Ed           = 0x01,
    /// Carrier or Energy Detect
    CarrierOrEd  = 0x02,
    /// Carrier and Energy Detect
    CarrierAndEd = 0x03,
}

#[derive(Debug, Default, Clone, Copy)]
struct Pib {
    auto_ack_tx: bool,
    auto_ack_rx: bool,
    enhance_ack_tx: bool,
    promiscuous: bool,
    coordinator: bool,
    rx_when_idle: bool,
    txpower: i8,
    tx_pwr_table: [i8; TX_PWR_TABLE_LEN],
    channel: u8,
    pending_mode: PendingMode,
    multipan_mask: u8,
    panid: [u16; IEEE802154_MULTIPAN_MAX],
    short_addr: [u16; IEEE802154_MULTIPAN_MAX],
    ext_addr: [[u8; IEEE802154_FRAME_EXT_ADDR_SIZE]; IEEE802154_MULTIPAN_MAX],
    cca_threshold: i8,
    cca_mode: CcaMode,
    /// A setting changed since [`ieee802154_pib_update`] last wrote them to the hardware.
    pending: bool,
}

static PIB: NonReentrantMutex<Pib> = NonReentrantMutex::new(Pib {
    auto_ack_tx: false,
    auto_ack_rx: false,
    enhance_ack_tx: false,
    coordinator: false,
    promiscuous: false,
    rx_when_idle: false,
    txpower: 0,
    tx_pwr_table: [0; TX_PWR_TABLE_LEN],
    channel: 0,
    pending_mode: PendingMode::Disable,
    multipan_mask: 0,
    panid: [0u16; 4],
    short_addr: [0u16; IEEE802154_MULTIPAN_MAX],
    ext_addr: [[0; IEEE802154_FRAME_EXT_ADDR_SIZE]; IEEE802154_MULTIPAN_MAX],
    cca_threshold: 0,
    cca_mode: CcaMode::Carrier,
    // Initialized to `true` in `ieee802154_pib_init()`. `false` here keeps the static in `.bss`.
    pending: false,
});

pub(crate) fn ieee802154_pib_init() {
    let tx_pwr_table = read_tx_pwr_table();
    PIB.with(|pib| {
        *pib = Pib {
            auto_ack_tx: true,
            auto_ack_rx: true,
            enhance_ack_tx: true,
            coordinator: false,
            promiscuous: true,
            rx_when_idle: false,
            txpower: tx_pwr_table[TX_PWR_TABLE_LEN - 1],
            tx_pwr_table,
            channel: 11,
            pending_mode: PendingMode::Disable,
            multipan_mask: 1 << IEEE802154_MULTIPAN_0,
            panid: [0u16; 4],
            short_addr: [0u16; IEEE802154_MULTIPAN_MAX],
            ext_addr: [[0xffu8; IEEE802154_FRAME_EXT_ADDR_SIZE]; IEEE802154_MULTIPAN_MAX],
            cca_threshold: CONFIG_IEEE802154_CCA_THRESHOLD,
            cca_mode: CcaMode::Ed,
            pending: true,
        }
    });
}

/// Stores a setting, and marks the settings as pending if its value changed.
fn pib_set<T: PartialEq>(field: impl FnOnce(&mut Pib) -> &mut T, value: T) {
    PIB.with(|pib| {
        let field = field(pib);
        if *field != value {
            *field = value;
            pib.pending = true;
        }
    })
}

pub(crate) fn ieee802154_pib_set_panid(index: u8, panid: u16) {
    pib_set(|pib| &mut pib.panid[index as usize], panid)
}

pub(crate) fn ieee802154_pib_set_promiscuous(enable: bool) {
    pib_set(|pib| &mut pib.promiscuous, enable)
}

pub(crate) fn ieee802154_pib_set_auto_ack_tx(enable: bool) {
    pib_set(|pib| &mut pib.auto_ack_tx, enable)
}

pub(crate) fn ieee802154_pib_set_auto_ack_rx(enable: bool) {
    pib_set(|pib| &mut pib.auto_ack_rx, enable)
}

pub(crate) fn ieee802154_pib_set_enhance_ack_tx(enable: bool) {
    pib_set(|pib| &mut pib.enhance_ack_tx, enable)
}

pub(crate) fn ieee802154_pib_set_coordinator(enable: bool) {
    pib_set(|pib| &mut pib.coordinator, enable)
}

pub(crate) fn ieee802154_pib_set_rx_when_idle(enable: bool) {
    PIB.with(|pib| pib.rx_when_idle = enable)
}

pub(crate) fn ieee802154_pib_get_rx_when_idle() -> bool {
    PIB.with(|pib| pib.rx_when_idle)
}

pub(crate) fn ieee802154_pib_set_tx_power(power: i8) {
    pib_set(|pib| &mut pib.txpower, power)
}

pub(crate) fn ieee802154_pib_set_channel(channel: u8) {
    pib_set(|pib| &mut pib.channel, channel)
}

pub(crate) fn ieee802154_pib_set_pending_mode(mode: PendingMode) {
    pib_set(|pib| &mut pib.pending_mode, mode)
}

pub(crate) fn ieee802154_pib_set_short_address(index: u8, address: u16) {
    pib_set(|pib| &mut pib.short_addr[index as usize], address)
}

pub(crate) fn ieee802154_pib_set_extended_address(
    index: u8,
    address: [u8; IEEE802154_FRAME_EXT_ADDR_SIZE],
) {
    pib_set(|pib| &mut pib.ext_addr[index as usize], address)
}

pub(crate) fn ieee802154_pib_set_cca_threshold(cca_threshold: i8) {
    pib_set(|pib| &mut pib.cca_threshold, cca_threshold)
}

pub(crate) fn ieee802154_pib_set_cca_mode(mode: CcaMode) {
    pib_set(|pib| &mut pib.cca_mode, mode)
}

/// Whether a changed setting is not in the hardware yet.
pub(crate) fn ieee802154_pib_is_pending() -> bool {
    PIB.with(|pib| pib.pending)
}

pub(crate) fn ieee802154_pib_update() {
    PIB.with(|pib| {
        pib.pending = false;

        set_freq(channel_to_freq(pib.channel));
        set_power(ieee802154_txpower_convert(&pib.tx_pwr_table, pib.txpower));

        set_multipan_enable_mask(pib.multipan_mask);
        ieee802154_set_multipan_hal(pib);

        set_cca_mode(pib.cca_mode);
        set_cca_threshold(pib.cca_threshold);

        set_tx_auto_ack(pib.auto_ack_tx);
        set_rx_auto_ack(pib.auto_ack_rx);
        set_tx_enhance_ack(pib.enhance_ack_tx);

        set_coordinator(pib.coordinator);
        set_promiscuous(pib.promiscuous);
        set_pending_mode(pib.pending_mode == PendingMode::Enhanced);
    })
}

fn channel_to_freq(channel: u8) -> u8 {
    (channel - 11) * 5 + 3
}

fn ieee802154_set_multipan_hal(pib: &Pib) {
    for index in 0..IEEE802154_MULTIPAN_MAX {
        if (pib.multipan_mask & (1 << index)) != 0 {
            set_multipan_panid(index.into(), pib.panid[index]);
            set_multipan_short_addr(index.into(), pib.short_addr[index]);
            set_multipan_ext_addr(index.into(), pib.ext_addr[index]);
        }
    }
}

fn read_tx_pwr_table() -> [i8; TX_PWR_TABLE_LEN] {
    unsafe extern "C" {
        fn bt_bb_get_tx_pwr_table(length: *mut u8) -> *const i8; // from libbtbb.a
    }

    let mut length = 0u8;
    let ptr = unsafe { bt_bb_get_tx_pwr_table(&mut length) };
    assert!(
        !ptr.is_null() && usize::from(length) == TX_PWR_TABLE_LEN,
        "bt_bb_get_tx_pwr_table returned invalid table (null={}, length={}, expected={})",
        ptr.is_null(),
        length,
        TX_PWR_TABLE_LEN,
    );

    let mut table = [0i8; TX_PWR_TABLE_LEN];
    // SAFETY: `bt_bb_get_tx_pwr_table` returned a non-null pointer to `TX_PWR_TABLE_LEN`
    // initialized `i8` entries.
    table.copy_from_slice(unsafe { core::slice::from_raw_parts(ptr, TX_PWR_TABLE_LEN) });
    table
}

// Maps requested TX power in dBm to the highest table index whose power does not exceed it.
// Values at or below `table[0]` clamp to index 0 even when the minimum power repeats at the start
// of the table.
// See <https://github.com/espressif/esp-idf/blob/fff9895c82/components/ieee802154/driver/esp_ieee802154_pib.c#L76-L101>.
fn ieee802154_txpower_convert(table: &[i8; TX_PWR_TABLE_LEN], txpower: i8) -> u8 {
    if txpower <= table[0] {
        return 0;
    }

    for i in (1..table.len()).rev() {
        if table[i] <= txpower {
            return i as u8;
        }
    }

    0
}
