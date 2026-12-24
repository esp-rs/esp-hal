//! Receives the frames of the `ieee802154_send_secured_frame` example, and decrypts them in
//! software. The 802.15.4 hardware does not decrypt received frames.

//% CHIP_FILTER: ieee802154_driver_supported
#![no_std]
#![no_main]

use aes::Aes128;
use ccm::{
    Ccm,
    KeyInit,
    aead::AeadInPlace,
    consts::{U4, U13},
};
use esp_alloc as _;
use esp_backtrace as _;
use esp_hal::main;
use esp_radio::ieee802154::{Config, Ieee802154};

esp_bootloader_esp_idf::esp_app_desc!();

// The two examples must use the same values. Do not use this key in a real network.
const KEY: [u8; 16] = *b"esp-radio secret";
const EXT_ADDR: u64 = 0x1122_3344_5566_7788;

/// Security level 5: encryption, and a MIC of 4 bytes.
const SECURITY_LEVEL: u8 = 5;
const MIC_LEN: usize = 4;

/// The Security Enabled bit in the first byte of the MAC header.
const SECURITY_ENABLED: u8 = 0x08;

/// MAC header (7 bytes) and auxiliary security header (5 bytes).
const HEADER_LEN: usize = 12;

/// Decrypts a frame in place. Returns the frame counter and the payload if the MIC is correct.
fn unsecure(frame: &mut [u8]) -> Option<(u32, &[u8])> {
    let (header, secured) = frame.split_at_mut_checked(HEADER_LEN)?;
    let (payload, mic) = secured.split_at_mut_checked(secured.len().checked_sub(MIC_LEN)?)?;

    let frame_counter = u32::from_le_bytes(header[8..12].try_into().unwrap());

    let mut nonce = [0u8; 13];
    nonce[0..8].copy_from_slice(&EXT_ADDR.to_be_bytes());
    nonce[8..12].copy_from_slice(&frame_counter.to_be_bytes());
    nonce[12] = SECURITY_LEVEL;

    Ccm::<Aes128, U4, U13>::new(&KEY.into())
        .decrypt_in_place_detached(&nonce.into(), header, payload, (&*mic).into())
        .ok()?;

    Some((frame_counter, payload))
}

#[main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());

    esp_log::init_uart!(peripherals);

    esp_alloc::heap_allocator!(size: 24 * 1024);

    let mut ieee802154 = Ieee802154::new(peripherals.IEEE802154).unwrap();

    ieee802154.set_config(Config {
        channel: 15,
        promiscuous: false,
        rx_when_idle: true,
        pan_id: Some(0x4242),
        short_addr: Some(0x2323),
        ..Default::default()
    });

    log::info!("Start receiving:");
    ieee802154.start_receive();

    loop {
        if let Some(mut raw) = ieee802154.raw_received() {
            // The length counts the FCS (2 bytes), which is not part of the secured data.
            let len = (raw.data[0] as usize).saturating_sub(2);
            let Some(frame) = raw.data[1..].get_mut(..len) else {
                continue;
            };

            // The radio also receives ACKs of other networks, because an ACK contains no address.
            if frame.first().is_none_or(|fcf| fcf & SECURITY_ENABLED == 0) {
                continue;
            }

            match unsecure(frame) {
                Some((frame_counter, payload)) => log::info!(
                    "Frame counter {frame_counter}: {:?}",
                    core::str::from_utf8(payload)
                ),
                None => log::warn!("Received a frame that is not correctly secured"),
            }
        }
    }
}
