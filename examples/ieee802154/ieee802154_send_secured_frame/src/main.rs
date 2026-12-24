//! Sends frames that the 802.15.4 hardware encrypts and authenticates with AES-CCM*.
//!
//! Run the `ieee802154_receive_secured_frame` example on a second board to decrypt them.

//% CHIP_FILTER: ieee802154_driver_supported
#![no_std]
#![no_main]

use esp_alloc as _;
use esp_backtrace as _;
use esp_hal::{delay::Delay, main};
use esp_radio::ieee802154::{Config, Ieee802154, TransmitSecurity};

esp_bootloader_esp_idf::esp_app_desc!();

// The two examples must use the same values. Do not use this key in a real network.
const KEY: [u8; 16] = *b"esp-radio secret";
const EXT_ADDR: u64 = 0x1122_3344_5566_7788;

/// Security level 5: encryption, and a MIC of 4 bytes.
const SECURITY_LEVEL: u8 = 5;
const MIC_LEN: usize = 4;
const FCS_LEN: usize = 2;

const PAYLOAD: &[u8] = b"Hello secure World";

/// MAC header (7 bytes) and auxiliary security header (5 bytes).
const HEADER_LEN: usize = 12;

#[main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());

    esp_log::init_uart!(peripherals);

    esp_alloc::heap_allocator!(size: 24 * 1024);

    let delay = Delay::new();

    let mut ieee802154 = Ieee802154::new(peripherals.IEEE802154).unwrap();

    ieee802154.set_config(Config {
        channel: 15,
        promiscuous: false,
        pan_id: Some(0x4242),
        short_addr: Some(0x2222),
        ..Default::default()
    });

    let security = TransmitSecurity {
        key: KEY,
        ext_addr: EXT_ADDR,
    };

    // A real application must keep the frame counter across resets: a counter value must not be
    // used twice with the same key.
    let mut frame_counter = 0u32;
    loop {
        let mut frame = [0u8; HEADER_LEN + PAYLOAD.len() + MIC_LEN + FCS_LEN];
        // Frame control: data frame, security enabled, short destination address, version 2006.
        frame[0..2].copy_from_slice(&0x1809u16.to_le_bytes());
        frame[2] = frame_counter as u8;
        // Destination PAN and address.
        frame[3..5].copy_from_slice(&0x4242u16.to_le_bytes());
        frame[5..7].copy_from_slice(&0x2323u16.to_le_bytes());
        // Auxiliary security header.
        frame[7] = SECURITY_LEVEL;
        frame[8..12].copy_from_slice(&frame_counter.to_le_bytes());
        frame[HEADER_LEN..][..PAYLOAD.len()].copy_from_slice(PAYLOAD);

        ieee802154
            .transmit_raw_secured(&frame, HEADER_LEN, &security, false)
            .unwrap();

        log::info!("Sent secured frame with frame counter {frame_counter}");
        delay.delay_millis(1000u32);
        frame_counter += 1;
    }
}
