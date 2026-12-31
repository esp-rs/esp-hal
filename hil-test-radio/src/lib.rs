#![no_std]

// The tests log through esp-log, on the serial port that probe-rs reads. Logging over the
// serial port does not halt the cores, as RTT polling does.

esp_bootloader_esp_idf::esp_app_desc!();

use esp_hal as _;

#[cfg(not(feature = "defmt"))]
#[defmt::global_logger]
struct Logger;

#[cfg(not(feature = "defmt"))]
unsafe impl defmt::Logger for Logger {
    fn acquire() {}
    unsafe fn flush() {}
    unsafe fn release() {}
    unsafe fn write(_bytes: &[u8]) {}
}

#[cfg(feature = "log-serial")]
#[doc(hidden)]
pub use esp_log;

/// Installs the logger on the USB-Serial-JTAG port, which probe-rs reads. Moves the fields it uses
/// out of `$peripherals`.
///
/// The driver is unstable, so this does nothing unless the test enables `unstable`.
#[macro_export]
macro_rules! init_logger {
    ($peripherals:expr) => {
        #[cfg(all(feature = "log-serial", feature = "unstable"))]
        $crate::init_logger!(@install $peripherals);
        #[cfg(not(all(feature = "log-serial", feature = "unstable")))]
        let _ = &$peripherals;
    };
    (@install $peripherals:expr) => {
        $crate::esp_log::init_usb!($peripherals)
    };
}

#[cfg(feature = "defmt")]
#[macro_export]
macro_rules! assert {
    ($($t:tt)*) => { defmt::assert!($($t)*) }
}

#[cfg(feature = "defmt")]
#[macro_export]
macro_rules! assert_eq {
    ($($t:tt)*) => { defmt::assert_eq!($($t)*) }
}

#[cfg(feature = "defmt")]
#[macro_export]
macro_rules! assert_matches {
    ($left:expr, $pattern:pat $(if $guard:expr)? $(,)?) => {
        defmt::assert!(::core::matches!($left, $pattern $(if $guard)?))
    };
    ($left:expr, $pattern:pat $(if $guard:expr)?, $($arg:tt)+) => {
        defmt::assert!(::core::matches!($left, $pattern $(if $guard)?), $($arg)+)
    };
}

#[cfg(not(feature = "defmt"))]
#[macro_export]
macro_rules! assert {
    ($($t:tt)*) => { ::core::assert!($($t)*) }
}

#[cfg(not(feature = "defmt"))]
#[macro_export]
macro_rules! assert_eq {
    ($($t:tt)*) => { ::core::assert_eq!($($t)*) }
}

#[cfg(not(feature = "defmt"))]
#[macro_export]
macro_rules! assert_matches {
    ($($t:tt)*) => { ::core::assert_matches!($($t)*) }
}

/// Signal to the radio HIL runner that harness firmware is ready.
///
/// The runner waits for this semihosting line before starting the DUT test.
pub fn signal_harness_ready() {
    semihosting::println!("[HARNESS-READY]");
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo<'_>) -> ! {
    // Without a debugger, a semihosting call raises an exception that panics again, and the
    // nested panics run the stack over the RAM. The debugger check needs the unstable API, which
    // every radio test enables.
    #[cfg(feature = "unstable")]
    if !esp_hal::debugger::debugger_connected() {
        // A test panics in its first semihosting call, before `esp_hal::init` stops the RTC
        // watchdog that the bootloader starts. The watchdog would then reset the chip every few
        // seconds, and every reset disconnects it from USB.
        // SAFETY: The panicking code does not run again, so nothing else uses the RTC timer.
        let rtc_timer = unsafe { esp_hal::peripherals::RTC_TIMER::steal() };
        esp_hal::rtc_cntl::Rtc::new(rtc_timer).rwdt.disable();

        loop {
            core::hint::spin_loop();
        }
    }

    semihosting::eprintln!("{info}");
    semihosting::process::exit(101)
}

/// Shared parameters for the IEEE 802.15.4 radio HIL tests.
///
/// The device-under-test and the `ieee802154_echo_support` firmware must agree
/// on these values so the two boards land on the same channel and PAN and can
/// address frames to each other.
pub mod ieee802154 {
    /// Radio channel used by both boards.
    pub const CHANNEL: u8 = 15;
    /// PAN ID shared by both boards.
    pub const PAN_ID: u16 = 0x4242;
    /// Short address of the device-under-test.
    pub const DUT_ADDRESS: u16 = 0x2222;
    /// Short address of the support (echo) firmware.
    pub const SUPPORT_ADDRESS: u16 = 0x2323;
    /// Payload the DUT transmits and the support firmware echoes back.
    pub const PAYLOAD: &[u8] = b"esp-radio 802.15.4 HIL";
    /// Payload the support firmware echoes back in a frame that requests an ACK.
    pub const PAYLOAD_ACKED: &[u8] = b"esp-radio 802.15.4 HIL, acked";

    /// MAC header and auxiliary security header of the frame that the DUT lets the hardware secure.
    ///
    /// A data frame of version 2006 to `SUPPORT_ADDRESS` that requests an ACK, with security level
    /// 5 (ENC-MIC-32) and frame counter `0x01020304`.
    pub const SECURED_HEADER: &[u8] = &[
        0x29, 0x18, 0x5a, 0x42, 0x42, 0x23, 0x23, 0x05, 0x04, 0x03, 0x02, 0x01,
    ];
    /// The AES-128 key of the secured frame.
    pub const SECURITY_KEY: [u8; 16] = [
        0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x1b, 0x1c, 0x1d, 0x1e,
        0x1f,
    ];
    /// The extended address in the nonce of the secured frame.
    pub const SECURITY_EXT_ADDR: u64 = 0x1122_3344_5566_7788;
    /// `PAYLOAD` encrypted with the values above, and the MIC. Calculated in software.
    pub const SECURED_PAYLOAD: &[u8] = &[
        0x28, 0x3b, 0x23, 0xa9, 0x98, 0xc8, 0xaf, 0x1f, 0x28, 0x26, 0x52, 0x3c, 0xcd, 0xbc, 0x61,
        0x3b, 0xe8, 0xf2, 0xb2, 0x3b, 0x4b, 0xca, 0x23, 0x99, 0x7d, 0x3e,
    ];
}

/// Shared parameters for the Wi-Fi HIL tests.
pub mod wifi {
    /// SSID of the access point that the `wifi_ap_support` firmware opens. It contains the chip
    /// name, so that the rigs of different chips within radio range do not connect to each other.
    pub const SSID: &str = concat!("HIL-", esp_hal::chip!());
}

/// Shared parameters for the BLE HIL tests.
///
/// For the L2CAP test, the `ble_peripheral_support` firmware sends the data and the
/// device-under-test checks it.
pub mod ble {
    /// The last two characters of the chip name, for example `c6`. The addresses contain them, so
    /// that the rigs of different chips within radio range do not connect to each other.
    const CHIP: &[u8; 2] = esp_hal::chip!().as_bytes().last_chunk().unwrap();

    /// Random static address of the `ble_peripheral_support` firmware.
    pub const PERIPHERAL_ADDRESS: [u8; 6] = [CHIP[0], CHIP[1], 0x49, 0x4c, 0x42, 0xff];
    /// Random static address of the device-under-test.
    pub const CENTRAL_ADDRESS: [u8; 6] = [CHIP[0], CHIP[1], 0x49, 0x4c, 0x43, 0xff];

    /// PSM of the L2CAP channel.
    pub const L2CAP_PSM: u16 = 0x0081;
    /// LE data length the support firmware sends with. The ESP32-C6 controller
    /// splits received ACL packets with 189 to 194 data bytes over two mbufs.
    pub const DATA_LENGTH: u16 = 191;
    /// Number of bytes the support firmware sends.
    pub const L2CAP_BYTES: usize = 8 * 1024;

    /// Byte at `index` of the data the support firmware sends.
    pub fn l2cap_byte(index: usize) -> u8 {
        index as u8
    }
}

#[macro_export]
macro_rules! mk_static {
    ($t:ty,$val:expr) => {{
        static STATIC_CELL: static_cell::StaticCell<$t> = static_cell::StaticCell::new();
        #[deny(unused_attributes)]
        let x = STATIC_CELL.uninit().write(($val));
        x
    }};
}

// A simple looping executor to test async code without esp-hal-embassy (which
// needs `esp-hal/unstable`).
#[cfg(not(feature = "embassy"))]
mod executor {
    use core::marker::PhantomData;

    use embassy_executor::{Spawner, raw};

    #[unsafe(export_name = "__pender")]
    fn __pender(_: *mut ()) {}

    pub struct Executor {
        inner: raw::Executor,
        not_send: PhantomData<*mut ()>,
    }

    impl Executor {
        pub fn new() -> Self {
            Self {
                inner: raw::Executor::new(core::ptr::null_mut()),
                not_send: PhantomData,
            }
        }

        pub fn run(&'static mut self, init: impl FnOnce(Spawner)) -> ! {
            init(self.inner.spawner());

            loop {
                unsafe { self.inner.poll() };
            }
        }
    }
}

#[cfg(feature = "embassy")]
pub use esp_rtos::embassy::Executor;
#[cfg(not(feature = "embassy"))]
pub use executor::Executor;
