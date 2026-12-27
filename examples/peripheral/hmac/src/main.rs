//! Demonstrates the two possible ways to use hardware acceleration for HMAC operations and compares
//! the speed of hardware-accelerated and pure software hashing.
//!
//! - Use of the SHA peripheral with a software HMAC implementation
//! - Use of the HMAC peripheral (where supported; optional if required setup is skipped)
//!
//! # Writing key
//! Before using the HMAC accelerator in upstream mode, you first need to
//! prepare a secret 256-bit HMAC key and burn the key to an empty eFuse block.
//!
//! ## ⚠️ Before writing ⚠️
//! - From the factory, the eFuse keyblocks are programmed to be 32-byte 0x00.
//! - This example is programmed to use this value so you can skip this step if you don't want to
//!   burn an eFuse key.
//! - If you skip the skip burning a custom key, you still need to [burn the
//!   purpose](#burn-key-purpose).
//! - [Read more about eFuses](https://docs.espressif.com/projects/esptool/en/latest/esp32c3/espefuse/index.html)
//!
//! ## Burn key purpose
//! You first need to burn the efuse key purpose for the specified key below
//! (Default Key0). Purposes:
//!
//! | Purpose                        | Mode       | Value | Description                                   |
//! |--------------------------------|------------|-------|-----------------------------------------------|
//! | JTAG Re-enable                 | Downstream | 6     | EFUSE_KEY_PURPOSE_HMAC_DOWN_JTAG              |
//! | DS Key Derivation              | Downstream | 7     | EFUSE_KEY_PURPOSE_HMAC_DOWN_DIGITAL_SIGNATURE |
//! | HMAC Calculation               | Upstream   | 8     | EFUSE_KEY_PURPOSE_HMAC_UP                     |
//! | Both JTAG Re-enable and DS KDF | Downstream | 5     | EFUSE_KEY_PURPOSE_HMAC_DOWN_ALL               |
//!
//! To burn the efuse key purpose `HMAC_UP` to `Key0`:
//! ```sh
//! espefuse.py burn_efuse KEY_PURPOSE_0 8
//! ```
//!
//! ## Use a custom key
//! You can generate a custom key file from a string using the following command
//! ```sh
//! echo -n "<Your custom key>" | openssl dgst -sha256 -binary > key.bin
//! ```
//!
//! You can then write your key using the following command
//! - `BLOCK_KEY0` The keyblock to program the key to. By default this example uses key0.
//! - `HMAC_UP` The purpose for the key. Use HMAC_UP for upstream.
//! - `--no-read-protect` Allow to read the key from software, after writing it.
//! ```sh
//! espefuse.py burn_key BLOCK_KEY0 key.bin HMAC_UP --no-read-protect
//! ```
//! To see the key in bytes, you can do the following:
//! ```sh
//! echo -n "<Your custom key>" | openssl dgst -sha256 -binary | xxd -p
//! ```
//! or from the binary file
//! ```sh
//! xxd -p key.bin
//! ```

//% CHIP_FILTER: sha_driver_supported

#![no_std]
#![no_main]

use esp_backtrace as _;
#[cfg(feature = "hw_hmac")]
use esp_hal::hmac::{Hmac, HmacPurpose, KeyId};
use esp_hal::{
    clock::CpuClock,
    main,
    rng::Rng,
    sha::{Sha256Context, ShaBackend},
    time::Instant,
};
use hmac::{Hmac as HmacSw, KeyInit, Mac, SimpleHmac};
#[cfg(feature = "hw_hmac")]
use nb::block;
use sha2::Sha256;

esp_bootloader_esp_idf::esp_app_desc!();

type HmacSha256 = HmacSw<Sha256>;

#[main]
fn main() -> ! {
    let mut peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));

    esp_log::init_uart!(peripherals);

    // Set sw key
    let key = [0_u8; 32].as_ref();

    let mut src = [0_u8; 1024];
    Rng::new().read(src.as_mut_slice());

    log::info!("Beginning stress tests...");
    log::info!("Testing length from 0 to {:?} bytes for HMAC...", src.len());
    for i in 0..src.len() + 1 {
        let (nsrc, _) = src.split_at(i);

        // Use a software algorithm to generate the expected value, and timing baseline
        let mut sw_hmac = HmacSha256::new_from_slice(key).expect("HMAC can take key of any size");
        let pre_sw_hash = Instant::now();
        sw_hmac.update(nsrc);
        let soft_result = sw_hmac.finalize().into_bytes();
        let soft_time = pre_sw_hash.elapsed();

        // Use the HMAC peripheral to see if we can get the same result, and compare the timing
        #[cfg(feature = "hw_hmac")]
        let hw_time = {
            let mut hw_hmac = Hmac::new(peripherals.HMAC.reborrow(), peripherals.SHA.reborrow());
            hw_hmac.init();
            if block!(hw_hmac.configure(HmacPurpose::ToUser, KeyId::Key0)).is_ok() {
                let mut output = [0u8; 32];
                let pre_hw_hmac = Instant::now();
                let mut remaining = nsrc;
                while !remaining.is_empty() {
                    remaining = block!(hw_hmac.update(remaining)).unwrap();
                }
                block!(hw_hmac.finalize(output.as_mut_slice())).unwrap();

                let hw_time = pre_hw_hmac.elapsed();

                assert_eq!(output, soft_result.as_slice());

                Some(hw_time)
            } else {
                None
            }
        };

        // The SHA backend can take `SHA` only after the `Hmac` is dropped.
        let mut sha_backend = ShaBackend::new(peripherals.SHA.reborrow());

        // Now let's try a hybrid approach using the SHA peripheral with a software HMAC
        // implementation
        let _sha_backend = sha_backend.start();

        let mut hyb_hmac = SimpleHmac::<Sha256Context>::new_from_slice(key)
            .expect("HMAC can take key of any size");
        let pre_hyb_hash = Instant::now();
        hyb_hmac.update(nsrc);
        let hybrid_result = hyb_hmac.finalize().into_bytes();
        let hybrid_time = pre_hyb_hash.elapsed();
        assert_eq!(hybrid_result, soft_result);

        cfg_select! {
            feature = "hw_hmac" => match hw_time {
                Some(hw_time) => log::info!(
                    "Testing for length: {:>4} SW: {:>7}, HW: {:>6} ({:>2}x faster), SW+HW: {:>7} ({:>2}x faster)",
                    i,
                    soft_time,
                    hw_time,
                    soft_time / hw_time,
                    hybrid_time,
                    soft_time / hybrid_time
                ),
                None => log::info!(
                    "Testing for length: {:>4} SW: {:>7}, HW HMAC skipped (Key not burned), SW+HW: {:>7} ({:>2}x faster)",
                    i,
                    soft_time,
                    hybrid_time,
                    soft_time / hybrid_time
                ),
            },
            _ => log::info!(
                "Testing for length: {:>4} SW: {:>7}, SW+HW: {:>7} ({:>2}x faster)",
                i,
                soft_time,
                hybrid_time,
                soft_time / hybrid_time
            ),
        }
    }
    log::info!("Finished stress tests!");

    loop {}
}
