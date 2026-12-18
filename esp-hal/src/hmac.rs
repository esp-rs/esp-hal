//! # Hash-based Message Authentication Code (HMAC) Accelerator
//!
//! ## Overview
//! HMAC is a secure authentication technique that verifies the authenticity and
//! integrity of a message with a pre-shared key. This module provides hardware
//! acceleration for SHA256-HMAC generation using a key burned into an eFuse
//! block.
//!
//! Main features:
//!
//! - Standard HMAC-SHA-256 algorithm.
//! - Hash result only accessible by configurable hardware peripheral (in downstream mode).
//! - Compatible to challenge-response authentication algorithm.
//! - Generates required keys for the Digital Signature (DS) peripheral (in downstream mode).
//! - Re-enables soft-disabled JTAG (in downstream mode).
//!
//! ## Configuration
//! The HMAC module can be used in two modes - in ”upstream” mode the HMAC
//! message is supplied by the user and the calculation result is read back by
//! the user. In ”downstream” mode the HMAC module is used as a Key Derivation
//! Function (KDF) for other internal hardwares.
//!
//! ### HMAC padding
//!
//! The HMAC padding is handled by the driver. In downstream mode, users do not
//! need to input any message or apply padding. The HMAC module uses a default
//! 32-byte pattern of 0x00 for re-enabling JTAG and a 32-byte pattern of 0xff
//! for deriving the AES key for the DS module.
//!
//! ## Examples
//! Visit the [HMAC] example to learn how to use the HMAC accelerator
//!
//! [HMAC]: https://github.com/esp-rs/esp-hal/blob/main/examples/peripheral/hmac/src/main.rs

use core::convert::Infallible;

use crate::{
    pac,
    peripherals::{HMAC, SHA},
    reg_access::{AlignmentHelper, SocDependentEndianess},
    system::{
        CryptoClockGuard,
        GenericPeripheralGuard,
        Peripheral as PeripheralEnable,
        PeripheralClockControl,
    },
};

const BLOCK_SIZE: usize = 64;
// The last block ends with the message length.
const LENGTH_OFFSET: usize = BLOCK_SIZE - size_of::<u64>();

/// Provides an interface for interacting with the HMAC hardware peripheral.
/// Computes HMACs for cryptographic purposes and ensures data integrity and authenticity.
pub struct Hmac<'d> {
    hmac: HMAC<'d>,
    _sha: SHA<'d>,
    alignment_helper: AlignmentHelper<SocDependentEndianess>,
    block: [u8; BLOCK_SIZE],
    block_len: usize,
    block_written: bool,
    byte_written: usize,
    _sha_guard: GenericPeripheralGuard<{ PeripheralEnable::Sha as u8 }>,
    _guard: GenericPeripheralGuard<{ PeripheralEnable::Hmac as u8 }>,
    _clock_guard: CryptoClockGuard,
}

/// HMAC interface error
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// Purpose of the selected block does not match the configured key purpose.
    KeyPurposeMismatch,
}

/// The peripheral can be configured to deliver its output directly to
/// software. It can also deliver to other peripherals.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[allow(clippy::enum_variant_names, reason = "peripheral is unstable")]
pub enum HmacPurpose {
    /// HMAC is used to re-enable JTAG after soft-disabling it.
    ToJtag     = 6,
    /// HMAC is provided to the digital signature peripheral to decrypt the
    /// private key.
    ToDs       = 7,
    /// Provides a message and reads the result.
    ToUser     = 8,
    /// HMAC is used for both the digital signature and JTAG.
    ToDsOrJtag = 5,
}

#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
/// Represents the key identifiers for the HMAC peripheral.
pub enum KeyId {
    /// Key 0.
    Key0 = 0,
    /// Key 1.
    Key1 = 1,
    /// Key 2.
    Key2 = 2,
    /// Key 3.
    Key3 = 3,
    /// Key 4.
    Key4 = 4,
    /// Key 5.
    Key5 = 5,
}

impl<'d> Hmac<'d> {
    #[procmacros::doc_replace]
    /// Creates a new instance of the HMAC peripheral.
    ///
    /// The HMAC peripheral uses the SHA accelerator, so the driver owns the `SHA` peripheral and
    /// turns on its clock. A program that creates a `Sha` or a `ShaBackend` while the driver is in
    /// use does not compile.
    ///
    /// An unfinished HMAC corrupts the next SHA digest. To prevent this, the drop resets the HMAC
    /// peripheral.
    ///
    /// # Examples
    ///
    /// Pass `SHA` with `reborrow` so that another driver can use it after the drop.
    ///
    /// ```rust, no_run
    /// # {before_snippet}
    /// use esp_hal::{hmac::Hmac, sha::Sha};
    ///
    /// let hmac = Hmac::new(peripherals.HMAC, peripherals.SHA.reborrow());
    /// // Calculate the HMACs.
    /// drop(hmac);
    ///
    /// let sha = Sha::new(peripherals.SHA);
    /// # {after_snippet}
    /// ```
    pub fn new(hmac: HMAC<'d>, sha: SHA<'d>) -> Self {
        let clock_guard = CryptoClockGuard::new();
        let guard = GenericPeripheralGuard::new();
        // The HMAC peripheral uses the SHA accelerator, so the SHA clock must be on.
        // See <https://github.com/espressif/esp-idf/blob/383dda6c182/components/esp_security/src/esp_hmac.c#L73-L76>.
        let sha_guard = GenericPeripheralGuard::new();

        Self {
            hmac,
            _sha: sha,
            alignment_helper: AlignmentHelper::default(),
            block: [0; BLOCK_SIZE],
            block_len: 0,
            block_written: false,
            byte_written: BLOCK_SIZE,
            _sha_guard: sha_guard,
            _guard: guard,
            _clock_guard: clock_guard,
        }
    }

    fn regs(&self) -> &pac::hmac::RegisterBlock {
        self.hmac.register_block()
    }

    /// Enables the HMAC module.
    pub fn init(&mut self) {
        // ESP-IDF's `hmac_hal_start` and `hmac_hal_configure` wait for idle before the start,
        // before the parameters and before the error flag is read. Without these waits,
        // `configure` can report a false `KeyPurposeMismatch` after a previous operation.
        while self.is_busy() {}
        self.regs().set_start().write(|w| w.set_start().set_bit());
        self.reset_message();
    }

    /// Configures HMAC keys and key purposes.
    pub fn configure(&mut self, m: HmacPurpose, key_id: KeyId) -> nb::Result<(), Error> {
        while self.is_busy() {}
        self.regs()
            .set_para_purpose()
            .write(|w| unsafe { w.purpose_set().bits(m as u8) });
        self.regs()
            .set_para_key()
            .write(|w| unsafe { w.key_set().bits(key_id as u8) });
        self.regs()
            .set_para_finish()
            .write(|w| w.set_para_end().set_bit());
        while self.is_busy() {}

        let key_mismatch = self.regs().query_error().read().query_check().bit_is_set();
        if key_mismatch {
            return Err(nb::Error::Other(Error::KeyPurposeMismatch));
        }

        if m != HmacPurpose::ToUser {
            while self.is_busy() {}
        }

        Ok(())
    }

    /// Processes the message block by block.
    ///
    /// Must be called as many times as necessary while `msg.len() > 0`.
    pub fn update<'a>(&mut self, msg: &'a [u8]) -> nb::Result<&'a [u8], Infallible> {
        if self.is_busy() {
            return Err(nb::Error::WouldBlock);
        }

        let len = msg.len().min(BLOCK_SIZE - self.block_len);
        let (data, remaining) = msg.split_at(len);
        self.block[self.block_len..][..len].copy_from_slice(data);
        self.block_len += len;
        self.byte_written = self.byte_written.wrapping_add(len);

        if self.block_len == BLOCK_SIZE {
            self.write_block(false);
        }

        Ok(remaining)
    }

    /// Finalizes the HMAC computation and retrieves the resulting hash output.
    pub fn finalize(&mut self, output: &mut [u8]) -> nb::Result<(), Infallible> {
        if self.is_busy() {
            return Err(nb::Error::WouldBlock);
        }

        let bit_len = self.byte_written as u64 * 8;

        self.block[self.block_len] = 0x80;
        self.block[self.block_len + 1..].fill(0);
        if self.block_len >= LENGTH_OFFSET {
            self.write_block(false);
            self.block.fill(0);
        }
        self.block[LENGTH_OFFSET..].copy_from_slice(&bit_len.to_be_bytes());

        let one_block = !self.block_written;
        self.write_block(true);
        while self.is_busy() {}

        if one_block {
            self.regs()
                .one_block()
                .write(|w| w.set_one_block().set_bit());

            while self.is_busy() {}
        }

        self.alignment_helper.volatile_read_regset(
            #[cfg(esp32s2)]
            self.regs().rd_result_(0).as_ptr(),
            #[cfg(not(esp32s2))]
            self.regs().rd_result_mem(0).as_ptr(),
            output,
            core::cmp::min(output.len(), 32),
        );

        self.regs()
            .set_result_finish()
            .write(|w| w.set_result_end().set_bit());
        self.reset_message();
        Ok(())
    }

    fn is_busy(&mut self) -> bool {
        self.regs().query_busy().read().busy_state().bit_is_set()
    }

    fn reset_message(&mut self) {
        self.block_len = 0;
        self.block_written = false;
        self.byte_written = BLOCK_SIZE;
    }

    // The hardware must know whether a block is the last before the block is written.
    fn write_block(&mut self, last: bool) {
        while self.is_busy() {}

        if self.block_written {
            if last {
                self.regs()
                    .set_message_pad()
                    .write(|w| w.set_text_pad().set_bit());
            } else {
                self.regs()
                    .set_message_ing()
                    .write(|w| w.set_text_ing().set_bit());
            }
            while self.is_busy() {}
        }

        self.alignment_helper.volatile_write_regset(
            #[cfg(esp32s2)]
            self.regs().wr_message_(0).as_ptr(),
            #[cfg(not(esp32s2))]
            self.regs().wr_message_mem(0).as_ptr(),
            &self.block,
            BLOCK_SIZE,
        );
        self.regs()
            .set_message_one()
            .write(|w| w.set_text_one().set_bit());

        self.block_len = 0;
        self.block_written = true;
    }
}

impl Drop for Hmac<'_> {
    fn drop(&mut self) {
        // An unfinished HMAC corrupts the next SHA digest. A reset prevents this.
        PeripheralClockControl::reset(PeripheralEnable::Hmac);
    }
}
