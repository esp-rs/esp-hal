//! HMAC tests.
//!
//! `wrong_purpose_is_refused` and `digest_after_refused_key` need a key block whose purpose is not
//! `HMAC_UP` or `HMAC_DOWN_ALL`. Each key block of an unprogrammed chip qualifies.
//!
//! `known_key` needs the ESP-IDF HMAC test key, bytes `0x01`–`0x20`, in `BLOCK_KEY4` with the
//! purpose `HMAC_UP`. `digest_after_unfinished_hmac` needs any `HMAC_UP` key in `BLOCK_KEY4`. Both
//! skip a board where `BLOCK_KEY4` has another purpose. To burn the key:
//!
//! ```sh
//! espefuse -p PORT burn-key BLOCK_KEY4 hmac_key.bin HMAC_UP
//! ```
//!
//! See <https://github.com/espressif/esp-idf/blob/383dda6c182/components/esp_hal_security/test_apps/crypto/main/hmac/hmac_key.bin>.

use digest::{Digest, Update};
use esp_hal::{
    efuse,
    hmac::{Error, Hmac, HmacPurpose, KeyId},
    peripherals::{HMAC, SHA},
    sha::{Sha, Sha256},
};
use nb::block;

const HMAC_UP: u8 = 8;
const HMAC_DOWN_ALL: u8 = 5;

const MESSAGE: &[u8] = b"Deleniti voluptas explicabo et assumenda. Sed et aliquid minus quis. Praesentium cupiditate quia nemo est. Laboriosam pariatur ut distinctio tenetur. Sunt architecto iure aspernatur soluta ut recusandae. Ut quibusdam occaecati ut qui sit dignissimos eaque.";

// See <https://github.com/espressif/esp-idf/blob/383dda6c182/components/esp_hal_security/test_apps/crypto/main/hmac/hmac_params.h>.
const ZERO_RESULTS: [(usize, [u8; 32]); 3] = [
    (
        64,
        [
            0x4f, 0x34, 0x31, 0x8a, 0x45, 0x74, 0x4d, 0x71, 0x53, 0xb7, 0x18, 0xf4, 0x78, 0x1c,
            0xbb, 0x10, 0x19, 0x60, 0xba, 0x9c, 0x8c, 0xe2, 0x3b, 0xc1, 0x1d, 0x79, 0xb6, 0x3c,
            0xae, 0x0f, 0x30, 0xc8,
        ],
    ),
    (
        128,
        [
            0x40, 0xd5, 0xb9, 0xe6, 0x25, 0x8f, 0x3c, 0xd0, 0x3f, 0xb9, 0x6c, 0xa3, 0xa7, 0x2b,
            0x84, 0xe3, 0x1d, 0x4b, 0x4e, 0x65, 0xf8, 0x7b, 0x3e, 0x03, 0x26, 0x02, 0xcd, 0x49,
            0x73, 0xf0, 0xac, 0x25,
        ],
    ),
    (
        48,
        [
            0x84, 0x4e, 0x45, 0xcd, 0xb3, 0x8f, 0xf8, 0x96, 0xe7, 0xe7, 0x80, 0x48, 0x31, 0x89,
            0x79, 0xa7, 0x5d, 0x80, 0xd1, 0xbf, 0x03, 0xca, 0x9b, 0x78, 0x4f, 0x3b, 0x42, 0x80,
            0xb9, 0x06, 0x19, 0x7d,
        ],
    ),
];

// The results for 0, 55, 63, 119, and 127 bytes are from Python's `hmac`.
const MESSAGE_RESULTS: [(usize, [u8; 32]); 10] = [
    (
        0,
        [
            0x46, 0x24, 0x76, 0xa8, 0x97, 0xdd, 0xfd, 0xbd, 0x40, 0xd1, 0x42, 0x0e, 0x08, 0xa5,
            0xbc, 0xfe, 0xeb, 0x25, 0xc3, 0xe2, 0xad, 0xe6, 0xa0, 0xa9, 0x08, 0x3b, 0x32, 0x7b,
            0x9e, 0xf9, 0xfc, 0xa1,
        ],
    ),
    (
        1,
        [
            0xf2, 0x1a, 0x8e, 0x60, 0xea, 0xd9, 0x36, 0xd1, 0xc2, 0x74, 0x24, 0xae, 0x06, 0x2d,
            0x81, 0x28, 0x16, 0xa6, 0x33, 0xca, 0x9d, 0x55, 0xc0, 0x82, 0x28, 0xd9, 0x79, 0x8f,
            0x5a, 0xaa, 0xfd, 0x25,
        ],
    ),
    (
        55,
        [
            0x78, 0xa8, 0xe5, 0x15, 0x18, 0x49, 0x04, 0xba, 0x34, 0xb6, 0xb3, 0x96, 0x3a, 0x06,
            0xaa, 0x93, 0xad, 0x82, 0x5b, 0x87, 0x00, 0x3f, 0x05, 0x01, 0xe7, 0xe1, 0x22, 0x16,
            0x3d, 0xb5, 0x5b, 0xb8,
        ],
    ),
    (
        56,
        [
            0x00, 0xad, 0xbf, 0x7d, 0x51, 0xc4, 0xed, 0x05, 0x6c, 0x81, 0x15, 0x5c, 0xa5, 0xe3,
            0x6b, 0x39, 0x59, 0x10, 0x8e, 0xbc, 0x3f, 0xb8, 0x21, 0xbc, 0xd9, 0x9e, 0x35, 0x7d,
            0x23, 0x48, 0x05, 0x8a,
        ],
    ),
    (
        63,
        [
            0x72, 0xfb, 0x8c, 0xf1, 0xb9, 0xb3, 0x50, 0x55, 0x5c, 0xac, 0x93, 0x38, 0x73, 0x1c,
            0xd0, 0x93, 0x06, 0x5e, 0xcd, 0x00, 0x24, 0x83, 0x4b, 0xef, 0xdc, 0xfd, 0x27, 0x58,
            0xfc, 0xa1, 0x4a, 0x32,
        ],
    ),
    (
        64,
        [
            0x19, 0x5b, 0x88, 0x8d, 0x75, 0x97, 0x8a, 0x8c, 0x5d, 0xd4, 0xe7, 0xe4, 0x0a, 0x4d,
            0x5e, 0xcd, 0xe7, 0x88, 0xab, 0xb9, 0x6b, 0xd8, 0xd3, 0x80, 0x25, 0x3e, 0xa4, 0xfd,
            0xc1, 0x83, 0x6e, 0x74,
        ],
    ),
    (
        119,
        [
            0x64, 0x09, 0xaf, 0x42, 0xff, 0xb1, 0xc7, 0xe6, 0xbf, 0x6f, 0xa1, 0xbb, 0x5a, 0x06,
            0xea, 0x0d, 0x57, 0x7d, 0x24, 0x41, 0x2b, 0xf9, 0x63, 0x82, 0x1f, 0x09, 0xa5, 0xa7,
            0x58, 0x0c, 0x04, 0x55,
        ],
    ),
    (
        120,
        [
            0x43, 0x33, 0x90, 0x81, 0xb6, 0x23, 0x50, 0xdf, 0xa2, 0x7e, 0x41, 0xa2, 0x40, 0x40,
            0xa9, 0x34, 0xd6, 0x05, 0x6c, 0x44, 0x08, 0x3f, 0x2b, 0xaa, 0xff, 0x03, 0xc3, 0x49,
            0x1b, 0x15, 0x5e, 0x7c,
        ],
    ),
    (
        127,
        [
            0x2e, 0x16, 0xab, 0xf4, 0x56, 0xea, 0x6a, 0x7e, 0x97, 0x25, 0xf9, 0x9a, 0x00, 0x5d,
            0xe3, 0x70, 0x76, 0xa9, 0x2a, 0xab, 0xae, 0x32, 0xe5, 0xe8, 0xb6, 0xe1, 0x22, 0xc8,
            0x74, 0xe1, 0x1f, 0x22,
        ],
    ),
    (
        256,
        [
            0x52, 0x1a, 0x14, 0xc3, 0xb4, 0x85, 0xf0, 0xb5, 0x82, 0xe9, 0x40, 0xc2, 0x0c, 0x6d,
            0x59, 0x64, 0x86, 0x7d, 0x0a, 0x3b, 0x7f, 0x85, 0x78, 0xea, 0xea, 0x66, 0x48, 0xfa,
            0x4a, 0xde, 0x5c, 0xd3,
        ],
    ),
];

const KEYS: [(KeyId, efuse::EfuseField); 5] = [
    (KeyId::Key0, efuse::KEY_PURPOSE_0),
    (KeyId::Key1, efuse::KEY_PURPOSE_1),
    (KeyId::Key2, efuse::KEY_PURPOSE_2),
    (KeyId::Key3, efuse::KEY_PURPOSE_3),
    (KeyId::Key4, efuse::KEY_PURPOSE_4),
];

fn hardware_hmac(
    hmac: &mut HMAC<'static>,
    sha: &mut SHA<'static>,
    key: KeyId,
    message: &[u8],
    chunk: usize,
) -> Result<[u8; 32], Error> {
    let mut hmac = Hmac::new(hmac.reborrow(), sha.reborrow());
    hmac.init();
    block!(hmac.configure(HmacPurpose::ToUser, key))?;
    for mut remaining in message.chunks(chunk) {
        while !remaining.is_empty() {
            remaining = block!(hmac.update(remaining)).unwrap();
        }
    }
    let mut output = [0; 32];
    block!(hmac.finalize(&mut output)).unwrap();
    Ok(output)
}

fn refused_key() -> KeyId {
    let Some((key, _)) = KEYS.into_iter().find(|(_, purpose)| {
        let purpose = efuse::read_field_le::<u8>(*purpose);
        purpose != HMAC_UP && purpose != HMAC_DOWN_ALL
    }) else {
        hil_test::panic!("The test needs a key block without an HMAC_UP or HMAC_DOWN_ALL purpose");
    };
    key
}

fn hardware_digest(sha: &mut SHA<'static>) -> [u8; 32] {
    let mut sha = Sha::new(sha.reborrow());
    let mut digest = sha.start::<Sha256>();
    Update::update(&mut digest, MESSAGE);
    let mut output = [0; 32];
    block!(digest.finish(&mut output)).unwrap();
    output
}

#[embedded_test::tests(default_timeout = 6)]
mod tests {
    use super::*;

    pub struct Context {
        hmac: HMAC<'static>,
        sha: SHA<'static>,
    }

    #[init]
    fn init() -> Context {
        let peripherals = esp_hal::init(esp_hal::Config::default());
        hil_test::init_logger!(peripherals);

        Context {
            hmac: peripherals.HMAC,
            sha: peripherals.SHA,
        }
    }

    #[test]
    fn wrong_purpose_is_refused(mut ctx: Context) {
        hil_test::assert_matches!(
            hardware_hmac(
                &mut ctx.hmac,
                &mut ctx.sha,
                refused_key(),
                MESSAGE,
                MESSAGE.len()
            ),
            Err(Error::KeyPurposeMismatch)
        );
    }

    #[test]
    fn known_key(mut ctx: Context) {
        if efuse::read_field_le::<u8>(efuse::KEY_PURPOSE_4) != HMAC_UP {
            defmt::info!("BLOCK_KEY4 is not an HMAC_UP key, skipping");
            return;
        }

        for (len, expected) in ZERO_RESULTS {
            let result = hardware_hmac(
                &mut ctx.hmac,
                &mut ctx.sha,
                KeyId::Key4,
                &[0; 128][..len],
                128,
            );
            hil_test::assert_eq!(result, Ok(expected), "{} zero bytes", len);
        }
        for (len, expected) in MESSAGE_RESULTS {
            let result = hardware_hmac(
                &mut ctx.hmac,
                &mut ctx.sha,
                KeyId::Key4,
                &MESSAGE[..len],
                256,
            );
            hil_test::assert_eq!(result, Ok(expected), "{} message bytes", len);
        }

        for (len, expected) in MESSAGE_RESULTS {
            if !matches!(len, 120 | 256) {
                continue;
            }
            for chunk in [1, 64, 65] {
                let result = hardware_hmac(
                    &mut ctx.hmac,
                    &mut ctx.sha,
                    KeyId::Key4,
                    &MESSAGE[..len],
                    chunk,
                );
                hil_test::assert_eq!(result, Ok(expected), "{} bytes, chunk {}", len, chunk);
            }
        }
    }

    #[test]
    fn digest_after_unfinished_hmac(mut ctx: Context) {
        if efuse::read_field_le::<u8>(efuse::KEY_PURPOSE_4) != HMAC_UP {
            defmt::info!("BLOCK_KEY4 is not an HMAC_UP key, skipping");
            return;
        }

        let expected = sha2::Sha256::digest(MESSAGE);
        for len in [0, 64] {
            let mut hmac = Hmac::new(ctx.hmac.reborrow(), ctx.sha.reborrow());
            hmac.init();
            block!(hmac.configure(HmacPurpose::ToUser, KeyId::Key4)).unwrap();
            let mut remaining = &MESSAGE[..len];
            while !remaining.is_empty() {
                remaining = block!(hmac.update(remaining)).unwrap();
            }
            drop(hmac);

            let digest = hardware_digest(&mut ctx.sha);
            hil_test::assert_eq!(&digest[..], &expected[..], "{} message bytes", len);
        }
    }

    #[test]
    fn digest_after_refused_key(mut ctx: Context) {
        let mut hmac = Hmac::new(ctx.hmac.reborrow(), ctx.sha.reborrow());
        hmac.init();
        hil_test::assert_matches!(
            block!(hmac.configure(HmacPurpose::ToUser, refused_key())),
            Err(Error::KeyPurposeMismatch)
        );
        drop(hmac);

        let digest = hardware_digest(&mut ctx.sha);
        hil_test::assert_eq!(&digest[..], &sha2::Sha256::digest(MESSAGE)[..]);
    }
}
