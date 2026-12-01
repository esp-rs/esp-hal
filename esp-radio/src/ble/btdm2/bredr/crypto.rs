//! Secure Simple Pairing crypto for the BR/EDR controller.
//!
//! The controller exchanges keys with little-endian coordinates and scalars. The curves work
//! big-endian, so every value is reversed on the way in and out, as IDF does with
//! `btdm_swap_buf`.

use hmac::{Hmac, Mac};
use p256::elliptic_curve::{
    AffinePoint,
    CurveArithmetic,
    FieldBytes,
    FieldBytesSize,
    PublicKey,
    SecretKey,
    generic_array::typenum::Unsigned,
    group::Curve as _,
    point::AffineCoordinates,
    sec1::{FromEncodedPoint, ModulusSize, ToEncodedPoint},
    zeroize::Zeroize,
};
use sha2::{Digest, Sha256};

/// IDF `bredr_ecc_ops_t`.
#[repr(C)]
pub(super) struct EccOps {
    ecc256_gen_key_pair: unsafe extern "C" fn(*mut u8, *mut u8) -> i32,
    ecc256_gen_dhkey: unsafe extern "C" fn(*const u8, *const u8, *const u8, *mut u8) -> i32,
    ecc192_gen_key_pair: unsafe extern "C" fn(*mut u8, *mut u8) -> i32,
    ecc192_gen_dhkey: unsafe extern "C" fn(*const u8, *const u8, *const u8, *mut u8) -> i32,
}

/// IDF `bredr_sha_ops_t`.
#[repr(C)]
pub(super) struct ShaOps {
    sha256: unsafe extern "C" fn(*const u8, u32, *mut u8) -> i32,
    hmac: unsafe extern "C" fn(*const u8, u32, *const u8, u32, *mut u8) -> i32,
}

/// IDF `bredr_crypto_ops_t`.
#[repr(C)]
pub(super) struct CryptoOps {
    ecc: EccOps,
    sha: ShaOps,
}

pub(super) static CRYPTO_OPS: CryptoOps = CryptoOps {
    ecc: EccOps {
        ecc256_gen_key_pair: gen_key_pair::<p256::NistP256>,
        ecc256_gen_dhkey: gen_dhkey::<p256::NistP256>,
        ecc192_gen_key_pair: gen_key_pair::<p192::NistP192>,
        ecc192_gen_dhkey: gen_dhkey::<p192::NistP192>,
    },
    sha: ShaOps {
        sha256,
        hmac: hmac_sha256,
    },
};

/// Copies `src` to `dst` in reverse byte order.
unsafe fn write_reversed(dst: *mut u8, src: &[u8]) {
    for (i, byte) in src.iter().rev().enumerate() {
        unsafe { dst.add(i).write(*byte) };
    }
}

/// Fills `dst` from `src` in reverse byte order.
unsafe fn read_reversed(dst: &mut [u8], src: *const u8) {
    let src = unsafe { core::slice::from_raw_parts(src, dst.len()) };
    for (d, s) in dst.iter_mut().zip(src.iter().rev()) {
        *d = *s;
    }
}

/// A byte slice from a pointer and a length that the controller passes. A zero length may come
/// with a null pointer.
unsafe fn slice<'a>(ptr: *const u8, len: u32) -> &'a [u8] {
    if len == 0 {
        &[]
    } else {
        unsafe { core::slice::from_raw_parts(ptr, len as usize) }
    }
}

/// Writes a new key pair: the public key as X then Y, and the private key.
unsafe extern "C" fn gen_key_pair<C>(public_key: *mut u8, private_key: *mut u8) -> i32
where
    C: CurveArithmetic,
    FieldBytesSize<C>: ModulusSize,
    AffinePoint<C>: FromEncodedPoint<C> + ToEncodedPoint<C>,
{
    if public_key.is_null() || private_key.is_null() {
        return -1;
    }

    let rng = crate::hal::rng::Rng::new();
    let mut bytes = FieldBytes::<C>::default();
    // Draws until the bytes form a scalar in [1, n - 1].
    let secret = loop {
        rng.read(&mut bytes);
        if let Ok(secret) = SecretKey::<C>::from_bytes(&bytes) {
            break secret;
        }
    };
    bytes.as_mut_slice().zeroize();

    let point = secret.public_key().to_encoded_point(false);
    let (Some(x), Some(y)) = (point.x(), point.y()) else {
        return -1;
    };

    let len = FieldBytesSize::<C>::USIZE;
    let mut private = secret.to_bytes();
    unsafe {
        write_reversed(public_key, x);
        write_reversed(public_key.add(len), y);
        write_reversed(private_key, &private);
    }
    private.as_mut_slice().zeroize();
    0
}

/// Writes the X coordinate of the shared point, after checking that the peer key is on the curve.
unsafe extern "C" fn gen_dhkey<C>(
    peer_x: *const u8,
    peer_y: *const u8,
    private_key: *const u8,
    dhkey: *mut u8,
) -> i32
where
    C: CurveArithmetic,
    FieldBytesSize<C>: ModulusSize,
    AffinePoint<C>: FromEncodedPoint<C> + ToEncodedPoint<C>,
{
    if peer_x.is_null() || peer_y.is_null() || private_key.is_null() || dhkey.is_null() {
        return -1;
    }

    let len = FieldBytesSize::<C>::USIZE;
    // SEC1 uncompressed point: 0x04, X, Y. Large enough for P-256.
    let mut sec1 = [0u8; 1 + 2 * 32];
    let sec1 = &mut sec1[..1 + 2 * len];
    sec1[0] = 0x04;
    unsafe {
        read_reversed(&mut sec1[1..][..len], peer_x);
        read_reversed(&mut sec1[1 + len..], peer_y);
    }
    let Ok(peer) = PublicKey::<C>::from_sec1_bytes(sec1) else {
        return -1;
    };

    let mut bytes = FieldBytes::<C>::default();
    unsafe { read_reversed(&mut bytes, private_key) };
    let secret = SecretKey::<C>::from_bytes(&bytes);
    bytes.as_mut_slice().zeroize();
    let Ok(secret) = secret else {
        return -1;
    };

    let shared = (peer.to_projective() * *secret.to_nonzero_scalar()).to_affine();
    let mut x = shared.x();
    unsafe { write_reversed(dhkey, &x) };
    x.as_mut_slice().zeroize();
    0
}

unsafe extern "C" fn sha256(msg: *const u8, msg_len: u32, digest: *mut u8) -> i32 {
    if digest.is_null() || (msg.is_null() && msg_len != 0) {
        return -1;
    }
    let hash = Sha256::digest(unsafe { slice(msg, msg_len) });
    unsafe { core::ptr::copy_nonoverlapping(hash.as_ptr(), digest, hash.len()) };
    0
}

unsafe extern "C" fn hmac_sha256(
    key: *const u8,
    key_len: u32,
    msg: *const u8,
    msg_len: u32,
    digest: *mut u8,
) -> i32 {
    if digest.is_null() || key.is_null() || key_len == 0 || (msg.is_null() && msg_len != 0) {
        return -1;
    }
    let Ok(mut mac) = Hmac::<Sha256>::new_from_slice(unsafe { slice(key, key_len) }) else {
        return -1;
    };
    mac.update(unsafe { slice(msg, msg_len) });
    let tag = mac.finalize().into_bytes();
    unsafe { core::ptr::copy_nonoverlapping(tag.as_ptr(), digest, tag.len()) };
    0
}
