# esp-storage

[![Crates.io](https://img.shields.io/crates/v/esp-storage?labelColor=1C2C2E&color=C96329&logo=Rust&style=flat-square)](https://crates.io/crates/esp-storage)
[![docs.rs](https://img.shields.io/docsrs/esp-storage?labelColor=1C2C2E&color=C96329&logo=rust&style=flat-square)](https://docs.espressif.com/projects/rust/esp-storage/latest/)
![MSRV](https://img.shields.io/badge/MSRV-1.100.0-blue?labelColor=1C2C2E&style=flat-square)
![Crates.io](https://img.shields.io/crates/l/esp-storage?labelColor=1C2C2E&style=flat-square)
[![Matrix](https://img.shields.io/matrix/esp-rs:matrix.org?label=join%20matrix&labelColor=1C2C2E&color=BEC5C9&logo=matrix&style=flat-square)](https://matrix.to/#/#esp-rs:matrix.org)

> **Deprecated.** Use instead:
>
> - `esp_hal::flash::Flash` from [esp-hal](https://docs.espressif.com/projects/rust/esp-hal/latest/) for raw and encrypted flash I/O
>   (`read`, `write`, `erase`, `read_encrypted`, `write_encrypted`). This driver is unstable (requires the `unstable` feature of `esp-hal`).
>   It works on `u32` word buffers in DRAM at 4-byte-aligned offsets, does not erase before writing, and does not implement `embedded-storage` traits.
> - `FlashRegion`, `EncryptedFlashRegion` and `AutoFlashRegion` from [esp-bootloader-esp-idf](https://docs.espressif.com/projects/rust/esp-bootloader-esp-idf/latest/)
>   for byte-oriented, partition-scoped access, including encrypted partitions. These need the `unstable-hal` feature of
>   `esp-bootloader-esp-idf` and the `unstable` feature of `esp-hal`.
>   With the `embedded-storage` feature, `FlashRegion` implements `ReadNorFlash`, `NorFlash` and `MultiwriteNorFlash`.
>   For the read-modify-write behavior of the `Storage` trait, wrap it in `embedded_storage::nor_flash::RmwMultiwriteNorFlashStorage`.
>
> See [#6447](https://github.com/esp-rs/esp-hal/pull/6447) for migration notes.

This crate provides functionality to access ESP32 flash. Enable the
`embedded-storage` feature for [`embedded-storage`](https://github.com/rust-embedded-community/embedded-storage) trait implementations.

## Minimum Supported Rust Version (MSRV)

This crate is guaranteed to compile when using the latest stable Rust version at the time of the crate's release. It _might_ compile with older versions, but that may change in any new release, including patches.

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](../LICENSE-APACHE) or
  http://www.apache.org/licenses/LICENSE-2.0)
- MIT license ([LICENSE-MIT](../LICENSE-MIT) or http://opensource.org/licenses/MIT)

at your option.

### Contribution

Unless you explicitly state otherwise, any contribution intentionally submitted for inclusion in the
work by you, as defined in the Apache-2.0 license, shall be dual licensed as above, without any
additional terms or conditions.
