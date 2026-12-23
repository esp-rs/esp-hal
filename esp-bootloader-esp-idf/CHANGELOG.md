# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added


### Changed


### Fixed


### Removed


## [v0.7.0] - 2026-12-07

### Added

- `AppPartitionSubType::Tee0`, `AppPartitionSubType::Tee1`, `DataPartitionSubType::EspHttpd`, `DataPartitionSubType::TeeOta` and `BootloaderPartitionSubType::Recovery`. (#7017)
- `RECLAIMED_MEMORY_SIZE`, the size of the reclaimed memory in bytes. (#7005)
- ESP32-P4: The linker scripts support the `code-in-psram` option of esp-hal. (#6992)
- ESP32-S31: The linker scripts place `#[ram(unstable(psram))]` statics in `.psram.data`, after `.text`, and define `_psram_data_start`. (#6920)
- ESP32-S31: The linker scripts place `#[ram(unstable(psram, zeroed))]` statics in `.bss.psram`, after the code, and define `_psram_bss_start` and `_psram_bss_end`. (#6920)
- ESP32-S31: The linker scripts support the `code-in-psram` option of esp-hal. (#6919)
- `PartitionType::Custom` for application-defined partition types (0x40–0xFE). (#6640)
- `PartitionType::Unknown` for partition types and sub-types that the crate does not know. (#6640)
- `EncryptedFlashRegion` and `AutoFlashRegion` (plaintext or encrypted, depending on the partition). (#6447)
- Initial H4 support (#6297)

### Changed

- The crate no longer enables `esp-hal/unstable`. The partition table, flash and OTA APIs now need the new `unstable-hal` feature. (#7026)
- `AppPartitionSubType`, `DataPartitionSubType`, `BootloaderPartitionSubType`, `PartitionTablePartitionSubType`, `RawPartitionType` and `OtaImageState` are now `#[non_exhaustive]`. (#7017)
- MSRV is now 1.100.0. (#6864)
- `PartitionTable::booted_partition` reads the last entry of the DROM window, where ESP-IDF's bootloader maps the app. (#6475)
- Flash access now uses `esp_hal::flash::Flash` instead of `esp-storage`. (#6447)
- `FlashRegion` implements the `embedded-storage` NOR flash traits directly. (#6447)
- `FlashRegion::write` no longer erases implicitly. (#6447)
- `FlashRegion` writes must be 4-byte aligned and erases must be 4096-byte aligned. Unaligned calls return the new `Error::NotAligned`. (#6447)
- `PartitionEntry::as_flash_region` returns a `Result` and rejects encrypted partitions. (#6447)
- `Ota::new` takes an `AutoFlashRegion`, and `OtaUpdater::next_partition` returns one. (#6447)
- The partition of the running application is read-only. (#6447)
- The bootloader partition is treated as encrypted when flash encryption is enabled, matching ESP-IDF. (#6447)

### Fixed

- ESP32-C61: RAM and the `#[ram(reclaimed)]` region end 1 KB lower, below the ROM's data, as in ESP-IDF v6.1 (#6694)
- With flash encryption enabled, `tee_ota` partitions are now read and written as encrypted, as ESP-IDF does. (#7017)
- On the ESP32-S3 and the ESP32-P4, starting the APP core no longer overwrites data at the top of the reclaimed RAM. (#6986)
- `EspAppDesc::app_elf_sha256` could return zeros. (#6963)
- Chips with a CLIC: A trap before the trap vectors are set now spins in `_pre_init_trap`. (#6960)
- `PartitionEntry::sha256` no longer rejects app images and partitions larger than 16 MiB. (#6663)
- `PartitionEntry::partition_type`, `PartitionTable::find_partition`, and `OtaUpdater::new` no longer panic on a partition table with custom partition types or sub-types. (#6640)
- `OtaUpdater` no longer selects the running partition when OTA data was reset while running from `ota_0` without a factory partition. (#6567)
- `PartitionTable::booted_partition` finds an app stored above 16 MB of flash on the ESP32-C5 and C61. (#6475)
- `PartitionEntry::is_read_only` and `PartitionEntry::is_encrypted` no longer return each other's flag. (#6447)

### Removed

- `NorFlashRegion`, `EncryptedNorFlashRegion`, `FlashRegion::as_nor_flash`, `FlashRegion::as_nor_flash_encrypted`, and the `ReadStorage`/`Storage` impls. (#6447)

## [v0.6.0] - 2026-08-25

### Added

- Add ESP32-S31 support (#5922)
- `PartitionEntry::sha256()` for partition integrity checks (#6061)
- FlashRegion::as_nor_flash() and FlashRegion::as_nor_flash_encrypted() for NOR flash access with correct encryption semantics. (#5857)
- FlashRegionPlainNorFlash and FlashRegionEncryptedNorFlash wrapper types. (#5857)
- Error::NotSupported for incompatible partition/accessor combinations. (#5857)
- `OtaUpdater::reset_data()` to erase the OTA data partition and select the factory app (#5767)
- OTA / partition table support for ESP32-P4 (#5751)
- Inherent `read`, `write`, and `capacity` methods on [`FlashRegion`](crate::partitions::FlashRegion) (#5739)

### Changed

- ESP32-P4: Use ROM CRC32 / MD5 functions instead of the software fallback (#5400)
- `PartitionEntry` is now no longer lifetime-tied to `PartitionTable`. (#6056)
- `FlashRegion` supports transparent encryption support (#5810)
- updated defmt to 1.1 (#5752)
- `esp-bootloader-esp-idf` now directly depends on `esp-storage` (#5739)
- `embedded-storage` trait implementations are now an opt-in feature (non-default) (#5739)
- `PartitionEntry::as_embedded_storage` is deprecated in favor of [`PartitionEntry::as_flash_region`](crate::partitions::PartitionEntry::as_flash_region) (#5739)

### Fixed

- `FlashRegion::erase` no longer fails when erasing up to the end of the partition (e.g. the last sector or the whole partition) (#6045)
- `SOURCE_DATE_EPOCH` is now interpreted as seconds since the Unix epoch, as the reproducible-builds specification requires, and changing it re-runs the build script. (#6017)
- OTA select entries are now validated (CRC and state) before being read into Rust types, avoiding UB on corrupted flash (#5767)

### Removed

- Direct ReadNorFlash, NorFlash, and MultiwriteNorFlash impls on FlashRegion. (#5857)
- `as_embedded_storage` - use `as_flash_region` instead (#5739)

## [v0.5.0] - 2026-04-16

### Added

- `OtaUpdater::ota_data()` (#4413)
- Initial ESP32-C5 support (#4859)
- Initial ESP32-C61 support (#5187)

### Changed

- `Ota::new()` now takes `FlashRegion` by value (#4413)
- The section of `ESP_APP_DESC` has been changed to `.flash.appdesc` to align with the behavior of esptool (#4745)
- `esp_app_desc!` macro now accepts a `secure_version` argument (#5326)

## [v0.4.0] - 2025-10-30

### Added

- `OtaUpdater::next_partition` (#4339)

### Removed

- `OtaUpdater::with_next_partition` (#4339)

## [v0.3.0] - 2025-10-13

### Added

- `FlashRegion::partition_size` (#3902)
- `PartitionTable::booted_partition` (#3979)
- A new high-level OTA update helper, `OtaUpdater`, has been introduced. This simplifies the process of performing an OTA update by validating the partition table, finding the next available update slot, and handling the activation of the new image. (#4150)
- Support for partition tables with more than two OTA application partitions (up to 16). The OTA logic now correctly cycles through all available `ota_X` slots. (#4150)
- `PartitionTable::booted_partition()` function to determine which application partition is currently running by inspecting MMU registers. (#4150)
- `PartitionTable::iter()` to iterate over available partitions. (#4150)

### Changed

- The `ota` module's API has been updated to support a variable number of OTA partitions. `Ota::new` now requires the number of available OTA partitions. (#4150)
- `ota::Ota::current_slot()` and `set_current_slot()` have been replaced by the more explicit `current_app_partition()` and `set_current_app_partition()`, which now operate on `AppPartitionSubType`. (#4150)
- The `ota/update` example has been updated to use the new high-level `OtaUpdater`, demonstrating a simpler and safer update workflow. (#4150)

### Fixed

- FlashRegion: The `capacity` methods implemented for `embedded_storage::ReadStorage` and `embedded_storage::nor_flash::ReadNorFlash` now return the same value (#3902)
- Don't fail the build on long project names (#3905)
- FlashRegion: Fix off-by-one bug when bounds checking (#3977)
- Correctly set the `ESP_IDF_COMPATIBLE_VERSION` in the application descriptor. It was previously using the `MMU_PAGE_SIZE` configuration value by mistake. (#4150)

## [v0.2.0] - 2025-07-16

### Changed

- The `log` feature has been renamed to `log-04` (#3675)
- `defmt` and `log-04` can no longer be selected at the same time (#3675)
- A chip feature (e.g. `esp32`) is now required (#3688)
- Use ROM functions for MD5 (#3758)

### Fixed

- Fixed a problem with calculating the otadata checksum (#3629)

## [v0.1.0] - 2025-06-03

### Added

- Support ESP-IDF app descriptor (#3281)
- Support reading partition tables and conveniently read/write partition content (#3316)
- OTA-DATA partition support (#3354)

### Changed

- Bump Rust edition to 2024, bump MSRV to 1.86. (#3391, #3560)
- Update `defmt` to 1.0 (#3416)

[v0.1.0]: https://github.com/esp-rs/esp-hal/releases/tag/esp-bootloader-esp-idf-v0.1.0
[v0.2.0]: https://github.com/esp-rs/esp-hal/compare/esp-bootloader-esp-idf-v0.1.0...esp-bootloader-esp-idf-v0.2.0
[v0.3.0]: https://github.com/esp-rs/esp-hal/compare/esp-bootloader-esp-idf-v0.2.0...esp-bootloader-esp-idf-v0.3.0
[v0.4.0]: https://github.com/esp-rs/esp-hal/compare/esp-bootloader-esp-idf-v0.3.0...esp-bootloader-esp-idf-v0.4.0
[v0.5.0]: https://github.com/esp-rs/esp-hal/compare/esp-bootloader-esp-idf-v0.4.0...esp-bootloader-esp-idf-v0.5.0
[v0.6.0]: https://github.com/esp-rs/esp-hal/compare/esp-bootloader-esp-idf-v0.5.0...esp-bootloader-esp-idf-v0.6.0
[v0.7.0]: https://github.com/esp-rs/esp-hal/compare/esp-bootloader-esp-idf-v0.6.0...esp-bootloader-esp-idf-v0.7.0
[Unreleased]: https://github.com/esp-rs/esp-hal/compare/esp-bootloader-esp-idf-v0.7.0...HEAD
