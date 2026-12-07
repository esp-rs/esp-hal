# Migration Guide from 0.6.0 to 0.7.0

## Partition and OTA APIs

### Enable `unstable-hal`
Applications that use `partitions`, `ota`, `ota_updater` or `FlashStorage` enable the `unstable-hal` feature of `esp-bootloader-esp-idf` and `esp-hal/unstable`.

## Partitions

### Partition sub-type enums and `OtaImageState` are non-exhaustive

Add a wildcard arm to `match` expressions on these enums.

`PartitionEntry::partition_type()` returns the new variants for `tee_0`, `tee_1`, `esphttpd`, `tee_ota` and `recovery` instead of `PartitionType::Unknown`. Update code that finds these partitions through `PartitionType::Unknown`.

## Linker scripts

### The ESP32-S3 and ESP32-P4 reclaimed RAM is 8 KB smaller

The reclaimed RAM (`#[ram(reclaimed)]`) now holds 65552 bytes instead of 73744 bytes on the ESP32-S3, and 61440 bytes instead of 69632 bytes on the ESP32-P4. If your program puts more than that there, for example with `heap_allocator!(#[ram(reclaimed)] size: 64 * 1024)` on the ESP32-P4, it does not link. Reduce the size.

## partitions

### `PartitionType` has `Custom` and `Unknown` variants

Add arms for `PartitionType::Custom` and `PartitionType::Unknown` to each exhaustive `match` on `PartitionType`.

## Flash

### `FlashStorage` is now `esp_hal::flash::Flash`

Drop the `esp-storage` dependency and create the driver from `esp-hal`:

```rust
// before
let mut flash = esp_storage::FlashStorage::new(peripherals.FLASH);

// after
use esp_hal::flash::{Config, Flash};
let mut flash = Flash::new(peripherals.FLASH, Config::default()).unwrap();
```

On multi-core chips, the default config already parks the other core during flash operations, so `multicore_auto_park()` is no longer needed.

## Partitions

### `FlashRegion::write` no longer erases

Flash writes can only clear bits. Erase the range before writing it:

```rust
region.erase(0, 4096)?;
region.write(0, &data)?;
```

To keep the old read-modify-write behavior, wrap the region with `embedded_storage::nor_flash::RmwMultiwriteNorFlashStorage::new(region, &mut [0u8; 4096])`.

### `as_flash_region` returns a `Result`

```rust
// before
let region = entry.as_flash_region(&mut flash);

// after
let region = entry.as_flash_region(&mut flash)?;
```

It returns `Error::NotSupported` for partitions that are encrypted. Use `as_auto_flash_region` for partitions that may be encrypted (app, OTA data), or `as_encrypted_flash_region` for partitions that are always encrypted.

### NOR flash wrappers have been removed

`FlashRegion` implements `ReadNorFlash`, `NorFlash` and `MultiwriteNorFlash` directly. Replace `region.as_nor_flash()?` with `region`. The `ReadStorage`/`Storage` impls are gone. Use the inherent `read`/`write`/`erase` methods or the NOR flash traits instead.

## OTA

### `Ota` and `OtaUpdater` use `AutoFlashRegion`

Pass an `AutoFlashRegion` to `Ota::new`:

```rust
// before
let ota = Ota::new(ota_data.as_flash_region(&mut flash), count)?;

// after
let ota = Ota::new(ota_data.as_auto_flash_region(&mut flash), count)?;
```

`OtaUpdater::next_partition` returns an `AutoFlashRegion`. Erase each sector before writing the new image, as shown in the `ota/update` example.
