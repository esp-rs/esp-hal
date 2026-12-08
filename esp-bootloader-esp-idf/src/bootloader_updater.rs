//! # Bootloader updates with a recovery bootloader
//!
//! ## Overview
//!
//! The ROM loads the primary bootloader. When the primary bootloader does not load, the ROM loads
//! the recovery bootloader at the flash offset in the `RECOVERY_BOOTLOADER_FLASH_SECTOR` eFuse.
//! When neither bootloader loads, the chip does not start.
//!
//! [`BootloaderUpdater`] replaces the primary bootloader. Before it erases the primary
//! bootloader, the recovery bootloader holds a copy of a bootloader that starts. When an update
//! does not complete, for example because of a power loss, the ROM loads the recovery bootloader
//! at the next start.
//!
//! ## Usage
//!
//! 1. Write the new bootloader image to a staging partition, for example the passive OTA app
//!    partition.
//! 2. Call [`BootloaderUpdater::install`] with the staging partition.
//! 3. At each start, call [`BootloaderUpdater::booted_from_recovery`]. If it returns `true`, an
//!    update did not complete. Call [`BootloaderUpdater::restore`] or install the update again.
//!
//! ## Requirements
//!
//! - The `RECOVERY_BOOTLOADER_FLASH_SECTOR` eFuse contains the recovery bootloader offset divided
//!   by 0x1000. Burning an eFuse is permanent. For example, to put the recovery bootloader at
//!   0x3F0000, run `espefuse burn-efuse RECOVERY_BOOTLOADER_FLASH_SECTOR 0x3F0`.
//! - No partition overlaps the recovery bootloader.
//! - With Secure Boot, the staging partition contains the signed image with its signature sector.
//!   [`BootloaderUpdater`] copies the signature but does not check it. The ROM does not load an
//!   image with a bad signature and loads the recovery bootloader instead.
//!
//! ## Bootloader Partitions
//!
//! The partition table can contain the primary and the recovery bootloader as partitions of the
//! [`PartitionType::Bootloader`] type. Without these partitions, the primary bootloader starts at
//! the ROM's bootloader offset and the recovery bootloader starts at the offset in eFuse. The
//! maximum size of a bootloader is the space between the primary bootloader offset and the
//! partition table.
//!
//! ## Examples
//!
//! ```rust, no_run
//! #![no_std]
//! #![no_main]
//!
//! use esp_bootloader_esp_idf::{
//!     bootloader_updater::BootloaderUpdater,
//!     partitions::{self, AppPartitionSubType, PartitionType},
//! };
//! use esp_hal::flash::{Config, Flash};
//!
//! #[panic_handler]
//! fn panic(_: &core::panic::PanicInfo) -> ! {
//!     loop {}
//! }
//!
//! esp_bootloader_esp_idf::esp_app_desc!();
//!
//! #[esp_hal::main]
//! fn main() -> ! {
//!     let peripherals = esp_hal::init(esp_hal::Config::default());
//!     let mut flash = Flash::new(peripherals.FLASH, Config::default()).unwrap();
//!     let mut buffer = [0u8; partitions::PARTITION_TABLE_MAX_LEN];
//!
//!     let pt = partitions::read_partition_table(&mut flash, &mut buffer).unwrap();
//!     let staging = pt
//!         .find_partition(PartitionType::App(AppPartitionSubType::Ota1))
//!         .unwrap()
//!         .unwrap();
//!
//!     let mut updater = BootloaderUpdater::new(&mut flash, &mut buffer).unwrap();
//!     if updater.booted_from_recovery() {
//!         // The last update did not complete.
//!         updater.restore().unwrap();
//!     }
//!
//!     // Write the new bootloader image to `staging`, then:
//!     updater.install(staging).unwrap();
//!
//!     loop {}
//! }
//! ```

use core::ops::Range;

use crate::{
    flash::SECTOR_SIZE,
    partitions::{
        BootloaderPartitionSubType,
        Error,
        FlashStorage,
        PARTITION_TABLE_MAX_LEN,
        PARTITION_TABLE_OFFSET,
        PartitionEntry,
        PartitionTable,
        PartitionType,
        read_partition_table,
        verify_bootloader_image,
    },
};

/// Length of the first block of an image, which the copy writes last.
///
/// It is one flash encryption block and contains the image header magic byte.
const HEADER_BLOCK_LEN: u32 = 16;

/// Updates the primary bootloader and keeps a bootloader that starts in the recovery partition.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BootloaderUpdater<'a, 'd> {
    /// The flash that contains the bootloaders.
    flash: &'a mut FlashStorage<'d>,
    /// The partition of the primary bootloader, which the ROM loads first.
    primary: PartitionEntry,
    /// The partition of the recovery bootloader, which the ROM loads when the primary bootloader
    /// does not load.
    recovery: PartitionEntry,
    /// `true` when the ROM loaded the recovery bootloader at this start.
    booted_from_recovery: bool,
}

/// Flash offsets that the ROM uses to load the bootloaders.
#[derive(Clone, Copy)]
struct BootOffsets {
    /// The offset of the primary bootloader. Each chip has a fixed offset.
    primary: u32,
    /// The offset of the recovery bootloader from eFuse. `None` when the eFuse does not enable
    /// the recovery bootloader.
    recovery: Option<u32>,
    /// The offset of the bootloader that the ROM loaded at this start.
    booted: u32,
}

impl<'a, 'd> BootloaderUpdater<'a, 'd> {
    /// Creates a new instance of [`BootloaderUpdater`].
    ///
    /// Reads the partition table into `buffer`.
    ///
    /// # Errors
    ///
    /// - [`Error::InvalidState`] when the eFuse does not enable the recovery bootloader.
    /// - [`Error::Invalid`] when the partition table is not valid, when a bootloader partition is
    ///   not at the offset that the ROM uses, or when the recovery bootloader overlaps another
    ///   partition.
    #[cfg(not(feature = "std"))]
    pub fn new(
        flash: &'a mut FlashStorage<'d>,
        buffer: &mut [u8; PARTITION_TABLE_MAX_LEN],
    ) -> Result<Self, Error> {
        let offsets = BootOffsets {
            primary: esp_metadata_generated::property!("rom.bootloader_offset"),
            recovery: esp_hal::efuse::recovery_bootloader_offset(),
            booted: booted_bootloader_offset(),
        };
        Self::with_offsets(flash, buffer, offsets)
    }

    /// Creates a [`BootloaderUpdater`] from the given offsets.
    ///
    /// [`Self::new`] reads the offsets from the chip. Host tests have no chip and give mock
    /// offsets.
    fn with_offsets(
        flash: &'a mut FlashStorage<'d>,
        buffer: &mut [u8; PARTITION_TABLE_MAX_LEN],
        offsets: BootOffsets,
    ) -> Result<Self, Error> {
        // Without a recovery bootloader, an update that does not complete stops the chip.
        let recovery_offset = offsets.recovery.ok_or(Error::InvalidState)?;
        // A bootloader ends before the partition table.
        let max_len = PARTITION_TABLE_OFFSET
            .checked_sub(offsets.primary)
            .ok_or(Error::Invalid)?;

        let pt = read_partition_table(flash, buffer)?;
        let primary = bootloader_partition(
            &pt,
            BootloaderPartitionSubType::Primary,
            offsets.primary,
            max_len,
            "primary",
        )?;
        let recovery = bootloader_partition(
            &pt,
            BootloaderPartitionSubType::Recovery,
            recovery_offset,
            max_len,
            "recovery",
        )?;

        // A write to a bootloader partition must not erase other data. The check skips the
        // recovery entry of the table, which is the recovery partition itself.
        let partition_table =
            PARTITION_TABLE_OFFSET..PARTITION_TABLE_OFFSET + PARTITION_TABLE_MAX_LEN as u32;
        if overlap(&flash_range(&primary), &partition_table)
            || overlap(&flash_range(&recovery), &partition_table)
            || overlap(&flash_range(&recovery), &flash_range(&primary))
            || pt.iter().any(|entry| {
                entry.partition_type() != recovery.partition_type()
                    && overlap(&flash_range(&entry), &flash_range(&recovery))
            })
        {
            return Err(Error::Invalid);
        }

        Ok(Self {
            flash,
            primary,
            recovery,
            booted_from_recovery: offsets.booted == recovery_offset,
        })
    }

    /// Returns the partition of the primary bootloader.
    pub fn primary_partition(&self) -> PartitionEntry {
        self.primary
    }

    /// Returns the partition of the recovery bootloader.
    pub fn recovery_partition(&self) -> PartitionEntry {
        self.recovery
    }

    /// Returns whether the ROM loaded the recovery bootloader at this start.
    ///
    /// The ROM loads the recovery bootloader when the primary bootloader does not load, for example
    /// because an update did not complete.
    pub fn booted_from_recovery(&self) -> bool {
        self.booted_from_recovery
    }

    /// Installs the bootloader image in `staging` as the primary bootloader.
    ///
    /// The steps are:
    ///
    /// 1. Checks the image in `staging`. The image must be for the same chip as the running
    ///    bootloader and must fit in the bootloader partitions.
    /// 2. If the ROM loaded the primary bootloader, copies it to the recovery partition.
    /// 3. Copies the image to the primary partition.
    ///
    /// Each copy contains the whole partition, so it keeps a Secure Boot signature that follows
    /// the image. Each copy writes the image header last, and then checks the image.
    ///
    /// # Errors
    ///
    /// - [`Error::InvalidArgument`] when `staging` overlaps a bootloader partition.
    /// - [`Error::InvalidImage`] when `staging` or the running bootloader does not contain a valid
    ///   bootloader image, or when a copy is not valid.
    /// - Other variants when a flash access fails.
    pub fn install(&mut self, staging: PartitionEntry) -> Result<(), Error> {
        // The copies below erase the bootloader partitions, so they must not contain `staging`.
        if overlap(&flash_range(&staging), &flash_range(&self.primary))
            || overlap(&flash_range(&staging), &flash_range(&self.recovery))
        {
            return Err(Error::InvalidArgument);
        }

        // The running bootloader is the one that the ROM loaded at this start.
        let booted = if self.booted_from_recovery {
            self.recovery
        } else {
            self.primary
        };
        // Both images are copied between the bootloader partitions, so they must fit in both.
        let max_len = self.primary.len().min(self.recovery.len());
        let running = verify_bootloader_image(self.flash, &booted, max_len)?;
        let image = verify_bootloader_image(self.flash, &staging, max_len)?;
        // An image for another chip does not start.
        if image.chip_id != running.chip_id {
            return Err(Error::InvalidImage);
        }

        // After a recovery boot, the recovery partition already contains a bootloader that starts.
        if !self.booted_from_recovery {
            self.copy_bootloader(self.primary, self.recovery, running.len)?;
        }
        self.copy_bootloader(staging, self.primary, image.len)
    }

    /// Copies the recovery bootloader to the primary partition.
    ///
    /// Call this function when [`Self::booted_from_recovery`] returns `true`, to repair the
    /// primary bootloader.
    ///
    /// # Errors
    ///
    /// - [`Error::InvalidImage`] when the recovery partition does not contain a valid bootloader
    ///   image, or when the copy is not valid.
    /// - Other variants when a flash access fails.
    pub fn restore(&mut self) -> Result<(), Error> {
        let image = verify_bootloader_image(self.flash, &self.recovery, self.primary.len())?;
        self.copy_bootloader(self.recovery, self.primary, image.len)
    }

    /// Copies `from` to `to`, then checks that `to` contains a valid image of `image_len` bytes.
    fn copy_bootloader(
        &mut self,
        from: PartitionEntry,
        to: PartitionEntry,
        image_len: u32,
    ) -> Result<(), Error> {
        // A Secure Boot V2 signature sector follows the image at the next 4 KiB boundary, and the
        // signature covers the padding before it.
        let len = from.len().min(to.len());

        // Flash erases whole 4 KiB sectors.
        to.as_auto_flash_region(self.flash)
            .erase(0, len.next_multiple_of(SECTOR_SIZE))?;

        // The ROM does not load an image with an erased header, so a copy that does not complete
        // does not start.
        copy_range(self.flash, from, to, HEADER_BLOCK_LEN..len)?;
        copy_range(self.flash, from, to, 0..HEADER_BLOCK_LEN)?;

        // The copy must read back as a valid image of the same length.
        if verify_bootloader_image(self.flash, &to, to.len())?.len != image_len {
            return Err(Error::InvalidImage);
        }
        Ok(())
    }
}

/// Returns the bootloader partition from the partition table, or creates it if the table does
/// not contain it.
fn bootloader_partition(
    pt: &PartitionTable<'_>,
    subtype: BootloaderPartitionSubType,
    offset: u32,
    len: u32,
    label: &str,
) -> Result<PartitionEntry, Error> {
    match pt.find_partition(PartitionType::Bootloader(subtype))? {
        Some(entry) if entry.offset() == offset => Ok(entry),
        // The ROM loads the bootloader at `offset`, so a table entry at another offset is wrong.
        Some(_) => Err(Error::Invalid),
        None => Ok(PartitionEntry::new_bootloader(subtype, offset, len, label)),
    }
}

/// Copies the bytes in `range` of `from` to the same range of `to`.
fn copy_range(
    flash: &mut FlashStorage<'_>,
    from: PartitionEntry,
    to: PartitionEntry,
    range: Range<u32>,
) -> Result<(), Error> {
    let mut buffer = [0u8; 512];
    let mut offset = range.start;
    while offset < range.end {
        let chunk = &mut buffer[..(range.end - offset).min(512) as usize];
        from.as_auto_flash_region(flash).read(offset, chunk)?;
        to.as_auto_flash_region(flash).write(offset, chunk)?;
        offset += chunk.len() as u32;
    }
    Ok(())
}

/// Returns the flash addresses of `entry`.
fn flash_range(entry: &PartitionEntry) -> Range<u32> {
    entry.offset()..entry.offset() + entry.len()
}

/// Returns `true` when `a` and `b` have at least one address in common.
fn overlap(a: &Range<u32>, b: &Range<u32>) -> bool {
    a.start < b.end && b.start < a.end
}

/// Returns the flash offset of the bootloader that the ROM loaded.
#[cfg(not(feature = "std"))]
fn booted_bootloader_offset() -> u32 {
    unsafe extern "C" {
        fn ets_get_bootloader_offset() -> u32;
    }

    // The ROM keeps the offset in its data memory, outside the reclaimed memory. Code that reuses
    // the ROM data memory must read the offset first.
    // See <https://github.com/espressif/esp-idf/blob/63cfb033de58/components/esp_system/startup_funcs.c#L121-L130>.
    unsafe { ets_get_bootloader_offset() }
}

#[cfg(test)]
mod tests {
    use sha2::{Digest, Sha256};

    use super::*;
    use crate::partitions::{AppPartitionSubType, RawPartitionType};

    const PRIMARY: u32 = 0x2000;
    const RECOVERY: u32 = 0x30000;
    const STAGING: u32 = 0x10000;
    const FLASH_SIZE: u32 = 0x40000;
    const CHIP_ID: u16 = 0x14;

    const FROM_PRIMARY: BootOffsets = BootOffsets {
        primary: PRIMARY,
        recovery: Some(RECOVERY),
        booted: PRIMARY,
    };
    const FROM_RECOVERY: BootOffsets = BootOffsets {
        booted: RECOVERY,
        ..FROM_PRIMARY
    };

    const IMAGE_BODY_LEN: usize = 144;
    const IMAGE_LEN: usize = IMAGE_BODY_LEN + 32;

    /// Returns a bootloader image with two segments and an appended SHA-256 digest.
    fn image(fill: u8) -> [u8; IMAGE_LEN] {
        let mut image = [0u8; IMAGE_LEN];
        image[0] = 0xE9;
        image[1] = 2;
        image[12..14].copy_from_slice(&CHIP_ID.to_le_bytes());
        image[23] = 1;

        let mut pos = 24;
        let mut checksum = 0xEF;
        for (load_addr, len) in [(0x4080_0000u32, 64usize), (0x4081_0000, 32)] {
            image[pos..][..4].copy_from_slice(&load_addr.to_le_bytes());
            image[pos + 4..][..4].copy_from_slice(&(len as u32).to_le_bytes());
            pos += 8;
            for byte in &mut image[pos..][..len] {
                *byte = fill.wrapping_add(pos as u8);
                checksum ^= *byte;
                pos += 1;
            }
        }
        assert_eq!((pos + 1).next_multiple_of(16), IMAGE_BODY_LEN);
        image[IMAGE_BODY_LEN - 1] = checksum;

        let digest = Sha256::digest(&image[..IMAGE_BODY_LEN]);
        image[IMAGE_BODY_LEN..].copy_from_slice(&digest);
        image
    }

    /// Returns a Secure Boot V2 signature sector. It starts at the first sector after an image.
    fn signature(fill: u8) -> [u8; SECTOR_SIZE as usize] {
        let mut sector = [fill; SECTOR_SIZE as usize];
        sector[0] = 0xE7;
        sector
    }

    /// Returns a partition table without bootloader partitions. `ota_0` is the staging partition.
    fn partition_table() -> [u8; PARTITION_TABLE_MAX_LEN] {
        let entries: [(RawPartitionType, u8, u32, u32); 3] = [
            (RawPartitionType::Data, 0x02, 0x9000, 0x6000),
            (RawPartitionType::App, 0x10, STAGING, 0x10000),
            (RawPartitionType::App, 0x11, 0x20000, 0x10000),
        ];
        let mut table = [0xff; PARTITION_TABLE_MAX_LEN];
        for (row, &(raw_type, raw_subtype, offset, len)) in table.chunks_exact_mut(32).zip(&entries)
        {
            row.fill(0);
            row[..2].copy_from_slice(&0x50aau16.to_le_bytes());
            row[2] = raw_type as u8;
            row[3] = raw_subtype;
            row[4..8].copy_from_slice(&offset.to_le_bytes());
            row[8..12].copy_from_slice(&len.to_le_bytes());
        }

        #[cfg(feature = "validation")]
        {
            let entries_len = entries.len() * 32;
            let mut hasher = crate::crypto::Md5::new();
            hasher.update(&table[..entries_len]);
            let digest = hasher.finalize();
            table[entries_len..][..2].copy_from_slice(&0xebebu16.to_le_bytes());
            table[entries_len + 16..][..16].copy_from_slice(&digest);
        }
        table
    }

    fn test_flash() -> FlashStorage<'static> {
        let mut flash = FlashStorage::new();
        flash.erase(0, FLASH_SIZE).unwrap();
        flash
            .write(PARTITION_TABLE_OFFSET, &partition_table())
            .unwrap();
        flash
    }

    fn staging(flash: &mut FlashStorage<'static>) -> PartitionEntry {
        let mut buffer = [0u8; PARTITION_TABLE_MAX_LEN];
        read_partition_table(flash, &mut buffer)
            .unwrap()
            .find_partition(PartitionType::App(AppPartitionSubType::Ota0))
            .unwrap()
            .unwrap()
    }

    fn read<const N: usize>(flash: &mut FlashStorage<'static>, offset: u32) -> [u8; N] {
        let mut bytes = [0u8; N];
        flash.read(offset, &mut bytes).unwrap();
        bytes
    }

    fn install(
        flash: &mut FlashStorage<'static>,
        offsets: BootOffsets,
        staging: PartitionEntry,
    ) -> Result<(), Error> {
        let mut buffer = [0u8; PARTITION_TABLE_MAX_LEN];
        BootloaderUpdater::with_offsets(flash, &mut buffer, offsets)?.install(staging)
    }

    #[test]
    fn new_requires_recovery_efuse() {
        let mut flash = test_flash();
        let mut buffer = [0u8; PARTITION_TABLE_MAX_LEN];
        let offsets = BootOffsets {
            recovery: None,
            ..FROM_PRIMARY
        };

        let result = BootloaderUpdater::with_offsets(&mut flash, &mut buffer, offsets);
        assert_eq!(result.err(), Some(Error::InvalidState));
    }

    #[test]
    fn new_rejects_recovery_overlapping_partition() {
        let mut flash = test_flash();
        let mut buffer = [0u8; PARTITION_TABLE_MAX_LEN];
        let offsets = BootOffsets {
            recovery: Some(STAGING + 0x1000),
            ..FROM_PRIMARY
        };

        let result = BootloaderUpdater::with_offsets(&mut flash, &mut buffer, offsets);
        assert_eq!(result.err(), Some(Error::Invalid));
    }

    #[test]
    fn install_backs_up_primary_and_installs_staging() {
        let mut flash = test_flash();
        let old = image(0x11);
        let new = image(0x22);
        flash.write(PRIMARY, &old).unwrap();
        flash.write(STAGING, &new).unwrap();
        let staging = staging(&mut flash);

        install(&mut flash, FROM_PRIMARY, staging).unwrap();

        assert_eq!(read::<IMAGE_LEN>(&mut flash, RECOVERY), old);
        assert_eq!(read::<IMAGE_LEN>(&mut flash, PRIMARY), new);
    }

    #[test]
    fn install_after_recovery_boot_keeps_recovery() {
        let mut flash = test_flash();
        let old = image(0x11);
        let new = image(0x22);
        flash.write(RECOVERY, &old).unwrap();
        flash.write(PRIMARY, &old[..64]).unwrap();
        flash.write(STAGING, &new).unwrap();
        let staging = staging(&mut flash);

        install(&mut flash, FROM_RECOVERY, staging).unwrap();

        assert_eq!(read::<IMAGE_LEN>(&mut flash, RECOVERY), old);
        assert_eq!(read::<IMAGE_LEN>(&mut flash, PRIMARY), new);
    }

    #[test]
    fn install_copies_signature_sector() {
        const SIGNATURE_LEN: usize = SECTOR_SIZE as usize;

        let mut flash = test_flash();
        flash.write(PRIMARY, &image(0x11)).unwrap();
        flash
            .write(PRIMARY + SECTOR_SIZE, &signature(0x11))
            .unwrap();
        flash.write(STAGING, &image(0x22)).unwrap();
        flash
            .write(STAGING + SECTOR_SIZE, &signature(0x22))
            .unwrap();
        let staging = staging(&mut flash);

        install(&mut flash, FROM_PRIMARY, staging).unwrap();

        assert_eq!(
            read::<SIGNATURE_LEN>(&mut flash, RECOVERY + SECTOR_SIZE),
            signature(0x11)
        );
        assert_eq!(
            read::<SIGNATURE_LEN>(&mut flash, PRIMARY + SECTOR_SIZE),
            signature(0x22)
        );
    }

    #[test]
    fn install_rejects_image_with_wrong_digest() {
        let mut flash = test_flash();
        let old = image(0x11);
        let mut new = image(0x22);
        new[IMAGE_BODY_LEN] ^= 1;
        flash.write(PRIMARY, &old).unwrap();
        flash.write(STAGING, &new).unwrap();
        let staging = staging(&mut flash);

        let result = install(&mut flash, FROM_PRIMARY, staging);

        assert_eq!(result, Err(Error::InvalidImage));
        assert_eq!(read::<IMAGE_LEN>(&mut flash, PRIMARY), old);
        assert_eq!(read::<IMAGE_LEN>(&mut flash, RECOVERY), [0xff; IMAGE_LEN]);
    }

    #[test]
    fn restore_copies_recovery_to_primary() {
        let mut flash = test_flash();
        let old = image(0x11);
        flash.write(RECOVERY, &old).unwrap();
        let mut buffer = [0u8; PARTITION_TABLE_MAX_LEN];

        BootloaderUpdater::with_offsets(&mut flash, &mut buffer, FROM_RECOVERY)
            .unwrap()
            .restore()
            .unwrap();

        assert_eq!(read::<IMAGE_LEN>(&mut flash, PRIMARY), old);
    }
}
