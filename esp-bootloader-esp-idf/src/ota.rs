//! # Over The Air Updates (OTA)
//!
//! ## Overview
//! The OTA update mechanism allows a device to update itself based on data
//! received while the normal firmware is running (for example, over Wi-Fi,
//! Bluetooth or Ethernet).
//!
//! OTA requires configuring the Partition Tables of the device with at least
//! two OTA app slot partitions (i.e., ota_0 and ota_1) and an OTA Data
//! Partition.
//!
//! The OTA operation functions write a new app firmware image to whichever OTA
//! app slot that is currently not selected for booting. Once the image is
//! verified, the OTA Data partition is updated to specify that this image
//! should be used for the next boot.
//!
//! The general procedure to change the active slot:
//! - Read the partition table with [`crate::partitions::read_partition_table`].
//! - Find the `data`/`ota` partition.
//! - Initialize [`Ota`].
//! - Read the current slot and change the current slot.
//!
//! ## Application Rollback
//!
//! Application rollback is separate from selecting the next OTA slot. It
//! requires a second-stage bootloader built from source with
//! `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`. ESP-IDF leaves this option
//! disabled. The prebuilt bootloaders that `espflash` flashes follow that
//! default. Without this option, an image left in [`OtaImageState::New`] stays
//! selected and starts again after a crash.
//!
//! When the option is enabled, the bootloader and the application coordinate
//! through [`OtaImageState`]:
//!
//! - The application passes [`OtaImageState::New`] to [`Ota::set_current_app_partition`] or
//!   [`crate::ota_updater::OtaUpdater::activate_next_partition`] when activating the image.
//! - On the first boot, the bootloader changes the state to [`OtaImageState::PendingVerify`] and
//!   starts the image.
//! - The application must set [`OtaImageState::Valid`] if the image operates correctly, or
//!   [`OtaImageState::Invalid`] if it does not.
//! - If the state is still [`OtaImageState::PendingVerify`] on the next boot, the bootloader
//!   changes it to [`OtaImageState::Aborted`] and starts the previous working image.
//!
//! The bootloader does not select a slot in [`OtaImageState::Invalid`] or
//! [`OtaImageState::Aborted`]. Only OTA slots participate in rollback.
//!
//! For more details see <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/ota.html>
use crate::partitions::{
    AppPartitionSubType,
    AutoFlashRegion,
    DataPartitionSubType,
    Error,
    PartitionType,
};

const SLOT0_DATA_OFFSET: u32 = 0x0000;
const SLOT1_DATA_OFFSET: u32 = 0x1000;
const SLOT_SIZE: u32 = 0x1000;

const UNINITIALIZED_SEQUENCE: u32 = 0xffffffff;

/// Representation of the current OTA-data slot.
#[derive(Debug, PartialEq, Eq, Clone, Copy, Hash, strum::FromRepr)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
enum OtaDataSlot {
    /// If there is a `firmware` app-partition it's used. Otherwise OTA-0.
    None,
    /// OTA-0.
    Slot0,
    /// OTA-1.
    Slot1,
}

impl OtaDataSlot {
    /// The next logical OTA-data slot.
    fn next(&self) -> OtaDataSlot {
        match self {
            OtaDataSlot::None => OtaDataSlot::Slot0,
            OtaDataSlot::Slot0 => OtaDataSlot::Slot1,
            OtaDataSlot::Slot1 => OtaDataSlot::Slot0,
        }
    }

    fn offset(&self) -> u32 {
        match self {
            OtaDataSlot::None => SLOT0_DATA_OFFSET,
            OtaDataSlot::Slot0 => SLOT0_DATA_OFFSET,
            OtaDataSlot::Slot1 => SLOT1_DATA_OFFSET,
        }
    }
}

/// Image states stored in the OTA data partition.
///
/// The bootloader changes [`Self::New`] and [`Self::PendingVerify`] only when
/// it is built with `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`. See [Application
/// Rollback](crate::ota#application-rollback).
#[derive(Debug, PartialEq, Eq, Clone, Copy, Default, Hash, strum::FromRepr)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u32)]
#[non_exhaustive]
pub enum OtaImageState {
    /// New image, waiting for its first boot under application rollback.
    ///
    /// The application sets this state when activating an image. With
    /// `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`, the bootloader changes the
    /// state to [`Self::PendingVerify`] on the first boot. Without this option,
    /// the bootloader leaves the state unchanged and starts the image on every
    /// boot.
    New           = 0x0,

    /// Image started once, waiting for the application to confirm it.
    ///
    /// With `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`, the bootloader sets this
    /// state from [`Self::New`] before the first start. The application must
    /// set [`Self::Valid`] or [`Self::Invalid`] before the next reset. If the
    /// state is still [`Self::PendingVerify`] on the next boot, the bootloader
    /// changes it to [`Self::Aborted`] and does not start the image.
    PendingVerify = 0x1,

    /// Image confirmed as working by the application.
    ///
    /// The bootloader keeps this slot selected.
    Valid         = 0x2,

    /// Image marked as non-functional by the application.
    ///
    /// The bootloader does not select this slot.
    Invalid       = 0x3,

    /// Image that failed to confirm operability before reset.
    ///
    /// With `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`, the bootloader changes
    /// [`Self::PendingVerify`] to this state when an unconfirmed image reboots.
    /// The bootloader does not select this slot.
    Aborted       = 0x4,

    /// Slot with no operability information.
    ///
    /// The bootloader selects this slot without rollback checks.
    #[default]
    Undefined     = 0xFFFFFFFF,
}

impl TryFrom<u32> for OtaImageState {
    type Error = Error;

    fn try_from(value: u32) -> Result<Self, Self::Error> {
        OtaImageState::from_repr(value).ok_or(Error::Invalid)
    }
}

/// OTA selection entry structure (two copies in the OTA data partition).
/// Size of 32 bytes is friendly to flash encryption.
#[derive(Debug, Clone, Copy, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(C)]
struct OtaSelectEntry {
    /// OTA sequence number.
    pub ota_seq: u32,
    /// Sequence label (unused in the bootloader).
    pub seq_label: [u8; 20],
    /// OTA image state.
    pub ota_state: OtaImageState,
    /// CRC32 of the `ota_seq` field only.
    pub crc: u32,
}

impl OtaSelectEntry {
    /// An entry that selects nothing, as left by an erase on unencrypted flash.
    const EMPTY: Self = Self {
        ota_seq: UNINITIALIZED_SEQUENCE,
        seq_label: [0xff; 20],
        ota_state: OtaImageState::Undefined,
        crc: UNINITIALIZED_SEQUENCE,
    };

    /// Reads the entry at `offset`, or `None` if it fails validation.
    ///
    /// Errors from the flash itself are still returned as errors.
    fn read_valid<'a, 'd>(
        region: &mut AutoFlashRegion<'a, 'd>,
        offset: u32,
    ) -> Result<Option<Self>, Error> {
        match Self::read(region, offset) {
            Ok(entry) => Ok(Some(entry)),
            Err(Error::Invalid) => Ok(None),
            Err(other) => Err(other),
        }
    }

    fn read<'a, 'd>(region: &mut AutoFlashRegion<'a, 'd>, offset: u32) -> Result<Self, Error> {
        fn is_valid(buffer: &[u8]) -> bool {
            let ota_seq = u32::from_le_bytes(unwrap!(buffer[0..4].try_into()));
            let ota_state = u32::from_le_bytes(unwrap!(buffer[24..28].try_into()));
            let crc = u32::from_le_bytes(unwrap!(buffer[28..32].try_into()));

            if ota_seq == u32::MAX && ota_state == OtaImageState::Undefined as u32 {
                return true;
            }

            if OtaImageState::try_from(ota_state).is_err() {
                return false;
            }

            let calculated_crc = crate::crypto::Crc32::new().crc(&ota_seq.to_le_bytes());

            crc == calculated_crc
        }

        let mut buffer = [0u8; 32];
        region.read(offset, &mut buffer)?;

        if !is_valid(&buffer) {
            return Err(Error::Invalid);
        }

        let entry: *mut OtaSelectEntry = &mut buffer as *mut _ as *mut OtaSelectEntry;
        let entry = unsafe { *entry };
        Ok(entry)
    }

    fn write<'a, 'd>(
        &mut self,
        region: &mut AutoFlashRegion<'a, 'd>,
        offset: u32,
    ) -> Result<(), Error> {
        let bytes: &mut [u8; 32] = unwrap!(
            unsafe { core::slice::from_raw_parts_mut(self as *mut _ as *mut u8, 0x20) }.try_into()
        );
        write_slot(region, offset, bytes)
    }
}

/// Erases the OTA-data slot at `offset` and programs `bytes` into it.
///
/// Programming can only clear bits, so the slot has to be erased explicitly
/// before it is rewritten.
fn write_slot(
    region: &mut AutoFlashRegion<'_, '_>,
    offset: u32,
    bytes: &[u8; 32],
) -> Result<(), Error> {
    region.erase(offset, offset + SLOT_SIZE)?;
    region.write(offset, bytes)
}

/// Reads and updates the OTA-data partition.
///
/// For a higher-level API, see [crate::ota_updater::OtaUpdater].
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Ota<'a, 'd> {
    flash: AutoFlashRegion<'a, 'd>,
    ota_partition_count: usize,
}

impl<'a, 'd> Ota<'a, 'd> {
    /// Creates a new [Ota] instance from the given [AutoFlashRegion] and the count of OTA app
    /// partitions (not including "firmware", "test" and TEE partitions).
    ///
    /// # Errors
    /// A [Error::InvalidPartition] if the given flash region
    /// doesn't represent a Data/Ota partition or the size is unexpected.
    ///
    /// [Error::InvalidArgument] if the `ota_partition_count` exceeds the maximum or if it's 0.
    pub fn new(
        flash: AutoFlashRegion<'a, 'd>,
        ota_partition_count: usize,
    ) -> Result<Ota<'a, 'd>, Error> {
        if ota_partition_count == 0 || ota_partition_count > 16 {
            return Err(Error::InvalidArgument);
        }

        if flash.capacity() != 0x2000
            || flash.partition_type() != PartitionType::Data(DataPartitionSubType::Ota)
        {
            return Err(Error::InvalidPartition {
                expected_size: 0x2000,
                expected_type: PartitionType::Data(DataPartitionSubType::Ota),
            });
        }

        Ok(Ota {
            flash,
            ota_partition_count,
        })
    }

    /// Returns the currently selected app partition.
    ///
    /// This might not be the booted partition if the bootloader failed to boot
    /// the partition and felt back to the last known working app partition.
    ///
    /// See [crate::partitions::PartitionTable::booted_partition] to get the booted
    /// partition.
    pub fn current_app_partition(&mut self) -> Result<AppPartitionSubType, Error> {
        let (seq0, seq1) = self.get_slot_seq()?;

        let slot = if seq0 == UNINITIALIZED_SEQUENCE && seq1 == UNINITIALIZED_SEQUENCE {
            AppPartitionSubType::Factory
        } else if seq0 == UNINITIALIZED_SEQUENCE {
            AppPartitionSubType::from_ota_app_number(
                ((seq1 - 1) % self.ota_partition_count as u32) as u8,
            )?
        } else if seq1 == UNINITIALIZED_SEQUENCE || seq0 > seq1 {
            AppPartitionSubType::from_ota_app_number(
                ((seq0 - 1) % self.ota_partition_count as u32) as u8,
            )?
        } else {
            let counter = u32::max(seq0, seq1) - 1;
            AppPartitionSubType::from_ota_app_number(
                (counter % self.ota_partition_count as u32) as u8,
            )?
        };

        Ok(slot)
    }

    /// Returns the sequence numbers of both OTA-data slots.
    ///
    /// A slot that fails validation counts as uninitialized while the other
    /// slot is valid. The bootloader also boots from the valid slot in this
    /// case. A reset between the erase and the write of a slot leaves the slot
    /// erased. With flash encryption, an erased slot decrypts to arbitrary
    /// bytes and fails validation. The next slot switch overwrites the slot.
    /// See <https://github.com/espressif/esp-idf/blob/c5e77756710dae3ffa794b3c55698470e3c7d686/components/bootloader_support/src/bootloader_common_loader.c#L151-L175>.
    ///
    /// # Errors
    ///
    /// [Error::Invalid] if neither slot is valid.
    fn get_slot_seq(&mut self) -> Result<(u32, u32), Error> {
        let entry0 = OtaSelectEntry::read_valid(&mut self.flash, SLOT0_DATA_OFFSET)?;
        let entry1 = OtaSelectEntry::read_valid(&mut self.flash, SLOT1_DATA_OFFSET)?;

        match (entry0, entry1) {
            (None, None) => Err(Error::Invalid),
            (entry0, entry1) => Ok((
                entry0.map_or(UNINITIALIZED_SEQUENCE, |entry| entry.ota_seq),
                entry1.map_or(UNINITIALIZED_SEQUENCE, |entry| entry.ota_seq),
            )),
        }
    }

    /// Sets the currently active OTA-slot and its [`OtaImageState`].
    ///
    /// The state goes into the same flash write as the slot switch, so a reset
    /// can't leave the new slot selected with a stale state. Pass
    /// [`OtaImageState::New`] to start a [rollback](crate::ota#application-rollback)
    /// trial, otherwise [`OtaImageState::Undefined`].
    ///
    /// If `app` is already selected, only its state is written.
    ///
    /// Passing [AppPartitionSubType::Factory] will reset the OTA-data and ignore `state`.
    ///
    /// # Errors
    ///
    /// [Error::InvalidArgument] if `app` is neither [AppPartitionSubType::Factory] nor an OTA app
    /// partition, or if the OTA app partition number exceeds the value given to the constructor.
    pub fn set_current_app_partition(
        &mut self,
        app: AppPartitionSubType,
        state: OtaImageState,
    ) -> Result<(), Error> {
        if app == AppPartitionSubType::Factory {
            write_slot(&mut self.flash, SLOT0_DATA_OFFSET, &[0xffu8; 0x20])?;
            write_slot(&mut self.flash, SLOT1_DATA_OFFSET, &[0xffu8; 0x20])?;
            return Ok(());
        }

        if !app.is_ota() {
            // cannot switch to the test partition - it's a partition
            // which special built bootloaders will boot depending on the state of a pin.
            // TEE app slots are selected through the TEE OTA data partition instead.
            return Err(Error::InvalidArgument);
        }

        let ota_app_index = app.ota_app_number();
        if ota_app_index >= self.ota_partition_count as u8 {
            return Err(Error::InvalidArgument);
        }

        let current = self.current_app_partition()?;

        // no need to update any sequence if the partition isn't changed
        if current != app {
            // the bootloader will look at the two slots in ota-data and get the highest sequence
            // number
            //
            // the booted ota-app-partition is the sequence-nr modulo the number of
            // ota-app-partitions

            // calculate the needed increment of the sequence-number to select the requested OTA-app
            // partition
            let inc = if current == AppPartitionSubType::Factory {
                (((app.ota_app_number()) as i32 + 1) + (self.ota_partition_count as i32)) as u32
                    % self.ota_partition_count as u32
            } else {
                ((((app.ota_app_number()) as i32) - ((current.ota_app_number()) as i32))
                    + (self.ota_partition_count as i32)) as u32
                    % self.ota_partition_count as u32
            };

            // the slot we need to write the new sequence number to
            let slot = self.current_slot()?.next();

            let (seq0, seq1) = self.get_slot_seq()?;
            let new_seq = {
                if seq0 == UNINITIALIZED_SEQUENCE && seq1 == UNINITIALIZED_SEQUENCE {
                    // no ota-app partition is selected
                    inc
                } else if seq0 == UNINITIALIZED_SEQUENCE {
                    // seq1 is the sequence number to increment
                    seq1 + inc
                } else if seq1 == UNINITIALIZED_SEQUENCE {
                    // seq0 is the sequence number to increment
                    seq0 + inc
                } else {
                    u32::max(seq0, seq1) + inc
                }
            };

            let crc = crate::crypto::Crc32::new();
            let checksum = crc.crc(&new_seq.to_le_bytes());

            // The slot to replace can fail validation. Start from an empty entry in that case.
            let mut buffer = OtaSelectEntry::read_valid(&mut self.flash, slot.offset())?
                .unwrap_or(OtaSelectEntry::EMPTY);
            buffer.ota_seq = new_seq;
            buffer.ota_state = state;
            buffer.crc = checksum;
            buffer.write(&mut self.flash, slot.offset())?;
        } else {
            // The caller still asked for `state`; it's one write to the current entry either way.
            self.set_current_ota_state(state)?;
        }

        Ok(())
    }

    // determine the current ota-data slot by checking the sequence numbers
    fn current_slot(&mut self) -> Result<OtaDataSlot, Error> {
        let (seq0, seq1) = self.get_slot_seq()?;

        let slot = if seq0 == UNINITIALIZED_SEQUENCE && seq1 == UNINITIALIZED_SEQUENCE {
            OtaDataSlot::None
        } else if seq0 == UNINITIALIZED_SEQUENCE {
            OtaDataSlot::Slot1
        } else if seq1 == UNINITIALIZED_SEQUENCE || seq0 > seq1 {
            OtaDataSlot::Slot0
        } else {
            OtaDataSlot::Slot1
        };
        Ok(slot)
    }

    /// Sets the [`OtaImageState`] of the currently selected slot.
    ///
    /// # Errors
    ///
    /// [`Error::InvalidState`] if no partition is currently selected.
    pub fn set_current_ota_state(&mut self, state: OtaImageState) -> Result<(), Error> {
        if let (UNINITIALIZED_SEQUENCE, UNINITIALIZED_SEQUENCE) = self.get_slot_seq()? {
            Err(Error::InvalidState)
        } else {
            let offset = self.current_slot()?.offset();
            let mut buffer = OtaSelectEntry::read(&mut self.flash, offset)?;
            buffer.ota_state = state;
            buffer.write(&mut self.flash, offset)?;
            Ok(())
        }
    }

    /// Returns the [`OtaImageState`] of the currently selected slot.
    ///
    /// # Errors
    ///
    /// [`Error::InvalidState`] if no partition is currently selected.
    pub fn current_ota_state(&mut self) -> Result<OtaImageState, Error> {
        if let (UNINITIALIZED_SEQUENCE, UNINITIALIZED_SEQUENCE) = self.get_slot_seq()? {
            Err(Error::InvalidState)
        } else {
            let offset = self.current_slot()?.offset();
            let buffer = OtaSelectEntry::read(&mut self.flash, offset)?;
            Ok(buffer.ota_state)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::partitions::{FlashStorage, PartitionEntry};

    const PARTITION_RAW: [u8; 32] = [
        0xaa, 0x50, // MAGIC
        1,    // TYPE = DATA
        0,    // SUBTYPE = OTA
        0, 0, 0, 0, // OFFSET
        0, 0x20, 0, 0, // LEN (0x2000)
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, // LABEL
        0, 0, 0, 0, // FLAGS
    ];

    const SLOT_INITIAL: &[u8] = &[
        255u8, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255,
        255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255,
    ];

    const SLOT_COUNT_1_UNDEFINED: &[u8] = &[
        1u8, 0, 0, 0, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255,
        255, 255, 255, 255, 255, 255, 255, 255, 255, 154, 152, 67, 71,
    ];

    const SLOT_COUNT_1_VALID: &[u8] = &[
        1u8, 0, 0, 0, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255,
        255, 255, 255, 255, 255, 2, 0, 0, 0, 154, 152, 67, 71,
    ];

    const SLOT_COUNT_2_NEW: &[u8] = &[
        2, 0, 0, 0, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255,
        255, 255, 255, 255, 0, 0, 0, 0, 116, 55, 246, 85,
    ];

    const SLOT_COUNT_3_PENDING: &[u8] = &[
        3, 0, 0, 0, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255,
        255, 255, 255, 255, 1, 0, 0, 0, 17, 80, 74, 237,
    ];

    fn ota_region<'a>(
        flash: &'a mut FlashStorage<'static>,
        binary: [u8; 32],
    ) -> AutoFlashRegion<'a, 'static> {
        PartitionEntry { binary }.as_auto_flash_region(flash)
    }

    fn init_ota_flash(flash: &mut FlashStorage<'static>) {
        flash.erase(0, 0x2000).unwrap();
    }

    fn read_slot(flash: &mut FlashStorage<'static>, offset: u32) -> [u8; 0x20] {
        let mut buf = [0u8; 0x20];
        flash.read(offset, &mut buf).unwrap();
        buf
    }

    #[test]
    fn test_initial_state_and_next_slot() {
        let mut flash = FlashStorage::new();
        init_ota_flash(&mut flash);

        let mock_region = ota_region(&mut flash, PARTITION_RAW);

        let mut sut = Ota::new(mock_region, 2).unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Factory
        );
        assert_eq!(
            sut.current_ota_state(),
            Err(crate::partitions::Error::InvalidState)
        );
        assert_eq!(
            sut.set_current_ota_state(OtaImageState::New),
            Err(crate::partitions::Error::InvalidState)
        );
        assert_eq!(
            sut.current_ota_state(),
            Err(crate::partitions::Error::InvalidState)
        );

        sut.set_current_app_partition(AppPartitionSubType::Ota0, OtaImageState::Undefined)
            .unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota0
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::Undefined));

        assert_eq!(&read_slot(&mut flash, 0x0000)[..], SLOT_COUNT_1_UNDEFINED);
        assert_eq!(&read_slot(&mut flash, 0x1000)[..], SLOT_INITIAL);
    }

    #[test]
    fn test_slot0_valid_next_slot() {
        let mut flash = FlashStorage::new();
        init_ota_flash(&mut flash);
        flash.write(0x0000, SLOT_COUNT_1_VALID).unwrap();
        flash.write(0x1000, SLOT_INITIAL).unwrap();

        let mock_region = ota_region(&mut flash, PARTITION_RAW);

        let mut sut = Ota::new(mock_region, 2).unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota0
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::Valid));

        sut.set_current_app_partition(AppPartitionSubType::Ota1, OtaImageState::New)
            .unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota1
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::New));

        assert_eq!(&read_slot(&mut flash, 0x0000)[..], SLOT_COUNT_1_VALID);
        assert_eq!(&read_slot(&mut flash, 0x1000)[..], SLOT_COUNT_2_NEW);
    }

    #[test]
    fn test_activate_current_partition_sets_state() {
        let mut flash = FlashStorage::new();
        init_ota_flash(&mut flash);
        flash.write(0x0000, SLOT_COUNT_1_VALID).unwrap();
        flash.write(0x1000, SLOT_INITIAL).unwrap();

        let mock_region = ota_region(&mut flash, PARTITION_RAW);

        let mut sut = Ota::new(mock_region, 2).unwrap();
        sut.set_current_app_partition(AppPartitionSubType::Ota0, OtaImageState::Undefined)
            .unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota0
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::Undefined));

        // only the state changes: same slot, same sequence number
        assert_eq!(&read_slot(&mut flash, 0x0000)[..], SLOT_COUNT_1_UNDEFINED);
        assert_eq!(&read_slot(&mut flash, 0x1000)[..], SLOT_INITIAL);
    }

    #[test]
    fn test_slot1_new_next_slot() {
        let mut flash = FlashStorage::new();
        init_ota_flash(&mut flash);
        flash.write(0x0000, SLOT_COUNT_1_VALID).unwrap();
        flash.write(0x1000, SLOT_COUNT_2_NEW).unwrap();

        let mock_region = ota_region(&mut flash, PARTITION_RAW);

        let mut sut = Ota::new(mock_region, 2).unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota1
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::New));

        sut.set_current_app_partition(AppPartitionSubType::Ota0, OtaImageState::PendingVerify)
            .unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota0
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::PendingVerify));

        assert_eq!(&read_slot(&mut flash, 0x0000)[..], SLOT_COUNT_3_PENDING);
        assert_eq!(&read_slot(&mut flash, 0x1000)[..], SLOT_COUNT_2_NEW);
    }

    #[test]
    fn test_multi_updates() {
        let mut flash = FlashStorage::new();
        init_ota_flash(&mut flash);

        let mock_region = ota_region(&mut flash, PARTITION_RAW);

        let mut sut = Ota::new(mock_region, 2).unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Factory
        );
        assert_eq!(
            sut.current_ota_state(),
            Err(crate::partitions::Error::InvalidState)
        );

        sut.set_current_app_partition(AppPartitionSubType::Ota0, OtaImageState::PendingVerify)
            .unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota0
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::PendingVerify));

        sut.set_current_app_partition(AppPartitionSubType::Ota1, OtaImageState::New)
            .unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota1
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::New));

        sut.set_current_app_partition(AppPartitionSubType::Ota0, OtaImageState::Aborted)
            .unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota0
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::Aborted));

        // setting same app partition again
        sut.set_current_app_partition(AppPartitionSubType::Ota0, OtaImageState::Valid)
            .unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota0
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::Valid));
    }

    #[test]
    fn test_multi_updates_4_apps() {
        let mut flash = FlashStorage::new();
        init_ota_flash(&mut flash);

        let mock_region = ota_region(&mut flash, PARTITION_RAW);

        let mut sut = Ota::new(mock_region, 4).unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Factory
        );
        assert_eq!(
            sut.current_ota_state(),
            Err(crate::partitions::Error::InvalidState)
        );

        sut.set_current_app_partition(AppPartitionSubType::Ota0, OtaImageState::PendingVerify)
            .unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota0
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::PendingVerify));

        sut.set_current_app_partition(AppPartitionSubType::Ota1, OtaImageState::New)
            .unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota1
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::New));

        sut.set_current_app_partition(AppPartitionSubType::Ota2, OtaImageState::Aborted)
            .unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota2
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::Aborted));

        sut.set_current_app_partition(AppPartitionSubType::Ota3, OtaImageState::Valid)
            .unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota3
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::Valid));

        // going back to a previous app image
        sut.set_current_app_partition(AppPartitionSubType::Ota2, OtaImageState::Invalid)
            .unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota2
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::Invalid));

        assert_eq!(
            sut.set_current_app_partition(AppPartitionSubType::Ota5, OtaImageState::Undefined),
            Err(crate::partitions::Error::InvalidArgument)
        );

        assert_eq!(
            sut.set_current_app_partition(AppPartitionSubType::Test, OtaImageState::Undefined),
            Err(crate::partitions::Error::InvalidArgument)
        );

        assert_eq!(
            sut.set_current_app_partition(AppPartitionSubType::Tee0, OtaImageState::Undefined),
            Err(crate::partitions::Error::InvalidArgument)
        );
    }

    #[test]
    fn test_multi_updates_skip_parts() {
        let mut flash = FlashStorage::new();
        init_ota_flash(&mut flash);

        let mock_region = ota_region(&mut flash, PARTITION_RAW);

        let mut sut = Ota::new(mock_region, 16).unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Factory
        );
        assert_eq!(
            sut.current_ota_state(),
            Err(crate::partitions::Error::InvalidState)
        );

        sut.set_current_app_partition(AppPartitionSubType::Ota10, OtaImageState::Undefined)
            .unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota10
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::Undefined));

        sut.set_current_app_partition(AppPartitionSubType::Ota14, OtaImageState::Undefined)
            .unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota14
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::Undefined));

        sut.set_current_app_partition(AppPartitionSubType::Ota5, OtaImageState::Undefined)
            .unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota5
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::Undefined));
    }

    #[test]
    fn test_ota_slot_next() {
        assert_eq!(OtaDataSlot::None.next(), OtaDataSlot::Slot0);
        assert_eq!(OtaDataSlot::Slot0.next(), OtaDataSlot::Slot1);
        assert_eq!(OtaDataSlot::Slot1.next(), OtaDataSlot::Slot0);
    }

    #[test]
    fn test_read_erased_slot() {
        let mut flash = FlashStorage::new();
        init_ota_flash(&mut flash);

        let mut region = ota_region(&mut flash, PARTITION_RAW);
        let entry = OtaSelectEntry::read(&mut region, SLOT0_DATA_OFFSET).unwrap();
        assert_eq!(entry.ota_seq, UNINITIALIZED_SEQUENCE);
        assert_eq!(entry.seq_label, [0xff; 20]);
        assert_eq!(entry.ota_state, OtaImageState::Undefined);
        assert_eq!(entry.crc, UNINITIALIZED_SEQUENCE);
    }

    #[test]
    fn test_read_valid_slot() {
        let mut flash = FlashStorage::new();
        init_ota_flash(&mut flash);
        flash.write(0x0000, SLOT_COUNT_1_VALID).unwrap();

        let mut region = ota_region(&mut flash, PARTITION_RAW);
        let entry = OtaSelectEntry::read(&mut region, SLOT0_DATA_OFFSET).unwrap();
        assert_eq!(entry.ota_seq, 1);
        assert_eq!(entry.ota_state, OtaImageState::Valid);
    }

    #[test]
    fn test_read_rejects_bad_crc() {
        let mut flash = FlashStorage::new();
        init_ota_flash(&mut flash);

        let mut slot = [0u8; 32];
        slot.copy_from_slice(SLOT_COUNT_1_UNDEFINED);
        slot[31] ^= 0xff;
        flash.write(0x0000, &slot).unwrap();

        let mut region = ota_region(&mut flash, PARTITION_RAW);
        assert_matches!(
            OtaSelectEntry::read(&mut region, SLOT0_DATA_OFFSET),
            Err(crate::partitions::Error::Invalid)
        );
    }

    #[test]
    fn test_read_rejects_unknown_ota_state() {
        let mut flash = FlashStorage::new();
        init_ota_flash(&mut flash);

        let ota_seq = 1u32;
        let crc = crate::crypto::Crc32::new().crc(&ota_seq.to_le_bytes());
        let mut slot = [0xffu8; 32];
        slot[0..4].copy_from_slice(&ota_seq.to_le_bytes());
        slot[24..28].copy_from_slice(&0x1234_5678u32.to_le_bytes());
        slot[28..32].copy_from_slice(&crc.to_le_bytes());
        flash.write(0x0000, &slot).unwrap();

        let mut region = ota_region(&mut flash, PARTITION_RAW);
        assert_matches!(
            OtaSelectEntry::read(&mut region, SLOT0_DATA_OFFSET),
            Err(crate::partitions::Error::Invalid)
        );
    }

    #[test]
    fn test_read_rejects_erased_seq_with_non_erased_state() {
        let mut flash = FlashStorage::new();
        init_ota_flash(&mut flash);

        let mut slot = [0xffu8; 32];
        slot[24..28].copy_from_slice(&(OtaImageState::Valid as u32).to_le_bytes());
        flash.write(0x0000, &slot).unwrap();

        let mut region = ota_region(&mut flash, PARTITION_RAW);
        assert_matches!(
            OtaSelectEntry::read(&mut region, SLOT0_DATA_OFFSET),
            Err(crate::partitions::Error::Invalid)
        );
    }

    const SLOT_COUNT_3_UNDEFINED: &[u8] = &[
        3, 0, 0, 0, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255,
        255, 255, 255, 255, 255, 255, 255, 255, 17, 80, 74, 237,
    ];

    /// Arbitrary bytes, like an erased slot read through flash decryption
    const SLOT_ERASED_ENCRYPTED: [u8; 32] = [
        0x5a, 0x17, 0xc3, 0x8e, 0x21, 0xb4, 0x6f, 0x90, 0x3d, 0xe8, 0x72, 0x0b, 0x99, 0x44, 0xa1,
        0x5e, 0x08, 0xd7, 0x36, 0xfa, 0x6c, 0x13, 0x85, 0xbe, 0x47, 0x2a, 0xe1, 0x9c, 0x70, 0x0f,
        0xd3, 0x58,
    ];

    fn corrupt_slot() -> [u8; 32] {
        let mut corrupt = [0u8; 32];
        corrupt.copy_from_slice(SLOT_COUNT_1_UNDEFINED);
        corrupt[31] ^= 0xff;
        corrupt
    }

    #[test]
    fn test_corrupt_slot0_uses_slot1() {
        let mut flash = FlashStorage::new();
        init_ota_flash(&mut flash);
        flash.write(0x0000, &corrupt_slot()).unwrap();
        flash.write(0x1000, SLOT_COUNT_2_NEW).unwrap();

        let region = ota_region(&mut flash, PARTITION_RAW);
        let mut sut = Ota::new(region, 2).unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota1
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::New));

        // the switch overwrites the corrupt slot
        sut.set_current_app_partition(AppPartitionSubType::Ota0, OtaImageState::Undefined)
            .unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota0
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::Undefined));

        assert_eq!(&read_slot(&mut flash, 0x0000)[..], SLOT_COUNT_3_UNDEFINED);
        assert_eq!(&read_slot(&mut flash, 0x1000)[..], SLOT_COUNT_2_NEW);
    }

    #[test]
    fn test_erased_encrypted_slot1_uses_slot0() {
        let mut flash = FlashStorage::new();
        init_ota_flash(&mut flash);
        flash.write(0x0000, SLOT_COUNT_1_VALID).unwrap();
        flash.write(0x1000, &SLOT_ERASED_ENCRYPTED).unwrap();

        let region = ota_region(&mut flash, PARTITION_RAW);
        let mut sut = Ota::new(region, 2).unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota0
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::Valid));

        sut.set_current_app_partition(AppPartitionSubType::Ota1, OtaImageState::New)
            .unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota1
        );
        assert_eq!(sut.current_ota_state(), Ok(OtaImageState::New));

        assert_eq!(&read_slot(&mut flash, 0x0000)[..], SLOT_COUNT_1_VALID);
        assert_eq!(&read_slot(&mut flash, 0x1000)[..], SLOT_COUNT_2_NEW);
    }

    #[test]
    fn test_corrupt_slot_next_to_empty_slot_selects_factory() {
        let mut flash = FlashStorage::new();
        init_ota_flash(&mut flash);
        flash.write(0x1000, &SLOT_ERASED_ENCRYPTED).unwrap();

        let region = ota_region(&mut flash, PARTITION_RAW);
        let mut sut = Ota::new(region, 2).unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Factory
        );

        sut.set_current_app_partition(AppPartitionSubType::Ota0, OtaImageState::Undefined)
            .unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Ota0
        );
        assert_eq!(&read_slot(&mut flash, 0x0000)[..], SLOT_COUNT_1_UNDEFINED);
    }

    #[test]
    fn test_both_corrupt_slots_fail() {
        let mut flash = FlashStorage::new();
        init_ota_flash(&mut flash);
        flash.write(0x0000, &corrupt_slot()).unwrap();
        flash.write(0x1000, &SLOT_ERASED_ENCRYPTED).unwrap();

        let region = ota_region(&mut flash, PARTITION_RAW);
        let mut sut = Ota::new(region, 2).unwrap();
        assert_eq!(
            sut.current_app_partition(),
            Err(crate::partitions::Error::Invalid)
        );
        assert_eq!(
            sut.current_ota_state(),
            Err(crate::partitions::Error::Invalid)
        );
        assert_eq!(
            sut.set_current_app_partition(AppPartitionSubType::Ota0, OtaImageState::Undefined),
            Err(crate::partitions::Error::Invalid)
        );
    }

    #[test]
    fn test_reset_to_factory_after_corrupt_ota_data() {
        let mut flash = FlashStorage::new();
        init_ota_flash(&mut flash);
        flash.write(0x0000, &corrupt_slot()).unwrap();
        flash.write(0x1000, &SLOT_ERASED_ENCRYPTED).unwrap();

        let region = ota_region(&mut flash, PARTITION_RAW);
        let mut sut = Ota::new(region, 2).unwrap();
        assert_eq!(
            sut.current_app_partition(),
            Err(crate::partitions::Error::Invalid)
        );

        sut.set_current_app_partition(AppPartitionSubType::Factory, OtaImageState::Undefined)
            .unwrap();
        assert_eq!(
            sut.current_app_partition().unwrap(),
            AppPartitionSubType::Factory
        );
        assert_eq!(&read_slot(&mut flash, 0x0000)[..], SLOT_INITIAL);
        assert_eq!(&read_slot(&mut flash, 0x1000)[..], SLOT_INITIAL);
    }
}
