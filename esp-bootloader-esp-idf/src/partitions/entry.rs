#[cfg(recovery_bootloader)]
use super::{BootloaderPartitionSubType, RawPartitionType};
use super::{DataPartitionSubType, Error, PartitionType, RAW_ENTRY_LEN};

/// Represents a single partition entry.
#[derive(Clone, Copy)]
pub struct PartitionEntry {
    pub(crate) binary: [u8; RAW_ENTRY_LEN],
}

impl PartitionEntry {
    pub(super) fn new(binary: &[u8; RAW_ENTRY_LEN]) -> Self {
        Self { binary: *binary }
    }

    /// Creates an entry for a bootloader partition that the partition table does not contain.
    ///
    /// The entry has the 32-byte layout of a partition table entry. `label` is 16 bytes or less.
    #[cfg(recovery_bootloader)]
    pub(crate) fn new_bootloader(
        subtype: BootloaderPartitionSubType,
        offset: u32,
        len: u32,
        label: &str,
    ) -> Self {
        // Bytes that are not set stay 0: the end of the label and the flags in bytes 28..32.
        let mut binary = [0; RAW_ENTRY_LEN];
        // Bytes 0..2: the magic number of a valid entry.
        binary[..2].copy_from_slice(&super::table::ENTRY_MAGIC.to_le_bytes());
        // Byte 2: the partition type.
        binary[2] = RawPartitionType::Bootloader as u8;
        // Byte 3: the subtype, primary or recovery.
        binary[3] = subtype as u8;
        // Bytes 4..8: the flash offset of the partition.
        binary[4..][..4].copy_from_slice(&offset.to_le_bytes());
        // Bytes 8..12: the size of the partition in bytes.
        binary[8..][..4].copy_from_slice(&len.to_le_bytes());
        // Bytes 12..28: the label.
        binary[12..][..label.len()].copy_from_slice(label.as_bytes());
        Self { binary }
    }

    /// Returns the magic value of the entry.
    pub fn magic(&self) -> u16 {
        u16::from_le_bytes(unwrap!(self.binary[..2].try_into()))
    }

    /// Returns the partition type in raw representation.
    pub fn raw_type(&self) -> u8 {
        self.binary[2]
    }

    /// Returns the partition sub-type in raw representation.
    pub fn raw_subtype(&self) -> u8 {
        self.binary[3]
    }

    /// Returns the offset of the partition on flash.
    pub fn offset(&self) -> u32 {
        u32::from_le_bytes(unwrap!(self.binary[4..][..4].try_into()))
    }

    /// Returns the length of the partition in bytes.
    pub fn len(&self) -> u32 {
        u32::from_le_bytes(unwrap!(self.binary[8..][..4].try_into()))
    }

    /// Returns whether the partition has zero length.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Returns the label of the partition.
    pub fn label(&self) -> &[u8] {
        &self.binary[12..][..16]
    }

    /// Returns the label of the partition as `&str`.
    pub fn label_as_str(&self) -> &str {
        let array = self.label();
        let len = array
            .iter()
            .position(|b| *b == 0 || *b == 0xff)
            .unwrap_or(array.len());
        unsafe {
            core::str::from_utf8_unchecked(core::slice::from_raw_parts(array.as_ptr().cast(), len))
        }
    }

    /// Returns the raw flags of this partition.
    ///
    /// [Self::is_read_only] and [Self::is_encrypted] decode the individual flags.
    pub fn flags(&self) -> u32 {
        u32::from_le_bytes(unwrap!(self.binary[28..][..4].try_into()))
    }

    /// Returns whether the partition is read-only.
    pub fn is_read_only(&self) -> bool {
        // Bit 1, see `PART_FLAG_READONLY` in <https://github.com/espressif/esp-idf/blob/188e3e55bb20505b5fa9dc49ee390bf42c58b4ee/components/bootloader_support/include/esp_flash_partitions.h#L48-L49>.
        self.flags() & 0b10 != 0
    }

    /// Returns whether the partition is encrypted.
    ///
    /// This is the flag from the partition table.
    /// If flash encryption is enabled certain partition types are encrypted
    /// regardless of this.
    pub fn is_encrypted(&self) -> bool {
        // Bit 0, see `PART_FLAG_ENCRYPTED` in <https://github.com/espressif/esp-idf/blob/188e3e55bb20505b5fa9dc49ee390bf42c58b4ee/components/bootloader_support/include/esp_flash_partitions.h#L48-L49>.
        self.flags() & 0b01 != 0
    }

    /// Returns whether the partition is effectively encrypted.
    ///
    /// Unlike [PartitionEntry::is_encrypted], this also takes into account:
    /// - is flash encryption enabled, otherwise this will always return false
    /// - certain partition types are always encrypted, no matter what the partition table says
    pub(crate) fn is_effectively_encrypted(&self) -> bool {
        #[cfg(feature = "std")]
        let enabled = false;

        #[cfg(not(feature = "std"))]
        let enabled = esp_hal::efuse::flash_encryption();

        // With flash encryption enabled, these types are always encrypted.
        // See <https://github.com/espressif/esp-idf/blob/188e3e55bb20505b5fa9dc49ee390bf42c58b4ee/components/esp_partition/partition.c#L73-L94>.
        enabled
            && (self.is_encrypted()
                || matches!(
                    self.partition_type(),
                    PartitionType::App(_)
                        | PartitionType::Bootloader(_)
                        | PartitionType::PartitionTable(_)
                        | PartitionType::Data(DataPartitionSubType::NvsKeys)
                        | PartitionType::Data(DataPartitionSubType::Ota)
                        | PartitionType::Data(DataPartitionSubType::TeeOta)
                        | PartitionType::Unknown {
                            raw_type: 0 | 2 | 3,
                            ..
                        }
                ))
    }

    /// Returns the partition type (type and sub-type).
    ///
    /// Returns [`PartitionType::Custom`] for an application-defined type, and
    /// [`PartitionType::Unknown`] if this crate does not know the type or the sub-type.
    pub fn partition_type(&self) -> PartitionType {
        let (raw_type, raw_subtype) = (self.raw_type(), self.raw_subtype());
        let known = match raw_type {
            0 => raw_subtype.try_into().map(PartitionType::App),
            1 => raw_subtype.try_into().map(PartitionType::Data),
            2 => raw_subtype.try_into().map(PartitionType::Bootloader),
            3 => raw_subtype.try_into().map(PartitionType::PartitionTable),
            0x40..=0xFE => Ok(PartitionType::Custom {
                raw_type,
                raw_subtype,
            }),
            _ => Err(Error::Invalid),
        };
        known.unwrap_or(PartitionType::Unknown {
            raw_type,
            raw_subtype,
        })
    }
}

impl core::fmt::Debug for PartitionEntry {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("PartitionEntry")
            .field("magic", &self.magic())
            .field("raw_type", &self.raw_type())
            .field("raw_subtype", &self.raw_subtype())
            .field("offset", &self.offset())
            .field("len", &self.len())
            .field("label", &self.label_as_str())
            .field("flags", &self.flags())
            .field("is_read_only", &self.is_read_only())
            .field("is_encrypted", &self.is_encrypted())
            .finish()
    }
}

#[cfg(feature = "defmt")]
impl defmt::Format for PartitionEntry {
    fn format(&self, fmt: defmt::Formatter) {
        defmt::write!(
            fmt,
            "PartitionEntry (\
            magic = {}, \
            raw_type = {}, \
            raw_subtype = {}, \
            offset = {}, \
            len = {}, \
            label = {}, \
            flags = {}, \
            is_read_only = {}, \
            is_encrypted = {}\
            )",
            self.magic(),
            self.raw_type(),
            self.raw_subtype(),
            self.offset(),
            self.len(),
            self.label_as_str(),
            self.flags(),
            self.is_read_only(),
            self.is_encrypted()
        )
    }
}
