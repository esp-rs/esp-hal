//! # Pixel Processing Accelerator (PPA)
//!
//! ## Overview
//!
//! The PPA performs image transformations, color conversion, and solid fills.
//!
//! For more information, see
#![doc = concat!(
    "[ESP-IDF documentation](https://docs.espressif.com/projects/esp-idf/en/latest/",
    chip!(),
    "/api-reference/peripherals/ppa.html)"
)]

use crate::{
    dma::aligned::{region_dma_alignment, region_needs_cache_op},
    pac::ppa::RegisterBlock,
    peripherals::PPA,
    soc::{is_slice_in_dram, is_slice_in_psram},
    system::{GenericPeripheralGuard, Peripheral, PeripheralClockControl},
};

pub mod fill;
pub mod srm;

const MAX_DIMENSION: usize = 0x3fff;

/// Image dimensions in pixels.
///
/// Both dimensions must be nonzero and no greater than `0x3fff`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct Size {
    /// Width in pixels.
    pub width: usize,
    /// Height in pixels.
    pub height: usize,
}

impl Size {
    fn is_valid(self, max_dimension: usize) -> bool {
        self.width != 0
            && self.height != 0
            && self.width <= max_dimension
            && self.height <= max_dimension
    }
}

/// Position within an image, in pixels.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct Offset {
    /// Horizontal offset in pixels.
    pub x: usize,
    /// Vertical offset in pixels.
    pub y: usize,
}

/// Errors returned by PPA operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub enum Error {
    /// Invalid image dimensions, offset, region, or buffer length.
    InvalidSize,
    /// A scaling factor is outside the supported range or is NaN.
    InvalidScale,
    /// An unsupported format, swap, color conversion, or grayscale weight configuration.
    InvalidConfig,
    /// A destination address or length does not meet the cache-line alignment requirements.
    UnalignedBuffer,
    /// A buffer is outside internal RAM or initialized PSRAM.
    UnsupportedMemoryRegion,
    /// A 2D-DMA or PPA operation error.
    Hardware,
}

impl core::error::Error for Error {}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidSize => {
                f.write_str("invalid image dimensions, offset, region, or buffer length")
            }
            Self::InvalidScale => f.write_str("invalid scaling factor"),
            Self::InvalidConfig => f.write_str("invalid PPA configuration"),
            Self::UnalignedBuffer => {
                f.write_str("destination address or length is not cache-line aligned")
            }
            Self::UnsupportedMemoryRegion => {
                f.write_str("image buffer is outside internal RAM or initialized PSRAM")
            }
            Self::Hardware => f.write_str("PPA hardware error"),
        }
    }
}

fn fits_in_image(image: Size, block: Size, offset: Offset) -> bool {
    offset.x <= image.width
        && offset.y <= image.height
        && block.width <= image.width - offset.x
        && block.height <= image.height - offset.y
}

fn buffer_len(size: Size, bits_per_pixel: usize, alignment: (usize, usize)) -> Option<usize> {
    let (align_x, align_y) = alignment;
    if !size.width.is_multiple_of(align_x) || !size.height.is_multiple_of(align_y) {
        return None;
    }
    let bits = u64::try_from(size.width)
        .ok()?
        .checked_mul(u64::try_from(size.height).ok()?)?
        .checked_mul(u64::try_from(bits_per_pixel).ok()?)?;
    if !bits.is_multiple_of(8) {
        return None;
    }
    usize::try_from(bits / 8).ok()
}

fn validate_region(
    image: Size,
    block: Size,
    offset: Offset,
    data_len: usize,
    bits_per_pixel: usize,
    alignment: (usize, usize),
) -> Result<(), Error> {
    let (align_x, align_y) = alignment;
    if !image.is_valid(MAX_DIMENSION)
        || !block.is_valid(MAX_DIMENSION)
        || !fits_in_image(image, block, offset)
    {
        return Err(Error::InvalidSize);
    }
    let required = buffer_len(image, bits_per_pixel, alignment).ok_or(Error::InvalidSize)?;
    if data_len < required {
        return Err(Error::InvalidSize);
    }
    if !block.width.is_multiple_of(align_x)
        || !offset.x.is_multiple_of(align_x)
        || !block.height.is_multiple_of(align_y)
        || !offset.y.is_multiple_of(align_y)
    {
        return Err(Error::InvalidSize);
    }
    Ok(())
}

fn validate_memory_region(data: &[u8]) -> Result<(), Error> {
    if !(is_slice_in_dram(data) || is_slice_in_psram(data)) {
        return Err(Error::UnsupportedMemoryRegion);
    }
    Ok(())
}

fn validate_output_memory(data: &[u8]) -> Result<(), Error> {
    validate_memory_region(data)?;
    let address = data.as_ptr() as usize;
    if region_needs_cache_op(address, data.len()) {
        let alignment = region_dma_alignment(address).ok_or(Error::UnsupportedMemoryRegion)?;
        if !address.is_multiple_of(alignment) || !data.len().is_multiple_of(alignment) {
            return Err(Error::UnalignedBuffer);
        }
    }
    Ok(())
}

/// Owns the PPA peripheral, its clock guard, and its memory power state.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
struct PpaPeripheral<'d> {
    _ppa: PPA<'d>,
    _memory: MemoryPower,
    _guard: GenericPeripheralGuard<{ Peripheral::Ppa as u8 }>,
}

impl<'d> PpaPeripheral<'d> {
    fn new(ppa: PPA<'d>) -> Self {
        let guard = GenericPeripheralGuard::new();
        Self {
            _ppa: ppa,
            _memory: MemoryPower::force_on(),
            _guard: guard,
        }
    }

    fn regs(&self) -> &'static RegisterBlock {
        PPA::regs()
    }

    fn reset(&mut self) {
        PeripheralClockControl::reset(Peripheral::Ppa);
    }
}

cfg_select! {
    esp32s31 => {
        use crate::peripherals::HP_SYS;

        /// Forces the PPA memory on, and restores its low-power control when dropped.
        #[derive(Debug)]
        #[cfg_attr(feature = "defmt", derive(defmt::Format))]
        struct MemoryPower {
            force_ctrl: bool,
            low_power: bool,
        }

        impl MemoryPower {
            fn force_on() -> Self {
                let memory = HP_SYS::regs().ppa_mem_lp_ctrl();
                let previous = memory.read();
                memory.modify(|_, w| {
                    w.ppa_sprf_mem_force_ctrl().set_bit();
                    w.ppa_sprf_mem_lp_en().clear_bit()
                });
                Self {
                    force_ctrl: previous.ppa_sprf_mem_force_ctrl().bit(),
                    low_power: previous.ppa_sprf_mem_lp_en().bit(),
                }
            }
        }

        impl Drop for MemoryPower {
            fn drop(&mut self) {
                HP_SYS::regs().ppa_mem_lp_ctrl().modify(|_, w| {
                    w.ppa_sprf_mem_force_ctrl().bit(self.force_ctrl);
                    w.ppa_sprf_mem_lp_en().bit(self.low_power)
                });
            }
        }
    }
    _ => {
        // The PPA memory has no software low-power control.
        #[derive(Debug)]
        #[cfg_attr(feature = "defmt", derive(defmt::Format))]
        struct MemoryPower;

        impl MemoryPower {
            fn force_on() -> Self {
                Self
            }
        }
    }
}

// DMA2D uses 24-byte descriptors aligned to 8 bytes. Word 1 encodes the pixel size in bits 28–31.
// See <https://github.com/espressif/esp-idf/blob/ce2100de51a4d9a372f26578fd2ee763ca4b1279/components/esp_hal_dma/include/hal/dma2d_types.h#L22-L76>.
#[repr(C, align(8))]
struct Descriptor([u32; 6]);

impl Descriptor {
    fn new(
        buffer: *const u8,
        picture: Size,
        block: Size,
        offset: Offset,
        dma_pixel_size: u32,
    ) -> Self {
        const DMA2D: u32 = 1 << 29;
        const EOF: u32 = 1 << 30;
        const OWNER: u32 = 1 << 31;
        Self([
            block.height as u32 | ((block.width as u32) << 14) | DMA2D | EOF | OWNER,
            picture.height as u32 | ((picture.width as u32) << 14) | (dma_pixel_size << 28),
            offset.y as u32 | ((offset.x as u32) << 14),
            buffer as u32,
            0,
            0,
        ])
    }
}
