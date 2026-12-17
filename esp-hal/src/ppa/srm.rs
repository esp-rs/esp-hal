#![cfg_attr(docsrs, procmacros::doc_replace(
    "output_alignment" => {
        cfg(soc_internal_memory_cached) => "Destination addresses and buffer lengths must be multiples of 64 bytes in internal RAM and 128 bytes in PSRAM.",
        _ => "PSRAM destination addresses and buffer lengths must be multiples of 64 bytes."
    }
))]
//! # Scaling, Rotation, and Mirroring (SRM)
//!
//! ## Overview
//!
//! The SRM engine scales, rotates, mirrors, crops, and converts images using the pixel
//! processing accelerator (PPA) and 2D-DMA.
//!
//! ## Configuration
//!
//! [`Config`] selects the transformation, source region of interest, byte or channel swaps,
//! alpha update, YUV color space parameters, and grayscale weights. [`Input`] and [`Output`]
//! describe the images.
//!
//! Image buffers must meet the following requirements:
//!
//! - Each buffer must contain at least `format.buffer_len(size)` bytes for its image size.
//! - Buffers must be entirely within internal RAM or initialized PSRAM.
//! - __output_alignment__
//!
//! PSRAM encryption and ECC configurations requiring strictly aligned memory transactions are
//! not supported.
//!
//! ## Examples
//!
//! ### Rotating an RGB565 image
//!
//! ```rust, no_run
//! # {before_snippet}
//! use esp_hal::ppa::srm::{Config, Input, Offset, Output, PixelFormat, Rotation, Size, Srm};
//!
//! let source = [0; 17 * 4 * 2];
//! let mut destination = [0; 17 * 4 * 2];
//! let size = Size {
//!     width: 17,
//!     height: 4,
//! };
//! let config = Config::default().with_rotation(Rotation::Degrees90);
//! let mut srm = Srm::new(
//!     peripherals.PPA,
//!     peripherals.DMA2D_TX_CH0,
//!     peripherals.DMA2D_RX_CH0,
//! );
//! srm.run(
//!     Input {
//!         data: &source,
//!         size,
//!         format: PixelFormat::Rgb565,
//!     },
//!     Output {
//!         data: &mut destination,
//!         size: config.output_size(size)?,
//!         format: PixelFormat::Rgb565,
//!         offset: Offset::default(),
//!     },
//!     config,
//! )?;
//! # {after_snippet}
//! ```

use core::marker::PhantomData;

use crate::{
    Blocking,
    DriverMode,
    dma::aligned::{region_dma_alignment, region_needs_cache_op},
    dma2d::{
        AnyDma2dRxChannel,
        AnyDma2dTxChannel,
        BURST_128_BYTES,
        Channels,
        MACRO_BLOCK_NONE,
        YuvStandard,
        invalidate,
        writeback,
    },
    peripherals::{DMA2D, PPA},
    soc::{is_slice_in_dram, is_slice_in_psram},
    system::{GenericPeripheralGuard, Peripheral, PeripheralClockControl},
};

const MAX_DIMENSION: usize = 0x3fff;
// SRM output dimensions are limited to 13 bits.
const MAX_SRM_DIMENSION: usize = 0x1fff;
const SRM_TRIGGER: u8 = 1;
const OUTPUT_BLOCK_SIZE: Size = Size {
    width: 2,
    height: 2,
};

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

/// YUV color value range.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub enum ColorRange {
    /// Limited (narrow) range: Y in `16..=235`, U and V in `16..=240`.
    #[default]
    Limited,
    /// Full range: Y, U, and V in `0..=255`.
    Full,
}

/// YUV color conversion standard.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub enum ColorStandard {
    /// ITU-R BT.601.
    #[default]
    Bt601,
    /// ITU-R BT.709.
    Bt709,
}

/// Alpha channel update mode applied to an input image.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub enum AlphaUpdate {
    /// Keeps the input alpha channel unchanged.
    #[default]
    Preserve,
    /// Replaces every pixel's alpha channel with a fixed value.
    Replace(u8),
    /// Scales every pixel's alpha channel by `factor / 256`.
    ///
    /// A factor of `0` sets every pixel's alpha to `0` (fully transparent).
    Scale(u8),
    /// Inverts every pixel's alpha channel (`255 - alpha`).
    Invert,
}

/// RGB-to-grayscale conversion weights.
///
/// The hardware computes `(r * R + g * G + b * B) >> 8`. The three weights must sum to `256`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct Rgb2Gray {
    /// Red channel weight.
    pub r: u8,
    /// Green channel weight.
    pub g: u8,
    /// Blue channel weight.
    pub b: u8,
}

impl Default for Rgb2Gray {
    fn default() -> Self {
        Self {
            r: 85,
            g: 86,
            b: 85,
        }
    }
}

/// Pixel formats supported by the PPA SRM operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub enum PixelFormat {
    /// Packed UYVY 4:2:2.
    ///
    /// Widths, horizontal offsets, and region widths must be even.
    Uyvy422,
    /// Packed VYUY 4:2:2 (input only).
    ///
    /// Widths, horizontal offsets, and region widths must be even.
    Vyuy422,
    /// Packed YUYV 4:2:2 (input only).
    ///
    /// Widths, horizontal offsets, and region widths must be even.
    Yuyv422,
    /// Packed YVYU 4:2:2 (input only).
    ///
    /// Widths, horizontal offsets, and region widths must be even.
    Yvyu422,
    /// Packed YUV 4:2:0 (12 bits per pixel).
    ///
    /// Each 2x2 block stores `Cb, Y00, Y01` in the first row and `Cr, Y10, Y11` in the second.
    /// Widths, heights, offsets, and region dimensions must all be even.
    Yuv420,
    /// Packed YUV 4:4:4, stored as V, U, Y bytes (input only, limited range only).
    ///
    /// Converted to RGB888 by the 2D-DMA transmit color-space converter before SRM processing.
    Yuv444,
    /// RGB565 in native byte order.
    ///
    /// Conversion to 8-bit channels fills the least significant bits with zeros.
    Rgb565,
    /// RGB888, stored as B, G, R bytes.
    Rgb888,
    /// ARGB8888 in native byte order, stored as B, G, R, A bytes.
    ///
    /// Input alpha is preserved unless updated via [`Config::with_alpha_update`]. Inputs without
    /// alpha are treated as opaque.
    Argb8888,
    /// One byte per pixel, using [`Rgb2Gray`] weights for RGB input.
    Gray8,
}

struct FormatInfo {
    bits_per_pixel: usize,
    dma_pixel_size: u32,
    color_mode: u8,
    yuv422_rx_byte_order: u8,
    alignment: (usize, usize),
    // DMA2D port block size for a 32x32 SRM macroblock.
    // See <https://github.com/espressif/esp-idf/blob/ce2100de51a4d9a372f26578fd2ee763ca4b1279/components/esp_hal_ppa/esp32s31/include/hal/ppa_ll.h#L586-L605>.
    input_block_size: (u16, u16),
    output_supported: bool,
    byte_swap_supported: bool,
    rgb_swap_supported: bool,
}

impl PixelFormat {
    /// Returns the number of bits per pixel.
    #[instability::unstable]
    pub fn bits_per_pixel(self) -> usize {
        self.info().bits_per_pixel
    }

    /// Returns the minimum buffer length in bytes for an image of `size`, or `None` if the
    /// dimensions do not satisfy the format's alignment requirements or the length overflows.
    #[instability::unstable]
    pub fn buffer_len(self, size: Size) -> Option<usize> {
        let info = self.info();
        let (align_x, align_y) = info.alignment;
        if !size.width.is_multiple_of(align_x) || !size.height.is_multiple_of(align_y) {
            return None;
        }
        let bits = size
            .width
            .checked_mul(size.height)?
            .checked_mul(info.bits_per_pixel)?;
        if !bits.is_multiple_of(8) {
            return None;
        }
        Some(bits / 8)
    }

    const fn info(self) -> FormatInfo {
        const fn yuv422(yuv422_rx_byte_order: u8, output_supported: bool) -> FormatInfo {
            FormatInfo {
                bits_per_pixel: 16,
                dma_pixel_size: 3,
                color_mode: 9,
                yuv422_rx_byte_order,
                alignment: (2, 1),
                input_block_size: (36, 34),
                output_supported,
                byte_swap_supported: false,
                rgb_swap_supported: false,
            }
        }

        match self {
            Self::Uyvy422 => yuv422(0, true),
            Self::Vyuy422 => yuv422(1, false),
            Self::Yuyv422 => yuv422(2, false),
            Self::Yvyu422 => yuv422(3, false),
            Self::Yuv420 => FormatInfo {
                bits_per_pixel: 12,
                dma_pixel_size: 2,
                color_mode: 8,
                yuv422_rx_byte_order: 0,
                alignment: (2, 2),
                input_block_size: (36, 36),
                output_supported: true,
                byte_swap_supported: false,
                rgb_swap_supported: false,
            },
            // SRM sees RGB888 (color_mode = 1) after DMA2D TX CSC.
            Self::Yuv444 => FormatInfo {
                bits_per_pixel: 24,
                dma_pixel_size: 4,
                color_mode: 1,
                yuv422_rx_byte_order: 0,
                alignment: (1, 1),
                input_block_size: (34, 34),
                output_supported: false,
                byte_swap_supported: false,
                rgb_swap_supported: false,
            },
            Self::Rgb565 => FormatInfo {
                bits_per_pixel: 16,
                dma_pixel_size: 3,
                color_mode: 2,
                yuv422_rx_byte_order: 0,
                alignment: (1, 1),
                input_block_size: (34, 34),
                output_supported: true,
                byte_swap_supported: true,
                rgb_swap_supported: true,
            },
            Self::Rgb888 => FormatInfo {
                bits_per_pixel: 24,
                dma_pixel_size: 4,
                color_mode: 1,
                yuv422_rx_byte_order: 0,
                alignment: (1, 1),
                input_block_size: (34, 34),
                output_supported: true,
                byte_swap_supported: false,
                rgb_swap_supported: true,
            },
            Self::Argb8888 => FormatInfo {
                bits_per_pixel: 32,
                dma_pixel_size: 5,
                color_mode: 0,
                yuv422_rx_byte_order: 0,
                alignment: (1, 1),
                input_block_size: (34, 34),
                output_supported: true,
                byte_swap_supported: true,
                rgb_swap_supported: true,
            },
            Self::Gray8 => FormatInfo {
                bits_per_pixel: 8,
                dma_pixel_size: 1,
                color_mode: 12,
                yuv422_rx_byte_order: 0,
                alignment: (1, 1),
                input_block_size: (34, 34),
                output_supported: true,
                byte_swap_supported: false,
                rgb_swap_supported: false,
            },
        }
    }
}

/// Counterclockwise image rotation.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub enum Rotation {
    /// No rotation.
    #[default]
    Degrees0,
    /// 90 degrees.
    Degrees90,
    /// 180 degrees.
    Degrees180,
    /// 270 degrees.
    Degrees270,
}

impl Rotation {
    fn angle(self) -> u8 {
        match self {
            Self::Degrees0 => 0,
            Self::Degrees90 => 1,
            Self::Degrees180 => 2,
            Self::Degrees270 => 3,
        }
    }

    fn output_size(self, size: Size) -> Size {
        match self {
            Self::Degrees0 | Self::Degrees180 => size,
            Self::Degrees90 | Self::Degrees270 => Size {
                width: size.height,
                height: size.width,
            },
        }
    }
}

/// Configuration for a PPA SRM operation.
///
/// Scaling uses the source axes and bilinear interpolation. Factors must be at least `1/16`
/// and less than `256`, and are truncated to multiples of `1/16`.
/// Rotation follows scaling. Mirroring uses the rotated image's axes.
/// Each transformed dimension must be no greater than `0x1fff`.
#[derive(Debug, Clone, Copy, PartialEq, procmacros::BuilderLite)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub struct Config {
    /// Rotation applied to the source image.
    rotation: Rotation,
    /// Horizontal scaling factor. See [`Config`] for the range and precision.
    scale_x: f32,
    /// Vertical scaling factor. See [`Config`] for the range and precision.
    scale_y: f32,
    /// Horizontal mirroring.
    mirror_x: bool,
    /// Vertical mirroring.
    mirror_y: bool,
    /// Top-left offset of the source region to crop.
    crop_offset: Offset,
    /// Dimensions of the source region to crop. When `None`, the full source image is used.
    crop_size: Option<Size>,
    /// Swaps red and blue channels on RGB565, RGB888, or ARGB8888 inputs.
    rgb_swap: bool,
    /// Swaps byte order on RGB565 or ARGB8888 inputs.
    byte_swap: bool,
    /// Alpha channel update applied to the input image.
    alpha_update: AlphaUpdate,
    /// Color value range of YUV input. Ignored for non-YUV inputs.
    ///
    /// [`PixelFormat::Yuv444`] only supports [`ColorRange::Limited`].
    input_yuv_range: ColorRange,
    /// Color conversion standard of YUV input. Ignored for non-YUV inputs.
    input_yuv_standard: ColorStandard,
    /// Color value range of YUV output. Ignored for non-YUV outputs.
    output_yuv_range: ColorRange,
    /// Color conversion standard of YUV output. Ignored for non-YUV outputs.
    output_yuv_standard: ColorStandard,
    /// Weights used when converting RGB inputs to [`PixelFormat::Gray8`].
    rgb2gray: Rgb2Gray,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            rotation: Rotation::default(),
            scale_x: 1.0,
            scale_y: 1.0,
            mirror_x: false,
            mirror_y: false,
            crop_offset: Offset::default(),
            crop_size: None,
            rgb_swap: false,
            byte_swap: false,
            alpha_update: AlphaUpdate::default(),
            input_yuv_range: ColorRange::default(),
            input_yuv_standard: ColorStandard::default(),
            output_yuv_range: ColorRange::default(),
            output_yuv_standard: ColorStandard::default(),
            rgb2gray: Rgb2Gray::default(),
        }
    }
}

impl Config {
    /// Returns the transformed image dimensions for a source image of `size`.
    ///
    /// The source region ([`Self::crop_size`], or the full image when `None`) must fit within
    /// `size` at [`Self::crop_offset`]. Scaled dimensions are rounded down to whole pixels and
    /// exchanged for 90-degree and 270-degree rotations.
    ///
    /// # Errors
    ///
    /// - [`Error::InvalidScale`] when a scaling factor is invalid.
    /// - [`Error::InvalidSize`] when the source, region, or transformed dimensions are invalid.
    #[instability::unstable]
    pub fn output_size(&self, size: Size) -> Result<Size, Error> {
        self.output_size_and_scale(size).map(|(size, _, _)| size)
    }

    fn output_size_and_scale(&self, size: Size) -> Result<(Size, u16, u16), Error> {
        let source = self.crop_size.unwrap_or(size);
        if !size.is_valid(MAX_DIMENSION)
            || !source.is_valid(MAX_DIMENSION)
            || !fits_in_image(size, source, self.crop_offset)
        {
            return Err(Error::InvalidSize);
        }
        let scale_x = scale_q4(self.scale_x)?;
        let scale_y = scale_q4(self.scale_y)?;
        let transformed = self.rotation.output_size(Size {
            width: source.width * scale_x as usize / 16,
            height: source.height * scale_y as usize / 16,
        });
        if !transformed.is_valid(MAX_SRM_DIMENSION) {
            return Err(Error::InvalidSize);
        }
        Ok((transformed, scale_x, scale_y))
    }
}

/// Source image for an SRM operation.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct Input<'a> {
    /// Source pixels. See the [buffer requirements][self].
    pub data: &'a [u8],
    /// Full source image dimensions.
    pub size: Size,
    /// Pixel format.
    pub format: PixelFormat,
}

/// Destination image for an SRM operation.
///
/// The transformed image must fit within [`Self::size`] at [`Self::offset`].
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct Output<'a> {
    /// Destination pixels. See the [buffer requirements][self].
    pub data: &'a mut [u8],
    /// Full destination image dimensions.
    pub size: Size,
    /// Pixel format.
    pub format: PixelFormat,
    /// Position of the converted image within the destination, in pixels.
    pub offset: Offset,
}

/// Errors returned by the PPA SRM operation.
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
    /// A destination address or length does not meet the [buffer requirements][self].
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
            Self::InvalidConfig => f.write_str("invalid SRM configuration"),
            Self::UnalignedBuffer => {
                f.write_str("destination address or length is not cache-line aligned")
            }
            Self::UnsupportedMemoryRegion => {
                f.write_str("image buffer is outside internal RAM or initialized PSRAM")
            }
            Self::Hardware => f.write_str("SRM hardware error"),
        }
    }
}

/// PPA SRM driver.
///
/// The driver owns the PPA and one DMA2D channel in each direction.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct Srm<'d, Dm: DriverMode> {
    _ppa: PPA<'d>,
    _memory: MemoryPower,
    channels: Channels<'d>,
    _ppa_guard: GenericPeripheralGuard<{ Peripheral::Ppa as u8 }>,
    _mode: PhantomData<Dm>,
}

impl<'d> Srm<'d, Blocking> {
    /// Creates a blocking SRM driver with a transmit and receive DMA2D channel.
    #[instability::unstable]
    pub fn new(
        ppa: PPA<'d>,
        tx: impl Into<AnyDma2dTxChannel<'d>>,
        rx: impl Into<AnyDma2dRxChannel<'d>>,
    ) -> Self {
        let channels = Channels::new(tx, rx);
        let ppa_guard = GenericPeripheralGuard::new();
        Self {
            _ppa: ppa,
            _memory: MemoryPower::force_on(),
            channels,
            _ppa_guard: ppa_guard,
            _mode: PhantomData,
        }
    }
}

impl<Dm: DriverMode> Srm<'_, Dm> {
    /// Scales, rotates, mirrors, crops, and converts a source image into a destination region.
    ///
    /// The requirements for images and transformations are in [`Input`], [`Output`], and
    /// [`Config`]. Buffers must also meet the [module-level requirements][self].
    ///
    /// On success, pixels outside the destination region are unchanged.
    ///
    /// # Errors
    ///
    /// - [`Error::InvalidConfig`] when format, swap, color range, or grayscale weights are invalid.
    /// - [`Error::InvalidSize`] when dimensions, offsets, regions, or buffer lengths are invalid.
    /// - [`Error::InvalidScale`] when a scaling factor is invalid.
    /// - [`Error::UnalignedBuffer`] when a destination address or length is unaligned.
    /// - [`Error::UnsupportedMemoryRegion`] when a buffer is outside the supported memory regions.
    /// - [`Error::Hardware`] on a peripheral error.
    ///
    /// The destination contents are unspecified after a hardware error.
    #[instability::unstable]
    pub fn run(
        &mut self,
        input: Input<'_>,
        output: Output<'_>,
        config: Config,
    ) -> Result<(), Error> {
        validate_config(input.format, output.format, &config)?;
        let (crop_size, scale_x, scale_y) = validate_geometry(&input, &output, &config)?;
        validate_memory(input.data, output.data)?;

        let mut tx = Descriptor::new(
            input.data.as_ptr(),
            input.size,
            crop_size,
            config.crop_offset,
            input.format,
        );
        let mut rx = Descriptor::new(
            output.data.as_mut_ptr(),
            output.size,
            OUTPUT_BLOCK_SIZE,
            output.offset,
            output.format,
        );
        let dma = DMA2D::regs();
        let (tx_channel, rx_channel) = self.channels.indices();
        let ppa = PPA::regs();

        self.reset_for_transfer();

        self.channels.connect(SRM_TRIGGER);
        dma.out_conf0_ch(tx_channel).modify(|_, w| unsafe {
            w.out_dscr_port_en_ch().set_bit();
            w.out_page_bound_en_ch().set_bit();
            w.out_mem_burst_length_ch().bits(BURST_128_BYTES);
            w.out_macro_block_size_ch().bits(MACRO_BLOCK_NONE);
            w.outdscr_burst_en_ch().set_bit()
        });
        dma.in_conf0_ch(rx_channel).modify(|_, w| unsafe {
            w.in_dscr_port_en_ch().set_bit();
            w.in_page_bound_en_ch().set_bit();
            w.in_mem_burst_length_ch().bits(BURST_128_BYTES);
            w.in_macro_block_size_ch().bits(MACRO_BLOCK_NONE);
            w.indscr_burst_en_ch().set_bit()
        });
        let input_info = input.format.info();
        let output_info = output.format.info();
        let (block_w, block_h) = input_info.input_block_size;
        dma.out_dscr_port_blk_ch(tx_channel).write(|w| unsafe {
            w.out_dscr_port_blk_h_ch().bits(block_w);
            w.out_dscr_port_blk_v_ch().bits(block_h)
        });
        if input.format == PixelFormat::Yuv444 {
            let standard = match config.input_yuv_standard {
                ColorStandard::Bt601 => YuvStandard::Bt601,
                ColorStandard::Bt709 => YuvStandard::Bt709,
            };
            self.channels.configure_tx_yuv444_to_rgb888(standard);
        }
        #[cfg(esp32p4)]
        let bypass_mb_order = needs_macro_block_order_bypass(
            crop_size,
            scale_x,
            scale_y,
            config.rotation,
            output.format,
        );
        ppa.srm_byte_order().write(|w| {
            w.srm_bk_size_sel().clear_bit();
            #[cfg(esp32p4)]
            w.srm_macro_bk_ro_bypass().bit(bypass_mb_order);
            w.srm_rx_byte_swap_en().bit(config.byte_swap);
            w.srm_rx_rgb_swap_en().bit(config.rgb_swap)
        });
        ppa.srm_color_mode().write(|w| unsafe {
            w.srm_rx_cm().bits(input_info.color_mode);
            w.srm_tx_cm().bits(output_info.color_mode);
            w.yuv_rx_range()
                .bit(config.input_yuv_range == ColorRange::Full);
            w.yuv2rgb_protocal()
                .bit(config.input_yuv_standard == ColorStandard::Bt709);
            w.yuv_tx_range()
                .bit(config.output_yuv_range == ColorRange::Full);
            w.rgb2yuv_protocal()
                .bit(config.output_yuv_standard == ColorStandard::Bt709);
            w.yuv422_rx_byte_order()
                .bits(input_info.yuv422_rx_byte_order)
        });
        let (alpha_mod, alpha_fix, alpha_inv) = match config.alpha_update {
            AlphaUpdate::Preserve => (0, 0, false),
            AlphaUpdate::Replace(value) => (1, value, false),
            AlphaUpdate::Scale(factor) => (2, factor, false),
            AlphaUpdate::Invert => (0, 0, true),
        };
        ppa.srm_fix_alpha().write(|w| unsafe {
            w.srm_rx_alpha_mod().bits(alpha_mod);
            w.srm_rx_fix_alpha().bits(alpha_fix);
            w.srm_rx_alpha_inv().bit(alpha_inv)
        });
        ppa.rgb2gray().write(|w| unsafe {
            w.r().bits(config.rgb2gray.r);
            w.g().bits(config.rgb2gray.g);
            w.b().bits(config.rgb2gray.b)
        });
        ppa.srm_scal_rotate().write(|w| unsafe {
            w.srm_scal_x_int().bits((scale_x >> 4) as u8);
            w.srm_scal_x_frag().bits((scale_x & 15) as u8);
            w.srm_scal_y_int().bits((scale_y >> 4) as u8);
            w.srm_scal_y_frag().bits((scale_y & 15) as u8);
            w.srm_rotate_angle().bits(config.rotation.angle());
            w.srm_mirror_x().bit(config.mirror_x);
            w.srm_mirror_y().bit(config.mirror_y)
        });

        writeback(input.data);
        writeback(output.data);
        writeback(core::slice::from_ref(&tx));
        writeback(core::slice::from_ref(&rx));
        // SAFETY: The descriptors and buffers stay live through channel cleanup.
        unsafe {
            self.channels
                .start((&raw mut tx) as u32, (&raw mut rx) as u32)
        };
        ppa.srm_scal_rotate()
            .modify(|_, w| w.scal_rotate_start().set_bit());

        let result = self.wait_for_completion();
        self.channels.reset();
        if result.is_err() {
            PeripheralClockControl::reset(Peripheral::Ppa);
        }
        result?;
        // SAFETY: A cached destination covers whole cache lines because of the alignment check.
        unsafe { invalidate(output.data) };
        Ok(())
    }

    fn reset_for_transfer(&mut self) {
        self.channels.reset();
        let ppa = PPA::regs();
        ppa.srm_scal_rotate()
            .modify(|_, w| w.scal_rotate_rst().set_bit());
        ppa.srm_scal_rotate()
            .modify(|_, w| w.scal_rotate_rst().clear_bit());
    }

    fn wait_for_completion(&self) -> Result<(), Error> {
        let dma = DMA2D::regs();
        let (tx_channel, rx_channel) = self.channels.indices();
        let ppa = PPA::regs();
        loop {
            let rx_status = dma.in_int_raw_ch(rx_channel).read();
            let tx_status = dma.out_int_raw_ch(tx_channel).read();
            let parameter_status = ppa.srm_param_err_st().read().bits();
            if rx_status.in_dscr_err_ch_int_raw().bit()
                || rx_status.in_err_eof_ch_int_raw().bit()
                || rx_status.in_dscr_empty_ch_int_raw().bit()
                || tx_status.out_dscr_err_ch_int_raw().bit()
                || parameter_status != 0
            {
                debug!(
                    "SRM failed: DMA RX={:#x}, DMA TX={:#x}, PPA={:#x}, parameter={:#x}",
                    rx_status.bits(),
                    tx_status.bits(),
                    ppa.srm_status().read().bits(),
                    parameter_status,
                );
                return Err(Error::Hardware);
            }
            if rx_status.in_suc_eof_ch_int_raw().bit() {
                return Ok(());
            }
        }
    }
}

fn fits_in_image(image: Size, block: Size, offset: Offset) -> bool {
    offset.x <= image.width
        && offset.y <= image.height
        && block.width <= image.width - offset.x
        && block.height <= image.height - offset.y
}

fn scale_q4(factor: f32) -> Result<u16, Error> {
    if !(1.0 / 16.0..256.0).contains(&factor) {
        return Err(Error::InvalidScale);
    }
    Ok((factor * 16.0) as u16)
}

fn validate_config(
    input_format: PixelFormat,
    output_format: PixelFormat,
    config: &Config,
) -> Result<(), Error> {
    let input_info = input_format.info();
    let output_info = output_format.info();
    if !output_info.output_supported {
        return Err(Error::InvalidConfig);
    }
    let Rgb2Gray { r, g, b } = config.rgb2gray;
    if r as u16 + g as u16 + b as u16 != 256 {
        return Err(Error::InvalidConfig);
    }
    if input_format == PixelFormat::Yuv444 && config.input_yuv_range == ColorRange::Full {
        return Err(Error::InvalidConfig);
    }
    if config.byte_swap && !input_info.byte_swap_supported {
        return Err(Error::InvalidConfig);
    }
    if config.rgb_swap && !input_info.rgb_swap_supported {
        return Err(Error::InvalidConfig);
    }
    Ok(())
}

fn validate_region(
    image: Size,
    block: Size,
    offset: Offset,
    data_len: usize,
    format: PixelFormat,
) -> Result<(), Error> {
    let (align_x, align_y) = format.info().alignment;
    if !image.is_valid(MAX_DIMENSION)
        || !block.is_valid(MAX_DIMENSION)
        || !fits_in_image(image, block, offset)
    {
        return Err(Error::InvalidSize);
    }
    let required = format.buffer_len(image).ok_or(Error::InvalidSize)?;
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

fn validate_geometry(
    input: &Input<'_>,
    output: &Output<'_>,
    config: &Config,
) -> Result<(Size, u16, u16), Error> {
    let crop_size = config.crop_size.unwrap_or(input.size);
    let (transformed, scale_x, scale_y) = config.output_size_and_scale(input.size)?;
    validate_region(
        input.size,
        crop_size,
        config.crop_offset,
        input.data.len(),
        input.format,
    )?;
    validate_region(
        output.size,
        transformed,
        output.offset,
        output.data.len(),
        output.format,
    )?;
    Ok((crop_size, scale_x, scale_y))
}

fn validate_memory(input: &[u8], output: &[u8]) -> Result<(), Error> {
    if !(is_slice_in_dram(input) || is_slice_in_psram(input))
        || !(is_slice_in_dram(output) || is_slice_in_psram(output))
    {
        return Err(Error::UnsupportedMemoryRegion);
    }
    let output_address = output.as_ptr() as usize;
    if region_needs_cache_op(output_address, output.len()) {
        let alignment =
            region_dma_alignment(output_address).ok_or(Error::UnsupportedMemoryRegion)?;
        if !output_address.is_multiple_of(alignment) || !output.len().is_multiple_of(alignment) {
            return Err(Error::UnalignedBuffer);
        }
    }
    Ok(())
}

#[cfg(esp32p4)]
fn needs_macro_block_order_bypass(
    crop_size: Size,
    scale_x: u16,
    scale_y: u16,
    rotation: Rotation,
    output_format: PixelFormat,
) -> bool {
    const MACRO_BLOCK_HEIGHT: usize = 32;
    const DMA2D_FIFO_DEPTH_BITS: usize = 12 * 128;

    let (width, height, sx, sy) = match rotation {
        Rotation::Degrees90 | Rotation::Degrees270 => {
            (crop_size.height, crop_size.width, scale_y, scale_x)
        }
        Rotation::Degrees0 | Rotation::Degrees180 => {
            (crop_size.width, crop_size.height, scale_x, scale_y)
        }
    };
    let output_width = width * sx as usize / 16;
    let width_divisor = match output_format {
        PixelFormat::Argb8888 | PixelFormat::Rgb888 => 32,
        _ => 64,
    };
    let last_width = (output_width - 1) % width_divisor + 1;
    let last_height = ((height - 1) % MACRO_BLOCK_HEIGHT + 1) * sy as usize / 16;
    let last_bits = last_width * last_height * output_format.bits_per_pixel();
    // DIG-734: DMA2D can miss EOF when the trailing macroblock is no larger than its FIFO.
    // See <https://github.com/espressif/esp-idf/blob/ce2100de51a4d9a372f26578fd2ee763ca4b1279/components/esp_driver_ppa/src/ppa_srm.c#L163-L202>
    // and <https://github.com/espressif/esp-idf/issues/19462>.
    (output_width > width_divisor || height > MACRO_BLOCK_HEIGHT)
        && last_bits <= DMA2D_FIFO_DEPTH_BITS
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
        format: PixelFormat,
    ) -> Self {
        const DMA2D: u32 = 1 << 29;
        const EOF: u32 = 1 << 30;
        const OWNER: u32 = 1 << 31;
        Self([
            block.height as u32 | ((block.width as u32) << 14) | DMA2D | EOF | OWNER,
            picture.height as u32
                | ((picture.width as u32) << 14)
                | (format.info().dma_pixel_size << 28),
            offset.y as u32 | ((offset.x as u32) << 14),
            buffer as u32,
            0,
            0,
        ])
    }
}
