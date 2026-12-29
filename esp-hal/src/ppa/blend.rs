#![cfg_attr(docsrs, procmacros::doc_replace(
    "output_alignment" => {
        cfg(soc_internal_memory_cached) => "Destination addresses and buffer lengths must be multiples of 64 bytes in internal RAM and 128 bytes in PSRAM.",
        _ => "PSRAM destination addresses and buffer lengths must be multiples of 64 bytes."
    }
))]
//! # Alpha Blending
//!
//! ## Overview
//!
//! The pixel processing accelerator (PPA) blending engine composites a foreground image over a
//! background image into a destination image using Porter-Duff source-over alpha blending,
//! optional color keying, color look-up table (CLUT) palettes, alpha masks (`A4` and `A8`), and
//! color space conversion.
//!
//! ## Configuration
//!
//! [`Background`], [`Foreground`], and [`Output`] describe the three image buffers and their
//! offsets, and [`Blend::run`] takes the shared dimensions of the blended rectangle. [`Config`]
//! configures channel or byte swaps, alpha updates, fixed foreground RGB color for alpha masks,
//! color keying, YUV color space parameters, and grayscale weights. Indexed formats (`L4` and
//! `L8`) require loading the corresponding palette first via [`Blend::set_background_clut`] or
//! [`Blend::set_foreground_clut`].
//!
//! Image buffers must meet the following requirements:
//!
//! - Each buffer must contain at least `format.buffer_len(size)` bytes.
//! - Buffers must be entirely within internal RAM or initialized PSRAM.
//! - __output_alignment__
//!
//! PSRAM encryption and ECC configurations requiring strictly aligned memory transactions are
//! not supported.
//!
//! ## Examples
//!
//! ### Alpha blending two ARGB8888 images
//!
//! ```rust, no_run
//! # {before_snippet}
//! use esp_hal::ppa::{
//!     Offset,
//!     Size,
//!     blend::{
//!         Background,
//!         BackgroundFormat,
//!         Blend,
//!         Config,
//!         Foreground,
//!         ForegroundFormat,
//!         Output,
//!         OutputFormat,
//!     },
//! };
//!
//! let size = Size {
//!     width: 16,
//!     height: 16,
//! };
//! let background = [0u8; 16 * 16 * 4];
//! let foreground = [0u8; 16 * 16 * 4];
//! let mut destination = [0u8; 16 * 16 * 4];
//! let mut blend = Blend::new(
//!     peripherals.PPA,
//!     peripherals.DMA2D_TX_CH0,
//!     peripherals.DMA2D_TX_CH1,
//!     peripherals.DMA2D_RX_CH0,
//! );
//! blend.run(
//!     Background {
//!         data: &background,
//!         size,
//!         format: BackgroundFormat::Argb8888,
//!         offset: Offset::default(),
//!     },
//!     Foreground {
//!         data: &foreground,
//!         size,
//!         format: ForegroundFormat::Argb8888,
//!         offset: Offset::default(),
//!     },
//!     Output {
//!         data: &mut destination,
//!         size,
//!         format: OutputFormat::Argb8888,
//!         offset: Offset::default(),
//!     },
//!     size,
//!     Config::default(),
//! )?;
//! # {after_snippet}
//! ```

use core::marker::PhantomData;

use super::{
    AlphaUpdate,
    BLEND_RX_TRIGGER,
    BlendMode,
    ColorRange,
    ColorStandard,
    Descriptor,
    DescriptorMode,
    Error,
    FormatSpec,
    Offset,
    PpaPeripheral,
    Rgb2Gray,
    Size,
    configure_dma_channels,
    validate_memory_region,
    validate_output_memory,
    validate_region,
    wait_blend_transfer,
};
use crate::{
    Blocking,
    DriverMode,
    dma2d::{AnyDma2dRxChannel, AnyDma2dTxChannel, Channels, invalidate, writeback},
    peripherals::PPA,
};

const BLEND_BG_TX_TRIGGER: u8 = 2;
const BLEND_FG_TX_TRIGGER: u8 = 3;
const MAX_CLUT_ENTRIES: usize = 256;

/// 24-bit RGB color value.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct Rgb {
    /// Red channel.
    pub r: u8,
    /// Green channel.
    pub g: u8,
    /// Blue channel.
    pub b: u8,
}

/// 32-bit ARGB color value for CLUT palette entries.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct Argb {
    /// Alpha channel.
    pub a: u8,
    /// Red channel.
    pub r: u8,
    /// Green channel.
    pub g: u8,
    /// Blue channel.
    pub b: u8,
}

impl Argb {
    const fn to_clut_word(self) -> u32 {
        ((self.a as u32) << 24) | ((self.r as u32) << 16) | ((self.g as u32) << 8) | (self.b as u32)
    }
}

/// Inclusive per-channel RGB threshold range for color keying.
///
/// Each channel of [`Self::low`] must be less than or equal to the corresponding channel of
/// [`Self::high`].
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct ColorKeyRange {
    /// Minimum RGB threshold (inclusive).
    pub low: Rgb,
    /// Maximum RGB threshold (inclusive).
    pub high: Rgb,
}

impl ColorKeyRange {
    const fn is_valid(self) -> bool {
        self.low.r <= self.high.r && self.low.g <= self.high.g && self.low.b <= self.high.b
    }
}

/// Pixel selected when only the background matches its color-key range.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub enum ColorKeyMatchOutput {
    /// Outputs the background pixel.
    #[default]
    Background,
    /// Outputs the foreground pixel.
    Foreground,
}

/// Color keying configuration for a PPA blend operation.
///
/// For each pixel, after input format conversion, palette lookup, or fixed foreground RGB
/// expansion:
///
/// - If neither layer matches its key range, normal alpha blending applies.
/// - If only the foreground matches, the background pixel is output.
/// - If only the background matches, the layer selected by [`Self::background_match_output`] is
///   output.
/// - If both layers match, [`Self::default_color`] is output.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash, procmacros::BuilderLite)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub struct ColorKey {
    /// Background color-key range. When `None`, background color keying is disabled.
    background_range: Option<ColorKeyRange>,
    /// Foreground color-key range. When `None`, foreground color keying is disabled.
    foreground_range: Option<ColorKeyRange>,
    /// Fallback RGB color output when both layers match their color-key ranges.
    default_color: Rgb,
    /// Pixel selected when only the background matches its color-key range.
    background_match_output: ColorKeyMatchOutput,
}

/// Pixel formats supported for the blend background layer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub enum BackgroundFormat {
    /// ARGB8888, stored as B, G, R, A bytes.
    Argb8888,
    /// RGB888, stored as B, G, R bytes.
    Rgb888,
    /// RGB565 in native byte order.
    Rgb565,
    /// 8-bit indexed color using the background CLUT loaded via [`Blend::set_background_clut`].
    L8,
    /// 4-bit indexed color using the first 16 entries of the background CLUT loaded via
    /// [`Blend::set_background_clut`].
    ///
    /// Each byte packs two pixels, with the even-column pixel in the low nibble and the odd-column
    /// pixel in the high nibble. Widths, horizontal offsets, and region widths must be even.
    L4,
    /// Packed YUV 4:2:0 (12 bits per pixel).
    ///
    /// Each 2x2 block stores `Cb, Y00, Y01` in the first row and `Cr, Y10, Y11` in the second.
    /// Widths, heights, offsets, and region dimensions must all be even.
    Yuv420,
    /// Packed UYVY 4:2:2.
    ///
    /// Widths, horizontal offsets, and region widths must be even.
    Uyvy422,
    /// Packed VYUY 4:2:2.
    ///
    /// Widths, horizontal offsets, and region widths must be even.
    Vyuy422,
    /// Packed YUYV 4:2:2.
    ///
    /// Widths, horizontal offsets, and region widths must be even.
    Yuyv422,
    /// Packed YVYU 4:2:2.
    ///
    /// Widths, horizontal offsets, and region widths must be even.
    Yvyu422,
    /// 8-bit grayscale.
    Gray8,
}

impl BackgroundFormat {
    /// Returns the number of bits per pixel.
    #[instability::unstable]
    pub fn bits_per_pixel(self) -> usize {
        self.spec().bits_per_pixel
    }

    /// Returns the minimum buffer length in bytes for an image of `size`, or `None` if the
    /// dimensions do not satisfy the format's alignment requirements or the length overflows.
    #[instability::unstable]
    pub fn buffer_len(self, size: Size) -> Option<usize> {
        self.spec().buffer_len(size)
    }

    const fn spec(self) -> FormatSpec {
        match self {
            Self::Argb8888 => FormatSpec::ARGB8888,
            Self::Rgb888 => FormatSpec::RGB888,
            Self::Rgb565 => FormatSpec::RGB565,
            Self::L8 => FormatSpec::L8,
            Self::L4 => FormatSpec::L4,
            Self::Yuv420 => FormatSpec::YUV420,
            Self::Uyvy422 => FormatSpec::UYVY422,
            Self::Vyuy422 => FormatSpec::VYUY422,
            Self::Yuyv422 => FormatSpec::YUYV422,
            Self::Yvyu422 => FormatSpec::YVYU422,
            Self::Gray8 => FormatSpec::GRAY8,
        }
    }

    const fn requires_clut(self) -> bool {
        matches!(self, Self::L8 | Self::L4)
    }
}

/// Pixel formats supported for the blend foreground layer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub enum ForegroundFormat {
    /// ARGB8888, stored as B, G, R, A bytes.
    Argb8888,
    /// RGB888, stored as B, G, R bytes.
    Rgb888,
    /// RGB565 in native byte order.
    Rgb565,
    /// 8-bit indexed color using the foreground CLUT loaded via [`Blend::set_foreground_clut`].
    L8,
    /// 4-bit indexed color using the first 16 entries of the foreground CLUT loaded via
    /// [`Blend::set_foreground_clut`].
    ///
    /// Each byte packs two pixels, with the even-column pixel in the low nibble and the odd-column
    /// pixel in the high nibble. Widths, horizontal offsets, and region widths must be even.
    L4,
    /// 8-bit alpha mask combined with [`Config::with_foreground_fixed_rgb`].
    A8,
    /// 4-bit alpha mask combined with [`Config::with_foreground_fixed_rgb`].
    ///
    /// Each byte packs two pixels, with the even-column pixel in the low nibble and the odd-column
    /// pixel in the high nibble. Each 4-bit alpha value is expanded to 8 bits by zero-filling the
    /// lower 4 bits (`0xf` expands to `240`). Widths, horizontal offsets, and region widths must
    /// be even.
    A4,
}

impl ForegroundFormat {
    /// Returns the number of bits per pixel.
    #[instability::unstable]
    pub fn bits_per_pixel(self) -> usize {
        self.spec().bits_per_pixel
    }

    /// Returns the minimum buffer length in bytes for an image of `size`, or `None` if the
    /// dimensions do not satisfy the format's alignment requirements or the length overflows.
    #[instability::unstable]
    pub fn buffer_len(self, size: Size) -> Option<usize> {
        self.spec().buffer_len(size)
    }

    const fn spec(self) -> FormatSpec {
        match self {
            Self::Argb8888 => FormatSpec::ARGB8888,
            Self::Rgb888 => FormatSpec::RGB888,
            Self::Rgb565 => FormatSpec::RGB565,
            Self::L8 => FormatSpec::L8,
            Self::L4 => FormatSpec::L4,
            Self::A8 => FormatSpec::A8,
            Self::A4 => FormatSpec::A4,
        }
    }

    const fn requires_clut(self) -> bool {
        matches!(self, Self::L8 | Self::L4)
    }
}

/// Pixel formats supported for the blend destination image.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub enum OutputFormat {
    /// ARGB8888, stored as B, G, R, A bytes.
    Argb8888,
    /// RGB888, stored as B, G, R bytes.
    Rgb888,
    /// RGB565 in native byte order.
    Rgb565,
    /// Packed YUV 4:2:0 (12 bits per pixel).
    ///
    /// Each 2x2 block stores `Cb, Y00, Y01` in the first row and `Cr, Y10, Y11` in the second.
    /// Widths, heights, offsets, and region dimensions must all be even.
    Yuv420,
    /// Packed UYVY 4:2:2.
    ///
    /// Widths, horizontal offsets, and region widths must be even.
    Uyvy422,
    /// 8-bit grayscale, using [`Rgb2Gray`] weights.
    Gray8,
}

impl OutputFormat {
    /// Returns the number of bits per pixel.
    #[instability::unstable]
    pub fn bits_per_pixel(self) -> usize {
        self.spec().bits_per_pixel
    }

    /// Returns the minimum buffer length in bytes for an image of `size`, or `None` if the
    /// dimensions do not satisfy the format's alignment requirements or the length overflows.
    #[instability::unstable]
    pub fn buffer_len(self, size: Size) -> Option<usize> {
        self.spec().buffer_len(size)
    }

    const fn spec(self) -> FormatSpec {
        match self {
            Self::Argb8888 => FormatSpec::ARGB8888,
            Self::Rgb888 => FormatSpec::RGB888,
            Self::Rgb565 => FormatSpec::RGB565,
            Self::Yuv420 => FormatSpec::YUV420,
            Self::Uyvy422 => FormatSpec::UYVY422,
            Self::Gray8 => FormatSpec::GRAY8,
        }
    }
}

/// Background input image for a blend operation.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct Background<'a> {
    /// Background pixels. See the [buffer requirements][self].
    pub data: &'a [u8],
    /// Full background image dimensions.
    pub size: Size,
    /// Pixel format.
    pub format: BackgroundFormat,
    /// Top-left offset of the region to read from the background.
    pub offset: Offset,
}

/// Foreground input image for a blend operation.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct Foreground<'a> {
    /// Foreground pixels. See the [buffer requirements][self].
    pub data: &'a [u8],
    /// Full foreground image dimensions.
    pub size: Size,
    /// Pixel format.
    pub format: ForegroundFormat,
    /// Top-left offset of the region to read from the foreground.
    pub offset: Offset,
}

/// Destination image for a blend operation.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct Output<'a> {
    /// Destination pixels. See the [buffer requirements][self].
    pub data: &'a mut [u8],
    /// Full destination image dimensions.
    pub size: Size,
    /// Pixel format.
    pub format: OutputFormat,
    /// Top-left offset of the region to write in the destination.
    pub offset: Offset,
}

/// Configuration for a PPA blend operation.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash, procmacros::BuilderLite)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub struct Config {
    /// Swaps red and blue channels on RGB565, RGB888, or ARGB8888 background inputs.
    background_rgb_swap: bool,
    /// Swaps byte order on RGB565 or ARGB8888 background inputs.
    background_byte_swap: bool,
    /// Alpha channel update applied to the background image.
    background_alpha_update: AlphaUpdate,
    /// Color value range of YUV background input. Ignored for non-YUV backgrounds.
    background_yuv_range: ColorRange,
    /// Color conversion standard of YUV background input. Ignored for non-YUV backgrounds.
    background_yuv_standard: ColorStandard,
    /// Swaps red and blue channels on RGB565, RGB888, or ARGB8888 foreground inputs.
    foreground_rgb_swap: bool,
    /// Swaps byte order on RGB565 or ARGB8888 foreground inputs.
    foreground_byte_swap: bool,
    /// Alpha channel update applied to the foreground image.
    foreground_alpha_update: AlphaUpdate,
    /// Fixed RGB color used with [`ForegroundFormat::A4`] and [`ForegroundFormat::A8`]. Ignored
    /// for other foreground formats.
    foreground_fixed_rgb: Rgb,
    /// Optional color keying configuration.
    color_key: Option<ColorKey>,
    /// Color value range of YUV output. Ignored for non-YUV outputs.
    output_yuv_range: ColorRange,
    /// Color conversion standard of YUV output. Ignored for non-YUV outputs.
    output_yuv_standard: ColorStandard,
    /// Weights used when converting blended RGB output to [`OutputFormat::Gray8`].
    rgb2gray: Rgb2Gray,
}

/// PPA alpha blending driver.
///
/// The driver owns the PPA, two DMA2D transmit channels (background and foreground), and one
/// DMA2D receive channel.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct Blend<'d, Dm: DriverMode> {
    // Dropped before `ppa` so CLUT memory is disabled while the PPA clock is still enabled.
    clut: ClutState,
    ppa: PpaPeripheral<'d>,
    channels: Channels<'d, 2>,
    _mode: PhantomData<Dm>,
}

impl<'d> Blend<'d, Blocking> {
    /// Creates a new blocking blend driver with two DMA2D transmit channels and one receive
    /// channel.
    #[instability::unstable]
    pub fn new(
        ppa: PPA<'d>,
        background_tx: impl Into<AnyDma2dTxChannel<'d>>,
        foreground_tx: impl Into<AnyDma2dTxChannel<'d>>,
        rx: impl Into<AnyDma2dRxChannel<'d>>,
    ) -> Self {
        let channels = Channels::new([background_tx.into(), foreground_tx.into()], rx);
        Self {
            clut: ClutState::default(),
            ppa: PpaPeripheral::new(ppa),
            channels,
            _mode: PhantomData,
        }
    }
}

impl<Dm: DriverMode> Blend<'_, Dm> {
    /// Loads the background color look-up table (CLUT) used by [`BackgroundFormat::L4`] and
    /// [`BackgroundFormat::L8`].
    ///
    /// Entries are written starting at index `0`, and any remaining slots up to `256` are cleared
    /// to transparent black. The loaded palette remains active across subsequent [`Self::run`]
    /// calls until overwritten, cleared with [`Self::clear_background_clut`], or reset by a
    /// hardware error.
    ///
    /// # Errors
    ///
    /// - [`Error::InvalidConfig`] when `entries` is empty or contains more than `256` items.
    #[instability::unstable]
    pub fn set_background_clut(&mut self, entries: &[Argb]) -> Result<(), Error> {
        self.clut
            .load(&mut self.ppa, ClutLayer::Background, entries)
    }

    /// Clears the background CLUT state and disables CLUT memory if the foreground CLUT is not
    /// loaded.
    #[instability::unstable]
    pub fn clear_background_clut(&mut self) {
        self.clut.clear(&mut self.ppa, ClutLayer::Background);
    }

    /// Loads the foreground color look-up table (CLUT) used by [`ForegroundFormat::L4`] and
    /// [`ForegroundFormat::L8`].
    ///
    /// Entries are written starting at index `0`, and any remaining slots up to `256` are cleared
    /// to transparent black. The loaded palette remains active across subsequent [`Self::run`]
    /// calls until overwritten, cleared with [`Self::clear_foreground_clut`], or reset by a
    /// hardware error.
    ///
    /// # Errors
    ///
    /// - [`Error::InvalidConfig`] when `entries` is empty or contains more than `256` items.
    #[instability::unstable]
    pub fn set_foreground_clut(&mut self, entries: &[Argb]) -> Result<(), Error> {
        self.clut
            .load(&mut self.ppa, ClutLayer::Foreground, entries)
    }

    /// Clears the foreground CLUT state and disables CLUT memory if the background CLUT is not
    /// loaded.
    #[instability::unstable]
    pub fn clear_foreground_clut(&mut self) {
        self.clut.clear(&mut self.ppa, ClutLayer::Foreground);
    }

    /// Composites `foreground` over `background` into `output` over a rectangle of size `region`.
    ///
    /// The blended `region` must fit within each image at its offset. Inputs without an alpha
    /// channel are treated as opaque (`255`) before applying any [`AlphaUpdate`]. On success,
    /// pixels outside the destination region are unchanged.
    ///
    /// # Errors
    ///
    /// - [`Error::InvalidConfig`] when swap, color key, or grayscale weight settings are invalid,
    ///   or when an indexed layer does not have its CLUT loaded.
    /// - [`Error::InvalidSize`] when image dimensions, offsets, region size, or buffer lengths are
    ///   invalid.
    /// - [`Error::UnalignedBuffer`] when the destination address or length is unaligned.
    /// - [`Error::UnsupportedMemoryRegion`] when a buffer is outside internal RAM or initialized
    ///   PSRAM.
    /// - [`Error::Hardware`] on a peripheral error.
    ///
    /// After a hardware error, the destination contents are unspecified and any loaded CLUTs must
    /// be reloaded before using indexed formats again.
    #[instability::unstable]
    pub fn run(
        &mut self,
        background: Background<'_>,
        foreground: Foreground<'_>,
        output: Output<'_>,
        region: Size,
        config: Config,
    ) -> Result<(), Error> {
        validate_config(background.format, foreground.format, &self.clut, &config)?;
        validate_geometry(&background, &foreground, &output, region)?;
        validate_memory_region(background.data)?;
        validate_memory_region(foreground.data)?;
        validate_output_memory(output.data)?;

        let bg_spec = background.format.spec();
        let fg_spec = foreground.format.spec();
        let out_spec = output.format.spec();

        let mut bg_desc = Descriptor::new(
            background.data.as_ptr(),
            background.size,
            region,
            background.offset,
            bg_spec.dma_pixel_size,
        );
        let mut fg_desc = Descriptor::new(
            foreground.data.as_ptr(),
            foreground.size,
            region,
            foreground.offset,
            fg_spec.dma_pixel_size,
        );
        let mut rx_desc = Descriptor::new(
            output.data.as_mut_ptr(),
            output.size,
            region,
            output.offset,
            out_spec.dma_pixel_size,
        );
        self.reset_for_transfer();

        self.channels
            .connect([BLEND_BG_TX_TRIGGER, BLEND_FG_TX_TRIGGER], BLEND_RX_TRIGGER);
        configure_dma_channels(&mut self.channels, DescriptorMode::Block);

        let ppa = self.ppa.regs();
        ppa.blend_color_mode().write(|w| unsafe {
            w.blend0_rx_cm().bits(bg_spec.color_mode);
            w.blend1_rx_cm().bits(fg_spec.color_mode);
            w.blend_tx_cm().bits(out_spec.color_mode);
            w.blend0_rx_yuv_range()
                .bit(config.background_yuv_range == ColorRange::Full);
            w.blend0_rx_yuv2rgb_protocal()
                .bit(config.background_yuv_standard == ColorStandard::Bt709);
            w.blend_tx_yuv_range()
                .bit(config.output_yuv_range == ColorRange::Full);
            w.blend_tx_rgb2yuv_protocal()
                .bit(config.output_yuv_standard == ColorStandard::Bt709);
            w.blend0_rx_yuv422_byte_order()
                .bits(bg_spec.yuv422_byte_order)
        });
        ppa.blend_byte_order().write(|w| {
            w.blend0_rx_byte_swap_en().bit(config.background_byte_swap);
            w.blend0_rx_rgb_swap_en().bit(config.background_rgb_swap);
            w.blend1_rx_byte_swap_en().bit(config.foreground_byte_swap);
            w.blend1_rx_rgb_swap_en().bit(config.foreground_rgb_swap)
        });
        let (bg_mod, bg_fix, bg_inv) = config.background_alpha_update.reg_fields();
        let (fg_mod, fg_fix, fg_inv) = config.foreground_alpha_update.reg_fields();
        ppa.blend_fix_alpha().write(|w| unsafe {
            w.blend0_rx_alpha_mod().bits(bg_mod);
            w.blend0_rx_fix_alpha().bits(bg_fix);
            w.blend0_rx_alpha_inv().bit(bg_inv);
            w.blend1_rx_alpha_mod().bits(fg_mod);
            w.blend1_rx_fix_alpha().bits(fg_fix);
            w.blend1_rx_alpha_inv().bit(fg_inv)
        });
        ppa.blend_rgb().write(|w| unsafe {
            w.blend1_rx_r().bits(config.foreground_fixed_rgb.r);
            w.blend1_rx_g().bits(config.foreground_fixed_rgb.g);
            w.blend1_rx_b().bits(config.foreground_fixed_rgb.b)
        });
        configure_color_key(ppa, config.color_key);
        self.ppa.set_rgb2gray(config.rgb2gray);

        writeback(background.data);
        writeback(foreground.data);
        writeback(output.data);
        writeback(core::slice::from_ref(&bg_desc));
        writeback(core::slice::from_ref(&fg_desc));
        writeback(core::slice::from_ref(&rx_desc));
        // SAFETY: The descriptors and buffers stay live through channel cleanup.
        unsafe {
            self.channels.start(
                [(&raw mut bg_desc) as u32, (&raw mut fg_desc) as u32],
                (&raw mut rx_desc) as u32,
            );
        }
        self.ppa.start_blend_engine(region, BlendMode::Blend);

        let result = wait_blend_transfer(&self.ppa, &self.channels);
        self.channels.reset();
        if result.is_err() {
            self.ppa.reset();
            self.clut.reset();
        }
        // RX can write the destination before reporting an error.
        // SAFETY: A cached destination covers whole cache lines because of the alignment check.
        unsafe { invalidate(output.data) };
        result
    }

    fn reset_for_transfer(&mut self) {
        self.channels.reset();
        self.ppa.reset_blend_engine();
    }
}

#[derive(Clone, Copy)]
enum ClutLayer {
    Background,
    Foreground,
}

#[derive(Debug, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
struct ClutState {
    background_loaded: bool,
    foreground_loaded: bool,
}

impl ClutState {
    fn is_enabled(&self) -> bool {
        self.background_loaded || self.foreground_loaded
    }

    fn load(
        &mut self,
        ppa: &mut PpaPeripheral<'_>,
        layer: ClutLayer,
        entries: &[Argb],
    ) -> Result<(), Error> {
        if entries.is_empty() || entries.len() > MAX_CLUT_ENTRIES {
            return Err(Error::InvalidConfig);
        }

        let regs = ppa.regs();
        set_clut_mem_enabled(regs, true);
        // Resetting the FIFO pointer does not clear SRAM, so clear any trailing entries up to 256.
        let words = entries
            .iter()
            .map(|entry| entry.to_clut_word())
            .chain(core::iter::repeat_n(0, MAX_CLUT_ENTRIES - entries.len()));
        match layer {
            ClutLayer::Background => {
                regs.clut_conf()
                    .modify(|_, w| w.blend0_clut_mem_rst().set_bit());
                regs.clut_conf()
                    .modify(|_, w| w.blend0_clut_mem_rst().clear_bit());
                for word in words {
                    regs.blend0_clut_data()
                        .write(|w| unsafe { w.rdwr_word_blend0_clut().bits(word) });
                }
                self.background_loaded = true;
            }
            ClutLayer::Foreground => {
                regs.clut_conf()
                    .modify(|_, w| w.blend1_clut_mem_rst().set_bit());
                regs.clut_conf()
                    .modify(|_, w| w.blend1_clut_mem_rst().clear_bit());
                for word in words {
                    regs.blend1_clut_data()
                        .write(|w| unsafe { w.rdwr_word_blend1_clut().bits(word) });
                }
                self.foreground_loaded = true;
            }
        }
        Ok(())
    }

    fn clear(&mut self, ppa: &mut PpaPeripheral<'_>, layer: ClutLayer) {
        let was_enabled = self.is_enabled();
        match layer {
            ClutLayer::Background => self.background_loaded = false,
            ClutLayer::Foreground => self.foreground_loaded = false,
        }
        if was_enabled && !self.is_enabled() {
            set_clut_mem_enabled(ppa.regs(), false);
        }
    }

    fn reset(&mut self) {
        self.background_loaded = false;
        self.foreground_loaded = false;
    }
}

impl Drop for ClutState {
    fn drop(&mut self) {
        if self.is_enabled() {
            set_clut_mem_enabled(PPA::regs(), false);
        }
    }
}

fn set_clut_mem_enabled(ppa: &crate::pac::ppa::RegisterBlock, enabled: bool) {
    ppa.clut_conf().modify(|_, w| {
        w.apb_fifo_mask().clear_bit();
        w.blend_clut_mem_force_pd().clear_bit();
        w.blend_clut_mem_clk_ena().bit(enabled);
        w.blend_clut_mem_force_pu().bit(enabled)
    });
}

fn configure_color_key(ppa: &crate::pac::ppa::RegisterBlock, color_key: Option<ColorKey>) {
    // Setting the lower threshold above the upper threshold disables color keying for that layer.
    // See <https://github.com/espressif/esp-idf/blob/ce2100de51a4d9a372f26578fd2ee763ca4b1279/components/esp_driver_ppa/src/ppa_blend.c#L158-L168>.
    const DISABLED: ColorKeyRange = ColorKeyRange {
        low: Rgb {
            r: 0xff,
            g: 0xff,
            b: 0xff,
        },
        high: Rgb { r: 0, g: 0, b: 0 },
    };

    let (bg, fg, default_color, reverse) = match color_key {
        Some(ck) => (
            ck.background_range.unwrap_or(DISABLED),
            ck.foreground_range.unwrap_or(DISABLED),
            ck.default_color,
            ck.background_match_output == ColorKeyMatchOutput::Foreground,
        ),
        None => (DISABLED, DISABLED, Rgb::default(), false),
    };

    ppa.ck_bg_low().write(|w| unsafe {
        w.colorkey_bg_r_low().bits(bg.low.r);
        w.colorkey_bg_g_low().bits(bg.low.g);
        w.colorkey_bg_b_low().bits(bg.low.b)
    });
    ppa.ck_bg_high().write(|w| unsafe {
        w.colorkey_bg_r_high().bits(bg.high.r);
        w.colorkey_bg_g_high().bits(bg.high.g);
        w.colorkey_bg_b_high().bits(bg.high.b)
    });
    ppa.ck_fg_low().write(|w| unsafe {
        w.colorkey_fg_r_low().bits(fg.low.r);
        w.colorkey_fg_g_low().bits(fg.low.g);
        w.colorkey_fg_b_low().bits(fg.low.b)
    });
    ppa.ck_fg_high().write(|w| unsafe {
        w.colorkey_fg_r_high().bits(fg.high.r);
        w.colorkey_fg_g_high().bits(fg.high.g);
        w.colorkey_fg_b_high().bits(fg.high.b)
    });
    ppa.ck_default().write(|w| unsafe {
        w.colorkey_default_r().bits(default_color.r);
        w.colorkey_default_g().bits(default_color.g);
        w.colorkey_default_b().bits(default_color.b);
        w.colorkey_fg_bg_reverse().bit(reverse)
    });
}

fn validate_config(
    background: BackgroundFormat,
    foreground: ForegroundFormat,
    clut: &ClutState,
    config: &Config,
) -> Result<(), Error> {
    let bg_spec = background.spec();
    let fg_spec = foreground.spec();
    if !config.rgb2gray.is_valid() {
        return Err(Error::InvalidConfig);
    }
    if (background.requires_clut() && !clut.background_loaded)
        || (foreground.requires_clut() && !clut.foreground_loaded)
    {
        return Err(Error::InvalidConfig);
    }
    if (config.background_byte_swap && !bg_spec.byte_swap_supported)
        || (config.background_rgb_swap && !bg_spec.rgb_swap_supported)
        || (config.foreground_byte_swap && !fg_spec.byte_swap_supported)
        || (config.foreground_rgb_swap && !fg_spec.rgb_swap_supported)
    {
        return Err(Error::InvalidConfig);
    }
    if let Some(color_key) = config.color_key {
        for range in [color_key.background_range, color_key.foreground_range]
            .into_iter()
            .flatten()
        {
            if !range.is_valid() {
                return Err(Error::InvalidConfig);
            }
        }
    }
    Ok(())
}

fn validate_geometry(
    background: &Background<'_>,
    foreground: &Foreground<'_>,
    output: &Output<'_>,
    region: Size,
) -> Result<(), Error> {
    validate_region(
        background.size,
        region,
        background.offset,
        background.data.len(),
        background.format.spec(),
    )?;
    validate_region(
        foreground.size,
        region,
        foreground.offset,
        foreground.data.len(),
        foreground.format.spec(),
    )?;
    validate_region(
        output.size,
        region,
        output.offset,
        output.data.len(),
        output.format.spec(),
    )?;
    Ok(())
}
