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
//! background image into a destination image using Porter-Duff source-over alpha blending and
//! color space conversion.
//!
//! ## Configuration
//!
//! [`Background`], [`Foreground`], and [`Output`] describe the three image buffers and their
//! offsets, and [`Blend::run`] takes the shared dimensions of the blended rectangle. [`Config`]
//! configures channel or byte swaps, alpha updates, YUV color space parameters, and grayscale
//! weights.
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
            Self::Yuv420 => FormatSpec::YUV420,
            Self::Uyvy422 => FormatSpec::UYVY422,
            Self::Vyuy422 => FormatSpec::VYUY422,
            Self::Yuyv422 => FormatSpec::YUYV422,
            Self::Yvyu422 => FormatSpec::YVYU422,
            Self::Gray8 => FormatSpec::GRAY8,
        }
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
        }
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
            ppa: PpaPeripheral::new(ppa),
            channels,
            _mode: PhantomData,
        }
    }
}

impl<Dm: DriverMode> Blend<'_, Dm> {
    /// Composites `foreground` over `background` into `output` over a rectangle of size `region`.
    ///
    /// The blended `region` must fit within each image at its offset. Inputs without an alpha
    /// channel are treated as opaque (`255`) before applying any [`AlphaUpdate`]. On success,
    /// pixels outside the destination region are unchanged.
    ///
    /// # Errors
    ///
    /// - [`Error::InvalidConfig`] when swap or grayscale weight settings are invalid.
    /// - [`Error::InvalidSize`] when image dimensions, offsets, region size, or buffer lengths are
    ///   invalid.
    /// - [`Error::UnalignedBuffer`] when the destination address or length is unaligned.
    /// - [`Error::UnsupportedMemoryRegion`] when a buffer is outside internal RAM or initialized
    ///   PSRAM.
    /// - [`Error::Hardware`] on a peripheral error.
    ///
    /// The destination contents are unspecified after a hardware error.
    #[instability::unstable]
    pub fn run(
        &mut self,
        background: Background<'_>,
        foreground: Foreground<'_>,
        output: Output<'_>,
        region: Size,
        config: Config,
    ) -> Result<(), Error> {
        validate_config(background.format, foreground.format, &config)?;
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
        ppa.blend_color_mode().write(|w| {
            w.blend0_rx_cm().variant(bg_spec.blend_bg_cm());
            match foreground.format {
                ForegroundFormat::Argb8888 => w.blend1_rx_cm().argb8888(),
                ForegroundFormat::Rgb888 => w.blend1_rx_cm().rgb888(),
                ForegroundFormat::Rgb565 => w.blend1_rx_cm().rgb565(),
            };
            w.blend_tx_cm().variant(out_spec.blend_tx_cm());
            match config.background_yuv_range {
                ColorRange::Limited => w.blend0_rx_yuv_range().limit(),
                ColorRange::Full => w.blend0_rx_yuv_range().full(),
            };
            match config.background_yuv_standard {
                ColorStandard::Bt601 => w.blend0_rx_yuv2rgb_protocal().bt601(),
                ColorStandard::Bt709 => w.blend0_rx_yuv2rgb_protocal().bt709(),
            };
            match config.output_yuv_range {
                ColorRange::Limited => w.blend_tx_yuv_range().limit(),
                ColorRange::Full => w.blend_tx_yuv_range().full(),
            };
            match config.output_yuv_standard {
                ColorStandard::Bt601 => w.blend_tx_rgb2yuv_protocal().bt601(),
                ColorStandard::Bt709 => w.blend_tx_rgb2yuv_protocal().bt709(),
            };
            w.blend0_rx_yuv422_byte_order()
                .variant(bg_spec.blend_yuv422_byte_order())
        });
        ppa.blend_byte_order().write(|w| {
            w.blend0_rx_byte_swap_en().bit(config.background_byte_swap);
            w.blend0_rx_rgb_swap_en().bit(config.background_rgb_swap);
            w.blend1_rx_byte_swap_en().bit(config.foreground_byte_swap);
            w.blend1_rx_rgb_swap_en().bit(config.foreground_rgb_swap)
        });
        let (bg_mod, bg_fix, bg_inv) = config.background_alpha_update.reg_fields();
        let (fg_mod, fg_fix, fg_inv) = config.foreground_alpha_update.reg_fields();
        ppa.blend_fix_alpha().write(|w| {
            match bg_mod {
                super::AlphaMode::NoChange => w.blend0_rx_alpha_mod().no_change(),
                super::AlphaMode::Replace => w.blend0_rx_alpha_mod().replace(),
                super::AlphaMode::Scale => w.blend0_rx_alpha_mod().scale(),
            };
            unsafe { w.blend0_rx_fix_alpha().bits(bg_fix) };
            w.blend0_rx_alpha_inv().bit(bg_inv);
            match fg_mod {
                super::AlphaMode::NoChange => w.blend1_rx_alpha_mod().no_change(),
                super::AlphaMode::Replace => w.blend1_rx_alpha_mod().replace(),
                super::AlphaMode::Scale => w.blend1_rx_alpha_mod().scale(),
            };
            unsafe { w.blend1_rx_fix_alpha().bits(fg_fix) };
            w.blend1_rx_alpha_inv().bit(fg_inv)
        });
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

fn validate_config(
    background: BackgroundFormat,
    foreground: ForegroundFormat,
    config: &Config,
) -> Result<(), Error> {
    let bg_spec = background.spec();
    let fg_spec = foreground.spec();
    if !config.rgb2gray.is_valid() {
        return Err(Error::InvalidConfig);
    }
    if (config.background_byte_swap && !bg_spec.byte_swap_supported)
        || (config.background_rgb_swap && !bg_spec.rgb_swap_supported)
        || (config.foreground_byte_swap && !fg_spec.byte_swap_supported)
        || (config.foreground_rgb_swap && !fg_spec.rgb_swap_supported)
    {
        return Err(Error::InvalidConfig);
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
