//! # Pixel Processing Accelerator (PPA)
//!
//! ## Overview
//!
//! The PPA performs image transformations, color conversion, solid fills, and alpha blending.
//!
//! For more information, see
#![doc = concat!(
    "[ESP-IDF documentation](https://docs.espressif.com/projects/esp-idf/en/latest/",
    chip!(),
    "/api-reference/peripherals/ppa.html)"
)]

use crate::{
    dma::aligned::{region_dma_alignment, region_needs_cache_op},
    dma2d::Channels,
    pac::ppa::RegisterBlock,
    peripherals::{DMA2D, PPA},
    soc::{is_slice_in_dram, is_slice_in_psram},
    system::{GenericPeripheralGuard, Peripheral, PeripheralClockControl},
};

pub mod blend;
pub mod fill;
pub mod srm;

const MAX_DIMENSION: usize = 0x3fff;
const BLEND_RX_TRIGGER: u8 = 2;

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

#[derive(Clone, Copy)]
enum AlphaMode {
    NoChange,
    Replace,
    Scale,
}

impl AlphaUpdate {
    fn reg_fields(self) -> (AlphaMode, u8, bool) {
        match self {
            Self::Preserve => (AlphaMode::NoChange, 0, false),
            Self::Replace(value) => (AlphaMode::Replace, value, false),
            Self::Scale(factor) => (AlphaMode::Scale, factor, false),
            Self::Invert => (AlphaMode::NoChange, 0, true),
        }
    }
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

impl Rgb2Gray {
    fn is_valid(self) -> bool {
        self.r as u16 + self.g as u16 + self.b as u16 == 256
    }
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

#[derive(Clone, Copy)]
enum ColorMode {
    Argb8888,
    Rgb888,
    Rgb565,
    Yuv420,
    Yuv422,
    Gray8,
}

#[derive(Clone, Copy)]
enum Yuv422Order {
    Uyvy,
    Vyuy,
    Yuyv,
    Yvyu,
}

/// Hardware pixel format metadata shared by PPA engines.
#[derive(Clone, Copy)]
struct FormatSpec {
    bits_per_pixel: usize,
    dma_pixel_size: u32,
    color_mode: ColorMode,
    yuv422_byte_order: Yuv422Order,
    alignment: (usize, usize),
    byte_swap_supported: bool,
    rgb_swap_supported: bool,
}

impl FormatSpec {
    const ARGB8888: Self = Self {
        bits_per_pixel: 32,
        dma_pixel_size: 5,
        color_mode: ColorMode::Argb8888,
        yuv422_byte_order: Yuv422Order::Uyvy,
        alignment: (1, 1),
        byte_swap_supported: true,
        rgb_swap_supported: true,
    };
    const RGB888: Self = Self {
        bits_per_pixel: 24,
        dma_pixel_size: 4,
        color_mode: ColorMode::Rgb888,
        yuv422_byte_order: Yuv422Order::Uyvy,
        alignment: (1, 1),
        byte_swap_supported: false,
        rgb_swap_supported: true,
    };
    const RGB565: Self = Self {
        bits_per_pixel: 16,
        dma_pixel_size: 3,
        color_mode: ColorMode::Rgb565,
        yuv422_byte_order: Yuv422Order::Uyvy,
        alignment: (1, 1),
        byte_swap_supported: true,
        rgb_swap_supported: true,
    };
    const YUV420: Self = Self {
        bits_per_pixel: 12,
        dma_pixel_size: 2,
        color_mode: ColorMode::Yuv420,
        yuv422_byte_order: Yuv422Order::Uyvy,
        alignment: (2, 2),
        byte_swap_supported: false,
        rgb_swap_supported: false,
    };
    const GRAY8: Self = Self {
        bits_per_pixel: 8,
        dma_pixel_size: 1,
        color_mode: ColorMode::Gray8,
        yuv422_byte_order: Yuv422Order::Uyvy,
        alignment: (1, 1),
        byte_swap_supported: false,
        rgb_swap_supported: false,
    };
    const UYVY422: Self = Self::yuv422(Yuv422Order::Uyvy);
    const VYUY422: Self = Self::yuv422(Yuv422Order::Vyuy);
    const YUYV422: Self = Self::yuv422(Yuv422Order::Yuyv);
    const YVYU422: Self = Self::yuv422(Yuv422Order::Yvyu);

    const fn yuv422(yuv422_byte_order: Yuv422Order) -> Self {
        Self {
            bits_per_pixel: 16,
            dma_pixel_size: 3,
            color_mode: ColorMode::Yuv422,
            yuv422_byte_order,
            alignment: (2, 1),
            byte_swap_supported: false,
            rgb_swap_supported: false,
        }
    }

    const fn blend_bg_cm(self) -> crate::pac::ppa::blend_color_mode::BLEND_BG_COLOR_MODE {
        use crate::pac::ppa::blend_color_mode::BLEND_BG_COLOR_MODE;
        match self.color_mode {
            ColorMode::Argb8888 => BLEND_BG_COLOR_MODE::Argb8888,
            ColorMode::Rgb888 => BLEND_BG_COLOR_MODE::Rgb888,
            ColorMode::Rgb565 => BLEND_BG_COLOR_MODE::Rgb565,
            ColorMode::Yuv420 => BLEND_BG_COLOR_MODE::Yuv420,
            ColorMode::Yuv422 => BLEND_BG_COLOR_MODE::Yuv422,
            ColorMode::Gray8 => BLEND_BG_COLOR_MODE::Gray8,
        }
    }

    const fn blend_tx_cm(self) -> crate::pac::ppa::blend_color_mode::BLEND_TX_COLOR_MODE {
        use crate::pac::ppa::blend_color_mode::BLEND_TX_COLOR_MODE;
        match self.color_mode {
            ColorMode::Argb8888 => BLEND_TX_COLOR_MODE::Argb8888,
            ColorMode::Rgb888 => BLEND_TX_COLOR_MODE::Rgb888,
            ColorMode::Rgb565 => BLEND_TX_COLOR_MODE::Rgb565,
            ColorMode::Yuv420 => BLEND_TX_COLOR_MODE::Yuv420,
            ColorMode::Yuv422 => BLEND_TX_COLOR_MODE::Yuv422,
            ColorMode::Gray8 => BLEND_TX_COLOR_MODE::Gray8,
        }
    }

    const fn srm_cm(self) -> crate::pac::ppa::srm_color_mode::SRM_COLOR_MODE {
        use crate::pac::ppa::srm_color_mode::SRM_COLOR_MODE;
        match self.color_mode {
            ColorMode::Argb8888 => SRM_COLOR_MODE::Argb8888,
            ColorMode::Rgb888 => SRM_COLOR_MODE::Rgb888,
            ColorMode::Rgb565 => SRM_COLOR_MODE::Rgb565,
            ColorMode::Yuv420 => SRM_COLOR_MODE::Yuv420,
            ColorMode::Yuv422 => SRM_COLOR_MODE::Yuv422,
            ColorMode::Gray8 => SRM_COLOR_MODE::Gray8,
        }
    }

    const fn blend_yuv422_byte_order(self) -> crate::pac::ppa::blend_color_mode::YUV422BYTE_ORDER {
        use crate::pac::ppa::blend_color_mode::YUV422BYTE_ORDER;
        match self.yuv422_byte_order {
            Yuv422Order::Uyvy => YUV422BYTE_ORDER::Uyvy,
            Yuv422Order::Vyuy => YUV422BYTE_ORDER::Vyuy,
            Yuv422Order::Yuyv => YUV422BYTE_ORDER::Yuyv,
            Yuv422Order::Yvyu => YUV422BYTE_ORDER::Yvyu,
        }
    }

    const fn srm_yuv422_byte_order(self) -> crate::pac::ppa::srm_color_mode::YUV422BYTE_ORDER {
        use crate::pac::ppa::srm_color_mode::YUV422BYTE_ORDER;
        match self.yuv422_byte_order {
            Yuv422Order::Uyvy => YUV422BYTE_ORDER::Uyvy,
            Yuv422Order::Vyuy => YUV422BYTE_ORDER::Vyuy,
            Yuv422Order::Yuyv => YUV422BYTE_ORDER::Yuyv,
            Yuv422Order::Yvyu => YUV422BYTE_ORDER::Yvyu,
        }
    }

    fn buffer_len(self, size: Size) -> Option<usize> {
        let (align_x, align_y) = self.alignment;
        if !size.width.is_multiple_of(align_x) || !size.height.is_multiple_of(align_y) {
            return None;
        }
        let bits = u64::try_from(size.width)
            .ok()?
            .checked_mul(u64::try_from(size.height).ok()?)?
            .checked_mul(u64::try_from(self.bits_per_pixel).ok()?)?;
        if !bits.is_multiple_of(8) {
            return None;
        }
        usize::try_from(bits / 8).ok()
    }
}

#[derive(Clone, Copy)]
enum BlendMode {
    Fill,
    Blend,
}

#[derive(Clone, Copy)]
enum DescriptorMode {
    Block,
    Port,
}

fn configure_dma_channels<const TX: usize>(channels: &mut Channels<'_, TX>, mode: DescriptorMode) {
    let dma = DMA2D::regs();
    let (tx_channels, rx_channel) = channels.indices();
    let dscr_port = matches!(mode, DescriptorMode::Port);
    for tx_channel in tx_channels {
        dma.out_conf0_ch(tx_channel).modify(|_, w| {
            w.out_dscr_port_en_ch().bit(dscr_port);
            w.out_page_bound_en_ch().set_bit();
            w.out_mem_burst_length_ch().bytes128();
            w.out_macro_block_size_ch().none();
            w.outdscr_burst_en_ch().set_bit()
        });
    }
    dma.in_conf0_ch(rx_channel).modify(|_, w| {
        w.in_dscr_port_en_ch().bit(dscr_port);
        w.in_page_bound_en_ch().set_bit();
        w.in_mem_burst_length_ch().bytes128();
        w.in_macro_block_size_ch().none();
        w.indscr_burst_en_ch().set_bit()
    });
}

fn wait_blend_transfer<const TX: usize>(
    ppa: &PpaPeripheral<'_>,
    channels: &Channels<'_, TX>,
) -> Result<(), Error> {
    let dma = DMA2D::regs();
    let (tx_channels, rx_channel) = channels.indices();
    let ppa = ppa.regs();
    loop {
        let rx_status = dma.in_int_raw_ch(rx_channel).read();
        let blend_status = ppa.blend_st().read().bits();
        let tx_error = tx_channels.into_iter().find_map(|tx_channel| {
            let status = dma.out_int_raw_ch(tx_channel).read();
            status
                .out_dscr_err_ch_int_raw()
                .bit()
                .then_some((tx_channel, status.bits()))
        });
        if rx_status.in_dscr_err_ch_int_raw().bit()
            || rx_status.in_err_eof_ch_int_raw().bit()
            || rx_status.in_dscr_empty_ch_int_raw().bit()
            || tx_error.is_some()
            || blend_status != 0
        {
            if let Some((tx_channel, tx_bits)) = tx_error {
                debug!(
                    "PPA blend engine failed: DMA RX={:#x}, DMA TX{}={:#x}, PPA={:#x}",
                    rx_status.bits(),
                    tx_channel,
                    tx_bits,
                    blend_status,
                );
            } else {
                debug!(
                    "PPA blend engine failed: DMA RX={:#x}, PPA={:#x}",
                    rx_status.bits(),
                    blend_status,
                );
            }
            return Err(Error::Hardware);
        }
        if rx_status.in_suc_eof_ch_int_raw().bit() {
            return Ok(());
        }
        core::hint::spin_loop();
    }
}

fn fits_in_image(image: Size, block: Size, offset: Offset) -> bool {
    offset.x <= image.width
        && offset.y <= image.height
        && block.width <= image.width - offset.x
        && block.height <= image.height - offset.y
}

fn validate_region(
    image: Size,
    block: Size,
    offset: Offset,
    data_len: usize,
    spec: FormatSpec,
) -> Result<(), Error> {
    let (align_x, align_y) = spec.alignment;
    if !image.is_valid(MAX_DIMENSION)
        || !block.is_valid(MAX_DIMENSION)
        || !fits_in_image(image, block, offset)
    {
        return Err(Error::InvalidSize);
    }
    let required = spec.buffer_len(image).ok_or(Error::InvalidSize)?;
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

    fn set_rgb2gray(&mut self, weights: Rgb2Gray) {
        self.regs().rgb2gray().write(|w| unsafe {
            w.r().bits(weights.r);
            w.g().bits(weights.g);
            w.b().bits(weights.b)
        });
    }

    fn reset_blend_engine(&mut self) {
        let ppa = self.regs();
        ppa.blend_trans_mode()
            .modify(|_, w| w.blend_rst().set_bit());
        ppa.blend_trans_mode()
            .modify(|_, w| w.blend_rst().clear_bit());
    }

    fn start_blend_engine(&mut self, size: Size, mode: BlendMode) {
        let ppa = self.regs();
        ppa.blend_tx_size().write(|w| unsafe {
            w.blend_hb().bits(size.width as u16);
            w.blend_vb().bits(size.height as u16)
        });
        ppa.blend_trans_mode().write(|w| {
            w.blend_bypass().clear_bit();
            w.blend_fix_pixel_fill_en()
                .bit(matches!(mode, BlendMode::Fill));
            w.blend_en().set_bit()
        });
        // Hardware latches the transfer mode only when update is written in a separate register
        // write.
        ppa.blend_trans_mode().modify(|_, w| w.update().set_bit());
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
