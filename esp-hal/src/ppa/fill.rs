#![cfg_attr(docsrs, procmacros::doc_replace(
    "output_alignment" => {
        cfg(soc_internal_memory_cached) => "Destination addresses and buffer lengths must be multiples of 64 bytes in internal RAM and 128 bytes in PSRAM.",
        _ => "PSRAM destination addresses and buffer lengths must be multiples of 64 bytes."
    }
))]
//! # Solid Color Fill
//!
//! ## Overview
//!
//! The pixel processing accelerator (PPA) fill engine writes a constant pixel value into a
//! rectangular region of a destination image using the PPA blending unit and a single 2D-DMA
//! receive channel.
//!
//! ## Configuration
//!
//! [`Color`] selects the pixel format and constant color value. [`Output`] describes the
//! destination image buffer and target rectangle.
//!
//! Destination buffers must meet the following requirements:
//!
//! - The buffer must contain at least `color.buffer_len(output.size)` bytes.
//! - The buffer must be entirely within internal RAM or initialized PSRAM.
//! - __output_alignment__
//!
//! PSRAM encryption and ECC configurations requiring strictly aligned memory transactions are
//! not supported.
//!
//! ## Examples
//!
//! ### Filling a rectangle in an RGB565 image
//!
//! ```rust, no_run
//! # {before_snippet}
//! use esp_hal::ppa::{
//!     Offset,
//!     Size,
//!     fill::{Color, Fill, Output},
//! };
//!
//! let mut destination = [0u8; 32 * 32 * 2];
//! let mut fill = Fill::new(peripherals.PPA, peripherals.DMA2D_RX_CH0);
//! fill.run(
//!     Output {
//!         data: &mut destination,
//!         size: Size {
//!             width: 32,
//!             height: 32,
//!         },
//!         offset: Offset { x: 4, y: 4 },
//!         fill_size: Size {
//!             width: 16,
//!             height: 16,
//!         },
//!     },
//!     Color::Rgb565(0xf800),
//! )?;
//! # {after_snippet}
//! ```

use core::marker::PhantomData;

use super::{
    Descriptor,
    Error,
    Offset,
    PpaPeripheral,
    Size,
    buffer_len,
    validate_output_memory,
    validate_region,
};
use crate::{
    Blocking,
    DriverMode,
    dma2d::{
        AnyDma2dRxChannel,
        BURST_128_BYTES,
        Channels,
        MACRO_BLOCK_NONE,
        invalidate,
        writeback,
    },
    peripherals::{DMA2D, PPA},
};

const BLEND_RX_TRIGGER: u8 = 2;

/// Pixel format and constant color value for a PPA fill operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub enum Color {
    /// ARGB8888, stored as B, G, R, A bytes.
    Argb8888 {
        /// Alpha channel.
        a: u8,
        /// Red channel.
        r: u8,
        /// Green channel.
        g: u8,
        /// Blue channel.
        b: u8,
    },
    /// RGB888, stored as B, G, R bytes.
    Rgb888 {
        /// Red channel.
        r: u8,
        /// Green channel.
        g: u8,
        /// Blue channel.
        b: u8,
    },
    /// RGB565 in native byte order (`0bRRRRR_GGGGGG_BBBBB`).
    Rgb565(u16),
    /// Packed UYVY 4:2:2 (stored as U, Y, V, Y per pixel pair).
    ///
    /// Image width, horizontal offset, and fill width must all be even.
    Uyvy422 {
        /// Luminance channel.
        y: u8,
        /// Cb chrominance channel.
        u: u8,
        /// Cr chrominance channel.
        v: u8,
    },
    /// 8-bit grayscale.
    Gray8(u8),
}

impl Color {
    /// Returns the number of bits per pixel.
    #[instability::unstable]
    pub fn bits_per_pixel(self) -> usize {
        match self {
            Self::Gray8(_) => 8,
            Self::Rgb565(_) | Self::Uyvy422 { .. } => 16,
            Self::Rgb888 { .. } => 24,
            Self::Argb8888 { .. } => 32,
        }
    }

    /// Returns the minimum buffer length in bytes for an image of `size`, or `None` if the
    /// dimensions do not satisfy the format's alignment requirements or the length overflows.
    #[instability::unstable]
    pub fn buffer_len(self, size: Size) -> Option<usize> {
        buffer_len(size, self.bits_per_pixel(), self.alignment())
    }

    fn alignment(self) -> (usize, usize) {
        match self {
            Self::Uyvy422 { .. } => (2, 1),
            Self::Argb8888 { .. } | Self::Rgb888 { .. } | Self::Rgb565(_) | Self::Gray8(_) => {
                (1, 1)
            }
        }
    }

    fn dma_pixel_size(self) -> u32 {
        match self {
            Self::Gray8(_) => 1,
            Self::Rgb565(_) | Self::Uyvy422 { .. } => 3,
            Self::Rgb888 { .. } => 4,
            Self::Argb8888 { .. } => 5,
        }
    }

    fn color_mode(self) -> u8 {
        match self {
            Self::Argb8888 { .. } => 0,
            Self::Rgb888 { .. } => 1,
            Self::Rgb565(_) => 2,
            Self::Uyvy422 { .. } => 9,
            Self::Gray8(_) => 12,
        }
    }

    fn fixed_pixel(self) -> u32 {
        match self {
            Self::Argb8888 { a, r, g, b } => {
                ((a as u32) << 24) | ((r as u32) << 16) | ((g as u32) << 8) | (b as u32)
            }
            Self::Rgb888 { r, g, b } => ((r as u32) << 16) | ((g as u32) << 8) | (b as u32),
            Self::Rgb565(v) => {
                // Hardware reads `blend_tx_fix_pixel` as 8-bit R, G, and B channels and truncates
                // to RGB565 when `blend_tx_cm` is RGB565.
                let r = (((v >> 11) & 0x1f) as u32) << 3;
                let g = (((v >> 5) & 0x3f) as u32) << 2;
                let b = ((v & 0x1f) as u32) << 3;
                (r << 16) | (g << 8) | b
            }
            Self::Uyvy422 { y, u, v } => {
                ((y as u32) << 24) | ((v as u32) << 16) | ((y as u32) << 8) | (u as u32)
            }
            Self::Gray8(v) => v as u32,
        }
    }
}

/// Destination image and target rectangle for a fill operation.
///
/// [`Self::fill_size`] must fit within [`Self::size`] at [`Self::offset`].
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct Output<'a> {
    /// Destination pixels. See the [buffer requirements][self].
    pub data: &'a mut [u8],
    /// Full destination image dimensions.
    pub size: Size,
    /// Position of the filled rectangle within the destination, in pixels.
    pub offset: Offset,
    /// Dimensions of the filled rectangle, in pixels.
    pub fill_size: Size,
}

/// PPA solid color fill driver.
///
/// The driver owns the PPA and one DMA2D receive channel.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct Fill<'d, Dm: DriverMode> {
    ppa: PpaPeripheral<'d>,
    channels: Channels<'d, 0>,
    _mode: PhantomData<Dm>,
}

impl<'d> Fill<'d, Blocking> {
    /// Creates a new blocking fill driver with a DMA2D receive channel.
    #[instability::unstable]
    pub fn new(ppa: PPA<'d>, rx: impl Into<AnyDma2dRxChannel<'d>>) -> Self {
        let channels = Channels::new([], rx);
        Self {
            ppa: PpaPeripheral::new(ppa),
            channels,
            _mode: PhantomData,
        }
    }
}

impl<Dm: DriverMode> Fill<'_, Dm> {
    /// Fills a rectangular region of `output` with a constant `color`.
    ///
    /// On success, pixels outside the target rectangle are unchanged.
    ///
    /// # Errors
    ///
    /// - [`Error::InvalidSize`] when the image size, offset, fill size, or buffer length is
    ///   invalid.
    /// - [`Error::UnalignedBuffer`] when the destination address or length is unaligned.
    /// - [`Error::UnsupportedMemoryRegion`] when the buffer is outside internal RAM or initialized
    ///   PSRAM.
    /// - [`Error::Hardware`] on a peripheral error.
    ///
    /// The destination contents are unspecified after a hardware error.
    #[instability::unstable]
    pub fn run(&mut self, output: Output<'_>, color: Color) -> Result<(), Error> {
        validate_region(
            output.size,
            output.fill_size,
            output.offset,
            output.data.len(),
            color.bits_per_pixel(),
            color.alignment(),
        )?;
        validate_output_memory(output.data)?;

        let mut rx_desc = Descriptor::new(
            output.data.as_mut_ptr(),
            output.size,
            output.fill_size,
            output.offset,
            color.dma_pixel_size(),
        );
        self.reset_for_transfer();

        let dma = DMA2D::regs();
        let ([], rx_channel) = self.channels.indices();
        self.channels.connect([], BLEND_RX_TRIGGER);
        dma.in_conf0_ch(rx_channel).modify(|_, w| unsafe {
            w.in_dscr_port_en_ch().clear_bit();
            w.in_page_bound_en_ch().set_bit();
            w.in_mem_burst_length_ch().bits(BURST_128_BYTES);
            w.in_macro_block_size_ch().bits(MACRO_BLOCK_NONE);
            w.indscr_burst_en_ch().set_bit()
        });

        let ppa = self.ppa.regs();
        ppa.blend_color_mode()
            .write(|w| unsafe { w.blend_tx_cm().bits(color.color_mode()) });
        ppa.blend_fix_pixel()
            .write(|w| unsafe { w.blend_tx_fix_pixel().bits(color.fixed_pixel()) });
        ppa.blend_tx_size().write(|w| unsafe {
            w.blend_hb().bits(output.fill_size.width as u16);
            w.blend_vb().bits(output.fill_size.height as u16)
        });

        writeback(output.data);
        writeback(core::slice::from_ref(&rx_desc));
        // SAFETY: The descriptor and buffer stay live through channel cleanup.
        unsafe { self.channels.start([], (&raw mut rx_desc) as u32) };
        ppa.blend_trans_mode().write(|w| {
            w.blend_bypass().clear_bit();
            w.blend_fix_pixel_fill_en().set_bit();
            w.blend_en().set_bit()
        });
        // Hardware latches the transfer mode only when update is written in a separate register
        // write.
        ppa.blend_trans_mode().modify(|_, w| w.update().set_bit());

        let result = self.wait_for_completion();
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
        let ppa = self.ppa.regs();
        ppa.blend_trans_mode()
            .modify(|_, w| w.blend_rst().set_bit());
        ppa.blend_trans_mode()
            .modify(|_, w| w.blend_rst().clear_bit());
    }

    fn wait_for_completion(&self) -> Result<(), Error> {
        let dma = DMA2D::regs();
        let ([], rx_channel) = self.channels.indices();
        let ppa = self.ppa.regs();
        loop {
            let rx_status = dma.in_int_raw_ch(rx_channel).read();
            let blend_status = ppa.blend_st().read().bits();
            if rx_status.in_dscr_err_ch_int_raw().bit()
                || rx_status.in_err_eof_ch_int_raw().bit()
                || rx_status.in_dscr_empty_ch_int_raw().bit()
                || blend_status != 0
            {
                debug!(
                    "PPA fill failed: DMA RX={:#x}, PPA={:#x}",
                    rx_status.bits(),
                    blend_status,
                );
                return Err(Error::Hardware);
            }
            if rx_status.in_suc_eof_ch_int_raw().bit() {
                return Ok(());
            }
            core::hint::spin_loop();
        }
    }
}
