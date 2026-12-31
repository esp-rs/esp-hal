mod format;
mod header;

pub use self::format::EncodeFormat;
use self::format::InputLayout;
use super::{
    Subsampling,
    hardware::{
        Codec,
        Descriptor,
        MAX_DIMENSION,
        MAX_LINEAR_SIZE,
        QuantizationSlot,
        TransferError,
        is_dma_buffer,
        output_alignment,
        sampling_bits,
        set_picture_size,
        write_quantization_table,
    },
};
use crate::{
    dma::aligned::PSRAM_CACHE_LINE,
    dma2d::AnyDma2dRxChannel,
    pac::jpeg::int_raw::R as InterruptStatus,
    peripherals::{DMA2D_TX_CH0, JPEG},
    time::Duration,
};

const _: () = core::assert!(header::LEN.is_multiple_of(PSRAM_CACHE_LINE));

/// A JPEG encoder error.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub enum EncodeError {
    /// Invalid dimensions, quality, or input size.
    InvalidInput,
    /// Unsupported buffer memory region, size, or alignment.
    InvalidBuffer,
    /// Incompatible input pixel format and output subsampling.
    UnsupportedFormat,
    /// Insufficient space for the compressed image.
    OutputTooSmall,
    /// The configured completion wait expired.
    Timeout,
    /// JPEG or DMA2D hardware error.
    Hardware,
}

impl core::error::Error for EncodeError {}

impl core::fmt::Display for EncodeError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::InvalidInput => "invalid JPEG input",
            Self::InvalidBuffer => "invalid JPEG buffer",
            Self::UnsupportedFormat => "incompatible input format and subsampling",
            Self::OutputTooSmall => "JPEG output buffer is too small",
            Self::Timeout => "JPEG encoding timed out",
            Self::Hardware => "JPEG hardware error",
        })
    }
}

/// JPEG encoding settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct EncodeConfig {
    /// Image width in pixels, from 1 to 16383.
    pub width: u16,
    /// Image height in pixels, from 1 to 16383.
    pub height: u16,
    /// Compression quality, from 1 to 100.
    pub quality: u8,
    /// Pixel layout of the input image.
    pub input_format: EncodeFormat,
    /// Chroma subsampling of the encoded JPEG.
    pub subsampling: Subsampling,
}

/// A blocking baseline JPEG encoder.
#[derive(Debug)]
#[instability::unstable]
pub struct Encoder<'d> {
    codec: Codec<'d>,
}

impl<'d> Encoder<'d> {
    /// Creates a new JPEG encoder using DMA2D TX0 for macroblock reordering.
    #[instability::unstable]
    pub fn new(
        peripheral: JPEG<'d>,
        tx: DMA2D_TX_CH0<'d>,
        rx: impl Into<AnyDma2dRxChannel<'d>>,
    ) -> Self {
        Self {
            codec: Codec::new(peripheral, tx, rx),
        }
    }

    /// Sets the software timeout for JPEG completion.
    ///
    /// The timeout is disabled by default (`None`).
    /// DMA cleanup can extend past this limit.
    #[instability::unstable]
    pub fn set_timeout(&mut self, timeout: Option<Duration>) {
        self.codec.set_timeout(timeout);
    }

    /// Encodes a tightly packed image and returns the JPEG length in bytes.
    ///
    /// See [supported formats](crate::jpeg#supported-formats) for valid format combinations
    /// and [`EncodeFormat`] for input layout requirements.
    ///
    /// The input must be in SRAM or initialized PSRAM.
    /// RGB565, BGR565, and YCbCr 4:2:2 input must be aligned to 2 bytes.
    ///
    /// The output address and length must be multiples of
    #[doc = cfg_select! {
        esp32p4 => "64 bytes in cached SRAM, 4 bytes in uncached SRAM, or 128 bytes in PSRAM.",
        esp32s31 => "4 bytes in SRAM or 64 bytes in PSRAM.",
    }]
    /// PSRAM configurations that require strictly aligned memory transactions, such as encryption
    /// or ECC, are unsupported.
    /// Output contents are unspecified on error.
    ///
    /// # Errors
    ///
    /// - [`EncodeError::InvalidInput`] when dimensions or quality are invalid, or the input is too
    ///   short.
    /// - [`EncodeError::UnsupportedFormat`] when the input format and subsampling are incompatible.
    /// - [`EncodeError::InvalidBuffer`] when a buffer is inaccessible or unaligned, or the output
    ///   payload capacity exceeds the DMA descriptor limit.
    /// - [`EncodeError::OutputTooSmall`] when the JPEG does not fit.
    /// - [`EncodeError::Timeout`] when the configured completion wait expires.
    /// - [`EncodeError::Hardware`] on a JPEG or DMA2D error.
    #[instability::unstable]
    pub fn encode(
        &mut self,
        input: &[u8],
        output: &mut [u8],
        config: EncodeConfig,
    ) -> Result<usize, EncodeError> {
        let EncodeConfig {
            width,
            height,
            quality,
            input_format,
            subsampling,
        } = config;
        if width.min(height) == 0
            || width.max(height) > MAX_DIMENSION
            || !(1..=100).contains(&quality)
        {
            return Err(EncodeError::InvalidInput);
        }
        let width_usize = usize::from(width);
        let height_usize = usize::from(height);
        let layout = InputLayout::new(input_format, subsampling, width_usize, height_usize)?;
        let input = input.get(..layout.len).ok_or(EncodeError::InvalidInput)?;
        if output.len() <= header::LEN {
            return Err(EncodeError::OutputTooSmall);
        }
        let output_alignment = output_alignment(output).ok_or(EncodeError::InvalidBuffer)?;
        if !is_dma_buffer(input)
            || !(input.as_ptr() as usize).is_multiple_of(layout.alignment)
            || !output.len().is_multiple_of(output_alignment)
            || output.len() - header::LEN > MAX_LINEAR_SIZE
        {
            return Err(EncodeError::InvalidBuffer);
        }

        let (luminance, chrominance) = header::quantization_tables(quality, subsampling);
        let chrominance = chrominance.as_ref();
        let (header, payload) = output.split_first_chunk_mut::<{ header::LEN }>().unwrap();
        // Allow 64 symbols per block, each up to 16 Huffman bits and 16 coefficient bits.
        // Byte stuffing can double the scan size, and EOI adds two bytes.
        const MAX_BLOCK_BYTES: usize = 64 * (16 + 16) / 8 * 2;
        let (mcu_width, mcu_height) = subsampling.mcu_size();
        let (luma_x, luma_y) = subsampling.luma_factors();
        let blocks_per_mcu =
            usize::from(luma_x) * usize::from(luma_y) + 2 * usize::from(subsampling.has_chroma());
        let mcu_count =
            width_usize.div_ceil(mcu_width as usize) * height_usize.div_ceil(mcu_height as usize);
        let max_scan_length = mcu_count
            .saturating_mul(blocks_per_mcu * MAX_BLOCK_BYTES)
            .saturating_add(2);
        let capacity = payload
            .len()
            .min(max_scan_length)
            .next_multiple_of(output_alignment);
        let payload = &mut payload[..capacity];
        header::write(header, width, height, subsampling, &luminance, chrominance);

        // Use the visible dimensions for HA and VA so DMA2D pads partial macroblocks.
        let mut tx = Descriptor::image(
            input.as_ptr() as u32,
            (width, height),
            (layout.dma_block_width, mcu_height),
            layout.packing,
        );
        let mut rx = Descriptor::linear_rx(payload.as_mut_ptr() as u32, capacity);

        let color_space_bits = layout.color_space as u8;
        #[cfg(esp32p4)]
        let (color_space_bits, extd_select) = match layout.color_space {
            format::ColorSpace::Ycbcr444 => (0, Some(false)),
            format::ColorSpace::Ycbcr420 => (0, Some(true)),
            _ => (color_space_bits, None),
        };
        self.codec.prepare_frame(|w| unsafe {
            w.mode().clear_bit();
            w.color_space().bits(color_space_bits);
            w.sample_sel().bits(sampling_bits(subsampling));
            w.pixel_rev().bit(layout.pixel_reverse);
            w.tailer_en().set_bit();
            w.ff_check_en().set_bit();
            w.lqnr_tbl_sel().bits(0);
            w.cqnr_tbl_sel().bits(1);
        });
        #[cfg(esp32p4)]
        JPEG::regs().extd_config().write(|w| {
            w.extd_color_space_en().bit(extd_select.is_some());
            w.extd_color_space().bit(extd_select.unwrap_or(false))
        });
        set_picture_size(width, height);
        write_quantization_table(QuantizationSlot::T0, &luminance);
        if let Some(chrominance) = chrominance {
            write_quantization_table(QuantizationSlot::T1, chrominance);
        }

        self.codec
            .configure_encoder_dma(subsampling, layout.dma_swap_bytes);
        // SAFETY: TX reads the validated input layout, RX is limited to the aligned payload.
        unsafe {
            self.codec
                .transfer(&mut tx, &mut rx, input, payload, encode_error)
        }
        .map_err(|error| match error {
            TransferError::Hardware => EncodeError::Hardware,
            TransferError::OutputFull => EncodeError::OutputTooSmall,
            TransferError::Timeout => EncodeError::Timeout,
        })?;

        let length = rx.received_len();
        if length < 2 || length > capacity {
            return Err(EncodeError::Hardware);
        }
        Ok(header::LEN + length)
    }
}

fn encode_error(status: &InterruptStatus) -> bool {
    #[cfg(esp32s31)]
    if status.encode_timeout().bit() {
        return true;
    }
    status.sr_color_mode_err().bit() || status.en_frame_eof_err().bit()
}
