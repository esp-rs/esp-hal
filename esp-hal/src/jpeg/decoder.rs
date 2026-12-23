mod format;
mod parser;
mod registers;

pub use self::format::DecodeFormat;
use self::{format::OutputLayout, parser::Header};
use super::{
    Subsampling,
    hardware::{
        Codec,
        Descriptor,
        MAX_LINEAR_SIZE,
        TransferError,
        is_dma_buffer,
        output_alignment,
    },
};
use crate::{
    dma2d::AnyDma2dTxChannel,
    peripherals::{DMA2D_RX_CH0, JPEG},
    time::Duration,
};

const DC_TABLE_CAPACITY: usize = 16;
const AC_TABLE_CAPACITY: usize = 256;

/// A JPEG decoder error.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub enum DecodeError {
    /// Invalid JPEG header, empty scan, or missing end-of-image marker.
    InvalidJpeg,
    /// Unsupported JPEG frame, scan, or table format.
    UnsupportedJpeg,
    /// The requested pixel format is incompatible with the JPEG sampling.
    UnsupportedFormat,
    /// Unsupported memory region, alignment, or input length.
    InvalidBuffer,
    /// Insufficient space for the padded output image.
    OutputTooSmall,
    /// The configured completion wait expired.
    Timeout,
    /// JPEG or DMA2D hardware error, including an invalid scan.
    Hardware,
}

impl core::error::Error for DecodeError {}

impl core::fmt::Display for DecodeError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::InvalidJpeg => "invalid JPEG image",
            Self::UnsupportedJpeg => "unsupported JPEG image",
            Self::UnsupportedFormat => "incompatible JPEG sampling and output format",
            Self::InvalidBuffer => "invalid JPEG buffer",
            Self::OutputTooSmall => "JPEG output buffer is too small",
            Self::Timeout => "JPEG decoding timed out",
            Self::Hardware => "JPEG hardware error",
        })
    }
}

/// Visible and padded dimensions of a decoded image.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub struct DecodeInfo {
    /// Visible width in pixels.
    pub width: u16,
    /// Visible height in pixels.
    pub height: u16,
    /// Output row width in pixels, including any padding to a full MCU.
    pub output_width: u16,
    /// Output height in pixels, including any padding to a full MCU.
    pub output_height: u16,
    /// Chroma subsampling of the input JPEG.
    pub subsampling: Subsampling,
    /// Number of bytes in the padded image.
    pub output_len: usize,
}

/// A blocking baseline JPEG decoder.
///
/// The decoder accepts 8-bit grayscale and YCbCr images with one scan.
/// A color image must use 4:4:4, 4:2:2, or 4:2:0 sampling.
#[derive(Debug)]
#[instability::unstable]
pub struct Decoder<'d> {
    codec: Codec<'d>,
}

impl<'d> Decoder<'d> {
    /// Creates a new JPEG decoder using DMA2D RX0 for macroblock reordering.
    #[instability::unstable]
    pub fn new(
        peripheral: JPEG<'d>,
        tx: impl Into<AnyDma2dTxChannel<'d>>,
        rx: DMA2D_RX_CH0<'d>,
    ) -> Self {
        Self {
            codec: Codec::new(peripheral, tx, rx),
        }
    }

    /// Sets the software timeout for JPEG completion.
    ///
    /// The timeout is disabled by default (`None`). DMA cleanup can extend past this limit.
    #[instability::unstable]
    pub fn set_timeout(&mut self, timeout: Option<Duration>) {
        self.codec.set_timeout(timeout);
    }

    /// Calculates the output layout from the JPEG header and requested pixel format.
    ///
    /// The buffer passed to [`Self::decode`] must hold [`DecodeInfo::output_len`] rounded up to
    /// the output alignment.
    ///
    /// # Errors
    ///
    /// - [`DecodeError::InvalidJpeg`] when the JPEG header is invalid or incomplete.
    /// - [`DecodeError::UnsupportedJpeg`] when the JPEG frame, scan, or tables are unsupported.
    /// - [`DecodeError::UnsupportedFormat`] when the output format is incompatible with the image.
    #[instability::unstable]
    pub fn output_info(input: &[u8], format: DecodeFormat) -> Result<DecodeInfo, DecodeError> {
        let header = Header::parse(input)?;
        Ok(OutputLayout::new(&header.frame, format)?.info)
    }

    /// Decodes a JPEG image into the requested pixel format and returns its dimensions.
    ///
    /// Both buffers must be in SRAM or initialized PSRAM. The output starts at an address
    /// aligned to
    #[doc = cfg_select! {
        esp32p4 => "64 bytes in cached SRAM, 4 bytes in uncached SRAM, or 128 bytes in PSRAM.",
        esp32s31 => "4 bytes in SRAM or 64 bytes in PSRAM.",
    }]
    /// The buffer must have space for the padded image size rounded up to that alignment.
    /// PSRAM configurations that require strictly aligned memory transactions are unsupported.
    /// Output contents are unspecified on error.
    ///
    /// # Errors
    ///
    /// - [`DecodeError::InvalidJpeg`] when the header is invalid, the scan is empty, or the
    ///   end-of-image marker is missing.
    /// - [`DecodeError::UnsupportedJpeg`] when the JPEG frame, scan, or tables are unsupported.
    /// - [`DecodeError::UnsupportedFormat`] when the output format is incompatible with the image.
    /// - [`DecodeError::InvalidBuffer`] when a buffer is inaccessible or unaligned, or the scan
    ///   exceeds the DMA descriptor size limit.
    /// - [`DecodeError::OutputTooSmall`] when the padded image does not fit.
    /// - [`DecodeError::Timeout`] when the configured completion wait expires.
    /// - [`DecodeError::Hardware`] on a JPEG or DMA2D error.
    #[instability::unstable]
    pub fn decode(
        &mut self,
        input: &[u8],
        output: &mut [u8],
        format: DecodeFormat,
    ) -> Result<DecodeInfo, DecodeError> {
        let header = Header::parse(input)?;
        let layout = OutputLayout::new(&header.frame, format)?;
        let info = layout.info;
        let scan = header.scan()?;
        if output.len() < info.output_len {
            return Err(DecodeError::OutputTooSmall);
        }
        let alignment = output_alignment(output).ok_or(DecodeError::InvalidBuffer)?;
        if !is_dma_buffer(scan) || scan.len() > MAX_LINEAR_SIZE {
            return Err(DecodeError::InvalidBuffer);
        }
        let output = output
            .get_mut(..info.output_len.next_multiple_of(alignment))
            .ok_or(DecodeError::OutputTooSmall)?;

        let mut tx = Descriptor::linear_tx(scan.as_ptr() as u32, scan.len());
        let mut rx = Descriptor::image(
            output.as_mut_ptr() as u32,
            (info.output_width, info.output_height),
            (layout.block_width, info.subsampling.mcu_size().1),
            layout.packing,
        );
        registers::configure_jpeg(&mut self.codec, &header, &info);
        self.codec.configure_decoder_dma(info.subsampling);
        registers::configure_output(layout.conversion);

        // SAFETY: TX reads the scan slice, RX writes the validated padded image, and the
        // output slice covers whole cache lines.
        let result = unsafe {
            self.codec
                .transfer(&mut tx, &mut rx, scan, output, registers::decode_error)
        };
        registers::reset_output();
        result.map_err(|error| match error {
            TransferError::Hardware | TransferError::OutputFull => DecodeError::Hardware,
            TransferError::Timeout => DecodeError::Timeout,
        })?;
        Ok(info)
    }
}
