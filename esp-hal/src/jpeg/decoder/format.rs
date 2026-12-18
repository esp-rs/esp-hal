use super::{DecodeError, DecodeInfo, parser::Frame};
use crate::jpeg::{
    Subsampling,
    hardware::{MAX_DIMENSION, PixelPacking},
};

/// Pixel layout of the decoded image.
///
/// Color JPEGs can be decoded to an RGB format, [`Self::Vuy444`], or [`Self::Yuv420Packed`].
/// [`Self::Uyvy422`] requires a 4:2:2 JPEG. Grayscale JPEGs require [`Self::Gray8`].
/// RGB output uses a full-range YCbCr conversion.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub enum DecodeFormat {
    /// 8-bit grayscale.
    Gray8,
    /// Little-endian RGB565.
    Rgb565Le,
    /// Big-endian RGB565.
    Rgb565Be,
    /// `R, G, B` bytes per pixel.
    Rgb888,
    /// `B, G, R` bytes per pixel.
    Bgr888,
    /// `Cr, Cb, Y` bytes per pixel.
    Vuy444,
    /// `Cb, Y0, Cr, Y1` bytes per pair of pixels.
    Uyvy422,
    /// Packed YCbCr 4:2:0.
    ///
    /// Each 2x2 block stores `Cb, Y00, Y01` in the first row and `Cr, Y10, Y11` in the second.
    Yuv420Packed,
}

pub(super) struct OutputLayout {
    pub(super) info: DecodeInfo,
    pub(super) block_width: u32,
    pub(super) packing: PixelPacking,
    pub(super) conversion: Conversion,
}

impl OutputLayout {
    pub(super) fn new(frame: &Frame<'_>, format: DecodeFormat) -> Result<Self, DecodeError> {
        use DecodeFormat::*;
        use PixelPacking::*;
        use Subsampling::*;
        let subsampling = frame.subsampling;
        let rgb565 = Conversion::Rgb565 {
            big_endian: format == Rgb565Be,
        };
        let rgb888 = Conversion::Rgb888 {
            rgb_order: format == Rgb888,
        };
        // RX DMA block widths are in pixels.
        // See <https://github.com/espressif/esp-idf/blob/0e6b480f858c69862ffb6001d96e9eef74599a6e/components/esp_driver_jpeg/jpeg_param.c#L42-L47>.
        let (block_width, packing, conversion) = match (subsampling, format) {
            (Grayscale, Gray8) => (96, Bits8, Conversion::Direct),
            (Grayscale, _) | (_, Gray8) => return Err(DecodeError::UnsupportedFormat),
            (Yuv444, Rgb565Le | Rgb565Be) => (32, Bits16, rgb565),
            (Yuv422, Rgb565Le | Rgb565Be) => (64, Bits16, rgb565),
            (Yuv420, Rgb565Le | Rgb565Be) => (48, Bits16, rgb565),
            (Yuv444, Rgb888 | Bgr888) => (40, Bits24, rgb888),
            (_, Rgb888 | Bgr888) => (32, Bits24, rgb888),
            (Yuv444, Vuy444) => (40, Bits24, Conversion::Direct),
            (_, Vuy444) => (32, Bits24, Conversion::ToVuy444),
            (Yuv422, Uyvy422) => (64, Bits16, Conversion::Direct),
            (_, Uyvy422) => return Err(DecodeError::UnsupportedFormat),
            (Yuv420, Yuv420Packed) => (48, Bits12, Conversion::Direct),
            (_, Yuv420Packed) => (32, Bits12, Conversion::ToYuv420),
        };

        let (mcu_width, mcu_height) = subsampling.mcu_size();
        let output_width = frame
            .width
            .checked_next_multiple_of(mcu_width)
            .filter(|&width| width <= MAX_DIMENSION)
            .ok_or(DecodeError::UnsupportedJpeg)?;
        let output_height = frame
            .height
            .checked_next_multiple_of(mcu_height)
            .filter(|&height| height <= MAX_DIMENSION)
            .ok_or(DecodeError::UnsupportedJpeg)?;
        let pixels = usize::from(output_width) * usize::from(output_height);
        Ok(Self {
            info: DecodeInfo {
                width: frame.width,
                height: frame.height,
                output_width,
                output_height,
                subsampling,
                output_len: packing.byte_len(pixels),
            },
            // RX does not finish if a DMA block is wider than the padded image.
            block_width: block_width.min(u32::from(output_width)),
            packing,
            conversion,
        })
    }
}

pub(super) enum Conversion {
    Direct,
    ToVuy444,
    ToYuv420,
    Rgb565 { big_endian: bool },
    Rgb888 { rgb_order: bool },
}
