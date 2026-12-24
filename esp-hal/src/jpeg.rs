//! Hardware baseline JPEG encoding and decoding.
//!
//! ## Supported Formats
//!
//! | Input layout | Output subsampling |
//! | --- | --- |
//! | RGB565 and BGR565 (either byte order), RGB888, BGR888 | 4:4:4, 4:2:2, 4:2:0 |
//! | YCbCr 4:4:4 (YUV, VUY) | 4:4:4, 4:2:2, 4:2:0 |
//! | YCbCr 4:2:2 (YUYV, UYVY) | 4:2:2, 4:2:0 |
//! | Packed YCbCr 4:2:0 | 4:2:0 |
//! | Grayscale | Grayscale |
//!
//! See [`Decoder`] and [`DecodeFormat`] for supported decoder inputs and outputs.

mod decoder;
mod encoder;
mod hardware;
mod tables;

pub use self::{
    decoder::{DecodeError, DecodeFormat, DecodeInfo, Decoder},
    encoder::{EncodeConfig, EncodeError, EncodeFormat, Encoder},
};

/// Chroma subsampling of a JPEG image.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub enum Subsampling {
    /// YCbCr 4:4:4.
    Yuv444,
    /// YCbCr 4:2:2.
    Yuv422,
    /// YCbCr 4:2:0.
    Yuv420,
    /// Grayscale.
    Grayscale,
}

impl Subsampling {
    fn has_chroma(self) -> bool {
        self != Self::Grayscale
    }

    fn luma_sampling_factor(self) -> u8 {
        match self {
            Self::Grayscale | Self::Yuv444 => 0x11,
            Self::Yuv422 => 0x21,
            Self::Yuv420 => 0x22,
        }
    }

    fn luma_factors(self) -> (u8, u8) {
        let factor = self.luma_sampling_factor();
        (factor >> 4, factor & 0x0f)
    }

    fn mcu_size(self) -> (u16, u16) {
        let (x, y) = self.luma_factors();
        (8 * u16::from(x), 8 * u16::from(y))
    }
}
