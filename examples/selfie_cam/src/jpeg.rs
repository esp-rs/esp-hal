//! Encodes RGB565 camera frames and decodes JPEG files in hardware.

use allocator_api2::vec::Vec;
use esp_alloc::DmaCompatibleExternalMemory;
use esp_hal::{
    jpeg::{
        DecodeError as JpegDecodeError,
        DecodeFormat,
        Decoder,
        EncodeConfig,
        EncodeError as JpegEncodeError,
        EncodeFormat,
        Encoder,
        Subsampling,
    },
    time::Duration,
};

use crate::{
    JpegResources,
    picture::{Frame, HEIGHT, WIDTH},
};

const QUALITY: u8 = 90;
const TIMEOUT: Duration = Duration::from_millis(500);

pub enum EncodeError {
    OutOfMemory,
    Jpeg(JpegEncodeError),
}

impl core::fmt::Display for EncodeError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::OutOfMemory => f.write_str("not enough PSRAM to encode the photo"),
            Self::Jpeg(error) => write!(f, "{error}"),
        }
    }
}

pub fn encode(
    resources: &mut JpegResources<'_>,
    pixels: &[u8],
) -> Result<Vec<u8, DmaCompatibleExternalMemory>, EncodeError> {
    let mut encoder = Encoder::new(
        resources.jpeg.reborrow(),
        resources.tx.reborrow(),
        resources.rx.reborrow(),
    );
    encoder.set_timeout(Some(TIMEOUT));
    let config = EncodeConfig {
        width: WIDTH as u16,
        height: HEIGHT as u16,
        quality: QUALITY,
        input_format: EncodeFormat::Rgb565Be,
        subsampling: Subsampling::Yuv420,
    };

    let mut capacity = 512 * 1024;
    loop {
        let mut jpeg = Vec::new_in(DmaCompatibleExternalMemory);
        jpeg.try_reserve_exact(capacity)
            .map_err(|_| EncodeError::OutOfMemory)?;
        jpeg.resize(capacity, 0);
        match encoder.encode(pixels, &mut jpeg, config) {
            Ok(size) => {
                jpeg.truncate(size);
                return Ok(jpeg);
            }
            Err(JpegEncodeError::OutputTooSmall) => capacity *= 2,
            Err(error) => return Err(EncodeError::Jpeg(error)),
        }
    }
}

pub enum DecodeError {
    Jpeg(JpegDecodeError),
    /// Only pictures from this camera fit.
    Size(u16, u16),
}

impl core::fmt::Display for DecodeError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Jpeg(error) => write!(f, "{error}"),
            Self::Size(width, height) => {
                write!(f, "{width}x{height} pixels instead of {WIDTH}x{HEIGHT}")
            }
        }
    }
}

/// Decodes a 1280x720 JPEG into the frame.
pub fn decode(
    resources: &mut JpegResources<'_>,
    jpeg: &[u8],
    frame: &mut Frame,
) -> Result<(), DecodeError> {
    let info = Decoder::output_info(jpeg, DecodeFormat::Rgb565Be).map_err(DecodeError::Jpeg)?;
    if (usize::from(info.width), usize::from(info.height)) != (WIDTH, HEIGHT) {
        return Err(DecodeError::Size(info.width, info.height));
    }

    let mut decoder = Decoder::new(
        resources.jpeg.reborrow(),
        resources.tx.reborrow(),
        resources.rx.reborrow(),
    );
    decoder.set_timeout(Some(TIMEOUT));
    decoder
        .decode(jpeg, frame.bytes_mut(), DecodeFormat::Rgb565Be)
        .map_err(DecodeError::Jpeg)?;
    Ok(())
}
