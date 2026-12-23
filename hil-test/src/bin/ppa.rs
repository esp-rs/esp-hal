//! PPA tests. No external wiring is required.

//% CHIP_FILTER: pixel_accelerator_driver_supported
//% FEATURES: unstable psram esp-rtos

#![no_std]
#![no_main]

use allocator_api2::boxed::Box;
use esp_alloc::ExternalMemory;
use esp_hal::{
    Blocking,
    dma::aligned::DmaAlignedMut,
    peripherals::{DMA2D, DMA2D_RX_CH0, DMA2D_RX_CH2, DMA2D_TX_CH0, DMA2D_TX_CH1, PPA, TIMG0},
    ppa::{
        AlphaUpdate,
        ColorRange,
        ColorStandard,
        Error,
        Offset,
        Rgb2Gray,
        Size,
        blend::{
            Argb,
            Background,
            BackgroundFormat,
            Blend,
            ColorKey,
            ColorKeyMatchOutput,
            ColorKeyRange,
            Config as BlendConfig,
            Foreground,
            ForegroundFormat,
            Output as BlendOutput,
            OutputFormat as BlendOutputFormat,
            Rgb,
        },
        fill::{Color as FillColor, Fill, Output as FillOutput},
        srm::{Config, Input, Output, PixelFormat, Rotation, Srm},
    },
    timer::timg::TimerGroup,
};
use esp_rtos::thread::{Stack, ThreadSpawner};
use hil_test as _;
use static_cell::ConstStaticCell;

const SOURCE_SIZE: Size = Size {
    width: 64,
    height: 48,
};
const DESTINATION_SIZE: usize = 80;
const SOURCE_BYTES: usize = SOURCE_SIZE.width * SOURCE_SIZE.height * 2;
const DESTINATION_BYTES: usize = DESTINATION_SIZE * DESTINATION_SIZE * 2;
const OFFSET: Offset = Offset { x: 8, y: 8 };
const ROTATIONS: [Rotation; 4] = [
    Rotation::Degrees0,
    Rotation::Degrees90,
    Rotation::Degrees180,
    Rotation::Degrees270,
];

const SRAM_ALIGNMENT: usize = if cfg!(soc_internal_memory_cached) {
    64
} else {
    1
};
const PSRAM_ALIGNMENT: usize = if cfg!(soc_internal_memory_cached) {
    128
} else {
    64
};

#[repr(C, align(128))]
struct Buffer<const N: usize>([u8; N]);

struct Context {
    ppa: PPA<'static>,
    tx0: DMA2D_TX_CH0<'static>,
    rx0: DMA2D_RX_CH0<'static>,
    tx1: DMA2D_TX_CH1<'static>,
    rx2: DMA2D_RX_CH2<'static>,
    timg0: TIMG0<'static>,
    source: &'static mut [u8; SOURCE_BYTES],
    destination: &'static mut [u8; DESTINATION_BYTES],
}

fn rgb565(x: usize, y: usize) -> u16 {
    (((x & 31) << 11) | ((y & 63) << 5) | ((x + (x >> 5) + y) & 31)) as u16
}

fn uyvy422(x: usize, y: usize) -> ([u8; 4], u16) {
    const COLORS: [([u8; 4], [u16; 2]); 8] = [
        ([128, 16, 128, 235], [0x0000, 0xffff]),
        ([128, 235, 128, 235], [0xffff, 0xffff]),
        ([90, 82, 240, 82], [0xf800, 0xf800]),
        ([54, 145, 34, 145], [0x07e0, 0x07e0]),
        ([240, 41, 110, 41], [0x001f, 0x001f]),
        ([166, 170, 16, 170], [0x07ff, 0x07ff]),
        ([202, 106, 222, 106], [0xf81f, 0xf81f]),
        ([16, 210, 146, 210], [0xffe0, 0xffe0]),
    ];
    let (pair, pixels) = COLORS[(x / 8 + y / 8) % COLORS.len()];
    (pair, pixels[x % 2])
}

fn fill_source(source: &mut [u8], size: Size, format: PixelFormat) {
    for y in 0..size.height {
        for x in 0..size.width {
            let index = (y * size.width + x) * 2;
            match format {
                PixelFormat::Rgb565 => {
                    source[index..index + 2].copy_from_slice(&rgb565(x, y).to_le_bytes());
                }
                PixelFormat::Uyvy422 => {
                    let (pair, _) = uyvy422(x, y);
                    let offset = (x % 2) * 2;
                    source[index..index + 2].copy_from_slice(&pair[offset..offset + 2]);
                }
                _ => unreachable!(),
            }
        }
    }
}

fn check_unscaled(
    srm: &mut Srm<'_, Blocking>,
    input: Input<'_>,
    destination: &mut [u8],
    offset: Offset,
    config: Config,
) {
    let size = input.size;
    let format = input.format;
    let rotation = config.rotation();
    destination.fill(0xa5);
    srm.run(
        input,
        Output {
            data: destination,
            size: Size {
                width: DESTINATION_SIZE,
                height: DESTINATION_SIZE,
            },
            format: PixelFormat::Rgb565,
            offset,
        },
        config,
    )
    .unwrap();

    let (width, height) = match rotation {
        Rotation::Degrees0 | Rotation::Degrees180 => (size.width, size.height),
        Rotation::Degrees90 | Rotation::Degrees270 => (size.height, size.width),
        _ => unreachable!(),
    };
    for y in 0..DESTINATION_SIZE {
        for x in 0..DESTINATION_SIZE {
            let expected = if (offset.x..offset.x + width).contains(&x)
                && (offset.y..offset.y + height).contains(&y)
            {
                let (mut x, mut y) = (x - offset.x, y - offset.y);
                if config.mirror_x() {
                    x = width - 1 - x;
                }
                if config.mirror_y() {
                    y = height - 1 - y;
                }
                let (source_x, source_y) = match rotation {
                    Rotation::Degrees0 => (x, y),
                    Rotation::Degrees90 => (size.width - 1 - y, x),
                    Rotation::Degrees180 => (size.width - 1 - x, size.height - 1 - y),
                    Rotation::Degrees270 => (y, size.height - 1 - x),
                    _ => unreachable!(),
                };
                match format {
                    PixelFormat::Rgb565 => rgb565(source_x, source_y),
                    PixelFormat::Uyvy422 => uyvy422(source_x, source_y).1,
                    _ => unreachable!(),
                }
            } else {
                0xa5a5
            };
            let index = (y * DESTINATION_SIZE + x) * 2;
            let actual = u16::from_le_bytes([destination[index], destination[index + 1]]);
            assert_eq!(actual, expected, "pixel ({x}, {y}), rotation {rotation:?}");
        }
    }
}

#[embedded_test::tests(default_timeout = 3)]
mod tests {
    use super::*;

    #[init]
    fn init() -> Context {
        let peripherals = esp_hal::init(esp_hal::Config::default());
        hil_test::init_logger!(peripherals);
        esp_alloc::psram_allocator!(peripherals.PSRAM, esp_hal::psram);
        static SOURCE: ConstStaticCell<Buffer<SOURCE_BYTES>> =
            ConstStaticCell::new(Buffer([0; SOURCE_BYTES]));
        static DESTINATION: ConstStaticCell<Buffer<DESTINATION_BYTES>> =
            ConstStaticCell::new(Buffer([0; DESTINATION_BYTES]));
        Context {
            ppa: peripherals.PPA,
            tx0: peripherals.DMA2D_TX_CH0,
            rx0: peripherals.DMA2D_RX_CH0,
            tx1: peripherals.DMA2D_TX_CH1,
            rx2: peripherals.DMA2D_RX_CH2,
            timg0: peripherals.TIMG0,
            source: &mut SOURCE.take().0,
            destination: &mut DESTINATION.take().0,
        }
    }

    #[test]
    fn test_rgb565_rotation(mut ctx: Context) {
        fill_source(ctx.source, SOURCE_SIZE, PixelFormat::Rgb565);
        let mut srm = Srm::new(ctx.ppa.reborrow(), ctx.tx0.reborrow(), ctx.rx0.reborrow());
        for rotation in ROTATIONS {
            check_unscaled(
                &mut srm,
                Input {
                    data: ctx.source,
                    size: SOURCE_SIZE,
                    format: PixelFormat::Rgb565,
                },
                ctx.destination,
                OFFSET,
                Config::default().with_rotation(rotation),
            );
        }
    }

    #[test]
    fn test_uyvy422_conversion(mut ctx: Context) {
        fill_source(ctx.source, SOURCE_SIZE, PixelFormat::Uyvy422);
        let mut srm = Srm::new(ctx.ppa.reborrow(), ctx.tx0.reborrow(), ctx.rx0.reborrow());
        for rotation in ROTATIONS {
            check_unscaled(
                &mut srm,
                Input {
                    data: ctx.source,
                    size: SOURCE_SIZE,
                    format: PixelFormat::Uyvy422,
                },
                ctx.destination,
                OFFSET,
                Config::default().with_rotation(rotation),
            );
        }
    }

    #[test]
    fn test_mirroring(mut ctx: Context) {
        fill_source(ctx.source, SOURCE_SIZE, PixelFormat::Rgb565);
        let mut srm = Srm::new(ctx.ppa.reborrow(), ctx.tx0.reborrow(), ctx.rx0.reborrow());
        for rotation in ROTATIONS {
            for (mirror_x, mirror_y) in [(true, false), (false, true), (true, true)] {
                check_unscaled(
                    &mut srm,
                    Input {
                        data: ctx.source,
                        size: SOURCE_SIZE,
                        format: PixelFormat::Rgb565,
                    },
                    ctx.destination,
                    OFFSET,
                    Config::default()
                        .with_rotation(rotation)
                        .with_mirror_x(mirror_x)
                        .with_mirror_y(mirror_y),
                );
            }
        }
    }

    #[test]
    fn test_scaling(mut ctx: Context) {
        const SIDE: usize = 80;
        let size = Size {
            width: 40,
            height: 36,
        };
        let offset = Offset { x: 3, y: 5 };
        let source = &mut ctx.source[..size.width * size.height];
        for y in 0..size.height {
            for x in 0..size.width {
                source[y * size.width + x] = (2 * x + 4 * y) as u8;
            }
        }
        let destination = &mut ctx.destination[..SIDE * SIDE];
        let mut srm = Srm::new(ctx.ppa.reborrow(), ctx.tx0.reborrow(), ctx.rx0.reborrow());
        for (config, (scale_x, scale_y), output_size) in [
            (
                Config::default()
                    .with_scale_x(0.5)
                    .with_scale_y(0.25)
                    .with_rotation(Rotation::Degrees90)
                    .with_mirror_x(true),
                (0.5, 0.25),
                Size {
                    width: 9,
                    height: 20,
                },
            ),
            (
                Config::default().with_scale_x(1.5).with_scale_y(2.0),
                (1.5, 2.0),
                Size {
                    width: 60,
                    height: 72,
                },
            ),
            (
                Config::default()
                    .with_scale_x(1.24)
                    .with_scale_y(1.0 / 16.0),
                (19.0 / 16.0, 1.0 / 16.0),
                Size {
                    width: 47,
                    height: 2,
                },
            ),
            (
                Config::default()
                    .with_scale_x(1.0 / 16.0)
                    .with_scale_y(1.24),
                (1.0 / 16.0, 19.0 / 16.0),
                Size {
                    width: 2,
                    height: 42,
                },
            ),
        ] {
            assert_eq!(config.output_size(size), Ok(output_size));
            destination.fill(0xa5);
            srm.run(
                Input {
                    data: source,
                    size,
                    format: PixelFormat::Gray8,
                },
                Output {
                    data: destination,
                    size: Size {
                        width: SIDE,
                        height: SIDE,
                    },
                    format: PixelFormat::Gray8,
                    offset,
                },
                config,
            )
            .unwrap();
            for y in 0..SIDE {
                for x in 0..SIDE {
                    let (expected, tolerance) = if (offset.x..offset.x + output_size.width)
                        .contains(&x)
                        && (offset.y..offset.y + output_size.height).contains(&y)
                    {
                        let (mut x, y) = (x - offset.x, y - offset.y);
                        if config.mirror_x() {
                            x = output_size.width - 1 - x;
                        }
                        let (x, y) = match config.rotation() {
                            Rotation::Degrees0 => (x, y),
                            Rotation::Degrees90 => (output_size.height - 1 - y, x),
                            _ => unreachable!(),
                        };
                        // Pixel-center sampling; upscaling allows one level of rounding error.
                        let x =
                            ((x as f32 + 0.5) / scale_x - 0.5).clamp(0.0, (size.width - 1) as f32);
                        let y =
                            ((y as f32 + 0.5) / scale_y - 0.5).clamp(0.0, (size.height - 1) as f32);
                        (
                            (2.0 * x + 4.0 * y + 0.5) as u8,
                            u8::from(scale_x > 1.0 || scale_y > 1.0),
                        )
                    } else {
                        (0xa5, 0)
                    };
                    let actual = destination[y * SIDE + x];
                    assert!(
                        actual.abs_diff(expected) <= tolerance,
                        "pixel ({x}, {y}), {config:?}: actual={actual}, expected={expected}",
                    );
                }
            }
        }
    }

    #[test]
    fn test_packed_formats(mut ctx: Context) {
        const SIDE: usize = 16;
        const PIXELS: usize = SIDE * SIDE;
        const RGB: [[u8; 3]; 8] = [
            [0, 0, 0],
            [255, 255, 255],
            [0, 0, 255],
            [0, 0, 255],
            [0, 255, 0],
            [0, 255, 0],
            [255, 0, 0],
            [255, 0, 0],
        ];
        const UYVY: [[u8; 2]; 8] = [
            [128, 16],
            [128, 235],
            [90, 82],
            [240, 82],
            [54, 145],
            [34, 145],
            [240, 41],
            [110, 41],
        ];
        let size = Size {
            width: SIDE,
            height: SIDE,
        };
        let mut srm = Srm::new(ctx.ppa.reborrow(), ctx.tx0.reborrow(), ctx.rx0.reborrow());
        for (input_format, output_format) in [
            (PixelFormat::Argb8888, PixelFormat::Argb8888),
            (PixelFormat::Argb8888, PixelFormat::Rgb888),
            (PixelFormat::Argb8888, PixelFormat::Gray8),
            (PixelFormat::Rgb888, PixelFormat::Argb8888),
            (PixelFormat::Rgb888, PixelFormat::Uyvy422),
        ] {
            let in_bpp = input_format.bits_per_pixel() / 8;
            let out_bpp = output_format.bits_per_pixel() / 8;
            let source = &mut ctx.source[..PIXELS * in_bpp];
            for (i, pixel) in source.chunks_exact_mut(in_bpp).enumerate() {
                match input_format {
                    PixelFormat::Argb8888 => pixel.copy_from_slice(&[
                        i as u8,
                        (i * 3) as u8,
                        (i * 5) as u8,
                        (i * 7) as u8,
                    ]),
                    PixelFormat::Rgb888 => {
                        pixel.copy_from_slice(&RGB[(i + 2 * (i / SIDE)) % RGB.len()])
                    }
                    _ => unreachable!(),
                }
            }
            let destination = &mut ctx.destination[..PIXELS * out_bpp];
            destination.fill(0xa5);
            srm.run(
                Input {
                    data: source,
                    size,
                    format: input_format,
                },
                Output {
                    data: destination,
                    size,
                    format: output_format,
                    offset: Offset::default(),
                },
                Config::default(),
            )
            .unwrap();
            for (i, (input, output)) in source
                .chunks_exact(in_bpp)
                .zip(destination.chunks_exact(out_bpp))
                .enumerate()
            {
                match output_format {
                    PixelFormat::Argb8888 => {
                        let alpha = if input_format == PixelFormat::Argb8888 {
                            input[3]
                        } else {
                            255
                        };
                        assert_eq!(
                            output,
                            &[input[0], input[1], input[2], alpha],
                            "pixel {i}, {input_format:?} -> {output_format:?}",
                        );
                    }
                    PixelFormat::Rgb888 => {
                        assert_eq!(
                            output,
                            &input[..3],
                            "pixel {i}, {input_format:?} -> {output_format:?}",
                        );
                    }
                    PixelFormat::Gray8 => assert_eq!(
                        output[0],
                        ((85 * input[2] as u32 + 86 * input[1] as u32 + 85 * input[0] as u32) >> 8)
                            as u8,
                        "pixel {i}, {input_format:?} -> {output_format:?}",
                    ),
                    PixelFormat::Uyvy422 => {
                        let expected = UYVY[(i + 2 * (i / SIDE)) % UYVY.len()];
                        // Allow rounding differences in BT.601 conversion.
                        for (byte, (&actual, expected)) in output.iter().zip(expected).enumerate() {
                            assert!(
                                actual.abs_diff(expected) <= 2,
                                "pixel {i}, byte {byte}, {input_format:?} -> {output_format:?}: actual={actual}, expected={expected}",
                            );
                        }
                    }
                    _ => unreachable!(),
                }
            }
        }
    }

    #[test]
    fn test_rgb565_odd_size_and_offset(mut ctx: Context) {
        let size = Size {
            width: 17,
            height: 32,
        };
        let source = &mut ctx.source[..size.width * size.height * 2];
        fill_source(source, size, PixelFormat::Rgb565);
        let mut srm = Srm::new(ctx.ppa.reborrow(), ctx.tx0.reborrow(), ctx.rx0.reborrow());
        check_unscaled(
            &mut srm,
            Input {
                data: source,
                size,
                format: PixelFormat::Rgb565,
            },
            ctx.destination,
            Offset { x: 3, y: 5 },
            Config::default().with_rotation(Rotation::Degrees90),
        );
    }

    #[test]
    fn test_buffer_layouts(mut ctx: Context) {
        let size = Size {
            width: 17,
            height: 3,
        };
        let bytes = size.width * size.height * 2;
        let mut srm = Srm::new(ctx.ppa.reborrow(), ctx.tx0.reborrow(), ctx.rx0.reborrow());
        for (source_start, destination_start, padding) in
            [(0, 0, 0), (1, 0, 0), (0, 1, 0), (1, 1, 0), (1, 1, 17)]
        {
            ctx.source.fill(0x5a);
            ctx.destination.fill(0xa5);
            let source = &mut ctx.source[source_start..source_start + bytes + padding];
            fill_source(source, size, PixelFormat::Rgb565);
            let result = srm.run(
                Input {
                    data: source,
                    size,
                    format: PixelFormat::Rgb565,
                },
                Output {
                    data: &mut ctx.destination[destination_start
                        ..destination_start + (bytes + padding).next_multiple_of(SRAM_ALIGNMENT)],
                    size,
                    format: PixelFormat::Rgb565,
                    offset: Offset::default(),
                },
                Config::default(),
            );
            if !destination_start.is_multiple_of(SRAM_ALIGNMENT) {
                assert_eq!(result, Err(Error::UnalignedBuffer));
                assert!(ctx.destination.iter().all(|&byte| byte == 0xa5));
                continue;
            }
            result.unwrap();
            assert_eq!(
                &ctx.destination[destination_start..destination_start + bytes],
                &source[..bytes],
                "source {source_start}, destination {destination_start}, padding {padding}",
            );
            assert!(
                ctx.destination[..destination_start]
                    .iter()
                    .all(|&byte| byte == 0xa5)
            );
            assert!(
                ctx.destination[destination_start + bytes..]
                    .iter()
                    .all(|&byte| byte == 0xa5)
            );
            assert!(ctx.source[..source_start].iter().all(|&byte| byte == 0x5a));
            assert!(
                ctx.source[source_start + bytes..]
                    .iter()
                    .all(|&byte| byte == 0x5a)
            );
        }
    }

    #[test]
    fn test_dimension_limits(mut ctx: Context) {
        use allocator_api2::vec::Vec;

        const DMA_MAX: usize = 0x3fff;
        const SRM_MAX: usize = 0x1fff;
        const CAPACITY: usize = (DMA_MAX * 3).next_multiple_of(PSRAM_ALIGNMENT);
        let dimensions = |long, vertical| {
            if vertical {
                Size {
                    width: 3,
                    height: long,
                }
            } else {
                Size {
                    width: long,
                    height: 3,
                }
            }
        };
        let mut source = Vec::new_in(ExternalMemory);
        source.resize(CAPACITY, 0u8);
        for (i, byte) in source.iter_mut().enumerate() {
            *byte = ((17 * i) ^ (i >> 8)) as u8;
        }
        let mut storage = Vec::new_in(ExternalMemory);
        storage.resize(CAPACITY + 3 * PSRAM_ALIGNMENT - 1, 0xa5);
        let start = storage.as_ptr().align_offset(PSRAM_ALIGNMENT) + PSRAM_ALIGNMENT;
        let guards = [
            start - PSRAM_ALIGNMENT..start,
            start + CAPACITY..start + CAPACITY + PSRAM_ALIGNMENT,
        ];
        for range in guards.clone() {
            DmaAlignedMut::new(&mut storage[range]).unwrap().writeback();
        }
        let mut srm = Srm::new(ctx.ppa.reborrow(), ctx.tx0.reborrow(), ctx.rx0.reborrow());
        for (dimension, step) in [(SRM_MAX, 1), (DMA_MAX, 2)] {
            for vertical in [false, true] {
                let size = dimensions(dimension, vertical);
                let scaled = dimensions(SRM_MAX, vertical);
                for rotation in [Rotation::Degrees0, Rotation::Degrees90] {
                    let config = if vertical {
                        Config::default().with_scale_y(1.0 / step as f32)
                    } else {
                        Config::default().with_scale_x(1.0 / step as f32)
                    }
                    .with_rotation(rotation);
                    let canvas_vertical = vertical != (rotation == Rotation::Degrees90);
                    let canvas = dimensions(DMA_MAX, canvas_vertical);
                    let transformed = dimensions(SRM_MAX, canvas_vertical);
                    let offset = Offset {
                        x: canvas.width - transformed.width,
                        y: canvas.height - transformed.height,
                    };
                    assert_eq!(config.output_size(size), Ok(transformed));
                    let destination = &mut storage[start..start + CAPACITY];
                    destination.fill(0xa5);
                    assert_eq!(
                        srm.run(
                            Input {
                                data: &source[..size.width * size.height],
                                size,
                                format: PixelFormat::Gray8,
                            },
                            Output {
                                data: destination,
                                size: canvas,
                                format: PixelFormat::Gray8,
                                offset,
                            },
                            config,
                        ),
                        Ok(()),
                        "{size:?}, {config:?}",
                    );
                    for y in 0..canvas.height {
                        for x in 0..canvas.width {
                            let (expected, tolerance) = if x >= offset.x && y >= offset.y {
                                let (x, y) = (x - offset.x, y - offset.y);
                                let (x, y) = match rotation {
                                    Rotation::Degrees0 => (x, y),
                                    Rotation::Degrees90 => (scaled.width - 1 - y, x),
                                    _ => unreachable!(),
                                };
                                let (first, second) = if vertical {
                                    let first = y * step * size.width + x;
                                    (first, first + (step - 1) * size.width)
                                } else {
                                    let first = y * size.width + x * step;
                                    (first, first + step - 1)
                                };
                                (
                                    (source[first] as u16 + source[second] as u16).div_ceil(2)
                                        as u8,
                                    (step - 1) as u8,
                                )
                            } else {
                                (0xa5, 0)
                            };
                            let actual = destination[y * canvas.width + x];
                            assert!(
                                actual.abs_diff(expected) <= tolerance,
                                "pixel ({x}, {y}), {size:?}, {config:?}: actual={actual}, expected={expected}",
                            );
                        }
                    }
                    assert!(
                        destination[canvas.width * canvas.height..]
                            .iter()
                            .all(|&b| b == 0xa5)
                    );
                    for range in guards.clone() {
                        let guard = DmaAlignedMut::new(&mut storage[range]).unwrap();
                        guard.invalidate();
                        assert!(guard.iter().all(|&byte| byte == 0xa5));
                    }
                }
            }
        }
        for dimension in [SRM_MAX + 1, DMA_MAX] {
            for vertical in [false, true] {
                let size = dimensions(dimension, vertical);
                for rotation in [Rotation::Degrees0, Rotation::Degrees90] {
                    let config = Config::default().with_rotation(rotation);
                    let canvas = dimensions(DMA_MAX, vertical != (rotation == Rotation::Degrees90));
                    assert_eq!(config.output_size(size), Err(Error::InvalidSize));
                    let destination = &mut storage[start..start + CAPACITY];
                    destination.fill(0xa5);
                    assert_eq!(
                        srm.run(
                            Input {
                                data: &source[..size.width * size.height],
                                size,
                                format: PixelFormat::Gray8,
                            },
                            Output {
                                data: destination,
                                size: canvas,
                                format: PixelFormat::Gray8,
                                offset: Offset::default(),
                            },
                            config,
                        ),
                        Err(Error::InvalidSize),
                    );
                    assert!(destination.iter().all(|&byte| byte == 0xa5));
                }
            }
        }
    }

    #[test]
    fn test_invalid_sizes(mut ctx: Context) {
        let size = Size {
            width: 17,
            height: 3,
        };
        let bytes = size.width * size.height * 2;
        let mut srm = Srm::new(ctx.ppa.reborrow(), ctx.tx0.reborrow(), ctx.rx0.reborrow());
        for (source_len, destination_len, offset) in [
            (bytes - 1, bytes, Offset::default()),
            (bytes, bytes - 1, Offset::default()),
            (bytes, bytes, Offset { x: 1, y: 0 }),
            (bytes, bytes, Offset { x: 0, y: 1 }),
            (
                bytes,
                bytes,
                Offset {
                    x: usize::MAX,
                    y: 0,
                },
            ),
            (
                bytes,
                bytes,
                Offset {
                    x: 0,
                    y: usize::MAX,
                },
            ),
        ] {
            ctx.destination.fill(0xa5);
            assert_eq!(
                srm.run(
                    Input {
                        data: &ctx.source[..source_len],
                        size,
                        format: PixelFormat::Rgb565,
                    },
                    Output {
                        data: &mut ctx.destination[..destination_len],
                        size,
                        format: PixelFormat::Rgb565,
                        offset,
                    },
                    Config::default(),
                ),
                Err(Error::InvalidSize),
            );
            assert!(ctx.destination.iter().all(|&byte| byte == 0xa5));
        }
    }

    #[test]
    fn test_invalid_dimensions(mut ctx: Context) {
        let mut srm = Srm::new(ctx.ppa.reborrow(), ctx.tx0.reborrow(), ctx.rx0.reborrow());
        for dimension in [0, 0x4000, usize::MAX] {
            for invalid in [
                Size {
                    width: dimension,
                    height: 1,
                },
                Size {
                    width: 1,
                    height: dimension,
                },
            ] {
                for (input_size, output_size) in [(invalid, SOURCE_SIZE), (SOURCE_SIZE, invalid)] {
                    ctx.destination.fill(0xa5);
                    assert_eq!(
                        srm.run(
                            Input {
                                data: ctx.source,
                                size: input_size,
                                format: PixelFormat::Rgb565,
                            },
                            Output {
                                data: ctx.destination,
                                size: output_size,
                                format: PixelFormat::Rgb565,
                                offset: Offset::default(),
                            },
                            Config::default(),
                        ),
                        Err(Error::InvalidSize),
                        "{input_size:?} -> {output_size:?}",
                    );
                    assert!(ctx.destination.iter().all(|&byte| byte == 0xa5));
                }
            }
        }
    }

    #[test]
    fn test_invalid_scaling(mut ctx: Context) {
        let mut srm = Srm::new(ctx.ppa.reborrow(), ctx.tx0.reborrow(), ctx.rx0.reborrow());
        for (scale, expected) in [
            (-1.0, Error::InvalidScale),
            (0.0, Error::InvalidScale),
            (1.0 / 32.0, Error::InvalidScale),
            (1.0 / 16.0, Error::InvalidSize),
            (256.0, Error::InvalidScale),
            (f32::NAN, Error::InvalidScale),
            (f32::INFINITY, Error::InvalidScale),
            (f32::NEG_INFINITY, Error::InvalidScale),
        ] {
            for config in [
                Config::default().with_scale_x(scale),
                Config::default().with_scale_y(scale),
            ] {
                ctx.destination.fill(0xa5);
                assert_eq!(
                    srm.run(
                        Input {
                            data: ctx.source,
                            size: Size {
                                width: 1,
                                height: 1,
                            },
                            format: PixelFormat::Rgb565,
                        },
                        Output {
                            data: ctx.destination,
                            size: SOURCE_SIZE,
                            format: PixelFormat::Rgb565,
                            offset: Offset::default(),
                        },
                        config,
                    ),
                    Err(expected),
                    "{config:?}",
                );
                assert!(ctx.destination.iter().all(|&byte| byte == 0xa5));
            }
        }
    }

    #[test]
    fn test_invalid_uyvy422_sizes(mut ctx: Context) {
        let mut srm = Srm::new(ctx.ppa.reborrow(), ctx.tx0.reborrow(), ctx.rx0.reborrow());
        for (input_format, output_format, input_width, output_width, offset_x) in [
            (PixelFormat::Uyvy422, PixelFormat::Rgb565, 17, 20, 0),
            (PixelFormat::Rgb565, PixelFormat::Uyvy422, 16, 19, 0),
            (PixelFormat::Rgb565, PixelFormat::Uyvy422, 16, 20, 1),
            (PixelFormat::Rgb565, PixelFormat::Uyvy422, 17, 20, 0),
        ] {
            ctx.destination.fill(0xa5);
            assert_eq!(
                srm.run(
                    Input {
                        data: ctx.source,
                        size: Size {
                            width: input_width,
                            height: 2,
                        },
                        format: input_format,
                    },
                    Output {
                        data: ctx.destination,
                        size: Size {
                            width: output_width,
                            height: 2,
                        },
                        format: output_format,
                        offset: Offset { x: offset_x, y: 0 },
                    },
                    Config::default(),
                ),
                Err(Error::InvalidSize),
                "{input_format:?} -> {output_format:?}, widths {input_width} -> {output_width}, offset {offset_x}",
            );
            assert!(ctx.destination.iter().all(|&byte| byte == 0xa5));
        }
    }

    #[test]
    fn test_psram(mut ctx: Context) {
        let mut source = Box::new_in(Buffer([0x5a; SOURCE_BYTES + 128]), ExternalMemory);
        let mut destination = Box::new_in(
            Buffer([0xa5; DESTINATION_BYTES + 2 * PSRAM_ALIGNMENT]),
            ExternalMemory,
        );
        // Seed guard bytes in RAM before dirtying the source image.
        DmaAlignedMut::new(&mut source.0).unwrap().writeback();
        DmaAlignedMut::new(&mut destination.0[..PSRAM_ALIGNMENT])
            .unwrap()
            .writeback();
        fill_source(
            &mut source.0[1..SOURCE_BYTES + 1],
            SOURCE_SIZE,
            PixelFormat::Rgb565,
        );
        let input = Input {
            data: &source.0[1..SOURCE_BYTES + 18],
            size: SOURCE_SIZE,
            format: PixelFormat::Rgb565,
        };
        let mut srm = Srm::new(ctx.ppa.reborrow(), ctx.tx0.reborrow(), ctx.rx0.reborrow());
        for (start, len) in [(1, DESTINATION_BYTES), (0, DESTINATION_BYTES + 1)] {
            assert_eq!(
                srm.run(
                    Input { ..input },
                    Output {
                        data: &mut destination.0[start..start + len],
                        size: Size {
                            width: DESTINATION_SIZE,
                            height: DESTINATION_SIZE,
                        },
                        format: PixelFormat::Rgb565,
                        offset: Offset::default(),
                    },
                    Config::default(),
                ),
                Err(Error::UnalignedBuffer),
            );
            assert!(destination.0.iter().all(|&byte| byte == 0xa5));
        }
        fill_source(ctx.source, SOURCE_SIZE, PixelFormat::Rgb565);
        for rotation in [Rotation::Degrees0, Rotation::Degrees90] {
            check_unscaled(
                &mut srm,
                Input { ..input },
                ctx.destination,
                OFFSET,
                Config::default().with_rotation(rotation),
            );
            for data in [ctx.source.as_slice(), input.data] {
                check_unscaled(
                    &mut srm,
                    Input { data, ..input },
                    &mut destination.0[PSRAM_ALIGNMENT..],
                    OFFSET,
                    Config::default().with_rotation(rotation),
                );
                DmaAlignedMut::new(&mut destination.0[..PSRAM_ALIGNMENT])
                    .unwrap()
                    .invalidate();
                assert!(
                    destination.0[..PSRAM_ALIGNMENT]
                        .iter()
                        .all(|&byte| byte == 0xa5)
                );
                assert!(
                    destination.0[PSRAM_ALIGNMENT + DESTINATION_BYTES..]
                        .iter()
                        .all(|&byte| byte == 0xa5)
                );
            }
        }
        DmaAlignedMut::new(&mut source.0).unwrap().invalidate();
        assert_eq!(source.0[0], 0x5a);
        assert!(
            source.0[SOURCE_BYTES + 1..]
                .iter()
                .all(|&byte| byte == 0x5a)
        );
    }

    #[test]
    fn test_psram_stack(mut ctx: Context) {
        let stack = Box::new_in(Stack::<8192>::new(), ExternalMemory);
        let start = core::ptr::from_ref(&*stack) as usize;
        let stack_range = start..start + size_of_val(&*stack);
        let timg0 = TimerGroup::new(ctx.timg0);
        esp_rtos::start(timg0.timer0);

        ThreadSpawner::from_static(Box::leak(stack))
            .spawn(move || {
                let mut guard = core::hint::black_box(Buffer([0x5a; PSRAM_ALIGNMENT]));
                assert!(stack_range.contains(&(guard.0.as_ptr() as usize)));
                let mut guard = DmaAlignedMut::new(&mut guard.0).unwrap();
                guard.writeback();
                let mut srm = Srm::new(ctx.ppa.reborrow(), ctx.tx0.reborrow(), ctx.rx0.reborrow());
                for (size, offset) in [
                    (SOURCE_SIZE, OFFSET),
                    (
                        Size {
                            width: 32,
                            height: 24,
                        },
                        Offset::default(),
                    ),
                    (SOURCE_SIZE, OFFSET),
                ] {
                    fill_source(ctx.source, size, PixelFormat::Rgb565);
                    check_unscaled(
                        &mut srm,
                        Input {
                            data: ctx.source,
                            size,
                            format: PixelFormat::Rgb565,
                        },
                        ctx.destination,
                        offset,
                        Config::default(),
                    );
                    guard.invalidate();
                    assert!(
                        guard
                            .iter()
                            .all(|byte| unsafe { core::ptr::read_volatile(byte) } == 0x5a)
                    );
                }
            })
            .join();
    }

    #[test]
    fn test_hardware_error_recovery(mut ctx: Context) {
        use core::sync::atomic::{AtomicBool, Ordering};

        use allocator_api2::vec::Vec;
        use esp_hal::{handler, interrupt, peripherals::Interrupt, system::Cpu};

        static INJECTED: AtomicBool = AtomicBool::new(false);
        #[unsafe(link_section = ".data")]
        static INVALID: Buffer<24> = Buffer([0; 24]);

        #[handler]
        fn inject_error() {
            let dma = DMA2D::regs();
            dma.out_int_ena_ch(0)
                .write(|w| w.out_done_ch_int_ena().clear_bit());
            dma.out_link_conf_ch(0)
                .modify(|_, w| w.outlink_stop_ch().set_bit());
            dma.out_conf0_ch(0)
                .modify(|_, w| w.out_cmd_disable_ch().set_bit());
            while !dma.out_state_ch(0).read().out_reset_avail_ch().bit() {
                core::hint::spin_loop();
            }
            dma.out_conf0_ch(0).modify(|_, w| w.out_rst_ch().set_bit());
            dma.out_conf0_ch(0).modify(|_, w| {
                w.out_rst_ch().clear_bit();
                w.out_cmd_disable_ch().clear_bit();
                w.out_check_owner_ch().set_bit()
            });
            dma.out_link_addr_ch(0)
                .write(|w| unsafe { w.outlink_addr_ch().bits((&raw const INVALID) as u32) });
            dma.out_link_conf_ch(0)
                .modify(|_, w| w.outlink_start_ch().set_bit());
            while !dma.out_int_raw_ch(0).read().out_dscr_err_ch_int_raw().bit() {
                core::hint::spin_loop();
            }
            INJECTED.store(true, Ordering::Relaxed);
        }

        let size = Size {
            width: SOURCE_SIZE.width * 8,
            height: SOURCE_SIZE.height * 8,
        };
        let bytes = size.width * size.height * 2;
        let mut storage = Vec::new_in(ExternalMemory);
        // Own complete cache lines for both guards.
        storage.resize(bytes + 3 * PSRAM_ALIGNMENT - 1, 0xa5);
        let start = storage.as_ptr().align_offset(PSRAM_ALIGNMENT) + PSRAM_ALIGNMENT;
        let guards = [
            start - PSRAM_ALIGNMENT..start,
            start + bytes..start + bytes + PSRAM_ALIGNMENT,
        ];
        for range in guards.clone() {
            DmaAlignedMut::new(&mut storage[range]).unwrap().writeback();
        }
        fill_source(ctx.source, SOURCE_SIZE, PixelFormat::Rgb565);
        let mut srm = Srm::new(ctx.ppa.reborrow(), ctx.tx0.reborrow(), ctx.rx0.reborrow());
        interrupt::bind_handler(Interrupt::DMA2D_OUT_CH0, inject_error);
        for rotation in [Rotation::Degrees0, Rotation::Degrees90] {
            INJECTED.store(false, Ordering::Relaxed);
            let dma = DMA2D::regs();
            dma.out_int_clr_ch(0)
                .write(|w| w.out_done_ch_int_clr().set_bit());
            // Upscaling keeps RX active while TX completion triggers the descriptor fault.
            dma.out_int_ena_ch(0)
                .write(|w| w.out_done_ch_int_ena().set_bit());
            let result = srm.run(
                Input {
                    data: ctx.source,
                    size: SOURCE_SIZE,
                    format: PixelFormat::Rgb565,
                },
                Output {
                    data: &mut storage[start..start + bytes],
                    size,
                    format: PixelFormat::Rgb565,
                    offset: Offset::default(),
                },
                Config::default().with_scale_x(8.0).with_scale_y(8.0),
            );
            assert!(INJECTED.load(Ordering::Relaxed));
            assert_eq!(result, Err(Error::Hardware));
            for range in guards.clone() {
                let guard = DmaAlignedMut::new(&mut storage[range]).unwrap();
                guard.invalidate();
                assert!(guard.iter().all(|&byte| byte == 0xa5));
            }
            check_unscaled(
                &mut srm,
                Input {
                    data: ctx.source,
                    size: SOURCE_SIZE,
                    format: PixelFormat::Rgb565,
                },
                ctx.destination,
                OFFSET,
                Config::default().with_rotation(rotation),
            );
        }
        interrupt::disable(Cpu::current(), Interrupt::DMA2D_OUT_CH0);
    }

    #[test]
    fn test_dma2d_channel_reinitialization(mut ctx: Context) {
        fill_source(ctx.source, SOURCE_SIZE, PixelFormat::Rgb565);
        for _ in 0..2 {
            let mut srm = Srm::new(ctx.ppa.reborrow(), ctx.tx1.reborrow(), ctx.rx2.reborrow());
            check_unscaled(
                &mut srm,
                Input {
                    data: ctx.source,
                    size: SOURCE_SIZE,
                    format: PixelFormat::Rgb565,
                },
                ctx.destination,
                OFFSET,
                Config::default(),
            );
        }
    }

    #[test]
    fn test_unsupported_memory(mut ctx: Context) {
        #[unsafe(link_section = ".rodata")]
        static SOURCE: Buffer<SOURCE_BYTES> = Buffer([0; SOURCE_BYTES]);

        let mut srm = Srm::new(ctx.ppa.reborrow(), ctx.tx0.reborrow(), ctx.rx0.reborrow());
        ctx.destination.fill(0xa5);
        assert_eq!(
            srm.run(
                Input {
                    data: &SOURCE.0,
                    size: SOURCE_SIZE,
                    format: PixelFormat::Rgb565,
                },
                Output {
                    data: ctx.destination,
                    size: Size {
                        width: DESTINATION_SIZE,
                        height: DESTINATION_SIZE,
                    },
                    format: PixelFormat::Rgb565,
                    offset: Offset::default(),
                },
                Config::default(),
            ),
            Err(Error::UnsupportedMemoryRegion),
        );
        assert!(ctx.destination.iter().all(|&byte| byte == 0xa5));

        fill_source(ctx.source, SOURCE_SIZE, PixelFormat::Rgb565);
        check_unscaled(
            &mut srm,
            Input {
                data: ctx.source,
                size: SOURCE_SIZE,
                format: PixelFormat::Rgb565,
            },
            ctx.destination,
            OFFSET,
            Config::default(),
        );
    }

    #[test]
    fn test_srm_input_crop(mut ctx: Context) {
        fill_source(ctx.source, SOURCE_SIZE, PixelFormat::Rgb565);
        let mut srm = Srm::new(ctx.ppa.reborrow(), ctx.tx0.reborrow(), ctx.rx0.reborrow());
        let crop_offset = Offset { x: 7, y: 5 };
        let crop_size = Size {
            width: 23,
            height: 19,
        };
        let config = Config::default()
            .with_crop_offset(crop_offset)
            .with_crop_size(crop_size)
            .with_rotation(Rotation::Degrees90);
        let out_size = config.output_size(SOURCE_SIZE).unwrap();
        assert_eq!(
            out_size,
            Size {
                width: crop_size.height,
                height: crop_size.width,
            }
        );
        ctx.destination.fill(0xa5);
        srm.run(
            Input {
                data: ctx.source,
                size: SOURCE_SIZE,
                format: PixelFormat::Rgb565,
            },
            Output {
                data: ctx.destination,
                size: Size {
                    width: DESTINATION_SIZE,
                    height: DESTINATION_SIZE,
                },
                format: PixelFormat::Rgb565,
                offset: OFFSET,
            },
            config,
        )
        .unwrap();
        for y in 0..DESTINATION_SIZE {
            for x in 0..DESTINATION_SIZE {
                let expected = if (OFFSET.x..OFFSET.x + out_size.width).contains(&x)
                    && (OFFSET.y..OFFSET.y + out_size.height).contains(&y)
                {
                    let (dx, dy) = (x - OFFSET.x, y - OFFSET.y);
                    // 90° CCW within the cropped block.
                    let sx = crop_offset.x + (crop_size.width - 1 - dy);
                    let sy = crop_offset.y + dx;
                    rgb565(sx, sy)
                } else {
                    0xa5a5
                };
                let idx = (y * DESTINATION_SIZE + x) * 2;
                let actual = u16::from_le_bytes([ctx.destination[idx], ctx.destination[idx + 1]]);
                assert_eq!(actual, expected, "crop pixel ({x}, {y})");
            }
        }
        assert_eq!(
            Config::default()
                .with_crop_offset(Offset { x: 60, y: 0 })
                .with_crop_size(Size {
                    width: 8,
                    height: 8,
                })
                .output_size(SOURCE_SIZE),
            Err(Error::InvalidSize),
        );
    }

    #[test]
    fn test_srm_swaps_alpha_and_rgb2gray(mut ctx: Context) {
        const SIDE: usize = 8;
        const PIXELS: usize = SIDE * SIDE;
        let size = Size {
            width: SIDE,
            height: SIDE,
        };
        let mut srm = Srm::new(ctx.ppa.reborrow(), ctx.tx0.reborrow(), ctx.rx0.reborrow());

        let src_rgb = &mut ctx.source[..PIXELS * 3];
        for (i, px) in src_rgb.chunks_exact_mut(3).enumerate() {
            px.copy_from_slice(&[(i * 3) as u8, (i * 5) as u8, (i * 7) as u8]);
        }
        let dst_rgb = &mut ctx.destination[..PIXELS * 3];
        srm.run(
            Input {
                data: src_rgb,
                size,
                format: PixelFormat::Rgb888,
            },
            Output {
                data: dst_rgb,
                size,
                format: PixelFormat::Rgb888,
                offset: Offset::default(),
            },
            Config::default().with_rgb_swap(true),
        )
        .unwrap();
        for (src, dst) in src_rgb.chunks_exact(3).zip(dst_rgb.chunks_exact(3)) {
            assert_eq!(dst, &[src[2], src[1], src[0]]);
        }

        let src_565 = &mut ctx.source[..PIXELS * 2];
        for (i, px) in src_565.chunks_exact_mut(2).enumerate() {
            let v = (0x1200u16).wrapping_add((i as u16) * 0x0103);
            px.copy_from_slice(&v.to_le_bytes());
        }
        let dst_565 = &mut ctx.destination[..PIXELS * 2];
        srm.run(
            Input {
                data: src_565,
                size,
                format: PixelFormat::Rgb565,
            },
            Output {
                data: dst_565,
                size,
                format: PixelFormat::Rgb565,
                offset: Offset::default(),
            },
            Config::default().with_byte_swap(true),
        )
        .unwrap();
        for (src, dst) in src_565.chunks_exact(2).zip(dst_565.chunks_exact(2)) {
            assert_eq!(dst, &[src[1], src[0]]);
        }

        let src_argb = &mut ctx.source[..PIXELS * 4];
        for (i, px) in src_argb.chunks_exact_mut(4).enumerate() {
            px.copy_from_slice(&[10, 20, 30, (i * 4) as u8]);
        }
        let dst_argb = &mut ctx.destination[..PIXELS * 4];
        for (mode, expected_fn) in [
            (AlphaUpdate::Replace(0x7f), (|_: u8| 0x7f) as fn(u8) -> u8),
            (
                AlphaUpdate::Scale(128),
                (|a: u8| ((a as u16 * 128) >> 8) as u8),
            ),
            (AlphaUpdate::Invert, (|a: u8| 255 - a)),
        ] {
            srm.run(
                Input {
                    data: src_argb,
                    size,
                    format: PixelFormat::Argb8888,
                },
                Output {
                    data: dst_argb,
                    size,
                    format: PixelFormat::Argb8888,
                    offset: Offset::default(),
                },
                Config::default().with_alpha_update(mode),
            )
            .unwrap();
            for (src, dst) in src_argb.chunks_exact(4).zip(dst_argb.chunks_exact(4)) {
                assert_eq!(dst, &[src[0], src[1], src[2], expected_fn(src[3])]);
            }
        }

        let src_rgb = &mut ctx.source[..PIXELS * 3];
        for px in src_rgb.chunks_exact_mut(3) {
            px.copy_from_slice(&[10, 200, 120]);
        }
        let dst_gray = &mut ctx.destination[..PIXELS];
        srm.run(
            Input {
                data: src_rgb,
                size,
                format: PixelFormat::Rgb888,
            },
            Output {
                data: dst_gray,
                size,
                format: PixelFormat::Gray8,
                offset: Offset::default(),
            },
            Config::default().with_rgb2gray(Rgb2Gray { r: 255, g: 1, b: 0 }),
        )
        .unwrap();
        let expected_gray = ((255 * 120u32 + 200) >> 8) as u8;
        assert!(dst_gray.iter().all(|&v| v == expected_gray));

        for invalid in [
            Config::default().with_rgb2gray(Rgb2Gray {
                r: 100,
                g: 100,
                b: 100,
            }),
            Config::default().with_byte_swap(true),
        ] {
            assert_eq!(
                srm.run(
                    Input {
                        data: src_rgb,
                        size,
                        format: PixelFormat::Rgb888,
                    },
                    Output {
                        data: dst_gray,
                        size,
                        format: PixelFormat::Gray8,
                        offset: Offset::default(),
                    },
                    invalid,
                ),
                Err(Error::InvalidConfig),
            );
        }
    }

    #[test]
    fn test_srm_yuv_formats_and_standards(mut ctx: Context) {
        const SIDE: usize = 16;
        const PIXELS: usize = SIDE * SIDE;
        let size = Size {
            width: SIDE,
            height: SIDE,
        };
        let mut srm = Srm::new(ctx.ppa.reborrow(), ctx.tx0.reborrow(), ctx.rx0.reborrow());

        // Solid red in limited-range BT.601 (Y=82, U=90, V=240 -> RGB565 0xf800).
        for (format, pair) in [
            (PixelFormat::Uyvy422, [90, 82, 240, 82]),
            (PixelFormat::Vyuy422, [240, 82, 90, 82]),
            (PixelFormat::Yuyv422, [82, 90, 82, 240]),
            (PixelFormat::Yvyu422, [82, 240, 82, 90]),
        ] {
            let src = &mut ctx.source[..PIXELS * 2];
            for chunk in src.chunks_exact_mut(4) {
                chunk.copy_from_slice(&pair);
            }
            let dst = &mut ctx.destination[..PIXELS * 2];
            srm.run(
                Input {
                    data: src,
                    size,
                    format,
                },
                Output {
                    data: dst,
                    size,
                    format: PixelFormat::Rgb565,
                    offset: Offset::default(),
                },
                Config::default(),
            )
            .unwrap();
            for px in dst.chunks_exact(2) {
                let actual = u16::from_le_bytes([px[0], px[1]]);
                assert_eq!(actual, 0xf800, "YUV422 {format:?}");
            }
        }

        for format in [
            PixelFormat::Vyuy422,
            PixelFormat::Yuyv422,
            PixelFormat::Yvyu422,
        ] {
            assert_eq!(
                srm.run(
                    Input {
                        data: ctx.source,
                        size,
                        format: PixelFormat::Rgb888,
                    },
                    Output {
                        data: ctx.destination,
                        size,
                        format,
                        offset: Offset::default(),
                    },
                    Config::default(),
                ),
                Err(Error::InvalidConfig),
            );
        }

        // Pure red (BGR [0, 0, 255]) separates Full BT.709 (54, 99, 255) from Limited BT.709
        // (63, 102, 240), Full BT.601 (76, 85, 255), and Limited BT.601 (82, 90, 240).
        const OUTER: [u8; 3] = [0, 0, 255];
        const INNER: [u8; 3] = [40, 180, 90];
        let src_rgb = &mut ctx.source[..PIXELS * 3];
        for y in 0..SIDE {
            for x in 0..SIDE {
                let color = if (4..12).contains(&x) && (4..12).contains(&y) {
                    INNER
                } else {
                    OUTER
                };
                let idx = (y * SIDE + x) * 3;
                src_rgb[idx..idx + 3].copy_from_slice(&color);
            }
        }
        assert_eq!(
            PixelFormat::Yuv420.buffer_len(Size {
                width: 3,
                height: 2,
            }),
            None,
        );
        let yuv420_len = PixelFormat::Yuv420.buffer_len(size).unwrap();
        let dst_420 = &mut ctx.destination[..yuv420_len.next_multiple_of(SRAM_ALIGNMENT)];
        srm.run(
            Input {
                data: src_rgb,
                size,
                format: PixelFormat::Rgb888,
            },
            Output {
                data: dst_420,
                size,
                format: PixelFormat::Yuv420,
                offset: Offset::default(),
            },
            Config::default()
                .with_output_yuv_range(ColorRange::Full)
                .with_output_yuv_standard(ColorStandard::Bt709),
        )
        .unwrap();
        // Verify raw Full-range BT.709 YUV420 bytes in the top-left 2x2 red block
        // (row 0: [Cb, Y00, Y01], row 1: [Cr, Y10, Y11]).
        let yuv420_row = SIDE * 3 / 2;
        let [cb, y00, y01] = [dst_420[0], dst_420[1], dst_420[2]];
        let [cr, y10, y11] = [
            dst_420[yuv420_row],
            dst_420[yuv420_row + 1],
            dst_420[yuv420_row + 2],
        ];
        for y in [y00, y01, y10, y11] {
            assert!(
                y.abs_diff(54) <= 3,
                "YUV420 Full BT.709 Y={y}, Cb={cb}, Cr={cr}",
            );
        }
        assert!(
            cb.abs_diff(99) <= 3 && cr >= 252,
            "YUV420 Full BT.709 chroma Cb={cb}, Cr={cr}",
        );
        let src_420 = &mut ctx.source[..yuv420_len];
        src_420.copy_from_slice(&dst_420[..yuv420_len]);
        let dst_back = &mut ctx.destination[..PIXELS * 3];
        srm.run(
            Input {
                data: src_420,
                size,
                format: PixelFormat::Yuv420,
            },
            Output {
                data: dst_back,
                size,
                format: PixelFormat::Rgb888,
                offset: Offset::default(),
            },
            Config::default()
                .with_input_yuv_range(ColorRange::Full)
                .with_input_yuv_standard(ColorStandard::Bt709),
        )
        .unwrap();
        for y in 0..SIDE {
            for x in 0..SIDE {
                let expected = if (4..12).contains(&x) && (4..12).contains(&y) {
                    INNER
                } else {
                    OUTER
                };
                let idx = (y * SIDE + x) * 3;
                let px = &dst_back[idx..idx + 3];
                assert!(
                    px[0].abs_diff(expected[0]) <= 6
                        && px[1].abs_diff(expected[1]) <= 6
                        && px[2].abs_diff(expected[2]) <= 6,
                    "YUV420 round-trip ({x}, {y}): {px:?} != {expected:?}",
                );
            }
        }
        // Cropped YUV420 input selects the distinct inner 8x8 block; odd crop offset fails.
        let crop_size = Size {
            width: 8,
            height: 8,
        };
        let crop_len = PixelFormat::Rgb888.buffer_len(crop_size).unwrap();
        let dst_crop = &mut dst_back[..crop_len.next_multiple_of(SRAM_ALIGNMENT)];
        srm.run(
            Input {
                data: src_420,
                size,
                format: PixelFormat::Yuv420,
            },
            Output {
                data: dst_crop,
                size: crop_size,
                format: PixelFormat::Rgb888,
                offset: Offset::default(),
            },
            Config::default()
                .with_crop_offset(Offset { x: 4, y: 4 })
                .with_crop_size(crop_size)
                .with_input_yuv_range(ColorRange::Full)
                .with_input_yuv_standard(ColorStandard::Bt709),
        )
        .unwrap();
        for px in dst_crop[..crop_len].chunks_exact(3) {
            assert!(
                px[0].abs_diff(INNER[0]) <= 6
                    && px[1].abs_diff(INNER[1]) <= 6
                    && px[2].abs_diff(INNER[2]) <= 6,
                "YUV420 crop: {px:?}",
            );
        }
        assert_eq!(
            srm.run(
                Input {
                    data: src_420,
                    size,
                    format: PixelFormat::Yuv420,
                },
                Output {
                    data: dst_crop,
                    size: crop_size,
                    format: PixelFormat::Rgb888,
                    offset: Offset::default(),
                },
                Config::default()
                    .with_crop_offset(Offset { x: 3, y: 4 })
                    .with_crop_size(crop_size),
            ),
            Err(Error::InvalidSize),
        );
        assert_eq!(
            srm.run(
                Input {
                    data: src_420,
                    size: Size {
                        width: SIDE,
                        height: SIDE - 1,
                    },
                    format: PixelFormat::Yuv420,
                },
                Output {
                    data: dst_back,
                    size: Size {
                        width: SIDE,
                        height: SIDE - 1,
                    },
                    format: PixelFormat::Rgb888,
                    offset: Offset::default(),
                },
                Config::default(),
            ),
            Err(Error::InvalidSize),
        );

        // Exercise ESP32-P4 DIG-734 small trailing macroblock sizes (48-bit and 1536-bit tails).
        for tail_size in [
            Size {
                width: 66,
                height: 34,
            },
            Size {
                width: 64,
                height: 34,
            },
        ] {
            let src_len = PixelFormat::Rgb565.buffer_len(tail_size).unwrap();
            let dst_len = PixelFormat::Yuv420.buffer_len(tail_size).unwrap();
            let src = &mut ctx.source[..src_len];
            for px in src.chunks_exact_mut(2) {
                px.copy_from_slice(&0xf800u16.to_le_bytes());
            }
            let dst = &mut ctx.destination[..dst_len.next_multiple_of(SRAM_ALIGNMENT)];
            dst.fill(0);
            srm.run(
                Input {
                    data: src,
                    size: tail_size,
                    format: PixelFormat::Rgb565,
                },
                Output {
                    data: dst,
                    size: tail_size,
                    format: PixelFormat::Yuv420,
                    offset: Offset::default(),
                },
                Config::default(),
            )
            .unwrap();
            // Trailing 2x2 block bottom row [Cr, Y10, Y11] for RGB565 red (R=248, Limited BT.601).
            let [cr, y10, y11] = [dst[dst_len - 3], dst[dst_len - 2], dst[dst_len - 1]];
            assert!(
                cr.abs_diff(237) <= 4 && y10.abs_diff(80) <= 4 && y11.abs_diff(80) <= 4,
                "DIG-734 tail {tail_size:?}: Cr={cr}, Y=({y10}, {y11})",
            );
        }
    }

    #[test]
    fn test_srm_yuv444(mut ctx: Context) {
        const SIDE: usize = 16;
        const PIXELS: usize = SIDE * SIDE;
        let size = Size {
            width: SIDE,
            height: SIDE,
        };
        let mut srm = Srm::new(ctx.ppa.reborrow(), ctx.tx0.reborrow(), ctx.rx0.reborrow());

        // Solid red in limited-range BT.601 and BT.709 (V, U, Y byte order).
        for (standard, vuy) in [
            (ColorStandard::Bt601, [240, 90, 82]),
            (ColorStandard::Bt709, [240, 102, 63]),
        ] {
            let src_444 = &mut ctx.source[..PIXELS * 3];
            for px in src_444.chunks_exact_mut(3) {
                px.copy_from_slice(&vuy);
            }
            let dst_rgb = &mut ctx.destination[..PIXELS * 3];
            srm.run(
                Input {
                    data: src_444,
                    size,
                    format: PixelFormat::Yuv444,
                },
                Output {
                    data: dst_rgb,
                    size,
                    format: PixelFormat::Rgb888,
                    offset: Offset::default(),
                },
                Config::default().with_input_yuv_standard(standard),
            )
            .unwrap();
            for px in dst_rgb.chunks_exact(3) {
                assert!(
                    px[0] <= 4 && px[1] <= 4 && px[2] >= 250,
                    "YUV444 {standard:?} -> RGB888: {px:?}",
                );
            }
        }

        // Verify DMA2D TX CSC is cleared before a subsequent RGB888 transfer on the same channel.
        let src_rgb = &mut ctx.source[..PIXELS * 3];
        for px in src_rgb.chunks_exact_mut(3) {
            px.copy_from_slice(&[10, 120, 230]);
        }
        let dst_rgb = &mut ctx.destination[..PIXELS * 3];
        dst_rgb.fill(0);
        srm.run(
            Input {
                data: src_rgb,
                size,
                format: PixelFormat::Rgb888,
            },
            Output {
                data: dst_rgb,
                size,
                format: PixelFormat::Rgb888,
                offset: Offset::default(),
            },
            Config::default(),
        )
        .unwrap();
        assert_eq!(dst_rgb, src_rgb);

        // Yuv444 is input-only and limited-range only.
        assert_eq!(
            srm.run(
                Input {
                    data: src_rgb,
                    size,
                    format: PixelFormat::Rgb888,
                },
                Output {
                    data: dst_rgb,
                    size,
                    format: PixelFormat::Yuv444,
                    offset: Offset::default(),
                },
                Config::default(),
            ),
            Err(Error::InvalidConfig),
        );
        assert_eq!(
            srm.run(
                Input {
                    data: src_rgb,
                    size,
                    format: PixelFormat::Yuv444,
                },
                Output {
                    data: dst_rgb,
                    size,
                    format: PixelFormat::Rgb888,
                    offset: Offset::default(),
                },
                Config::default().with_input_yuv_range(ColorRange::Full),
            ),
            Err(Error::InvalidConfig),
        );
    }

    #[test]
    fn test_fill(mut ctx: Context) {
        let mut fill = Fill::new(ctx.ppa.reborrow(), ctx.rx0.reborrow());
        let canvas = Size {
            width: 32,
            height: 24,
        };
        let offset = Offset { x: 6, y: 5 };
        let fill_size = Size {
            width: 14,
            height: 11,
        };
        let check_fill = |fill: &mut Fill<'_, Blocking>,
                          dst: &mut [u8],
                          color: FillColor,
                          expected: &[u8],
                          step_x: usize| {
            let bytes_per_pixel = expected.len() / step_x;
            dst.fill(0xa5);
            fill.run(
                FillOutput {
                    data: dst,
                    size: canvas,
                    offset,
                    fill_size,
                },
                color,
            )
            .unwrap();
            for y in 0..canvas.height {
                for x in (0..canvas.width).step_by(step_x) {
                    let idx = (y * canvas.width + x) * bytes_per_pixel;
                    let inside = (offset.x..offset.x + fill_size.width).contains(&x)
                        && (offset.y..offset.y + fill_size.height).contains(&y);
                    if inside {
                        assert_eq!(
                            &dst[idx..idx + expected.len()],
                            expected,
                            "{color:?} ({x}, {y})",
                        );
                    } else {
                        assert!(
                            dst[idx..idx + expected.len()].iter().all(|&b| b == 0xa5),
                            "{color:?} ({x}, {y})",
                        );
                    }
                }
            }
        };

        let uyvy = FillColor::Uyvy422 {
            y: 82,
            u: 90,
            v: 240,
        };
        for (color, expected, step_x) in [
            (
                FillColor::Argb8888 {
                    a: 0x80,
                    r: 0x12,
                    g: 0x34,
                    b: 0x56,
                },
                &[0x56, 0x34, 0x12, 0x80][..],
                1,
            ),
            (
                FillColor::Rgb888 {
                    r: 0xab,
                    g: 0xcd,
                    b: 0xef,
                },
                &[0xef, 0xcd, 0xab][..],
                1,
            ),
            (FillColor::Rgb565(0x1234), &[0x34, 0x12][..], 1),
            (uyvy, &[90, 82, 240, 82][..], 2),
            (FillColor::Gray8(0x5c), &[0x5c][..], 1),
        ] {
            let len = color.buffer_len(canvas).unwrap();
            assert_eq!(
                len,
                canvas.width * canvas.height * (expected.len() / step_x)
            );
            let dst = &mut ctx.destination[..len.next_multiple_of(SRAM_ALIGNMENT)];
            check_fill(&mut fill, dst, color, expected, step_x);
        }

        // Verify 32-bit buffer_len overflow avoidance and alignment rejection.
        assert_eq!(
            FillColor::Argb8888 {
                a: 0,
                r: 0,
                g: 0,
                b: 0,
            }
            .buffer_len(Size {
                width: 0x3fff,
                height: 0x3fff,
            }),
            Some(0x3fff * 0x3fff * 4),
        );
        assert_eq!(
            uyvy.buffer_len(Size {
                width: 3,
                height: 2,
            }),
            None,
        );

        // Reinitialize Fill on a different RX channel and target PSRAM to verify trigger handoff,
        // non-zero RX channel indexing, and PSRAM cache sync.
        drop(fill);
        let mut fill = Fill::new(ctx.ppa.reborrow(), ctx.rx2.reborrow());
        const PSRAM_FILL_BYTES: usize = 32 * 24 * 2;
        let mut psram = Box::new_in(Buffer([0xa5u8; PSRAM_FILL_BYTES]), ExternalMemory);
        check_fill(
            &mut fill,
            &mut psram.0,
            FillColor::Rgb565(0xf800),
            &[0x00, 0xf8],
            1,
        );

        // Representative validation errors (shared validators are exhaustively tested above).
        assert_eq!(
            fill.run(
                FillOutput {
                    data: &mut psram.0[1..],
                    size: Size {
                        width: 16,
                        height: 16,
                    },
                    offset: Offset::default(),
                    fill_size: Size {
                        width: 16,
                        height: 16,
                    },
                },
                FillColor::Rgb565(0xf800),
            ),
            Err(Error::UnalignedBuffer),
        );
        let dst_len = uyvy
            .buffer_len(canvas)
            .unwrap()
            .next_multiple_of(SRAM_ALIGNMENT);
        let dst = &mut ctx.destination[..dst_len];
        for (offset, fill_size, color) in [
            (
                Offset { x: 1, y: 0 },
                Size {
                    width: 4,
                    height: 4,
                },
                uyvy,
            ),
            (
                Offset { x: 30, y: 0 },
                Size {
                    width: 4,
                    height: 4,
                },
                FillColor::Gray8(1),
            ),
        ] {
            assert_eq!(
                fill.run(
                    FillOutput {
                        data: dst,
                        size: canvas,
                        offset,
                        fill_size,
                    },
                    color,
                ),
                Err(Error::InvalidSize),
            );
        }
    }

    #[test]
    fn test_blend_rgb_and_options(mut ctx: Context) {
        let mut blend = Blend::new(
            ctx.ppa.reborrow(),
            ctx.tx0.reborrow(),
            ctx.tx1.reborrow(),
            ctx.rx0.reborrow(),
        );
        let region = Size {
            width: 12,
            height: 10,
        };
        let layer_size = Size {
            width: 16,
            height: 12,
        };
        let canvas = Size {
            width: 24,
            height: 20,
        };
        let bg_offset = Offset { x: 2, y: 1 };
        let fg_offset = Offset { x: 3, y: 2 };
        let out_offset = Offset { x: 5, y: 4 };

        let layer_bytes = layer_size.width * layer_size.height * 4;
        let (bg_buf, rest) = ctx.source.split_at_mut(layer_bytes);
        let fg_buf = &mut rest[..layer_bytes];
        // Fill full layers with sentinel and populate only the selected BG/FG sub-rectangles.
        bg_buf.fill(0x33);
        fg_buf.fill(0x77);
        for y in 0..region.height {
            for x in 0..region.width {
                let bg_idx = ((bg_offset.y + y) * layer_size.width + bg_offset.x + x) * 4;
                let fg_idx = ((fg_offset.y + y) * layer_size.width + fg_offset.x + x) * 4;
                // BG = blue with A=0 (requires BG alpha update to become opaque);
                // FG = red with A=192 (non-symmetric so Invert differs from Preserve).
                bg_buf[bg_idx..bg_idx + 4].copy_from_slice(&[200, 0, 0, 0]);
                fg_buf[fg_idx..fg_idx + 4].copy_from_slice(&[0, 0, 200, 192]);
            }
        }

        let out_bytes = (canvas.width * canvas.height * 4).next_multiple_of(SRAM_ALIGNMENT);
        let dst = &mut ctx.destination[..out_bytes];

        // 1. Sub-rectangle offsets on BG, FG, and Output with all AlphaUpdate modes.
        for (bg_alpha, fg_alpha, expected_b, expected_r) in [
            (
                AlphaUpdate::Replace(255),
                AlphaUpdate::Preserve,
                50u8,
                150u8,
            ),
            (
                AlphaUpdate::Replace(255),
                AlphaUpdate::Replace(64),
                150u8,
                50u8,
            ),
            (
                AlphaUpdate::Replace(255),
                AlphaUpdate::Scale(128),
                125u8,
                75u8,
            ),
            (AlphaUpdate::Invert, AlphaUpdate::Invert, 150u8, 50u8),
        ] {
            dst.fill(0xa5);
            blend
                .run(
                    Background {
                        data: bg_buf,
                        size: layer_size,
                        format: BackgroundFormat::Argb8888,
                        offset: bg_offset,
                    },
                    Foreground {
                        data: fg_buf,
                        size: layer_size,
                        format: ForegroundFormat::Argb8888,
                        offset: fg_offset,
                    },
                    BlendOutput {
                        data: dst,
                        size: canvas,
                        format: BlendOutputFormat::Argb8888,
                        offset: out_offset,
                    },
                    region,
                    BlendConfig::default()
                        .with_background_alpha_update(bg_alpha)
                        .with_foreground_alpha_update(fg_alpha),
                )
                .unwrap();

            for y in 0..canvas.height {
                for x in 0..canvas.width {
                    let idx = (y * canvas.width + x) * 4;
                    let inside = (out_offset.x..out_offset.x + region.width).contains(&x)
                        && (out_offset.y..out_offset.y + region.height).contains(&y);
                    let px = &dst[idx..idx + 4];
                    if inside {
                        assert!(
                            px[0].abs_diff(expected_b) <= 2
                                && px[1] == 0
                                && px[2].abs_diff(expected_r) <= 2
                                && px[3] == 255,
                            "({bg_alpha:?}, {fg_alpha:?}) ({x}, {y}): {px:?}",
                        );
                    } else {
                        assert_eq!(px, &[0xa5; 4], "guard ({x}, {y})");
                    }
                }
            }
        }

        // 2. BG RGB565 byte_swap + FG RGB888 rgb_swap -> RGB888 output.
        let small = Size {
            width: 8,
            height: 8,
        };
        let pixels = small.width * small.height;
        let (bg_565, rest) = ctx.source.split_at_mut(pixels * 2);
        let fg_888 = &mut rest[..pixels * 3];
        // Big-endian RGB565 blue (0x001f -> [0x00, 0x1f]).
        bg_565.as_chunks_mut::<2>().0.fill(0x001fu16.to_be_bytes());
        // RGB888 with B=200, G=0, R=0; rgb_swap turns it into B=0, G=0, R=200.
        fg_888.as_chunks_mut::<3>().0.fill([200, 0, 0]);
        let rgb_dst = &mut ctx.destination[..(pixels * 3).next_multiple_of(SRAM_ALIGNMENT)];
        rgb_dst.fill(0xa5);
        blend
            .run(
                Background {
                    data: bg_565,
                    size: small,
                    format: BackgroundFormat::Rgb565,
                    offset: Offset::default(),
                },
                Foreground {
                    data: fg_888,
                    size: small,
                    format: ForegroundFormat::Rgb888,
                    offset: Offset::default(),
                },
                BlendOutput {
                    data: rgb_dst,
                    size: small,
                    format: BlendOutputFormat::Rgb888,
                    offset: Offset::default(),
                },
                small,
                BlendConfig::default()
                    .with_background_byte_swap(true)
                    .with_foreground_rgb_swap(true)
                    .with_foreground_alpha_update(AlphaUpdate::Replace(128)),
            )
            .unwrap();
        for (i, px) in rgb_dst[..pixels * 3].as_chunks::<3>().0.iter().enumerate() {
            // RGB565 blue 0x001f expands to B=248; 50% blend with R=200 => B≈124, G=0, R≈100.
            assert!(
                px[0].abs_diff(124) <= 3 && px[1] == 0 && px[2].abs_diff(100) <= 2,
                "swap blend pixel {i}: {px:?}",
            );
        }

        // 3. Reinitialize Blend with swapped TX channels and RX CH2 targeting PSRAM: BG RGB888
        //    rgb_swap + FG RGB565 byte_swap (50% alpha) -> PSRAM RGB565.
        drop(blend);
        let mut blend = Blend::new(
            ctx.ppa.reborrow(),
            ctx.tx1.reborrow(),
            ctx.tx0.reborrow(),
            ctx.rx2.reborrow(),
        );
        const PSRAM_SIZE: Size = Size {
            width: 16,
            height: 16,
        };
        const PSRAM_PIXELS: usize = PSRAM_SIZE.width * PSRAM_SIZE.height;
        const PSRAM_OUT_BYTES: usize = PSRAM_PIXELS * 2;
        let (bg_888, rest) = ctx.source.split_at_mut(PSRAM_PIXELS * 3);
        let fg_565 = &mut rest[..PSRAM_PIXELS * 2];
        // RGB888 red [0, 0, 248]; background_rgb_swap turns it into blue [248, 0, 0].
        bg_888.as_chunks_mut::<3>().0.fill([0, 0, 248]);
        // Big-endian RGB565 red (0xf800 -> [0xf8, 0x00]); foreground_byte_swap restores red.
        fg_565.as_chunks_mut::<2>().0.fill(0xf800u16.to_be_bytes());
        let mut psram = Box::new_in(Buffer([0xa5u8; PSRAM_OUT_BYTES]), ExternalMemory);
        let psram_off = Offset { x: 4, y: 4 };
        let psram_reg = Size {
            width: 8,
            height: 8,
        };
        blend
            .run(
                Background {
                    data: bg_888,
                    size: PSRAM_SIZE,
                    format: BackgroundFormat::Rgb888,
                    offset: Offset::default(),
                },
                Foreground {
                    data: fg_565,
                    size: PSRAM_SIZE,
                    format: ForegroundFormat::Rgb565,
                    offset: Offset::default(),
                },
                BlendOutput {
                    data: &mut psram.0,
                    size: PSRAM_SIZE,
                    format: BlendOutputFormat::Rgb565,
                    offset: psram_off,
                },
                psram_reg,
                BlendConfig::default()
                    .with_background_rgb_swap(true)
                    .with_foreground_byte_swap(true)
                    .with_foreground_alpha_update(AlphaUpdate::Replace(128)),
            )
            .unwrap();
        for y in 0..PSRAM_SIZE.height {
            for x in 0..PSRAM_SIZE.width {
                let idx = (y * PSRAM_SIZE.width + x) * 2;
                let inside = (psram_off.x..psram_off.x + psram_reg.width).contains(&x)
                    && (psram_off.y..psram_off.y + psram_reg.height).contains(&y);
                let bytes = [psram.0[idx], psram.0[idx + 1]];
                if inside {
                    let px = u16::from_le_bytes(bytes);
                    let r5 = (px >> 11) & 0x1f;
                    let g6 = (px >> 5) & 0x3f;
                    let b5 = px & 0x1f;
                    assert!(
                        r5.abs_diff(15) <= 1 && g6 == 0 && b5.abs_diff(15) <= 1,
                        "psram ({x}, {y}): {px:#06x}",
                    );
                } else {
                    assert_eq!(bytes, [0xa5, 0xa5], "psram guard ({x}, {y})");
                }
            }
        }
        assert_eq!(
            blend.run(
                Background {
                    data: bg_888,
                    size: PSRAM_SIZE,
                    format: BackgroundFormat::Rgb888,
                    offset: Offset::default(),
                },
                Foreground {
                    data: fg_565,
                    size: PSRAM_SIZE,
                    format: ForegroundFormat::Rgb565,
                    offset: Offset::default(),
                },
                BlendOutput {
                    data: &mut psram.0[1..],
                    size: small,
                    format: BlendOutputFormat::Rgb565,
                    offset: Offset::default(),
                },
                small,
                BlendConfig::default(),
            ),
            Err(Error::UnalignedBuffer),
        );
    }

    #[test]
    fn test_blend_yuv_gray_and_errors(mut ctx: Context) {
        let mut blend = Blend::new(
            ctx.ppa.reborrow(),
            ctx.tx0.reborrow(),
            ctx.tx1.reborrow(),
            ctx.rx0.reborrow(),
        );
        let size = Size {
            width: 16,
            height: 8,
        };
        let pixels = size.width * size.height;
        let run_full = |blend: &mut Blend<'_, Blocking>,
                        bg: (&[u8], BackgroundFormat),
                        fg: (&[u8], ForegroundFormat),
                        out: (&mut [u8], BlendOutputFormat),
                        config: BlendConfig| {
            blend.run(
                Background {
                    data: bg.0,
                    size,
                    format: bg.1,
                    offset: Offset::default(),
                },
                Foreground {
                    data: fg.0,
                    size,
                    format: fg.1,
                    offset: Offset::default(),
                },
                BlendOutput {
                    data: out.0,
                    size,
                    format: out.1,
                    offset: Offset::default(),
                },
                size,
                config,
            )
        };

        // 1. All four BG YUV422 pack orders (BT.601 limited red: Y=82, U=90, V=240) with
        //    transparent FG -> RGB888 output.
        let (bg_yuv, rest) = ctx.source.split_at_mut(pixels * 2);
        let fg_rgb = &mut rest[..pixels * 3];
        fg_rgb.fill(0);
        let dst_rgb = &mut ctx.destination[..(pixels * 3).next_multiple_of(SRAM_ALIGNMENT)];
        for (format, pair) in [
            (BackgroundFormat::Uyvy422, [90u8, 82, 240, 82]),
            (BackgroundFormat::Vyuy422, [240, 82, 90, 82]),
            (BackgroundFormat::Yuyv422, [82, 90, 82, 240]),
            (BackgroundFormat::Yvyu422, [82, 240, 82, 90]),
        ] {
            bg_yuv.as_chunks_mut::<4>().0.fill(pair);
            dst_rgb.fill(0xa5);
            run_full(
                &mut blend,
                (bg_yuv, format),
                (fg_rgb, ForegroundFormat::Rgb888),
                (dst_rgb, BlendOutputFormat::Rgb888),
                BlendConfig::default().with_foreground_alpha_update(AlphaUpdate::Replace(0)),
            )
            .unwrap();
            for (i, px) in dst_rgb[..pixels * 3].as_chunks::<3>().0.iter().enumerate() {
                assert!(
                    px[0] <= 4 && px[1] <= 4 && px[2] >= 250,
                    "{format:?} pixel {i}: {px:?}",
                );
            }
        }

        // 2. BG YUV420 (BT.709 full red) with 0-alpha FG -> YUV420 and UYVY422 outputs.
        let yuv420_bytes = BackgroundFormat::Yuv420.buffer_len(size).unwrap();
        assert_eq!(yuv420_bytes, pixels * 3 / 2);
        assert_eq!(
            BlendOutputFormat::Yuv420.buffer_len(Size {
                width: 2,
                height: 3,
            }),
            None,
        );
        let (bg_420, rest) = ctx.source.split_at_mut(yuv420_bytes);
        let fg_420 = &mut rest[..pixels * 3];
        fg_420.fill(0);
        // Full-range BT.709 pure red: Y≈54, U≈99, V≈255 (2x2 block: row0=[U,Y,Y], row1=[V,Y,Y]).
        for row_pair in 0..size.height / 2 {
            let r0 = (row_pair * 2) * (size.width * 3 / 2);
            let r1 = (row_pair * 2 + 1) * (size.width * 3 / 2);
            for col_pair in 0..size.width / 2 {
                let c = col_pair * 3;
                bg_420[r0 + c..r0 + c + 3].copy_from_slice(&[99, 54, 54]);
                bg_420[r1 + c..r1 + c + 3].copy_from_slice(&[255, 54, 54]);
            }
        }
        let bt709_full = BlendConfig::default()
            .with_background_yuv_range(ColorRange::Full)
            .with_background_yuv_standard(ColorStandard::Bt709)
            .with_output_yuv_range(ColorRange::Full)
            .with_output_yuv_standard(ColorStandard::Bt709)
            .with_foreground_alpha_update(AlphaUpdate::Replace(0));
        let dst_420 = &mut ctx.destination[..yuv420_bytes.next_multiple_of(SRAM_ALIGNMENT)];
        dst_420.fill(0xa5);
        run_full(
            &mut blend,
            (bg_420, BackgroundFormat::Yuv420),
            (fg_420, ForegroundFormat::Rgb888),
            (dst_420, BlendOutputFormat::Yuv420),
            bt709_full,
        )
        .unwrap();
        for (i, (&actual, &expected)) in dst_420[..yuv420_bytes]
            .iter()
            .zip(bg_420.iter())
            .enumerate()
        {
            assert!(
                actual.abs_diff(expected) <= 4,
                "yuv420 round-trip byte {i}: actual={actual}, expected={expected}",
            );
        }

        // Odd YUV420 offset rejected.
        assert_eq!(
            blend.run(
                Background {
                    data: bg_420,
                    size,
                    format: BackgroundFormat::Yuv420,
                    offset: Offset { x: 1, y: 0 },
                },
                Foreground {
                    data: fg_420,
                    size,
                    format: ForegroundFormat::Rgb888,
                    offset: Offset::default(),
                },
                BlendOutput {
                    data: dst_420,
                    size,
                    format: BlendOutputFormat::Yuv420,
                    offset: Offset::default(),
                },
                Size {
                    width: 4,
                    height: 4,
                },
                bt709_full,
            ),
            Err(Error::InvalidSize),
        );

        let dst_422 = &mut ctx.destination[..(pixels * 2).next_multiple_of(SRAM_ALIGNMENT)];
        dst_422.fill(0xa5);
        run_full(
            &mut blend,
            (bg_420, BackgroundFormat::Yuv420),
            (fg_420, ForegroundFormat::Rgb888),
            (dst_422, BlendOutputFormat::Uyvy422),
            bt709_full,
        )
        .unwrap();
        for (i, chunk) in dst_422[..pixels * 2].as_chunks::<4>().0.iter().enumerate() {
            for (byte, (&actual, expected)) in chunk.iter().zip([99u8, 54, 255, 54]).enumerate() {
                assert!(
                    actual.abs_diff(expected) <= 4,
                    "uyvy422 pair {i} byte {byte}: actual={actual}, expected={expected}",
                );
            }
        }

        // 3. BG Gray8 + FG RGB888 -> Gray8 with custom Rgb2Gray weights (red-only).
        let (bg_gray, rest) = ctx.source.split_at_mut(pixels);
        let fg_gray_rgb = &mut rest[..pixels * 3];
        bg_gray.fill(40);
        fg_gray_rgb.as_chunks_mut::<3>().0.fill([10, 20, 200]); // B=10, G=20, R=200
        let dst_gray = &mut ctx.destination[..pixels.next_multiple_of(SRAM_ALIGNMENT)];
        dst_gray.fill(0xa5);
        run_full(
            &mut blend,
            (bg_gray, BackgroundFormat::Gray8),
            (fg_gray_rgb, ForegroundFormat::Rgb888),
            (dst_gray, BlendOutputFormat::Gray8),
            BlendConfig::default()
                .with_foreground_alpha_update(AlphaUpdate::Replace(128))
                .with_rgb2gray(Rgb2Gray { r: 255, g: 1, b: 0 }),
        )
        .unwrap();
        // 50% blend of BG gray=40 and FG R=200 => R≈120, G≈30 => (255*120 + 1*30) >> 8 ≈ 119.
        for (i, &actual) in dst_gray[..pixels].iter().enumerate() {
            assert!(
                actual.abs_diff(119) <= 3,
                "gray8 pixel {i}: actual={actual}"
            );
        }

        // 4. Blend-specific config validation errors (shared validators are tested above).
        for bad_config in [
            BlendConfig::default().with_rgb2gray(Rgb2Gray {
                r: 100,
                g: 100,
                b: 100,
            }),
            BlendConfig::default().with_background_byte_swap(true),
            BlendConfig::default().with_background_rgb_swap(true),
            BlendConfig::default().with_foreground_byte_swap(true),
        ] {
            assert_eq!(
                run_full(
                    &mut blend,
                    (bg_gray, BackgroundFormat::Gray8),
                    (fg_gray_rgb, ForegroundFormat::Rgb888),
                    (dst_gray, BlendOutputFormat::Gray8),
                    bad_config,
                ),
                Err(Error::InvalidConfig),
            );
        }
    }

    #[test]
    fn test_blend_masks_clut_and_color_key(mut ctx: Context) {
        let mut blend = Blend::new(
            ctx.ppa.reborrow(),
            ctx.tx0.reborrow(),
            ctx.tx1.reborrow(),
            ctx.rx0.reborrow(),
        );
        let size = Size {
            width: 16,
            height: 8,
        };
        let pixels = size.width * size.height;
        let run_full = |blend: &mut Blend<'_, Blocking>,
                        bg: (&[u8], BackgroundFormat),
                        fg: (&[u8], ForegroundFormat),
                        out: (&mut [u8], BlendOutputFormat),
                        config: BlendConfig| {
            blend.run(
                Background {
                    data: bg.0,
                    size,
                    format: bg.1,
                    offset: Offset::default(),
                },
                Foreground {
                    data: fg.0,
                    size,
                    format: fg.1,
                    offset: Offset::default(),
                },
                BlendOutput {
                    data: out.0,
                    size,
                    format: out.1,
                    offset: Offset::default(),
                },
                size,
                config,
            )
        };

        // 1. A8 and A4 alpha masks with fixed foreground RGB over RGB888 background.
        let (bg_rgb, rest) = ctx.source.split_at_mut(pixels * 3);
        let fg_a8 = &mut rest[..pixels];
        bg_rgb.as_chunks_mut::<3>().0.fill([200, 0, 0]); // B=200, G=0, R=0
        for (i, alpha) in fg_a8.iter_mut().enumerate() {
            *alpha = if i % 2 == 0 { 255 } else { 0 };
        }
        let dst_rgb = &mut ctx.destination[..(pixels * 3).next_multiple_of(SRAM_ALIGNMENT)];
        let fixed_rgb = Rgb {
            r: 240,
            g: 120,
            b: 0,
        };
        dst_rgb.fill(0xa5);
        run_full(
            &mut blend,
            (bg_rgb, BackgroundFormat::Rgb888),
            (fg_a8, ForegroundFormat::A8),
            (dst_rgb, BlendOutputFormat::Rgb888),
            BlendConfig::default().with_foreground_fixed_rgb(fixed_rgb),
        )
        .unwrap();
        for (i, px) in dst_rgb[..pixels * 3].as_chunks::<3>().0.iter().enumerate() {
            let expected = if i % 2 == 0 {
                [0, 120, 240]
            } else {
                [200, 0, 0]
            };
            assert_eq!(px, &expected, "A8 pixel {i}: {px:?}");
        }

        // A4: two 4-bit alpha values per byte (even pixel in low nibble, odd in high nibble),
        // expanded to 8-bit by zero-filling the low 4 bits (0xf -> 240, 0x0 -> 0).
        let fg_a4 = &mut rest[..pixels / 2];
        fg_a4.fill(0x0f);
        dst_rgb.fill(0xa5);
        run_full(
            &mut blend,
            (bg_rgb, BackgroundFormat::Rgb888),
            (fg_a4, ForegroundFormat::A4),
            (dst_rgb, BlendOutputFormat::Rgb888),
            BlendConfig::default().with_foreground_fixed_rgb(fixed_rgb),
        )
        .unwrap();
        for (i, px) in dst_rgb[..pixels * 3].as_chunks::<3>().0.iter().enumerate() {
            // Even pixel: alpha 0xf -> 240 blends BG [200, 0, 0] and FG [0, 120, 240] to
            // [12, 112, 225]. Odd pixel: alpha 0 keeps BG [200, 0, 0].
            let expected = if i % 2 == 0 {
                [12, 112, 225]
            } else {
                [200, 0, 0]
            };
            assert!(
                px[0].abs_diff(expected[0]) <= 2
                    && px[1].abs_diff(expected[1]) <= 2
                    && px[2].abs_diff(expected[2]) <= 2,
                "A4 pixel {i}: {px:?} (expected {expected:?})",
            );
        }
        assert_eq!(
            ForegroundFormat::A4.buffer_len(Size {
                width: 3,
                height: 2,
            }),
            None,
        );
        assert_eq!(
            blend.run(
                Background {
                    data: bg_rgb,
                    size,
                    format: BackgroundFormat::Rgb888,
                    offset: Offset::default(),
                },
                Foreground {
                    data: fg_a4,
                    size,
                    format: ForegroundFormat::A4,
                    offset: Offset { x: 1, y: 0 },
                },
                BlendOutput {
                    data: dst_rgb,
                    size,
                    format: BlendOutputFormat::Rgb888,
                    offset: Offset::default(),
                },
                Size {
                    width: 4,
                    height: 4,
                },
                BlendConfig::default(),
            ),
            Err(Error::InvalidSize),
        );

        // 2. L4/L8 CLUTs: validation, loading, persistence across runs, tail zeroing, and clear.
        let dst_argb = &mut ctx.destination[..(pixels * 4).next_multiple_of(SRAM_ALIGNMENT)];
        let (bg_l4, rest) = ctx.source.split_at_mut(pixels / 2);
        let fg_l8 = &mut rest[..pixels];
        bg_l4.fill(0x21); // even pixel = index 1 (low nibble), odd pixel = index 2 (high nibble)
        for (i, idx) in fg_l8.iter_mut().enumerate() {
            // Expose both low (i % 4 == 0) and high (i % 4 == 1) BG nibbles through transparent FG.
            *idx = if i % 4 < 2 { 3 } else { 2 };
        }

        // Unloaded CLUTs and out-of-range CLUT lengths rejected.
        assert_eq!(blend.set_background_clut(&[]), Err(Error::InvalidConfig));
        assert_eq!(
            blend.set_foreground_clut(&[Argb::default(); 257]),
            Err(Error::InvalidConfig),
        );
        assert_eq!(
            run_full(
                &mut blend,
                (bg_l4, BackgroundFormat::L4),
                (fg_l8, ForegroundFormat::L8),
                (dst_argb, BlendOutputFormat::Argb8888),
                BlendConfig::default(),
            ),
            Err(Error::InvalidConfig),
        );

        let bg_palette = [
            Argb::default(),
            Argb {
                a: 0xff,
                r: 0x10,
                g: 0x20,
                b: 0x30,
            },
            Argb {
                a: 0xff,
                r: 0x70,
                g: 0x80,
                b: 0x90,
            },
        ];
        let fg_palette = [
            Argb::default(),
            Argb::default(),
            Argb {
                a: 0xff,
                r: 0xaa,
                g: 0xbb,
                b: 0xcc,
            },
            Argb::default(), // transparent
        ];
        blend.set_background_clut(&bg_palette).unwrap();
        // FG CLUT is still unloaded while BG CLUT is loaded.
        assert_eq!(
            run_full(
                &mut blend,
                (bg_l4, BackgroundFormat::L4),
                (fg_l8, ForegroundFormat::L8),
                (dst_argb, BlendOutputFormat::Argb8888),
                BlendConfig::default(),
            ),
            Err(Error::InvalidConfig),
        );
        blend.set_foreground_clut(&fg_palette).unwrap();

        dst_argb.fill(0xa5);
        run_full(
            &mut blend,
            (bg_l4, BackgroundFormat::L4),
            (fg_l8, ForegroundFormat::L8),
            (dst_argb, BlendOutputFormat::Argb8888),
            BlendConfig::default(),
        )
        .unwrap();
        for (i, px) in dst_argb[..pixels * 4].as_chunks::<4>().0.iter().enumerate() {
            let expected = match i % 4 {
                0 => [0x30, 0x20, 0x10, 0xff], // BG low nibble (index 1)
                1 => [0x90, 0x80, 0x70, 0xff], // BG high nibble (index 2)
                _ => [0xcc, 0xbb, 0xaa, 0xff], // opaque FG index 2
            };
            assert_eq!(px, &expected, "CLUT run 1 pixel {i}: {px:?}");
        }

        // Second run without reloading CLUTs verifies palette persistence and L4 low/high nibbles
        // with L8 BG + L4 FG.
        let (bg_l8, rest) = ctx.source.split_at_mut(pixels);
        let fg_l4 = &mut rest[..pixels / 2];
        bg_l8.fill(1);
        fg_l4.fill(0x32); // even=2 (opaque), odd=3 (transparent)
        dst_argb.fill(0xa5);
        run_full(
            &mut blend,
            (bg_l8, BackgroundFormat::L8),
            (fg_l4, ForegroundFormat::L4),
            (dst_argb, BlendOutputFormat::Argb8888),
            BlendConfig::default(),
        )
        .unwrap();
        for (i, px) in dst_argb[..pixels * 4].as_chunks::<4>().0.iter().enumerate() {
            let expected = if i % 2 == 0 {
                [0xcc, 0xbb, 0xaa, 0xff]
            } else {
                [0x30, 0x20, 0x10, 0xff]
            };
            assert_eq!(px, &expected, "CLUT run 2 pixel {i}: {px:?}");
        }

        // Overwriting BG CLUT with a shorter slice clears stale trailing entries (index 2 -> 0).
        blend.set_background_clut(&bg_palette[..2]).unwrap();
        bg_l8.fill(2);
        fg_l4.fill(0x33); // all transparent
        dst_argb.fill(0xa5);
        run_full(
            &mut blend,
            (bg_l8, BackgroundFormat::L8),
            (fg_l4, ForegroundFormat::L4),
            (dst_argb, BlendOutputFormat::Argb8888),
            BlendConfig::default(),
        )
        .unwrap();
        for (i, px) in dst_argb[..pixels * 4].as_chunks::<4>().0.iter().enumerate() {
            assert_eq!(px, &[0, 0, 0, 0], "CLUT zeroed tail pixel {i}: {px:?}");
        }

        // Clearing CLUTs invalidates subsequent indexed runs, and swaps remain rejected.
        assert_eq!(
            run_full(
                &mut blend,
                (bg_l8, BackgroundFormat::L8),
                (fg_l4, ForegroundFormat::L4),
                (dst_argb, BlendOutputFormat::Argb8888),
                BlendConfig::default().with_background_rgb_swap(true),
            ),
            Err(Error::InvalidConfig),
        );
        // Clearing only FG leaves BG CLUT loaded; clearing both rejects indexed BG too.
        blend.clear_foreground_clut();
        bg_l8.fill(1);
        run_full(
            &mut blend,
            (bg_l8, BackgroundFormat::L8),
            (fg_l4, ForegroundFormat::A4),
            (dst_argb, BlendOutputFormat::Argb8888),
            BlendConfig::default().with_foreground_alpha_update(AlphaUpdate::Replace(0)),
        )
        .unwrap();
        assert_eq!(&dst_argb[..4], &[0x30, 0x20, 0x10, 0xff]);
        assert_eq!(
            run_full(
                &mut blend,
                (bg_l8, BackgroundFormat::L8),
                (fg_l4, ForegroundFormat::L4),
                (dst_argb, BlendOutputFormat::Argb8888),
                BlendConfig::default(),
            ),
            Err(Error::InvalidConfig),
        );
        blend.clear_background_clut();
        assert_eq!(
            run_full(
                &mut blend,
                (bg_l8, BackgroundFormat::L8),
                (fg_l4, ForegroundFormat::A4),
                (dst_argb, BlendOutputFormat::Argb8888),
                BlendConfig::default(),
            ),
            Err(Error::InvalidConfig),
        );

        // 3. Color keying: all four match cases, both ColorKeyMatchOutput modes, and next-run
        //    reset.
        let (bg_ck, rest) = ctx.source.split_at_mut(pixels * 3);
        let fg_ck = &mut rest[..pixels * 3];
        let bg_key = [250u8, 0, 0]; // B=250 (in BG range)
        let bg_other = [20u8, 40, 60];
        let fg_key = [0u8, 250, 0]; // G=250 (in FG range)
        let fg_other = [0u8, 0, 200]; // R=200
        for (i, (bg_px, fg_px)) in bg_ck
            .as_chunks_mut::<3>()
            .0
            .iter_mut()
            .zip(fg_ck.as_chunks_mut::<3>().0.iter_mut())
            .enumerate()
        {
            match i % 4 {
                0 => {
                    *bg_px = bg_other;
                    *fg_px = fg_other;
                }
                1 => {
                    *bg_px = bg_other;
                    *fg_px = fg_key;
                }
                2 => {
                    *bg_px = bg_key;
                    *fg_px = fg_other;
                }
                _ => {
                    *bg_px = bg_key;
                    *fg_px = fg_key;
                }
            }
        }
        let default_color = Rgb {
            r: 12,
            g: 34,
            b: 56,
        };
        let ck_base = ColorKey::default()
            .with_background_range(ColorKeyRange {
                low: Rgb { r: 0, g: 0, b: 245 },
                high: Rgb { r: 5, g: 5, b: 255 },
            })
            .with_foreground_range(ColorKeyRange {
                low: Rgb { r: 0, g: 245, b: 0 },
                high: Rgb { r: 5, g: 255, b: 5 },
            })
            .with_default_color(default_color);
        let dst_ck = &mut ctx.destination[..(pixels * 3).next_multiple_of(SRAM_ALIGNMENT)];
        for mode in [
            ColorKeyMatchOutput::Background,
            ColorKeyMatchOutput::Foreground,
        ] {
            dst_ck.fill(0xa5);
            run_full(
                &mut blend,
                (bg_ck, BackgroundFormat::Rgb888),
                (fg_ck, ForegroundFormat::Rgb888),
                (dst_ck, BlendOutputFormat::Rgb888),
                BlendConfig::default()
                    .with_foreground_alpha_update(AlphaUpdate::Replace(128))
                    .with_color_key(ck_base.with_background_match_output(mode)),
            )
            .unwrap();
            for (i, px) in dst_ck[..pixels * 3].as_chunks::<3>().0.iter().enumerate() {
                match i % 4 {
                    0 => {
                        // Neither matches: ~50% blend of bg_other [20, 40, 60] and fg_other [0, 0,
                        // 200].
                        assert!(
                            px[0].abs_diff(10) <= 2
                                && px[1].abs_diff(20) <= 2
                                && px[2].abs_diff(130) <= 2,
                            "ck {mode:?} blend pixel {i}: {px:?}",
                        );
                    }
                    1 => assert_eq!(px, &bg_other, "ck {mode:?} fg-match pixel {i}"),
                    2 => {
                        let expected = match mode {
                            ColorKeyMatchOutput::Background => bg_key,
                            ColorKeyMatchOutput::Foreground => fg_other,
                            _ => unreachable!(),
                        };
                        assert_eq!(px, &expected, "ck {mode:?} bg-match pixel {i}");
                    }
                    _ => assert_eq!(px, &[56, 34, 12], "ck {mode:?} both-match pixel {i}"),
                }
            }
        }

        // FG-only color keying (background_range = None) treats all BG pixels as non-matching.
        dst_ck.fill(0xa5);
        run_full(
            &mut blend,
            (bg_ck, BackgroundFormat::Rgb888),
            (fg_ck, ForegroundFormat::Rgb888),
            (dst_ck, BlendOutputFormat::Rgb888),
            BlendConfig::default().with_color_key(ColorKey::default().with_foreground_range(
                ColorKeyRange {
                    low: Rgb { r: 0, g: 245, b: 0 },
                    high: Rgb { r: 5, g: 255, b: 5 },
                },
            )),
        )
        .unwrap();
        for (i, px) in dst_ck[..pixels * 3].as_chunks::<3>().0.iter().enumerate() {
            let expected = match i % 4 {
                0 | 2 => fg_other, // FG does not match -> opaque FG
                1 => bg_other,     // FG matches -> BG
                _ => bg_key,       // FG matches, BG keying disabled -> BG (not default_color)
            };
            assert_eq!(px, &expected, "fg-only ck pixel {i}");
        }

        // Next run with color_key = None disables hardware color keying cleanly.
        dst_ck.fill(0xa5);
        run_full(
            &mut blend,
            (bg_ck, BackgroundFormat::Rgb888),
            (fg_ck, ForegroundFormat::Rgb888),
            (dst_ck, BlendOutputFormat::Rgb888),
            BlendConfig::default().with_foreground_alpha_update(AlphaUpdate::Replace(255)),
        )
        .unwrap();
        assert_eq!(dst_ck[..pixels * 3], fg_ck[..pixels * 3]);

        // Inverted color-key threshold rejected.
        let invalid_ck = ColorKey::default().with_foreground_range(ColorKeyRange {
            low: Rgb { r: 10, g: 0, b: 0 },
            high: Rgb {
                r: 5,
                g: 255,
                b: 255,
            },
        });
        assert_eq!(
            run_full(
                &mut blend,
                (bg_ck, BackgroundFormat::Rgb888),
                (fg_ck, ForegroundFormat::Rgb888),
                (dst_ck, BlendOutputFormat::Rgb888),
                BlendConfig::default().with_color_key(invalid_ck),
            ),
            Err(Error::InvalidConfig),
        );
    }
}
