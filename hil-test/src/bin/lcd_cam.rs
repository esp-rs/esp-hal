//! lcd_cam_i8080 and camera tests
//!
//! Camera/DPI loopback uses GPIO `split()` (no jumpers).
//! ESP32-S31 avoids USB Serial/JTAG (GPIO13/14), Ethernet RGMII (GPIO8-19),
//! and the CI GPIO2-GPIO3 tie.
//% CHIP_FILTER: camera_driver_supported
//% FEATURES: unstable defmt

#![no_std]
#![no_main]

#[cfg(pcnt_driver_supported)]
use esp_hal::pcnt::{
    Unit,
    channel::{CtrlMode, EdgeMode},
};
use esp_hal::{
    Async,
    dma::{DmaChannel, DmaLoopBuf, DmaRxBuf, DmaTxBuf},
    dma_loop_buffer,
    dma_rx_buffer,
    dma_tx_buffer,
    gpio::Level,
    lcd_cam::{
        LcdCam,
        cam::{self, Camera, VhdeMode},
        lcd::{
            ClockMode,
            Phase,
            Polarity,
            dpi::{self, Dpi, DpiInterrupt, Format, FrameTiming},
            i8080::{Command, Config, I8080},
        },
    },
    peripherals::Peripherals,
    time::Rate,
};
use hil_test as _;

const DATA_SIZE: usize = 1024 * 10;

fn dpi_test_config() -> dpi::Config {
    dpi::Config::default()
        .with_clock_mode(ClockMode {
            polarity: Polarity::IdleHigh,
            phase: Phase::ShiftLow,
        })
        .with_frequency(Rate::from_khz(500))
        .with_format(Format {
            enable_2byte_mode: false,
            ..Default::default()
        })
        .with_timing(FrameTiming {
            horizontal_total_width: 65,
            hsync_width: 5,
            horizontal_blank_front_porch: 10,
            horizontal_active_width: 50,
            vertical_total_height: 65,
            vsync_width: 5,
            vertical_blank_front_porch: 10,
            vertical_active_height: 50,
            hsync_position: 0,
        })
        .with_vsync_idle_level(Level::High)
        .with_hsync_idle_level(Level::High)
        .with_de_idle_level(Level::Low)
        .with_disable_black_region(false)
}

cfg_select! {
    lcd_cam_dma_engine = "AHB_GDMA" => {
        use esp_hal::peripherals::DMA_CH0 as DmaChannelInstance;
    }

    lcd_cam_dma_engine = "AXI_GDMA" => {
        use esp_hal::peripherals::DMA_AXI_CH0 as DmaChannelInstance;
    }
}

// lcd_cam_i8080 tests
#[embedded_test::tests(default_timeout = 3, executor = hil_test::Executor::new())]
mod async_tests {
    use super::*;

    struct Context<'d> {
        lcd_cam: LcdCam<'d, Async>,
        dma: DmaChannelInstance<'d>,
        dma_buf: DmaTxBuf,
    }

    #[init]
    async fn init() -> Context<'static> {
        let peripherals = esp_hal::init(esp_hal::Config::default());
        hil_test::init_logger!(peripherals);
        let lcd_cam = LcdCam::new(peripherals.LCD_CAM).into_async();
        let dma_buf = dma_tx_buffer!(DATA_SIZE).unwrap();
        let dma_channel = cfg_select! {
            lcd_cam_dma_engine = "AHB_GDMA" => peripherals.DMA_CH0,
            lcd_cam_dma_engine = "AXI_GDMA" => peripherals.DMA_AXI_CH0,
        };

        Context {
            lcd_cam,
            dma: dma_channel,
            dma_buf,
        }
    }

    #[test]
    async fn test_i8080_8bit(ctx: Context<'static>) {
        let i8080 = I8080::new(
            ctx.lcd_cam.lcd,
            ctx.dma,
            Config::default().with_frequency(Rate::from_mhz(20)),
        )
        .unwrap();

        core::mem::drop(ctx.lcd_cam.cam);
        let mut transfer = i8080.send(Command::<u8>::None, 0, ctx.dma_buf).unwrap();

        transfer.wait_for_done().await;
        transfer.wait_for_done().await;
        transfer.wait().0.unwrap();
    }
}

// lcd_cam_i8080 tests
#[cfg(pcnt_driver_supported)]
#[embedded_test::tests(default_timeout = 3)]
mod blocking_tests {
    use esp_hal::{Blocking, gpio::AnyPin, lcd_cam::BitOrder};

    use super::*;

    struct Context<'d> {
        lcd_cam: LcdCam<'d, Blocking>,
        units: [Unit<'d>; 4],
        pins: [AnyPin<'d>; 5],
        dma: DmaChannelInstance<'d>,
        dma_buf: DmaTxBuf,
    }

    #[init]
    fn init() -> Context<'static> {
        let peripherals = esp_hal::init(esp_hal::Config::default());
        hil_test::init_logger!(peripherals);
        let lcd_cam = LcdCam::new(peripherals.LCD_CAM);
        let dma_buf = dma_tx_buffer!(DATA_SIZE).unwrap();
        let dma_channel = cfg_select! {
            lcd_cam_dma_engine = "AHB_GDMA" => peripherals.DMA_CH0,
            lcd_cam_dma_engine = "AXI_GDMA" => peripherals.DMA_AXI_CH0,
        };

        Context {
            lcd_cam,
            dma: dma_channel,
            units: [
                Unit::new(peripherals.PCNT0_UNIT0),
                Unit::new(peripherals.PCNT0_UNIT1),
                Unit::new(peripherals.PCNT0_UNIT2),
                Unit::new(peripherals.PCNT0_UNIT3),
            ],
            pins: [
                peripherals.GPIO8.into(),
                peripherals.GPIO11.into(),
                peripherals.GPIO12.into(),
                peripherals.GPIO16.into(),
                peripherals.GPIO17.into(),
            ],
            dma_buf,
        }
    }

    #[test]
    fn test_i8080_8bit(ctx: Context<'static>) {
        let i8080 = I8080::new(
            ctx.lcd_cam.lcd,
            ctx.dma,
            Config::default().with_frequency(Rate::from_mhz(20)),
        )
        .unwrap();

        let xfer = i8080.send(Command::<u8>::None, 0, ctx.dma_buf).unwrap();
        xfer.wait().0.unwrap();
    }

    #[test]
    fn test_i8080_8bit_is_seen_by_pcnt(ctx: Context<'static>) {
        let [ctrl, u0, u1, u2, u3] = ctx.pins;
        let (unit_ctrl, cs_signal) = unsafe { ctrl.split() };
        let (unit0_input, unit0_signal) = unsafe { u0.split() };
        let (unit1_input, unit1_signal) = unsafe { u1.split() };
        let (unit2_input, unit2_signal) = unsafe { u2.split() };
        let (unit3_input, unit3_signal) = unsafe { u3.split() };

        let [unit0, unit1, unit2, unit3] = ctx.units;
        unit0
            .channel0
            .set_ctrl_mode(CtrlMode::Keep, CtrlMode::Disable);
        unit1
            .channel0
            .set_ctrl_mode(CtrlMode::Keep, CtrlMode::Disable);
        unit2
            .channel0
            .set_ctrl_mode(CtrlMode::Keep, CtrlMode::Disable);
        unit3
            .channel0
            .set_ctrl_mode(CtrlMode::Keep, CtrlMode::Disable);

        unit0
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);
        unit1
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);
        unit2
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);
        unit3
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        let mut i8080 = I8080::new(
            ctx.lcd_cam.lcd,
            ctx.dma,
            Config::default().with_frequency(Rate::from_mhz(20)),
        )
        .unwrap()
        .with_cs(cs_signal)
        .with_data0(unit0_signal)
        .with_data1(unit1_signal)
        .with_data2(unit2_signal)
        .with_data3(unit3_signal);

        core::mem::drop(ctx.lcd_cam.cam);
        i8080.set_bit_order(BitOrder::Inverted);

        unit0.channel0.set_edge_signal(unit0_input);
        unit1.channel0.set_edge_signal(unit1_input);
        unit2.channel0.set_edge_signal(unit2_input);
        unit3.channel0.set_edge_signal(unit3_input);

        unit0.channel0.set_ctrl_signal(unit_ctrl.clone());
        unit1.channel0.set_ctrl_signal(unit_ctrl.clone());
        unit2.channel0.set_ctrl_signal(unit_ctrl.clone());
        unit3.channel0.set_ctrl_signal(unit_ctrl.clone());

        unit0.resume();
        unit1.resume();
        unit2.resume();
        unit3.resume();

        let data_to_send = [
            0b0000_0000,
            0b1010_0000,
            0b0110_0000,
            0b1110_0000,
            0b0000_0000,
            0b1000_0000,
            0b0100_0000,
            0b1010_0000,
            0b0101_0000,
            0b1000_0000,
        ];

        let mut dma_buf = ctx.dma_buf;
        dma_buf.as_mut_slice().fill(0);
        dma_buf.as_mut_slice()[..data_to_send.len()].copy_from_slice(&data_to_send);

        let xfer = i8080.send(Command::<u8>::None, 0, dma_buf).unwrap();
        xfer.wait().0.unwrap();

        let actual = [unit0.value(), unit1.value(), unit2.value(), unit3.value()];
        assert_eq!([5, 3, 2, 1], actual);
    }

    #[test]
    fn test_i8080_16bit_is_seen_by_pcnt(ctx: Context<'static>) {
        let [ctrl, u0, u1, u2, u3] = ctx.pins;
        let (unit_ctrl, cs_signal) = unsafe { ctrl.split() };
        let (unit0_input, unit0_signal) = unsafe { u0.split() };
        let (unit1_input, unit1_signal) = unsafe { u1.split() };
        let (unit2_input, unit2_signal) = unsafe { u2.split() };
        let (unit3_input, unit3_signal) = unsafe { u3.split() };

        let [unit0, unit1, unit2, unit3] = ctx.units;
        unit0
            .channel0
            .set_ctrl_mode(CtrlMode::Keep, CtrlMode::Disable);
        unit1
            .channel0
            .set_ctrl_mode(CtrlMode::Keep, CtrlMode::Disable);
        unit2
            .channel0
            .set_ctrl_mode(CtrlMode::Keep, CtrlMode::Disable);
        unit3
            .channel0
            .set_ctrl_mode(CtrlMode::Keep, CtrlMode::Disable);

        unit0
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);
        unit1
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);
        unit2
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);
        unit3
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        let mut i8080 = I8080::new(
            ctx.lcd_cam.lcd,
            ctx.dma,
            Config::default().with_frequency(Rate::from_mhz(20)),
        )
        .unwrap()
        .with_cs(cs_signal)
        .with_data3(unit0_signal)
        .with_data7(unit1_signal)
        .with_data11(unit2_signal)
        .with_data15(unit3_signal);

        i8080.set_bit_order(BitOrder::Inverted);

        unit0.channel0.set_edge_signal(unit0_input);
        unit1.channel0.set_edge_signal(unit1_input);
        unit2.channel0.set_edge_signal(unit2_input);
        unit3.channel0.set_edge_signal(unit3_input);

        unit0.channel0.set_ctrl_signal(unit_ctrl.clone());
        unit1.channel0.set_ctrl_signal(unit_ctrl.clone());
        unit2.channel0.set_ctrl_signal(unit_ctrl.clone());
        unit3.channel0.set_ctrl_signal(unit_ctrl.clone());

        unit0.resume();
        unit1.resume();
        unit2.resume();
        unit3.resume();

        let data_to_send = [
            0b0000_0000_0000_0000u16,
            0b0001_0000_0001_0000,
            0b0000_0001_0001_0000,
            0b0001_0001_0001_0000,
            0b0000_0000_0000_0000,
            0b0001_0000_0000_0000,
            0b0000_0001_0000_0000,
            0b0001_0000_0001_0000,
            0b0000_0001_0000_0001,
            0b0001_0000_0000_0000,
        ];

        let mut dma_buf = ctx.dma_buf;
        dma_buf
            .as_mut_slice()
            .iter_mut()
            .zip(data_to_send.iter().flat_map(|&d| d.to_ne_bytes()))
            .for_each(|(d, s)| *d = s);

        let xfer = i8080.send(Command::<u16>::None, 0, dma_buf).unwrap();
        xfer.wait().0.unwrap();

        let actual = [unit0.value(), unit1.value(), unit2.value(), unit3.value()];
        assert_eq!([5, 3, 2, 1], actual);
    }
}

// LCD_CAM Camera and DPI tests
#[embedded_test::tests(default_timeout = 3, executor = hil_test::Executor::new())]
mod camera_tests {
    use core::task::Poll;

    use embassy_futures::{join::join, poll_once};
    use esp_hal::{dma::DmaError, gpio::interconnect::InputSignal as GpioInputSignal};

    use super::*;

    const FRAME_BYTES: usize = 50 * 50;

    struct Context {
        peripherals: Peripherals,
        dma_tx_buf: DmaTxBuf,
        dma_rx_buf: DmaRxBuf,
    }

    #[init]
    fn init() -> Context {
        let peripherals = esp_hal::init(esp_hal::Config::default());
        let dma_rx_buf = dma_rx_buffer!(3 * FRAME_BYTES).unwrap();
        let dma_tx_buf = dma_tx_buffer!(FRAME_BYTES).unwrap();

        Context {
            peripherals,
            dma_tx_buf,
            dma_rx_buf,
        }
    }

    #[test]
    fn test_camera_configuration(ctx: Context) {
        let peripherals = ctx.peripherals;
        hil_test::init_logger!(peripherals);
        let lcd_cam = LcdCam::new(peripherals.LCD_CAM);
        let dma_channel = cfg_select! {
            lcd_cam_dma_engine = "AHB_GDMA" => peripherals.DMA_CH0,
            lcd_cam_dma_engine = "AXI_GDMA" => peripherals.DMA_AXI_CH0,
        };
        let _camera = Camera::new(
            lcd_cam.cam,
            dma_channel,
            cam::Config::default().with_eof_mode(cam::EofMode::VsyncSignal),
        )
        .unwrap();
        let regs = esp_hal::peripherals::LCD_CAM::regs();
        hil_test::assert!(regs.cam_ctrl().read().cam_vs_eof_en().bit_is_set());
    }

    #[test]
    #[cfg(pcnt_driver_supported)]
    fn test_camera_master_clock_frequency(ctx: Context) {
        use esp_hal::time::{Duration, Instant};

        let peripherals = ctx.peripherals;
        hil_test::init_logger!(peripherals);
        let lcd_cam = LcdCam::new(peripherals.LCD_CAM);
        let dma_channel = cfg_select! {
            lcd_cam_dma_engine = "AHB_GDMA" => peripherals.DMA_CH0,
            lcd_cam_dma_engine = "AXI_GDMA" => peripherals.DMA_AXI_CH0,
        };
        let (mclk_in, mclk_out) = unsafe { hil_test::unconnected_pin!(peripherals).split() };

        // 10 MHz divides each CAM source clock. An off-by-one divider gives 8 MHz from a 40 MHz
        // source.
        let _camera = Camera::new(
            lcd_cam.cam,
            dma_channel,
            cam::Config::default().with_frequency(Rate::from_mhz(10)),
        )
        .unwrap()
        .with_master_clock(mclk_out);

        let unit = Unit::new(peripherals.PCNT0_UNIT0);
        unit.channel0.set_edge_signal(mclk_in);
        unit.channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);
        unit.resume();

        // The first pass loads this loop into the cache. A cache miss between `clear` and
        // `Instant::now` adds uncounted time, so only the second pass counts.
        let mut khz = 0;
        for _ in 0..2 {
            unit.clear();
            let start = Instant::now();
            while start.elapsed() < Duration::from_micros(1000) {}
            let edges = unit.value() as u64;
            let elapsed = start.elapsed().as_micros();
            khz = edges * 1000 / elapsed;
        }
        hil_test::assert!((9_900..=10_100).contains(&khz), "MCLK is {} kHz", khz);
    }

    fn loopback(
        ctx: Context,
    ) -> (
        Camera<'static>,
        Dpi<'static, esp_hal::Blocking>,
        DmaTxBuf,
        DmaRxBuf,
        GpioInputSignal<'static>,
    ) {
        let peripherals = ctx.peripherals;
        hil_test::init_logger!(peripherals);
        let lcd_cam = LcdCam::new(peripherals.LCD_CAM);
        let dma_channel = cfg_select! {
            lcd_cam_dma_engine = "AHB_GDMA" => peripherals.DMA_CH0,
            lcd_cam_dma_engine = "AXI_GDMA" => peripherals.DMA_AXI_CH0,
        };
        let (rx_channel, tx_channel) = dma_channel.split();

        let (
            (vsync_in, vsync_out),
            (hsync_in, hsync_out),
            (de_in, de_out),
            (pclk_in, pclk_out),
            (d0_in, d0_out),
            (d1_in, d1_out),
            (d2_in, d2_out),
            (d3_in, d3_out),
            (d4_in, d4_out),
            (d5_in, d5_out),
            (d6_in, d6_out),
            (d7_in, d7_out),
        ) = cfg_select! {
            esp32s3 => unsafe {
                (
                    peripherals.GPIO6.split(),
                    peripherals.GPIO4.split(),
                    peripherals.GPIO14.split(),
                    peripherals.GPIO13.split(),
                    peripherals.GPIO11.split(),
                    peripherals.GPIO9.split(),
                    peripherals.GPIO8.split(),
                    peripherals.GPIO47.split(),
                    peripherals.GPIO12.split(),
                    peripherals.GPIO18.split(),
                    peripherals.GPIO17.split(),
                    peripherals.GPIO16.split(),
                )
            },
            esp32s31 => unsafe {
                (
                    peripherals.GPIO20.split(),
                    peripherals.GPIO21.split(),
                    peripherals.GPIO22.split(),
                    peripherals.GPIO23.split(),
                    peripherals.GPIO24.split(),
                    peripherals.GPIO25.split(),
                    peripherals.GPIO35.split(),
                    peripherals.GPIO42.split(),
                    peripherals.GPIO43.split(),
                    peripherals.GPIO46.split(),
                    peripherals.GPIO45.split(),
                    peripherals.GPIO48.split(),
                )
            },
            esp32p4 => unsafe {
                (
                    peripherals.GPIO7.split(),
                    peripherals.GPIO9.split(),
                    peripherals.GPIO10.split(),
                    peripherals.GPIO13.split(),
                    peripherals.GPIO14.split(),
                    peripherals.GPIO15.split(),
                    peripherals.GPIO18.split(),
                    peripherals.GPIO19.split(),
                    peripherals.GPIO21.split(),
                    peripherals.GPIO22.split(),
                    peripherals.GPIO23.split(),
                    peripherals.GPIO28.split(),
                )
            },
        };

        let dpi = Dpi::new(lcd_cam.lcd, tx_channel, dpi_test_config())
            .unwrap()
            .with_vsync(vsync_out)
            .with_hsync(hsync_out)
            .with_de(de_out)
            .with_pclk(pclk_out)
            .with_data0(d0_out)
            .with_data1(d1_out)
            .with_data2(d2_out)
            .with_data3(d3_out)
            .with_data4(d4_out)
            .with_data5(d5_out)
            .with_data6(d6_out)
            .with_data7(d7_out);

        let camera = Camera::new(
            lcd_cam.cam,
            rx_channel,
            cam::Config::default()
                .with_frequency(Rate::from_mhz(2))
                .with_vh_de_mode(VhdeMode::VsyncHsync),
        )
        .unwrap()
        .with_vsync(vsync_in)
        .with_hsync(hsync_in)
        .with_h_enable(de_in)
        .with_pixel_clock(pclk_in.clone())
        .with_data0(d0_in)
        .with_data1(d1_in)
        .with_data2(d2_in)
        .with_data3(d3_in)
        .with_data4(d4_in)
        .with_data5(d5_in)
        .with_data6(d6_in)
        .with_data7(d7_in);

        let mut dma_tx_buf = ctx.dma_tx_buf;
        let mut dma_rx_buf = ctx.dma_rx_buf;
        dma_tx_buf.set_length(FRAME_BYTES);
        dma_rx_buf.set_length(FRAME_BYTES);

        for (i, b) in dma_tx_buf.as_mut_slice().iter_mut().enumerate() {
            *b = (i % FRAME_BYTES % 256) as u8;
        }

        (camera, dpi, dma_tx_buf, dma_rx_buf, pclk_in)
    }

    fn pulse_camera_vsync(pclk: &GpioInputSignal<'static>) {
        use esp_hal::gpio::{InputSignal, interconnect::PeripheralSignal};

        let delay = esp_hal::delay::Delay::new();
        // Keep PCLK running during manual VSYNC pulses.
        for vsync in [Level::Low, Level::High] {
            vsync.connect_input_to_peripheral(InputSignal::CAM_V_SYNC);
            for _ in 0..10 {
                Level::Low.connect_input_to_peripheral(InputSignal::CAM_PCLK);
                delay.delay_micros(1);
                Level::High.connect_input_to_peripheral(InputSignal::CAM_PCLK);
                delay.delay_micros(1);
            }
        }
        InputSignal::CAM_PCLK.connect_to(pclk);
    }

    fn send_frame(
        dpi: Dpi<'static, esp_hal::Blocking>,
        sent: DmaTxBuf,
        pclk: &GpioInputSignal<'static>,
    ) -> (Dpi<'static, esp_hal::Blocking>, DmaTxBuf) {
        let output = dpi.send(false, sent).map_err(|e| e.0).unwrap();
        let (result, dpi, sent) = output.wait();
        hil_test::assert_eq!(result, Ok(()));
        // Pulse VSYNC after pixel input has stopped.
        pulse_camera_vsync(pclk);
        (dpi, sent)
    }

    #[test]
    fn test_camera_can_receive_from_rgb(ctx: Context) {
        let (camera, dpi, dma_tx_buf, dma_rx_buf, _) = loopback(ctx);
        let camera_transfer = camera.receive(dma_rx_buf).map_err(|e| e.0).unwrap();
        let dpi_transfer = dpi.send(true, dma_tx_buf).map_err(|e| e.0).unwrap();
        let (result, _, dma_rx_buf) = camera_transfer.wait();
        let (_, dma_tx_buf) = dpi_transfer.stop();

        hil_test::assert_eq!(result, Ok(()));
        hil_test::assert_eq!(dma_rx_buf.number_of_received_bytes(), FRAME_BYTES);
        hil_test::assert_eq!(
            &dma_tx_buf.as_slice()[..FRAME_BYTES],
            &dma_rx_buf.as_slice()[..FRAME_BYTES]
        );
    }

    #[test]
    fn test_camera_receives_whole_frame_after_dpi_restart(ctx: Context) {
        let (camera, dpi, dma_tx_buf, dma_rx_buf, _) = loopback(ctx);

        // A frame takes about 8.5 ms. Stop in the middle of it, while pixels are still in flight.
        let dpi_transfer = dpi.send(true, dma_tx_buf).map_err(|e| e.0).unwrap();
        esp_hal::delay::Delay::new().delay_millis(2);
        let (dpi, dma_tx_buf) = dpi_transfer.stop();

        let camera_transfer = camera.receive(dma_rx_buf).map_err(|e| e.0).unwrap();
        let dpi_transfer = dpi.send(true, dma_tx_buf).map_err(|e| e.0).unwrap();
        let (result, _, dma_rx_buf) = camera_transfer.wait();
        let (_, dma_tx_buf) = dpi_transfer.stop();

        hil_test::assert_eq!(result, Ok(()));
        hil_test::assert_eq!(dma_rx_buf.number_of_received_bytes(), FRAME_BYTES);
        hil_test::assert_eq!(
            &dma_tx_buf.as_slice()[..FRAME_BYTES],
            &dma_rx_buf.as_slice()[..FRAME_BYTES]
        );
    }

    #[test]
    async fn test_camera_dma_eof(ctx: Context) {
        let (camera, mut dpi, mut sent, mut received, pclk) = loopback(ctx);
        let mut camera = camera
            .with_vsync(Level::High)
            .into_async()
            .into_blocking()
            .into_async();
        for eof_mode in [
            cam::EofMode::VsyncSignal,
            cam::EofMode::ByteLen((FRAME_BYTES - 1) as u16),
        ] {
            camera
                .apply_config(
                    &cam::Config::default()
                        .with_frequency(Rate::from_mhz(2))
                        .with_vh_de_mode(VhdeMode::VsyncHsync)
                        .with_eof_mode(eof_mode),
                )
                .unwrap();
            for (rx_bytes, minimum_received) in [
                (FRAME_BYTES, FRAME_BYTES),
                (3 * FRAME_BYTES, 2 * FRAME_BYTES),
            ] {
                received.set_length(rx_bytes);
                let mut transfer = camera.receive(received).map_err(|e| e.0).unwrap();
                pulse_camera_vsync(&pclk);
                for _ in 0..minimum_received / FRAME_BYTES {
                    hil_test::assert!(poll_once(transfer.wait_for_dma_eof()).is_pending());

                    let (eof_result, next_output) = join(transfer.wait_for_dma_eof(), async {
                        send_frame(dpi, sent, &pclk)
                    })
                    .await;
                    hil_test::assert_eq!(eof_result, Ok(()));
                    (dpi, sent) = next_output;
                }
                (camera, received) = transfer.stop();

                hil_test::assert_eq!(received.number_of_received_bytes(), minimum_received);
                hil_test::assert!(
                    received.received_data().flatten().eq(sent
                        .as_slice()
                        .iter()
                        .cycle()
                        .take(minimum_received))
                );
            }
        }
    }

    #[test]
    async fn test_camera_dma_eof_pending(ctx: Context) {
        let (camera, mut dpi, mut sent, mut received, pclk) = loopback(ctx);
        let mut camera = camera.with_vsync(Level::High).into_async();
        received.set_length(received.capacity());
        for poll_before_eof in [false, true] {
            let mut transfer = camera.receive(received).map_err(|e| e.0).unwrap();
            pulse_camera_vsync(&pclk);
            {
                let mut wait = core::pin::pin!(transfer.wait_for_dma_eof());
                if poll_before_eof {
                    hil_test::assert!(poll_once(wait.as_mut()).is_pending());
                }
                (dpi, sent) = send_frame(dpi, sent, &pclk);
                // Cancel the wait after EOF, before observing its result.
            }
            hil_test::assert_matches!(poll_once(transfer.wait_for_dma_eof()), Poll::Ready(Ok(())));
            (camera, received) = transfer.stop();

            hil_test::assert!(received.number_of_received_bytes() >= sent.len());
            hil_test::assert_eq!(
                &received.as_slice()[..sent.len()],
                &sent.as_slice()[..sent.len()]
            );
        }
    }

    #[test]
    async fn test_camera_dma_eof_overflow(ctx: Context) {
        let (camera, mut dpi, mut sent, mut received, pclk) = loopback(ctx);
        let mut camera = camera.with_vsync(Level::High).into_async();
        for (rx_bytes, expected) in [
            (1024, Err(DmaError::DescriptorError)),
            (2 * FRAME_BYTES, Ok(())),
        ] {
            received.set_length(rx_bytes);
            let mut transfer = camera.receive(received).map_err(|e| e.0).unwrap();
            pulse_camera_vsync(&pclk);
            (dpi, sent) = send_frame(dpi, sent, &pclk);

            hil_test::assert_eq!(
                transfer.wait_for_dma_eof().await,
                expected,
                "First EOF, RX length {}",
                rx_bytes
            );
            if expected.is_err() {
                hil_test::assert_matches!(
                    poll_once(transfer.wait_for_dma_eof()),
                    Poll::Ready(result) if result == expected
                );
                let (result, next_camera, next_received) = transfer.wait();
                hil_test::assert_eq!(result, expected);
                (camera, received) = (next_camera, next_received);
            } else {
                (camera, received) = transfer.stop();
                hil_test::assert_eq!(received.number_of_received_bytes(), FRAME_BYTES);
                hil_test::assert_eq!(&received.as_slice()[..FRAME_BYTES], sent.as_slice());
            }
        }
    }

    #[test]
    fn test_dpi_vsync_blocking(ctx: Context) {
        let peripherals = ctx.peripherals;
        hil_test::init_logger!(peripherals);
        let dma = cfg_select! {
            lcd_cam_dma_engine = "AHB_GDMA" => peripherals.DMA_CH0,
            lcd_cam_dma_engine = "AXI_GDMA" => peripherals.DMA_AXI_CH0,
        };
        let lcd_cam = LcdCam::new(peripherals.LCD_CAM);
        let dpi = Dpi::new(lcd_cam.lcd, dma, dpi_test_config()).unwrap();
        drop(lcd_cam.cam);
        let mut transfer = dpi
            .send(true, dma_loop_buffer!(2500))
            .map_err(|e| e.0)
            .unwrap();

        transfer.clear_interrupts(DpiInterrupt::Vsync);
        transfer.wait_for_vsync();
        hil_test::assert!(transfer.interrupts().is_empty());
        transfer.wait_for_vsync();
        hil_test::assert!(transfer.interrupts().is_empty());

        while !transfer.interrupts().contains(DpiInterrupt::Vsync) {
            core::hint::spin_loop();
        }
        let (dpi, buffer) = transfer.stop();
        let transfer = dpi.send(true, buffer).map_err(|e| e.0).unwrap();
        hil_test::assert!(transfer.interrupts().is_empty());

        let _ = transfer.stop();
    }

    #[test]
    fn test_dpi_interrupt_handlers_blocking(ctx: Context) {
        use core::{
            cell::RefCell,
            sync::atomic::{AtomicUsize, Ordering},
        };

        use critical_section::Mutex;
        use esp_hal::{
            Blocking,
            dma::DmaTxInterrupt,
            handler,
            interrupt::DEFAULT_INTERRUPT_HANDLER,
            lcd_cam::lcd::dpi::DpiTransfer,
        };

        static TRANSFER: Mutex<RefCell<Option<DpiTransfer<'static, DmaTxBuf, Blocking>>>> =
            Mutex::new(RefCell::new(None));
        static VSYNC_COUNT: AtomicUsize = AtomicUsize::new(0);
        static DMA_EOF_COUNT: AtomicUsize = AtomicUsize::new(0);

        #[handler]
        fn on_vsync() {
            critical_section::with(|cs| {
                if let Some(transfer) = TRANSFER.borrow_ref(cs).as_ref() {
                    transfer.clear_interrupts(DpiInterrupt::Vsync);
                    transfer.unlisten(DpiInterrupt::Vsync);
                    VSYNC_COUNT.fetch_add(1, Ordering::Relaxed);
                }
            });
        }

        #[handler]
        fn on_dma_eof() {
            critical_section::with(|cs| {
                if let Some(transfer) = TRANSFER.borrow_ref(cs).as_ref() {
                    transfer.clear_interrupts_dma(DmaTxInterrupt::Eof);
                    transfer.unlisten_dma(DmaTxInterrupt::Eof);
                    DMA_EOF_COUNT.fetch_add(1, Ordering::Relaxed);
                }
            });
        }

        let peripherals = ctx.peripherals;
        hil_test::init_logger!(peripherals);
        let dma = cfg_select! {
            lcd_cam_dma_engine = "AHB_GDMA" => peripherals.DMA_CH0,
            lcd_cam_dma_engine = "AXI_GDMA" => peripherals.DMA_AXI_CH0,
        };
        let lcd_cam = LcdCam::new(peripherals.LCD_CAM);
        let mut dpi = Dpi::new(lcd_cam.lcd, dma, dpi_test_config()).unwrap();
        drop(lcd_cam.cam);

        dpi.set_interrupt_handler(on_vsync);
        dpi.set_dma_interrupt_handler(on_dma_eof);

        let transfer = dpi.send(true, ctx.dma_tx_buf).map_err(|e| e.0).unwrap();
        critical_section::with(|cs| {
            transfer.listen(DpiInterrupt::Vsync);
            transfer.listen_dma(DmaTxInterrupt::Eof);
            TRANSFER.borrow_ref_mut(cs).replace(transfer);
        });

        while VSYNC_COUNT.load(Ordering::Relaxed) == 0 || DMA_EOF_COUNT.load(Ordering::Relaxed) == 0
        {
            core::hint::spin_loop();
        }

        let transfer = critical_section::with(|cs| {
            let transfer = TRANSFER.borrow_ref_mut(cs).take().unwrap();
            transfer.unlisten(DpiInterrupt::Vsync);
            transfer.unlisten_dma(DmaTxInterrupt::Eof);
            transfer
        });
        let (mut dpi, _) = transfer.stop();
        dpi.set_interrupt_handler(DEFAULT_INTERRUPT_HANDLER);
        dpi.set_dma_interrupt_handler(DEFAULT_INTERRUPT_HANDLER);
    }
}

#[embedded_test::tests(default_timeout = 3, executor = hil_test::Executor::new())]
mod dpi_async_tests {
    use core::{future::Future, task::Poll};

    use super::*;

    struct Context<'d> {
        lcd_cam: LcdCam<'d, Async>,
        dma: DmaChannelInstance<'d>,
        dma_buf: DmaLoopBuf,
    }

    #[init]
    async fn init() -> Context<'static> {
        let peripherals = esp_hal::init(esp_hal::Config::default());
        hil_test::init_logger!(peripherals);
        let dma = cfg_select! {
            lcd_cam_dma_engine = "AHB_GDMA" => peripherals.DMA_CH0,
            lcd_cam_dma_engine = "AXI_GDMA" => peripherals.DMA_AXI_CH0,
        };

        Context {
            lcd_cam: LcdCam::new(peripherals.LCD_CAM).into_async(),
            dma,
            dma_buf: dma_loop_buffer!(2500),
        }
    }

    #[test]
    async fn test_dpi_vsync(ctx: Context<'static>) {
        let dpi = Dpi::new(ctx.lcd_cam.lcd, ctx.dma, dpi_test_config()).unwrap();
        drop(ctx.lcd_cam.cam);
        let mut transfer = dpi.send(true, ctx.dma_buf).map_err(|e| e.0).unwrap();

        while !transfer.interrupts().contains(DpiInterrupt::Vsync) {
            core::hint::spin_loop();
        }
        transfer.clear_interrupts(DpiInterrupt::Vsync);
        {
            let mut wait = core::pin::pin!(transfer.wait_for_vsync());
            let first_poll = core::future::poll_fn(|cx| Poll::Ready(wait.as_mut().poll(cx))).await;
            hil_test::assert!(first_poll.is_pending());
        }
        transfer.wait_for_vsync().await;
        hil_test::assert!(transfer.interrupts().is_empty());
        transfer.wait_for_vsync().await;
        hil_test::assert!(transfer.interrupts().is_empty());

        while !transfer.interrupts().contains(DpiInterrupt::Vsync) {
            core::hint::spin_loop();
        }
        {
            let mut wait = core::pin::pin!(transfer.wait_for_vsync());
            let first_poll = core::future::poll_fn(|cx| Poll::Ready(wait.as_mut().poll(cx))).await;
            hil_test::assert!(first_poll.is_ready());
        }
        hil_test::assert!(transfer.interrupts().is_empty());

        while !transfer.interrupts().contains(DpiInterrupt::Vsync) {
            core::hint::spin_loop();
        }
        let (dpi, buffer) = transfer.stop();
        let transfer = dpi.send(true, buffer).map_err(|e| e.0).unwrap();
        hil_test::assert!(transfer.interrupts().is_empty());

        let _ = transfer.stop();
    }
}
