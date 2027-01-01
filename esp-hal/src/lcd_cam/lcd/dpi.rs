#![cfg_attr(docsrs, procmacros::doc_replace(
    "dma_channel" => {
        cfg(lcd_cam_dma_engine = "AHB_GDMA") => "DMA_CH0",
        cfg(lcd_cam_dma_engine = "AXI_GDMA") => "DMA_AXI_CH0",
    },
    "vsync_pin" => gpio_for_signal!(LCD_V_SYNC, "GPIO3"),
    "hsync_pin" => gpio_for_signal!(LCD_H_SYNC, "GPIO46"),
    "de_pin" => gpio_for_signal!(LCD_H_ENABLE, "GPIO43"),
    "pclk_pin" => gpio_for_signal!(LCD_PCLK, "GPIO9"),
    "data0_pin" => gpio_for_signal!(LCD_DATA_0, "GPIO10"),
    "data1_pin" => gpio_for_signal!(LCD_DATA_1, "GPIO11"),
    "data2_pin" => gpio_for_signal!(LCD_DATA_2, "GPIO12"),
    "data3_pin" => gpio_for_signal!(LCD_DATA_3, "GPIO13"),
    "data4_pin" => gpio_for_signal!(LCD_DATA_4, "GPIO14"),
    "data5_pin" => gpio_for_signal!(LCD_DATA_5, "GPIO21"),
    "data6_pin" => gpio_for_signal!(LCD_DATA_6, "GPIO8"),
    "data7_pin" => gpio_for_signal!(LCD_DATA_7, "GPIO18"),
    "data8_pin" => gpio_for_signal!(LCD_DATA_8, "GPIO45"),
    "data9_pin" => gpio_for_signal!(LCD_DATA_9, "GPIO38"),
    "data10_pin" => gpio_for_signal!(LCD_DATA_10, "GPIO39"),
    "data11_pin" => gpio_for_signal!(LCD_DATA_11, "GPIO40"),
    "data12_pin" => gpio_for_signal!(LCD_DATA_12, "GPIO41"),
    "data13_pin" => gpio_for_signal!(LCD_DATA_13, "GPIO42"),
    "data14_pin" => gpio_for_signal!(LCD_DATA_14, "GPIO2"),
    "data15_pin" => gpio_for_signal!(LCD_DATA_15, "GPIO1"),
))]
//! # LCD - RGB/Digital Parallel Interface Mode
//!
//! ## Overview
//!
//! The LCD_CAM peripheral Dpi driver provides support for the DPI (commonly
//! know as RGB) format/timing. The driver mandates DMA (Direct Memory Access)
//! for efficient data transfer.
//!
//! ## Examples
//!
//! ### A display
//!
//! The following example shows how to setup and send a solid frame to a DPI
//! display.
//!
//! ```rust, no_run
//! # {before_snippet}
//! # use esp_hal::gpio::Level;
//! # use esp_hal::lcd_cam::{
//! #     LcdCam,
//! #     lcd::{
//! #         ClockMode, Polarity, Phase,
//! #         dpi::{Config, Dpi, Format, FrameTiming, self}
//! #     }
//! # };
//! # use esp_hal::dma_loop_buffer;
//!
//! # let channel = peripherals.__dma_channel__;
//! # let mut dma_buf = dma_loop_buffer!(32);
//!
//! let lcd_cam = LcdCam::new(peripherals.LCD_CAM);
//!
//! let config = dpi::Config::default()
//!     .with_frequency(Rate::from_mhz(1))
//!     .with_clock_mode(ClockMode {
//!         polarity: Polarity::IdleLow,
//!         phase: Phase::ShiftLow,
//!     })
//!     .with_format(Format {
//!         enable_2byte_mode: true,
//!         ..Default::default()
//!     })
//!     .with_timing(FrameTiming {
//!         horizontal_active_width: 480,
//!         horizontal_total_width: 520,
//!         horizontal_blank_front_porch: 10,
//!
//!         vertical_active_height: 480,
//!         vertical_total_height: 510,
//!         vertical_blank_front_porch: 10,
//!
//!         hsync_width: 10,
//!         vsync_width: 10,
//!
//!         hsync_position: 0,
//!     })
//!     .with_vsync_idle_level(Level::High)
//!     .with_hsync_idle_level(Level::High)
//!     .with_de_idle_level(Level::Low)
//!     .with_disable_black_region(false);
//!
//! let mut dpi = Dpi::new(lcd_cam.lcd, channel, config)?
//!     .with_vsync(peripherals.__vsync_pin__)
//!     .with_hsync(peripherals.__hsync_pin__)
//!     .with_de(peripherals.__de_pin__)
//!     .with_pclk(peripherals.__pclk_pin__)
//!     // Blue
//!     .with_data0(peripherals.__data0_pin__)
//!     .with_data1(peripherals.__data1_pin__)
//!     .with_data2(peripherals.__data2_pin__)
//!     .with_data3(peripherals.__data3_pin__)
//!     .with_data4(peripherals.__data4_pin__)
//!     // Green
//!     .with_data5(peripherals.__data5_pin__)
//!     .with_data6(peripherals.__data6_pin__)
//!     .with_data7(peripherals.__data7_pin__)
//!     .with_data8(peripherals.__data8_pin__)
//!     .with_data9(peripherals.__data9_pin__)
//!     .with_data10(peripherals.__data10_pin__)
//!     // Red
//!     .with_data11(peripherals.__data11_pin__)
//!     .with_data12(peripherals.__data12_pin__)
//!     .with_data13(peripherals.__data13_pin__)
//!     .with_data14(peripherals.__data14_pin__)
//!     .with_data15(peripherals.__data15_pin__);
//!
//! let color: u16 = 0b11111_000000_00000; // RED
//! for chunk in dma_buf.chunks_mut(2) {
//!     chunk.copy_from_slice(&color.to_le_bytes());
//! }
//!
//! let transfer = dpi.send(false, dma_buf).map_err(|e| e.0)?;
//! transfer.wait();
//! # {after_snippet}
//! ```
//!
//! ## Interrupts
//!
//! The DPI driver owns two interrupt domains: the LCD half of `LCD_CAM`, and
//! the DMA TX channel passed to [`Dpi::new`]. LCD sources fire on the
//! `LCD_CAM` interrupt, and DMA sources fire on the DMA channel's own
//! interrupt. Register handlers with [`Dpi::set_interrupt_handler`] and
//! [`Dpi::set_dma_interrupt_handler`], and enable sources with [`Dpi::listen`]
//! and [`Dpi::listen_dma`] (or on the active [`DpiTransfer`]).
//!
//! ```rust,no_run
//! # {before_snippet}
//! # use esp_hal::{
//! #     dma::DmaTxInterrupt,
//! #     dma_tx_buffer,
//! #     handler,
//! #     lcd_cam::{LcdCam, lcd::dpi::{Config, Dpi, DpiInterrupt}},
//! # };
//! # #[handler]
//! # fn lcd_handler() {}
//! # #[handler]
//! # fn dma_handler() {}
//! # let channel = peripherals.__dma_channel__;
//! # let lcd_cam = LcdCam::new(peripherals.LCD_CAM);
//! # let mut dpi = Dpi::new(lcd_cam.lcd, channel, Config::default())?;
//! dpi.set_interrupt_handler(lcd_handler);
//! dpi.set_dma_interrupt_handler(dma_handler);
//! dpi.listen(DpiInterrupt::Vsync);
//! dpi.listen_dma(DmaTxInterrupt::Eof);
//!
//! let dma_buf = dma_tx_buffer!(1024)?;
//! let transfer = dpi.send(false, dma_buf).map_err(|e| e.0)?;
//! transfer.wait();
//! # {after_snippet}
//! ```

use core::{
    mem::ManuallyDrop,
    ops::{Deref, DerefMut},
};

use enumset::{EnumSet, EnumSetType};

use crate::{
    Async,
    Blocking,
    DriverMode,
    dma::{
        ChannelTx,
        DmaConfigError,
        DmaError,
        DmaPeripheral,
        DmaTxBuffer,
        DmaTxInterrupt,
        RegisterAccess,
    },
    gpio::{Level, OutputConfig, OutputSignal, interconnect::PeripheralOutput},
    interrupt::InterruptHandler,
    lcd_cam::{
        BitOrder,
        ByteOrder,
        ClockError,
        DmaConfig,
        ErasedTxChannel,
        Instance,
        LCD_VSYNC_WAKER,
        LcdCamInterrupt,
        LcdDmaTxChannel,
        lcd::{ClockConfig, ClockMode, DelayMode, Lcd},
        ll,
    },
    pac,
    time::Rate,
};

/// LCD interrupt sources relevant to an RGB/DPI transfer.
///
/// These sources can be polled without enabling the CPU interrupt.
#[derive(Debug, EnumSetType)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub enum DpiInterrupt {
    /// The LCD has started outputting a new frame.
    Vsync,
}

/// Errors that can occur when configuring the DPI peripheral.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ConfigError {
    /// Clock configuration error.
    Clock(ClockError),
}

/// Represents the RGB LCD interface.
pub struct Dpi<'d, Dm: DriverMode> {
    lcd: Lcd<'d, Dm>,
    tx_channel: ChannelTx<Blocking, ErasedTxChannel<'d>>,
}

impl<'d, Dm> Dpi<'d, Dm>
where
    Dm: DriverMode,
{
    /// Creates a new instance of the RGB/DPI driver.
    pub fn new(
        lcd: Lcd<'d, Dm>,
        channel: impl LcdDmaTxChannel<'d>,
        config: Config,
    ) -> Result<Self, ConfigError> {
        let mut tx_channel = ChannelTx::new(channel.into());
        tx_channel.connect(DmaPeripheral::LCD_CAM);

        let mut this = Self { lcd, tx_channel };

        this.apply_config(&config)?;

        Ok(this)
    }

    fn regs(&self) -> &pac::lcd_cam::RegisterBlock {
        self.lcd.regs()
    }

    /// Applies a DMA configuration to the TX half of the DMA channel.
    ///
    /// # Errors
    ///
    /// [`DmaConfigError`] when the channel cannot apply the configuration.
    #[instability::unstable]
    pub fn apply_dma_config(&mut self, config: &DmaConfig) -> Result<(), DmaConfigError> {
        self.tx_channel.apply_config(config)
    }

    /// Applies the configuration to the peripheral.
    ///
    /// # Errors
    ///
    /// [`ConfigError::Clock`] when the frequency passed in `Config` is too low.
    pub fn apply_config(&mut self, config: &Config) -> Result<(), ConfigError> {
        self.lcd
            .configure_clocks(&ClockConfig {
                clock_mode: config.clock_mode,
                // ESP32-S3 errata requires LCD_PCLK to divide LCD_CLK by at least 2.
                // Double the requested frequency so the extra divider still matches.
                frequency: if cfg!(esp32s3) {
                    config.frequency * 2
                } else {
                    config.frequency
                },
            })
            .map_err(ConfigError::Clock)?;

        self.regs()
            .lcd_user()
            .modify(|_, w| w.lcd_reset().set_bit());

        self.regs()
            .lcd_rgb_yuv()
            .write(|w| w.lcd_conv_enable().clear_bit());

        self.regs().lcd_user().modify(|_, w| {
            if config.format.enable_2byte_mode {
                w.lcd_byte_order()
                    .bit(config.format.byte_order == ByteOrder::Inverted);
            } else {
                w.lcd_byte_order().bit(false);
            }
            w.lcd_bit_order()
                .bit(config.format.bit_order == BitOrder::Inverted);

            // Only valid in Intel8080 mode.
            w.lcd_cmd().clear_bit();
            w.lcd_dummy().clear_bit();

            // This needs to be explicitly set for RGB mode.
            w.lcd_dout().set_bit()
        });
        ll::set_8bits_order(
            self.regs(),
            !config.format.enable_2byte_mode && config.format.byte_order == ByteOrder::Inverted,
        );
        ll::set_2byte_mode(self.regs(), config.format.enable_2byte_mode);

        let timing = &config.timing;
        ll::configure_rgb_timing(
            self.regs(),
            (timing.horizontal_blank_front_porch as u16).saturating_sub(1),
            (timing.vertical_active_height as u16).saturating_sub(1),
            (timing.vertical_total_height as u16).saturating_sub(1),
            (timing.vertical_blank_front_porch as u16).saturating_sub(1),
            (timing.horizontal_active_width as u16).saturating_sub(1),
            (timing.horizontal_total_width as u16).saturating_sub(1),
            (timing.vsync_width as u16).saturating_sub(1),
            config.vsync_idle_level.into(),
            config.de_idle_level.into(),
            config.hs_blank_en,
            (timing.hsync_width as u8).saturating_sub(1),
            config.hsync_idle_level.into(),
            timing.hsync_position as u8,
        );
        self.regs().lcd_misc().modify(|_, w| unsafe {
            #[cfg(esp32s3)]
            w.lcd_afifo_threshold_num().bits((1 << 5) - 1);

            // Doesn't matter for RGB mode.
            w.lcd_vfk_cyclelen().bits(0);
            w.lcd_vbk_cyclelen().bits(0);

            // 1: Send the next frame data when the current frame is sent out.
            // 0: LCD stops when the current frame is sent out.
            w.lcd_next_frame_en().clear_bit();

            // Enable blank region when LCD sends data out.
            w.lcd_bk_en().bit(!config.disable_black_region)
        });
        ll::set_sync_delay(
            self.regs(),
            config.de_mode as u8,
            config.hsync_mode as u8,
            config.vsync_mode as u8,
        );
        ll::set_data_bit_delay(self.regs(), config.output_bit_mode as u8);

        self.regs()
            .lcd_user()
            .modify(|_, w| w.lcd_update().set_bit());

        Ok(())
    }

    /// Assigns the VSYNC pin for the LCD_CAM.
    ///
    /// Sets the specified pin to push-pull output and connects it to the VSYNC
    /// signal.
    pub fn with_vsync(self, pin: impl PeripheralOutput<'d>) -> Self {
        let pin = pin.into();
        pin.apply_output_config(&OutputConfig::default());
        pin.set_output_enable(true);
        OutputSignal::LCD_V_SYNC.connect_to(&pin);

        self
    }

    /// Assigns the HSYNC pin for the LCD_CAM.
    ///
    /// Sets the specified pin to push-pull output and connects it to the HSYNC
    /// signal.
    pub fn with_hsync(self, pin: impl PeripheralOutput<'d>) -> Self {
        let pin = pin.into();
        pin.apply_output_config(&OutputConfig::default());
        pin.set_output_enable(true);
        OutputSignal::LCD_H_SYNC.connect_to(&pin);

        self
    }

    /// Assigns the DE pin for the LCD_CAM.
    ///
    /// Sets the specified pin to push-pull output and connects it to the DE
    /// signal.
    pub fn with_de(self, pin: impl PeripheralOutput<'d>) -> Self {
        let pin = pin.into();
        pin.apply_output_config(&OutputConfig::default());
        pin.set_output_enable(true);
        OutputSignal::LCD_H_ENABLE.connect_to(&pin);

        self
    }

    /// Assigns the PCLK pin for the LCD_CAM.
    ///
    /// Sets the specified pin to push-pull output and connects it to the PCLK
    /// signal.
    pub fn with_pclk(self, pin: impl PeripheralOutput<'d>) -> Self {
        let pin = pin.into();
        pin.apply_output_config(&OutputConfig::default());
        pin.set_output_enable(true);
        OutputSignal::LCD_PCLK.connect_to(&pin);

        self
    }

    fn with_data_pin(self, signal: OutputSignal, pin: impl PeripheralOutput<'d>) -> Self {
        let pin = pin.into();

        pin.apply_output_config(&OutputConfig::default());
        pin.set_output_enable(true);
        signal.connect_to(&pin);

        self
    }

    /// Assigns the DATA_0 pin for the LCD_CAM.
    ///
    /// Sets the specified pin to push-pull output and connects it to the DATA_0
    /// signal.
    pub fn with_data0(self, pin: impl PeripheralOutput<'d>) -> Self {
        self.with_data_pin(OutputSignal::LCD_DATA_0, pin)
    }

    /// Assigns the DATA_1 pin for the LCD_CAM.
    ///
    /// Sets the specified pin to push-pull output and connects it to the DATA_1
    /// signal.
    pub fn with_data1(self, pin: impl PeripheralOutput<'d>) -> Self {
        self.with_data_pin(OutputSignal::LCD_DATA_1, pin)
    }

    /// Assigns the DATA_2 pin for the LCD_CAM.
    ///
    /// Sets the specified pin to push-pull output and connects it to the DATA_2
    /// signal.
    pub fn with_data2(self, pin: impl PeripheralOutput<'d>) -> Self {
        self.with_data_pin(OutputSignal::LCD_DATA_2, pin)
    }

    /// Assigns the DATA_3 pin for the LCD_CAM.
    ///
    /// Sets the specified pin to push-pull output and connects it to the DATA_3
    /// signal.
    pub fn with_data3(self, pin: impl PeripheralOutput<'d>) -> Self {
        self.with_data_pin(OutputSignal::LCD_DATA_3, pin)
    }

    /// Assigns the DATA_4 pin for the LCD_CAM.
    ///
    /// Sets the specified pin to push-pull output and connects it to the DATA_4
    /// signal.
    pub fn with_data4(self, pin: impl PeripheralOutput<'d>) -> Self {
        self.with_data_pin(OutputSignal::LCD_DATA_4, pin)
    }

    /// Assigns the DATA_5 pin for the LCD_CAM.
    ///
    /// Sets the specified pin to push-pull output and connects it to the DATA_5
    /// signal.
    pub fn with_data5(self, pin: impl PeripheralOutput<'d>) -> Self {
        self.with_data_pin(OutputSignal::LCD_DATA_5, pin)
    }

    /// Assigns the DATA_6 pin for the LCD_CAM.
    ///
    /// Sets the specified pin to push-pull output and connects it to the DATA_6
    /// signal.
    pub fn with_data6(self, pin: impl PeripheralOutput<'d>) -> Self {
        self.with_data_pin(OutputSignal::LCD_DATA_6, pin)
    }

    /// Assigns the DATA_7 pin for the LCD_CAM.
    ///
    /// Sets the specified pin to push-pull output and connects it to the DATA_7
    /// signal.
    pub fn with_data7(self, pin: impl PeripheralOutput<'d>) -> Self {
        self.with_data_pin(OutputSignal::LCD_DATA_7, pin)
    }

    /// Assigns the DATA_8 pin for the LCD_CAM.
    ///
    /// Sets the specified pin to push-pull output and connects it to the DATA_8
    /// signal.
    pub fn with_data8(self, pin: impl PeripheralOutput<'d>) -> Self {
        self.with_data_pin(OutputSignal::LCD_DATA_8, pin)
    }

    /// Assigns the DATA_9 pin for the LCD_CAM.
    ///
    /// Sets the specified pin to push-pull output and connects it to the DATA_9
    /// signal.
    pub fn with_data9(self, pin: impl PeripheralOutput<'d>) -> Self {
        self.with_data_pin(OutputSignal::LCD_DATA_9, pin)
    }

    /// Assigns the DATA_10 pin for the LCD_CAM.
    ///
    /// Sets the specified pin to push-pull output and connects it to the
    /// DATA_10 signal.
    pub fn with_data10(self, pin: impl PeripheralOutput<'d>) -> Self {
        self.with_data_pin(OutputSignal::LCD_DATA_10, pin)
    }

    /// Assigns the DATA_11 pin for the LCD_CAM.
    ///
    /// Sets the specified pin to push-pull output and connects it to the
    /// DATA_11 signal.
    pub fn with_data11(self, pin: impl PeripheralOutput<'d>) -> Self {
        self.with_data_pin(OutputSignal::LCD_DATA_11, pin)
    }

    /// Assigns the DATA_12 pin for the LCD_CAM.
    ///
    /// Sets the specified pin to push-pull output and connects it to the
    /// DATA_12 signal.
    pub fn with_data12(self, pin: impl PeripheralOutput<'d>) -> Self {
        self.with_data_pin(OutputSignal::LCD_DATA_12, pin)
    }

    /// Assigns the DATA_13 pin for the LCD_CAM.
    ///
    /// Sets the specified pin to push-pull output and connects it to the
    /// DATA_13 signal.
    pub fn with_data13(self, pin: impl PeripheralOutput<'d>) -> Self {
        self.with_data_pin(OutputSignal::LCD_DATA_13, pin)
    }

    /// Assigns the DATA_14 pin for the LCD_CAM.
    ///
    /// Sets the specified pin to push-pull output and connects it to the
    /// DATA_14 signal.
    pub fn with_data14(self, pin: impl PeripheralOutput<'d>) -> Self {
        self.with_data_pin(OutputSignal::LCD_DATA_14, pin)
    }

    /// Assigns the DATA_15 pin for the LCD_CAM.
    ///
    /// Sets the specified pin to push-pull output and connects it to the
    /// DATA_15 signal.
    pub fn with_data15(self, pin: impl PeripheralOutput<'d>) -> Self {
        self.with_data_pin(OutputSignal::LCD_DATA_15, pin)
    }

    /// Sending out the [DmaTxBuffer] to the RGB/DPI interface.
    ///
    /// - `next_frame_en`: Automatically send the next frame data when the current frame is sent
    ///   out.
    pub fn send<TX: DmaTxBuffer>(
        mut self,
        next_frame_en: bool,
        mut buf: TX,
    ) -> Result<DpiTransfer<'d, TX, Dm>, (DmaError, Self, TX)> {
        Instance::clear_interrupts(LcdCamInterrupt::LcdVsync.into());

        // Reset before DMA start. AXI-GDMA can fill the LCD AFIFO immediately; a later
        // FIFO reset would drop the first pixels of the frame.
        self.regs()
            .lcd_user()
            .modify(|_, w| w.lcd_reset().set_bit());
        self.regs()
            .lcd_misc()
            .modify(|_, w| w.lcd_afifo_reset().set_bit());

        self.regs().lcd_misc().modify(|_, w| {
            // 1: Send the next frame data when the current frame is sent out.
            // 0: LCD stops when the current frame is sent out.
            w.lcd_next_frame_en().bit(next_frame_en)
        });

        let result = unsafe { self.tx_channel.prepare_transfer(&mut buf) }
            .and_then(|_| self.tx_channel.start_transfer());
        if let Err(err) = result {
            return Err((err, self, buf));
        }

        // Start the transfer.
        self.regs().lcd_user().modify(|_, w| {
            w.lcd_update().set_bit();
            w.lcd_start().set_bit()
        });

        Ok(DpiTransfer {
            dpi: ManuallyDrop::new(self),
            buffer_view: ManuallyDrop::new(buf.into_view()),
        })
    }
}

impl Dpi<'_, Blocking> {
    /// Maps DPI interrupt sources onto `LCD_CAM` interrupt sources.
    fn map_dpi_to_lcdcam(interrupts: EnumSet<DpiInterrupt>) -> EnumSet<LcdCamInterrupt> {
        let mut sources = EnumSet::new();
        for interrupt in interrupts {
            sources.insert(LcdCamInterrupt::from(interrupt));
        }
        sources
    }

    /// Maps asserted `LCD_CAM` interrupt sources onto [`DpiInterrupt`].
    ///
    /// Camera-only and I8080-only variants have no [`DpiInterrupt`]
    /// counterpart and are dropped.
    fn map_lcdcam_to_dpi(sources: EnumSet<LcdCamInterrupt>) -> EnumSet<DpiInterrupt> {
        let mut interrupts = EnumSet::new();
        for source in sources {
            if let Ok(interrupt) = DpiInterrupt::try_from(source) {
                interrupts.insert(interrupt);
            }
        }
        interrupts
    }

    /// Registers an interrupt handler for the `LCD_CAM` interrupt.
    ///
    /// The handler services the sources enabled by [`Self::listen`]. This
    /// replaces any previously registered `LCD_CAM` handler, including the
    /// handler bound by the async driver.
    #[instability::unstable]
    pub fn set_interrupt_handler(&mut self, handler: InterruptHandler) {
        for core in crate::system::Cpu::other() {
            crate::interrupt::disable(core, crate::peripherals::Interrupt::LCD_CAM);
        }
        crate::interrupt::bind_handler(crate::peripherals::Interrupt::LCD_CAM, handler);
    }

    /// Registers an interrupt handler for the DMA TX channel used by this
    /// driver.
    ///
    /// The handler services the sources enabled by [`Self::listen_dma`]. It
    /// runs on the DMA channel's own interrupt, separate from the `LCD_CAM`
    /// interrupt registered by [`Self::set_interrupt_handler`].
    ///
    /// Binding the handler disables listening for and clears all DMA TX
    /// interrupt sources. Call this method before [`Self::listen_dma`] and
    /// before [`Self::send`], which consumes the driver.
    #[instability::unstable]
    pub fn set_dma_interrupt_handler(&mut self, handler: InterruptHandler) {
        self.tx_channel.set_interrupt_handler(handler);
    }

    /// Listens for the given LCD interrupt sources.
    #[instability::unstable]
    pub fn listen(&mut self, interrupts: impl Into<EnumSet<DpiInterrupt>>) {
        Instance::listen(Self::map_dpi_to_lcdcam(interrupts.into()));
    }

    /// Stops listening for the given LCD interrupt sources.
    #[instability::unstable]
    pub fn unlisten(&mut self, interrupts: impl Into<EnumSet<DpiInterrupt>>) {
        Instance::unlisten(Self::map_dpi_to_lcdcam(interrupts.into()));
    }

    /// Returns the asserted LCD interrupt sources.
    #[instability::unstable]
    pub fn interrupts(&mut self) -> EnumSet<DpiInterrupt> {
        Self::map_lcdcam_to_dpi(Instance::interrupts())
    }

    /// Clears the given asserted LCD interrupt sources.
    #[instability::unstable]
    pub fn clear_interrupts(&mut self, interrupts: impl Into<EnumSet<DpiInterrupt>>) {
        Instance::clear_interrupts(Self::map_dpi_to_lcdcam(interrupts.into()));
    }

    /// Listens for the given DMA TX interrupt sources.
    ///
    /// Register a handler with [`Self::set_dma_interrupt_handler`] before
    /// calling this method.
    #[instability::unstable]
    pub fn listen_dma(&mut self, interrupts: impl Into<EnumSet<DmaTxInterrupt>>) {
        self.tx_channel.listen_out(interrupts.into());
    }

    /// Stops listening for the given DMA TX interrupt sources.
    #[instability::unstable]
    pub fn unlisten_dma(&mut self, interrupts: impl Into<EnumSet<DmaTxInterrupt>>) {
        self.tx_channel.unlisten_out(interrupts.into());
    }

    /// Returns the asserted DMA TX interrupt sources.
    #[instability::unstable]
    pub fn interrupts_dma(&mut self) -> EnumSet<DmaTxInterrupt> {
        self.tx_channel.pending_out_interrupts()
    }

    /// Clears the given asserted DMA TX interrupt sources.
    #[instability::unstable]
    pub fn clear_interrupts_dma(&mut self, interrupts: impl Into<EnumSet<DmaTxInterrupt>>) {
        self.tx_channel.clear_out(interrupts.into());
    }
}

/// Total mapping onto the peripheral's interrupt sources.
impl From<DpiInterrupt> for LcdCamInterrupt {
    fn from(value: DpiInterrupt) -> Self {
        match value {
            DpiInterrupt::Vsync => LcdCamInterrupt::LcdVsync,
        }
    }
}

/// Lossy reverse mapping that drops non-DPI [`LcdCamInterrupt`] variants.
impl TryFrom<LcdCamInterrupt> for DpiInterrupt {
    type Error = ();

    fn try_from(value: LcdCamInterrupt) -> Result<Self, ()> {
        match value {
            LcdCamInterrupt::LcdVsync => Ok(DpiInterrupt::Vsync),
            LcdCamInterrupt::LcdTransDone | LcdCamInterrupt::CamVsync | LcdCamInterrupt::CamHs => {
                Err(())
            }
        }
    }
}

/// Represents an ongoing (or potentially finished) transfer using the RGB LCD
/// interface
pub struct DpiTransfer<'d, BUF: DmaTxBuffer, Dm: DriverMode> {
    dpi: ManuallyDrop<Dpi<'d, Dm>>,
    buffer_view: ManuallyDrop<BUF::View>,
}

impl<'d, BUF: DmaTxBuffer, Dm: DriverMode> DpiTransfer<'d, BUF, Dm> {
    /// Returns the asserted LCD interrupt sources for this transfer.
    ///
    /// Each source is a latched flag, so repeated events before clearing are
    /// reported as one. This reads raw status and does not require interrupt
    /// listening to be enabled.
    #[instability::unstable]
    pub fn interrupts(&self) -> EnumSet<DpiInterrupt> {
        Dpi::map_lcdcam_to_dpi(Instance::interrupts())
    }

    /// Clears the selected LCD interrupt sources.
    #[instability::unstable]
    pub fn clear_interrupts(&self, interrupts: impl Into<EnumSet<DpiInterrupt>>) {
        Instance::clear_interrupts(Dpi::map_dpi_to_lcdcam(interrupts.into()));
    }

    /// Returns whether [`Self::wait`] will not block.
    pub fn is_done(&self) -> bool {
        self.dpi.regs().lcd_user().read().lcd_start().bit_is_clear()
    }

    /// Stops this transfer on the spot and returns the peripheral and buffer.
    pub fn stop(mut self) -> (Dpi<'d, Dm>, BUF::Final) {
        self.stop_peripherals();
        let (dpi, view) = self.release();
        (dpi, BUF::from_view(view))
    }

    /// Waits for the transfer to finish and returns the peripheral and buffer.
    ///
    /// If `next_frame_en` was specified as true in [`Dpi::send`], this waits
    /// for a DMA error.
    pub fn wait(mut self) -> (Result<(), DmaError>, Dpi<'d, Dm>, BUF::Final) {
        while !self.is_done() {
            core::hint::spin_loop();
        }

        // Stop the DMA.
        //
        // If the user sends more data to the DMA than the LCD_CAM needs for a single
        // frame, the DMA will still be running after the LCD_CAM stops.
        self.dpi.tx_channel.stop_transfer();

        // Note: There is no "done" interrupt to clear.

        let (dpi, view) = self.release();
        let result = if dpi.tx_channel.has_error() {
            Err(DmaError::DescriptorError)
        } else {
            Ok(())
        };

        (result, dpi, BUF::from_view(view))
    }

    fn release(mut self) -> (Dpi<'d, Dm>, BUF::View) {
        // SAFETY: Since forget is called on self, we know that self.dpi and
        // self.buffer_view won't be touched again.
        let result = unsafe {
            let dpi = ManuallyDrop::take(&mut self.dpi);
            let view = ManuallyDrop::take(&mut self.buffer_view);
            (dpi, view)
        };
        core::mem::forget(self);
        result
    }

    fn stop_peripherals(&mut self) {
        // Stop the LCD_CAM peripheral.
        self.dpi
            .regs()
            .lcd_user()
            .modify(|_, w| w.lcd_start().clear_bit());

        // Stop the DMA
        self.dpi.tx_channel.stop_transfer();

        // A transfer stopped in the middle of a frame leaves pixels in the DMA channel and in the
        // AFIFO. Without these resets, the next frame starts with them.
        self.dpi.tx_channel.tx_impl.reset();
        self.dpi
            .regs()
            .lcd_misc()
            .modify(|_, w| w.lcd_afifo_reset().set_bit());
    }
}

impl<BUF: DmaTxBuffer> DpiTransfer<'_, BUF, Blocking> {
    /// Listens for the given LCD interrupt sources.
    #[instability::unstable]
    pub fn listen(&self, interrupts: impl Into<EnumSet<DpiInterrupt>>) {
        Instance::listen(Dpi::map_dpi_to_lcdcam(interrupts.into()));
    }

    /// Stops listening for the given LCD interrupt sources.
    #[instability::unstable]
    pub fn unlisten(&self, interrupts: impl Into<EnumSet<DpiInterrupt>>) {
        Instance::unlisten(Dpi::map_dpi_to_lcdcam(interrupts.into()));
    }

    /// Listens for the given DMA TX interrupt sources.
    #[instability::unstable]
    pub fn listen_dma(&self, interrupts: impl Into<EnumSet<DmaTxInterrupt>>) {
        self.dpi.tx_channel.listen_out(interrupts.into());
    }

    /// Stops listening for the given DMA TX interrupt sources.
    #[instability::unstable]
    pub fn unlisten_dma(&self, interrupts: impl Into<EnumSet<DmaTxInterrupt>>) {
        self.dpi.tx_channel.unlisten_out(interrupts.into());
    }

    /// Returns the asserted DMA TX interrupt sources.
    #[instability::unstable]
    pub fn interrupts_dma(&self) -> EnumSet<DmaTxInterrupt> {
        self.dpi.tx_channel.pending_out_interrupts()
    }

    /// Clears the given asserted DMA TX interrupt sources.
    #[instability::unstable]
    pub fn clear_interrupts_dma(&self, interrupts: impl Into<EnumSet<DmaTxInterrupt>>) {
        self.dpi.tx_channel.clear_out(interrupts.into());
    }

    /// Waits for a pending LCD VSYNC event and clears it.
    ///
    /// If a VSYNC event is already pending, this returns immediately. The
    /// transfer must remain active for another VSYNC to occur. Clear
    /// [`DpiInterrupt::Vsync`] with [`Self::clear_interrupts`] first to wait for
    /// a fresh event.
    #[instability::unstable]
    pub fn wait_for_vsync(&mut self) {
        let vsync = LcdCamInterrupt::LcdVsync;
        while !Instance::interrupts().contains(vsync) {
            core::hint::spin_loop();
        }
        Instance::clear_interrupts(vsync.into());
    }
}

impl<BUF: DmaTxBuffer> DpiTransfer<'_, BUF, Async> {
    /// Waits for the next pending LCD VSYNC event and clears it.
    ///
    /// If a VSYNC event is already pending, this returns immediately. The
    /// transfer must remain active for another VSYNC to occur. Clear
    /// [`DpiInterrupt::Vsync`] with [`Self::clear_interrupts`] first to wait for
    /// a fresh event.
    #[instability::unstable]
    pub async fn wait_for_vsync(&mut self) {
        use core::{
            future::Future,
            pin::Pin,
            task::{Context, Poll},
        };

        #[must_use = "futures do nothing unless you `.await` or poll them"]
        struct VsyncFuture;

        impl Future for VsyncFuture {
            type Output = ();

            fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
                let vsync = LcdCamInterrupt::LcdVsync;
                if Instance::interrupts().contains(vsync) {
                    Instance::clear_interrupts(vsync.into());
                    Poll::Ready(())
                } else {
                    LCD_VSYNC_WAKER.register(cx.waker());
                    Instance::listen(vsync.into());
                    Poll::Pending
                }
            }
        }

        impl Drop for VsyncFuture {
            fn drop(&mut self) {
                Instance::unlisten(LcdCamInterrupt::LcdVsync.into());
            }
        }

        VsyncFuture.await
    }
}

impl<BUF: DmaTxBuffer, Dm: DriverMode> Deref for DpiTransfer<'_, BUF, Dm> {
    type Target = BUF::View;

    fn deref(&self) -> &Self::Target {
        &self.buffer_view
    }
}

impl<BUF: DmaTxBuffer, Dm: DriverMode> DerefMut for DpiTransfer<'_, BUF, Dm> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.buffer_view
    }
}

impl<BUF: DmaTxBuffer, Dm: DriverMode> Drop for DpiTransfer<'_, BUF, Dm> {
    fn drop(&mut self) {
        self.stop_peripherals();

        // SAFETY: This is Drop, we know that self.dpi and self.buf_view
        // won't be touched again.
        let view = unsafe {
            ManuallyDrop::drop(&mut self.dpi);
            ManuallyDrop::take(&mut self.buffer_view)
        };
        let _ = BUF::from_view(view);
    }
}

/// Configuration settings for the RGB/DPI interface.
#[non_exhaustive]
#[derive(Debug, Clone, Copy, PartialEq, procmacros::BuilderLite)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// Specifies the clock mode, including polarity and phase settings.
    clock_mode: ClockMode,

    /// The frequency of the pixel clock.
    frequency: Rate,

    /// Format of the byte data sent out.
    format: Format,

    /// Timing settings for the peripheral.
    timing: FrameTiming,

    /// The vsync signal level in IDLE state.
    vsync_idle_level: Level,

    /// The hsync signal level in IDLE state.
    hsync_idle_level: Level,

    /// The de signal level in IDLE state.
    de_idle_level: Level,

    /// If enabled, the hsync pulse will be sent out in vertical blanking lines.
    /// i.e. When no valid data is actually sent out. Otherwise, hysnc
    /// pulses will only be sent out in active region lines.
    hs_blank_en: bool,

    /// Disables blank region when LCD sends data out.
    disable_black_region: bool,

    /// The output LCD_DE is delayed by module clock LCD_CLK.
    de_mode: DelayMode,
    /// The output LCD_HSYNC is delayed by module clock LCD_CLK.
    hsync_mode: DelayMode,
    /// The output LCD_VSYNC is delayed by module clock LCD_CLK.
    vsync_mode: DelayMode,
    /// The output data bits are delayed by module clock LCD_CLK.
    output_bit_mode: DelayMode,
}

impl Default for Config {
    fn default() -> Self {
        Config {
            clock_mode: Default::default(),
            frequency: Rate::from_mhz(1),
            format: Default::default(),
            timing: Default::default(),
            vsync_idle_level: Level::Low,
            hsync_idle_level: Level::Low,
            de_idle_level: Level::Low,
            hs_blank_en: true,
            disable_black_region: false,
            de_mode: Default::default(),
            hsync_mode: Default::default(),
            vsync_mode: Default::default(),
            output_bit_mode: Default::default(),
        }
    }
}

/// Controls how the peripheral should treat data received from the DMA.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Format {
    /// Configures the bit order for data transmission.
    pub bit_order: BitOrder,

    /// Configures the byte order for data transmission.
    ///
    /// - In 8-bit mode, [ByteOrder::Inverted] means every two bytes are swapped.
    /// - In 16-bit mode, this controls the byte order (endianness).
    pub byte_order: ByteOrder,

    /// If true, the width of the output is 16 bits.
    /// Otherwise, the width of the output is 8 bits.
    pub enable_2byte_mode: bool,
}

/// The timing numbers for the driver to follow.
///
/// The names of the fields in this struct do not match what is typically found
/// in an LCD datasheet. Carefully read the doc on each field to understand what
/// to set it to.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FrameTiming {
    /// The horizontal total width of a frame (in units of PCLK).
    ///
    /// This should be greater than `horizontal_blank_front_porch` +
    /// `horizontal_active_width`.
    ///
    /// Max is 4096 (12 bits).
    pub horizontal_total_width: usize,

    /// The horizontal blank front porch of a frame (in units of PCLK).
    ///
    /// This is the number of PCLKs between the start of the line and the start
    /// of active data in the line.
    ///
    /// Includes `hsync_width`.
    ///
    /// Max is 2048 (11 bits).
    pub horizontal_blank_front_porch: usize,

    /// The horizontal active width of a frame. i.e. The number of pixels in a
    /// line. This is typically the horizontal resolution of the screen.
    ///
    /// Max is 4096 (12 bits).
    pub horizontal_active_width: usize,

    /// The vertical total height of a frame (in units of lines).
    ///
    /// This should be greater than `vertical_blank_front_porch` +
    /// `vertical_active_height`.
    ///
    /// Max is 1024 (10 bits).
    pub vertical_total_height: usize,

    /// The vertical blank front porch height of a frame (in units of lines).
    ///
    /// This is the number of (blank/invalid) lines before the start of the
    /// frame.
    ///
    /// Includes `vsync_width`.
    ///
    /// Max is 256 (8 bits).
    pub vertical_blank_front_porch: usize,

    /// The vertical active height of a frame. i.e. The number of lines in a
    /// frame. This is typically the vertical resolution of the screen.
    ///
    /// Max is 1024 (10 bits).
    pub vertical_active_height: usize,

    /// It is the width of LCD_VSYNC active pulse in a line (in units of lines).
    ///
    /// Max is 128 (7 bits).
    pub vsync_width: usize,

    /// The width of LCD_HSYNC active pulse in a line (in units of PCLK).
    ///
    /// This should be less than vertical_blank_front_porch, otherwise the hsync
    /// pulse will overlap with valid pixel data.
    ///
    /// Max is 128 (7 bits).
    pub hsync_width: usize,

    /// It is the position of LCD_HSYNC active pulse in a line (in units of
    /// PCLK).
    ///
    /// This should be less than horizontal_total_width.
    ///
    /// Max is 128 (7 bits).
    pub hsync_position: usize,
}
