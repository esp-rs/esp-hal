//! Low-power UART

#[cfg(not(lp_io_has_gpio_matrix))]
use crate::gpio::lp_io::LpFunction;
use crate::{
    gpio::{InputPin, LpPin, OutputPin, lp_io::low_level},
    peripherals::{LP_PERI, LP_UART},
    uart::{DataBits, Parity, RxError, StopBits, TxError},
};

const FIFO_SIZE: u16 = property!("lp_uart.ram_size");

/// Trait representing the LP_UART TX pin.
pub trait Tx: LpPin + OutputPin {
    #[doc(hidden)]
    fn connect_tx(&self);
}

/// Trait representing the LP_UART RX pin.
pub trait Rx: LpPin + InputPin {
    #[doc(hidden)]
    fn connect_rx(&self);
}

// Chips with an LP GPIO matrix can route the LP UART signals to any LP pin. When a pad's LP IO MUX
// has an LP UART function, use that; otherwise route through the matrix.
#[cfg(lp_io_has_gpio_matrix)]
for_each_lp_function! {
    (($_signal:ident, LP_GPIOn, $_pin:literal), $gpio:ident, $_af:ident, $_lp_in:tt $_lp_out:tt) => {
        impl Tx for crate::peripherals::$gpio<'_> {
            fn connect_tx(&self) {
                crate::gpio::lp_io::connect_output_signal(
                    self,
                    crate::gpio::lp_io::LpOutputSignal::LP_UART_TXD,
                );
            }
        }

        impl Rx for crate::peripherals::$gpio<'_> {
            fn connect_rx(&self) {
                crate::gpio::lp_io::connect_input_signal(
                    self,
                    crate::gpio::lp_io::LpInputSignal::LP_UART_RXD,
                );
            }
        }
    };
}

#[cfg(not(lp_io_has_gpio_matrix))]
for_each_lp_function! {
    (LP_UART_TXD, $gpio:ident, $af:ident) => {
        impl Tx for crate::peripherals::$gpio<'_> {
            fn connect_tx(&self) {
                // The output enable is left to the peripheral: selecting a function other than
                // LP GPIO takes the pad's direction out of the LP GPIO peripheral's hands.
                low_level::set_config(self.lp_number(), false, true, LpFunction::$af);
            }
        }
    };
    (LP_UART_RXD, $gpio:ident, $af:ident) => {
        impl Rx for crate::peripherals::$gpio<'_> {
            fn connect_rx(&self) {
                low_level::set_config(self.lp_number(), true, true, LpFunction::$af);
            }
        }
    };
}

/// LP-UART Configuration
#[derive(Debug, Clone, Copy, procmacros::BuilderLite)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub struct Config {
    /// The baud rate (speed) of the UART communication in bits per second
    /// (bps).
    baudrate: u32,
    /// Number of data bits in each frame (5, 6, 7, or 8 bits).
    data_bits: DataBits,
    /// Parity setting (None, Even, or Odd).
    parity: Parity,
    /// Number of stop bits in each frame (1, 1.5, or 2 bits).
    stop_bits: StopBits,
    /// Clock source used by the UART peripheral.
    #[builder_lite(unstable)]
    clock_source: ClockSource,
}

impl Default for Config {
    fn default() -> Config {
        Config {
            baudrate: 115_200,
            data_bits: Default::default(),
            parity: Default::default(),
            stop_bits: Default::default(),
            clock_source: Default::default(),
        }
    }
}

/// LP-UART clock source
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub enum ClockSource {
    /// RC_FAST_CLK clock source
    RcFast,

    #[doc = cfg_select! {
        esp32s31 => "XTAL clock source",
        _ => "XTAL_D2 clock source",
    }]
    #[default]
    Xtal,
}

/// LP-UART driver
pub struct LpUart {
    uart: LP_UART<'static>,
}

impl LpUart {
    /// Initializes the UART driver using the provided configuration.
    // TODO: CTS and RTS pins
    pub fn new(
        uart: LP_UART<'static>,
        config: Config,
        tx: impl Tx + 'static,
        rx: impl Rx + 'static,
    ) -> Self {
        // An unconnected RX pad must read as an idle line, not as a stream of frame errors.
        low_level::pullup_enable(rx.lp_number(), true);
        low_level::pulldown_enable(rx.lp_number(), false);
        rx.connect_rx();
        tx.connect_tx();

        cfg_select! {
            esp32p4 => {
                LP_PERI::regs()
                    .clk_en()
                    .modify(|_, w| w.ck_en_lp_uart().set_bit());
                let reset_en = LP_PERI::regs().reset_en();
                reset_en.modify(|_, w| w.rst_en_lp_uart().set_bit());
                reset_en.modify(|_, w| w.rst_en_lp_uart().clear_bit());
            }
            esp32s31 => {
                let uart_ctrl = LP_PERI::regs().uart_ctrl();
                uart_ctrl.modify(|_, w| w.lp_uart_clk_en().set_bit());
                uart_ctrl.modify(|_, w| w.lp_uart_rst_en().set_bit());
                uart_ctrl.modify(|_, w| w.lp_uart_rst_en().clear_bit());
            }
            _ => {
                LP_PERI::regs()
                    .clk_en()
                    .modify(|_, w| w.lp_uart_ck_en().set_bit());
                let reset_en = LP_PERI::regs().reset_en();
                reset_en.modify(|_, w| w.lp_uart_reset_en().set_bit());
                reset_en.modify(|_, w| w.lp_uart_reset_en().clear_bit());
            }
        }

        let mut me = Self { uart };
        let uart = me.uart.register_block();

        // Set UART mode - do nothing for LP

        // Disable UART parity
        // 8-bit world
        // 1-bit stop bit
        uart.conf0().modify(|_, w| unsafe {
            w.parity().clear_bit();
            w.parity_en().clear_bit();
            w.bit_num().bits(0x3);
            w.stop_bit_num().bits(0x1)
        });
        // Set tx idle
        uart.idle_conf()
            .modify(|_, w| unsafe { w.tx_idle_num().bits(0) });
        // Disable hw-flow control
        uart.hwfc_conf().modify(|_, w| w.rx_flow_en().clear_bit());

        // Override protocol parameters from the configuration
        // uart_hal_set_baudrate(&hal, cfg->uart_proto_cfg.baud_rate, sclk_freq);
        me.change_baud_internal(&config);
        // uart_hal_set_parity(&hal, cfg->uart_proto_cfg.parity);
        me.change_parity(config.parity);
        // uart_hal_set_data_bit_num(&hal, cfg->uart_proto_cfg.data_bits);
        me.change_data_bits(config.data_bits);
        // uart_hal_set_stop_bits(&hal, cfg->uart_proto_cfg.stop_bits);
        me.change_stop_bits(config.stop_bits);
        // uart_hal_set_tx_idle_num(&hal, LP_UART_TX_IDLE_NUM_DEFAULT);
        me.change_tx_idle(0); // LP_UART_TX_IDLE_NUM_DEFAULT == 0

        // Reset Tx/Rx FIFOs
        me.rxfifo_reset();
        me.txfifo_reset();
        me.clear_rx_errors();

        me
    }

    /// Returns whether the TX FIFO can accept more data.
    ///
    /// If this function returns `true`, [`Self::write`] will not block.
    pub fn write_ready(&self) -> bool {
        self.tx_fifo_count() < FIFO_SIZE
    }

    /// Writes bytes.
    ///
    /// Writes data to the TX FIFO, and blocks until the FIFO has room for at least one byte.
    ///
    /// Returns the number of bytes written to the FIFO. This may be less than the length of the
    /// provided data. Returns 0 only if the provided data is empty.
    pub fn write(&mut self, data: &[u8]) -> Result<usize, TxError> {
        if data.is_empty() {
            return Ok(0);
        }

        while !self.write_ready() {}

        let space = usize::from(FIFO_SIZE - self.tx_fifo_count());
        let to_write = space.min(data.len());
        let fifo = self.uart.register_block().fifo();
        for &byte in &data[..to_write] {
            fifo.write(|w| unsafe { w.rxfifo_rd_byte().bits(byte) });
        }

        Ok(to_write)
    }

    /// Flushes the transmit buffer.
    ///
    /// Blocks until all data in the TX FIFO has been transmitted.
    pub fn flush(&mut self) -> Result<(), TxError> {
        while self.tx_fifo_count() > 0 {}
        // The transmitter is idle for a short while after the last byte leaves the FIFO.
        crate::rom::ets_delay_us(10);
        while !self.is_tx_idle() {}
        Ok(())
    }

    /// Returns whether the RX FIFO has data.
    ///
    /// If this function returns `true`, [`Self::read`] will not block.
    pub fn read_ready(&self) -> bool {
        self.rx_fifo_count() > 0
    }

    /// Reads bytes.
    ///
    /// Reads the bytes from the RX FIFO into the provided buffer. If the FIFO is empty, blocks
    /// until data is available.
    ///
    /// Returns the number of bytes read into the buffer. This may be less than the length of the
    /// buffer. Returns 0 only if the provided buffer is empty.
    ///
    /// # Errors
    ///
    /// [`RxError`] when the hardware has detected an error since the last call. In that case no
    /// data is read. After [`RxError::FifoOverflowed`], the RX FIFO is empty.
    pub fn read(&mut self, buf: &mut [u8]) -> Result<usize, RxError> {
        if buf.is_empty() {
            return Ok(0);
        }

        loop {
            // Get the count first, so that a byte received after the error check is not read.
            let count = usize::from(self.rx_fifo_count());
            self.check_for_errors()?;
            if count > 0 {
                let to_read = count.min(buf.len());
                let fifo = self.uart.register_block().fifo();
                for byte in &mut buf[..to_read] {
                    *byte = fifo.read().rxfifo_rd_byte().bits();
                }
                return Ok(to_read);
            }
        }
    }

    fn check_for_errors(&mut self) -> Result<(), RxError> {
        let events = self.uart.register_block().int_raw().read();
        let error = if events.rxfifo_ovf().bit_is_set() {
            RxError::FifoOverflowed
        } else if events.glitch_det().bit_is_set() {
            RxError::GlitchOccurred
        } else if events.frm_err().bit_is_set() {
            RxError::FrameFormatViolated
        } else if events.parity_err().bit_is_set() {
            RxError::ParityMismatch
        } else {
            return Ok(());
        };

        self.clear_rx_errors();
        if error == RxError::FifoOverflowed {
            self.rxfifo_reset();
        }
        Err(error)
    }

    fn clear_rx_errors(&mut self) {
        self.uart.register_block().int_clr().write(|w| {
            w.rxfifo_ovf().clear_bit_by_one();
            w.glitch_det().clear_bit_by_one();
            w.frm_err().clear_bit_by_one();
            w.parity_err().clear_bit_by_one()
        });
    }

    fn tx_fifo_count(&self) -> u16 {
        u16::from(
            self.uart
                .register_block()
                .status()
                .read()
                .txfifo_cnt()
                .bits(),
        )
    }

    fn rx_fifo_count(&self) -> u16 {
        u16::from(
            self.uart
                .register_block()
                .status()
                .read()
                .rxfifo_cnt()
                .bits(),
        )
    }

    fn is_tx_idle(&self) -> bool {
        self.uart
            .register_block()
            .fsm_status()
            .read()
            .st_utx_out()
            .bits()
            == 0
    }

    fn rxfifo_reset(&mut self) {
        self.uart
            .register_block()
            .conf0()
            .modify(|_, w| w.rxfifo_rst().set_bit());
        self.update();

        self.uart
            .register_block()
            .conf0()
            .modify(|_, w| w.rxfifo_rst().clear_bit());
        self.update();
    }

    fn txfifo_reset(&mut self) {
        self.uart
            .register_block()
            .conf0()
            .modify(|_, w| w.txfifo_rst().set_bit());
        self.update();

        self.uart
            .register_block()
            .conf0()
            .modify(|_, w| w.txfifo_rst().clear_bit());
        self.update();
    }

    fn update(&mut self) {
        let register_block = self.uart.register_block();
        register_block
            .reg_update()
            .modify(|_, w| w.reg_update().set_bit());
        while register_block.reg_update().read().reg_update().bit_is_set() {
            // wait
        }
    }

    fn change_baud_internal(&mut self, config: &Config) {
        let clk = match config.clock_source {
            ClockSource::RcFast => crate::soc::clocks::rc_fast_clk_frequency(),
            ClockSource::Xtal => cfg_select! {
                esp32s31 => crate::soc::clocks::xtal_clk_frequency(),
                _ => crate::soc::clocks::xtal_d2_clk_frequency(),
            },
        };
        let xtal = config.clock_source == ClockSource::Xtal;

        let clk = cfg_select! {
            esp32p4 => {{
                LP_PERI::regs()
                    .core_clk_sel()
                    .modify(|_, w| unsafe { w.lp_uart_clk_sel().bits(u8::from(xtal)) });
                clk
            }}
            esp32s31 => {{
                // The 12-bit baud rate divider alone cannot reach low baud rates from XTAL.
                let pre_divider = clk.div_ceil(config.baudrate).div_ceil(0xFFF).clamp(1, 256);
                LP_PERI::regs().uart_ctrl().modify(|_, w| unsafe {
                    w.lp_uart_clk_sel().bits(u8::from(xtal));
                    w.lp_uart_clk_div_num().bits((pre_divider - 1) as u8)
                });
                clk / pre_divider
            }}
            _ => {{
                crate::peripherals::LP_CLKRST::regs()
                    .lpperi()
                    .modify(|_, w| w.lp_uart_clk_sel().bit(xtal));
                clk
            }}
        };
        self.uart.register_block().clk_conf().modify(|_, w| {
            w.rx_sclk_en().set_bit();
            w.tx_sclk_en().set_bit()
        });

        let divider = clk / config.baudrate;
        let divider = divider as u16;

        self.uart
            .register_block()
            .clkdiv()
            .write(|w| unsafe { w.clkdiv().bits(divider).frag().bits(0) });

        self.update();
    }

    /// Modifies UART baud rate and reset TX/RX fifo.
    pub fn change_baud(&mut self, config: &Config) {
        self.change_baud_internal(config);
        self.txfifo_reset();
        self.rxfifo_reset();
    }

    fn change_parity(&mut self, parity: Parity) -> &mut Self {
        if parity != Parity::None {
            self.uart
                .register_block()
                .conf0()
                .modify(|_, w| w.parity().bit((parity as u8 & 0x1) != 0));
        }

        self.uart
            .register_block()
            .conf0()
            .modify(|_, w| match parity {
                Parity::None => w.parity_en().clear_bit(),
                Parity::Even => w.parity_en().set_bit().parity().clear_bit(),
                Parity::Odd => w.parity_en().set_bit().parity().set_bit(),
            });

        self
    }

    fn change_data_bits(&mut self, data_bits: DataBits) -> &mut Self {
        self.uart
            .register_block()
            .conf0()
            .modify(|_, w| unsafe { w.bit_num().bits(data_bits as u8) });

        self.update();
        self
    }

    fn change_stop_bits(&mut self, stop_bits: StopBits) -> &mut Self {
        self.uart
            .register_block()
            .conf0()
            .modify(|_, w| unsafe { w.stop_bit_num().bits(stop_bits as u8 + 1) });

        self.update();
        self
    }

    fn change_tx_idle(&mut self, idle_num: u16) -> &mut Self {
        self.uart
            .register_block()
            .idle_conf()
            .modify(|_, w| unsafe { w.tx_idle_num().bits(idle_num) });

        self.update();
        self
    }
}
