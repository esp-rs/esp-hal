use crate::clock::ll::{
    ClockTree,
    UartBaudRateGeneratorConfig,
    UartFunctionClockConfig,
    UartFunctionClockSclk,
    UartInstance,
};

impl UartInstance {
    // UART_FUNCTION_CLOCK

    pub(crate) fn enable_function_clock_impl(self, _clocks: &mut ClockTree, _en: bool) {
        #[cfg(uart_has_sclk_divider)]
        {
            let regs = match self {
                #[cfg(soc_has_uart0)]
                Self::Uart0 => crate::peripherals::UART0::regs(),
                #[cfg(soc_has_uart1)]
                Self::Uart1 => crate::peripherals::UART1::regs(),
                #[cfg(soc_has_uart2)]
                Self::Uart2 => crate::peripherals::UART2::regs(),
            };

            regs.clk_conf().modify(|_, w| w.sclk_en().bit(_en));
        }
    }

    #[cfg(sleep_driver_supported)]
    pub(crate) fn uart0_function_clock_enabled() -> bool {
        cfg_select! {
            uart_has_sclk_divider => crate::peripherals::UART0::regs()
                .clk_conf()
                .read()
                .sclk_en()
                .bit(),
            _ => true,
        }
    }

    pub(crate) fn configure_function_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<UartFunctionClockConfig>,
        new_config: UartFunctionClockConfig,
    ) {
        let regs = match self {
            #[cfg(soc_has_uart0)]
            Self::Uart0 => crate::peripherals::UART0::regs(),
            #[cfg(soc_has_uart1)]
            Self::Uart1 => crate::peripherals::UART1::regs(),
            #[cfg(soc_has_uart2)]
            Self::Uart2 => crate::peripherals::UART2::regs(),
        };

        cfg_select! {
            uart_has_sclk_divider => {
                use crate::pac::uart0::clk_conf::SCLK_SEL;
                let sel = match new_config.sclk() {
                    #[cfg(esp32c2)]
                    UartFunctionClockSclk::PllF40m => SCLK_SEL::PllF40m,
                    #[cfg(any(esp32c3, esp32s3))]
                    UartFunctionClockSclk::Apb => SCLK_SEL::Apb,
                    UartFunctionClockSclk::RcFast => SCLK_SEL::RcFast,
                    UartFunctionClockSclk::Xtal => SCLK_SEL::Xtal,
                };

                regs.clk_conf().modify(|_, w| {
                    w.sclk_sel().variant(sel);
                    unsafe {
                        w.sclk_div_a().bits(0);
                        w.sclk_div_b().bits(0);
                        w.sclk_div_num().bits(new_config.div_num() as _)
                    }
                });
            }

            _ => {
                regs.conf0().modify(|_, w| {
                    if new_config.sclk() == UartFunctionClockSclk::Apb {
                        w.tick_ref_always_on().apb()
                    } else {
                        w.tick_ref_always_on().ref_tick()
                    }
                });
            }
        }
    }

    // UART_MEM_CLOCK

    pub(crate) fn enable_mem_clock_impl(self, _clocks: &mut ClockTree, _en: bool) {
        // Nothing to do.
    }

    // UART_BAUD_RATE_GENERATOR

    pub(crate) fn enable_baud_rate_generator_impl(self, _clocks: &mut ClockTree, _en: bool) {
        // Nothing to do.
    }

    pub(crate) fn configure_baud_rate_generator_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<UartBaudRateGeneratorConfig>,
        new_config: UartBaudRateGeneratorConfig,
    ) {
        let regs = match self {
            #[cfg(soc_has_uart0)]
            Self::Uart0 => crate::peripherals::UART0::regs(),
            #[cfg(soc_has_uart1)]
            Self::Uart1 => crate::peripherals::UART1::regs(),
            #[cfg(soc_has_uart2)]
            Self::Uart2 => crate::peripherals::UART2::regs(),
        };
        regs.clkdiv().write(|w| unsafe {
            w.clkdiv().bits(new_config.integral() as _);
            w.frag().bits(new_config.fractional() as _)
        });
    }
}
