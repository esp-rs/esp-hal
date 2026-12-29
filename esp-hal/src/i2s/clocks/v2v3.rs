use super::MclkFraction;
use crate::{
    clock::ll::{ClockTree, I2sClkConfig, I2sClkSclk, I2sInstance, I2sMclkOutConfig},
    pac::i2s0::{RegisterBlock, rx_clkm_conf::RX_CLK_SEL, tx_clkm_conf::TX_CLK_SEL},
};

fn tx_clk_sel(sclk: I2sClkSclk) -> TX_CLK_SEL {
    cfg_select! {
        esp32c3 => match sclk {
            I2sClkSclk::Xtal => TX_CLK_SEL::Xtal,
            I2sClkSclk::Pll160m => TX_CLK_SEL::PllF160m,
        },
        esp32s3 => match sclk {
            I2sClkSclk::Xtal => TX_CLK_SEL::Xtal,
            I2sClkSclk::PllD2 => TX_CLK_SEL::PllD2,
            I2sClkSclk::Pll160m => TX_CLK_SEL::PllF160m,
        },
    }
}

fn rx_clk_sel(sclk: I2sClkSclk) -> RX_CLK_SEL {
    cfg_select! {
        esp32c3 => match sclk {
            I2sClkSclk::Xtal => RX_CLK_SEL::Xtal,
            I2sClkSclk::Pll160m => RX_CLK_SEL::PllF160m,
        },
        esp32s3 => match sclk {
            I2sClkSclk::Xtal => RX_CLK_SEL::Xtal,
            I2sClkSclk::PllD2 => RX_CLK_SEL::PllD2,
            I2sClkSclk::Pll160m => RX_CLK_SEL::PllF160m,
        },
    }
}

impl I2sInstance {
    fn regs(self) -> &'static RegisterBlock {
        match self {
            Self::I2s0 => crate::peripherals::I2S0::regs(),
            #[cfg(soc_has_i2s1)]
            Self::I2s1 => unsafe {
                &*core::ptr::from_ref(crate::peripherals::I2S1::regs()).cast::<RegisterBlock>()
            },
        }
    }

    // I2S_TX_CLK

    pub(crate) fn enable_tx_clk_impl(self, _clocks: &mut ClockTree, en: bool) {
        self.regs().tx_clkm_conf().modify(|_, w| {
            w.clk_en().bit(en);
            w.tx_clk_active().bit(en)
        });
    }

    pub(crate) fn configure_tx_clk_impl(
        self,
        clocks: &mut ClockTree,
        _old_config: Option<I2sClkConfig>,
        new_config: I2sClkConfig,
    ) {
        // The divider can lose the fraction if the module clock is gated while the coefficients
        // change.
        let enabled = clocks.i2s_tx_clk_refcount[self as usize] > 0;
        self.enable_tx_clk_impl(clocks, true);
        self.set_tx_divider(new_config);
        if !enabled {
            self.enable_tx_clk_impl(clocks, false);
        }
    }

    fn set_tx_divider(self, new_config: I2sClkConfig) {
        let fraction = MclkFraction::new(new_config.div_a(), new_config.div_b());

        // The divider applies twice, unless each coefficient has a separate register write in
        // this sequence, with a small division before the target one.
        // See <https://github.com/espressif/esp-idf/commit/eedf7b24ec792696de81ddb33a8451da1064292e>.
        self.regs()
            .tx_clkm_conf()
            .modify(|_, w| unsafe { w.tx_clkm_div_num().bits(2) });
        self.regs()
            .tx_clkm_div_conf()
            .modify(|_, w| w.tx_clkm_div_yn1().clear_bit());
        self.regs()
            .tx_clkm_div_conf()
            .modify(|_, w| unsafe { w.tx_clkm_div_y().bits(1) });
        self.regs()
            .tx_clkm_div_conf()
            .modify(|_, w| unsafe { w.tx_clkm_div_z().bits(0) });
        self.regs()
            .tx_clkm_div_conf()
            .modify(|_, w| unsafe { w.tx_clkm_div_x().bits(0) });

        self.regs()
            .tx_clkm_div_conf()
            .modify(|_, w| w.tx_clkm_div_yn1().bit(fraction.yn1));
        self.regs()
            .tx_clkm_div_conf()
            .modify(|_, w| unsafe { w.tx_clkm_div_z().bits(fraction.z) });
        self.regs()
            .tx_clkm_div_conf()
            .modify(|_, w| unsafe { w.tx_clkm_div_y().bits(fraction.y) });
        self.regs()
            .tx_clkm_div_conf()
            .modify(|_, w| unsafe { w.tx_clkm_div_x().bits(fraction.x) });
        self.regs().tx_clkm_conf().modify(|_, w| {
            w.tx_clk_sel().variant(tx_clk_sel(new_config.sclk()));
            unsafe { w.tx_clkm_div_num().bits(new_config.div_num() as u8) }
        });
    }

    // I2S_RX_CLK

    pub(crate) fn enable_rx_clk_impl(self, _clocks: &mut ClockTree, en: bool) {
        self.regs()
            .rx_clkm_conf()
            .modify(|_, w| w.rx_clk_active().bit(en));
    }

    pub(crate) fn configure_rx_clk_impl(
        self,
        clocks: &mut ClockTree,
        _old_config: Option<I2sClkConfig>,
        new_config: I2sClkConfig,
    ) {
        // The divider can lose the fraction if the module clock is gated while the coefficients
        // change.
        let enabled = clocks.i2s_rx_clk_refcount[self as usize] > 0;
        self.enable_rx_clk_impl(clocks, true);
        self.set_rx_divider(new_config);
        if !enabled {
            self.enable_rx_clk_impl(clocks, false);
        }
    }

    fn set_rx_divider(self, new_config: I2sClkConfig) {
        let fraction = MclkFraction::new(new_config.div_a(), new_config.div_b());

        // The divider applies twice, unless each coefficient has a separate register write in
        // this sequence, with a small division before the target one.
        // See <https://github.com/espressif/esp-idf/commit/eedf7b24ec792696de81ddb33a8451da1064292e>.
        self.regs()
            .rx_clkm_conf()
            .modify(|_, w| unsafe { w.rx_clkm_div_num().bits(2) });
        self.regs()
            .rx_clkm_div_conf()
            .modify(|_, w| w.rx_clkm_div_yn1().clear_bit());
        self.regs()
            .rx_clkm_div_conf()
            .modify(|_, w| unsafe { w.rx_clkm_div_y().bits(1) });
        self.regs()
            .rx_clkm_div_conf()
            .modify(|_, w| unsafe { w.rx_clkm_div_z().bits(0) });
        self.regs()
            .rx_clkm_div_conf()
            .modify(|_, w| unsafe { w.rx_clkm_div_x().bits(0) });

        self.regs()
            .rx_clkm_div_conf()
            .modify(|_, w| w.rx_clkm_div_yn1().bit(fraction.yn1));
        self.regs()
            .rx_clkm_div_conf()
            .modify(|_, w| unsafe { w.rx_clkm_div_z().bits(fraction.z) });
        self.regs()
            .rx_clkm_div_conf()
            .modify(|_, w| unsafe { w.rx_clkm_div_y().bits(fraction.y) });
        self.regs()
            .rx_clkm_div_conf()
            .modify(|_, w| unsafe { w.rx_clkm_div_x().bits(fraction.x) });
        self.regs().rx_clkm_conf().modify(|_, w| {
            w.rx_clk_sel().variant(rx_clk_sel(new_config.sclk()));
            unsafe { w.rx_clkm_div_num().bits(new_config.div_num() as u8) }
        });
    }

    // I2S_MCLK_OUT

    pub(crate) fn enable_mclk_out_impl(self, _clocks: &mut ClockTree, _en: bool) {
        // The pad is driven as long as the selected module clock runs.
    }

    pub(crate) fn configure_mclk_out_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<I2sMclkOutConfig>,
        new_config: I2sMclkOutConfig,
    ) {
        self.regs().rx_clkm_conf().modify(|_, w| match new_config {
            I2sMclkOutConfig::Tx => w.mclk_sel().tx(),
            I2sMclkOutConfig::Rx => w.mclk_sel().rx(),
        });
    }
}
