//! Clock tree definitions and implementations for ESP32-C5.
//!
//! Remarks:
//! - Enabling a clock node assumes it has first been configured. Some fixed clock nodes don't need
//!   to be configured.
//! - Some information may be assumed, e.g. the possibility to disable watchdog timers before clock
//!   configuration.
//! - Internal RC oscillators (32K OSC_SLOW, 130k RC_SLOW and 20M RC_FAST) are not calibrated here,
//!   this system can only give a rough estimate of their frequency. They can be calibrated
//!   separately using a known crystal frequency.
//! - Some of the SOC capabilities are not implemented: I2S external pad clock source, external 32k
//!   oscillator, others.
#![allow(dead_code, reason = "Some of this is bound to be unused")]
#![allow(missing_docs, reason = "Experimental")]

// TODO: This is a temporary place for this, should probably be moved into clocks_ll.

use crate::{
    peripherals::{I2C_ANA_MST, LP_CLKRST, MODEM_LPCON, PCR, PMU},
    soc::{regi2c, update_bus_clocks, xtal32k},
};

define_clock_tree_types!();

/// Clock configuration options.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[allow(
    clippy::enum_variant_names,
    reason = "MHz suffix indicates physical unit."
)]
#[non_exhaustive]
pub enum CpuClock {
    /// 80 MHz CPU clock
    #[default]
    _80MHz  = 80,

    /// 160 MHz CPU clock
    _160MHz = 160,

    /// 240 MHz CPU clock
    _240MHz = 240,
}

impl CpuClock {
    const PRESET_80: ClockConfig = ClockConfig {
        xtal_clk: None,
        hp_root_clk: Some(HpRootClkConfig::PllF160m),
        cpu_clk: Some(CpuClkConfig::new(1)),
        ahb_clk: Some(AhbClkConfig::new(3)), // 40MHz - cannot exceed XTAL_CLK
        apb_clk: Some(ApbClkConfig::new(0)),
        lp_fast_clk: Some(LpFastClkConfig::RcFast),
        lp_slow_clk: Some(xtal32k::default_lp_slow_clk()),
        ble_lp_clk: Some(BleLpClkConfig::Xtal),
        crypto_clk: Some(CryptoClkConfig::PllF480m),
        iomux_function_clock: Some(IomuxFunctionClockConfig::PllF80m),
        timg_calibration_clock: None,
    };
    const PRESET_160: ClockConfig = ClockConfig {
        xtal_clk: None,
        hp_root_clk: Some(HpRootClkConfig::PllF160m),
        cpu_clk: Some(CpuClkConfig::new(0)),
        ahb_clk: Some(AhbClkConfig::new(3)), // 40MHz - cannot exceed XTAL_CLK
        apb_clk: Some(ApbClkConfig::new(0)),
        lp_fast_clk: Some(LpFastClkConfig::RcFast),
        lp_slow_clk: Some(xtal32k::default_lp_slow_clk()),
        ble_lp_clk: Some(BleLpClkConfig::Xtal),
        crypto_clk: Some(CryptoClkConfig::PllF480m),
        iomux_function_clock: Some(IomuxFunctionClockConfig::PllF80m),
        timg_calibration_clock: None,
    };
    const PRESET_240: ClockConfig = ClockConfig {
        xtal_clk: None,
        hp_root_clk: Some(HpRootClkConfig::PllF240m),
        cpu_clk: Some(CpuClkConfig::new(0)),
        ahb_clk: Some(AhbClkConfig::new(5)), // 40MHz - cannot exceed XTAL_CLK
        apb_clk: Some(ApbClkConfig::new(0)),
        lp_fast_clk: Some(LpFastClkConfig::RcFast),
        lp_slow_clk: Some(xtal32k::default_lp_slow_clk()),
        ble_lp_clk: Some(BleLpClkConfig::Xtal),
        crypto_clk: Some(CryptoClkConfig::PllF480m),
        iomux_function_clock: Some(IomuxFunctionClockConfig::PllF80m),
        timg_calibration_clock: None,
    };
}

impl From<CpuClock> for ClockConfig {
    fn from(value: CpuClock) -> ClockConfig {
        match value {
            CpuClock::_80MHz => CpuClock::PRESET_80,
            CpuClock::_160MHz => CpuClock::PRESET_160,
            CpuClock::_240MHz => CpuClock::PRESET_240,
        }
    }
}

impl Default for ClockConfig {
    fn default() -> Self {
        Self::from(CpuClock::default())
    }
}

impl ClockConfig {
    pub(crate) fn try_get_preset(self) -> Option<CpuClock> {
        match self {
            v if v == CpuClock::PRESET_80 => Some(CpuClock::_80MHz),
            v if v == CpuClock::PRESET_160 => Some(CpuClock::_160MHz),
            v if v == CpuClock::PRESET_240 => Some(CpuClock::_240MHz),
            _ => None,
        }
    }

    pub(crate) fn configure(mut self, clocks: &mut ClockTree) {
        if self.xtal_clk.is_none() {
            self.xtal_clk = Some(XtalClkConfig::_48);
        }

        self.apply(clocks);
    }
}

// BUS_CLOCK_UPDATE

fn bus_clock_update_exit_impl(_group: &mut BusClockUpdate<'_>) {
    update_bus_clocks();
}

// XTAL_CLK

fn configure_xtal_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<XtalClkConfig>,
    _config: XtalClkConfig,
) {
    // Nothing to do here.
}

// PLL_CLK

/// Configures and calibrates the BBPLL again.
///
/// The BBPLL loses its analog configuration while the PMU powers it down, for example in a light
/// sleep. ESP-IDF configures it again before it uses the PLL after a wake.
pub(crate) fn reconfigure_pll(clocks: &mut ClockTree) {
    if clocks.pll_clk_refcount > 0 {
        enable_pll_clk_impl(clocks, true);
    }
}

#[inline(always)]
fn enable_pll_clk_impl(_clocks: &mut ClockTree, en: bool) {
    if en {
        PMU::regs().imm_hp_ck_power().write(|w| {
            w.tie_high_xpd_bb_i2c().set_bit();
            w.tie_high_xpd_bbpll().set_bit();
            w.tie_high_xpd_bbpll_i2c().set_bit()
        });
        PMU::regs()
            .imm_hp_ck_power()
            .write(|w| w.tie_high_global_bbpll_icg().set_bit());
    } else {
        PMU::regs()
            .imm_hp_ck_power()
            .write(|w| w.tie_low_global_bbpll_icg().set_bit());
        PMU::regs().imm_hp_ck_power().write(|w| {
            w.tie_low_xpd_bb_i2c().set_bit();
            w.tie_low_xpd_bbpll().set_bit();
            w.tie_low_xpd_bbpll_i2c().set_bit()
        });

        return;
    }

    calibrate_bbpll();
}

/// Starts and calibrates the BBPLL, unless the CPU or MSPI already runs from it.
#[cfg(code_in_psram)]
#[inline(always)]
fn enable_pll_clk_early_impl(clocks: &mut ClockTree) {
    // The bootloader started and calibrated the BBPLL, and flash or the CPU runs from it.
    let pcr = PCR::regs();
    let cpu_uses_pll = pcr.sysclk_conf().read().soc_clk_sel().bits() >= 2;
    let mspi_uses_pll = pcr.mspi_clk_conf().read().mspi_func_clk_sel().bits() == 2;
    if !cpu_uses_pll && !mspi_uses_pll {
        enable_pll_clk_impl(clocks, true);
    }
}

/// Calibrates the BBPLL.
#[inline(always)]
fn calibrate_bbpll() {
    // Digital part - nothing to do here, PLL always runs at 480MHz

    // Analog part

    // BBPLL CALIBRATION START
    I2C_ANA_MST::regs().ana_conf0().modify(|_, w| {
        w.bbpll_stop_force_high().clear_bit();
        w.bbpll_stop_force_low().set_bit()
    });

    const DIV7_0: u8 = 10;
    const DR1: u8 = 1;
    const DR3: u8 = 1;
    const DIV_REF: u8 = 1; // Do not divide reference clock
    const DCHGP: u8 = 5;
    const DBIAS: u8 = 3;
    const HREF: u8 = 3;
    const LREF: u8 = 1;

    const I2C_BBPLL_OC_DCHGP_LSB: u32 = 4;
    const I2C_BBPLL_OC_DHREF_SEL_LSB: u32 = 4;
    const I2C_BBPLL_OC_DLREF_SEL_LSB: u32 = 6;

    const I2C_BBPLL_LREF: u8 = (DCHGP << I2C_BBPLL_OC_DCHGP_LSB) | DIV_REF;

    regi2c::I2C_BBPLL_OC_REF.write_reg(I2C_BBPLL_LREF);
    regi2c::I2C_BBPLL_OC_DIV_REG.write_reg(DIV7_0);
    regi2c::I2C_BBPLL_OC_DR1.write_field(DR1);
    regi2c::I2C_BBPLL_OC_DR3.write_field(DR3);
    regi2c::I2C_BBPLL_OC_DLREF_SEL.write_field(LREF);
    regi2c::I2C_BBPLL_OC_DHREF_SEL.write_field(HREF);
    regi2c::I2C_BBPLL_OC_VCO_DBIAS.write_field(DBIAS);

    // WAIT CALIBRATION DONE
    while I2C_ANA_MST::regs()
        .ana_conf0()
        .read()
        .cal_done()
        .bit_is_clear()
    {}
    crate::rom::ets_delay_us(10);

    // BBPLL CALIBRATION STOP
    I2C_ANA_MST::regs().ana_conf0().modify(|_, w| {
        w.bbpll_stop_force_high().set_bit();
        w.bbpll_stop_force_low().clear_bit()
    });
}

// RC_FAST_CLK

fn enable_rc_fast_clk_impl(_clocks: &mut ClockTree, en: bool) {
    LP_CLKRST::regs()
        .clk_to_hp()
        .modify(|_, w| w.icg_hp_fosc().bit(en));
}

// XTAL32K_CLK

#[cfg(use_xtal32k)]
fn enable_xtal32k_clk_impl(_clocks: &mut ClockTree, en: bool) {
    LP_CLKRST::regs()
        .clk_to_hp()
        .modify(|_, w| w.icg_hp_xtal32k().bit(en));
}

// OSC_SLOW_CLK

fn enable_osc_slow_clk_impl(_clocks: &mut ClockTree, en: bool) {
    LP_CLKRST::regs()
        .clk_to_hp()
        .modify(|_, w| w.icg_hp_osc32k().bit(en));
}

// RC_SLOW_CLK

fn enable_rc_slow_clk_impl(_clocks: &mut ClockTree, en: bool) {
    LP_CLKRST::regs()
        .clk_to_hp()
        .modify(|_, w| w.icg_hp_sosc().bit(en));
}

// PLL_F12M

fn enable_pll_f12m_impl(_clocks: &mut ClockTree, en: bool) {
    PCR::regs()
        .pll_div_clk_en()
        .modify(|_, w| w.pll_12m_clk_en().bit(en));
}

// PLL_F20M

fn enable_pll_f20m_impl(_clocks: &mut ClockTree, en: bool) {
    PCR::regs()
        .pll_div_clk_en()
        .modify(|_, w| w.pll_20m_clk_en().bit(en));
}

// PLL_F40M

fn enable_pll_f40m_impl(_clocks: &mut ClockTree, en: bool) {
    PCR::regs()
        .pll_div_clk_en()
        .modify(|_, w| w.pll_40m_clk_en().bit(en));
}

// PLL_F48M

fn enable_pll_f48m_impl(_clocks: &mut ClockTree, en: bool) {
    PCR::regs()
        .pll_div_clk_en()
        .modify(|_, w| w.pll_48m_clk_en().bit(en));
}

// PLL_F60M

fn enable_pll_f60m_impl(_clocks: &mut ClockTree, en: bool) {
    PCR::regs()
        .pll_div_clk_en()
        .modify(|_, w| w.pll_60m_clk_en().bit(en));
}

// PLL_F80M

fn enable_pll_f80m_impl(_clocks: &mut ClockTree, en: bool) {
    PCR::regs()
        .pll_div_clk_en()
        .modify(|_, w| w.pll_80m_clk_en().bit(en));
}

// PLL_F120M

fn enable_pll_f120m_impl(_clocks: &mut ClockTree, en: bool) {
    PCR::regs()
        .pll_div_clk_en()
        .modify(|_, w| w.pll_120m_clk_en().bit(en));
}

// PLL_F160M

fn enable_pll_f160m_impl(_clocks: &mut ClockTree, en: bool) {
    PCR::regs()
        .pll_div_clk_en()
        .modify(|_, w| w.pll_160m_clk_en().bit(en));
}

// PLL_F240M

fn enable_pll_f240m_impl(_clocks: &mut ClockTree, en: bool) {
    PCR::regs()
        .pll_div_clk_en()
        .modify(|_, w| w.pll_240m_clk_en().bit(en));
}

// HP_ROOT_CLK

fn enable_hp_root_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do here.
}

fn configure_hp_root_clk_impl(
    _group: &mut BusClockUpdate<'_>,
    _old_config: Option<HpRootClkConfig>,
    new_config: HpRootClkConfig,
) {
    // TODO: Limit AHB to ensure it's running at <= XTAL_CLK && CPU_CLK must be an integer multiple
    // of AHB
    PCR::regs().sysclk_conf().modify(|_, w| unsafe {
        w.soc_clk_sel().bits(match new_config {
            HpRootClkConfig::Xtal => 0,
            HpRootClkConfig::RcFast => 1,
            HpRootClkConfig::PllF160m => 2,
            HpRootClkConfig::PllF240m => 3,
        })
    });
}

// Idle frequency scaling. These functions write the registers, but do not change the
// configuration that the clock tree stores.
//
// One bus clock update applies the root clock and both dividers together, so that CPU_CLK stays
// an integer multiple of AHB_CLK, and AHB_CLK does not exceed XTAL_CLK.

/// Switches the CPU clock to XTAL_CLK if it comes from the PLL, with configured dividers that
/// [`restore_cpu_clock`] can restore. Returns whether the clock changed.
#[cfg(idle_frequency_scaling)]
pub(crate) fn switch_cpu_clock_to_xtal(clocks: &mut ClockTree) -> bool {
    if !matches!(
        clocks.hp_root_clk(),
        Some(HpRootClkConfig::PllF160m | HpRootClkConfig::PllF240m)
    ) || clocks.cpu_clk().is_none()
        || clocks.ahb_clk().is_none()
    {
        return false;
    }
    clocks.bus_clock_update(|group| {
        configure_hp_root_clk_impl(group, None, HpRootClkConfig::Xtal);
        configure_cpu_clk_impl(group, None, CpuClkConfig::new(0));
        configure_ahb_clk_impl(group, None, AhbClkConfig::new(0));
    });
    true
}

/// Restores the CPU clock that the clock tree configures.
#[cfg(idle_frequency_scaling)]
pub(crate) fn restore_cpu_clock(clocks: &mut ClockTree) {
    let ahb_clk = unwrap!(clocks.ahb_clk());
    let cpu_clk = unwrap!(clocks.cpu_clk());
    let hp_root_clk = unwrap!(clocks.hp_root_clk());
    clocks.bus_clock_update(|group| {
        configure_ahb_clk_impl(group, None, ahb_clk);
        configure_cpu_clk_impl(group, None, cpu_clk);
        configure_hp_root_clk_impl(group, None, hp_root_clk);
    });
}

// CPU_CLK

fn configure_cpu_clk_impl(
    _group: &mut BusClockUpdate<'_>,
    _old_config: Option<CpuClkConfig>,
    new_config: CpuClkConfig,
) {
    PCR::regs()
        .cpu_freq_conf()
        .modify(|_, w| unsafe { w.cpu_div_num().bits(new_config.divisor() as u8) });
}

// AHB_CLK

fn configure_ahb_clk_impl(
    _group: &mut BusClockUpdate<'_>,
    _old_config: Option<AhbClkConfig>,
    new_config: AhbClkConfig,
) {
    PCR::regs()
        .ahb_freq_conf()
        .modify(|_, w| unsafe { w.ahb_div_num().bits(new_config.divisor() as u8) });
}

// APB_CLK

fn enable_apb_clk_impl(_clocks: &mut ClockTree, en: bool) {
    crate::soc::enable_apb_frequency_reduction(!en);
}

fn configure_apb_clk_impl(
    _clocks: &mut ClockTree,
    old_config: Option<ApbClkConfig>,
    new_config: ApbClkConfig,
) {
    PCR::regs()
        .apb_freq_conf()
        .modify(|_, w| unsafe { w.apb_div_num().bits(new_config.divisor() as u8) });

    // No driver uses APB_CLK before the first configuration.
    if old_config.is_none() {
        crate::soc::enable_apb_frequency_reduction(true);
    }
}

// XTAL_D2_CLK

fn enable_xtal_d2_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do here.
}

// LP_FAST_CLK

fn enable_lp_fast_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do here.
}

fn configure_lp_fast_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<LpFastClkConfig>,
    new_config: LpFastClkConfig,
) {
    LP_CLKRST::regs().lp_clk_conf().modify(|_, w| unsafe {
        w.fast_clk_sel().bits(match new_config {
            LpFastClkConfig::RcFast => 0,
            LpFastClkConfig::XtalD2 => 1,
            LpFastClkConfig::Xtal => 2,
        })
    });
}

// LP_SLOW_CLK

fn enable_lp_slow_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do here.
}

fn configure_lp_slow_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<LpSlowClkConfig>,
    new_config: LpSlowClkConfig,
) {
    LP_CLKRST::regs().lp_clk_conf().modify(|_, w| unsafe {
        w.slow_clk_sel().bits(match new_config {
            LpSlowClkConfig::RcSlow => 0,
            #[cfg(use_xtal32k)]
            LpSlowClkConfig::Xtal32k => 1,
            // LpSlowClkConfig::Ext32k => 2,
            LpSlowClkConfig::OscSlow => 3,
        })
    });
}

// CRYPTO_PLL_DIV

fn enable_crypto_pll_div_impl(_clocks: &mut ClockTree, _en: bool) {
    // The divider is fixed in hardware, there is nothing to gate.
}

// CRYPTO_CLK

fn enable_crypto_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do here.
}

fn configure_crypto_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<CryptoClkConfig>,
    new_config: CryptoClkConfig,
) {
    PCR::regs().sec_conf().modify(|_, w| unsafe {
        w.sec_clk_sel().bits(match new_config {
            CryptoClkConfig::Xtal => 0,
            CryptoClkConfig::Fosc => 1,
            CryptoClkConfig::PllF480m => 2,
        })
    });
}

fn configure_iomux_function_clock_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<IomuxFunctionClockConfig>,
    new_config: IomuxFunctionClockConfig,
) {
    PCR::regs().iomux_clk_conf().modify(|_, w| unsafe {
        w.iomux_func_clk_sel().bits(match new_config {
            IomuxFunctionClockConfig::XtalClk => 0,
            IomuxFunctionClockConfig::RcFastClk => 1,
            IomuxFunctionClockConfig::PllF80m => 2,
        });
        w.iomux_func_clk_en().set_bit()
    });
}

// TIMG_CALIBRATION_CLOCK

fn enable_timg_calibration_clock_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do here.
}

fn configure_timg_calibration_clock_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<TimgCalibrationClockConfig>,
    new_config: TimgCalibrationClockConfig,
) {
    PCR::regs().ctrl_32k_conf().modify(|_, w| unsafe {
        w._32k_sel().bits(match new_config {
            TimgCalibrationClockConfig::OscSlowClk => 0,
            #[cfg(use_xtal32k)]
            TimgCalibrationClockConfig::Xtal32kClk => 1,
            // TimgCalibrationClockConfig::Ext32kClk => 2,
            TimgCalibrationClockConfig::RcSlowClk => 3,
            TimgCalibrationClockConfig::RcFastDivClk => 4,
        })
    });
}

impl ParlIoInstance {
    // PARL_IO_RX_CLOCK

    fn enable_rx_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        PCR::regs()
            .parl_clk_rx_conf()
            .modify(|_, w| w.parl_clk_rx_en().bit(en));
    }

    fn configure_rx_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<ParlIoClkConfig>,
        new_config: ParlIoClkConfig,
    ) {
        PCR::regs().parl_clk_rx_conf().modify(|_, w| unsafe {
            w.parl_clk_rx_sel().bits(match new_config {
                ParlIoClkConfig::XtalClk => 0,
                ParlIoClkConfig::RcFastClk => 1,
                ParlIoClkConfig::PllF240m => 2,
            })
        });
    }

    // PARL_IO_TX_CLOCK

    fn enable_tx_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        PCR::regs()
            .parl_clk_tx_conf()
            .modify(|_, w| w.parl_clk_tx_en().bit(en));
    }

    fn configure_tx_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<ParlIoClkConfig>,
        new_config: ParlIoClkConfig,
    ) {
        PCR::regs().parl_clk_tx_conf().modify(|_, w| unsafe {
            w.parl_clk_tx_sel().bits(match new_config {
                ParlIoClkConfig::XtalClk => 0,
                ParlIoClkConfig::RcFastClk => 1,
                ParlIoClkConfig::PllF240m => 2,
            })
        });
    }
}

impl AdcInstance {
    // ADC_FUNCTION_CLOCK

    fn enable_function_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        PCR::regs()
            .saradc_clkm_conf()
            .modify(|_, w| w.saradc_clkm_en().bit(en));
    }

    fn configure_function_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<AdcFunctionClockConfig>,
        new_config: AdcFunctionClockConfig,
    ) {
        PCR::regs().saradc_clkm_conf().modify(|_, w| unsafe {
            w.saradc_clkm_sel().bits(match new_config {
                AdcFunctionClockConfig::Xtal => 0,
                AdcFunctionClockConfig::RcFast => 1,
                AdcFunctionClockConfig::PllF80m => 2,
            })
        });
    }
}

impl PcntInstance {
    // PCNT_FUNCTION_CLOCK

    fn enable_function_clock_impl(self, _clocks: &mut ClockTree, _en: bool) {
        // Nothing to do.
    }
}

impl SdmInstance {
    // SDM_FUNCTION_CLOCK

    fn enable_function_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        crate::peripherals::GPIO_SD::regs()
            .sigmadelta_misc()
            .modify(|_, w| w.sigmadelta_clk_en().bit(en));
    }
}
impl RmtInstance {
    // RMT_SCLK

    fn enable_sclk_impl(self, _clocks: &mut ClockTree, en: bool) {
        PCR::regs().rmt_pd_ctrl().modify(|_, w| {
            w.rmt_mem_force_pu().bit(en);
            w.rmt_mem_force_pd().bit(!en)
        });

        PCR::regs()
            .rmt_sclk_conf()
            .modify(|_, w| w.sclk_en().bit(en));
    }

    fn configure_sclk_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<RmtSclkConfig>,
        new_config: RmtSclkConfig,
    ) {
        PCR::regs().rmt_sclk_conf().modify(|_, w| unsafe {
            w.sclk_sel().bits(match new_config {
                RmtSclkConfig::XtalClk => 0,
                RmtSclkConfig::RcFastClk => 1,
                RmtSclkConfig::PllF80m => 2,
            })
        });
    }
}

impl TimgInstance {
    // TIMG_FUNCTION_CLOCK

    // TIMG0_FUNCTION_CLOCK

    fn enable_function_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        let timg = match self {
            TimgInstance::Timg0 => 0,
            TimgInstance::Timg1 => 1,
        };
        PCR::regs()
            .timergroup(timg)
            .timer_clk_conf()
            .modify(|_, w| w.timer_clk_en().bit(en));
    }

    fn configure_function_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<TimgFunctionClockConfig>,
        new_config: TimgFunctionClockConfig,
    ) {
        // TODO: add variants to PAC
        let timg = match self {
            TimgInstance::Timg0 => 0,
            TimgInstance::Timg1 => 1,
        };
        PCR::regs()
            .timergroup(timg)
            .timer_clk_conf()
            .modify(|_, w| unsafe {
                w.timer_clk_sel().bits(match new_config {
                    TimgFunctionClockConfig::XtalClk => 0,
                    TimgFunctionClockConfig::RcFastClk => 1,
                    TimgFunctionClockConfig::PllF80m => 2,
                })
            });
    }

    // TIMG_WDT_CLOCK

    fn enable_wdt_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        let timg = match self {
            TimgInstance::Timg0 => 0,
            TimgInstance::Timg1 => 1,
        };
        PCR::regs()
            .timergroup(timg)
            .wdt_clk_conf()
            .modify(|_, w| w.wdt_clk_en().bit(en));
    }

    fn configure_wdt_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<TimgWdtClockConfig>,
        new_config: TimgWdtClockConfig,
    ) {
        let timg = match self {
            TimgInstance::Timg0 => 0,
            TimgInstance::Timg1 => 1,
        };
        PCR::regs()
            .timergroup(timg)
            .wdt_clk_conf()
            .modify(|_, w| unsafe {
                w.wdt_clk_sel().bits(match new_config {
                    TimgWdtClockConfig::XtalClk => 0,
                    TimgWdtClockConfig::RcFastClk => 1,
                    TimgWdtClockConfig::PllF80m => 2,
                })
            });
    }
}

impl MspiInstance {
    // MSPI_FUNCTION_CLOCK

    fn enable_function_clock_impl(self, clocks: &mut ClockTree, en: bool) {
        // Flash runs from this clock, so a release does not turn it off. The register changes only
        // while the node is requested, because a request starts the new source first.
        if en {
            crate::psram::set_core_clock(unwrap!(clocks.mspi_function_clock[self as usize]));
        }
    }

    fn configure_function_clock_impl(
        self,
        clocks: &mut ClockTree,
        _old_config: Option<MspiFunctionClockConfig>,
        new_config: MspiFunctionClockConfig,
    ) {
        if clocks.mspi_function_clock_refcount[self as usize] > 0 {
            crate::psram::set_core_clock(new_config);
        }
    }

    #[cfg(code_in_psram)]
    #[inline(always)]
    fn configure_function_clock_early_impl(
        self,
        _clocks: &mut ClockTree,
        _config: MspiFunctionClockConfig,
    ) {
        // The request starts the source first, and then `enable_function_clock_early_impl` selects
        // it.
    }

    #[cfg(code_in_psram)]
    #[inline(always)]
    fn enable_function_clock_early_impl(self, clocks: &mut ClockTree) {
        if let Some(config) = clocks.mspi_function_clock[self as usize] {
            crate::psram::set_core_clock(config);
        }
    }
}

impl TwaiInstance {
    // TWAI_FUNCTION_CLOCK

    pub(crate) fn enable_function_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        match self {
            TwaiInstance::Twai0 => PCR::regs()
                .twai0_func_clk_conf()
                .modify(|_, w| w.twai0_func_clk_en().bit(en)),
            TwaiInstance::Twai1 => PCR::regs()
                .twai1_func_clk_conf()
                .modify(|_, w| w.twai1_func_clk_en().bit(en)),
        };
    }

    pub(crate) fn configure_function_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<TwaiFunctionClockConfig>,
        new_config: TwaiFunctionClockConfig,
    ) {
        // ESP32-C5 TRM 38.3.1: 0 = XTAL_CLK (reset default), 1 = PLL_F80M_CLK.
        let sel = match new_config {
            TwaiFunctionClockConfig::Xtal => false,
            TwaiFunctionClockConfig::PllF80m => true,
        };
        match self {
            TwaiInstance::Twai0 => PCR::regs()
                .twai0_func_clk_conf()
                .modify(|_, w| w.twai0_func_clk_sel().bit(sel)),
            TwaiInstance::Twai1 => PCR::regs()
                .twai1_func_clk_conf()
                .modify(|_, w| w.twai1_func_clk_sel().bit(sel)),
        };
    }
}

// BLE_LP_XTAL_CLK

fn enable_ble_lp_xtal_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

// BLE_LP_RC_SLOW_CLK

fn enable_ble_lp_rc_slow_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do, divisor and gate are configured in BLE_LP_CLK
    // (see modem_clock_select_lp_clock_source() in modem_clock.c).
}

// BLE_LP_CLK

fn enable_ble_lp_clk_impl(_clocks: &mut ClockTree, en: bool) {
    MODEM_LPCON::regs()
        .clk_conf()
        .modify(|_, w| w.clk_lp_timer_en().bit(en));
}

fn configure_ble_lp_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<BleLpClkConfig>,
    new_config: BleLpClkConfig,
) {
    let divisor = match new_config {
        BleLpClkConfig::Xtal => xtal_clk_frequency() / ble_lp_xtal_clk_frequency() - 1,
        // Divided by 5 (div_num = 4), see esp_bt_rtc_slow_clk_select() in bt.c.
        BleLpClkConfig::RcSlow => rc_slow_clk_frequency() / ble_lp_rc_slow_clk_frequency() - 1,
        #[cfg(use_xtal32k)]
        BleLpClkConfig::Xtal32k => 0,
    };
    let sel_xtal32k = cfg_select! {
        use_xtal32k => new_config == BleLpClkConfig::Xtal32k,
        _ => false,
    };

    MODEM_LPCON::regs()
        .test_conf()
        .modify(|_, w| w.clk_en().set_bit());

    MODEM_LPCON::regs().lp_timer_conf().modify(|_, w| unsafe {
        w.clk_lp_timer_sel_osc_slow()
            .bit(new_config == BleLpClkConfig::RcSlow);
        w.clk_lp_timer_sel_osc_fast().clear_bit();
        w.clk_lp_timer_sel_xtal()
            .bit(new_config == BleLpClkConfig::Xtal);
        w.clk_lp_timer_sel_xtal32k().bit(sel_xtal32k);
        w.clk_lp_timer_div_num().bits(divisor as u16)
    });

    if sel_xtal32k {
        // 0 routes XTAL32K to the modem 32 kHz input.
        MODEM_LPCON::regs()
            .modem_32k_clk_conf()
            .modify(|_, w| unsafe { w.clk_modem_32k_sel().bits(0) });
    }
}
