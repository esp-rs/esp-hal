//! Clock tree definitions and implementations for ESP32-H2.
//!
//! Remarks:
//! - Enabling a clock node assumes it has first been configured. Some fixed clock nodes don't need
//!   to be configured.
//! - Some information may be assumed, e.g. the possibility to disable watchdog timers before clock
//!   configuration.
//! - Internal RC oscillators (130k RC_SLOW and 8M RC_FAST) are not calibrated here, this system can
//!   only give a rough estimate of their frequency. They can be calibrated separately using a known
//!   crystal frequency.
//! - Some of the SOC capabilities are not implemented.
#![allow(dead_code, reason = "Some of this is bound to be unused")]
#![allow(missing_docs, reason = "Experimental")]

// TODO: This is a temporary place for this, should probably be moved into clocks_ll.

use crate::{
    peripherals::{I2C_ANA_MST, LP_CLKRST, PCR, PMU, TIMG0},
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
    /// 32 MHz CPU clock, driven by the crystal
    _32MHz = 32,

    /// 48 MHz CPU clock, driven by the BBPLL
    _48MHz = 48,

    /// 64 MHz CPU clock, driven by the flash PLL
    _64MHz = 64,

    /// 96 MHz CPU clock, driven by the BBPLL
    #[default]
    _96MHz = 96,
}

impl CpuClock {
    const PRESET_32: ClockConfig = ClockConfig {
        xtal_clk: None,
        hp_root_clk: Some(HpRootClkConfig::Xtal),
        cpu_clk: Some(CpuClkConfig::new(0)),
        ahb_clk: Some(AhbClkConfig::new(0)),
        apb_clk: Some(ApbClkConfig::new(0)),
        crypto_clk: Some(CryptoClkConfig::PllF96m),
        iomux_function_clock: Some(IomuxFunctionClockConfig::PllF48m),
        lp_fast_clk: Some(LpFastClkConfig::RcFastClk),
        lp_slow_clk: Some(xtal32k::default_lp_slow_clk()),
        ble_lp_clk: Some(BleLpClkConfig::Xtal),
        timg_calibration_clock: None,
    };
    const PRESET_48: ClockConfig = ClockConfig {
        xtal_clk: None,
        hp_root_clk: Some(HpRootClkConfig::Pll96),
        cpu_clk: Some(CpuClkConfig::new(1)),
        ahb_clk: Some(AhbClkConfig::new(3)),
        apb_clk: Some(ApbClkConfig::new(0)),
        crypto_clk: Some(CryptoClkConfig::PllF96m),
        iomux_function_clock: Some(IomuxFunctionClockConfig::PllF48m),
        lp_fast_clk: Some(LpFastClkConfig::RcFastClk),
        lp_slow_clk: Some(xtal32k::default_lp_slow_clk()),
        ble_lp_clk: Some(BleLpClkConfig::Xtal),
        timg_calibration_clock: None,
    };
    const PRESET_64: ClockConfig = ClockConfig {
        xtal_clk: None,
        hp_root_clk: Some(HpRootClkConfig::Pll64),
        cpu_clk: Some(CpuClkConfig::new(0)),
        ahb_clk: Some(AhbClkConfig::new(1)),
        apb_clk: Some(ApbClkConfig::new(0)),
        crypto_clk: Some(CryptoClkConfig::PllF96m),
        iomux_function_clock: Some(IomuxFunctionClockConfig::PllF48m),
        lp_fast_clk: Some(LpFastClkConfig::RcFastClk),
        lp_slow_clk: Some(xtal32k::default_lp_slow_clk()),
        ble_lp_clk: Some(BleLpClkConfig::Xtal),
        timg_calibration_clock: None,
    };
    const PRESET_96: ClockConfig = ClockConfig {
        xtal_clk: None,
        hp_root_clk: Some(HpRootClkConfig::Pll96),
        cpu_clk: Some(CpuClkConfig::new(0)),
        ahb_clk: Some(AhbClkConfig::new(2)),
        apb_clk: Some(ApbClkConfig::new(0)),
        crypto_clk: Some(CryptoClkConfig::PllF96m),
        iomux_function_clock: Some(IomuxFunctionClockConfig::PllF48m),
        lp_fast_clk: Some(LpFastClkConfig::RcFastClk),
        lp_slow_clk: Some(xtal32k::default_lp_slow_clk()),
        ble_lp_clk: Some(BleLpClkConfig::Xtal),
        timg_calibration_clock: None,
    };
}

impl From<CpuClock> for ClockConfig {
    fn from(value: CpuClock) -> ClockConfig {
        match value {
            CpuClock::_32MHz => CpuClock::PRESET_32,
            CpuClock::_48MHz => CpuClock::PRESET_48,
            CpuClock::_64MHz => CpuClock::PRESET_64,
            CpuClock::_96MHz => CpuClock::PRESET_96,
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
            v if v == CpuClock::PRESET_32 => Some(CpuClock::_32MHz),
            v if v == CpuClock::PRESET_48 => Some(CpuClock::_48MHz),
            v if v == CpuClock::PRESET_64 => Some(CpuClock::_64MHz),
            v if v == CpuClock::PRESET_96 => Some(CpuClock::_96MHz),
            _ => None,
        }
    }

    pub(crate) fn configure(mut self, clocks: &mut ClockTree) {
        if self.xtal_clk.is_none() {
            self.xtal_clk = Some(XtalClkConfig::_32);
        }

        self.apply(clocks);
    }
}

// BUS_CLOCK_UPDATE

fn bus_clock_update_exit_impl(_group: &mut BusClockUpdate<'_>) {
    // "When selecting the clock source of HP_ROOT_CLK, or configuring the clock divisor for CPU_CLK
    // and AHB_CLK ..."
    update_bus_clocks();
}

// XTAL_CLK

fn configure_xtal_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<XtalClkConfig>,
    _config: XtalClkConfig,
) {
    // The stored configuration affects PLL settings instead.
}

// PLL_F96M_CLK

/// Configures and calibrates the BBPLL again.
///
/// The BBPLL loses its analog configuration while the PMU powers it down, for example in a light
/// sleep. ESP-IDF configures it again before it uses the PLL after a wake.
pub(crate) fn reconfigure_pll(clocks: &mut ClockTree) {
    if clocks.pll_f96m_clk_refcount > 0 {
        enable_pll_f96m_clk_impl(clocks, true);
    }
}

fn enable_pll_f96m_clk_impl(_clocks: &mut ClockTree, en: bool) {
    if en {
        PMU::regs().imm_hp_ck_power().modify(|_, w| {
            w.tie_high_xpd_bb_i2c().set_bit();
            w.tie_high_xpd_bbpll().set_bit();
            w.tie_high_xpd_bbpll_i2c().set_bit()
        });
        PMU::regs()
            .imm_hp_ck_power()
            .modify(|_, w| w.tie_high_global_bbpll_icg().set_bit());
    } else {
        PMU::regs()
            .imm_hp_ck_power()
            .modify(|_, w| w.tie_low_global_bbpll_icg().set_bit());
        PMU::regs().imm_hp_ck_power().modify(|_, w| {
            w.tie_low_xpd_bbpll().set_bit();
            w.tie_low_xpd_bbpll_i2c().set_bit()
        });

        return;
    }

    // BPPLL calibration start
    I2C_ANA_MST::regs().ana_conf0().modify(|_, w| {
        w.bbpll_stop_force_high().clear_bit();
        w.bbpll_stop_force_low().set_bit()
    });

    regi2c::I2C_BBPLL_OC_REF_DIV.write_field(0);
    regi2c::I2C_BBPLL_OC_DIV.write_field(1);
    regi2c::I2C_BBPLL_OC_DHREF_SEL.write_field(3);
    regi2c::I2C_BBPLL_OC_DLREF_SEL.write_field(1);

    // WAIT CALIBRATION DONE
    while I2C_ANA_MST::regs()
        .ana_conf0()
        .read()
        .cal_done()
        .bit_is_clear()
    {}

    // workaround bbpll calibration might stop early
    crate::rom::ets_delay_us(10);

    // BBPLL CALIBRATION STOP
    I2C_ANA_MST::regs().ana_conf0().modify(|_, w| {
        w.bbpll_stop_force_high().set_bit();
        w.bbpll_stop_force_low().clear_bit()
    });
}

// PLL_F64M_CLK - called Flash PLL in esp-idf

fn enable_pll_f64m_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

// PLL_F48M_CLK

fn enable_pll_f48m_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

// RC_FAST_CLK

fn enable_rc_fast_clk_impl(_clocks: &mut ClockTree, en: bool) {
    PMU::regs()
        .hp_sleep_lp_ck_power()
        .modify(|_, w| w.hp_sleep_xpd_fosc_clk().bit(en));
    // Enable for digital part
    LP_CLKRST::regs()
        .clk_to_hp()
        .modify(|_, w| w.icg_hp_fosc().bit(en));
}

// XTAL32K_CLK

#[cfg(use_xtal32k)]
fn enable_xtal32k_clk_impl(_clocks: &mut ClockTree, en: bool) {
    PMU::regs()
        .hp_sleep_lp_ck_power()
        .modify(|_, w| w.hp_sleep_xpd_xtal32k().bit(en));

    // Enable for digital part
    LP_CLKRST::regs()
        .clk_to_hp()
        .modify(|_, w| w.icg_hp_xtal32k().bit(en));
}

// OSC_SLOW_CLK

fn enable_osc_slow_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    unimplemented!()
}

// RC_SLOW_CLK

fn enable_rc_slow_clk_impl(_clocks: &mut ClockTree, en: bool) {
    if en {
        // SCK_DCAP value controls tuning of 136k clock. The higher the value of DCAP, the lower the
        // frequency. There is no separate enable bit, just make sure the calibration value is set.
        const RTC_CNTL_SCK_DCAP_DEFAULT: u8 = 85;
        crate::soc::regi2c::I2C_PMU_OC_SCK_DCAP.write_reg(RTC_CNTL_SCK_DCAP_DEFAULT);
    }

    PMU::regs()
        .hp_sleep_lp_ck_power()
        .modify(|_, w| w.hp_sleep_xpd_rc32k().bit(en));

    // Enable for digital part
    LP_CLKRST::regs()
        .clk_to_hp()
        .modify(|_, w| w.icg_hp_osc32k().bit(en));
}

// PLL_LP_CLK

#[cfg(use_xtal32k)]
fn enable_pll_lp_clk_impl(_clocks: &mut ClockTree, en: bool) {
    PMU::regs()
        .hp_sleep_lp_ck_power()
        .modify(|_, w| w.hp_sleep_xpd_lppll().bit(en));
}

// HP_ROOT_CLK

fn enable_hp_root_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do
}

fn configure_hp_root_clk_impl(
    _group: &mut BusClockUpdate<'_>,
    _old_config: Option<HpRootClkConfig>,
    new_config: HpRootClkConfig,
) {
    PCR::regs().sysclk_conf().modify(|_, w| match new_config {
        HpRootClkConfig::Pll96 => w.soc_clk_sel().pll_f96m(),
        HpRootClkConfig::Pll64 => w.soc_clk_sel().pll_f64m(),
        HpRootClkConfig::Xtal => w.soc_clk_sel().xtal(),
        HpRootClkConfig::RcFast => w.soc_clk_sel().rc_fast(),
    });
}

// Idle frequency scaling. These functions write the registers, but do not change the
// configuration that the clock tree stores.
//
// One bus clock update applies the root clock and both dividers together, so that CPU_CLK stays
// an integer multiple of AHB_CLK.

/// Switches HP_ROOT_CLK to XTAL_CLK if it is the PLL, with configured dividers that
/// [`restore_cpu_clock`] can restore. Returns whether the clock changed.
///
/// CPU_CLK and AHB_CLK change to XTAL_CLK. APB_CLK changes to XTAL_CLK divided by the APB divider.
#[cfg(idle_frequency_scaling)]
pub(crate) fn switch_cpu_clock_to_xtal(clocks: &mut ClockTree) -> bool {
    if !matches!(
        clocks.hp_root_clk(),
        Some(HpRootClkConfig::Pll96 | HpRootClkConfig::Pll64)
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

/// Restores HP_ROOT_CLK and the CPU and AHB dividers that the clock tree configures.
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

fn enable_cpu_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do
}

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

fn enable_ahb_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do
}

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

fn configure_iomux_function_clock_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<IomuxFunctionClockConfig>,
    new_config: IomuxFunctionClockConfig,
) {
    PCR::regs().iomux_clk_conf().modify(|_, w| {
        match new_config {
            IomuxFunctionClockConfig::XtalClk => w.iomux_func_clk_sel().xtal(),
            IomuxFunctionClockConfig::PllF48m => w.iomux_func_clk_sel().pll_f48m(),
        };
        w.iomux_func_clk_en().set_bit()
    });
}

// XTAL_D2_CLK

fn enable_xtal_d2_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

// LP_FAST_CLK

fn enable_lp_fast_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

fn configure_lp_fast_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<LpFastClkConfig>,
    new_config: LpFastClkConfig,
) {
    LP_CLKRST::regs()
        .lp_clk_conf()
        .modify(|_, w| match new_config {
            LpFastClkConfig::RcFastClk => w.fast_clk_sel().rc_fast(),
            LpFastClkConfig::XtalD2Clk => w.fast_clk_sel().xtal_d2(),
            #[cfg(use_xtal32k)]
            LpFastClkConfig::PllLpClk => w.fast_clk_sel().pll_lp(),
        });
}

// LP_SLOW_CLK

fn enable_lp_slow_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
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
            LpSlowClkConfig::OscSlow => 2,
        })
    });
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
    PCR::regs().sec_conf().modify(|_, w| match new_config {
        CryptoClkConfig::Xtal => w.sec_clk_sel().xtal(),
        CryptoClkConfig::RcFast => w.sec_clk_sel().rc_fast(),
        CryptoClkConfig::PllF64m => w.sec_clk_sel().pll_f64m(),
        CryptoClkConfig::PllF96m => w.sec_clk_sel().pll_f96m(),
    });
}

// TIMG_CALIBRATION_CLOCK

fn enable_timg_calibration_clock_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do, calibration clocks can only be selected. They are gated by the CALI_START
    // bit, which is managed by the calibration process.
}

fn configure_timg_calibration_clock_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<TimgCalibrationClockConfig>,
    new_config: TimgCalibrationClockConfig,
) {
    TIMG0::regs().rtccalicfg().modify(|_, w| match new_config {
        TimgCalibrationClockConfig::RcSlowClk => w.rtc_cali_clk_sel().rc_slow(),
        TimgCalibrationClockConfig::RcFastDivClk => w.rtc_cali_clk_sel().rc_fast(),
        #[cfg(use_xtal32k)]
        TimgCalibrationClockConfig::Xtal32kClk => w.rtc_cali_clk_sel().clk32k(),
    });
}

impl McpwmInstance {
    // MCPWM_FUNCTION_CLOCK

    fn enable_function_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        PCR::regs()
            .pwm_clk_conf()
            .modify(|_, w| w.pwm_clkm_en().bit(en));
    }

    fn configure_function_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<McpwmFunctionClockConfig>,
        new_config: McpwmFunctionClockConfig,
    ) {
        PCR::regs().pwm_clk_conf().modify(|_, w| match new_config {
            McpwmFunctionClockConfig::XtalClk => w.pwm_clkm_sel().xtal(),
            McpwmFunctionClockConfig::RcFastClk => w.pwm_clkm_sel().rc_fast(),
            McpwmFunctionClockConfig::PllF96m => w.pwm_clkm_sel().pll_f96m(),
        });
    }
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
        PCR::regs()
            .parl_clk_rx_conf()
            .modify(|_, w| match new_config {
                ParlIoClkConfig::XtalClk => w.parl_clk_rx_sel().xtal(),
                ParlIoClkConfig::RcFastClk => w.parl_clk_rx_sel().rc_fast(),
                ParlIoClkConfig::PllF96m => w.parl_clk_rx_sel().pll_f96m(),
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
        PCR::regs()
            .parl_clk_tx_conf()
            .modify(|_, w| match new_config {
                ParlIoClkConfig::XtalClk => w.parl_clk_tx_sel().xtal(),
                ParlIoClkConfig::RcFastClk => w.parl_clk_tx_sel().rc_fast(),
                ParlIoClkConfig::PllF96m => w.parl_clk_tx_sel().pll_f96m(),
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
        PCR::regs()
            .saradc_clkm_conf()
            .modify(|_, w| match new_config {
                AdcFunctionClockConfig::Xtal => w.saradc_clkm_sel().xtal(),
                AdcFunctionClockConfig::PllF96m => w.saradc_clkm_sel().pll_f96m(),
                AdcFunctionClockConfig::RcFast => w.saradc_clkm_sel().rc_fast(),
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
            .modify(|_, w| w.function_clk_en().bit(en));
    }
}
impl RmtInstance {
    // RMT_SCLK

    fn enable_sclk_impl(self, _clocks: &mut ClockTree, en: bool) {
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
        PCR::regs().rmt_sclk_conf().modify(|_, w| match new_config {
            RmtSclkConfig::XtalClk => w.sclk_sel().xtal(),
            RmtSclkConfig::RcFastClk => w.sclk_sel().rc_fast(),
        });
    }
}

// TIMG1_FUNCTION_CLOCK

impl TimgInstance {
    // TIMG_FUNCTION_CLOCK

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
        let timg = match self {
            TimgInstance::Timg0 => 0,
            TimgInstance::Timg1 => 1,
        };

        PCR::regs()
            .timergroup(timg)
            .timer_clk_conf()
            .modify(|_, w| match new_config {
                TimgFunctionClockConfig::XtalClk => w.timer_clk_sel().xtal(),
                TimgFunctionClockConfig::RcFastClk => w.timer_clk_sel().rc_fast(),
                TimgFunctionClockConfig::PllF48m => w.timer_clk_sel().pll_f48m(),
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
            .modify(|_, w| match new_config {
                TimgWdtClockConfig::XtalClk => w.wdt_clk_sel().xtal(),
                TimgWdtClockConfig::RcFastClk => w.wdt_clk_sel().rc_fast(),
                TimgWdtClockConfig::PllF48m => w.wdt_clk_sel().pll_f48m(),
            });
    }
}

// BLE_LP_XTAL_CLK

fn enable_ble_lp_xtal_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

// BLE_LP_RC_SLOW_CLK

fn enable_ble_lp_rc_slow_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do, divisor and mux are configured in BLE_LP_CLK
    // (see modem_clock_select_lp_clock_source() in modem_clock.c).
}

// BLE_LP_CLK

fn enable_ble_lp_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // ESP32-H2 has no BLE RTC timer clock gate.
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

    LP_CLKRST::regs().lpperi().modify(|_, w| unsafe {
        w.lp_sel_osc_slow()
            .bit(new_config == BleLpClkConfig::RcSlow);
        w.lp_sel_osc_fast().clear_bit();
        w.lp_sel_xtal().bit(new_config == BleLpClkConfig::Xtal);
        w.lp_sel_xtal32k().bit(sel_xtal32k);
        w.lp_bletimer_div_num().bits(divisor as u16);
        if sel_xtal32k {
            // 0 routes XTAL32K to the BLE timer 32 kHz input.
            w.lp_bletimer_32k_sel().bits(0);
        }
        w
    });
}
