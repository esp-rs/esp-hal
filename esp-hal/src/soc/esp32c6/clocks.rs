//! Clock tree definitions and implementations for ESP32-C6.
//!
//! Remarks:
//! - Enabling a clock node assumes it has first been configured. Some fixed clock nodes don't need
//!   to be configured.
//! - Some information may be assumed, e.g. the possibility to disable watchdog timers before clock
//!   configuration.
//! - Internal RC oscillators (136k RC_SLOW and 17.5M RC_FAST) are not calibrated here, this system
//!   can only give a rough estimate of their frequency. They can be calibrated separately using a
//!   known crystal frequency.
//! - Some of the SOC capabilities are not implemented: I2S external pad clock source, external 32k
//!   oscillator, LP_DYN_FAST_CLK, PCR_CPU_HS_120M_FORCE.
#![allow(dead_code, reason = "Some of this is bound to be unused")]
#![allow(missing_docs, reason = "Experimental")]

// TODO: This is a temporary place for this, should probably be moved into clocks_ll.

use crate::{
    efuse::ChipRevision,
    peripherals::{I2C_ANA_MST, LP_CLKRST, MODEM_LPCON, PCR, PMU, TIMG0},
    rtc_cntl::rtc::ICG_NOGATING_SLEEP,
    soc::{regi2c, xtal32k},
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
}

impl CpuClock {
    const PRESET_80: ClockConfig = ClockConfig {
        xtal_clk: None,
        soc_root_clk: Some(SocRootClkConfig::Pll),
        cpu_hs_div: Some(CpuHsDivConfig::new(CpuHsDivDivisor::_1)),
        cpu_ls_div: None, // Unused when root clock is PLL
        ahb_hs_div: Some(AhbHsDivConfig::new(AhbHsDivDivisor::_3)),
        ahb_ls_div: None, // Unused when root clock is PLL
        // Configures 80MHz MSPI clock
        mspi_fast_hs_clk: Some(MspiFastHsClkConfig::new(MspiFastHsClkDivisor::_5)),
        mspi_fast_ls_clk: None, // Unused when root clock is PLL
        apb_clk: Some(ApbClkConfig::new(ApbClkDivisor::_0)),
        ledc_sclk: Some(LedcSclkConfig::PllF80m),
        iomux_function_clock: Some(IomuxFunctionClockConfig::PllF80m),
        lp_fast_clk: Some(LpFastClkConfig::RcFastClk),
        lp_slow_clk: Some(xtal32k::default_lp_slow_clk()),
        ble_lp_clk: Some(BleLpClkConfig::Xtal),
        timg_calibration_clock: None,
    };
    const PRESET_160: ClockConfig = ClockConfig {
        xtal_clk: None,
        soc_root_clk: Some(SocRootClkConfig::Pll),
        cpu_hs_div: Some(CpuHsDivConfig::new(CpuHsDivDivisor::_0)),
        cpu_ls_div: None, // Unused when root clock is PLL
        ahb_hs_div: Some(AhbHsDivConfig::new(AhbHsDivDivisor::_3)),
        ahb_ls_div: None, // Unused when root clock is PLL
        // Configures 80MHz MSPI clock
        mspi_fast_hs_clk: Some(MspiFastHsClkConfig::new(MspiFastHsClkDivisor::_5)),
        mspi_fast_ls_clk: None, // Unused when root clock is PLL
        apb_clk: Some(ApbClkConfig::new(ApbClkDivisor::_0)),
        ledc_sclk: Some(LedcSclkConfig::PllF80m),
        iomux_function_clock: Some(IomuxFunctionClockConfig::PllF80m),
        lp_fast_clk: Some(LpFastClkConfig::RcFastClk),
        lp_slow_clk: Some(xtal32k::default_lp_slow_clk()),
        ble_lp_clk: Some(BleLpClkConfig::Xtal),
        timg_calibration_clock: None,
    };
}

impl From<CpuClock> for ClockConfig {
    fn from(value: CpuClock) -> ClockConfig {
        match value {
            CpuClock::_80MHz => CpuClock::PRESET_80,
            CpuClock::_160MHz => CpuClock::PRESET_160,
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
            _ => None,
        }
    }

    pub(crate) fn configure(mut self, clocks: &mut ClockTree) {
        if self.xtal_clk.is_none() {
            self.xtal_clk = Some(XtalClkConfig::_40);
        }

        // On ESP32C6, MSPI source clock's default HS divider leads to 120MHz, which is unusable
        // before calibration. Therefore, before switching SOC_ROOT_CLK to HS, we need to set
        // MSPI source clock HS divider to make it run at 80MHz after the switch.
        // PLL = 480MHz, so divider is 6.
        configure_mspi_fast_hs_clk(clocks, MspiFastHsClkConfig::new(MspiFastHsClkDivisor::_5));

        self.apply(clocks);
    }
}

// XTAL_CLK

fn configure_xtal_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<XtalClkConfig>,
    _config: XtalClkConfig,
) {
    // The stored configuration affects PLL settings instead.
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

fn enable_pll_clk_impl(_clocks: &mut ClockTree, en: bool) {
    if en {
        // TODO: these are WT fields, PAC should be fixed accordingly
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
            w.tie_low_xpd_bb_i2c().set_bit();
            w.tie_low_xpd_bbpll().set_bit();
            w.tie_low_xpd_bbpll_i2c().set_bit()
        });

        return;
    }

    regi2c::enable_master_clock();

    // BBPLL CALIBRATION START
    I2C_ANA_MST::regs().ana_conf0().modify(|_, w| {
        w.bbpll_stop_force_high().clear_bit();
        w.bbpll_stop_force_low().set_bit()
    });

    const DIV_REF: u8 = 0; // Do not divide reference clock
    const DCHGP: u8 = 5;
    const DCUR: u8 = 3;

    const I2C_BBPLL_OC_DCHGP_LSB: u32 = 4;
    const I2C_BBPLL_OC_DHREF_SEL_LSB: u32 = 4;
    const I2C_BBPLL_OC_DLREF_SEL_LSB: u32 = 6;

    const I2C_BBPLL_LREF: u8 = (DCHGP << I2C_BBPLL_OC_DCHGP_LSB) | DIV_REF;
    const I2C_BBPLL_DCUR: u8 =
        (1 << I2C_BBPLL_OC_DLREF_SEL_LSB) | (3 << I2C_BBPLL_OC_DHREF_SEL_LSB) | DCUR;

    regi2c::I2C_BBPLL_OC_REF.write_reg(I2C_BBPLL_LREF);
    regi2c::I2C_BBPLL_OC_DIV_REG.write_reg(8); // multiply 40MHz XTAL by 8+4
    regi2c::I2C_BBPLL_OC_DR1.write_field(0);
    regi2c::I2C_BBPLL_OC_DR3.write_field(0);
    regi2c::I2C_BBPLL_REG6.write_reg(I2C_BBPLL_DCUR);
    regi2c::I2C_BBPLL_OC_VCO_DBIAS.write_field(2);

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

// RC_FAST_CLK

fn enable_rc_fast_clk_impl(_clocks: &mut ClockTree, en: bool) {
    PMU::regs()
        .hp_sleep_lp_ck_power()
        .modify(|_, w| w.hp_sleep_xpd_fosc_clk().bit(en));
    // TODO: Should the digital clock gate be a different clock node?
    LP_CLKRST::regs()
        .clk_to_hp()
        .modify(|_, w| w.icg_hp_fosc().bit(en));
    crate::rom::ets_delay_us(5);
}

// XTAL32K_CLK

#[cfg(use_xtal32k)]
fn enable_xtal32k_clk_impl(_clocks: &mut ClockTree, en: bool) {
    LP_CLKRST::regs().xtal32k().write(|w| unsafe {
        w.dac_xtal32k().bits(3);
        w.dres_xtal32k().bits(3);
        w.dgm_xtal32k().bits(3);
        w.dbuf_xtal32k().bit(true)
    });

    PMU::regs()
        .hp_sleep_lp_ck_power()
        .modify(|_, w| w.hp_sleep_xpd_xtal32k().bit(en));

    // Enable for digital part
    // TODO: Should the digital clock gate be a different clock node?
    LP_CLKRST::regs()
        .clk_to_hp()
        .modify(|_, w| w.icg_hp_xtal32k().bit(en));
}

// OSC_SLOW_CLK

fn enable_osc_slow_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // TODO:
    // gpio_ll_input_enable(&GPIO, SOC_EXT_OSC_SLOW_GPIO_NUM);
    // REG_SET_BIT(LP_AON_GPIO_HOLD0_REG, BIT(SOC_EXT_OSC_SLOW_GPIO_NUM));
    todo!();

    // No need to configure anything else for OSC_SLOW_CLK
}

// RC_SLOW_CLK

fn enable_rc_slow_clk_impl(_clocks: &mut ClockTree, en: bool) {
    if en {
        // SCK_DCAP value controls tuning of 136k clock. The higher the value of DCAP, the lower the
        // frequency. There is no separate enable bit, just make sure the calibration value is set.
        const RTC_CNTL_SCK_DCAP_DEFAULT: u8 = 128;
        crate::soc::regi2c::I2C_DIG_REG_SCK_DCAP.write_reg(RTC_CNTL_SCK_DCAP_DEFAULT);
    }

    PMU::regs()
        .hp_sleep_lp_ck_power()
        .modify(|_, w| w.hp_sleep_xpd_rc32k().bit(en));

    // Enable for digital part
    LP_CLKRST::regs()
        .clk_to_hp()
        .modify(|_, w| w.icg_hp_osc32k().bit(en));
}

// HP_ROOT_CLK

fn enable_hp_root_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do, managed by hardware.
}

fn configure_hp_root_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<HpRootClkConfig>,
    _new_config: HpRootClkConfig,
) {
    // Nothing to do, managed by hardware.
}

// CPU_CLK

fn configure_cpu_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<CpuClkConfig>,
    _new_config: CpuClkConfig,
) {
    // Nothing to do, automatically managed by hardware.
}

// AHB_CLK

fn configure_ahb_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<AhbClkConfig>,
    _new_config: AhbClkConfig,
) {
    // Nothing to do, automatically managed by hardware.
}

// MSPI_FAST_CLK

fn enable_mspi_fast_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

fn configure_mspi_fast_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<MspiFastClkConfig>,
    _new_config: MspiFastClkConfig,
) {
    // Nothing to do, automatically managed by hardware.
}

// SOC_ROOT_CLK

fn enable_soc_root_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

fn configure_soc_root_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<SocRootClkConfig>,
    new_config: SocRootClkConfig,
) {
    PCR::regs().sysclk_conf().modify(|_, w| match new_config {
        SocRootClkConfig::Xtal => w.soc_clk_sel().xtal(),
        SocRootClkConfig::Pll => w.soc_clk_sel().pll(),
        SocRootClkConfig::RcFast => w.soc_clk_sel().rc_fast(),
    });
    update_rom_cpu_frequency();
}

/// `ets_delay_us` counts CPU cycles, so the ROM must know the CPU frequency.
fn update_rom_cpu_frequency() {
    esp_rom_sys::rom::ets_update_cpu_frequency_rom(cpu_clk_frequency() / 1_000_000);
}

// Idle frequency scaling. These functions write the registers, but do not change the
// configuration that the clock tree stores.

/// Switches SOC_ROOT_CLK to XTAL_CLK if it is the PLL. Returns whether the clock changed.
///
/// CPU_CLK, AHB_CLK and MSPI_FAST_CLK change to XTAL_CLK. APB_CLK changes to XTAL_CLK divided by
/// the APB divider.
#[cfg(idle_frequency_scaling)]
pub(crate) fn switch_cpu_clock_to_xtal(clocks: &mut ClockTree) -> bool {
    if clocks.soc_root_clk() != Some(SocRootClkConfig::Pll) {
        return false;
    }
    // The LS dividers have no effect while SOC_ROOT_CLK is the PLL.
    configure_cpu_ls_div_impl(clocks, None, CpuLsDivConfig::new(CpuLsDivDivisor::_0));
    configure_ahb_ls_div_impl(clocks, None, AhbLsDivConfig::new(AhbLsDivDivisor::_0));
    configure_mspi_fast_ls_clk_impl(
        clocks,
        None,
        MspiFastLsClkConfig::new(MspiFastLsClkDivisor::_0),
    );
    configure_soc_root_clk_impl(clocks, None, SocRootClkConfig::Xtal);
    true
}

/// Restores SOC_ROOT_CLK and the LS dividers that the clock tree configures.
#[cfg(idle_frequency_scaling)]
pub(crate) fn restore_cpu_clock(clocks: &mut ClockTree) {
    configure_soc_root_clk_impl(clocks, None, unwrap!(clocks.soc_root_clk()));
    if let Some(config) = clocks.cpu_ls_div() {
        configure_cpu_ls_div_impl(clocks, None, config);
    }
    if let Some(config) = clocks.ahb_ls_div() {
        configure_ahb_ls_div_impl(clocks, None, config);
    }
    if let Some(config) = clocks.mspi_fast_ls_clk() {
        configure_mspi_fast_ls_clk_impl(clocks, None, config);
    }
}

// CPU_HS_DIV

fn enable_cpu_hs_div_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

fn configure_cpu_hs_div_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<CpuHsDivConfig>,
    new_config: CpuHsDivConfig,
) {
    PCR::regs()
        .cpu_freq_conf()
        .modify(|_, w| unsafe { w.cpu_hs_div_num().bits(new_config.divisor() as u8) });
    update_rom_cpu_frequency();
}

// CPU_LS_DIV

fn enable_cpu_ls_div_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

fn configure_cpu_ls_div_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<CpuLsDivConfig>,
    new_config: CpuLsDivConfig,
) {
    PCR::regs()
        .cpu_freq_conf()
        .modify(|_, w| unsafe { w.cpu_ls_div_num().bits(new_config.divisor() as u8) });
    update_rom_cpu_frequency();
}

// AHB_HS_DIV

fn enable_ahb_hs_div_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

fn configure_ahb_hs_div_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<AhbHsDivConfig>,
    new_config: AhbHsDivConfig,
) {
    PCR::regs()
        .ahb_freq_conf()
        .modify(|_, w| unsafe { w.ahb_hs_div_num().bits(new_config.divisor() as u8) });
}

// AHB_LS_DIV

fn enable_ahb_ls_div_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

fn configure_ahb_ls_div_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<AhbLsDivConfig>,
    new_config: AhbLsDivConfig,
) {
    PCR::regs()
        .ahb_freq_conf()
        .modify(|_, w| unsafe { w.ahb_ls_div_num().bits(new_config.divisor() as u8) });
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

// MSPI_FAST_HS_CLK

fn enable_mspi_fast_hs_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do, automatically managed by hardware.
}

fn configure_mspi_fast_hs_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<MspiFastHsClkConfig>,
    new_config: MspiFastHsClkConfig,
) {
    PCR::regs()
        .mspi_clk_conf()
        .modify(|_, w| unsafe { w.mspi_fast_hs_div_num().bits(new_config.divisor() as u8) });
}

// MSPI_FAST_LS_CLK

fn enable_mspi_fast_ls_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do, automatically managed by hardware.
}

fn configure_mspi_fast_ls_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<MspiFastLsClkConfig>,
    new_config: MspiFastLsClkConfig,
) {
    PCR::regs()
        .mspi_clk_conf()
        .modify(|_, w| unsafe { w.mspi_fast_ls_div_num().bits(new_config.divisor() as u8) });
}

// PLL_F48M

fn enable_pll_f48m_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

// PLL_F80M

fn enable_pll_f80m_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

// PLL_F160M

fn enable_pll_f160m_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

// PLL_F240M

fn enable_pll_f240m_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

fn configure_iomux_function_clock_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<IomuxFunctionClockConfig>,
    new_config: IomuxFunctionClockConfig,
) {
    PCR::regs().iomux_clk_conf().modify(|_, w| {
        match new_config {
            IomuxFunctionClockConfig::PllF80m => w.iomux_func_clk_sel().pll_f80m(),
            IomuxFunctionClockConfig::RcFastClk => w.iomux_func_clk_sel().rc_fast(),
            IomuxFunctionClockConfig::XtalClk => w.iomux_func_clk_sel().xtal(),
        };
        w.iomux_func_clk_en().set_bit()
    });
}

// LEDC_SCLK

fn enable_ledc_sclk_impl(_clocks: &mut ClockTree, en: bool) {
    PCR::regs()
        .ledc_sclk_conf()
        .modify(|_, w| w.ledc_sclk_en().bit(en));
}

fn configure_ledc_sclk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<LedcSclkConfig>,
    new_config: LedcSclkConfig,
) {
    PCR::regs()
        .ledc_sclk_conf()
        .modify(|_, w| match new_config {
            LedcSclkConfig::PllF80m => w.ledc_sclk_sel().pll_f80m(),
            LedcSclkConfig::RcFastClk => w.ledc_sclk_sel().rc_fast(),
            LedcSclkConfig::XtalClk => w.ledc_sclk_sel().xtal(),
        });
}

// XTAL_D2_CLK

fn enable_xtal_d2_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do, the divider is always on.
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
            #[cfg(use_xtal32k)]
            LpSlowClkConfig::Xtal32k => 1,
            LpSlowClkConfig::RcSlow => 0,
            LpSlowClkConfig::OscSlow => 2,
        })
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
            McpwmFunctionClockConfig::PllF160m => w.pwm_clkm_sel().pll_f160m(),
            McpwmFunctionClockConfig::XtalClk => w.pwm_clkm_sel().xtal(),
            McpwmFunctionClockConfig::RcFastClk => w.pwm_clkm_sel().rc_fast(),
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
                ParlIoClkConfig::PllF240m => w.parl_clk_rx_sel().pll_f240m(),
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
                ParlIoClkConfig::PllF240m => w.parl_clk_tx_sel().pll_f240m(),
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
                AdcFunctionClockConfig::PllF80m => w.saradc_clkm_sel().pll_f80m(),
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
            RmtSclkConfig::PllF80m => w.sclk_sel().pll_f80m(),
            RmtSclkConfig::RcFastClk => w.sclk_sel().rc_fast(),
            RmtSclkConfig::XtalClk => w.sclk_sel().xtal(),
        });
    }
}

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
                TimgFunctionClockConfig::PllF80m => w.timer_clk_sel().pll_f80m(),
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
                TimgWdtClockConfig::PllF80m => w.wdt_clk_sel().pll_f80m(),
                TimgWdtClockConfig::RcFastClk => w.wdt_clk_sel().rc_fast(),
            });
    }
}

// BLE_LP_XTAL_CLK

/// Returns whether the BLE timer gets the crystal via the Wi-Fi power clock (crystal / 80).
fn ble_timer_uses_wifi_pwr_clk() -> bool {
    crate::soc::chip_revision_above(ChipRevision::from_combined(1))
}

// https://github.com/espressif/esp-idf/blob/ce2100d/components/esp_hw_support/modem/port/esp32c6/modem_clock_impl.c#L335-L348
fn enable_ble_lp_xtal_clk_impl(_clocks: &mut ClockTree, en: bool) {
    if !ble_timer_uses_wifi_pwr_clk() {
        return;
    }

    // `rtc::init` turns the Wi-Fi power clock on for good.
    MODEM_LPCON::regs()
        .clk_conf_power_st()
        .modify(|r, w| unsafe {
            let map = r.clk_wifipwr_st_map().bits();
            w.clk_wifipwr_st_map().bits(if en {
                map | ICG_NOGATING_SLEEP
            } else {
                map & !ICG_NOGATING_SLEEP
            })
        });
}

pub(crate) fn wifi_pwr_clk_runs_in_sleep() -> bool {
    let map = MODEM_LPCON::regs()
        .clk_conf_power_st()
        .read()
        .clk_wifipwr_st_map()
        .bits();
    (map & ICG_NOGATING_SLEEP) != 0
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
        BleLpClkConfig::Xtal => {
            let mut ratio = xtal_clk_frequency() / ble_lp_xtal_clk_frequency();
            if ble_timer_uses_wifi_pwr_clk() {
                ratio /= 80;
            }
            ratio - 1
        }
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
