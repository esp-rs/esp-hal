//! Clock tree for ESP32-P4X (chip revision v3.x / eco5).
//!
//! CPLL: 400 MHz (eco5 default), 360 MHz (conservative)
//! SPLL: 480 MHz (peripheral clocks)
//! MPLL: 400 MHz (PSRAM, media)
//! XTAL: 40 MHz
//!
//! Clock hierarchy: XTAL -> CPLL -> CPU_ROOT -> CPU/APB dividers
//! SPLL -> PLL_F240M/160M/120M/80M/20M (peripheral clocks)
#![allow(dead_code, reason = "Clock functions called from generated macro code")]
#![allow(
    missing_docs,
    reason = "Clock-tree types come from a generated macro that does not emit doc strings"
)]
#![allow(
    clippy::enum_variant_names,
    reason = "CPU frequency variant names follow the chip-spec MHz convention"
)]

use crate::{
    peripherals::{HP_SYS_CLKRST, LP_AON_CLKRST, PMU},
    soc::{regi2c, update_bus_clocks},
};

define_clock_tree_types!();

/// CPU clock frequency presets for ESP32-P4.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum CpuClock {
    /// 400 MHz CPU clock (eco5 / v3.x maximum)
    /// CPLL -> CPU_ROOT -> CPU/1, APB divider /4 = 100 MHz
    _400MHz = 400,

    /// 200 MHz CPU clock (low power)
    /// CPLL -> CPU_ROOT -> CPU/2, APB /2 = 100 MHz
    _200MHz = 200,

    /// 100 MHz CPU clock (ultra low power)
    /// CPLL -> CPU_ROOT -> CPU/4, APB /1 = 100 MHz
    #[default]
    _100MHz = 100,
}

impl CpuClock {
    // Preset: 400 MHz CPU, 100 MHz APB
    const PRESET_400: ClockConfig = ClockConfig {
        cpu_root_clk: Some(CpuRootClkConfig::Cpll),
        cpll_clk: Some(CpllClkConfig::_400),
        mpll_clk: Some(MpllClkConfig::_500),
        cpu_clk: Some(CpuClkConfig::new(0)), // /1 = 400 MHz
        mem_clk: Some(MemClkConfig::new(1)), // /2 = 200 MHz
        sys_clk: Some(SysClkConfig::new(0)), // /1 = 200 MHz
        apb_clk: Some(ApbClkConfig::new(1)), // /2 = 100 MHz
        crypto_clk: Some(CryptoClkConfig::PllF240m),
        iomux_function_clock: Some(IomuxFunctionClockConfig::new(
            IomuxFunctionClockSource::PllF80m,
            0,
        )),
        lp_fast_clk: Some(LpFastClkConfig::RcFast),
        lp_slow_clk: Some(LpSlowClkConfig::RcSlow),
        lp_peri_clk: None,
        timg_calibration_clock: None,
    };

    // TODO: 360 MHz preset

    const PRESET_200: ClockConfig = ClockConfig {
        cpu_root_clk: Some(CpuRootClkConfig::Cpll),
        cpll_clk: Some(CpllClkConfig::_400),
        mpll_clk: Some(MpllClkConfig::_500),
        cpu_clk: Some(CpuClkConfig::new(1)), // /2 = 200 MHz
        mem_clk: Some(MemClkConfig::new(0)), // /1 = 200 MHz
        sys_clk: Some(SysClkConfig::new(0)), // /1 = 200 MHz
        apb_clk: Some(ApbClkConfig::new(1)), // /2 = 100 MHz
        crypto_clk: Some(CryptoClkConfig::PllF240m),
        iomux_function_clock: Some(IomuxFunctionClockConfig::new(
            IomuxFunctionClockSource::PllF80m,
            0,
        )),
        lp_fast_clk: Some(LpFastClkConfig::RcFast),
        lp_slow_clk: Some(LpSlowClkConfig::RcSlow),
        lp_peri_clk: None,
        timg_calibration_clock: None,
    };

    const PRESET_100: ClockConfig = ClockConfig {
        cpu_root_clk: Some(CpuRootClkConfig::Cpll),
        cpll_clk: Some(CpllClkConfig::_400),
        mpll_clk: Some(MpllClkConfig::_500),
        cpu_clk: Some(CpuClkConfig::new(3)), // /4 = 100 MHz
        mem_clk: Some(MemClkConfig::new(0)), // /1 = 100 MHz
        sys_clk: Some(SysClkConfig::new(0)), // /1 = 100 MHz
        apb_clk: Some(ApbClkConfig::new(0)), // /1 = 100 MHz
        crypto_clk: Some(CryptoClkConfig::PllF240m),
        iomux_function_clock: Some(IomuxFunctionClockConfig::new(
            IomuxFunctionClockSource::PllF80m,
            0,
        )),
        lp_fast_clk: Some(LpFastClkConfig::RcFast),
        lp_slow_clk: Some(LpSlowClkConfig::RcSlow),
        lp_peri_clk: None,
        timg_calibration_clock: None,
    };
}

impl From<CpuClock> for ClockConfig {
    fn from(value: CpuClock) -> ClockConfig {
        match value {
            CpuClock::_400MHz => CpuClock::PRESET_400,
            CpuClock::_200MHz => CpuClock::PRESET_200,
            CpuClock::_100MHz => CpuClock::PRESET_100,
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
            v if v == CpuClock::PRESET_400 => Some(CpuClock::_400MHz),
            v if v == CpuClock::PRESET_200 => Some(CpuClock::_200MHz),
            v if v == CpuClock::PRESET_100 => Some(CpuClock::_100MHz),
            _ => None,
        }
    }

    pub(crate) fn configure(mut self, clocks: &mut ClockTree) {
        if self.lp_peri_clk.is_none() {
            // Keep the LP peripheral divider configured by the bootloader.
            self.lp_peri_clk = Some(LpPeriClkConfig::new(
                LP_AON_CLKRST::regs()
                    .lp_aonclkrst_lp_clk_conf()
                    .read()
                    .lp_aonclkrst_lp_peri_div_num()
                    .bits() as u32,
            ));
        }

        self.apply(clocks);
    }
}

// BUS_CLOCK_UPDATE

fn bus_clock_update_exit_impl(_group: &mut BusClockUpdate<'_>) {
    update_bus_clocks();
}

// CPLL_CLK

fn enable_cpll_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // PLLs are always on, for now
}

#[inline(always)]
fn configure_cpll_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<CpllClkConfig>,
    new_config: CpllClkConfig,
) {
    // Calibration starts before the analog configuration is written, and stops
    // after the PLL reports that calibration ended.
    // Ref: IDF rtc_clk_cpll_configure (esp32p4).
    HP_SYS_CLKRST::regs()
        .ana_pll_ctrl0()
        .modify(|_, w| w.cpu_pll_cal_stop().clear_bit());

    // div7_0 = (freq_mhz / 40) - 1
    let div7_0: u8 = match new_config {
        CpllClkConfig::_360 => 9,
        CpllClkConfig::_400 => 10,
    };

    let lref: u8 = 0x50; // dchgp=5, div_ref=0, oc_enb_fcal=0
    let dcur: u8 = 0x73; // dlref_sel=1, dhref_sel=3, dcur=3

    crate::rom::regi2c::REGI2C_LOCK.lock(|| {
        regi2c::I2C_CPLL_OC_REF_DIV.write_reg_unlocked(lref);
        regi2c::I2C_CPLL_OC_DIV_7_0.write_reg_unlocked(div7_0);
        regi2c::I2C_CPLL_OC_DCUR.write_reg_unlocked(dcur);
    });

    // Wait for calibration to complete
    while !HP_SYS_CLKRST::regs()
        .ana_pll_ctrl0()
        .read()
        .cpu_pll_cal_end()
        .bit_is_set()
    {
        core::hint::spin_loop();
    }

    // Wait for true stop
    crate::rom::ets_delay_us(10);

    HP_SYS_CLKRST::regs()
        .ana_pll_ctrl0()
        .modify(|_, w| w.cpu_pll_cal_stop().set_bit());
}

// SPLL_CLK

fn enable_spll_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // PLLs are always on, for now
}

// SPLL outputs
//
// A CPU reset does not reset these clock gates. The previous program can leave them closed.
// Some drivers, for example SDMMC, use these clocks without a clock tree request. For this reason,
// the clock tree opens the gates but does not close them.

fn enable_pll_f20m_impl(_clocks: &mut ClockTree, en: bool) {
    if en {
        HP_SYS_CLKRST::regs()
            .ref_clk_ctrl2()
            .modify(|_, w| w.ref_20m_clk_en().set_bit());
    }
}

fn enable_pll_f25m_impl(_clocks: &mut ClockTree, en: bool) {
    if en {
        HP_SYS_CLKRST::regs()
            .ref_clk_ctrl1()
            .modify(|_, w| w.ref_25m_clk_en().set_bit());
    }
}

fn enable_pll_f50m_impl(_clocks: &mut ClockTree, en: bool) {
    if en {
        HP_SYS_CLKRST::regs()
            .ref_clk_ctrl1()
            .modify(|_, w| w.ref_50m_clk_en().set_bit());
    }
}

fn enable_pll_f80m_impl(_clocks: &mut ClockTree, en: bool) {
    if en {
        HP_SYS_CLKRST::regs()
            .ref_clk_ctrl2()
            .modify(|_, w| w.ref_80m_clk_en().set_bit());
    }
}

fn enable_pll_f120m_impl(_clocks: &mut ClockTree, en: bool) {
    if en {
        HP_SYS_CLKRST::regs()
            .ref_clk_ctrl2()
            .modify(|_, w| w.ref_120m_clk_en().set_bit());
    }
}

fn enable_pll_f160m_impl(_clocks: &mut ClockTree, en: bool) {
    if en {
        HP_SYS_CLKRST::regs()
            .ref_clk_ctrl2()
            .modify(|_, w| w.ref_160m_clk_en().set_bit());
    }
}

fn enable_pll_f240m_impl(_clocks: &mut ClockTree, en: bool) {
    if en {
        HP_SYS_CLKRST::regs()
            .ref_clk_ctrl1()
            .modify(|_, w| w.ref_240m_clk_en().set_bit());
    }
}

// MPLL_CLK

fn enable_mpll_clk_impl(clocks: &mut ClockTree, en: bool) {
    if en {
        let mpll = unwrap!(clocks.mpll_clk);
        crate::rom::regi2c::REGI2C_LOCK.lock(|| start_mpll_unlocked(mpll));
    } else {
        set_mpll_power(false);
    }
}

#[inline(always)]
fn configure_mpll_clk_early_impl(_clocks: &mut ClockTree, _config: MpllClkConfig) {
    // Configuration applied in enable_mpll_clk_early_impl
}

#[inline(always)]
fn enable_mpll_clk_early_impl(clocks: &mut ClockTree) {
    if let Some(config) = clocks.mpll_clk {
        start_mpll_unlocked(config);
    }
}

/// Starts the MPLL at `mpll`. The function is inlined and cannot panic, for the code-in-PSRAM
/// start-up.
///
/// The caller must hold [`REGI2C_LOCK`](crate::rom::regi2c::REGI2C_LOCK), or run before `main`.
#[inline(always)]
fn start_mpll_unlocked(mpll: MpllClkConfig) {
    set_mpll_power(true);
    set_mpll_frequency_unlocked(mpll.value() / 1_000_000);
}

/// Light sleep calls this function with the caches suspended, so the function must be inlined.
#[inline(always)]
pub(crate) fn set_mpll_power(on: bool) {
    PMU::regs().rf_pwc().modify(|_, w| w.mspi_phy_xpd().bit(on));
    LP_AON_CLKRST::regs()
        .lp_aonclkrst_hp_clk_ctrl()
        .modify(|_, w| w.lp_aonclkrst_hp_mpll_500m_clk_en().bit(on));
}

/// Light sleep calls this function with the caches suspended, so the function must be inlined.
///
/// The caller must hold [`REGI2C_LOCK`](crate::rom::regi2c::REGI2C_LOCK), or run before `main`.
#[inline(always)]
pub(crate) fn set_mpll_frequency_unlocked(mpll_mhz: u32) {
    // Calibration starts before the analog configuration is written, and stops
    // after the PLL reports that calibration ended.
    // Ref: IDF clk_ll_mpll_set_config_v1 (esp32p4).
    HP_SYS_CLKRST::regs()
        .ana_pll_ctrl0()
        .modify(|_, w| w.mspi_cal_stop().clear_bit());

    regi2c::I2C_MPLL_DHREF_DHREF.write_field_unlocked(3);

    let rstb = regi2c::I2C_MPLL_IR_CAL_RSTB.read_unlocked();
    regi2c::I2C_MPLL_IR_CAL_RSTB.write_reg_unlocked(rstb & 0xDF);
    regi2c::I2C_MPLL_IR_CAL_RSTB.write_reg_unlocked(rstb | (1 << 5));

    // div = freq_mhz/20 - 1, ref_div = 1 -> MPLL = XTAL(40) * (div+1) / (ref_div+1)
    let ref_div: u8 = 1;
    // The arithmetic wraps, because the overflow panic path is in flash.
    let div = (mpll_mhz / 20).wrapping_sub(1) as u8;
    let div_val: u8 = (div << 3) | ref_div;
    regi2c::I2C_MPLL_DIV_REG_ADDR.write_reg_unlocked(div_val);

    while HP_SYS_CLKRST::regs()
        .ana_pll_ctrl0()
        .read()
        .mspi_cal_end()
        .bit_is_clear()
    {
        core::hint::spin_loop();
    }
    HP_SYS_CLKRST::regs()
        .ana_pll_ctrl0()
        .modify(|_, w| w.mspi_cal_stop().set_bit());

    crate::rom::ets_delay_us(10);
}

pub(crate) fn requested_mpll_mhz(clocks: &ClockTree) -> Option<u32> {
    (clocks.mpll_clk_refcount > 0).then(|| unwrap!(clocks.mpll_clk).value() / 1_000_000)
}

/// A stopped MPLL takes its rate in `enable_mpll_clk_impl`. The P4 cannot change the rate of the
/// running MPLL: PSRAM runs from the MPLL.
fn configure_mpll_clk_impl(
    clocks: &mut ClockTree,
    old_config: Option<MpllClkConfig>,
    new_config: MpllClkConfig,
) {
    assert!(
        clocks.mpll_clk_refcount == 0 || old_config == Some(new_config),
        "The MPLL rate cannot change while the MPLL runs"
    );
}

// CPU_ROOT_CLK (mux: XTAL / CPLL / RC_FAST)
fn configure_cpu_root_clk_impl(
    _group: &mut BusClockUpdate<'_>,
    _old_selector: Option<CpuRootClkConfig>,
    new_selector: CpuRootClkConfig,
) {
    LP_AON_CLKRST::regs()
        .lp_aonclkrst_hp_clk_ctrl()
        .modify(|_, w| match new_selector {
            CpuRootClkConfig::Xtal => w.lp_aonclkrst_hp_root_clk_src_sel().xtal(),
            CpuRootClkConfig::Cpll => w.lp_aonclkrst_hp_root_clk_src_sel().cpll(),
            CpuRootClkConfig::RcFast => w.lp_aonclkrst_hp_root_clk_src_sel().rc_fast(),
        });
}

// CPU_CLK divider
fn configure_cpu_clk_impl(
    _group: &mut BusClockUpdate<'_>,
    _old_config: Option<CpuClkConfig>,
    new_config: CpuClkConfig,
) {
    HP_SYS_CLKRST::regs()
        .root_clk_ctrl0()
        .modify(|_, w| unsafe {
            w.cpu_clk_div_num().bits(new_config.divisor as u8);
            w.cpu_clk_div_numerator().bits(0);
            w.cpu_clk_div_denominator().bits(0)
        });
}

// MEM_CLK

fn configure_mem_clk_impl(
    _group: &mut BusClockUpdate<'_>,
    _old_config: Option<MemClkConfig>,
    new_config: MemClkConfig,
) {
    HP_SYS_CLKRST::regs()
        .root_clk_ctrl1()
        .modify(|_, w| unsafe {
            w.mem_clk_div_num().bits(new_config.divisor as u8);
            w.mem_clk_div_numerator().bits(0);
            w.mem_clk_div_denominator().bits(0)
        });
}

// SYS_CLK

fn configure_sys_clk_impl(
    _group: &mut BusClockUpdate<'_>,
    _old_config: Option<SysClkConfig>,
    new_config: SysClkConfig,
) {
    HP_SYS_CLKRST::regs()
        .root_clk_ctrl1()
        .modify(|_, w| unsafe { w.sys_clk_div_num().bits(new_config.divisor as u8) });
    HP_SYS_CLKRST::regs()
        .root_clk_ctrl2()
        .modify(|_, w| unsafe {
            w.sys_clk_div_numerator().bits(0);
            w.sys_clk_div_denominator().bits(0)
        });
}

// APB_CLK

fn configure_apb_clk_impl(
    _group: &mut BusClockUpdate<'_>,
    _old_config: Option<ApbClkConfig>,
    new_config: ApbClkConfig,
) {
    HP_SYS_CLKRST::regs()
        .root_clk_ctrl2()
        .modify(|_, w| unsafe {
            w.apb_clk_div_num().bits(new_config.divisor as u8);
            w.apb_clk_div_numerator().bits(0)
        });
    HP_SYS_CLKRST::regs()
        .root_clk_ctrl3()
        .modify(|_, w| unsafe { w.apb_clk_div_denominator().bits(0) });
}

// Light sleep. These functions write the registers, but do not change the configuration that the
// clock tree stores.
// See <https://github.com/espressif/esp-idf/blob/383dda6c182/components/esp_hw_support/port/esp32p4/rtc_clk.c#L520-L526>.

/// With the dividers of a CPLL configuration, the CPU clock could fall below the 20 MHz of the
/// PSRAM low-speed mode.
pub(crate) fn switch_cpu_clock_to_xtal(clocks: &mut ClockTree) {
    clocks.bus_clock_update(|group| {
        configure_cpu_root_clk_impl(group, None, CpuRootClkConfig::Xtal);
        configure_cpu_clk_impl(group, None, CpuClkConfig::new(0));
        configure_mem_clk_impl(group, None, MemClkConfig::new(0));
        configure_sys_clk_impl(group, None, SysClkConfig::new(0));
        configure_apb_clk_impl(group, None, ApbClkConfig::new(0));
    });
}

/// The CPLL loses its calibration in the sleep. The root clock switches last, because the bus
/// clock update does not control it.
pub(crate) fn restore_cpu_clock(clocks: &mut ClockTree) {
    if clocks.cpll_clk_refcount > 0 {
        configure_cpll_clk_impl(clocks, None, unwrap!(clocks.cpll_clk));
    }
    let apb_clk = unwrap!(clocks.apb_clk());
    let sys_clk = unwrap!(clocks.sys_clk());
    let mem_clk = unwrap!(clocks.mem_clk());
    let cpu_clk = unwrap!(clocks.cpu_clk());
    let cpu_root_clk = unwrap!(clocks.cpu_root_clk());
    clocks.bus_clock_update(|group| {
        configure_apb_clk_impl(group, None, apb_clk);
        configure_sys_clk_impl(group, None, sys_clk);
        configure_mem_clk_impl(group, None, mem_clk);
        configure_cpu_clk_impl(group, None, cpu_clk);
    });
    clocks.bus_clock_update(|group| configure_cpu_root_clk_impl(group, None, cpu_root_clk));
}

// IOMUX_FUNCTION_CLOCK

fn configure_iomux_function_clock_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<IomuxFunctionClockConfig>,
    new_config: IomuxFunctionClockConfig,
) {
    HP_SYS_CLKRST::regs().peri_clk_ctrl26().modify(|_, w| {
        if matches!(new_config.source, IomuxFunctionClockSource::PllF80m) {
            w.iomux_clk_src_sel().pll_f80m();
        } else {
            w.iomux_clk_src_sel().xtal();
        }
        unsafe { w.iomux_clk_div_num().bits(new_config.div_num as u8) }
    });
}

// LP_FAST_CLK mux
fn configure_lp_fast_clk_impl(
    _clocks: &mut ClockTree,
    _old_selector: Option<LpFastClkConfig>,
    new_selector: LpFastClkConfig,
) {
    LP_AON_CLKRST::regs()
        .lp_aonclkrst_lp_clk_conf()
        .modify(|_, w| unsafe {
            w.lp_aonclkrst_fast_clk_sel().bits(match new_selector {
                LpFastClkConfig::RcFast => 0,
                LpFastClkConfig::Xtal => 1,
            })
        });
}

fn configure_lp_peri_clk_impl(
    _clocks: &mut ClockTree,
    _old: Option<LpPeriClkConfig>,
    new: LpPeriClkConfig,
) {
    LP_AON_CLKRST::regs()
        .lp_aonclkrst_lp_clk_conf()
        .modify(|_, w| unsafe { w.lp_aonclkrst_lp_peri_div_num().bits(new.divisor() as u8) });
}

// LP_SLOW_CLK mux
fn configure_lp_slow_clk_impl(
    _clocks: &mut ClockTree,
    _old_selector: Option<LpSlowClkConfig>,
    new_selector: LpSlowClkConfig,
) {
    LP_AON_CLKRST::regs()
        .lp_aonclkrst_lp_clk_conf()
        .modify(|_, w| unsafe {
            w.lp_aonclkrst_slow_clk_sel().bits(match new_selector {
                LpSlowClkConfig::RcSlow => 0,
                #[cfg(use_xtal32k)]
                LpSlowClkConfig::Xtal32k => 1,
                // LpSlowClkConfig::Rc32k => 2,
                LpSlowClkConfig::OscSlow => 3,
            })
        });
}

// Per-instance clock impl for TIMG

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
impl TimgInstance {
    fn enable_function_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        match self {
            TimgInstance::Timg0 => HP_SYS_CLKRST::regs().peri_clk_ctrl20().modify(|_, w| {
                w.timergrp0_t0_clk_en().bit(en);
                w.timergrp0_t1_clk_en().bit(en)
            }),
            TimgInstance::Timg1 => HP_SYS_CLKRST::regs().peri_clk_ctrl21().modify(|_, w| {
                w.timergrp1_t0_clk_en().bit(en);
                w.timergrp1_t1_clk_en().bit(en)
            }),
        };
    }

    fn configure_function_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<TimgFunctionClockConfig>,
        new_config: TimgFunctionClockConfig,
    ) {
        match self {
            TimgInstance::Timg0 => {
                HP_SYS_CLKRST::regs()
                    .peri_clk_ctrl20()
                    .modify(|_, w| match new_config {
                        TimgFunctionClockConfig::XtalClk => {
                            w.timergrp0_t0_src_sel().xtal();
                            w.timergrp0_t1_src_sel().xtal()
                        }
                        TimgFunctionClockConfig::RcFastClk => {
                            w.timergrp0_t0_src_sel().rc_fast();
                            w.timergrp0_t1_src_sel().rc_fast()
                        }
                        TimgFunctionClockConfig::PllF80m => {
                            w.timergrp0_t0_src_sel().pll_f80m();
                            w.timergrp0_t1_src_sel().pll_f80m()
                        }
                    })
            }
            TimgInstance::Timg1 => {
                HP_SYS_CLKRST::regs()
                    .peri_clk_ctrl21()
                    .modify(|_, w| match new_config {
                        TimgFunctionClockConfig::XtalClk => {
                            w.timergrp1_t0_src_sel().xtal();
                            w.timergrp1_t1_src_sel().xtal()
                        }
                        TimgFunctionClockConfig::RcFastClk => {
                            w.timergrp1_t0_src_sel().rc_fast();
                            w.timergrp1_t1_src_sel().rc_fast()
                        }
                        TimgFunctionClockConfig::PllF80m => {
                            w.timergrp1_t0_src_sel().pll_f80m();
                            w.timergrp1_t1_src_sel().pll_f80m()
                        }
                    })
            }
        };
    }

    fn enable_wdt_clock_impl(self, _clocks: &mut ClockTree, _en: bool) {}

    fn configure_wdt_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<TimgWdtClockConfig>,
        _new_config: TimgWdtClockConfig,
    ) {
        // TODO: Configure TIMG WDT clock source
    }
}

impl RmtInstance {
    // RMT_SCLK

    fn enable_sclk_impl(self, _clocks: &mut ClockTree, en: bool) {
        HP_SYS_CLKRST::regs()
            .peri_clk_ctrl22()
            .modify(|_, w| w.rmt_clk_en().bit(en));
    }

    fn configure_sclk_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<RmtSclkConfig>,
        new_config: RmtSclkConfig,
    ) {
        HP_SYS_CLKRST::regs()
            .peri_clk_ctrl22()
            .modify(|_, w| match new_config {
                RmtSclkConfig::XtalClk => w.rmt_clk_src_sel().xtal(),
                RmtSclkConfig::RcFastClk => w.rmt_clk_src_sel().rc_fast(),
                RmtSclkConfig::PllF80m => w.rmt_clk_src_sel().pll_f80m(),
            });
    }
}

impl ParlIoInstance {
    // PARL_IO_RX_CLOCK

    fn enable_rx_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        HP_SYS_CLKRST::regs()
            .peri_clk_ctrl117()
            .modify(|_, w| w.parlio_rx_clk_en().bit(en));
    }

    fn configure_rx_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<ParlIoClkConfig>,
        new_config: ParlIoClkConfig,
    ) {
        // The driver selects the pad clock itself.
        LP_AON_CLKRST::regs()
            .lp_aonclkrst_hp_clk_ctrl()
            .modify(|_, w| w.lp_aonclkrst_hp_pad_parlio_rx_clk_en().clear_bit());
        HP_SYS_CLKRST::regs()
            .peri_clk_ctrl117()
            .modify(|_, w| match new_config {
                ParlIoClkConfig::XtalClk => w.parlio_rx_clk_src_sel().xtal(),
                ParlIoClkConfig::RcFastClk => w.parlio_rx_clk_src_sel().rc_fast(),
                ParlIoClkConfig::PllF160m => w.parlio_rx_clk_src_sel().pll_f160m(),
            });
    }

    // PARL_IO_TX_CLOCK

    fn enable_tx_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        HP_SYS_CLKRST::regs()
            .peri_clk_ctrl118()
            .modify(|_, w| w.parlio_tx_clk_en().bit(en));
    }

    fn configure_tx_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<ParlIoClkConfig>,
        new_config: ParlIoClkConfig,
    ) {
        // The driver selects the pad clock itself.
        LP_AON_CLKRST::regs()
            .lp_aonclkrst_hp_clk_ctrl()
            .modify(|_, w| w.lp_aonclkrst_hp_pad_parlio_tx_clk_en().clear_bit());
        HP_SYS_CLKRST::regs()
            .peri_clk_ctrl118()
            .modify(|_, w| match new_config {
                ParlIoClkConfig::XtalClk => w.parlio_tx_clk_src_sel().xtal(),
                ParlIoClkConfig::RcFastClk => w.parlio_tx_clk_src_sel().rc_fast(),
                ParlIoClkConfig::PllF160m => w.parlio_tx_clk_src_sel().pll_f160m(),
            });
    }
}

impl LcdCamInstance {
    fn enable_lcd_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        HP_SYS_CLKRST::regs()
            .peri_clk_ctrl19()
            .modify(|_, w| w.lcd_clk_en().bit(en));
    }

    fn configure_lcd_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<LcdCamLcdClockConfig>,
        new_config: LcdCamLcdClockConfig,
    ) {
        HP_SYS_CLKRST::regs()
            .peri_clk_ctrl19()
            .modify(|_, w| match new_config.sclk() {
                LcdCamLcdClockSclk::XtalClk => w.lcd_clk_src_sel().xtal(),
                LcdCamLcdClockSclk::PllF160m => w.lcd_clk_src_sel().pll_f160m(),
            });
        // The register stores N - 1.
        HP_SYS_CLKRST::regs()
            .peri_clk_ctrl110()
            .modify(|_, w| unsafe {
                w.lcd_clk_div_num().bits((new_config.div_num() - 1) as u8);
                w.lcd_clk_div_denominator().bits(new_config.div_a() as u8);
                w.lcd_clk_div_numerator().bits(new_config.div_b() as u8)
            });
    }

    fn enable_cam_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        HP_SYS_CLKRST::regs()
            .peri_clk_ctrl119()
            .modify(|_, w| w.cam_clk_en().bit(en));
    }

    fn configure_cam_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<LcdCamCamClockConfig>,
        new_config: LcdCamCamClockConfig,
    ) {
        HP_SYS_CLKRST::regs()
            .peri_clk_ctrl119()
            .modify(|_, w| match new_config.sclk() {
                LcdCamCamClockSclk::XtalClk => w.cam_clk_src_sel().xtal(),
                LcdCamCamClockSclk::PllF160m => w.cam_clk_src_sel().pll_f160m(),
            });
        // The register stores N - 1.
        HP_SYS_CLKRST::regs()
            .peri_clk_ctrl120()
            .modify(|_, w| unsafe {
                w.cam_clk_div_num().bits((new_config.div_num() - 1) as u8);
                w.cam_clk_div_denominator().bits(new_config.div_a() as u8);
                w.cam_clk_div_numerator().bits(new_config.div_b() as u8)
            });
    }
}

// System clock impl functions

// Mux enable stubs (mux nodes need enable functions too)
fn enable_cpu_root_clk_impl(_clocks: &mut ClockTree, _en: bool) {}
fn enable_lp_fast_clk_impl(_clocks: &mut ClockTree, _en: bool) {}
fn enable_lp_slow_clk_impl(_clocks: &mut ClockTree, _en: bool) {}

// Source clock enable/disable stubs (PLLs, oscillators)
fn enable_rc_fast_clk_impl(_clocks: &mut ClockTree, _en: bool) {}
#[cfg(use_xtal32k)]
fn enable_xtal32k_clk_impl(_clocks: &mut ClockTree, _en: bool) {}
fn enable_osc_slow_clk_impl(_clocks: &mut ClockTree, _en: bool) {}
fn enable_rc_slow_clk_impl(_clocks: &mut ClockTree, _en: bool) {}
fn enable_rc32k_clk_impl(_clocks: &mut ClockTree, _en: bool) {}
fn enable_xtal_d2_clk_impl(_clocks: &mut ClockTree, _en: bool) {}
// CRYPTO_CLK

fn enable_crypto_clk_impl(_clocks: &mut ClockTree, en: bool) {
    HP_SYS_CLKRST::regs()
        .soc_clk_ctrl1()
        .modify(|_, w| w.crypto_sys_clk_en().bit(en));
}

fn configure_crypto_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<CryptoClkConfig>,
    new_config: CryptoClkConfig,
) {
    HP_SYS_CLKRST::regs()
        .peri_clk_ctrl25()
        .modify(|_, w| match new_config {
            CryptoClkConfig::Xtal => w.crypto_clk_src_sel().xtal(),
            CryptoClkConfig::RcFast => w.crypto_clk_src_sel().rc_fast(),
            CryptoClkConfig::PllF240m => w.crypto_clk_src_sel().pll_f240m(),
            CryptoClkConfig::PllF160m => w.crypto_clk_src_sel().pll_f160m(),
        });
}

// TIMG_CALIBRATION_CLOCK

fn enable_timg_calibration_clock_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do here.
}

impl MipiDsiInstance {
    // MIPI_DSI_DPI_CLK
    // HP_SYS_CLKRST.peri_clk_ctrl03: mipi_dsi_dpiclk_{src_sel,div_num,en}

    fn enable_dpi_clk_impl(self, _clocks: &mut ClockTree, en: bool) {
        HP_SYS_CLKRST::regs()
            .peri_clk_ctrl03()
            .modify(|_, w| w.mipi_dsi_dpiclk_en().bit(en));
    }

    fn configure_dpi_clk_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<MipiDsiDpiClkConfig>,
        new_config: MipiDsiDpiClkConfig,
    ) {
        HP_SYS_CLKRST::regs().peri_clk_ctrl03().modify(|_, w| {
            match new_config.sclk() {
                MipiDsiDpiClkSclk::Xtal => w.mipi_dsi_dpiclk_src_sel().xtal(),
                MipiDsiDpiClkSclk::PllF240m => w.mipi_dsi_dpiclk_src_sel().pll_f240m(),
                MipiDsiDpiClkSclk::PllF160m => w.mipi_dsi_dpiclk_src_sel().pll_f160m(),
            };
            unsafe { w.mipi_dsi_dpiclk_div_num().bits(new_config.div_num() as u8) }
        });
    }

    // MIPI_DSI_PHY_PLL_REFCLK
    // HP_SYS_CLKRST.peri_clk_ctrl03: mipi_dsi_dphy_pll_refclk_{src_sel,div_num,en}

    fn enable_phy_pll_refclk_impl(self, _clocks: &mut ClockTree, en: bool) {
        HP_SYS_CLKRST::regs()
            .peri_clk_ctrl03()
            .modify(|_, w| w.mipi_dsi_dphy_pll_refclk_en().bit(en));
    }

    fn configure_phy_pll_refclk_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<MipiDsiPhyPllRefclkConfig>,
        new_config: MipiDsiPhyPllRefclkConfig,
    ) {
        HP_SYS_CLKRST::regs().peri_clk_ctrl03().modify(|_, w| {
            match new_config.sclk() {
                MipiDsiPhyPllRefclkSclk::Xtal => w.mipi_dsi_dphy_pll_refclk_src_sel().xtal(),
                MipiDsiPhyPllRefclkSclk::Cpll => w.mipi_dsi_dphy_pll_refclk_src_sel().cpll(),
                MipiDsiPhyPllRefclkSclk::Spll => w.mipi_dsi_dphy_pll_refclk_src_sel().spll(),
                MipiDsiPhyPllRefclkSclk::Mpll => w.mipi_dsi_dphy_pll_refclk_src_sel().mpll(),
            };
            unsafe {
                w.mipi_dsi_dphy_pll_refclk_div_num()
                    .bits(new_config.div_num() as u8)
            }
        });
    }

    // MIPI_DSI_PHY_CFG_CLK
    // HP_SYS_CLKRST.peri_clk_ctrl02: mipi_dsi_dphy_clk_src_sel
    // HP_SYS_CLKRST.peri_clk_ctrl03: mipi_dsi_dphy_cfg_clk_en

    fn enable_phy_cfg_clk_impl(self, _clocks: &mut ClockTree, en: bool) {
        HP_SYS_CLKRST::regs()
            .peri_clk_ctrl03()
            .modify(|_, w| w.mipi_dsi_dphy_cfg_clk_en().bit(en));
    }

    fn configure_phy_cfg_clk_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<MipiDsiPhyCfgClkConfig>,
        new_config: MipiDsiPhyCfgClkConfig,
    ) {
        HP_SYS_CLKRST::regs()
            .peri_clk_ctrl02()
            .modify(|_, w| match new_config {
                MipiDsiPhyCfgClkConfig::PllF20m => w.mipi_dsi_dphy_clk_src_sel().pll_f20m(),
                MipiDsiPhyCfgClkConfig::RcFast => w.mipi_dsi_dphy_clk_src_sel().rc_fast(),
                MipiDsiPhyCfgClkConfig::PllF25m => w.mipi_dsi_dphy_clk_src_sel().pll_f25m(),
            });
    }
}

fn configure_timg_calibration_clock_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<TimgCalibrationClockConfig>,
    new_config: TimgCalibrationClockConfig,
) {
    HP_SYS_CLKRST::regs()
        .peri_clk_ctrl21()
        .modify(|_, w| unsafe {
            w.timergrp0_tgrt_clk_src_sel().bits(match new_config {
                TimgCalibrationClockConfig::MpllClk => 0,
                TimgCalibrationClockConfig::SpllClk => 1,
                TimgCalibrationClockConfig::CpllClk => 2,
                TimgCalibrationClockConfig::RcFastDivClk => 7,
                TimgCalibrationClockConfig::RcSlowClk => 8,
                #[cfg(use_xtal32k)]
                TimgCalibrationClockConfig::Xtal32kClk => 10,
            })
        });
}

impl PsramInstance {
    // PSRAM_FUNCTION_CLOCK

    fn enable_function_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        gate_psram_clock(en);
    }

    fn configure_function_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<PsramFunctionClockConfig>,
        new_config: PsramFunctionClockConfig,
    ) {
        select_psram_clock(new_config);
    }

    #[inline(always)]
    fn enable_function_clock_early_impl(self, _clocks: &mut ClockTree) {
        gate_psram_clock(true);
    }

    #[inline(always)]
    fn configure_function_clock_early_impl(
        self,
        _clocks: &mut ClockTree,
        config: PsramFunctionClockConfig,
    ) {
        select_psram_clock(config);
    }
}

#[inline(always)]
fn gate_psram_clock(en: bool) {
    HP_SYS_CLKRST::regs().peri_clk_ctrl00().modify(|_, w| {
        w.psram_pll_clk_en().bit(en);
        w.psram_core_clk_en().bit(en)
    });
}

#[inline(always)]
fn select_psram_clock(config: PsramFunctionClockConfig) {
    HP_SYS_CLKRST::regs()
        .peri_clk_ctrl00()
        .modify(|_, w| match config {
            PsramFunctionClockConfig::Xtal => w.psram_clk_src_sel().xtal(),
            PsramFunctionClockConfig::Mpll => w.psram_clk_src_sel().mpll(),
            PsramFunctionClockConfig::Spll => w.psram_clk_src_sel().spll(),
            PsramFunctionClockConfig::Cpll => w.psram_clk_src_sel().cpll(),
        });
}
