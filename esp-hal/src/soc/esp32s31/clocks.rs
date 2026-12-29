//! Clock tree implementation for ESP32-S31.
//!
//! CPLL supplies the 160 and 320 MHz CPU configurations. The independent
//! 480 MHz BBPLL supplies the 240 MHz CPU configuration and peripheral taps.
#![allow(dead_code, reason = "Clock functions called from generated macro code")]
#![allow(
    missing_docs,
    reason = "Clock-tree types come from generated macro code"
)]

use crate::{
    peripherals::{HP_ALIVE_SYS, HP_SYS, HP_SYS_CLKRST, LP_AON_CLK_RST, MODEM_LPCON, PMU},
    soc::{regi2c, update_bus_clocks, xtal32k},
    system::multi_core::ParkGuard,
};

define_clock_tree_types!();

/// CPU clock speed options.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[allow(
    clippy::enum_variant_names,
    reason = "MHz suffix indicates physical unit."
)]
#[non_exhaustive]
pub enum CpuClock {
    /// 160 MHz CPU clock.
    #[default]
    _160MHz = 160,
    /// 240 MHz CPU clock.
    _240MHz = 240,
    /// 320 MHz CPU clock.
    _320MHz = 320,
}

impl CpuClock {
    const PRESET_MPLL: MpllClkConfig = MpllClkConfig::_400;

    const PRESET_160: ClockConfig = ClockConfig {
        cpu_root_clk: Some(CpuRootClkConfig::Cpll),
        mpll_clk: Some(Self::PRESET_MPLL),
        cpu_clk: Some(CpuClkConfig::new(1)),
        mem_clk: Some(MemClkConfig::new(0)), // Max 160 MHz
        sys_clk: Some(SysClkConfig::new(1)), // Max ~320/3 MHz
        apb_clk: Some(ApbClkConfig::new(1)), // MAX ~320/6MHz
        lp_fast_clk: Some(LpFastClkConfig::RcFast),
        lp_slow_clk: Some(xtal32k::default_lp_slow_clk()),
        lp_peri_clk: None,
        ble_lp_clk: Some(BleLpClkConfig::Xtal),
        crypto_clk: Some(CryptoClkConfig::PllF240m),
        iomux_function_clock: Some(IomuxFunctionClockConfig::new(
            IomuxFunctionClockSource::PllF80m,
            0,
        )),
        timg_calibration_clock: None,
    };
    const PRESET_240: ClockConfig = ClockConfig {
        cpu_root_clk: Some(CpuRootClkConfig::PllF240m),
        mpll_clk: Some(Self::PRESET_MPLL),
        cpu_clk: Some(CpuClkConfig::new(0)),
        mem_clk: Some(MemClkConfig::new(1)), // Max 160 MHz
        sys_clk: Some(SysClkConfig::new(2)), // Max ~320/3 MHz
        apb_clk: Some(ApbClkConfig::new(1)), // MAX ~320/6MHz
        lp_fast_clk: Some(LpFastClkConfig::RcFast),
        lp_slow_clk: Some(xtal32k::default_lp_slow_clk()),
        lp_peri_clk: None,
        ble_lp_clk: Some(BleLpClkConfig::Xtal),
        crypto_clk: Some(CryptoClkConfig::PllF240m),
        iomux_function_clock: Some(IomuxFunctionClockConfig::new(
            IomuxFunctionClockSource::PllF80m,
            0,
        )),
        timg_calibration_clock: None,
    };
    const PRESET_320: ClockConfig = ClockConfig {
        cpu_root_clk: Some(CpuRootClkConfig::Cpll),
        mpll_clk: Some(Self::PRESET_MPLL),
        cpu_clk: Some(CpuClkConfig::new(0)),
        mem_clk: Some(MemClkConfig::new(1)), // Max 160 MHz
        sys_clk: Some(SysClkConfig::new(2)), // Max ~320/3 MHz
        apb_clk: Some(ApbClkConfig::new(1)), // MAX ~320/6MHz
        lp_fast_clk: Some(LpFastClkConfig::RcFast),
        lp_slow_clk: Some(xtal32k::default_lp_slow_clk()),
        lp_peri_clk: None,
        ble_lp_clk: Some(BleLpClkConfig::Xtal),
        crypto_clk: Some(CryptoClkConfig::PllF240m),
        iomux_function_clock: Some(IomuxFunctionClockConfig::new(
            IomuxFunctionClockSource::PllF80m,
            0,
        )),
        timg_calibration_clock: None,
    };
}

impl From<CpuClock> for ClockConfig {
    fn from(value: CpuClock) -> ClockConfig {
        match value {
            CpuClock::_160MHz => CpuClock::PRESET_160,
            CpuClock::_240MHz => CpuClock::PRESET_240,
            CpuClock::_320MHz => CpuClock::PRESET_320,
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
            v if v == CpuClock::PRESET_160 => Some(CpuClock::_160MHz),
            v if v == CpuClock::PRESET_240 => Some(CpuClock::_240MHz),
            v if v == CpuClock::PRESET_320 => Some(CpuClock::_320MHz),
            _ => None,
        }
    }

    pub(crate) fn configure(mut self, clocks: &mut ClockTree) {
        if self.lp_peri_clk.is_none() {
            // Keep the LP peripheral divider configured by the bootloader.
            self.lp_peri_clk = Some(LpPeriClkConfig::new(
                LP_AON_CLK_RST::regs()
                    .lproot_clk_div()
                    .read()
                    .lpperi_clk_div_num()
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

// BBPLL_CLK

/// Returns whether a clock in the tree uses the BBPLL.
pub(crate) fn bbpll_requested(clocks: &ClockTree) -> bool {
    clocks.bbpll_clk_refcount > 0
}

fn enable_bbpll_clk_impl(_clocks: &mut ClockTree, en: bool) {
    if en {
        // The S31 BBPLL is fixed at 480 MHz. Program its documented divider taps.
        HP_SYS_CLKRST::regs()
            .ref_20m_ctrl0()
            .modify(|_, w| unsafe { w.clk_div_num().bits(23) });
        HP_SYS_CLKRST::regs()
            .ref_80m_ctrl0()
            .modify(|_, w| unsafe { w.clk_div_num().bits(5) });
        HP_SYS_CLKRST::regs()
            .ref_120m_ctrl0()
            .modify(|_, w| unsafe { w.clk_div_num().bits(3) });
        HP_SYS_CLKRST::regs()
            .ref_160m_ctrl0()
            .modify(|_, w| unsafe { w.clk_div_num().bits(2) });
        HP_SYS_CLKRST::regs()
            .ref_240m_ctrl0()
            .modify(|_, w| unsafe { w.clk_div_num().bits(1) });

        PMU::regs().imm_hp_ck_power_1().modify(|_, w| {
            w.tie_high_xpd_bbpll().set_bit();
            w.tie_high_xpd_bbpll_i2c().set_bit();
            w.tie_high_global_bbpll_icg().set_bit()
        });
    } else {
        PMU::regs().imm_hp_ck_power_1().modify(|_, w| {
            w.tie_low_global_bbpll_icg().set_bit();
            w.tie_low_xpd_bbpll().set_bit();
            w.tie_low_xpd_bbpll_i2c().set_bit()
        });
    }
    HP_ALIVE_SYS::regs()
        .hp_clk_ctrl()
        .modify(|_, w| w.hp_spll_480m_clk_en().bit(en));
}

/// Requests the clock source of the flash controller for the life of the program.
///
/// The bootloader selects the clock source of the flash controller: XTAL_CLK, the BBPLL or the
/// CPLL. The flash controller must keep that clock while the program runs. The clock tree does
/// not count the flash controller as a user of that clock, so a reference that nothing releases
/// keeps the PLL on when the CPU moves to another clock.
/// See <https://github.com/espressif/esp-idf/blob/383dda6c182/components/esp_hw_support/port/esp32s31/esp_clk_tree.c#L412-L413>.
pub(crate) fn request_flash_clock_source(clocks: &mut ClockTree) {
    use crate::pac::hp_sys_clkrst::flash_ctrl0::CLK_SRC_SEL;
    match HP_SYS_CLKRST::regs()
        .flash_ctrl0()
        .read()
        .clk_src_sel()
        .variant()
    {
        Some(CLK_SRC_SEL::Bbpll) => request_bbpll_clk(clocks),
        Some(CLK_SRC_SEL::Cpll) => request_cpll_clk(clocks),
        _ => {}
    }
}

// CPLL_CLK

fn enable_cpll_clk_impl(_clocks: &mut ClockTree, en: bool) {
    if en {
        // Power the PLL up before the calibration, which cannot end without it. The PMU state
        // must agree: a sleep that the PMU rejects does not apply the `HP_ACTIVE` state again.
        PMU::regs().imm_hp_ck_power_1().modify(|_, w| {
            w.tie_high_xpd_pll().set_bit();
            w.tie_high_xpd_pll_i2c().set_bit()
        });
        PMU::regs()
            .imm_hp_ck_power_1()
            .modify(|_, w| w.tie_high_global_pll_icg().set_bit());
        HP_ALIVE_SYS::regs()
            .hp_clk_ctrl()
            .modify(|_, w| w.hp_cpll_300m_clk_en().set_bit());
        PMU::regs().hp_active_hp_ck_power().modify(|_, w| {
            w.hp_active_xpd_pll_i2c().set_bit();
            w.hp_active_xpd_pll().set_bit()
        });

        calibrate_cpll();
    } else {
        PMU::regs()
            .imm_hp_ck_power_1()
            .modify(|_, w| w.tie_low_global_pll_icg().set_bit());
        PMU::regs().imm_hp_ck_power_1().modify(|_, w| {
            w.tie_low_xpd_pll().set_bit();
            w.tie_low_xpd_pll_i2c().set_bit()
        });
        HP_ALIVE_SYS::regs()
            .hp_clk_ctrl()
            .modify(|_, w| w.hp_cpll_300m_clk_en().clear_bit());
        PMU::regs().hp_active_hp_ck_power().modify(|_, w| {
            w.hp_active_xpd_pll_i2c().clear_bit();
            w.hp_active_xpd_pll().clear_bit()
        });
    }
}

/// Runs the self-calibration of the CPLL. The CPLL must have power.
fn calibrate_cpll() {
    HP_SYS_CLKRST::regs()
        .ana_pll_ctrl0()
        .modify(|_, w| w.cpu_pll_cal_stop().clear_bit());
    while HP_SYS_CLKRST::regs()
        .ana_pll_ctrl0()
        .read()
        .cpu_pll_cal_end()
        .bit_is_clear()
    {
        core::hint::spin_loop();
    }
    crate::rom::ets_delay_us(10);
    HP_SYS_CLKRST::regs()
        .ana_pll_ctrl0()
        .modify(|_, w| w.cpu_pll_cal_stop().set_bit());
}

/// Calibrates the CPLL again, if a clock uses it.
///
/// A CPLL that no clock uses is off, and turning it on calibrates it.
///
/// See <https://github.com/espressif/esp-idf/blob/383dda6c182e3dabf6355160166fe007df775629/components/esp_hw_support/port/esp32s31/rtc_clk.c#L542-L554>.
pub(crate) fn recalibrate_cpll(clocks: &ClockTree) {
    if clocks.cpll_clk_refcount > 0 {
        calibrate_cpll();
    }
}

// MPLL_CLK

/// Returns the PLL_F25M divider, the PLL_F50M divider, and the MPLL feedback divider for `mpll`.
///
/// PLL_F25M and PLL_F50M = MPLL / (div + 1). [`set_mpll_frequency_unlocked`] gives the MPLL
/// formula.
#[inline(always)]
const fn mpll_dividers(mpll: MpllClkConfig) -> (u8, u8, u8) {
    match mpll {
        MpllClkConfig::_400 => (15, 7, 19),
        MpllClkConfig::_500 => (19, 9, 24),
    }
}

/// Sets the PLL_F25M and PLL_F50M dividers for the MPLL rate `mpll`.
#[inline(always)]
fn set_mpll_dividers(mpll: MpllClkConfig) {
    let (div_25m, div_50m, _) = mpll_dividers(mpll);
    HP_SYS_CLKRST::regs()
        .ref_25m_ctrl0()
        .modify(|_, w| unsafe { w.clk_div_num().bits(div_25m) });
    HP_SYS_CLKRST::regs()
        .ref_50m_ctrl0()
        .modify(|_, w| unsafe { w.clk_div_num().bits(div_50m) });
    HP_SYS_CLKRST::regs()
        .ref_500m_ctrl0()
        .modify(|_, w| w.sel().mpll());
}

/// Powers the MPLL up for `mpll`, before [`set_mpll_frequency_unlocked`] sets the rate. The
/// function is inlined and cannot panic, for the code-in-PSRAM start-up.
#[inline(always)]
fn power_up_mpll(mpll: MpllClkConfig) {
    psram_phy_ldo_init();
    set_mpll_dividers(mpll);
    set_mpll_power(true);
}

/// Moves the running MPLL to `mpll`, and keeps PLL_F25M and PLL_F50M at 25 and 50 MHz.
///
/// The PSRAM retime calls this function with the caches suspended, so the function is inlined.
///
/// The caller must hold [`REGI2C_LOCK`](crate::rom::regi2c::REGI2C_LOCK).
#[inline(always)]
pub(crate) fn set_mpll_rate_unlocked(mpll: MpllClkConfig) {
    set_mpll_dividers(mpll);
    set_mpll_power(false);
    set_mpll_power(true);
    set_mpll_frequency_unlocked(mpll);
}

fn enable_mpll_clk_impl(clocks: &mut ClockTree, en: bool) {
    if en {
        let mpll = unwrap!(clocks.mpll_clk);
        power_up_mpll(mpll);
        crate::rom::regi2c::REGI2C_LOCK.lock(|| set_mpll_frequency_unlocked(mpll));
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
        power_up_mpll(config);
        set_mpll_frequency_unlocked(config);
    }
}

/// Powers the MPLL up or down.
///
/// Light sleep calls this function with the caches suspended, so the function must be inlined.
///
/// See <https://github.com/espressif/esp-idf/blob/383dda6c182/components/esp_hal_clock/esp32s31/include/hal/clk_tree_ll.h#L201-L221>.
#[inline(always)]
pub(crate) fn set_mpll_power(on: bool) {
    if on {
        PMU::regs().imm_hp_ck_power_1().modify(|_, w| {
            w.tie_high_global_mpll_icg().set_bit();
            w.tie_high_xpd_mpll().set_bit();
            w.tie_high_xpd_mpll_i2c().set_bit()
        });
    } else {
        PMU::regs().imm_hp_ck_power_1().modify(|_, w| {
            w.tie_low_global_mpll_icg().set_bit();
            w.tie_low_xpd_mpll().set_bit();
            w.tie_low_xpd_mpll_i2c().set_bit()
        });
    }

    HP_ALIVE_SYS::regs()
        .hp_clk_ctrl()
        .modify(|_, w| w.hp_mpll_500m_clk_en().bit(on));
    PMU::regs().hp_active_hp_ck_power().modify(|_, w| {
        w.hp_active_xpd_mpll().bit(on);
        w.hp_active_xpd_mpll_i2c().bit(on)
    });
}

/// Programs the MPLL to `mpll` and waits for its calibration to end.
///
/// MPLL = XTAL * (fb_div + 1) / (ref_div + 1), with ref_div 1.
///
/// Ref: [IDF `clk_ll_mpll_set_config` (esp32s31)](https://github.com/espressif/esp-idf/blob/27506a49bc919926f546e325d5f5334ba23db316/components/esp_hal_clock/esp32s31/include/hal/clk_tree_ll.h#L527-L545)
///
/// Callers run with the caches suspended or before the code is in PSRAM. So the function is
/// inlined, cannot panic, and calls only RAM code.
///
/// The caller must hold [`REGI2C_LOCK`](crate::rom::regi2c::REGI2C_LOCK), or run before `main`.
#[inline(always)]
pub(crate) fn set_mpll_frequency_unlocked(mpll: MpllClkConfig) {
    // Analog settings IDF writes before each calibration.
    regi2c::I2C_MPLL_IR_CAL_EXT_CAP.write_field_unlocked(3);
    regi2c::I2C_MPLL_IR_CAL_ENX_CAP.write_field_unlocked(1);
    LP_AON_CLK_RST::regs()
        .mspi_div()
        .modify(|_, w| unsafe { w.mspi_fb_div().bits(9) });
    regi2c::I2C_MPLL_DHREF.write_field_unlocked(3);
    regi2c::I2C_MPLL_IR_CAL_ENX_CAP.write_field_unlocked(0);

    // Calibration starts before the divider is written, and stops after the PLL reports that it
    // ended.
    HP_SYS_CLKRST::regs()
        .ana_pll_ctrl0()
        .modify(|_, w| w.mspi_cal_stop().clear_bit());
    let (_, _, fb_div) = mpll_dividers(mpll);
    LP_AON_CLK_RST::regs()
        .mspi_div()
        .modify(|_, w| unsafe { w.mspi_fb_div().bits(fb_div) });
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
}

/// Returns the MPLL rate that the clock tree holds, or `None` if no clock uses the MPLL.
///
/// The rate comes from the clock tree and not from the dividers, so that a calibration cannot
/// change it.
pub(crate) fn requested_mpll(clocks: &ClockTree) -> Option<MpllClkConfig> {
    (clocks.mpll_clk_refcount > 0).then(|| unwrap!(clocks.mpll_clk))
}

/// Returns whether PSRAM runs from the MPLL.
fn psram_on_mpll(clocks: &ClockTree) -> bool {
    clocks.psram_function_clock_refcount[PsramInstance::Psram as usize] > 0
        && clocks.psram_function_clock[PsramInstance::Psram as usize]
            == Some(PsramFunctionClockConfig::Mpll)
}

/// Changes the rate of `MPLL_CLK` while a [`ParkGuard`] keeps the other core parked.
///
/// PSRAM on the MPLL moves to the timing for the new rate. [`CpuControl::park_other_core`] returns
/// the guard. The guard does not park a core if the other core does not run.
///
/// The function takes the clock tree lock. The park must come before that lock, because a core
/// that waits for the lock with masked interrupts never parks.
///
/// # Panics
///
/// Panics if PSRAM runs from the MPLL and the other core runs. With PSRAM on the MPLL, the function
/// also panics if esp-hal is built at `opt-level` 0 or 1. See
/// [Optimization level](crate#optimization-level).
///
/// [`CpuControl::park_other_core`]: crate::system::CpuControl::park_other_core
#[instability::unstable]
pub fn configure_mpll_clk_parked(config: MpllClkConfig, _parked: &ParkGuard<'_>) {
    ClockTree::with(|clocks| configure_mpll_clk(clocks, config));
}

/// Changes the rate of a running MPLL. PSRAM on the MPLL moves to the timing for the new rate.
///
/// PLL_F25M and PLL_F50M follow the rate, and stop while the MPLL restarts. Ethernet and SDMMC set
/// fixed dividers from the MPLL rate and do not follow a later change.
fn configure_mpll_clk_impl(
    clocks: &mut ClockTree,
    old_config: Option<MpllClkConfig>,
    new_config: MpllClkConfig,
) {
    // A stopped MPLL takes its rate in enable_mpll_clk_impl.
    let Some(old_config) = old_config else {
        return;
    };
    if clocks.mpll_clk_refcount == 0 || old_config == new_config {
        return;
    }
    if psram_on_mpll(clocks) {
        crate::psram::implem::follow_mpll_rate(new_config);
    } else {
        crate::rom::regi2c::REGI2C_LOCK.lock(|| set_mpll_rate_unlocked(new_config));
    }
}

/// Programs the PMU external LDO regulators for the MSPI PHY.
#[inline(always)]
fn psram_phy_ldo_init() {
    // Limit inrush current while the output cap charges; keep ripple
    // suppression (voltage detector) enabled.
    PMU::regs()
        .ext_ldo_ctrl()
        .modify(|_, w| w.ext_cur_lim().set_bit());

    // Set up for 1800mV
    let (dref, mul) = ldo_voltage_to_params(1800);
    PMU::regs().ext_ldo_ctrl().modify(|_, w| unsafe {
        w.ext_ldo_mul().bits(mul);
        w.ext_ldo_dref().bits(dref);
        w.ext_ldo_tie_high().clear_bit()
    });

    PMU::regs()
        .ext_ldo_ctrl()
        .modify(|_, w| w.ext_ldo_en_vdet().set_bit());

    PMU::regs()
        .psram_cfg()
        .modify(|_, w| w.psram_xpd().set_bit());

    // Drop the inrush current limit once the output has settled.
    PMU::regs()
        .ext_ldo_ctrl()
        .modify(|_, w| w.ext_cur_lim().clear_bit());
    crate::rom::ets_delay_us(1000);
}

// Returns None if rail voltage is to be used.
fn ldo_voltage_to_params(voltage_mv: u16) -> (u8, u8) {
    // to avoid using FPU, enlarge the constants by 1000 as fixed point
    const K_1000: u32 = 1000;
    const VOS_1000: u32 = 0;
    const C_1000: u32 = 1000;

    // TODO: [ESP32S31] IDF-15510 For efuse calibration.

    // iterate all the possible dref and mul values to find the best match
    let mut min_voltage_diff = 400_000_000;
    let mut matched_dref = 0;
    let mut matched_mul = 0;
    let mut dref_val = 0;
    while dref_val < 16 {
        let vref_20 = if dref_val < 9 {
            10 + dref_val
        } else {
            20 + (dref_val - 9) * 2
        };
        let mut mul_val = 0;
        while mul_val < 8 {
            let vout_80000000 = (vref_20 * K_1000 + 20 * VOS_1000) * (4000 + mul_val * C_1000);
            let diff = (voltage_mv as u32 * 80000).abs_diff(vout_80000000);
            if diff < min_voltage_diff {
                min_voltage_diff = diff;
                matched_dref = dref_val as u8;
                matched_mul = mul_val as u8;
            }
            mul_val += 1;
        }
        dref_val += 1;
    }

    (matched_dref, matched_mul)
}

fn enable_rc_fast_clk_impl(_clocks: &mut ClockTree, en: bool) {
    PMU::regs()
        .hp_sleep_lp_ck_power()
        .modify(|_, w| w.hp_sleep_xpd_fosc_clk().bit(en));
    HP_ALIVE_SYS::regs()
        .hp_clk_ctrl()
        .modify(|_, w| w.hp_fosc_20m_clk_en().bit(en));
    if en {
        crate::rom::ets_delay_us(50);
    }
}

#[cfg(use_xtal32k)]
fn enable_xtal32k_clk_impl(_clocks: &mut ClockTree, en: bool) {
    if en {
        LP_AON_CLK_RST::regs().xtal32k().modify(|_, w| unsafe {
            w.dac_xtal32k().bits(7);
            w.dres_xtal32k().bits(7);
            w.dgm_xtal32k().bits(7);
            w.dbuf_xtal32k().set_bit()
        });
    }
    PMU::regs()
        .hp_sleep_lp_ck_power()
        .modify(|_, w| w.hp_sleep_xpd_xtal32k().bit(en));
    HP_ALIVE_SYS::regs()
        .hp_clk_ctrl()
        .modify(|_, w| w.hp_xtal_32k_clk_en().bit(en));
}

fn enable_rc_slow_clk_impl(_clocks: &mut ClockTree, en: bool) {
    HP_ALIVE_SYS::regs()
        .hp_clk_ctrl()
        .modify(|_, w| w.hp_sosc_150k_clk_en().bit(en));
}

macro_rules! pll_gate {
    ($name:ident, $register:ident) => {
        fn $name(_clocks: &mut ClockTree, en: bool) {
            HP_SYS_CLKRST::regs()
                .$register()
                .modify(|_, w| w.clk_en().bit(en));
        }
    };
}

pll_gate!(enable_pll_f20m_impl, ref_20m_ctrl0);
pll_gate!(enable_pll_f25m_impl, ref_25m_ctrl0);
pll_gate!(enable_pll_f50m_impl, ref_50m_ctrl0);
pll_gate!(enable_pll_f80m_impl, ref_80m_ctrl0);
pll_gate!(enable_pll_f120m_impl, ref_120m_ctrl0);
pll_gate!(enable_pll_f160m_impl, ref_160m_ctrl0);
pll_gate!(enable_pll_f240m_impl, ref_240m_ctrl0);

fn enable_xtal_d2_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do here
}

fn enable_cpu_root_clk_impl(_clocks: &mut ClockTree, en: bool) {
    HP_ALIVE_SYS::regs()
        .hp_clk_ctrl()
        .modify(|_, w| w.hp_root_clk_en().bit(en));
}

fn configure_cpu_root_clk_impl(
    _group: &mut BusClockUpdate<'_>,
    _old: Option<CpuRootClkConfig>,
    new: CpuRootClkConfig,
) {
    HP_SYS_CLKRST::regs()
        .soc_clk_sel()
        .modify(|_, w| match new {
            CpuRootClkConfig::Xtal => w.soc_clk_sel().xtal(),
            CpuRootClkConfig::Cpll => w.soc_clk_sel().cpll(),
            CpuRootClkConfig::RcFast => w.soc_clk_sel().rc_fast(),
            CpuRootClkConfig::PllF240m => w.soc_clk_sel().pll_f240m(),
        });
}

// Idle frequency scaling. These functions write the registers, but do not change the
// configuration that the clock tree stores.
//
// All dividers are 1 while the CPU clock comes from XTAL_CLK, so that MEM_CLK, SYS_CLK and APB_CLK
// stay at the XTAL_CLK frequency. One bus clock update applies the root clock and all dividers.
// See <https://github.com/espressif/esp-idf/blob/4d80c1b29aeabc8e735ffc6e1be9bb23e95d1d5d/components/esp_hw_support/port/esp32s31/rtc_clk.c#L163-L182>.

/// Switches the CPU clock to XTAL_CLK if it comes from a PLL, with configured dividers that
/// [`restore_cpu_clock`] can restore. Returns whether the clock changed.
#[cfg(idle_frequency_scaling)]
pub(crate) fn switch_cpu_clock_to_xtal(clocks: &mut ClockTree) -> bool {
    if !matches!(
        clocks.cpu_root_clk(),
        Some(CpuRootClkConfig::Cpll | CpuRootClkConfig::PllF240m)
    ) || clocks.cpu_clk().is_none()
        || clocks.mem_clk().is_none()
        || clocks.sys_clk().is_none()
        || clocks.apb_clk().is_none()
    {
        return false;
    }
    // PSRAM slows down before the CPU clock, and speeds up after it.
    crate::psram::implem::low_speed::enter();
    clocks.bus_clock_update(|group| {
        configure_cpu_root_clk_impl(group, None, CpuRootClkConfig::Xtal);
        configure_cpu_clk_impl(group, None, CpuClkConfig::new(0));
        configure_mem_clk_impl(group, None, MemClkConfig::new(0));
        configure_sys_clk_impl(group, None, SysClkConfig::new(0));
        configure_apb_clk_impl(group, None, ApbClkConfig::new(0));
    });
    true
}

/// Restores the CPU clock and the dividers that the clock tree configures.
#[cfg(idle_frequency_scaling)]
pub(crate) fn restore_cpu_clock(clocks: &mut ClockTree) {
    let apb_clk = unwrap!(clocks.apb_clk());
    let sys_clk = unwrap!(clocks.sys_clk());
    let cpu_clk = unwrap!(clocks.cpu_clk());
    let mem_clk = unwrap!(clocks.mem_clk());
    let cpu_root_clk = unwrap!(clocks.cpu_root_clk());
    clocks.bus_clock_update(|group| {
        configure_apb_clk_impl(group, None, apb_clk);
        configure_sys_clk_impl(group, None, sys_clk);
        configure_cpu_clk_impl(group, None, cpu_clk);
        configure_mem_clk_impl(group, None, mem_clk);
        configure_cpu_root_clk_impl(group, None, cpu_root_clk);
    });
    crate::psram::implem::low_speed::exit();
}

fn configure_cpu_clk_impl(
    _group: &mut BusClockUpdate<'_>,
    _old: Option<CpuClkConfig>,
    new: CpuClkConfig,
) {
    HP_SYS_CLKRST::regs()
        .cpu_freq_ctrl0()
        .modify(|_, w| unsafe {
            w.cpu_clk_div_num().bits(new.divisor() as u8);
            w.cpu_clk_div_numerator().bits(0);
            w.cpu_clk_div_denominator().bits(0)
        });
    // MEM_CLK is a separate CPU branch and is limited to 160 MHz. Both
    // dividers must be latched together when raising the CPU frequency.
    HP_SYS_CLKRST::regs()
        .mem_freq_ctrl0()
        .modify(|_, w| w.mem_clk_div_num().bit(cpu_clk_frequency() > 160_000_000));
}

// MEM_CLK

fn configure_mem_clk_impl(
    _group: &mut BusClockUpdate<'_>,
    _old: Option<MemClkConfig>,
    new: MemClkConfig,
) {
    HP_SYS_CLKRST::regs()
        .mem_freq_ctrl0()
        .modify(|_, w| w.mem_clk_div_num().bit(new.divisor() == 1));
}

// SYS_CLK

fn configure_sys_clk_impl(
    _group: &mut BusClockUpdate<'_>,
    _old: Option<SysClkConfig>,
    new: SysClkConfig,
) {
    HP_SYS_CLKRST::regs()
        .sys_freq_ctrl0()
        .modify(|_, w| unsafe {
            w.sys_clk_div_num().bits(new.divisor() as u8);
            w.sys_clk_div_numerator().bits(0);
            w.sys_clk_div_denominator().bits(0)
        });
}

fn enable_apb_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do here
}

fn configure_apb_clk_impl(
    _group: &mut BusClockUpdate<'_>,
    _old: Option<ApbClkConfig>,
    new: ApbClkConfig,
) {
    HP_SYS_CLKRST::regs()
        .apb_freq_ctrl0()
        .modify(|_, w| unsafe {
            w.apb_clk_div_num().bits(new.divisor() as u8);
            w.apb_clk_div_numerator().bits(0);
            w.apb_clk_div_denominator().bits(0)
        });
}

fn enable_lp_fast_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do here
}

fn configure_lp_peri_clk_impl(
    _clocks: &mut ClockTree,
    _old: Option<LpPeriClkConfig>,
    new: LpPeriClkConfig,
) {
    LP_AON_CLK_RST::regs()
        .lproot_clk_div()
        .modify(|_, w| unsafe { w.lpperi_clk_div_num().bits(new.divisor() as u8) });
}

fn configure_lp_fast_clk_impl(
    _clocks: &mut ClockTree,
    _old: Option<LpFastClkConfig>,
    new: LpFastClkConfig,
) {
    LP_AON_CLK_RST::regs()
        .root_clk_conf()
        .modify(|_, w| match new {
            LpFastClkConfig::RcFast => w.fast_clk_sel().rc_fast(),
            LpFastClkConfig::Xtal => w.fast_clk_sel().xtal(),
        });
}

fn enable_lp_slow_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do here
}

fn configure_lp_slow_clk_impl(
    _clocks: &mut ClockTree,
    _old: Option<LpSlowClkConfig>,
    new: LpSlowClkConfig,
) {
    LP_AON_CLK_RST::regs()
        .root_clk_conf()
        .modify(|_, w| match new {
            LpSlowClkConfig::RcSlow => w.slow_clk_sel().rc_slow(),
            #[cfg(use_xtal32k)]
            LpSlowClkConfig::Xtal32k => w.slow_clk_sel().xtal32k(),
        });
}

fn enable_timg_calibration_clock_impl(_clocks: &mut ClockTree, en: bool) {
    // Do not gate the clock. After the gate opens, the calibration can start too late and time out.
    if en {
        HP_SYS_CLKRST::regs()
            .timergrp0_tgrt_ctrl0()
            .modify(|_, w| w.clk_en().set_bit());
    }
}

fn configure_timg_calibration_clock_impl(
    _clocks: &mut ClockTree,
    _old: Option<TimgCalibrationClockConfig>,
    new: TimgCalibrationClockConfig,
) {
    use crate::pac::hp_sys_clkrst::timergrp0_tgrt_ctrl0::CLK_SRC_SEL;
    let (source, divider): (CLK_SRC_SEL, u16) = match new {
        TimgCalibrationClockConfig::RcFastDivClk => (CLK_SRC_SEL::RcFast, 50),
        TimgCalibrationClockConfig::RcSlowClk => (CLK_SRC_SEL::RcSlow, 1),
        #[cfg(use_xtal32k)]
        TimgCalibrationClockConfig::Xtal32kClk => (CLK_SRC_SEL::Xtal32k, 1),
    };
    HP_SYS_CLKRST::regs().timergrp0_tgrt_ctrl0().modify(|_, w| {
        w.clk_src_sel().variant(source);
        unsafe { w.clk_div_num().bits(divider - 1) }
    });
}

// CRYPTO_CLK

fn enable_crypto_clk_impl(_clocks: &mut ClockTree, en: bool) {
    HP_SYS_CLKRST::regs().crypto_ctrl0().modify(|_, w| {
        w.crypto_sys_clk_en().bit(en);
        w.crypto_sec_clk_en().bit(en)
    });
}

fn configure_crypto_clk_impl(
    _clocks: &mut ClockTree,
    _old: Option<CryptoClkConfig>,
    new: CryptoClkConfig,
) {
    HP_SYS_CLKRST::regs()
        .crypto_ctrl0()
        .modify(|_, w| match new {
            CryptoClkConfig::Xtal => w.crypto_clk_src_sel().xtal(),
            CryptoClkConfig::RcFast => w.crypto_clk_src_sel().rc_fast(),
            CryptoClkConfig::PllF240m => w.crypto_clk_src_sel().pll_f240m(),
        });
}

// IOMUX_FUNCTION_CLOCK

fn configure_iomux_function_clock_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<IomuxFunctionClockConfig>,
    new_config: IomuxFunctionClockConfig,
) {
    HP_SYS_CLKRST::regs().iomux_ctrl0().modify(|_, w| {
        if matches!(new_config.source, IomuxFunctionClockSource::PllF80m) {
            w.clk_src_sel().ref_f80m();
        } else {
            w.clk_src_sel().xtal();
        }
        unsafe { w.clk_div_num().bits(new_config.div_num as u8) }
    });
}

impl TimgInstance {
    fn enable_function_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        match self {
            TimgInstance::Timg0 => HP_SYS_CLKRST::regs().timergrp0_ctrl0().modify(|_, w| {
                w.t0_clk_en().bit(en);
                w.t1_clk_en().bit(en)
            }),
            TimgInstance::Timg1 => HP_SYS_CLKRST::regs().timergrp1_ctrl0().modify(|_, w| {
                w.t0_clk_en().bit(en);
                w.t1_clk_en().bit(en)
            }),
        };
    }
    fn configure_function_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old: Option<TimgFunctionClockConfig>,
        new: TimgFunctionClockConfig,
    ) {
        match self {
            TimgInstance::Timg0 => {
                HP_SYS_CLKRST::regs()
                    .timergrp0_ctrl0()
                    .modify(|_, w| match new {
                        TimgFunctionClockConfig::XtalClk => {
                            w.t0_src_sel().xtal();
                            w.t1_src_sel().xtal()
                        }
                        TimgFunctionClockConfig::RcFastClk => {
                            w.t0_src_sel().rc_fast();
                            w.t1_src_sel().rc_fast()
                        }
                        TimgFunctionClockConfig::PllF80m => {
                            w.t0_src_sel().ref_f80m();
                            w.t1_src_sel().ref_f80m()
                        }
                    })
            }
            TimgInstance::Timg1 => {
                HP_SYS_CLKRST::regs()
                    .timergrp1_ctrl0()
                    .modify(|_, w| match new {
                        TimgFunctionClockConfig::XtalClk => {
                            w.t0_src_sel().xtal();
                            w.t1_src_sel().xtal()
                        }
                        TimgFunctionClockConfig::RcFastClk => {
                            w.t0_src_sel().rc_fast();
                            w.t1_src_sel().rc_fast()
                        }
                        TimgFunctionClockConfig::PllF80m => {
                            w.t0_src_sel().ref_f80m();
                            w.t1_src_sel().ref_f80m()
                        }
                    })
            }
        };
    }

    fn enable_wdt_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        match self {
            TimgInstance::Timg0 => HP_SYS_CLKRST::regs()
                .timergrp0_ctrl0()
                .modify(|_, w| w.wdt_clk_en().bit(en)),
            TimgInstance::Timg1 => HP_SYS_CLKRST::regs()
                .timergrp1_ctrl0()
                .modify(|_, w| w.wdt_clk_en().bit(en)),
        };
    }
    fn configure_wdt_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old: Option<TimgWdtClockConfig>,
        new: TimgWdtClockConfig,
    ) {
        match self {
            TimgInstance::Timg0 => {
                HP_SYS_CLKRST::regs()
                    .timergrp0_ctrl0()
                    .modify(|_, w| match new {
                        TimgWdtClockConfig::XtalClk => w.wdt_src_sel().xtal(),
                        TimgWdtClockConfig::RcFastClk => w.wdt_src_sel().rc_fast(),
                        TimgWdtClockConfig::PllF80m => w.wdt_src_sel().ref_f80m(),
                    })
            }
            TimgInstance::Timg1 => {
                HP_SYS_CLKRST::regs()
                    .timergrp1_ctrl0()
                    .modify(|_, w| match new {
                        TimgWdtClockConfig::XtalClk => w.wdt_src_sel().xtal(),
                        TimgWdtClockConfig::RcFastClk => w.wdt_src_sel().rc_fast(),
                        TimgWdtClockConfig::PllF80m => w.wdt_src_sel().ref_f80m(),
                    })
            }
        };
    }
}

impl RmtInstance {
    // RMT_SCLK

    fn enable_sclk_impl(self, _clocks: &mut ClockTree, en: bool) {
        HP_SYS::regs().rmt_mem_lp_ctrl().modify(|_, w| {
            w.rmt_mem_lp_force_ctrl().set_bit();
            w.rmt_mem_lp_en().bit(!en)
        });

        HP_SYS_CLKRST::regs()
            .rmt_ctrl0()
            .modify(|_, w| w.clk_en().bit(en));
    }

    fn configure_sclk_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<RmtSclkConfig>,
        new_config: RmtSclkConfig,
    ) {
        HP_SYS_CLKRST::regs()
            .rmt_ctrl0()
            .modify(|_, w| match new_config {
                RmtSclkConfig::XtalClk => w.clk_src_sel().xtal(),
                RmtSclkConfig::RcFastClk => w.clk_src_sel().rc_fast(),
                RmtSclkConfig::PllF80m => w.clk_src_sel().ref_f80m(),
            });
    }
}

impl TwaiInstance {
    // TWAI_FUNCTION_CLOCK

    fn enable_function_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        let regs = HP_SYS::regs();
        match self {
            TwaiInstance::Twai0 => regs.can0_mem_lp_ctrl().modify(|_, w| unsafe {
                w.can0_mem_lp_mode().bits(2);
                w.can0_mem_lp_en().bit(!en);
                w.can0_mem_force_ctrl().set_bit()
            }),
            TwaiInstance::Twai1 => regs.can1_mem_lp_ctrl().modify(|_, w| unsafe {
                w.can1_mem_lp_mode().bits(2);
                w.can1_mem_lp_en().bit(!en);
                w.can1_mem_force_ctrl().set_bit()
            }),
        };

        let regs = HP_SYS_CLKRST::regs();
        match self {
            TwaiInstance::Twai0 => regs.twai0_ctrl0().modify(|_, w| w.clk_en().bit(en)),
            TwaiInstance::Twai1 => regs.twai1_ctrl0().modify(|_, w| w.clk_en().bit(en)),
        };
    }

    fn configure_function_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<TwaiFunctionClockConfig>,
        new_config: TwaiFunctionClockConfig,
    ) {
        let regs = HP_SYS_CLKRST::regs();
        match self {
            TwaiInstance::Twai0 => regs.twai0_ctrl0().modify(|_, w| match new_config {
                TwaiFunctionClockConfig::Xtal => w.clk_src_sel().xtal(),
                TwaiFunctionClockConfig::PllF80m => w.clk_src_sel().ref_f80m(),
            }),
            TwaiInstance::Twai1 => regs.twai1_ctrl0().modify(|_, w| match new_config {
                TwaiFunctionClockConfig::Xtal => w.clk_src_sel().xtal(),
                TwaiFunctionClockConfig::PllF80m => w.clk_src_sel().ref_f80m(),
            }),
        };
    }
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
    HP_SYS_CLKRST::regs().psram_ctrl0().modify(|_, w| {
        w.pll_clk_en().bit(en);
        w.core_clk_en().bit(en)
    });
}

#[inline(always)]
fn select_psram_clock(config: PsramFunctionClockConfig) {
    HP_SYS_CLKRST::regs()
        .psram_ctrl0()
        .modify(|_, w| match config {
            PsramFunctionClockConfig::Xtal => w.clk_src_sel().xtal(),
            PsramFunctionClockConfig::Mpll => w.clk_src_sel().mpll(),
            PsramFunctionClockConfig::Cpll => w.clk_src_sel().cpll(),
        });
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

impl CordicInstance {
    fn enable_function_clock_impl(self, _clocks: &mut ClockTree, enabled: bool) {
        HP_SYS_CLKRST::regs()
            .cordic_ctrl0()
            .modify(|_, w| w.clk_en().bit(enabled));
    }

    fn configure_function_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<CordicFunctionClockConfig>,
        config: CordicFunctionClockConfig,
    ) {
        let clocks = HP_SYS_CLKRST::regs();
        let ctrl = clocks.cordic_ctrl0();
        let enabled = ctrl.read().clk_en().bit_is_set();
        ctrl.modify(|_, w| w.clk_en().clear_bit());

        clocks.cordic_ctrl1().write(|w| unsafe {
            let numerator = config.numerator() as u8;
            w.clk_div_num().bits((config.divider() - 1) as u8);
            w.clk_div_numerator().bits(numerator);
            // The register uses `0 / 0` for integer dividers.
            let denominator = if numerator == 0 {
                0
            } else {
                config.denominator()
            };
            w.clk_div_denonimator().bits(denominator as u8)
        });
        ctrl.modify(|_, w| {
            match config.source() {
                CordicFunctionClockSource::Xtal => w.clk_src_sel().xtal(),
                CordicFunctionClockSource::RcFast => w.clk_src_sel().rc_fast(),
                CordicFunctionClockSource::PllF160m => w.clk_src_sel().pll_f160m(),
            };
            w.clk_en().bit(enabled)
        });
    }
}

impl ParlIoInstance {
    // PARL_IO_RX_CLOCK

    fn enable_rx_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        HP_SYS_CLKRST::regs()
            .parlio_rx_ctrl0()
            .modify(|_, w| w.clk_en().bit(en));
    }

    fn configure_rx_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<ParlIoClkConfig>,
        new_config: ParlIoClkConfig,
    ) {
        // The driver selects the pad clock itself.
        HP_ALIVE_SYS::regs()
            .hp_pad_parlio_ctrl()
            .modify(|_, w| w.hp_pad_parlio_rx_clk_en().clear_bit());
        HP_SYS_CLKRST::regs()
            .parlio_rx_ctrl0()
            .modify(|_, w| match new_config {
                ParlIoClkConfig::XtalClk => w.clk_src_sel().xtal(),
                ParlIoClkConfig::RcFastClk => w.clk_src_sel().rc_fast(),
                ParlIoClkConfig::PllF160m => w.clk_src_sel().pll_f160m(),
            });
    }

    // PARL_IO_TX_CLOCK

    fn enable_tx_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        HP_SYS_CLKRST::regs()
            .parlio_tx_ctrl0()
            .modify(|_, w| w.clk_en().bit(en));
    }

    fn configure_tx_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<ParlIoClkConfig>,
        new_config: ParlIoClkConfig,
    ) {
        // The driver selects the pad clock itself.
        HP_ALIVE_SYS::regs()
            .hp_pad_parlio_ctrl()
            .modify(|_, w| w.hp_pad_parlio_tx_clk_en().clear_bit());
        HP_SYS_CLKRST::regs()
            .parlio_tx_ctrl0()
            .modify(|_, w| match new_config {
                ParlIoClkConfig::XtalClk => w.clk_src_sel().xtal(),
                ParlIoClkConfig::RcFastClk => w.clk_src_sel().rc_fast(),
                ParlIoClkConfig::PllF160m => w.clk_src_sel().pll_f160m(),
            });
    }
}

impl LcdCamInstance {
    fn enable_shared_core_clock(self, clocks: &ClockTree, en: bool) {
        let idx = self as usize;
        let sibling_held = clocks.lcd_cam_lcd_clock_refcount[idx] > 0
            || clocks.lcd_cam_cam_clock_refcount[idx] > 0;
        if !en && sibling_held {
            return;
        }

        HP_SYS::regs().lcdcam_mem_lp_ctrl().modify(|_, w| {
            w.lcdcam_mem_lp_force_ctrl().set_bit();
            w.lcdcam_mem_lp_en().bit(!en)
        });
        // Shared LCD/CAM core clock. Divider stores N - 1.
        HP_SYS_CLKRST::regs().lcdcam_lcdcam_ctrl0().modify(|_, w| {
            w.clk_en().bit(en);
            w.clk_src_sel().xtal();
            unsafe { w.clk_div_num().bits(0) }
        });
    }

    fn enable_lcd_clock_impl(self, clocks: &mut ClockTree, en: bool) {
        self.enable_shared_core_clock(clocks, en);
        HP_SYS_CLKRST::regs()
            .lcdcam_lcd_ctrl0()
            .modify(|_, w| w.clk_en().bit(en));
    }

    fn configure_lcd_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<LcdCamLcdClockConfig>,
        new_config: LcdCamLcdClockConfig,
    ) {
        // Register stores N - 1.
        let div_num = (new_config.div_num() - 1) as u8;
        HP_SYS_CLKRST::regs().lcdcam_lcd_ctrl0().modify(|_, w| {
            match new_config.sclk() {
                LcdCamLcdClockSclk::XtalClk => w.clk_src_sel().xtal(),
                LcdCamLcdClockSclk::PllF160m => w.clk_src_sel().pll_f160m(),
            };
            unsafe {
                w.clk_div_num().bits(div_num);
                w.clk_div_denominator().bits(new_config.div_a() as u8);
                w.clk_div_numerator().bits(new_config.div_b() as u8)
            }
        });
    }

    fn enable_cam_clock_impl(self, clocks: &mut ClockTree, en: bool) {
        self.enable_shared_core_clock(clocks, en);
        HP_SYS_CLKRST::regs()
            .lcdcam_cam_ctrl0()
            .modify(|_, w| w.clk_en().bit(en));
    }

    fn configure_cam_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<LcdCamCamClockConfig>,
        new_config: LcdCamCamClockConfig,
    ) {
        let div_num = (new_config.div_num() - 1) as u8;
        HP_SYS_CLKRST::regs().lcdcam_cam_ctrl0().modify(|_, w| {
            match new_config.sclk() {
                LcdCamCamClockSclk::XtalClk => w.clk_src_sel().xtal(),
                LcdCamCamClockSclk::PllF160m => w.clk_src_sel().pll_f160m(),
            };
            unsafe {
                w.clk_div_num().bits(div_num);
                w.clk_div_denominator().bits(new_config.div_a() as u8);
                w.clk_div_numerator().bits(new_config.div_b() as u8)
            }
        });
    }
}

// BLE_LP_XTAL_CLK

fn enable_ble_lp_xtal_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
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
        w.clk_lp_timer_sel_osc_slow().clear_bit();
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

    // IDF `modem_lpcon_ll_reset_ble_rtc_timer`.
    MODEM_LPCON::regs()
        .rst_conf()
        .modify(|_, w| w.rst_lp_timer().set_bit());
    MODEM_LPCON::regs()
        .rst_conf()
        .modify(|_, w| w.rst_lp_timer().clear_bit());
}
