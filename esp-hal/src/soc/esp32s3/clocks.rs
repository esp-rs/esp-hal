//! Clock tree definitions and implementations for ESP32-S3.
//!
//! Remarks:
//! - Enabling a clock node assumes it has first been configured. Some fixed clock nodes don't need
//!   to be configured.
//! - Some information may be assumed, e.g. the possibility to disable watchdog timers before clock
//!   configuration.
//! - Internal RC oscillators (136k RC_SLOW and 17.5M RC_FAST) are not calibrated here, this system
//!   can only give a rough estimate of their frequency. They can be calibrated separately using a
//!   known crystal frequency.
//! - Some of the SOC capabilities are not implemented.
#![allow(dead_code, reason = "Some of this is bound to be unused")]
#![allow(missing_docs, reason = "Experimental")]

// TODO: This is a temporary place for this, should probably be moved into clocks_ll.

use esp_rom_sys::rom::{ets_delay_us, ets_update_cpu_frequency_rom};

use crate::{
    peripherals::{I2C_ANA_MST, LCD_CAM, LPWR, RMT, SYSTEM, TIMG0, TIMG1},
    soc::{regi2c, xtal32k},
    time::Rate,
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
    // The presets use 480MHz PLL by default, because that is the default value the chip boots
    // with, and changing it breaks USB Serial/JTAG.
    const PRESET_80: ClockConfig = ClockConfig {
        xtal_clk: None,
        system_pre_div: None,
        pll_clk: Some(PllClkConfig::_480),
        cpu_pll_div_out: Some(CpuPllDivOutConfig::_80),
        cpu_clk: Some(CpuClkConfig::Pll),
        rc_fast_clk_div_n: Some(RcFastClkDivNConfig::new(0)),
        rtc_slow_clk: Some(xtal32k::default_rtc_slow_clk()),
        ble_lp_clk: Some(BleLpClkConfig::Xtal),
        rtc_fast_clk: Some(RtcFastClkConfig::Rc),
        low_power_clk: Some(LowPowerClkConfig::RtcSlow),
        timg_calibration_clock: None,
    };
    const PRESET_160: ClockConfig = ClockConfig {
        xtal_clk: None,
        system_pre_div: None,
        pll_clk: Some(PllClkConfig::_480),
        cpu_pll_div_out: Some(CpuPllDivOutConfig::_160),
        cpu_clk: Some(CpuClkConfig::Pll),
        rc_fast_clk_div_n: Some(RcFastClkDivNConfig::new(0)),
        rtc_slow_clk: Some(xtal32k::default_rtc_slow_clk()),
        ble_lp_clk: Some(BleLpClkConfig::Xtal),
        rtc_fast_clk: Some(RtcFastClkConfig::Rc),
        low_power_clk: Some(LowPowerClkConfig::RtcSlow),
        timg_calibration_clock: None,
    };
    const PRESET_240: ClockConfig = ClockConfig {
        xtal_clk: None,
        system_pre_div: None,
        pll_clk: Some(PllClkConfig::_480),
        cpu_pll_div_out: Some(CpuPllDivOutConfig::_240),
        cpu_clk: Some(CpuClkConfig::Pll),
        rc_fast_clk_div_n: Some(RcFastClkDivNConfig::new(0)),
        rtc_slow_clk: Some(xtal32k::default_rtc_slow_clk()),
        ble_lp_clk: Some(BleLpClkConfig::Xtal),
        rtc_fast_clk: Some(RtcFastClkConfig::Rc),
        low_power_clk: Some(LowPowerClkConfig::RtcSlow),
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
            // TODO: support multiple crystal frequencies (esp-idf supports 32M).
            self.xtal_clk = Some(XtalClkConfig::_40);
        }

        // Switch CPU to XTAL before reconfiguring PLL.
        configure_xtal_clk(clocks, XtalClkConfig::_40);
        configure_system_pre_div(clocks, SystemPreDivConfig::new(0));
        configure_cpu_clk(clocks, CpuClkConfig::Xtal);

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
/// The BBPLL loses its analog configuration while the RTC controller powers it down, for example in
/// a light sleep.
pub(crate) fn reconfigure_pll(clocks: &mut ClockTree) {
    if clocks.pll_clk_refcount > 0 {
        enable_pll_clk_impl(clocks, true);
    }
}

fn enable_pll_clk_impl(clocks: &mut ClockTree, en: bool) {
    // regi2c_ctrl_ll_i2c_bbpll_enable
    I2C_ANA_MST::regs()
        .ana_config()
        .modify(|_, w| w.bbpll_pd().bit(!en));

    LPWR::regs().options0().modify(|_, w| {
        let power_down = !en;
        w.bb_i2c_force_pd().bit(power_down);
        w.bbpll_force_pd().bit(power_down);
        w.bbpll_i2c_force_pd().bit(power_down)
    });

    if !en {
        return;
    }

    ensure_voltage_raised();

    // Analog part
    let pll_freq = unwrap!(clocks.pll_clk);
    let xtal_freq = unwrap!(clocks.xtal_clk);

    let div_ref: u8;
    let div7_0: u8;
    let dr1: u8;
    let dr3: u8;
    let dchgp: u8;
    let dcur: u8;
    let dbias = 3;
    match pll_freq {
        PllClkConfig::_480 => {
            // Configure 480M PLL
            match xtal_freq {
                XtalClkConfig::_40 => {
                    div_ref = 0;
                    // Will multiply by 8 + 4 = 12
                    div7_0 = 8;
                    dr1 = 0;
                    dr3 = 0;
                    dchgp = 5;
                    dcur = 3;
                }
            }

            // Set the MODE_HF bit
            regi2c::I2C_BBPLL_REG4.write_reg(0x6b);
        }
        PllClkConfig::_320 => {
            // Configure 320M PLL
            match xtal_freq {
                XtalClkConfig::_40 => {
                    div_ref = 0;
                    // Will multiply by 4 + 4 = 8
                    div7_0 = 4;
                    dr1 = 0;
                    dr3 = 0;
                    dchgp = 5;
                    dcur = 3;
                }
            }

            // Clear the MODE_HF bit
            regi2c::I2C_BBPLL_REG4.write_reg(0x69);
        }
    }

    const I2C_BBPLL_OC_DCHGP_LSB: u32 = 4;
    const I2C_BBPLL_OC_DLREF_SEL_LSB: u32 = 6;
    const I2C_BBPLL_OC_DHREF_SEL_LSB: u32 = 4;

    let i2c_bbpll_lref = (dchgp << I2C_BBPLL_OC_DCHGP_LSB) | div_ref;

    let i2c_bbpll_dcur =
        (1 << I2C_BBPLL_OC_DLREF_SEL_LSB) | (3 << I2C_BBPLL_OC_DHREF_SEL_LSB) | dcur;

    regi2c::I2C_BBPLL_OC_REF.write_reg(i2c_bbpll_lref);
    regi2c::I2C_BBPLL_OC_DIV_REG.write_reg(div7_0);
    regi2c::I2C_BBPLL_OC_DR1.write_field(dr1);
    regi2c::I2C_BBPLL_OC_DR3.write_field(dr3);
    regi2c::I2C_BBPLL_REG6.write_reg(i2c_bbpll_dcur);
    regi2c::I2C_BBPLL_OC_VCO_DBIAS.write_field(dbias);

    // Start BBPLL self-calibration
    I2C_ANA_MST::regs().ana_conf0().modify(|_, w| {
        w.bbpll_stop_force_high().clear_bit();
        w.bbpll_stop_force_low().set_bit()
    });

    // WAIT CALIBRATION DONE
    while I2C_ANA_MST::regs()
        .ana_conf0()
        .read()
        .bbpll_cal_done()
        .bit_is_clear()
    {}

    // workaround bbpll calibration might stop early
    crate::rom::ets_delay_us(10);

    // BBPLL CALIBRATION STOP
    I2C_ANA_MST::regs().ana_conf0().modify(|_, w| {
        w.bbpll_stop_force_high().set_bit();
        w.bbpll_stop_force_low().clear_bit()
    });

    ensure_voltage_minimal();
}

fn configure_pll_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<PllClkConfig>,
    _config: PllClkConfig,
) {
    // Nothing to do. The PLL may still be powered down. We'll configure it in
    // `enable_pll_clk_impl`.
}

// RC_FAST_CLK

fn enable_rc_fast_clk_impl(_clocks: &mut ClockTree, en: bool) {
    // XPD_RC_OSCILLATOR exists but we'll manage that separately
    const RTC_CNTL_FOSC_DFREQ_DEFAULT: u8 = 100;
    LPWR::regs().clk_conf().modify(|_, w| {
        // Confusing CK8M naming inherited from ESP32?

        // CK8M_DFREQ value controls tuning of 8M clock.
        unsafe { w.ck8m_dfreq().bits(RTC_CNTL_FOSC_DFREQ_DEFAULT) };

        w.enb_ck8m().bit(!en);
        w.dig_clk8m_en().bit(en); // digital system clock gate
        // Do not force the clock either way.
        w.ck8m_force_pd().clear_bit();
        w.ck8m_force_pu().clear_bit()
    });
    LPWR::regs()
        .timer1()
        .modify(|_, w| unsafe { w.ck8m_wait().bits(if en { 5 } else { 20 }) });
}

// XTAL32K_CLK

#[cfg(use_xtal32k)]
fn enable_xtal32k_clk_impl(_clocks: &mut ClockTree, en: bool) {
    // RTCIO could be configured to allow an external oscillator to be used. We could model this
    // with a MUX, probably, but this is omitted for now for simplicity.

    const CLK_LL_XTAL_32K_DAC_VAL: u8 = 3;
    const CLK_LL_XTAL_32K_DRES_VAL: u8 = 3;
    const CLK_LL_XTAL_32K_DGM_VAL: u8 = 3;
    const CLK_LL_XTAL_32K_DBUF_VAL: bool = true; // differential buffer
    LPWR::regs().ext_xtl_conf().modify(|_, w| unsafe {
        w.xtal32k_gpio_sel().bit(false);

        w.dac_xtal_32k().bits(CLK_LL_XTAL_32K_DAC_VAL);
        w.dres_xtal_32k().bits(CLK_LL_XTAL_32K_DRES_VAL);
        w.dgm_xtal_32k().bits(CLK_LL_XTAL_32K_DGM_VAL);
        w.dbuf_xtal_32k().bit(CLK_LL_XTAL_32K_DBUF_VAL);

        w.xpd_xtal_32k().bit(en)
    });
    LPWR::regs()
        .clk_conf()
        .modify(|_, w| w.dig_xtal32k_en().bit(en));
}

// RC_SLOW_CLK

fn enable_rc_slow_clk_impl(_clocks: &mut ClockTree, en: bool) {
    if en {
        // SCK_DCAP value controls tuning of 136k clock. The higher the value of DCAP, the lower the
        // frequency. There is no separate enable bit, just make sure the calibration value is set.
        const RTC_CNTL_SCK_DCAP_DEFAULT: u8 = 255;
        LPWR::regs()
            .rtc()
            .modify(|_, w| unsafe { w.sck_dcap().bits(RTC_CNTL_SCK_DCAP_DEFAULT) });

        // Also configure the divider here to its usual value of 1.

        // Updating the divider should be part of the RC_SLOW_CLK divider config:
        let slow_clk_conf = LPWR::regs().slow_clk_conf();
        // Invalidate
        let new_value = slow_clk_conf.modify(|_, w| w.ana_clk_div_vld().clear_bit());
        // Update divider
        let new_value = slow_clk_conf.write(|w| unsafe {
            w.bits(new_value);
            w.ana_clk_div().bits(0)
        });
        // Re-synchronize
        slow_clk_conf.write(|w| {
            unsafe { w.bits(new_value) };
            w.ana_clk_div_vld().set_bit()
        });
    }
}

// RC_FAST_DIV_CLK

fn enable_rc_fast_div_clk_impl(_clocks: &mut ClockTree, en: bool) {
    LPWR::regs()
        .clk_conf()
        .modify(|_, w| w.enb_ck8m_div().bit(!en));
}

// SYSTEM_PRE_DIV_IN

fn enable_system_pre_div_in_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

fn configure_system_pre_div_in_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<SystemPreDivInConfig>,
    _new_config: SystemPreDivInConfig,
) {
    // Nothing to do.
}

// SYSTEM_PRE_DIV

fn enable_system_pre_div_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

fn configure_system_pre_div_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<SystemPreDivConfig>,
    new_config: SystemPreDivConfig,
) {
    SYSTEM::regs()
        .sysclk_conf()
        .modify(|_, w| unsafe { w.pre_div_cnt().bits(new_config.divisor() as u16 & 0x3FF) });
}

// CPU_PLL_DIV_OUT

fn enable_cpu_pll_div_out_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

fn configure_cpu_pll_div_out_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<CpuPllDivOutConfig>,
    _config: CpuPllDivOutConfig,
) {
    // Nothing to do.
}

// APB_CLK

fn enable_apb_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

fn configure_apb_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<ApbClkConfig>,
    _new_config: ApbClkConfig,
) {
    // Nothing to do.
}

// CRYPTO_PWM_CLK

fn enable_crypto_pwm_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

fn configure_crypto_pwm_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<CryptoPwmClkConfig>,
    _new_config: CryptoPwmClkConfig,
) {
    // Nothing to do.
}

// CPU_CLK

fn configure_cpu_clk_impl(
    clocks: &mut ClockTree,
    _old_config: Option<CpuClkConfig>,
    new_config: CpuClkConfig,
) {
    // Based on TRM Table 7.2-2
    let clock_source_sel1_bit = clocks.pll_clk == Some(PllClkConfig::_480);

    ensure_voltage_raised();
    if new_config == CpuClkConfig::Pll {
        SYSTEM::regs().cpu_per_conf().modify(|_, w| {
            match (clocks.pll_clk, clocks.cpu_pll_div_out) {
                (Some(_), Some(CpuPllDivOutConfig::_80)) => w.cpuperiod_sel().mhz80(),
                (Some(_), Some(CpuPllDivOutConfig::_160)) => w.cpuperiod_sel().mhz160(),
                (Some(PllClkConfig::_480), Some(CpuPllDivOutConfig::_240)) => {
                    w.cpuperiod_sel().mhz240()
                }
                // don't care
                _ => w.cpuperiod_sel().mhz80(),
            };
            if clock_source_sel1_bit {
                w.pll_freq_sel().pll480m()
            } else {
                w.pll_freq_sel().pll320m()
            }
        });
    }

    SYSTEM::regs().sysclk_conf().modify(|_, w| {
        unsafe { w.pre_div_cnt().bits(0) };
        match new_config {
            CpuClkConfig::Xtal => w.soc_clk_sel().xtal(),
            CpuClkConfig::RcFast => w.soc_clk_sel().rc_fast(),
            CpuClkConfig::Pll => w.soc_clk_sel().pll(),
        }
    });

    let cpu_freq = Rate::from_hz(cpu_clk_frequency());
    ets_update_cpu_frequency_rom(cpu_freq.as_mhz());

    ensure_voltage_minimal();
}

// There are totally 6 LDO slaves(all on by default). At the moment of switching LDO slave, LDO
// voltage will also change instantaneously. LDO slave can reduce the voltage change caused
// by switching frequency. CPU frequency <= 40M : just open 3 LDO slaves; CPU frequency =
// 80M : open 4 LDO slaves; CPU frequency = 160M : open 5 LDO slaves; CPU frequency = 240M :
// open 6 LDO slaves;
//
// LDO voltage will decrease at the moment of switching from low frequency to high frequency;
// otherwise, LDO voltage will increase. In order to reduce LDO voltage drop, LDO voltage
// should rise first then fall.

const RTC_CNTL_DBIAS_1V10: u8 = 4;
const RTC_CNTL_DBIAS_1V25: u8 = 7;

const V_RTC_MID_MUL10000: i32 = 10181;
const V_DIG_MID_MUL10000: i32 = 10841;
const K_RTC_MID_MUL10000: i32 = 198;
const K_DIG_MID_MUL10000: i32 = 211;

use crate::efuse;

const fn sign_extend(value: u8, bits: u8) -> i32 {
    let sign_bit = 1 << (bits - 1);
    let mask = !(sign_bit as u32 - 1);

    if value & sign_bit != 0 {
        (value as i32) | mask as i32
    } else {
        value as i32
    }
}

fn dig_dbias_v1() -> u8 {
    efuse::read_field_le(efuse::DIG_DBIAS_HVT)
}
fn rtc_dbias_v1(dig_dbias: u8) -> u8 {
    // 7-bit two's complement
    let k_rtc_ldo = efuse::read_field_le::<u8>(efuse::K_RTC_LDO);
    let k_dig_ldo = efuse::read_field_le::<u8>(efuse::K_DIG_LDO);
    // 8-bit two's complement
    let v_rtc_bias20 = efuse::read_field_le::<u8>(efuse::V_RTC_DBIAS20);
    let v_dig_bias20 = efuse::read_field_le::<u8>(efuse::V_DIG_DBIAS20);

    // Sign extend values:
    let k_rtc_ldo = sign_extend(k_rtc_ldo, 7);
    let k_dig_ldo = sign_extend(k_dig_ldo, 7);
    let v_rtc_bias20 = sign_extend(v_rtc_bias20, 8);
    let v_dig_bias20 = sign_extend(v_dig_bias20, 8);

    let v_rtc_dbias20_real_mul10000 = V_RTC_MID_MUL10000 + v_rtc_bias20 * 10000 / 500;
    let v_dig_dbias20_real_mul10000 = V_DIG_MID_MUL10000 + v_dig_bias20 * 10000 / 500;
    let k_rtc_ldo_real_mul10000 = K_RTC_MID_MUL10000 + k_rtc_ldo;
    let k_dig_ldo_real_mul10000 = K_DIG_MID_MUL10000 + k_dig_ldo;

    let v_dig_nearest_1v15_mul10000 =
        v_dig_dbias20_real_mul10000 + k_dig_ldo_real_mul10000 * (dig_dbias as i32 - 20);

    search_nearest(
        v_rtc_dbias20_real_mul10000,
        k_rtc_ldo_real_mul10000,
        v_dig_nearest_1v15_mul10000 - 250,
    )
}
fn dig1v3_dbias_v1() -> u8 {
    // 7-bit two's complement
    let k_dig_ldo = efuse::read_field_le::<u8>(efuse::K_DIG_LDO);
    // 8-bit two's complement
    let v_dig_bias20 = efuse::read_field_le::<u8>(efuse::V_DIG_DBIAS20);

    // Sign extend values:
    let k_dig_ldo = sign_extend(k_dig_ldo, 7);
    let v_dig_bias20 = sign_extend(v_dig_bias20, 8);

    let v_dig_dbias20_real_mul10000 = V_DIG_MID_MUL10000 + v_dig_bias20 * 10000 / 500;
    let k_dig_ldo_real_mul10000 = K_DIG_MID_MUL10000 + k_dig_ldo;

    search_nearest(v_dig_dbias20_real_mul10000, k_dig_ldo_real_mul10000, 13000)
}

fn search_nearest(v: i32, k: i32, max: i32) -> u8 {
    for dbias in 15..31 {
        let nearest = v + k * (dbias as i32 - 20);
        if nearest >= max {
            return dbias;
        }
    }

    31
}

/// Returns whether the eFuse data contains values for PVT (Process/Voltage/Temperature)
/// calibration.
///
/// The calibration is meant to widen the range of conditions under which the
/// chip can operate reliably. Based on factory calibration, it implements linear
/// search for `dbias` values which produce the closest minimum voltage applied to the RTC
/// and digital power domains.
fn pvt_supported() -> bool {
    let (blk_major, blk_minor) = efuse::block_version();

    // Block version was introduced at v1.2, above which the PVT are all supported.
    // Before that, blk1_ver (a.k.a. blk_minor now) == 1 indicates the support of PVT.
    (blk_major == 0 && blk_minor == 1) || (blk_major == 1 && blk_minor >= 2) || blk_major > 1
}

fn ensure_voltage_raised() {
    let cpu_freq = cpu_clk_frequency();
    let pd_slave = cpu_freq / 80_000_000;

    if cpu_freq == 240_000_000 {
        let mut rtc_dbias_pvt_240m = 28;
        let mut dig_dbias_pvt_240m = 28;

        if pvt_supported() {
            let dig_dbias = dig_dbias_v1();
            if dig_dbias != 0 {
                let dig1v3_dbias = dig1v3_dbias_v1();

                dig_dbias_pvt_240m = dig1v3_dbias.min(dig_dbias + 3);
                rtc_dbias_pvt_240m = rtc_dbias_v1(dig_dbias_pvt_240m);
            }
        }

        regi2c::I2C_DIG_REG_EXT_RTC_DREG.write_field(rtc_dbias_pvt_240m);
        regi2c::I2C_DIG_REG_EXT_DIG_DREG.write_field(dig_dbias_pvt_240m);

        ets_delay_us(40);
    }

    LPWR::regs()
        .date()
        .modify(|_, w| unsafe { w.ldo_slave().bits(0x7 >> pd_slave) });
}

fn ensure_voltage_minimal() {
    let cpu_freq = cpu_clk_frequency();
    let pd_slave = cpu_freq / 80_000_000;

    if cpu_freq < 240_000_000 {
        let mut rtc_dbias_pvt_non_240m = 27;
        let mut dig_dbias_pvt_non_240m = 27;

        if pvt_supported() {
            let dig_dbias = dig_dbias_v1();
            if dig_dbias != 0 {
                let dig1v3_dbias = dig1v3_dbias_v1();

                dig_dbias_pvt_non_240m = dig1v3_dbias.min(dig_dbias + 2);
                rtc_dbias_pvt_non_240m = rtc_dbias_v1(dig_dbias_pvt_non_240m);
            }
        }

        regi2c::I2C_DIG_REG_EXT_RTC_DREG.write_field(rtc_dbias_pvt_non_240m);
        regi2c::I2C_DIG_REG_EXT_DIG_DREG.write_field(dig_dbias_pvt_non_240m);

        ets_delay_us(40);
    }

    LPWR::regs()
        .date()
        .modify(|_, w| unsafe { w.ldo_slave().bits(0x7 >> pd_slave) });
}

// PLL_D2

fn enable_pll_d2_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

// PLL_160M

fn enable_pll_160m_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

// APB_80M

fn enable_apb_80m_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

// RC_FAST_CLK_DIV_N

fn enable_rc_fast_clk_div_n_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

fn configure_rc_fast_clk_div_n_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<RcFastClkDivNConfig>,
    new_config: RcFastClkDivNConfig,
) {
    let clk_conf = LPWR::regs().clk_conf();
    // Invalidate because we may be changing the divider from some other value
    let new_value = clk_conf.modify(|_, w| w.ck8m_div_sel_vld().clear_bit());
    // Update divider
    let new_value = clk_conf.write(|w| unsafe {
        w.bits(new_value);
        w.ck8m_div_sel().bits(new_config.divisor() as u8)
    });
    // Re-synchronize
    clk_conf.write(|w| {
        unsafe { w.bits(new_value) };
        w.ck8m_div_sel_vld().set_bit()
    });
}

// XTAL_DIV_CLK

fn enable_xtal_div_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

// RTC_SLOW_CLK

fn enable_rtc_slow_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

fn configure_rtc_slow_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<RtcSlowClkConfig>,
    new_config: RtcSlowClkConfig,
) {
    LPWR::regs().clk_conf().modify(|_, w| match new_config {
        #[cfg(use_xtal32k)]
        RtcSlowClkConfig::Xtal32k => w.ana_clk_rtc_sel().xtal32k(),
        RtcSlowClkConfig::RcSlow => w.ana_clk_rtc_sel().rc_slow(),
        RtcSlowClkConfig::RcFast => w.ana_clk_rtc_sel().rc_fast_div(),
    });
    ets_delay_us(300);
}

// RTC_FAST_CLK

fn enable_rtc_fast_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

fn configure_rtc_fast_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<RtcFastClkConfig>,
    new_config: RtcFastClkConfig,
) {
    LPWR::regs().clk_conf().modify(|_, w| match new_config {
        RtcFastClkConfig::Xtal => w.fast_clk_rtc_sel().xtal_d2(),
        RtcFastClkConfig::Rc => w.fast_clk_rtc_sel().rc_fast(),
    });
    ets_delay_us(3);
}

// LOW_POWER_CLK

fn enable_low_power_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing in esp-idf does this - is this managed by hardware, or the radio blobs?
}

fn configure_low_power_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<LowPowerClkConfig>,
    new_config: LowPowerClkConfig,
) {
    // The divider resets to 255. The Wi-Fi light sleep timer expects the undivided clock.
    SYSTEM::regs()
        .bt_lpck_div_int()
        .modify(|_, w| unsafe { w.bt_lpck_div_num().bits(0) });
    SYSTEM::regs().bt_lpck_div_frac().modify(|_, w| {
        w.lpclk_sel_8m()
            .bit(new_config == LowPowerClkConfig::RcFast);
        w.lpclk_sel_rtc_slow()
            .bit(new_config == LowPowerClkConfig::RtcSlow);
        w.lpclk_sel_xtal()
            .bit(new_config == LowPowerClkConfig::Xtal);
        w.lpclk_sel_xtal32k().bit({
            cfg_select! {
                use_xtal32k => new_config == LowPowerClkConfig::Xtal32k,
                _ => false,
            }
        })
    });
}

// UART_MEM_CLK

fn enable_uart_mem_clk_impl(_clocks: &mut ClockTree, en: bool) {
    // TODO: these functions (peripheral bus clock control) should be generated,
    // replacing current PeripheralClockControl code.
    SYSTEM::regs()
        .perip_clk_en0()
        .modify(|_, w| w.uart_mem_clk_en().bit(en));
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
        TimgCalibrationClockConfig::RcFastDivClk => w.rtc_cali_clk_sel().rc_fast_div(),
        #[cfg(use_xtal32k)]
        TimgCalibrationClockConfig::Xtal32kClk => w.rtc_cali_clk_sel().xtal32k(),
    });
}

impl LcdCamInstance {
    // LCD_CAM_LCD_CLOCK

    fn enable_lcd_clock_impl(self, _clocks: &mut ClockTree, _en: bool) {
        // The selector doubles as the clock gate, so gating is handled by
        // `configure_lcd_clock_impl`.
    }

    fn configure_lcd_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<LcdCamLcdClockConfig>,
        new_config: LcdCamLcdClockConfig,
    ) {
        LCD_CAM::regs().lcd_clock().modify(|_, w| {
            // The divider is 8 bits wide, the maximum divisor of 256 is encoded as 0.
            unsafe {
                w.lcd_clkm_div_num().bits(new_config.div_num() as u8);
                w.lcd_clkm_div_a().bits(new_config.div_a() as u8);
                w.lcd_clkm_div_b().bits(new_config.div_b() as u8);
            }
            match new_config.sclk() {
                LcdCamLcdClockSclk::XtalClk => w.lcd_clk_sel().xtal(),
                LcdCamLcdClockSclk::PllD2 => w.lcd_clk_sel().pll_d2(),
                LcdCamLcdClockSclk::Pll160m => w.lcd_clk_sel().pll_f160m(),
            }
        });
    }

    // LCD_CAM_CAM_CLOCK

    fn enable_cam_clock_impl(self, _clocks: &mut ClockTree, _en: bool) {
        // The selector doubles as the clock gate, so gating is handled by
        // `configure_cam_clock_impl`.
    }

    fn configure_cam_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<LcdCamCamClockConfig>,
        new_config: LcdCamCamClockConfig,
    ) {
        LCD_CAM::regs().cam_ctrl().modify(|_, w| {
            // The divider is 8 bits wide, the maximum divisor of 256 is encoded as 0.
            unsafe {
                w.cam_clkm_div_num().bits(new_config.div_num() as u8);
                w.cam_clkm_div_a().bits(new_config.div_a() as u8);
                w.cam_clkm_div_b().bits(new_config.div_b() as u8);
            }
            match new_config.sclk() {
                LcdCamCamClockSclk::XtalClk => w.cam_clk_sel().xtal(),
                LcdCamCamClockSclk::PllD2 => w.cam_clk_sel().pll_d2(),
                LcdCamCamClockSclk::Pll160m => w.cam_clk_sel().pll_f160m(),
            }
        });
    }
}

impl McpwmInstance {
    // MCPWM_FUNCTION_CLOCK

    fn enable_function_clock_impl(self, _clocks: &mut ClockTree, _en: bool) {
        // Nothing to do.
    }

    fn configure_function_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<McpwmFunctionClockConfig>,
        _new_config: McpwmFunctionClockConfig,
    ) {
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
        RMT::regs()
            .sys_conf()
            .modify(|_, w| w.sclk_active().bit(en));
    }

    fn configure_sclk_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<RmtSclkConfig>,
        new_config: RmtSclkConfig,
    ) {
        RMT::regs().sys_conf().modify(|_, w| {
            w.clk_en().clear_bit();
            match new_config {
                RmtSclkConfig::ApbClk => w.sclk_sel().apb(),
                RmtSclkConfig::RcFastClk => w.sclk_sel().rc_fast(),
                RmtSclkConfig::XtalClk => w.sclk_sel().xtal(),
            }
        });
    }
}

impl TimgInstance {
    // TIMG_FUNCTION_CLOCK
    // Note that the function clock is a pre-requisite of the timer, but does not enable the
    // counter.

    fn enable_function_clock_impl(self, _clocks: &mut ClockTree, en: bool) {
        let regs = match self {
            TimgInstance::Timg0 => TIMG0::regs(),
            TimgInstance::Timg1 => TIMG1::regs(),
        };
        regs.regclk().modify(|_, w| w.clk_en().bit(en));
    }

    fn configure_function_clock_impl(
        self,
        _clocks: &mut ClockTree,
        _old_config: Option<TimgFunctionClockConfig>,
        new_config: TimgFunctionClockConfig,
    ) {
        let regs = match self {
            TimgInstance::Timg0 => TIMG0::regs(),
            TimgInstance::Timg1 => TIMG1::regs(),
        };
        for i in 0..2 {
            regs.t(i).config().modify(|_, w| match new_config {
                TimgFunctionClockConfig::XtalClk => w.use_xtal().xtal(),
                TimgFunctionClockConfig::ApbClk => w.use_xtal().apb(),
            });
        }
    }
}

// BLE_LP_XTAL_CLK

fn enable_ble_lp_xtal_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

// BLE_LP_CLK

fn enable_ble_lp_clk_impl(_clocks: &mut ClockTree, _en: bool) {
    // Nothing to do.
}

fn configure_ble_lp_clk_impl(
    _clocks: &mut ClockTree,
    _old_config: Option<BleLpClkConfig>,
    _new_config: BleLpClkConfig,
) {
    // The BTDM controller programs the source and divider.
}
