//! Light- and deep-sleep support for the ESP32-S31.
use core::ops::Not;

use crate::{
    peripherals::{HP_ALIVE_SYS, HP_SYS_CLKRST, IOMUX_MSPI_PIN, PMU},
    psram,
    rtc_cntl::{
        Rtc,
        rtc::{HpAnalog, HpSysCntlReg, HpSysPower, LpAnalog, LpSysPower},
        sleep::{
            SleepKind,
            pmu_common::{SleepTimeConfig, request_sleep, wait_for_efuse_idle},
        },
    },
    soc::{
        clocks::{self, ClockTree, CpuRootClkConfig, MpllClkConfig},
        disable_apm_filters,
        xtal32k,
    },
};

const HP_CALI_DBIAS: u8 = 26;
const LP_CALI_DBIAS: u8 = 26;

/// Configuration for controlling analog behavior during sleep.
#[derive(Clone, Copy)]
pub struct AnalogSleepConfig {
    /// High-power system analog configuration.
    pub hp_sys: HpAnalog,
    /// Low-power system analog configuration.
    pub lp_sys_sleep: LpAnalog,
}

impl AnalogSleepConfig {
    fn defaults_deep_sleep() -> Self {
        // PMU_SLEEP_ANALOG_DSLP_CONFIG_DEFAULT
        Self {
            hp_sys: {
                let mut cfg = HpAnalog::default();
                cfg.bias.set_pd_cur(true);
                cfg.bias.set_bias_sleep(true);
                cfg.regulator0.set_xpd(false);
                cfg.bias.set_dbg_atten(0);
                cfg
            },
            lp_sys_sleep: {
                let mut cfg = LpAnalog::default();
                cfg.regulator1.set_drv_b(0);
                cfg.bias.set_pd_cur(true);
                cfg.bias.set_bias_sleep(true);
                cfg.regulator0.set_slp_xpd(false);
                cfg.regulator0.set_slp_dbias(0);
                cfg.regulator0.set_xpd(true);
                cfg.bias.set_dbg_atten(12);
                cfg.regulator0.set_dbias(23);
                cfg
            },
        }
    }

    fn defaults_light_sleep(pd_flags: PowerDownFlags) -> Self {
        let mut this = Self {
            hp_sys: {
                let mut cfg = HpAnalog::default();
                cfg.regulator1.set_drv_b(0);
                cfg.bias.set_pd_cur(true);
                cfg.bias.set_bias_sleep(true);
                cfg.regulator0.set_xpd(true);
                cfg.bias.set_dbg_atten(0);
                cfg.regulator0.set_dbias(1);
                cfg
            },
            lp_sys_sleep: {
                let mut cfg = LpAnalog::default();
                cfg.regulator1.set_drv_b(0);
                cfg.bias.set_pd_cur(true);
                cfg.bias.set_bias_sleep(true);
                cfg.regulator0.set_slp_xpd(false);
                cfg.regulator0.set_slp_dbias(0);
                cfg.regulator0.set_xpd(true);
                cfg.bias.set_dbg_atten(0);
                cfg.regulator0.set_dbias(12);
                cfg
            },
        };

        // Without the reference current, PSRAM loses its data and its mode register settings in
        // light sleep.
        // See <https://github.com/espressif/esp-idf/blob/383dda6c182/components/esp_hw_support/port/esp32s31/pmu_sleep.c#L223-L229>.
        if !pd_flags.pd_xtal() || psram::in_use() {
            this.hp_sys.bias.set_pd_cur(false);
            this.lp_sys_sleep.bias.set_pd_cur(false);
        }

        if !pd_flags.pd_xtal() || !pd_flags.pd_rc_fast() {
            this.hp_sys.bias.set_dbg_atten(0);
            this.hp_sys.regulator0.set_dbias(HP_CALI_DBIAS);
            this.lp_sys_sleep.bias.set_dbg_atten(0);
            this.lp_sys_sleep.regulator0.set_dbias(LP_CALI_DBIAS);
        }

        this
    }

    fn apply(&self) {
        // pmu_sleep_analog_init
        PMU::regs().hp_sleep_bias().modify(|_, w| unsafe {
            w.hp_sleep_dbg_atten().bits(self.hp_sys.bias.dbg_atten());
            w.hp_sleep_pd_cur().bit(self.hp_sys.bias.pd_cur());
            w.sleep().bit(self.hp_sys.bias.bias_sleep())
        });
        PMU::regs().hp_sleep_hp_regulator0().modify(|_, w| unsafe {
            w.hp_sleep_hp_regulator_slp_mem_xpd()
                .bit(self.hp_sys.regulator0.slp_mem_xpd());
            w.hp_sleep_hp_regulator_slp_logic_xpd()
                .bit(self.hp_sys.regulator0.slp_logic_xpd());
            w.hp_sleep_hp_regulator_xpd()
                .bit(self.hp_sys.regulator0.xpd());
            w.hp_sleep_hp_regulator_slp_logic_dbias()
                .bits(self.hp_sys.regulator0.slp_logic_dbias());
            w.hp_sleep_hp_regulator_dbias()
                .bits(self.hp_sys.regulator0.dbias())
        });
        PMU::regs().hp_sleep_hp_regulator1().modify(|_, w| unsafe {
            w.hp_sleep_hp_regulator_drv_b()
                .bits(self.hp_sys.regulator1.drv_b())
        });

        PMU::regs().lp_sleep_bias().modify(|_, w| unsafe {
            w.lp_sleep_dbg_atten()
                .bits(self.lp_sys_sleep.bias.dbg_atten());
            w.lp_sleep_pd_cur().bit(self.lp_sys_sleep.bias.pd_cur());
            w.sleep().bit(self.lp_sys_sleep.bias.bias_sleep())
        });
        PMU::regs().lp_sleep_lp_regulator0().modify(|_, w| unsafe {
            w.lp_sleep_lp_regulator_slp_xpd()
                .bit(self.lp_sys_sleep.regulator0.slp_xpd());
            w.lp_sleep_lp_regulator_xpd()
                .bit(self.lp_sys_sleep.regulator0.xpd());
            w.lp_sleep_lp_regulator_slp_dbias()
                .bits(self.lp_sys_sleep.regulator0.slp_dbias());
            w.lp_sleep_lp_regulator_dbias()
                .bits(self.lp_sys_sleep.regulator0.dbias())
        });
        PMU::regs().lp_sleep_lp_regulator1().modify(|_, w| unsafe {
            w.lp_sleep_lp_regulator_drv_b()
                .bits(self.lp_sys_sleep.regulator1.drv_b())
        });
    }
}

/// Configuration for digital peripherals during sleep.
#[derive(Clone, Copy)]
pub struct DigitalSleepConfig {
    /// High-power system control register configuration.
    pub syscntl: HpSysCntlReg,
}

impl DigitalSleepConfig {
    fn defaults_deep_sleep(pd_flags: PowerDownFlags) -> Self {
        let mut syscntl = HpSysCntlReg::default();
        syscntl.set_dig_pad_slp_sel(false);
        syscntl.set_lp_pad_hold_all(true);
        syscntl.set_hp_pad_hold_all(true);
        syscntl.set_dig_pause_wdt(true);
        syscntl.set_c_channel(!pd_flags.pd_top());
        Self { syscntl }
    }

    fn defaults_light_sleep(pd_flags: PowerDownFlags, keep_usb_serial_jtag: bool) -> Self {
        let mut syscntl = HpSysCntlReg::default();
        // USB Serial/JTAG needs its pads in the active configuration.
        syscntl.set_dig_pad_slp_sel(!pd_flags.pd_top() && !keep_usb_serial_jtag);
        syscntl.set_lp_pad_hold_all(pd_flags.pd_top());
        syscntl.set_hp_pad_hold_all(pd_flags.pd_top());
        syscntl.set_dig_pause_wdt(true);
        syscntl.set_c_channel(!pd_flags.pd_top());
        Self { syscntl }
    }

    fn apply(&self) {
        PMU::regs().hp_sleep_hp_sys_cntl().modify(|_, w| {
            w.hp_sleep_c_channel().bit(self.syscntl.c_channel());
            w.hp_sleep_dig_pad_slp_sel()
                .bit(self.syscntl.dig_pad_slp_sel());
            w.hp_sleep_lp_pad_hold_all()
                .bit(self.syscntl.lp_pad_hold_all());
            w.hp_sleep_hp_pad_hold_all()
                .bit(self.syscntl.hp_pad_hold_all());
            w.hp_sleep_dig_pause_wdt().bit(self.syscntl.dig_pause_wdt());
            w.hp_sleep_dig_cpu_stall().bit(true)
        });
    }
}

/// Configuration of HP and LP power domains during sleep.
#[derive(Clone, Copy)]
pub struct PowerSleepConfig {
    /// Power configuration for the high-power system during sleep.
    pub hp_sys: HpSysPower,
    /// Power configuration for the low-power system when it is active.
    pub lp_sys_active: LpSysPower,
    /// Power configuration for the low-power system when it is in sleep mode.
    pub lp_sys_sleep: LpSysPower,
}

impl PowerSleepConfig {
    fn defaults(pd_flags: PowerDownFlags, keep_usb_serial_jtag: bool) -> Self {
        let mut this = Self {
            hp_sys: HpSysPower::default(),
            lp_sys_active: LpSysPower::default(),
            lp_sys_sleep: LpSysPower::default(),
        };
        this.apply_flags(pd_flags, keep_usb_serial_jtag);
        this
    }

    fn apply_flags(&mut self, pd_flags: PowerDownFlags, keep_usb_serial_jtag: bool) {
        // PMU_SLEEP_POWER_CONFIG_DEFAULT
        self.hp_sys
            .dig_power
            .set_vdd_spi_pd_en(pd_flags.pd_vddsdio());
        self.hp_sys
            .dig_power
            .set_hp_alive_pd_en(pd_flags.pd_mem() || pd_flags.pd_hp_aon());
        self.hp_sys
            .dig_power
            .set_modem_top_pd_en(pd_flags.pd_modem());
        // The CNNT domain may lose power only together with the TOP domain.
        self.hp_sys.dig_power.set_hp_cnnt_pd_en(pd_flags.pd_top());
        self.hp_sys.dig_power.set_hp_cpu_pd_en(pd_flags.pd_cpu());
        self.hp_sys.dig_power.set_modem_pwr_pd_en(pd_flags.pd_mem());
        self.hp_sys.dig_power.set_top_pd_en(pd_flags.pd_top());

        // USB Serial/JTAG needs BBPLL to keep answering the host.
        self.hp_sys.clk.set_i2c_iso_en(!keep_usb_serial_jtag);
        self.hp_sys.clk.set_i2c_retention(!keep_usb_serial_jtag);
        self.hp_sys.clk.set_xpd_bb_i2c(keep_usb_serial_jtag);
        self.hp_sys.clk.set_xpd_bbpll_i2c(keep_usb_serial_jtag);
        self.hp_sys.clk.set_xpd_bbpll(keep_usb_serial_jtag);

        self.hp_sys.xtal.set_xpd_xtal(pd_flags.pd_xtal().not());

        self.lp_sys_active
            .clk_power
            .set_xpd_xtal32k(pd_flags.pd_xtal32k().not());
        self.lp_sys_active
            .clk_power
            .set_xpd_rc32k(pd_flags.pd_rc32k().not());
        self.lp_sys_active.clk_power.set_xpd_fosc(true);

        self.lp_sys_sleep
            .dig_power
            .set_peri_pd_en(pd_flags.pd_lp_periph());

        self.lp_sys_sleep
            .clk_power
            .set_xpd_xtal32k(pd_flags.pd_xtal32k().not());
        self.lp_sys_sleep
            .clk_power
            .set_xpd_rc32k(pd_flags.pd_rc32k().not());
        self.lp_sys_sleep
            .clk_power
            .set_xpd_fosc(pd_flags.pd_rc_fast().not());

        self.lp_sys_sleep
            .xtal
            .set_xpd_xtal(pd_flags.pd_xtal().not());
    }

    fn apply(&self, dslp: bool) {
        // pmu_sleep_power_init
        PMU::regs()
            .hp_sleep_dig_power()
            .modify(|_, w| unsafe { w.bits(self.hp_sys.dig_power.0) });
        PMU::regs()
            .hp_sleep_hp_ck_power()
            .modify(|_, w| unsafe { w.bits(self.hp_sys.clk.0) });
        PMU::regs()
            .hp_sleep_xtal()
            .modify(|_, w| w.hp_sleep_xpd_xtal().bit(self.hp_sys.xtal.xpd_xtal()));
        // Light sleep can enter the modem state, which must power the CPU domain as the sleep does.
        PMU::regs().hp_modem_dig_power().modify(|_, w| {
            w.hp_modem_pd_hp_cpu_pd_en()
                .bit(self.hp_sys.dig_power.hp_cpu_pd_en())
        });

        set_memory_power_on_mask(!dslp);

        PMU::regs()
            .hp_sleep_lp_dig_power()
            .modify(|_, w| unsafe { w.bits(self.lp_sys_active.dig_power.0) });
        PMU::regs()
            .hp_sleep_lp_ck_power()
            .modify(|_, w| unsafe { w.bits(self.lp_sys_active.clk_power.0) });

        PMU::regs()
            .lp_sleep_lp_dig_power()
            .modify(|_, w| unsafe { w.bits(self.lp_sys_sleep.dig_power.0) });
        PMU::regs()
            .lp_sleep_lp_ck_power()
            .modify(|_, w| unsafe { w.bits(self.lp_sys_sleep.clk_power.0) });
        PMU::regs()
            .lp_sleep_xtal()
            .modify(|_, w| w.lp_sleep_xpd_xtal().bit(self.lp_sys_sleep.xtal.xpd_xtal()));
    }
}

fn set_memory_power_on_mask(keep_on: bool) {
    // pmu_ll_hp_set_memory_power_on_mask: 0 in deep sleep, 0xf in light sleep.
    let mask = if keep_on { 0x1f } else { 0 };
    PMU::regs().power_pd_mem_mask().modify(|_, w| unsafe {
        w.pd_hp_mem0_mask().bits(mask);
        w.pd_hp_mem1_mask().bits(mask);
        w.pd_hp_mem2_mask().bits(mask)
    });
    PMU::regs().power_pd_mem_cntl().modify(|r, w| unsafe {
        let mut pu = r.force_hp_mem_pu().bits();
        if keep_on {
            pu |= 1 << 3;
        } else {
            pu &= !(1 << 3);
        }
        w.force_hp_mem_pu().bits(pu)
    });
}

/// High-power system sleep timing parameters.
#[derive(Clone, Copy, Default)]
pub struct HpParam {
    analog_wait_target_cycle: u16,
    digital_power_supply_wait_cycle: u16,
    digital_power_up_wait_cycle: u16,
    pll_stable_wait_cycle: u16,
    modem_wakeup_wait_cycle: u32,
    isolate_wait_cycle: u8,
    reset_wait_cycle: u8,
    min_slp_slow_clk_cycle: u8,
}

/// Low-power system sleep timing parameters.
#[derive(Clone, Copy, Default)]
pub struct LpParam {
    digital_power_supply_wait_cycle: u16,
    min_slp_slow_clk_cycle: u8,
    analog_wait_target_cycle: u8,
    digital_power_up_wait_cycle: u8,
    isolate_wait_cycle: u8,
    reset_wait_cycle: u8,
}

/// Shared HP/LP sleep timing parameters.
#[derive(Clone, Copy, Default)]
pub struct HpLpParam {
    xtal_stable_wait_cycle: u16,
}

/// Sleep timing parameter configuration.
#[derive(Clone, Copy)]
pub struct ParamSleepConfig {
    hp_sys: HpParam,
    lp_sys: LpParam,
    hp_lp: HpLpParam,
}

impl ParamSleepConfig {
    fn apply(&self) {
        // pmu_sleep_param_init
        PMU::regs().slp_wakeup_cntl3().modify(|_, w| unsafe {
            w.hp_min_slp_val().bits(self.hp_sys.min_slp_slow_clk_cycle);
            w.lp_min_slp_val().bits(self.lp_sys.min_slp_slow_clk_cycle)
        });

        PMU::regs().slp_wakeup_cntl7().modify(|_, w| unsafe {
            w.ana_wait_target()
                .bits(self.hp_sys.analog_wait_target_cycle)
        });

        PMU::regs().power_wait_timer0().modify(|_, w| unsafe {
            w.dg_hp_pd_wait_timer()
                .bits(self.hp_sys.digital_power_supply_wait_cycle);
            w.dg_hp_powerup_timer()
                .bits(self.hp_sys.digital_power_up_wait_cycle)
        });

        PMU::regs().power_wait_timer1().modify(|_, w| unsafe {
            w.dg_lp_pd_wait_timer()
                .bits(self.lp_sys.digital_power_supply_wait_cycle);
            w.dg_lp_powerup_timer()
                .bits(self.lp_sys.digital_power_up_wait_cycle)
        });

        PMU::regs().power_wait_timer2().modify(|_, w| unsafe {
            w.dg_hp_iso_wait_timer()
                .bits(self.hp_sys.isolate_wait_cycle);
            w.dg_hp_rst_wait_timer().bits(self.hp_sys.reset_wait_cycle);
            w.dg_lp_iso_wait_timer()
                .bits(self.lp_sys.isolate_wait_cycle);
            w.dg_lp_rst_wait_timer().bits(self.lp_sys.reset_wait_cycle)
        });

        PMU::regs().slp_wakeup_cntl5().modify(|_, w| unsafe {
            w.lp_ana_wait_target()
                .bits(self.lp_sys.analog_wait_target_cycle);
            w.modem_wait_target()
                .bits(self.hp_sys.modem_wakeup_wait_cycle)
        });

        PMU::regs().power_ck_wait_cntl().modify(|_, w| unsafe {
            w.pmu_wait_xtl_stable()
                .bits(self.hp_lp.xtal_stable_wait_cycle);
            w.pmu_wait_pll_stable()
                .bits(self.hp_sys.pll_stable_wait_cycle)
        });
    }

    fn defaults(config: SleepTimeConfig, pd_flags: PowerDownFlags, xpd_xtal: bool) -> Self {
        let hw_wait_time_us = config.pmu_sleep_calculate_hw_wait_time(pd_flags);
        let modem_wakeup_wait_time_us = (config.sleep_time_adjustment
            + MachineConstants::MODEM_STATE_SKIP_TIME_US
            + MachineConstants::HP_REGDMA_RF_ON_WORK_TIME_US)
            .saturating_sub(hw_wait_time_us);

        let hp_sys = HpParam {
            min_slp_slow_clk_cycle: config.us_to_slowclk(MachineConstants::HP_MIN_SLP_TIME_US)
                as u8,
            analog_wait_target_cycle: config.us_to_fastclk(MachineConstants::HP_ANALOG_WAIT_TIME_US)
                as u16,
            digital_power_supply_wait_cycle: config
                .us_to_fastclk(MachineConstants::HP_POWER_SUPPLY_WAIT_TIME_US)
                as u16,
            digital_power_up_wait_cycle: config
                .us_to_fastclk(MachineConstants::HP_POWER_UP_WAIT_TIME_US)
                as u16,
            pll_stable_wait_cycle: config
                .us_to_fastclk(MachineConstants::HP_PLL_WAIT_STABLE_TIME_US)
                as u16,
            modem_wakeup_wait_cycle: config.us_to_fastclk(modem_wakeup_wait_time_us),
            isolate_wait_cycle: config.us_to_fastclk(MachineConstants::HP_ISOLATE_WAIT_TIME_US)
                as u8,
            reset_wait_cycle: config.us_to_fastclk(MachineConstants::HP_RESET_WAIT_TIME_US) as u8,
        };

        let lp_sys = LpParam {
            min_slp_slow_clk_cycle: config.us_to_slowclk(MachineConstants::LP_MIN_SLP_TIME_US)
                as u8,
            analog_wait_target_cycle: config.us_to_slowclk(MachineConstants::LP_ANALOG_WAIT_TIME_US)
                as u8,
            digital_power_supply_wait_cycle: config
                .us_to_fastclk(MachineConstants::LP_POWER_SUPPLY_WAIT_TIME_US)
                as u16,
            digital_power_up_wait_cycle: config
                .us_to_fastclk(MachineConstants::LP_POWER_UP_WAIT_TIME_US)
                as u8,
            isolate_wait_cycle: config.us_to_fastclk(MachineConstants::LP_ISOLATE_WAIT_TIME_US)
                as u8,
            reset_wait_cycle: config.us_to_fastclk(MachineConstants::LP_RESET_WAIT_TIME_US) as u8,
        };

        let xtal_stable_wait_cycle = if xpd_xtal {
            config.us_to_slowclk(MachineConstants::LP_XTAL_WAIT_STABLE_TIME_US) as u16
        } else {
            config.us_to_fastclk(MachineConstants::HP_XTAL_WAIT_STABLE_TIME_US) as u16
        };

        Self {
            hp_sys,
            lp_sys,
            hp_lp: HpLpParam {
                xtal_stable_wait_cycle,
            },
        }
    }
}

impl SleepTimeConfig {
    pub(crate) const CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ: u32 = 160;
    pub(crate) const LIGHT_SLEEP_TIME_OVERHEAD_US: u32 = 780;

    pub(crate) fn pmu_sleep_calculate_hw_wait_time(&self, pd_flags: PowerDownFlags) -> u32 {
        let lp_wakeup_wait_time_us = self.slowclk_to_us(MachineConstants::LP_WAKEUP_WAIT_CYCLE);
        let lp_clk_switch_time_us = self.slowclk_to_us(MachineConstants::LP_CLK_SWITCH_CYCLE);
        let lp_clk_power_on_wait_time_us =
            self.slowclk_to_us(MachineConstants::LP_CLK_POWER_ON_WAIT_CYCLE);
        let lp_control_wait_time_us =
            MachineConstants::LP_ISOLATE_WAIT_TIME_US + MachineConstants::LP_RESET_WAIT_TIME_US;

        let lp_hw_wait_time_us = MachineConstants::LP_MIN_SLP_TIME_US
            + MachineConstants::LP_ANALOG_WAIT_TIME_US
            + lp_clk_power_on_wait_time_us
            + lp_wakeup_wait_time_us
            + lp_clk_switch_time_us
            + MachineConstants::LP_POWER_SUPPLY_WAIT_TIME_US
            + MachineConstants::LP_POWER_UP_WAIT_TIME_US
            + lp_control_wait_time_us;

        let hp_digital_power_up_wait_time_us = MachineConstants::HP_POWER_SUPPLY_WAIT_TIME_US
            + MachineConstants::HP_POWER_UP_WAIT_TIME_US;
        let hp_control_wait_time_us =
            MachineConstants::HP_ISOLATE_WAIT_TIME_US + MachineConstants::HP_RESET_WAIT_TIME_US;
        // The sleep backs up no register with REGDMA, so the wake needs no restore time.
        let hp_regdma_wait_time_us = 0;
        let hp_clock_wait_time_us = if pd_flags.pd_xtal() {
            MachineConstants::HP_XTAL_WAIT_STABLE_TIME_US
                + MachineConstants::HP_PLL_WAIT_STABLE_TIME_US
        } else {
            MachineConstants::HP_PLL_WAIT_STABLE_TIME_US
        };

        let hp_hw_wait_time_us = MachineConstants::HP_ANALOG_WAIT_TIME_US
            + hp_digital_power_up_wait_time_us
            + hp_regdma_wait_time_us
            + hp_clock_wait_time_us
            + hp_control_wait_time_us;

        lp_hw_wait_time_us + hp_hw_wait_time_us
    }
}

/// Configuration for the RTC sleep behavior.
#[derive(Clone, Copy)]
pub struct RtcSleepConfig {
    /// Deep sleep flag.
    pub deep: bool,
    /// Power-down flags.
    pub pd_flags: PowerDownFlags,
    /// Keeps USB Serial/JTAG connected to a USB host across a light sleep.
    ///
    /// While a host is connected, the light sleep keeps USB Serial/JTAG running, which increases
    /// the light-sleep current. If `false`, the light sleep disconnects USB Serial/JTAG from the
    /// host, and reconnects it on wake. The default is `true`.
    pub keep_usb_serial_jtag_connected: bool,
}

impl Default for RtcSleepConfig {
    fn default() -> Self {
        Self {
            deep: false,
            pd_flags: PowerDownFlags(0),
            keep_usb_serial_jtag_connected: true,
        }
    }
}

bitfield::bitfield! {
    #[derive(Clone, Copy)]
    /// Power domains to be powered down during sleep.
    pub struct PowerDownFlags(u32);

    /// Controls the power-down status of the top power domain.
    pub u32, pd_top      , set_pd_top      : 0;
    /// Controls the power-down status of the VDD_SDIO power domain.
    pub u32, pd_vddsdio  , set_pd_vddsdio  : 1;
    /// Controls the power-down status of the modem / connectivity power domain.
    pub u32, pd_modem    , set_pd_modem    : 2;
    /// Controls the power-down status of the high-performance peripheral power domain.
    pub u32, pd_hp_periph, set_pd_hp_periph: 3;
    /// Controls the power-down status of the CPU power domain.
    ///
    /// Crate-private, because a light sleep needs CPU retention to power this domain down. A
    /// power-down without retention loses the CPU state.
    pub(crate) u32, pd_cpu, set_pd_cpu: 4;
    /// Controls the power-down status of the high-performance always-on domain.
    pub u32, pd_hp_aon   , set_pd_hp_aon   : 5;
    /// Controls the power-down status of memory group 0.
    pub u32, pd_mem_g0   , set_pd_mem_g0   : 6;
    /// Controls the power-down status of memory group 1.
    pub u32, pd_mem_g1   , set_pd_mem_g1   : 7;
    /// Controls the power-down status of memory group 2.
    pub u32, pd_mem_g2   , set_pd_mem_g2   : 8;
    /// Controls the power-down status of memory group 3.
    pub u32, pd_mem_g3   , set_pd_mem_g3   : 9;
    /// Controls the power-down status of the crystal oscillator.
    pub u32, pd_xtal     , set_pd_xtal     : 10;
    /// Controls the power-down status of the fast RC oscillator.
    pub u32, pd_rc_fast  , set_pd_rc_fast  : 11;
    /// Controls the power-down status of the 32 kHz crystal oscillator.
    pub u32, pd_xtal32k  , set_pd_xtal32k  : 12;
    /// Controls the power-down status of the 32 kHz RC oscillator.
    pub u32, pd_rc32k    , set_pd_rc32k    : 13;
    /// Controls the power-down status of the low-power peripheral domain.
    pub u32, pd_lp_periph, set_pd_lp_periph: 14;
}

impl PowerDownFlags {
    /// Returns whether all memory groups are powered down.
    pub fn pd_mem(self) -> bool {
        self.pd_mem_g0() && self.pd_mem_g1() && self.pd_mem_g2() && self.pd_mem_g3()
    }

    /// Sets the power-down status for all memory groups at once.
    pub fn set_pd_mem(&mut self, value: bool) {
        self.set_pd_mem_g0(value);
        self.set_pd_mem_g1(value);
        self.set_pd_mem_g2(value);
        self.set_pd_mem_g3(value);
    }
}

// Constants from `PMU_SLEEP_MC_DEFAULT()` in esp-idf pmu_param.h.
struct MachineConstants;
impl MachineConstants {
    const LP_MIN_SLP_TIME_US: u32 = 450;
    const LP_WAKEUP_WAIT_CYCLE: u32 = 4;
    const LP_ANALOG_WAIT_TIME_US: u32 = 154;
    const LP_XTAL_WAIT_STABLE_TIME_US: u32 = 250;
    const LP_CLK_SWITCH_CYCLE: u32 = 1;
    const LP_CLK_POWER_ON_WAIT_CYCLE: u32 = 1;
    const LP_ISOLATE_WAIT_TIME_US: u32 = 1;
    const LP_RESET_WAIT_TIME_US: u32 = 1;
    const LP_POWER_SUPPLY_WAIT_TIME_US: u32 = 2;
    const LP_POWER_UP_WAIT_TIME_US: u32 = 2;

    const HP_MIN_SLP_TIME_US: u32 = 450;
    const HP_ANALOG_WAIT_TIME_US: u32 = 154;
    const HP_ISOLATE_WAIT_TIME_US: u32 = 1;
    const HP_RESET_WAIT_TIME_US: u32 = 1;
    const HP_POWER_SUPPLY_WAIT_TIME_US: u32 = 2;
    const HP_POWER_UP_WAIT_TIME_US: u32 = 2;
    const HP_REGDMA_M2A_WORK_TIME_US: u32 = 278;
    const HP_REGDMA_RF_ON_WORK_TIME_US: u32 = 70;
    const HP_SYSTEM_DFS_UP_WORK_TIME_US: u32 = 124;
    const HP_XTAL_WAIT_STABLE_TIME_US: u32 = 250;
    const HP_PLL_WAIT_STABLE_TIME_US: u32 = 50;

    const MODEM_STATE_SKIP_TIME_US: u32 = Self::HP_REGDMA_M2A_WORK_TIME_US
        + Self::HP_SYSTEM_DFS_UP_WORK_TIME_US
        + Self::LP_MIN_SLP_TIME_US;
}

impl RtcSleepConfig {
    /// Returns whether the device is in deep sleep mode.
    pub fn deep_slp(&self) -> bool {
        self.deep
    }

    /// Configures the device for deep sleep mode.
    pub fn deep() -> Self {
        Self {
            deep: true,
            ..Self::default()
        }
    }

    pub(crate) fn is_deep_sleep(&self) -> bool {
        self.deep
    }

    pub(crate) fn base_settings(_rtc: &Rtc<'_>) {}

    /// Selects the kind of the sleep, and what the sleep powers down.
    ///
    /// Sleep entry calls this before the hooks of the wakeup sources, so that a source can keep
    /// powered what it needs.
    pub(crate) fn set_sleep_kind(&mut self, kind: SleepKind) {
        self.deep = kind == SleepKind::Deep;

        let lp_slow_uses_xtal32k = cfg_select! {
            use_xtal32k => ClockTree::with(|clocks| {
                matches!(
                    clocks::lp_slow_clk_config(clocks),
                    Some(clocks::LpSlowClkConfig::Xtal32k)
                )
            }),
            _ => false,
        };

        if self.deep {
            self.pd_flags.set_pd_top(true);
            self.pd_flags.set_pd_vddsdio(true);
            self.pd_flags.set_pd_modem(true);
            self.pd_flags.set_pd_hp_periph(true);
            self.pd_flags.set_pd_cpu(true);
            self.pd_flags.set_pd_mem(true);
            self.pd_flags.set_pd_xtal(true);
            self.pd_flags.set_pd_hp_aon(true);
            self.pd_flags.set_pd_lp_periph(true);
            self.pd_flags.set_pd_xtal32k(!lp_slow_uses_xtal32k);
            self.pd_flags.set_pd_rc32k(true);
            self.pd_flags.set_pd_rc_fast(true);
        } else {
            // USB Serial/JTAG needs XTAL and BBPLL to keep answering the host.
            self.pd_flags
                .set_pd_xtal(!self.keep_usb_serial_jtag_connected);
            self.pd_flags.set_pd_rc_fast(true);
            self.pd_flags
                .set_pd_modem(crate::rtc_cntl::regdma::modem_power_down());
            self.pd_flags
                .set_pd_xtal32k(!lp_slow_uses_xtal32k && !xtal32k::use_xtal32k());
        }
    }

    /// Configures the wakeup and reject sources of the sleep.
    ///
    /// [`Self::enter_sleep`] requests the sleep after this call. The caller calls
    /// [`SavedState::restore`] on the return value after [`Self::finish_sleep`].
    #[crate::ram]
    pub(crate) fn start_sleep(&self, wakeup_mask: u32, reject_mask: u32) -> SavedState {
        // PSRAM must slow down before the CPU moves to XTAL_CLK. [`SavedState::restore`] restores
        // the PSRAM speed after the CPU moves back.
        // See <https://github.com/espressif/esp-idf/blob/383dda6c182/components/esp_hw_support/sleep_modes.c#L1036-L1043>
        // and <https://github.com/espressif/esp-idf/blob/383dda6c182/components/esp_hw_support/sleep_modes.c#L1195>.
        // esp-hal does not tune PSRAM or flash. The tuning registers keep the reset value at
        // both speeds, so the low speed needs no tuning change.
        let psram_slowed = !self.deep;
        if psram_slowed {
            crate::psram::low_speed::enter();
        }

        let (cpu_root_clk, mpll) = ClockTree::with(|clocks| {
            let old = clocks.cpu_root_clk();
            if self.keep_usb_serial_jtag_connected {
                clocks::request_bbpll_clk(clocks);
            }
            clocks.bus_clock_update(|group| {
                clocks::configure_cpu_root_clk(group, CpuRootClkConfig::Xtal)
            });
            // The sleep steps run with the caches suspended and cannot read the clock tree. The
            // clock tree does not change while the chip sleeps.
            (old, clocks::requested_mpll(clocks))
        });

        let power = PowerSleepConfig::defaults(self.pd_flags, self.keep_usb_serial_jtag_connected);
        power.apply(self.deep);

        let config = if self.deep {
            SleepTimeConfig::deep_sleep()
        } else {
            SleepTimeConfig::light_sleep(self.pd_flags)
        };

        let mut param =
            ParamSleepConfig::defaults(config, self.pd_flags, power.hp_sys.xtal.xpd_xtal());

        if self.deep {
            const PMU_LP_ANALOG_WAIT_TARGET_TIME_DSLP_US: u32 = 500;
            param.lp_sys.analog_wait_target_cycle =
                config.us_to_slowclk(PMU_LP_ANALOG_WAIT_TARGET_TIME_DSLP_US) as u8;

            DigitalSleepConfig::defaults_deep_sleep(self.pd_flags).apply();
            AnalogSleepConfig::defaults_deep_sleep().apply();
        } else {
            AnalogSleepConfig::defaults_light_sleep(self.pd_flags).apply();
            DigitalSleepConfig::defaults_light_sleep(
                self.pd_flags,
                self.keep_usb_serial_jtag_connected,
            )
            .apply();
        }

        // JTAG needs the debug and HP core clocks. The parked core runs on its clock and then needs
        // the bus and memory clocks as well, so keep every gate open. That costs current, so only
        // an attached debugger keeps them.
        let icg = if self.keep_usb_serial_jtag_connected && crate::debugger::debugger_connected() {
            u32::MAX
        } else {
            0
        };
        let pmu = PMU::regs();
        pmu.hp_sleep_icg_hp_func().write(|w| unsafe { w.bits(icg) });
        pmu.hp_sleep_icg_hp_func1()
            .write(|w| unsafe { w.bits(icg) });
        pmu.hp_sleep_icg_hp_apb().write(|w| unsafe { w.bits(icg) });
        pmu.hp_sleep_icg_hp_apb1().write(|w| unsafe { w.bits(icg) });
        pmu.hp_sleep_sysclk()
            .modify(|_, w| w.hp_sleep_icg_sys_clock_en().bit(icg != 0));

        param.apply();

        // lp_aon_hal_inform_wakeup_type
        super::pmu_common::set_sleep_mode(self.deep);

        PMU::regs()
            .slp_wakeup_cntl2()
            .write(|w| unsafe { w.bits(wakeup_mask) });

        PMU::regs()
            .slp_wakeup_cntl1()
            .write(|w| unsafe { w.sleep_reject_ena().bits(reject_mask) });

        PMU::regs()
            .slp_wakeup_cntl4()
            .write(|w| w.slp_reject_cause_clr().bit(true));

        PMU::regs().int_clr().write(|w| {
            w.sw().clear_bit_by_one();
            w.soc_sleep_reject().clear_bit_by_one();
            w.soc_wakeup().clear_bit_by_one()
        });

        PMU::regs()
            .slp_wakeup_cntl0()
            .write(|w| w.slp_reject_en().bit(reject_mask != 0));

        SavedState {
            cpu_root_clk,
            keep_usb_serial_jtag: self.keep_usb_serial_jtag_connected,
            psram_slowed,
            mpll,
            deep: self.deep,
        }
    }

    /// Requests the sleep.
    ///
    /// The caller waits for the result of the request.
    #[inline(always)]
    pub(crate) fn enter_sleep(&self, saved: &SavedState) -> bool {
        if self.deep {
            request_sleep()
        } else {
            pmu_sleep_start(saved)
        }
    }

    /// Cleans up after sleep.
    #[inline(always)]
    pub(crate) fn finish_sleep(&self) {
        super::pmu_common::wait_for_efuse_idle();
    }
}

/// The state that [`RtcSleepConfig::start_sleep`] changes for the length of the sleep.
#[must_use]
pub(crate) struct SavedState {
    cpu_root_clk: Option<CpuRootClkConfig>,
    keep_usb_serial_jtag: bool,
    psram_slowed: bool,
    /// The MPLL rate that the clock tree holds during the sleep, or `None` if no clock uses the
    /// MPLL.
    mpll: Option<MpllClkConfig>,
    deep: bool,
}

impl SavedState {
    /// Restores the state. Runs after a wakeup and after a rejected sleep.
    pub(crate) fn restore(self) {
        ClockTree::with(|clocks| {
            // Light sleep powers XTAL_CLK down, so the CPLL loses its calibration. The CPLL must
            // be calibrated again before the CPU or the flash controller runs from it.
            clocks::recalibrate_cpll(clocks);
            if let Some(cpu_root_clk) = self.cpu_root_clk {
                clocks
                    .bus_clock_update(|group| clocks::configure_cpu_root_clk(group, cpu_root_clk));
            }
            if !self.deep {
                update_modem_after_wake(clocks);
            }
            if self.keep_usb_serial_jtag {
                clocks::release_bbpll_clk(clocks);
            }
        });
        if self.psram_slowed {
            crate::psram::low_speed::exit();
        }
    }
}

/// Holds the PSRAM pins at their levels, or releases the pins.
///
/// See <https://github.com/espressif/esp-idf/blob/383dda6c182/components/esp_hal_mspi/esp32s31/include/hal/mspi_ll.h#L686-L720>.
#[inline(always)]
fn hold_psram_pins(hold: bool) {
    let pins = IOMUX_MSPI_PIN::regs();
    pins.psram_d_pin0().modify(|_, w| w.hold().bit(hold));
    pins.psram_q_pin0().modify(|_, w| w.hold().bit(hold));
    pins.psram_wp_pin0().modify(|_, w| w.hold().bit(hold));
    pins.psram_hold_pin0().modify(|_, w| w.hold().bit(hold));
    pins.psram_dq4_pin0().modify(|_, w| w.hold().bit(hold));
    pins.psram_dq5_pin0().modify(|_, w| w.hold().bit(hold));
    pins.psram_dq6_pin0().modify(|_, w| w.hold().bit(hold));
    pins.psram_dq7_pin0().modify(|_, w| w.hold().bit(hold));
    pins.psram_dqs_0_pin0().modify(|_, w| w.hold().bit(hold));
    pins.psram_ck_pin0().modify(|_, w| w.hold().bit(hold));
    pins.psram_cs_pin0().modify(|_, w| w.hold().bit(hold));
}

/// Moves both PSRAM controllers to XTAL_CLK or back to the MPLL, and gates or ungates the
/// controller clocks. MSPI2 and MSPI3 share these fields.
///
/// See <https://github.com/espressif/esp-idf/blob/383dda6c182/components/esp_hal_mspi/esp32s31/include/hal/psram_ctrlr_ll.h#L414-L431>,
/// <https://github.com/espressif/esp-idf/blob/383dda6c182/components/esp_hal_mspi/esp32s31/include/hal/psram_ctrlr_ll.h#L468-L471>
/// and <https://github.com/espressif/esp-idf/blob/383dda6c182/components/esp_hal_mspi/esp32s31/include/hal/psram_ctrlr_ll.h#L372-L377>.
#[inline(always)]
fn set_psram_clock_for_sleep(asleep: bool) {
    HP_SYS_CLKRST::regs().psram_ctrl0().modify(|_, w| unsafe {
        w.clk_src_sel().bits(if asleep { 0 } else { 1 });
        w.core_clk_en().bit(!asleep);
        w.sys_clk_en().bit(!asleep);
        w.pll_clk_en().bit(!asleep)
    });
}

/// Sets the modem's PLL clock gate.
///
/// See <https://github.com/espressif/esp-idf/blob/383dda6c182/components/esp_hal_clock/esp32s31/include/hal/clk_gate_ll.h#L367-L376>.
fn set_modem_pll_clock_gate(enable: bool) {
    let modem_conf = HP_SYS_CLKRST::regs().modem_conf();
    let (first, second) = if enable { (0x15, 0x1d) } else { (0x2d, 0x25) };
    modem_conf.write(|w| unsafe { w.bits(first) });
    modem_conf.write(|w| unsafe { w.bits(second) });
}

/// Powers the BBPLL down.
///
/// See <https://github.com/espressif/esp-idf/blob/383dda6c182/components/esp_hal_clock/esp32s31/include/hal/clk_tree_ll.h#L169-L175>.
fn disable_bbpll() {
    let pmu = PMU::regs();
    pmu.imm_hp_ck_power_1()
        .modify(|_, w| w.tie_low_global_bbpll_icg().set_bit());
    pmu.imm_hp_ck_power_1().modify(|_, w| {
        w.tie_low_xpd_bbpll().set_bit();
        w.tie_low_xpd_bbpll_i2c().set_bit()
    });
    HP_ALIVE_SYS::regs()
        .hp_clk_ctrl()
        .modify(|_, w| w.hp_spll_480m_clk_en().clear_bit());
    pmu.hp_active_hp_ck_power().modify(|_, w| {
        w.hp_active_xpd_bbpll_i2c().clear_bit();
        w.hp_active_xpd_bbpll().clear_bit()
    });
}

/// Prepares PSRAM and the MPLL for light sleep, requests the sleep, and calls
/// [`pmu_sleep_finish`] after the wake.
///
/// Returns `true` if the hardware rejects the request. A wake from a CPU power-down does not
/// return here. The retention code calls [`pmu_sleep_finish`] instead.
///
/// See <https://github.com/espressif/esp-idf/blob/383dda6c182/components/esp_hw_support/port/esp32s31/pmu_sleep.c#L355-L398>.
#[crate::ram(unstable(checked))]
pub(crate) fn pmu_sleep_start(saved: &SavedState) -> bool {
    let psram = psram::in_use();
    if psram {
        psram::implem::wait_for_idle();
        hold_psram_pins(true);
    }

    if saved.mpll.is_some() {
        // No REGDMA backup restores the PSRAM controller clocks, so the sleep must gate the clocks.
        if psram {
            set_psram_clock_for_sleep(true);
        }
        clocks::set_mpll_power(false);
    }

    let rejected = request_sleep();
    pmu_sleep_finish(saved);
    rejected
}

/// Undoes [`pmu_sleep_start`] after the sleep.
///
/// This function must run before the caches resume, so that PSRAM is back on the MPLL before the
/// cache accesses PSRAM.
///
/// See <https://github.com/espressif/esp-idf/blob/383dda6c182/components/esp_hw_support/port/esp32s31/pmu_sleep.c#L409-L465>.
#[crate::ram(unstable(checked))]
pub(crate) fn pmu_sleep_finish(saved: &SavedState) {
    wait_for_efuse_idle();

    let psram = psram::in_use();
    if let Some(mpll) = saved.mpll {
        // The MPLL must have power before the rate is set.
        clocks::set_mpll_power(true);
        clocks::set_mpll_frequency_unlocked(mpll);
        if psram {
            set_psram_clock_for_sleep(false);
        }
    }
    if psram {
        hold_psram_pins(false);
    }

    disable_apm_filters();
}

/// Starts the modem register update after a light-sleep wake, and powers the BBPLL down if no
/// clock uses it.
///
/// See <https://github.com/espressif/esp-idf/blob/383dda6c182/components/esp_hw_support/port/esp32s31/pmu_sleep.c#L436-L455>.
fn update_modem_after_wake(clocks: &ClockTree) {
    // After a wake that does not retain the modem clock, the modem updates the block-ack bitmap
    // and the start sequence registers only when the PLL clock reaches the modem. A pulse on the
    // modem PLL clock gate starts the update.
    let clkrst = HP_SYS_CLKRST::regs();
    if clkrst.modem_conf().read().modem_pll_clk_en().bit_is_clear() {
        let ref_160m = clkrst.ref_160m_ctrl0();
        let ref_160m_on = ref_160m.read().clk_en().bit_is_set();
        if !ref_160m_on {
            ref_160m.modify(|_, w| w.clk_en().set_bit());
        }
        set_modem_pll_clock_gate(true);
        set_modem_pll_clock_gate(false);
        if !ref_160m_on {
            ref_160m.modify(|_, w| w.clk_en().clear_bit());
        }
        if !clocks::bbpll_requested(clocks) {
            disable_bbpll();
        }
    }
}
