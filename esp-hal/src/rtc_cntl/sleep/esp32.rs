use super::SleepKind;
use crate::{
    peripherals::{BB, DPORT, I2S0, LPWR, NRX},
    rtc_cntl::{Rtc, WakeupSource},
};

// Approximate mapping of voltages to RTC_CNTL_DBIAS_WAK, RTC_CNTL_DBIAS_SLP,
// RTC_CNTL_DIG_DBIAS_WAK, RTC_CNTL_DIG_DBIAS_SLP values.
// Valid if RTC_CNTL_DBG_ATTEN is 0.
/// RTC digital bias setting corresponding to 0.90V.
pub const RTC_CNTL_DBIAS_0V90: u8 = 0;
/// RTC digital bias setting corresponding to 0.95V.
pub const RTC_CNTL_DBIAS_0V95: u8 = 1;
/// RTC digital bias setting corresponding to 1.00V.
pub const RTC_CNTL_DBIAS_1V00: u8 = 2;
/// RTC digital bias setting corresponding to 1.05V.
pub const RTC_CNTL_DBIAS_1V05: u8 = 3;
/// RTC digital bias setting corresponding to 1.10V.
pub const RTC_CNTL_DBIAS_1V10: u8 = 4;
/// RTC digital bias setting corresponding to 1.15V.
pub const RTC_CNTL_DBIAS_1V15: u8 = 5;
/// RTC digital bias setting corresponding to 1.20V.
pub const RTC_CNTL_DBIAS_1V20: u8 = 6;
/// RTC digital bias setting corresponding to 1.25V.
pub const RTC_CNTL_DBIAS_1V25: u8 = 7;

// Various delays to be programmed into power control state machines
/// Time (in microseconds) for waiting the XTL buffer to stabilize during sleep.
pub const RTC_CNTL_XTL_BUF_WAIT_SLP_US: u32 = 1000;
/// Cycles to wait for PLL buffer stabilization.
pub const RTC_CNTL_PLL_BUF_WAIT_SLP_CYCLES: u8 = 1;
/// Cycles to wait for the 8 MHz clock to stabilize.
pub const RTC_CNTL_CK8M_WAIT_SLP_CYCLES: u8 = 4;
/// Delay in cycles for wakeup signal to be applied.
pub const RTC_CNTL_WAKEUP_DELAY_CYCLES: u8 = 7;
/// Time that the code runs on a light sleep wakeup before the clocks are stable, in microseconds.
pub(super) const LIGHT_SLEEP_TIME_OVERHEAD_US: u32 = 60;
/// Power-up cycles for other blocks.
pub const RTC_CNTL_OTHER_BLOCKS_POWERUP_CYCLES: u8 = 1;
/// Waits cycles for other blocks.
pub const RTC_CNTL_OTHER_BLOCKS_WAIT_CYCLES: u16 = 1;
/// Minimum sleep value (in cycles).
pub const RTC_CNTL_MIN_SLP_VAL_MIN: u8 = 128;
/// Default debug attenuation value.
pub const RTC_CNTL_DBG_ATTEN_DEFAULT: u8 = 3;

/// Power-up cycles for RTC memory.
pub const RTC_MEM_POWERUP_CYCLES: u8 = RTC_CNTL_OTHER_BLOCKS_POWERUP_CYCLES;
/// Waits cycles for RTC memory.
pub const RTC_MEM_WAIT_CYCLES: u16 = RTC_CNTL_OTHER_BLOCKS_WAIT_CYCLES;
/// Power-up cycles for ROM and RAM.
pub const ROM_RAM_POWERUP_CYCLES: u8 = RTC_CNTL_OTHER_BLOCKS_POWERUP_CYCLES;
/// Waits cycles for ROM and RAM.
pub const ROM_RAM_WAIT_CYCLES: u16 = RTC_CNTL_OTHER_BLOCKS_WAIT_CYCLES;
/// Power-up cycles for Wi-Fi.
pub const WIFI_POWERUP_CYCLES: u8 = RTC_CNTL_OTHER_BLOCKS_POWERUP_CYCLES;
/// Waits cycles for Wi-Fi.
pub const WIFI_WAIT_CYCLES: u16 = RTC_CNTL_OTHER_BLOCKS_WAIT_CYCLES;
/// Power-up cycles for RTC components.
pub const RTC_POWERUP_CYCLES: u8 = RTC_CNTL_OTHER_BLOCKS_POWERUP_CYCLES;
/// Waits cycles for RTC components.
pub const RTC_WAIT_CYCLES: u16 = RTC_CNTL_OTHER_BLOCKS_WAIT_CYCLES;
/// Power-up cycles for the digital wrap components.
pub const DG_WRAP_POWERUP_CYCLES: u8 = RTC_CNTL_OTHER_BLOCKS_POWERUP_CYCLES;
/// Waits cycles for the digital wrap components.
pub const DG_WRAP_WAIT_CYCLES: u16 = RTC_CNTL_OTHER_BLOCKS_WAIT_CYCLES;

/// Default wait cycles for the 8 MHz clock.
pub const RTC_CNTL_CK8M_WAIT_DEFAULT: u8 = 20;
/// Default wait cycles for the PLL buffer.
pub(super) const RTC_CNTL_PLL_BUF_WAIT_DEFAULT: u8 = 20;
/// Default wait cycles for the XTL buffer.
pub(super) const RTC_CNTL_XTL_BUF_WAIT_DEFAULT: u8 = 20;
/// Default wait cycles to enable the 8 MHz clock.
pub const RTC_CK8M_ENABLE_WAIT_DEFAULT: u8 = 5;

bitfield::bitfield! {
    #[derive(Clone, Copy)]
    /// Configuration for the RTC sleep behavior.
    pub struct RtcSleepConfig(u32);
    impl Debug;
    /// force normal voltage in sleep mode (digital domain memory)
    pub lslp_mem_inf_fpu, set_lslp_mem_inf_fpu: 0;
    /// force normal voltage in sleep mode (RTC memory)
    pub rtc_mem_inf_fpu, set_rtc_mem_inf_fpu: 1;
    /// keep low voltage in sleep mode (even if ULP/touch is used)
    pub rtc_mem_inf_follow_cpu, set_rtc_mem_inf_follow_cpu: 2;
    /// power down RTC fast memory
    pub rtc_fastmem_pd_en, set_rtc_fastmem_pd_en: 3;
    /// power down RTC slow memory
    pub rtc_slowmem_pd_en, set_rtc_slowmem_pd_en: 4;
    /// power down RTC peripherals
    pub rtc_peri_pd_en, set_rtc_peri_pd_en: 5;
    /// power down WiFi
    pub wifi_pd_en, set_wifi_pd_en: 6;
    /// Powers down Internal 8M oscillator.
    pub int_8m_pd_en, set_int_8m_pd_en: 7;
    /// power down main RAM and ROM
    pub rom_mem_pd_en, set_rom_mem_pd_en: 8;
    /// power down digital domain
    pub deep_slp, set_deep_slp: 9;
    /// enable WDT flashboot mode
    pub wdt_flashboot_mod_en, set_wdt_flashboot_mod_en: 10;
    /// bias for digital domain, in active mode
    pub u8, dig_dbias_wak, set_dig_dbias_wak: 13, 11;
    /// bias for digital domain, in sleep mode
    pub u8, dig_dbias_slp, set_dig_dbias_slp: 16, 14;
    /// bias for RTC domain, in active mode
    pub u8, rtc_dbias_wak, set_rtc_dbias_wak: 19, 17;
    /// bias for RTC domain, in sleep mode
    pub u8, rtc_dbias_slp, set_rtc_dbias_slp: 22, 20;
    /// remove all peripheral force power up flags
    pub lslp_meminf_pd, set_lslp_meminf_pd: 23;
    /// power down VDDSDIO regulator
    pub vddsdio_pd_en, set_vddsdio_pd_en: 24;
    /// keep main XTAL powered up in sleep
    pub xtal_fpu, set_xtal_fpu: 25;
    /// enable deep sleep reject
    pub deep_slp_reject, set_deep_slp_reject: 26;
    /// enable light sleep reject
    pub light_slp_reject, set_light_slp_reject: 27;
}

impl Default for RtcSleepConfig {
    fn default() -> Self {
        let mut cfg = Self(Default::default());
        cfg.set_lslp_meminf_pd(true);
        cfg.set_deep_slp_reject(true);
        cfg.set_light_slp_reject(true);
        cfg.set_dig_dbias_wak(RTC_CNTL_DBIAS_1V10);
        cfg.set_dig_dbias_slp(RTC_CNTL_DBIAS_1V10);
        cfg.set_rtc_dbias_wak(RTC_CNTL_DBIAS_1V10);
        cfg.set_rtc_dbias_slp(RTC_CNTL_DBIAS_1V10);
        cfg
    }
}

impl RtcSleepConfig {
    /// Configures the RTC for deep sleep mode.
    pub fn deep() -> Self {
        let mut cfg = Self::default();
        cfg.set_deep_slp(true);
        cfg.set_dig_dbias_slp(RTC_CNTL_DBIAS_0V90);
        // https://github.com/espressif/esp-idf/blob/fff9895c82d/components/esp_hw_support/port/esp32/rtc_sleep.c#L110
        cfg.set_rtc_dbias_slp(RTC_CNTL_DBIAS_0V90);
        cfg.set_vddsdio_pd_en(true);
        cfg.set_int_8m_pd_en(true);
        cfg.set_xtal_fpu(false);
        cfg.set_wifi_pd_en(true);
        cfg.set_rom_mem_pd_en(true);
        cfg.set_rtc_peri_pd_en(true);
        cfg.set_rtc_fastmem_pd_en(true);
        cfg.set_rtc_slowmem_pd_en(true);
        cfg
    }

    pub(crate) fn is_deep_sleep(&self) -> bool {
        self.deep_slp()
    }

    pub(crate) fn set_sleep_kind(&mut self, kind: SleepKind) {
        self.set_deep_slp(kind == SleepKind::Deep);
    }

    pub(crate) fn base_settings(_rtc: &Rtc<'_>) {
        // settings derived from esp-idf after basic boot
        let rtc_cntl = LPWR::regs();

        rtc_cntl.options0().modify(|_, w| {
            w.bias_core_force_pu().clear_bit();
            w.bias_core_folw_8m().set_bit();
            w.bias_i2c_force_pu().clear_bit();
            w.bias_i2c_folw_8m().set_bit();
            w.bias_force_nosleep().clear_bit();
            w.bias_sleep_folw_8m().set_bit();
            w.xtl_force_pu().clear_bit()
        });

        rtc_cntl.reg().modify(|_, w| {
            w.force_pu().clear_bit();
            w.dboost_force_pu().clear_bit();
            w.dboost_force_pd().set_bit()
        });

        rtc_cntl.pwc().modify(|_, w| {
            w.slowmem_force_pu().clear_bit();
            w.fastmem_force_pu().clear_bit();
            w.force_noiso().clear_bit();
            w.slowmem_force_noiso().clear_bit();
            w.fastmem_force_noiso().clear_bit()
        });

        rtc_cntl.dig_pwc().modify(|_, w| {
            w.dg_wrap_force_pu().clear_bit();
            w.wifi_force_pu().clear_bit();
            w.wifi_force_pd().set_bit();
            w.inter_ram4_force_pu().clear_bit();
            w.inter_ram3_force_pu().clear_bit();
            w.inter_ram2_force_pu().clear_bit();
            w.inter_ram1_force_pu().clear_bit();
            w.inter_ram0_force_pu().clear_bit();
            w.rom0_force_pu().clear_bit();
            w.lslp_mem_force_pu().clear_bit()
        });

        rtc_cntl.dig_iso().modify(|_, w| {
            w.dg_wrap_force_noiso().clear_bit();
            w.wifi_force_noiso().clear_bit();
            w.wifi_force_iso().set_bit();
            w.inter_ram4_force_noiso().clear_bit();
            w.inter_ram3_force_noiso().clear_bit();
            w.inter_ram2_force_noiso().clear_bit();
            w.inter_ram1_force_noiso().clear_bit();
            w.inter_ram0_force_noiso().clear_bit();
            w.rom0_force_noiso().clear_bit();
            w.dg_pad_force_unhold().clear_bit();
            w.dg_pad_force_noiso().clear_bit()
        });

        rtc_cntl.int_ena().modify(|_, w| w.brown_out().set_bit());

        // https://github.com/espressif/esp-idf/blob/fff9895c82d/components/esp_hw_support/port/esp32/rtc_init.c#L40
        // https://github.com/espressif/esp-idf/blob/fff9895c82d/components/esp_hw_support/port/esp32/rtc_init.c#L109-L110
        rtc_cntl
            .bias_conf()
            .modify(|_, w| unsafe { w.dbg_atten().bits(RTC_CNTL_DBG_ATTEN_DEFAULT) });
        rtc_cntl.int_clr().write(|w| unsafe { w.bits(u32::MAX) });
    }

    pub(crate) fn apply(&self) {
        // like esp-idf rtc_sleep_init()
        unsafe {
            let rtc_cntl = LPWR::regs();

            rtc_cntl.timer5().modify(|_, w| {
                w.min_slp_val().bits(RTC_CNTL_MIN_SLP_VAL_MIN);
                // set rtc memory timer
                w.rtcmem_powerup_timer().bits(RTC_MEM_POWERUP_CYCLES);
                w.rtcmem_wait_timer().bits(RTC_MEM_WAIT_CYCLES)
            });

            rtc_cntl.timer3().modify(|_, w| {
                // set rom&ram timer
                w.rom_ram_powerup_timer().bits(ROM_RAM_POWERUP_CYCLES);
                w.rom_ram_wait_timer().bits(ROM_RAM_WAIT_CYCLES);
                // set wifi timer
                w.wifi_powerup_timer().bits(WIFI_POWERUP_CYCLES);
                w.wifi_wait_timer().bits(WIFI_WAIT_CYCLES)
            });

            rtc_cntl.timer4().modify(|_, w| {
                // set rtc peri timer
                w.powerup_timer().bits(RTC_POWERUP_CYCLES);
                w.wait_timer().bits(RTC_WAIT_CYCLES);
                // set digital wrap timer
                w.dg_wrap_powerup_timer().bits(DG_WRAP_POWERUP_CYCLES);
                w.dg_wrap_wait_timer().bits(DG_WRAP_WAIT_CYCLES)
            });

            rtc_cntl
                .dig_pwc()
                .modify(|_, w| w.lslp_mem_force_pu().bit(self.lslp_mem_inf_fpu()));

            // remove all peripheral force power up flags
            if self.lslp_meminf_pd() {
                rtc_cntl
                    .dig_pwc()
                    .modify(|_, w| w.lslp_mem_force_pu().clear_bit());

                rtc_cntl.pwc().modify(|_, w| {
                    w.slowmem_force_pu().clear_bit();
                    w.fastmem_force_pu().clear_bit()
                });

                // esp-idf also clears these:

                DPORT::regs()
                    .mem_pd_mask()
                    .modify(|_, w| w.lslp_mem_pd_mask().clear_bit());

                I2S0::regs()
                    .pd_conf()
                    .modify(|_, w| w.plc_mem_force_pu().clear_bit().fifo_force_pu().clear_bit());

                BB::regs()
                    .bbpd_ctrl()
                    .modify(|_, w| w.fft_force_pu().clear_bit().dc_est_force_pu().clear_bit());

                NRX::regs().nrxpd_ctrl().modify(|_, w| {
                    w.rx_rot_force_pu().clear_bit();
                    w.vit_force_pu().clear_bit();
                    w.demap_force_pu().clear_bit()
                });
                // (&*esp32::FE::ptr()).gen_ctrl.modify(|_, w| w
                //     .iq_est_force_pu().clear_bit()
                // );
                //
                // (&*esp32::FE2::ptr()).tx_interp_ctrl.modify(|_, w| w
                //     .inf_force_pu().clear_bit()
                // );
            }

            rtc_cntl.pwc().modify(|_, w| {
                w.slowmem_folw_cpu().bit(self.rtc_mem_inf_follow_cpu());
                w.fastmem_folw_cpu().bit(self.rtc_mem_inf_follow_cpu());

                // TODO: does this need to be optional based on if there is something stored in
                // fastmem?
                //.fastmem_pd_en().bit(self.rtc_fastmem_pd_en())

                w.fastmem_force_pu().bit(!self.rtc_fastmem_pd_en());
                w.fastmem_force_lpu().bit(!self.rtc_fastmem_pd_en());
                w.fastmem_force_noiso().bit(!self.rtc_fastmem_pd_en());
                w.slowmem_pd_en().bit(self.rtc_slowmem_pd_en());
                w.slowmem_force_pu().bit(!self.rtc_slowmem_pd_en());
                w.slowmem_force_noiso().bit(!self.rtc_slowmem_pd_en());
                w.slowmem_force_lpu().bit(!self.rtc_slowmem_pd_en());
                w.pd_en().bit(self.rtc_peri_pd_en())
            });

            // https://github.com/espressif/esp-idf/blob/fff9895c82d/components/esp_hw_support/port/esp32/rtc_sleep.c#L198-L204
            if self.wifi_pd_en() {
                rtc_cntl
                    .dig_iso()
                    .modify(|_, w| w.wifi_force_noiso().clear_bit());
                rtc_cntl.dig_pwc().modify(|_, w| {
                    w.wifi_force_pu().clear_bit();
                    w.wifi_pd_en().set_bit()
                });
            } else {
                rtc_cntl.dig_pwc().modify(|_, w| w.wifi_pd_en().clear_bit());
            }

            if self.deep_slp() {
                rtc_cntl.dig_iso().modify(|_, w| {
                    w.dg_wrap_force_noiso().clear_bit();
                    w.wifi_force_noiso().clear_bit();
                    w.dg_pad_force_iso().clear_bit();
                    w.dg_pad_force_noiso().clear_bit()
                });

                rtc_cntl.dig_pwc().modify(|_, w| {
                    w.dg_wrap_pd_en().set_bit();
                    w.dg_wrap_force_pu().clear_bit();
                    w.dg_wrap_force_pd().clear_bit()
                });

                rtc_cntl.options0().modify(|_, w| {
                    w.bias_force_nosleep().clear_bit();
                    w.bb_i2c_force_pu().clear_bit()
                });

                rtc_cntl.ana_conf().modify(|_, w| {
                    w.ckgen_i2c_pu().clear_bit();
                    w.pll_i2c_pu().clear_bit();
                    w.rfrx_pbus_pu().clear_bit();
                    w.txrf_i2c_pu().clear_bit()
                });
            } else {
                rtc_cntl
                    .dig_pwc()
                    .modify(|_, w| w.dg_wrap_pd_en().clear_bit());
            }

            // https://github.com/espressif/esp-idf/blob/fff9895c82d/components/esp_hw_support/port/esp32/rtc_sleep.c#L111
            let dbg_atten = if self.deep_slp() && self.int_8m_pd_en() {
                RTC_CNTL_DBG_ATTEN_DEFAULT
            } else {
                0
            };
            rtc_cntl
                .bias_conf()
                .modify(|_, w| w.dbg_atten().bits(dbg_atten));

            rtc_cntl
                .options0()
                .modify(|_, w| w.xtl_force_pu().bit(self.xtal_fpu()));

            rtc_cntl
                .clk_conf()
                .modify(|_, w| w.ck8m_force_pu().bit(!self.int_8m_pd_en()));

            // enable VDDSDIO control by state machine

            rtc_cntl.sdio_conf().modify(|_, w| {
                w.sdio_force().clear_bit();
                w.sdio_pd_en().bit(self.vddsdio_pd_en())
            });

            rtc_cntl.reg().modify(|_, w| {
                w.dbias_slp().bits(self.rtc_dbias_slp());
                w.dbias_wak().bits(self.rtc_dbias_wak());
                w.dig_dbias_slp().bits(self.dig_dbias_slp());
                w.dig_dbias_wak().bits(self.dig_dbias_wak())
            });

            rtc_cntl.slp_reject_conf().modify(|_, w| {
                w.deep_slp_reject_en().bit(self.deep_slp_reject());
                w.light_slp_reject_en().bit(self.light_slp_reject())
            });
        }
    }

    /// Configures the wakeup and reject sources of the sleep.
    ///
    /// [`Self::enter_sleep`] requests the sleep after this call. The caller calls
    /// [`SavedState::restore`] on the return value after [`Self::finish_sleep`].
    #[crate::ram]
    pub(crate) fn start_sleep(&self, wakeup_mask: u32, reject_mask: u32) -> SavedState {
        let cpu_clk = super::SleepCpuClock::switch_to_xtal();

        LPWR::regs()
            .reset_state()
            .modify(|_, w| w.procpu_stat_vector_sel().set_bit());

        // set bits for what can wake us up
        LPWR::regs()
            .wakeup_state()
            .modify(|_, w| unsafe { w.wakeup_ena().bits(wakeup_mask as u16) });

        // esp32 has no reject-source mask. GPIO and SDIO have one reject enable each, and no other
        // source can reject a sleep. The reject bits that `apply` wrote arm these enables.
        let rejects = enumset::EnumSet::<WakeupSource>::from_u32_truncated(reject_mask);
        LPWR::regs().slp_reject_conf().modify(|_, w| {
            w.gpio_reject_en().bit(rejects.contains(WakeupSource::Gpio));
            w.sdio_reject_en().bit(rejects.contains(WakeupSource::Sdio))
        });

        // https://github.com/espressif/esp-idf/blob/fff9895c82d/components/esp_hw_support/port/esp32/rtc_sleep.c#L288-L289
        // https://github.com/espressif/esp-idf/blob/fff9895c82d/components/esp_hw_support/port/esp32/rtc_sleep.c#L316-L317
        LPWR::regs().int_clr().write(|w| {
            w.slp_reject().clear_bit_by_one();
            w.slp_wakeup().clear_bit_by_one()
        });

        SavedState { cpu_clk }
    }

    /// Requests the sleep.
    ///
    /// The caller waits for the result of the request.
    #[inline(always)]
    pub(crate) fn enter_sleep(&self) -> bool {
        LPWR::regs().state0().modify(|_, w| w.sleep_en().set_bit());
        super::wait_for_sleep_result()
    }

    pub(crate) fn finish_sleep(&self) {
        // In deep sleep mode, we never get here
        LPWR::regs().int_clr().write(|w| {
            w.slp_reject().clear_bit_by_one();
            w.slp_wakeup().clear_bit_by_one()
        });

        // restore DBG_ATTEN to the default value

        LPWR::regs()
            .bias_conf()
            .modify(|_, w| unsafe { w.dbg_atten().bits(RTC_CNTL_DBG_ATTEN_DEFAULT) });
    }
}

/// The state that [`RtcSleepConfig::start_sleep`] changes for the length of the sleep.
#[must_use]
pub(crate) struct SavedState {
    cpu_clk: super::SleepCpuClock,
}

impl SavedState {
    /// Restores the state. Runs after a wakeup and after a rejected sleep.
    pub(crate) fn restore(self) {
        self.cpu_clk.restore();
    }
}
