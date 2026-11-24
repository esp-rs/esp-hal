#![cfg_attr(docsrs, procmacros::doc_replace)]
//! # CPU Clock Control
//!
//! ## Overview
//!
//! Clocks are mainly sourced from oscillator (OSC), RC, and PLL circuits, and
//! then processed by the dividers or selectors, which allows most functional
//! modules to select their working clock according to their power consumption
//! and performance requirements.
//!
//! The clock subsystem  is used to source and distribute system/module clocks
//! from a range of root clocks. The clock tree driver maintains the basic
//! functionality of the system clock and the intricate relationship among
//! module clocks.
//!
//! ## Configuration
//!
//! During HAL initialization, specify a CPU clock speed to configure the
//! desired clock frequencies.
//!
//! The `CPU clock` is responsible for defining the speed at which the central
//! processing unit (CPU) operates. This driver provides predefined options for
//! different CPU clock speeds, such as
#![cfg_attr(not(any(esp32h2, esp32h21)), doc = "* 80 MHz")]
#![cfg_attr(any(esp32h2, esp32h21), doc = "* 96 MHz")]
#![cfg_attr(esp32c2, doc = "* 120 MHz")]
#![cfg_attr(not(any(esp32c2, esp32h2, esp32h21)), doc = "* 160 MHz")]
#![cfg_attr(any(esp32c5, xtensa), doc = "* 240 MHz")]
//! ## Examples
//!
//! ### Initialize With Different Clock Frequencies
//! ```rust, no_run
//! # {before_snippet}
//! use esp_hal::clock::CpuClock;
//!
//! // Initialize with the highest possible frequency for this chip
//! let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
//! let peripherals = esp_hal::init(config);
//! # {after_snippet}
//! ```
#![cfg_attr(not(feature = "rt"), expect(unused))]

#[cfg(soc_has_clock_node_lp_slow_clk)]
use clocks::LpSlowClkConfig;
#[cfg(soc_has_clock_node_rtc_slow_clk)]
use clocks::RtcSlowClkConfig;
#[cfg(soc_has_clock_node_timg_function_clock)]
use clocks::TimgFunctionClockConfig;

pub(crate) mod dividers;
mod idle;

#[instability::unstable]
pub use idle::CpuFrequencyLock;
#[cfg(idle_frequency_scaling)]
pub(crate) use idle::wait_for_interrupt;

/// # Low-level clock control
///
/// <section class="warning">
/// This module provides experimental low-level clock control functionality. These functions
/// can render the device temporarily unusable. Use with caution.
/// </section>
#[cfg_attr(
    esp32s31,
    doc = r#"

## MPLL rate

`configure_mpll_clk_parked` changes the rate of the running MPLL. PSRAM on the MPLL then moves to
the timing for the new rate. The change masks the interrupts of the current core for about 2 ms,
and the other core must be parked.

`configure_mpll_clk` does the same for a caller that holds the clock tree lock. With a started
PSRAM, it panics if the other core runs.

Ethernet and SDMMC set their dividers from the MPLL rate when they start. Start them after a change
of the rate. With a started PSRAM, the change needs an optimized build. See
[Optimization level](crate#optimization-level). With `code-in-psram`, PSRAM runs from the MPLL at
400 MHz from start-up. So 500 MHz in `ClockConfig::mpll_clk` changes the running MPLL in
`esp_hal::init`.
"#
)]
#[doc = ""]
#[instability::unstable]
pub mod ll {
    #[instability::unstable]
    pub use crate::soc::clocks::*;
}

#[cfg(timergroup_rc_fast_calibration_divider)]
use crate::efuse::ChipRevision;
#[cfg(all(
    soc_has_clock_node_timg_calibration_clock,
    timergroup_rc_fast_calibration_tick_enable
))]
use crate::peripherals::PCR;
#[cfg(soc_has_clock_node_timg_calibration_clock)]
use crate::peripherals::TIMG0;
#[instability::unstable]
pub use crate::soc::clocks::ClockConfig;
pub use crate::soc::clocks::CpuClock;
use crate::{
    soc::{clocks, clocks::ClockTree},
    time::Rate,
};

cfg_select! {
    esp32s31 => {
        use crate::peripherals::LP_SYS as LP_AON;
    }
    soc_has_lp_aon => {
        use crate::peripherals::LP_AON;
    }
    _ => {
        use crate::peripherals::LPWR as LP_AON;
    }
}

impl CpuClock {
    #[procmacros::doc_replace]
    /// Returns the highest possible CPU clock frequency for this chip.
    ///
    /// # Examples
    ///
    /// ```rust, no_run
    /// # {before_snippet}
    /// use esp_hal::clock::CpuClock;
    /// let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    /// let peripherals = esp_hal::init(config);
    /// # {after_snippet}
    /// ```
    pub const fn max() -> Self {
        cfg_select! {
            esp32c2 => Self::_120MHz,
            any(esp32c3, esp32c6, esp32c61) => Self::_160MHz,
            any(esp32h2, esp32h4, esp32h21) => Self::_96MHz,
            esp32p4 => Self::_400MHz,
            esp32s31 => Self::_320MHz,
            _ => Self::_240MHz,
        }
    }
}

/// RTC Clocks.
#[instability::unstable]
pub struct RtcClock;

#[cfg(soc_has_clock_node_timg_calibration_clock)]
use crate::soc::clocks::TimgCalibrationClockConfig;

/// RTC Watchdog Timer driver.
impl RtcClock {
    pub(crate) const CAL_FRACT: u32 = 19;

    /// Returns the nominal value of the RTC_SLOW_CLK source.
    #[instability::unstable]
    #[cfg(any(soc_has_clock_node_lp_slow_clk, soc_has_clock_node_rtc_slow_clk))]
    pub fn slow_freq() -> Rate {
        let freq = cfg_select! {
            soc_has_clock_node_rtc_slow_clk => clocks::rtc_slow_clk_frequency(),
            _ => clocks::lp_slow_clk_frequency(),
        };

        Rate::from_hz(freq)
    }

    /// Starts measuring the frequency of one of the TIMG0 calibration clocks,
    /// using XTAL_CLK as the reference clock. [`Calibration::finish`] waits for the result.
    ///
    /// The calibration times out if the time for the given number of cycles to be
    /// counted exceeds the expected time twice. This may happen if 32k XTAL is
    /// being calibrated, but the oscillator has not started up (due to incorrect
    /// loading capacitance, board design issue, or lack of 32 XTAL on board).
    #[cfg(soc_has_clock_node_timg_calibration_clock)]
    pub(crate) fn calibrate(
        cal_clk: TimgCalibrationClockConfig,
        slowclk_cycles: u32,
    ) -> Calibration {
        #[cfg(use_xtal32k)]
        if cal_clk == TimgCalibrationClockConfig::Xtal32kClk {
            debug!("Assuming Xtal32k has precisely 32.768kHz instead of calibrating");
            return Calibration { measurement: None };
        }

        let measurement = ClockTree::with(|clocks| {
            RtcClock::start_measurement(
                clocks,
                cal_clk,
                #[cfg(soc_has_clock_node_timg_function_clock)]
                TimgFunctionClockConfig::XtalClk,
                slowclk_cycles,
            )
        });

        Calibration {
            measurement: Some(measurement),
        }
    }
}

/// A running calibration of an RTC clock, started by [`RtcClock::calibrate`].
#[cfg(soc_has_clock_node_timg_calibration_clock)]
#[must_use]
pub(crate) struct Calibration {
    /// `None` for the 32k XTAL, which is assumed to run at 32.768 kHz.
    measurement: Option<Measurement>,
}

#[cfg(soc_has_clock_node_timg_calibration_clock)]
impl Calibration {
    /// Waits for the calibration to finish, and returns the period of the calibrated clock.
    ///
    /// The period is in microseconds, as a fixed-point number with `RtcClock::CAL_FRACT`
    /// fractional bits. Returns 0 if the calibration timed out.
    pub(crate) fn finish(mut self) -> u32 {
        let Some(measurement) = self.measurement.take() else {
            return ((1_000_000u64 << RtcClock::CAL_FRACT) / 32_768) as u32;
        };
        let cal_clk = measurement.rtc_clock;
        let slowclk_cycles = measurement.slow_cycles;

        ClockTree::with(|clocks| {
            let xtal_freq = Rate::from_hz(clocks::xtal_clk_frequency());

            let (xtal_cycles, _) = measurement.finish(clocks);

            if xtal_cycles == 0 {
                warn!("{:?} calibration failed", cal_clk);
            } else {
                debug!("Counted {} XTAL cycles", xtal_cycles);

                debug!(
                    "{:?} frequency: {}",
                    cal_clk,
                    (xtal_freq / xtal_cycles) * slowclk_cycles
                );
            }

            let divider = xtal_freq.as_mhz() as u64 * slowclk_cycles as u64;

            let period_64 =
                (((xtal_cycles as u64) << RtcClock::CAL_FRACT) + divider / 2u64 - 1u64) / divider;

            (period_64 & u32::MAX as u64) as u32
        })
    }
}

#[cfg(soc_has_clock_node_timg_calibration_clock)]
impl Drop for Calibration {
    fn drop(&mut self) {
        if let Some(measurement) = self.measurement.take() {
            // Stopping a calibration before it ends can make a later one time out early, on the
            // ESP32-C5 at least.
            ClockTree::with(|clocks| {
                measurement.finish(clocks);
            });
        }
    }
}

pub(crate) fn init(cpu_clock_config: ClockConfig) {
    ClockTree::with(|clocks| {
        crate::rtc_cntl::rtc::init(&cpu_clock_config);

        cpu_clock_config.configure(clocks);
        #[cfg(esp32s31)]
        crate::rtc_cntl::rtc::configure_wifi_lp_clock(&cpu_clock_config);

        // FIXME: MCPWM clock configuration needs to know about the active clock source
        // frequency. In the future, we should turn the MCPWM config structs into
        // plain old data structures and remove this pre-configuration, otherwise we will not be
        // able to select a different clock source.
        #[cfg(soc_clock_node_mcpwm_function_clock_is_configurable)]
        {
            clocks::McpwmInstance::Mcpwm0.configure_function_clock(clocks, Default::default());
            #[cfg(soc_has_mcpwm1)]
            clocks::McpwmInstance::Mcpwm1.configure_function_clock(clocks, Default::default());
        }
        // Until we have every clock consumer modelled, we should manually keep clocks alive
        #[cfg(esp32s31)]
        clocks::request_flash_clock_source(clocks);
        #[cfg(soc_has_clock_node_rc_fast_clk)]
        clocks::request_rc_fast_clk(clocks);
        #[cfg(soc_has_clock_node_rc_slow_clk)]
        clocks::request_rc_slow_clk(clocks);
        #[cfg(soc_has_clock_node_pll_clk)]
        clocks::request_pll_clk(clocks);
        #[cfg(soc_has_clock_node_pll_f96m_clk)]
        clocks::request_pll_f96m_clk(clocks);
        #[cfg(soc_has_clock_node_pll_f120m)]
        clocks::request_pll_f120m(clocks);
        #[cfg(soc_has_clock_node_pll_f160m)]
        clocks::request_pll_f160m(clocks);
        #[cfg(soc_has_clock_node_pll_f240m)]
        clocks::request_pll_f240m(clocks);
        #[cfg(soc_has_clock_node_rc_fast_div_clk)]
        clocks::request_rc_fast_div_clk(clocks);
        #[cfg(soc_has_clock_node_rtc_slow_clk)]
        clocks::request_rtc_slow_clk(clocks);
        // esp-println writes to UART0's FIFO without a driver, and the UARTs share this memory.
        // esp-println is deprecated, but this stays as long as esp-println is supported, see
        // https://github.com/esp-rs/esp-hal/issues/6860.
        #[cfg(soc_has_clock_node_uart_mem_clk)]
        clocks::request_uart_mem_clk(clocks);
    });

    calibrate_rtc_slow_clock();
    calibrate_rtc_fast_clock();
}

impl RtcClock {
    /// Counts clock cycles of a high-frequency clock for a period of time measured
    /// by a low-frequency clock. Calibrates two clocks to each other, e.g. to
    /// determine a rough value of the XTAL clock, or to determine the current
    /// frequency of a low-precision RC oscillator.
    #[cfg(soc_has_clock_node_timg_calibration_clock)]
    pub(crate) fn measure_rtc_clock(
        clocks: &mut ClockTree,
        rtc_clock: TimgCalibrationClockConfig,
        #[cfg(soc_has_clock_node_timg_function_clock)] function_clock: TimgFunctionClockConfig,
        slow_cycles: u32,
    ) -> (u32, Rate) {
        Self::start_measurement(
            clocks,
            rtc_clock,
            #[cfg(soc_has_clock_node_timg_function_clock)]
            function_clock,
            slow_cycles,
        )
        .finish(clocks)
    }

    /// Starts a measurement for [`Self::measure_rtc_clock`]. The measurement holds the TIMG0
    /// calibration clocks until [`Measurement::finish`].
    #[cfg(soc_has_clock_node_timg_calibration_clock)]
    fn start_measurement(
        clocks: &mut ClockTree,
        rtc_clock: TimgCalibrationClockConfig,
        // TODO: verify function clock is used, C6 TRM suggests fixed XTAL_CLK
        #[cfg(soc_has_clock_node_timg_function_clock)] function_clock: TimgFunctionClockConfig,
        slow_cycles: u32,
    ) -> Measurement {
        // There may already be another calibration process running when we call this function,
        // so we should wait until the previous process is finished.
        #[cfg(not(esp32))]
        if TIMG0::regs()
            .rtccalicfg()
            .read()
            .rtc_cali_start_cycling()
            .bit()
        {
            // Set a small timeout threshold to speed up timeout occurrence.
            // The internal circuit will be reset when the timeout occurs and will not affect
            // the next calibration.
            TIMG0::regs()
                .rtccalicfg2()
                .modify(|_, w| unsafe { w.rtc_cali_timeout_thres().bits(1) });

            loop {
                if TIMG0::regs()
                    .rtccalicfg()
                    .read()
                    .rtc_cali_rdy()
                    .bit_is_set()
                    || TIMG0::regs()
                        .rtccalicfg2()
                        .read()
                        .rtc_cali_timeout()
                        .bit_is_set()
                {
                    break;
                }
            }
        }
        TIMG0::regs()
            .rtccalicfg()
            .modify(|_, w| w.rtc_cali_start_cycling().clear_bit());

        #[cfg(timergroup_rc_fast_calibration_divider)]
        let calibration_divider = if rtc_clock == TimgCalibrationClockConfig::RcFastDivClk
            && crate::soc::chip_revision_above(ChipRevision::from_combined(property!(
                "timergroup.rc_fast_calibration_divider_min_rev"
            ))) {
            property!("timergroup.rc_fast_calibration_divider")
        } else {
            1
        };
        #[cfg(not(timergroup_rc_fast_calibration_divider))]
        let calibration_divider = 1;

        #[cfg(timergroup_rc_fast_calibration_tick_enable)]
        let use_rc_fast_calibration_divider = rtc_clock == TimgCalibrationClockConfig::RcFastDivClk
            && crate::soc::chip_revision_above(ChipRevision::from_combined(property!(
                "timergroup.rc_fast_calibration_divider_min_rev"
            )));

        // On some revisions calibration uses a divided RC_FAST tick.
        let calibration_cycles = (slow_cycles / calibration_divider).max(1);

        // By default the TIMG0 bus clock is running. Do not create a peripheral guard as dropping
        // it would reset the timer, and it would enable its WDT.

        // Make sure the process doesn't time out due to some spooky configuration.
        #[cfg(not(esp32))]
        TIMG0::regs().rtccalicfg2().reset();

        TIMG0::regs()
            .rtccalicfg()
            .modify(|_, w| w.rtc_cali_start().clear_bit());
        // Make sure we measure the crystal.
        cfg_select! {
            soc_has_clock_node_timg_function_clock => {
                let current_function_clock =
                    clocks::TimgInstance::Timg0.function_clock_config(clocks);
                clocks::TimgInstance::Timg0.configure_function_clock(clocks, function_clock);
                clocks::TimgInstance::Timg0.request_function_clock(clocks);
            }
            _ => {}
        }

        let current_calib_clock = clocks::timg_calibration_clock_config(clocks);
        clocks::configure_timg_calibration_clock(clocks, rtc_clock);
        clocks::request_timg_calibration_clock(clocks);

        // Align with IDF ECO2+ RC_FAST calibration flow.
        #[cfg(timergroup_rc_fast_calibration_tick_enable)]
        if use_rc_fast_calibration_divider {
            PCR::regs()
                .ctrl_tick_conf()
                .modify(|_, w| w.tick_enable().set_bit());
        }

        let calibration_clock_frequency = clocks::timg_calibration_clock_frequency();

        let effective_calibration_clock_frequency =
            calibration_clock_frequency / calibration_divider;

        // Set up timeout based on the calibration clock frequency. This is counted in XTAL_CLK
        // cycles.
        #[cfg(not(esp32))]
        {
            let function_clk_freq = clocks::TimgInstance::Timg0.function_clock_frequency() as u64;
            let expected_function_clock_cycles = (function_clk_freq * slow_cycles as u64
                / effective_calibration_clock_frequency as u64)
                as u32;

            TIMG0::regs().rtccalicfg2().modify(|_, w| unsafe {
                let writer = w.rtc_cali_timeout_thres();
                let mask = (1 << writer.width()) - 1;
                writer.bits((expected_function_clock_cycles * 2).min(mask));
                w
            });
        }

        let start_calibration = || {
            TIMG0::regs().rtccalicfg().modify(|_, w| unsafe {
                w.rtc_cali_max().bits(calibration_cycles as u16);
                w.rtc_cali_start_cycling().clear_bit();
                w.rtc_cali_start().set_bit()
            });
            // The ready flag of the previous calibration stays readable for a few reads after the
            // start. Wait for it to clear, so that `finish` doesn't take it as the result.
            for _ in 0..1000 {
                if TIMG0::regs()
                    .rtccalicfg()
                    .read()
                    .rtc_cali_rdy()
                    .bit_is_clear()
                {
                    break;
                }
            }
        };
        start_calibration();

        // After some resets the timeout flag is already set when the calibration starts, before
        // any cycle could be counted. Restarting the calibration clears it.
        #[cfg(not(esp32))]
        for _ in 0..3 {
            if TIMG0::regs()
                .rtccalicfg2()
                .read()
                .rtc_cali_timeout()
                .bit_is_clear()
            {
                break;
            }
            TIMG0::regs()
                .rtccalicfg()
                .modify(|_, w| w.rtc_cali_start().clear_bit());
            start_calibration();
        }

        Measurement {
            rtc_clock,
            slow_cycles,
            previous_calibration_clock: current_calib_clock,
            #[cfg(soc_has_clock_node_timg_function_clock)]
            function_clock,
            #[cfg(soc_has_clock_node_timg_function_clock)]
            previous_function_clock: current_function_clock,
            #[cfg(timergroup_rc_fast_calibration_tick_enable)]
            use_rc_fast_calibration_divider,
            calibration_clock_frequency,
            #[cfg(esp32)]
            us_time_estimate: slow_cycles * 1_000_000 / effective_calibration_clock_frequency,
        }
    }
}

/// A running TIMG0 calibration, started by [`RtcClock::start_measurement`].
#[cfg(soc_has_clock_node_timg_calibration_clock)]
#[must_use]
struct Measurement {
    rtc_clock: TimgCalibrationClockConfig,
    slow_cycles: u32,
    previous_calibration_clock: Option<TimgCalibrationClockConfig>,
    #[cfg(soc_has_clock_node_timg_function_clock)]
    function_clock: TimgFunctionClockConfig,
    #[cfg(soc_has_clock_node_timg_function_clock)]
    previous_function_clock: Option<TimgFunctionClockConfig>,
    #[cfg(timergroup_rc_fast_calibration_tick_enable)]
    use_rc_fast_calibration_divider: bool,
    calibration_clock_frequency: u32,
    #[cfg(esp32)]
    us_time_estimate: u32,
}

#[cfg(soc_has_clock_node_timg_calibration_clock)]
impl Measurement {
    /// Waits for the calibration to finish and releases the calibration clocks.
    ///
    /// Returns the number of counted XTAL cycles, or 0 if the calibration timed out, and the
    /// frequency of the calibration clock.
    fn finish(self, clocks: &mut ClockTree) -> (u32, Rate) {
        #[cfg(esp32)]
        let mut timeout_us = 2 * self.us_time_estimate;

        // Wait for the calibration to finish
        let cali_value = loop {
            if TIMG0::regs()
                .rtccalicfg()
                .read()
                .rtc_cali_rdy()
                .bit_is_set()
            {
                break TIMG0::regs().rtccalicfg1().read().rtc_cali_value().bits();
            }

            #[cfg(not(esp32))]
            if TIMG0::regs()
                .rtccalicfg2()
                .read()
                .rtc_cali_timeout()
                .bit_is_set()
            {
                // Timed out waiting for calibration
                break 0;
            }

            #[cfg(esp32)]
            if timeout_us > 0 {
                timeout_us -= 1;
                esp_rom_sys::rom::ets_delay_us(1);
            } else {
                // Timed out waiting for calibration
                break 0;
            }
        };

        #[cfg(timergroup_rc_slow_calibration_multiplier)]
        let cali_value = if self.rtc_clock == TimgCalibrationClockConfig::RcSlowClk {
            cali_value * property!("timergroup.rc_slow_calibration_multiplier")
        } else {
            cali_value
        };

        let calibration_clock_frequency = Rate::from_hz(self.calibration_clock_frequency);
        self.stop(clocks);

        (cali_value, calibration_clock_frequency)
    }

    /// Stops the calibration and releases the calibration clocks.
    fn stop(self, clocks: &mut ClockTree) {
        let Self {
            rtc_clock,
            previous_calibration_clock,
            #[cfg(soc_has_clock_node_timg_function_clock)]
            function_clock,
            #[cfg(soc_has_clock_node_timg_function_clock)]
            previous_function_clock,
            #[cfg(timergroup_rc_fast_calibration_tick_enable)]
            use_rc_fast_calibration_divider,
            ..
        } = self;

        TIMG0::regs()
            .rtccalicfg()
            .modify(|_, w| w.rtc_cali_start().clear_bit());

        // Align with IDF ECO2+ RC_FAST calibration flow.
        #[cfg(timergroup_rc_fast_calibration_tick_enable)]
        if use_rc_fast_calibration_divider {
            PCR::regs()
                .ctrl_tick_conf()
                .modify(|_, w| w.tick_enable().clear_bit());
        }

        if let Some(calib_clock) = previous_calibration_clock
            && calib_clock != rtc_clock
        {
            clocks::configure_timg_calibration_clock(clocks, calib_clock);
        }
        clocks::release_timg_calibration_clock(clocks);

        #[cfg(soc_has_clock_node_timg_function_clock)]
        {
            if let Some(func_clock) = previous_function_clock
                && func_clock != function_clock
            {
                clocks::TimgInstance::Timg0.configure_function_clock(clocks, func_clock);
            }
            clocks::TimgInstance::Timg0.release_function_clock(clocks);
        }
    }
}

#[cfg(not(soc_has_clock_node_timg_calibration_clock))]
pub(crate) fn calibrate_rtc_slow_clock() {
    // Do nothing until TIMG_CALIBRATION_CLOCK is added to device metadata.
}

#[cfg(soc_has_clock_node_timg_calibration_clock)]
pub(crate) fn calibrate_rtc_slow_clock() {
    // Unfortunate device specific mapping.
    // TODO: fix it by generating cfgs for each mux input?
    cfg_select! {
        esp32s2 => {
            // Can directly measure output of the RTC_SLOW mux
            let slow_clk = TimgCalibrationClockConfig::RtcClk;
            let rc_slow_selected =
                unwrap!(ClockTree::with(clocks::rtc_slow_clk_config)) == RtcSlowClkConfig::RcSlow;
        }
        soc_has_clock_node_rtc_slow_clk => {
            let slow_clk_config = unwrap!(ClockTree::with(clocks::rtc_slow_clk_config));
            let rc_slow_selected = slow_clk_config == RtcSlowClkConfig::RcSlow;
            let slow_clk = match slow_clk_config {
                RtcSlowClkConfig::RcFast => TimgCalibrationClockConfig::RcFastDivClk,
                RtcSlowClkConfig::RcSlow => TimgCalibrationClockConfig::RcSlowClk,
                #[cfg(use_xtal32k)]
                RtcSlowClkConfig::Xtal32k => TimgCalibrationClockConfig::Xtal32kClk,
                #[cfg(esp32c2)]
                RtcSlowClkConfig::OscSlow => TimgCalibrationClockConfig::Osc32kClk,
            };
        }
        soc_has_clock_node_lp_slow_clk => {
            let slow_clk_config = unwrap!(ClockTree::with(clocks::lp_slow_clk_config));
            let rc_slow_selected = slow_clk_config == LpSlowClkConfig::RcSlow;
            let slow_clk = match slow_clk_config {
                // on S31, clock can not be calibrated to get OSC_SLOW actual frequency
                #[cfg(all(not(esp32s31), use_xtal32k))]
                LpSlowClkConfig::OscSlow => TimgCalibrationClockConfig::Xtal32kClk, //?
                #[cfg(all(not(esp32s31), not(use_xtal32k)))]
                LpSlowClkConfig::OscSlow => TimgCalibrationClockConfig::RcSlowClk,
                #[cfg(use_xtal32k)]
                LpSlowClkConfig::Xtal32k => TimgCalibrationClockConfig::Xtal32kClk,
                LpSlowClkConfig::RcSlow => TimgCalibrationClockConfig::RcSlowClk,
            };
        }
        _ => {}
    }

    // Clock is in order of 30-150kHz.
    const SLOW_CLK_SRC_CAL_CYCLES: u32 = 16;
    let cal_val = RtcClock::calibrate(slow_clk, SLOW_CLK_SRC_CAL_CYCLES).finish();

    if cal_val == 0 {
        panic!("{:?} calibration failed.", slow_clk);
    }

    let reg = cfg_select! {
        esp32s31 => LP_AON::regs().lp_store(1),
        esp32p4 => LP_AON::regs().lp_store1(),
        _ => LP_AON::regs().store1(),
    };

    // The RTC time is the boot time plus the ticks since power-up multiplied by this period. The
    // boot time takes the difference, so a new period does not move the RTC time.
    #[cfg(lp_timer_driver_supported)]
    let ticks = crate::rtc_cntl::time_since_boot_raw();
    #[cfg(lp_timer_driver_supported)]
    let old_us = rtc_ticks_to_us(ticks);

    reg.write(|w| unsafe { w.bits(cal_val) });

    // A period of 0 is not a calibration yet, for example after a power-on reset.
    #[cfg(lp_timer_driver_supported)]
    if old_us != 0 {
        let new_us = rtc_ticks_to_us(ticks);
        let boot_time_us = crate::rtc_cntl::boot_time_us();
        crate::rtc_cntl::set_boot_time_us(boot_time_us.wrapping_add(old_us).wrapping_sub(new_us));
    }

    if rc_slow_selected {
        let frequency = ((1_000_000u64 << RtcClock::CAL_FRACT) / cal_val as u64) as u32;

        // On some chips, the calibrated clock is RC_SLOW_CLK divided down.
        let divider = clocks::rc_slow_clk_frequency()
            / clocks::timg_calibration_clock_source_frequency(slow_clk);

        ClockTree::with(|clocks| clocks::set_rc_slow_clk_frequency(clocks, frequency * divider));
    }
}

#[cfg(soc_has_clock_node_timg_calibration_clock)]
pub(crate) fn calibrate_rtc_fast_clock() {
    // Clock is in order of 10 MHz
    const FAST_CLK_SRC_CAL_CYCLES: u32 = 128;

    ClockTree::with(|clocks| {
        let (xtal_cycles, calibration_clock_frequency) = RtcClock::measure_rtc_clock(
            clocks,
            TimgCalibrationClockConfig::RcFastDivClk,
            #[cfg(soc_has_clock_node_timg_function_clock)]
            TimgFunctionClockConfig::XtalClk,
            FAST_CLK_SRC_CAL_CYCLES,
        );

        if xtal_cycles == 0 {
            warn!("RC_FAST_CLK calibration failed");
            return;
        }

        // On some chips, the calibration input is RC_FAST_CLK divided by 256.
        let divider = clocks::rc_fast_clk_frequency() / calibration_clock_frequency.as_hz();
        let frequency =
            (clocks::xtal_clk_frequency() as u64 * FAST_CLK_SRC_CAL_CYCLES as u64 * divider as u64
                / xtal_cycles as u64) as u32;

        clocks::set_rc_fast_clk_frequency(clocks, frequency);
    });
}

#[cfg(not(soc_has_clock_node_timg_calibration_clock))]
fn calibrate_rtc_fast_clock() {
    // Do nothing until TIMG_CALIBRATION_CLOCK is added to device metadata.
}

/// The CPU clock frequency.
pub fn cpu_clock() -> Rate {
    Rate::from_hz(ll::cpu_clk_frequency())
}

/// The XTAL clock frequency.
pub fn xtal_clock() -> Rate {
    Rate::from_hz(ll::xtal_clk_frequency())
}

/// Reads the calibrated RTC slow clock period from the STORE1 register.
///
/// The period is in unit of microseconds, represented as a fixed-point number
/// with `RtcClock::CAL_FRACT` fractional bits.
///
/// Written by [`calibrate_rtc_slow_clock`] during clock initialization.
pub(crate) fn rtc_slow_cal_period() -> u32 {
    let reg = cfg_select! {
        esp32s31 => LP_AON::regs().lp_store(1),
        esp32p4 => LP_AON::regs().lp_store1(),
        _ => LP_AON::regs().store1(),
    };

    reg.read().bits()
}

/// Converts RTC slow clock ticks to microseconds using the calibrated period.
#[cfg(lp_timer_driver_supported)]
pub(crate) fn rtc_ticks_to_us(ticks: u64) -> u64 {
    let period = rtc_slow_cal_period() as u64;

    // The LP timer is a 48-bit counter running from RTC_SLOW_CLK.
    // `period` is a fixed point number with 19 fractional bits, it may be a 24-bit value if
    // RTC_SLOW_CLK is as low as 32768 Hz. Just multiplying the two may cause an overflow on 64
    // bits. We use a calculation that prevents overflow unconditionally because the counter reaches
    // 2^19 pretty quickly. We could use a larger mask (up to 40 bits), but that would make the
    // calculation slower and more complex for perhaps too little benefit.

    const MASK: u64 = (1 << RtcClock::CAL_FRACT) - 1;
    let upper = (ticks & !MASK) >> RtcClock::CAL_FRACT;
    let lower = ticks & MASK;

    upper * period + ((lower * period) >> RtcClock::CAL_FRACT)
}

/// Converts microseconds to RTC slow clock ticks using the calibrated period.
pub(crate) fn us_to_rtc_ticks(time_in_us: u64) -> u64 {
    let period = rtc_slow_cal_period() as u64;

    if time_in_us > (u64::MAX >> RtcClock::CAL_FRACT) {
        ((time_in_us / period) << RtcClock::CAL_FRACT)
            + ((time_in_us % period) << RtcClock::CAL_FRACT) / period
    } else {
        (time_in_us << RtcClock::CAL_FRACT) / period
    }
}
