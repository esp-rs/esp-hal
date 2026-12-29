use esp_sync::RawMutex;

use super::Config;
#[cfg(esp32s2)]
use crate::peripherals::RTC_IO;
use crate::{
    gpio::{AnalogPin, TouchPin},
    peripherals::{LPWR, SENS},
    private::Internal,
};

/// Protects the selection of pads, which all pads share.
static PADS_LOCK: RawMutex = RawMutex::new();

pub(super) fn init() {
    let rtccntl = LPWR::regs();

    // These registers keep their values across a chip reset, so a previous
    // program may have left a measurement running.
    stop_fsm();
    rtccntl
        .touch_ctrl2()
        .modify(|_, w| w.touch_reset().set_bit());
    rtccntl
        .touch_ctrl2()
        .modify(|_, w| w.touch_reset().clear_bit());

    rtccntl.touch_ctrl2().modify(|_, w| unsafe {
        // Longest time for the sensor supply to settle.
        w.touch_xpd_wait().bits(0xff);
        // Charge the pad between 0.5 V and 2.2 V: 2.7 V less 0.5 V attenuation.
        w.touch_drefh().bits(3);
        w.touch_drefl().bits(0);
        w.touch_drange().bits(2);
        // Keep the bias the same in sleep and active mode.
        w.touch_dbias().set_bit();
        // Start measurements by timer, not by software.
        w.touch_start_force().clear_bit()
    });
    // At the reset value, the scan stops at a measurement that takes more than
    // 0x3f_ffff clock cycles, for example a touch with many charge cycles.
    rtccntl
        .touch_timeout_ctrl()
        .modify(|_, w| w.touch_timeout_en().clear_bit());

    // No pads until `add_pad` adds them.
    select_pads(0);
    // Select the raw measurement.
    SENS::regs().sar_touch_conf().modify(|_, w| {
        cfg_select! {
            esp32s2 => unsafe { w.touch_data_sel().bits(0) },
            _ => w.sar_touch_data_sel().raw(),
        }
    });
}

pub(super) fn apply_config(config: &Config) {
    LPWR::regs().touch_ctrl1().write(|w| unsafe {
        // The hardware never ends a measurement with `u16::MAX` cycles.
        w.touch_meas_num()
            .bits(config.charge_cycles.min(u16::MAX - 1));
        w.touch_sleep_cycles().bits(config.sleep_cycles)
    });
}

pub(super) fn add_pad(touch_nr: u8) {
    PADS_LOCK.lock(|| {
        stop_fsm();
        LPWR::regs()
            .touch_ctrl2()
            .modify(|_, w| w.touch_clkgate_en().set_bit());

        set_charge_current(touch_nr);
        select_pads(selected_pads() | (1 << touch_nr));
        SENS::regs().sar_touch_chn_st().write(|w| unsafe {
            cfg_select! {
                esp32s2 => w.touch_channel_clr().bits(1 << touch_nr),
                _ => w.sar_touch_channel_clr().bits(1 << touch_nr),
            }
        });

        clear_scan_done();
        start_fsm();
    });

    // After a restart, the scan continues at the pad where it stopped and skips the pads
    // before that pad. `try_read` uses the flag to tell when all pads have a measurement, so
    // clear the flag again at the end of this scan.
    while !scan_ended() {}
    clear_scan_done();
}

pub(super) fn remove_pad(touch_nr: u8) {
    PADS_LOCK.lock(|| {
        stop_fsm();

        let pads = selected_pads() & !(1 << touch_nr);
        select_pads(pads);

        if pads == 0 {
            LPWR::regs()
                .touch_ctrl2()
                .modify(|_, w| w.touch_clkgate_en().clear_bit());
        } else {
            start_fsm();
        }
    });
}

/// Leaves the peripheral idle.
///
/// Skips waterproof / denoise / proximity / sleep-channel
/// cleanup: this driver never enables those.
pub(super) fn deinit() {
    const TOUCH_PAD_BIT_MASK_ALL: u16 = 0x7fff;

    PADS_LOCK.lock(|| {
        let rtccntl = LPWR::regs();
        let sens = SENS::regs();

        // `touch_ll_reset_benchmark` needs the clock gate on.
        rtccntl
            .touch_ctrl2()
            .modify(|_, w| w.touch_clkgate_en().set_bit());
        sens.sar_touch_chn_st().write(|w| unsafe {
            cfg_select! {
                esp32s2 => w.touch_channel_clr().bits(TOUCH_PAD_BIT_MASK_ALL),
                _ => w.sar_touch_channel_clr().bits(TOUCH_PAD_BIT_MASK_ALL),
            }
        });
        // touch_ll_sleep_reset_benchmark
        rtccntl
            .touch_approach()
            .modify(|_, w| w.touch_slp_channel_clr().set_bit());

        stop_fsm();
        // touch_ll_clkgate(false)
        rtccntl
            .touch_ctrl2()
            .modify(|_, w| w.touch_clkgate_en().clear_bit());
        // touch_ll_clear_channel_mask(ALL)
        select_pads(0);
        // touch_ll_clear_trigger_status_mask
        sens.sar_touch_conf().modify(|_, w| {
            cfg_select! {
                esp32s2 => w.touch_status_clr().set_bit(),
                _ => w.sar_touch_status_clr().set_bit(),
            }
        });
        // touch_ll_intr_disable / clear (TOUCH_PAD_INTR_MASK_ALL)
        rtccntl.int_ena().modify(|_, w| {
            w.touch_done().clear_bit();
            w.touch_active().clear_bit();
            w.touch_inactive().clear_bit();
            w.touch_scan_done().clear_bit();
            w.touch_timeout().clear_bit()
        });
        rtccntl.int_clr().write(|w| {
            w.touch_done().clear_bit_by_one();
            w.touch_active().clear_bit_by_one();
            w.touch_inactive().clear_bit_by_one();
            w.touch_scan_done().clear_bit_by_one();
            w.touch_timeout().clear_bit_by_one()
        });
        // touch_ll_timeout_disable
        rtccntl
            .touch_timeout_ctrl()
            .modify(|_, w| w.touch_timeout_en().clear_bit());
        // touch_ll_reset
        rtccntl
            .touch_ctrl2()
            .modify(|_, w| w.touch_reset().clear_bit());
        rtccntl
            .touch_ctrl2()
            .modify(|_, w| w.touch_reset().set_bit());
        rtccntl
            .touch_ctrl2()
            .modify(|_, w| w.touch_reset().clear_bit());
    });
}

pub(super) fn try_read(touch_nr: u8) -> Option<u32> {
    LPWR::regs()
        .int_raw()
        .read()
        .touch_scan_done()
        .bit_is_set()
        .then(|| {
            SENS::regs()
                .sar_touch_status(touch_nr as usize - 1)
                .read()
                .data()
                .bits()
        })
}

for_each_analog_function! {
    (($ch_name:ident, TOUCHn, $touch_nr:literal), $gpio:ident) => {
        impl TouchPin for $crate::peripherals::$gpio<'_> {
            fn set_touch(&self, _: Internal) {
                self.set_analog(Internal);
            }

            fn touch_nr(&self, _: Internal) -> u8 {
                $touch_nr
            }
        }
    };
}

/// Sets the charge current of a pad to its maximum.
fn set_charge_current(touch_nr: u8) {
    const MAX_CURRENT: u8 = 7;

    cfg_select! {
        esp32s2 => {
            RTC_IO::regs()
                .touch_pad(touch_nr as usize)
                .modify(|_, w| unsafe { w.dac().bits(MAX_CURRENT) });
        }
        _ => {
            // At the reset value of 0 the pad is not charged.
            let current = u32::from(MAX_CURRENT);
            let rtccntl = LPWR::regs();
            // Each register holds 3-bit fields, from the top down.
            if touch_nr < 10 {
                let shift = 29 - 3 * touch_nr;
                rtccntl
                    .touch_dac()
                    .modify(|r, w| unsafe { w.bits(r.bits() | (current << shift)) });
            } else {
                let shift = 29 - 3 * (touch_nr - 10);
                rtccntl
                    .touch_dac1()
                    .modify(|r, w| unsafe { w.bits(r.bits() | (current << shift)) });
            }
        }
    }
}

fn selected_pads() -> u16 {
    LPWR::regs()
        .touch_scan_ctrl()
        .read()
        .touch_scan_pad_map()
        .bits()
}

/// Selects the pads to scan. The selection must not change during a scan.
fn select_pads(pads: u16) {
    LPWR::regs()
        .touch_scan_ctrl()
        .modify(|_, w| unsafe { w.touch_scan_pad_map().bits(pads) });
    SENS::regs().sar_touch_conf().modify(|_, w| unsafe {
        cfg_select! {
            esp32s2 => w.touch_outen().bits(pads),
            _ => w.sar_touch_outen().bits(pads),
        }
    });
}

fn clear_scan_done() {
    LPWR::regs()
        .int_clr()
        .write(|w| w.touch_scan_done().clear_bit_by_one());
}

/// Returns whether the scan-done flag is set and the scan has ended.
fn scan_ended() -> bool {
    let scan_done = LPWR::regs().int_raw().read().touch_scan_done().bit_is_set();

    // If pad 14 is selected, the flag is also set at the end of the pad before pad 14. Only the
    // end of the measurement of pad 14 ends the scan. After the scan in `add_pad`, pad 14
    // has a measurement, so `try_read` can use the early flag.
    // See <https://github.com/espressif/esp-idf/blob/63cfb033de58a1436ca6311704ac0d6b4269fe99/components/esp_driver_touch_sens/hw_ver2/touch_version_specific.c#L124-L136>.
    #[cfg(esp32s2)]
    if scan_done && selected_pads() & (1 << 14) != 0 {
        let sens = SENS::regs();
        // Read the pad before the done bit, so that the done bit of an earlier pad never pairs
        // with pad 14.
        return sens.sar_touch_scan_status().read().touch_scan_curr().bits() == 14
            && sens
                .sar_touch_chn_st()
                .read()
                .touch_meas_done()
                .bit_is_set();
    }

    scan_done
}

fn start_fsm() {
    force_measurement_done();
    LPWR::regs()
        .touch_ctrl2()
        .modify(|_, w| w.touch_slp_timer_en().set_bit());
}

fn stop_fsm() {
    LPWR::regs().touch_ctrl2().modify(|_, w| {
        w.touch_start_en().clear_bit();
        w.touch_slp_timer_en().clear_bit()
    });
    force_measurement_done();
}

/// Ends the current measurement. The timer waits for the end of a measurement
/// before it starts the next one.
fn force_measurement_done() {
    let touch_ctrl2 = LPWR::regs().touch_ctrl2();
    touch_ctrl2.modify(|_, w| unsafe { w.touch_timer_force_done().bits(3) });
    touch_ctrl2.modify(|_, w| unsafe { w.touch_timer_force_done().bits(0) });
}
