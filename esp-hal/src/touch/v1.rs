use super::{Config, ThresholdMode};
use crate::peripherals::{Interrupt, LPWR, SENS};

pub(super) fn init() {
    let rtccntl = LPWR::regs();
    let sens = SENS::regs();

    // stop touch fsm
    rtccntl
        .state0()
        .write(|w| w.touch_slp_timer_en().clear_bit());
    // Disable touch interrupt
    rtccntl.int_ena().write(|w| w.touch().clear_bit());
    // Clear pending interrupts
    rtccntl.int_clr().write(|w| w.touch().bit(true));

    // Disable all interrupts and touch pads
    sens.sar_touch_enable().write(|w| unsafe {
        w.touch_pad_outen1()
            .bits(0b0)
            .touch_pad_outen2()
            .bits(0b0)
            .touch_pad_worken()
            .bits(0b0)
    });
}

/// Deinitializes the touch peripheral.
pub(super) fn deinit() {
    // touch_ll_stop_fsm
    LPWR::regs()
        .state0()
        .write(|w| w.touch_slp_timer_en().clear_bit());
    // touch_ll_clear_trigger_status_mask
    SENS::regs()
        .sar_touch_ctrl2()
        .write(|w| w.touch_meas_en_clr().set_bit());
    // touch_ll_intr_disable
    LPWR::regs().int_ena().write(|w| w.touch().clear_bit());
    disable_interrupt();
}

pub(super) fn apply_config(config: &Config) {
    let sens = SENS::regs();

    sens.sar_touch_ctrl1().write(|w| unsafe {
        w.touch_out_sel()
            .bit(config.threshold_mode == ThresholdMode::GreaterThan)
            // Interrupt only on set 1
            .touch_out_1en()
            .set_bit()
            .touch_meas_delay()
            .bits(config.measurement_duration)
            // TODO Chip Specific
            .touch_xpd_wait()
            .bits(0xff)
    });

    sens.sar_touch_ctrl2().write(|w| unsafe {
        w
            // Reset existing touch measurements
            .touch_meas_en_clr()
            .set_bit()
            .touch_sleep_cycles()
            .bits(config.sleep_cycles)
            // Configure FSM for timer mode
            .touch_start_fsm_en()
            .set_bit()
            .touch_start_force()
            .clear_bit()
    });

    // start touch fsm
    LPWR::regs()
        .state0()
        .write(|w| w.touch_slp_timer_en().set_bit());
}

/// `TouchPin::set_touch` enables the pad.
pub(super) fn add_pad(_touch_nr: u8) {}

pub(super) fn remove_pad(touch_nr: u8) {
    unlisten(touch_nr);
    SENS::regs().sar_touch_enable().modify(|r, w| unsafe {
        w.touch_pad_worken()
            .bits(r.touch_pad_worken().bits() & !(1 << touch_nr))
    });
}

pub(super) fn try_read(touch_nr: u8) -> Option<u32> {
    let sens = SENS::regs();
    sens.sar_touch_ctrl2()
        .read()
        .touch_meas_done()
        .bit_is_set()
        .then(|| {
            // Each register holds the readings of two pads.
            let out = sens.sar_touch_out(touch_nr as usize / 2).read();
            let value = if touch_nr.is_multiple_of(2) {
                out.touch_meas_out0().bits()
            } else {
                out.touch_meas_out1().bits()
            };
            u32::from(value)
        })
}

fn set_threshold(touch_nr: u8, threshold: u16) {
    // Each register holds the thresholds of two pads.
    SENS::regs()
        .sar_touch_thres(touch_nr as usize / 2)
        .modify(|_, w| unsafe {
            if touch_nr.is_multiple_of(2) {
                w.touch_out_th0().bits(threshold)
            } else {
                w.touch_out_th1().bits(threshold)
            }
        });
}

pub(super) fn listen(touch_nr: u8, threshold: u16) {
    set_threshold(touch_nr, threshold);
    enable_interrupt(touch_nr);
}

fn enable_interrupt(touch_nr: u8) {
    // enable touch interrupts
    LPWR::regs().int_ena().write(|w| w.touch().set_bit());

    SENS::regs().sar_touch_enable().modify(|r, w| unsafe {
        w.touch_pad_outen1()
            .bits(r.touch_pad_outen1().bits() | (1 << touch_nr))
    });
}

pub(super) fn unlisten(touch_nr: u8) {
    SENS::regs().sar_touch_enable().modify(|r, w| unsafe {
        w.touch_pad_outen1()
            .bits(r.touch_pad_outen1().bits() & !(1 << touch_nr))
    });
    if SENS::regs()
        .sar_touch_enable()
        .read()
        .touch_pad_outen1()
        .bits()
        == 0
    {
        LPWR::regs().int_ena().write(|w| w.touch().clear_bit());
    }
}

fn unlisten_all() {
    SENS::regs()
        .sar_touch_enable()
        .modify(|_, w| unsafe { w.touch_pad_outen1().bits(0) });
    LPWR::regs().int_ena().write(|w| w.touch().clear_bit());
}

pub(super) fn clear_interrupt() {
    LPWR::regs()
        .int_clr()
        .write(|w| w.touch().clear_bit_by_one());
    SENS::regs()
        .sar_touch_ctrl2()
        .write(|w| w.touch_meas_en_clr().set_bit());
}

fn pins_touched() -> u16 {
    // Only god knows, why the "interrupt flag" register is called "meas_en" on this
    // chip...
    SENS::regs().sar_touch_ctrl2().read().touch_meas_en().bits()
}

pub(super) fn is_interrupt_set(touch_nr: u8) -> bool {
    pins_touched() & (1 << touch_nr) != 0
}

pub(super) fn bind_interrupt_handler() {
    for core in crate::system::Cpu::other() {
        crate::interrupt::disable(core, Interrupt::RTC_CORE);
    }
    crate::interrupt::bind_handler(Interrupt::RTC_CORE, asynch::handle_touch_interrupt);
}

pub(super) fn disable_interrupt() {
    for core in crate::system::Cpu::all() {
        crate::interrupt::disable(core, Interrupt::RTC_CORE);
    }
}

pub(super) async fn wait_for_touch(touch_nr: u8, threshold: u16) {
    set_threshold(touch_nr, threshold);
    enable_interrupt(touch_nr);
    asynch::TouchFuture::new(touch_nr).await;
}

mod asynch {
    use core::{
        sync::atomic::{AtomicU16, Ordering},
        task::{Context, Poll},
    };

    use super::*;
    use crate::{asynch::AtomicWaker, handler, ram};

    const NUM_TOUCH_PINS: usize = 10;

    static TOUCH_WAKERS: [AtomicWaker; NUM_TOUCH_PINS] =
        [const { AtomicWaker::new() }; NUM_TOUCH_PINS];

    // Helper variable to store which pins need handling.
    static TOUCHED_PINS: AtomicU16 = AtomicU16::new(0);

    #[must_use = "futures do nothing unless you `.await` or poll them"]
    pub(super) struct TouchFuture {
        touch_nr: u8,
    }

    impl TouchFuture {
        pub(super) fn new(touch_nr: u8) -> Self {
            Self { touch_nr }
        }
    }

    impl core::future::Future for TouchFuture {
        type Output = ();

        fn poll(self: core::pin::Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
            TOUCH_WAKERS[self.touch_nr as usize].register(cx.waker());

            let pins = TOUCHED_PINS.load(Ordering::Acquire);

            if pins & (1 << self.touch_nr) != 0 {
                // clear the pin to signal that this pin was handled.
                TOUCHED_PINS.fetch_and(!(1 << self.touch_nr), Ordering::Release);
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        }
    }

    #[handler]
    #[ram]
    pub(super) fn handle_touch_interrupt() {
        let touch_pads = pins_touched();
        for (i, waker) in TOUCH_WAKERS.iter().enumerate() {
            if touch_pads & (1 << i) != 0 {
                waker.wake();
            }
        }
        TOUCHED_PINS.store(touch_pads, Ordering::Relaxed);
        clear_interrupt();
        unlisten_all();
    }
}
