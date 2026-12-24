use esp_sync::RawMutex;

use super::{Config, ThresholdMode};
use crate::peripherals::{Interrupt, LPWR, SENS};

/// Protects the pad and interrupt enable bits, which the interrupt handler also changes.
static LOCK: RawMutex = RawMutex::new();

pub(super) fn init() {
    let rtccntl = LPWR::regs();
    let sens = SENS::regs();

    // stop touch fsm
    rtccntl
        .state0()
        .modify(|_, w| w.touch_slp_timer_en().clear_bit());
    LOCK.lock(|| {
        // Disable touch interrupt
        rtccntl.int_ena().modify(|_, w| w.touch().clear_bit());
        // Clear pending interrupts
        rtccntl.int_clr().write(|w| w.touch().bit(true));

        // Disable all interrupts and touch pads
        sens.sar_touch_enable().modify(|_, w| unsafe {
            w.touch_pad_outen1()
                .bits(0b0)
                .touch_pad_outen2()
                .bits(0b0)
                .touch_pad_worken()
                .bits(0b0)
        });
    });
}

pub(super) fn deinit() {
    // touch_ll_stop_fsm
    LPWR::regs()
        .state0()
        .modify(|_, w| w.touch_slp_timer_en().clear_bit());
    // touch_ll_clear_trigger_status_mask
    SENS::regs()
        .sar_touch_ctrl2()
        .modify(|_, w| w.touch_meas_en_clr().set_bit());
    // touch_ll_intr_disable
    LPWR::regs().int_ena().modify(|_, w| w.touch().clear_bit());
}

pub(super) fn apply_config(config: &Config) {
    let sens = SENS::regs();

    sens.sar_touch_ctrl1().modify(|_, w| unsafe {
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

    sens.sar_touch_ctrl2().modify(|_, w| unsafe {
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
        .modify(|_, w| w.touch_slp_timer_en().set_bit());
}

fn measurement_done() -> bool {
    SENS::regs()
        .sar_touch_ctrl2()
        .read()
        .touch_meas_done()
        .bit_is_set()
}

pub(super) fn add_pad(touch_nr: u8) {
    LOCK.lock(|| {
        SENS::regs().sar_touch_enable().modify(|r, w| unsafe {
            w.touch_pad_worken()
                .bits(r.touch_pad_worken().bits() | (1 << touch_nr))
        })
    });

    // The flag stays set from the last measurement, which may be from before the pad and the
    // configuration.
    // A running measurement started before this call, so let it end.
    while !measurement_done() {}
    // Wait for the next measurement to start.
    while measurement_done() {}
    // Wait for that measurement to end.
    while !measurement_done() {}
}

pub(super) fn remove_pad(touch_nr: u8) {
    LOCK.lock(|| {
        set_listening(1 << touch_nr, false);
        SENS::regs().sar_touch_enable().modify(|r, w| unsafe {
            w.touch_pad_worken()
                .bits(r.touch_pad_worken().bits() & !(1 << touch_nr))
        });
    });
}

pub(super) fn try_read(touch_nr: u8) -> Option<u32> {
    measurement_done().then(|| {
        // Each register holds the readings of two pads.
        let out = SENS::regs().sar_touch_out(touch_nr as usize / 2).read();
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

fn listening_pads() -> u16 {
    SENS::regs()
        .sar_touch_enable()
        .read()
        .touch_pad_outen1()
        .bits()
}

/// Adds or removes `pads` from the pads that raise the touch interrupt. The caller holds
/// [`LOCK`].
fn set_listening(pads: u16, listen: bool) {
    SENS::regs().sar_touch_enable().modify(|r, w| unsafe {
        let listening = r.touch_pad_outen1().bits();
        w.touch_pad_outen1().bits(if listen {
            listening | pads
        } else {
            listening & !pads
        })
    });
    let any = listening_pads() != 0;
    LPWR::regs().int_ena().modify(|_, w| w.touch().bit(any));
}

pub(super) fn listen(touch_nr: u8, threshold: u16) {
    LOCK.lock(|| {
        set_threshold(touch_nr, threshold);
        set_listening(1 << touch_nr, true);
    });
}

pub(super) fn unlisten(touch_nr: u8) {
    LOCK.lock(|| set_listening(1 << touch_nr, false));
}

pub(super) fn clear_interrupt() {
    LPWR::regs()
        .int_clr()
        .write(|w| w.touch().clear_bit_by_one());
    SENS::regs()
        .sar_touch_ctrl2()
        .modify(|_, w| w.touch_meas_en_clr().set_bit());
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
    let mask = 1 << touch_nr;
    let already_touched = LOCK.lock(|| {
        // A dropped future can leave its pad marked as touched.
        asynch::clear_touched(mask);
        set_threshold(touch_nr, threshold);
        // `clear_interrupt` resets `touch_meas_en` for all pads at once, so harvest any other
        // listening pads that were already touched before clearing.
        let already_touched = pins_touched() & (listening_pads() & !mask);
        set_listening(already_touched, false);
        clear_interrupt();
        asynch::mark_touched(already_touched);
        set_listening(mask, true);
        already_touched
    });
    let touched = asynch::TouchFuture::new(touch_nr);
    asynch::wake_touched(already_touched);
    touched.await;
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

    /// The pads that were touched since their [`TouchFuture`] was created.
    static TOUCHED_PINS: AtomicU16 = AtomicU16::new(0);

    pub(super) fn clear_touched(pads: u16) {
        TOUCHED_PINS.fetch_and(!pads, Ordering::Release);
    }

    #[inline(always)]
    pub(super) fn mark_touched(pads: u16) {
        if pads != 0 {
            TOUCHED_PINS.fetch_or(pads, Ordering::Release);
        }
    }

    #[must_use = "futures do nothing unless you `.await` or poll them"]
    pub(super) struct TouchFuture {
        touch_nr: u8,
    }

    impl TouchFuture {
        pub(super) fn new(touch_nr: u8) -> Self {
            Self { touch_nr }
        }
    }

    impl Drop for TouchFuture {
        fn drop(&mut self) {
            unlisten(self.touch_nr);
        }
    }

    impl core::future::Future for TouchFuture {
        type Output = ();

        fn poll(self: core::pin::Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
            TOUCH_WAKERS[self.touch_nr as usize].register(cx.waker());

            let pins = TOUCHED_PINS.load(Ordering::Acquire);

            if pins & (1 << self.touch_nr) != 0 {
                // clear the pin to signal that this pin was handled.
                clear_touched(1 << self.touch_nr);
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        }
    }

    #[ram]
    pub(super) fn wake_touched(touched: u16) {
        if touched == 0 {
            return;
        }

        for (i, waker) in TOUCH_WAKERS.iter().enumerate() {
            if touched & (1 << i) != 0 {
                waker.wake();
            }
        }
    }

    #[handler]
    #[ram]
    pub(super) fn handle_touch_interrupt() {
        // Touched pads stop listening, so that they do not raise the interrupt again. Other pads
        // keep listening, also if the interrupt was pending from before they listened.
        let touched = LOCK.lock(|| {
            let touched = pins_touched() & listening_pads();
            set_listening(touched, false);
            clear_interrupt();
            mark_touched(touched);
            touched
        });

        wake_touched(touched);
    }
}
