#[embedded_test::tests(default_timeout = 3)]
mod tests {
    use esp_hal::{
        Config,
        delay::Delay,
        rtc_cntl::{Rtc, RwdtStage},
        time::Duration,
    };
    #[cfg(timergroup_driver_supported)]
    use esp_hal::{
        clock::CpuClock,
        timer::timg::{MwdtStage, MwdtStageAction, TimerGroup},
    };

    #[test]
    #[cfg(timergroup_timg0)]
    fn test_feeding_timg0_wdt() {
        let p = esp_hal::init(Config::default());
        hil_test::init_logger!(p);

        let timg0 = TimerGroup::new(p.TIMG0);
        let mut wdt0 = timg0.wdt;

        wdt0.set_timeout(MwdtStage::Stage0, Duration::from_millis(500));
        wdt0.enable();

        let delay = Delay::new();

        // Loop for more than the timeout of the watchdog.
        for _ in 0..6 {
            wdt0.feed();
            delay.delay(Duration::from_millis(100));
        }
        // Disable the watchdog, to prevent accidentally resetting the MCU while the host is setting
        // up the next test.
        wdt0.disable();
    }

    #[test]
    #[cfg(timergroup_timg0)]
    fn test_wdt0_uses_prescaler() {
        let p = esp_hal::init(Config::default());
        hil_test::init_logger!(p);

        let timg0 = TimerGroup::new(p.TIMG0);
        let mut wdt0 = timg0.wdt;

        // multiplied by 80 (for the default clock source), then taking the 32 lower bits this is
        // 0x40
        wdt0.set_timeout(MwdtStage::Stage0, Duration::from_millis(53_687_092));
        wdt0.enable();

        let delay = Delay::new();
        delay.delay(Duration::from_millis(250));

        // Disable the watchdog, to prevent accidentally resetting the MCU while the host is setting
        // up the next test.
        wdt0.disable();
    }

    #[test]
    #[cfg(timergroup_timg0)]
    fn test_wdt0_timeout_keeps_other_stages() {
        let p = esp_hal::init(Config::default());
        hil_test::init_logger!(p);

        let timg0 = TimerGroup::new(p.TIMG0);
        let mut wdt0 = timg0.wdt;

        let stage0_ticks = || {
            let regs = esp_hal::peripherals::TIMG0::regs();
            let prescaler = regs.wdtconfig1().read().wdt_clk_prescale().bits() as u64;
            regs.wdtconfig(0).read().hold().bits() as u64 * prescaler
        };

        wdt0.set_timeout(MwdtStage::Stage0, Duration::from_millis(500));
        let configured = stage0_ticks();

        // This timeout needs a prescaler above 1 with every WDT clock source.
        wdt0.set_timeout(MwdtStage::Stage1, Duration::from_secs(1_000));

        let after = stage0_ticks();
        assert!(
            after.abs_diff(configured) * 1_000 < configured,
            "stage 0 timeout changed from {configured} to {after} ticks"
        );
    }

    #[test]
    #[cfg(timergroup_timg1)]
    fn test_feeding_timg1_wdt() {
        let p = esp_hal::init(Config::default());
        hil_test::init_logger!(p);

        let timg1 = TimerGroup::new(p.TIMG1);
        let mut wdt1 = timg1.wdt;

        wdt1.set_timeout(MwdtStage::Stage0, Duration::from_millis(500));
        wdt1.enable();

        let delay = Delay::new();

        // Loop for more than the timeout of the watchdog.
        for _ in 0..6 {
            wdt1.feed();
            delay.delay(Duration::from_millis(100));
        }
        // Disable the watchdog, to prevent accidentally resetting the MCU while the host is setting
        // up the next test.
        wdt1.disable();
    }

    #[test]
    #[cfg(timergroup_timg0)]
    fn test_feeding_timg0_wdt_max_clock() {
        let p = esp_hal::init(Config::default().with_cpu_clock(CpuClock::max()));
        hil_test::init_logger!(p);

        let timg0 = TimerGroup::new(p.TIMG0);
        let mut wdt0 = timg0.wdt;

        wdt0.set_timeout(MwdtStage::Stage0, Duration::from_millis(500));
        wdt0.enable();

        let delay = Delay::new();

        // Loop for more than the timeout of the watchdog.
        for _ in 0..6 {
            wdt0.feed();
            delay.delay(Duration::from_millis(100));
        }
        // Disable the watchdog, to prevent accidentally resetting the MCU while the host is setting
        // up the next test.
        wdt0.disable();
    }

    #[test]
    fn test_feeding_rtc_wdt() {
        let p = esp_hal::init(Config::default());
        hil_test::init_logger!(p);

        let mut rtc = Rtc::new(p.RTC_TIMER);

        rtc.rwdt
            .set_timeout(RwdtStage::Stage0, Duration::from_millis(500));
        rtc.rwdt.enable();

        let delay = Delay::new();

        // Loop for more than the timeout of the watchdog.
        for _ in 0..6 {
            rtc.rwdt.feed();
            delay.delay(Duration::from_millis(100));
        }
        // Disable the watchdog, to prevent accidentally resetting the MCU while the host is setting
        // up the next test.
        rtc.rwdt.disable();
    }

    #[test]
    fn test_init_disables_watchdogs() {
        let peripherals = esp_hal::init(Config::default());
        hil_test::init_logger!(peripherals);

        let delay = Delay::new();
        delay.delay(Duration::from_millis(1000));
    }

    #[test]
    fn test_rom_delay_matches_cpu_clock() {
        let peripherals =
            esp_hal::init(Config::default().with_cpu_clock(esp_hal::clock::CpuClock::max()));
        hil_test::init_logger!(peripherals);

        let start = esp_hal::time::Instant::now();
        esp_hal::rom::ets_delay_us(1000);
        let elapsed = start.elapsed().as_micros();
        assert!((900..=1200).contains(&elapsed), "elapsed: {elapsed} us");
    }

    #[test]
    #[cfg(timergroup_timg0)]
    fn test_timg0_wdt_timeout_is_applied() {
        let p = esp_hal::init(Config::default());
        hil_test::init_logger!(p);

        let timg0 = TimerGroup::new(p.TIMG0);
        let mut wdt0 = timg0.wdt;

        wdt0.set_timeout(MwdtStage::Stage0, Duration::from_secs(2));
        wdt0.enable();

        let delay = Delay::new();

        // Outliving the default hold proves the requested timeout is applied.
        delay.delay(Duration::from_millis(1_500));

        // Disable the watchdog, to prevent accidentally resetting the MCU while the host is setting
        // up the next test.
        wdt0.disable();
    }

    #[test]
    #[cfg(timergroup_timg0)]
    fn test_timg0_wdt_stage_action_is_applied() {
        let p = esp_hal::init(Config::default());
        hil_test::init_logger!(p);

        let timg0 = TimerGroup::new(p.TIMG0);
        let mut wdt0 = timg0.wdt;

        wdt0.set_timeout(MwdtStage::Stage0, Duration::from_secs(1));
        wdt0.enable();
        wdt0.set_stage_action(MwdtStage::Stage0, MwdtStageAction::Off);

        let delay = Delay::new();

        // Stage 0 is off - outliving the hold proves the stage action is applied.
        delay.delay(Duration::from_millis(1_500));

        // Disable the watchdog, to prevent accidentally resetting the MCU while the host is setting
        // up the next test.
        wdt0.disable();
    }

    #[test]
    #[cfg(timergroup_timg0)]
    fn test_timg0_wdt_disable_is_applied() {
        let p = esp_hal::init(Config::default());
        hil_test::init_logger!(p);

        let timg0 = TimerGroup::new(p.TIMG0);
        let mut wdt0 = timg0.wdt;

        wdt0.set_timeout(MwdtStage::Stage0, Duration::from_secs(1));
        wdt0.enable();

        let delay = Delay::new();
        delay.delay(Duration::from_millis(50));

        wdt0.disable();

        // Outliving the hold after disabling (and not feeding) proves disable is applied.
        delay.delay(Duration::from_millis(1_500));
    }
}
