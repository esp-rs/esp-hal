//! ETM Tests
//! Interrupt Tests
//!     "Disabled" for now - see https://github.com/esp-rs/esp-hal/pull/1635#issuecomment-2137405251
//! LEDC Tests
//! MCPWM Tests
//! PCNT Tests
//! RNG Tests
//! SDMMC Tests
//! System Timer Tests
//! TWAI Tests
//! Debug Assist Tests
//! Temperature Sensor Tests
//! Touch Sensor Tests
//% CHIP_FILTER: gpio_driver_supported
//% FEATURES: unstable embassy

#![no_std]
#![no_main]

use hil_test as _;

#[cfg(touch_driver_supported)]
#[embedded_test::tests(default_timeout = 3)]
mod touch {
    use esp_hal::{
        delay::Delay,
        gpio::{Input, InputConfig, Pull},
        peripherals::Peripherals,
        touch::{Config, Touch},
    };
    use hil_test::assert;

    /// Returns a configuration whose readings are proportional to `scale`.
    #[cfg(touch_version = "1")]
    fn config(scale: u16) -> Config {
        Config::default().with_measurement_duration(0x1000 * scale)
    }

    /// Returns a configuration whose readings are proportional to `scale`.
    #[cfg(touch_version = "2")]
    fn config(scale: u16) -> Config {
        Config::default().with_charge_cycles(500 * scale)
    }

    #[init]
    fn init() -> Peripherals {
        esp_hal::init(esp_hal::Config::default())
    }

    #[test]
    fn reading_is_proportional_to_the_configuration(mut p: Peripherals) {
        let (mut pin, other_pin) = hil_test::common_test_pins!(p);
        // The boards connect the two pins. On the ESP32, the other pin has a pull-down after
        // reset, which stops the measurement.
        let _other_pin = Input::new(other_pin, InputConfig::default().with_pull(Pull::None));

        let mut read = |scale| {
            let touch = Touch::new(p.TOUCH.reborrow(), config(scale)).unwrap();
            touch.pad(pin.reborrow()).read()
        };

        let short = read(1);
        let long = read(2);

        assert!(short > 0);
        assert!((long * 10 / short).abs_diff(20) <= 2);
    }

    #[cfg(touch_version = "1")]
    #[test]
    fn first_reading_is_from_the_new_configuration(p: Peripherals) {
        // The ESP32 board has no free second touch pin, so this test uses one pad.
        let (mut pin, other_pin) = hil_test::common_test_pins!(p);
        let _other_pin = Input::new(other_pin, InputConfig::default().with_pull(Pull::None));
        let mut touch = Touch::new(p.TOUCH, Config::default()).unwrap();

        // A reading from the previous configuration differs by a factor of 2.
        for scale in [1, 2, 1, 2] {
            touch.apply_config(&config(scale)).unwrap();
            let mut pad = touch.pad(pin.reborrow());

            let first = pad.read();
            Delay::new().delay_millis(50);
            let settled = pad.read();

            assert!(first.abs_diff(settled) * 10 < settled);
        }
    }

    #[cfg(touch_version = "2")]
    #[test]
    fn first_reading_is_from_the_new_configuration(mut p: Peripherals) {
        let (mut pin, _) = hil_test::common_test_pins!(p);
        let mut touch = Touch::new(p.TOUCH, Config::default()).unwrap();

        // A reading from the previous configuration differs by a factor of 2.
        for (scale, low_pad_first) in [(1, true), (2, true), (1, false), (2, false)] {
            touch.apply_config(&config(scale)).unwrap();
            // On the ESP32-S2, the scan-done flag also rises before pad 14, the last pad.
            // A restarted scan continues at the pad where it stopped, which skips a new lower pad.
            let (mut low_pad, mut high_pad) = if low_pad_first {
                let low_pad = touch.pad(pin.reborrow());
                (low_pad, touch.pad(p.GPIO14.reborrow()))
            } else {
                let high_pad = touch.pad(p.GPIO14.reborrow());
                (touch.pad(pin.reborrow()), high_pad)
            };

            let first = [low_pad.read(), high_pad.read()];
            Delay::new().delay_millis(20);
            let settled = [low_pad.read(), high_pad.read()];

            for (first, settled) in first.into_iter().zip(settled) {
                assert!(first.abs_diff(settled) * 10 < settled);
            }
        }
    }

    #[cfg(touch_version = "1")]
    #[test]
    fn interrupt_follows_the_threshold(p: Peripherals) {
        let (pin, other_pin) = hil_test::common_test_pins!(p);
        // Same as above: the connected pin must not keep a pull-down after reset.
        let _other_pin = Input::new(other_pin, InputConfig::default().with_pull(Pull::None));
        let touch = Touch::new(p.TOUCH, Config::default()).unwrap();
        let mut pad = touch.pad(pin);

        // With `ThresholdMode::LessThan`, no reading is below 0, and every reading is below
        // `u16::MAX`.
        pad.listen(0);
        Delay::new().delay_millis(50);
        assert!(!pad.is_interrupt_set());

        pad.listen(u16::MAX);
        while !pad.is_interrupt_set() {}

        pad.clear_interrupt();
        pad.unlisten();
    }
}

#[cfg(touch_version = "1")]
#[embedded_test::tests(default_timeout = 3, executor = hil_test::Executor::new())]
mod touch_async {
    use embassy_futures::select::{Either, select};
    use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};
    use embassy_time::Timer;
    use esp_hal::{
        Async,
        Blocking,
        gpio::{Input, InputConfig, Pull},
        interrupt::Priority,
        peripherals::{CPU_CTRL, Peripherals, TIMG1},
        system::{Cpu, CpuControl, Stack},
        time::{Duration as HalDuration, Instant},
        timer::{OneShotTimer, PeriodicTimer, timg::TimerGroup},
        touch::{Config, Touch, TouchPad},
    };
    use esp_rtos::embassy::Executor;
    use esp_sync::NonReentrantMutex;
    use hil_test::{assert, mk_static};
    use portable_atomic::{AtomicU8, Ordering};

    static CORE0_TIMER: NonReentrantMutex<Option<PeriodicTimer<'static, Blocking>>> =
        NonReentrantMutex::new(None);
    static PREEMPT_STEP: AtomicU8 = AtomicU8::new(0);
    static RACE_DONE: Signal<CriticalSectionRawMutex, Result<(), &'static str>> = Signal::new();

    #[esp_hal::handler(priority = Priority::Priority2)]
    fn core0_preempt_handler() {
        CORE0_TIMER.with(|slot| {
            if let Some(t) = slot.as_mut() {
                t.clear_interrupt();
            }
        });
        const BUSY_US: [u64; 4] = [16, 18, 20, 21];
        let busy = BUSY_US[(PREEMPT_STEP.fetch_add(1, Ordering::Relaxed) & 3) as usize];
        let start = Instant::now();
        while start.elapsed() < HalDuration::from_micros(busy) {}
    }

    #[embassy_executor::task]
    async fn core1_race_task(mut pad: TouchPad<'static, Async>, timg1: TIMG1<'static>) {
        const TIMEOUT_US: u32 = 500_000;

        async fn wait_for(
            pad: &mut TouchPad<'static, Async>,
            threshold: u16,
            timer: &mut OneShotTimer<'static, Async>,
            timeout_us: u32,
        ) -> bool {
            matches!(
                select(
                    pad.wait_for_touch(threshold),
                    timer.delay_micros_async(timeout_us.max(5)),
                )
                .await,
                Either::First(())
            )
        }

        let mut timer = OneShotTimer::new(TimerGroup::new(timg1).timer0).into_async();
        let res = async {
            if !wait_for(&mut pad, u16::MAX, &mut timer, TIMEOUT_US).await {
                return Err("period measurement timed out");
            }
            let start = Instant::now();
            for _ in 0..8 {
                if !wait_for(&mut pad, u16::MAX, &mut timer, TIMEOUT_US).await {
                    return Err("period measurement timed out");
                }
            }
            let period_us = (start.elapsed().as_micros() as u32 / 8).max(50);

            for _ in 0..6 {
                for delay_us in (period_us.saturating_sub(140).max(10)..=period_us).step_by(2) {
                    if !wait_for(&mut pad, u16::MAX, &mut timer, TIMEOUT_US).await {
                        return Err("phase-lock timed out");
                    }
                    let _ = wait_for(&mut pad, u16::MAX, &mut timer, delay_us).await;
                    if wait_for(&mut pad, 0, &mut timer, 200).await {
                        return Err("woke at threshold 0 after cancel");
                    }
                }
            }
            Ok(())
        }
        .await;

        drop(pad);
        let _ = timer.into_blocking();
        RACE_DONE.signal(res);
    }

    #[init]
    async fn init() -> Peripherals {
        esp_hal::init(esp_hal::Config::default())
    }

    #[test]
    async fn wait_for_touch_ends_below_the_threshold(p: Peripherals) {
        let timg0 = TimerGroup::new(p.TIMG0);
        esp_rtos::start(timg0.timer0);

        let (pin, other_pin) = hil_test::common_test_pins!(p);
        let _other_pin = Input::new(other_pin, InputConfig::default().with_pull(Pull::None));
        let touch = Touch::new(p.TOUCH, Config::default()).unwrap().into_async();
        let mut pad = touch.pad(pin);

        // With `ThresholdMode::LessThan`, every reading is below `u16::MAX`.
        pad.wait_for_touch(u16::MAX).await;
    }

    #[test]
    async fn wait_for_touch_ignores_earlier_touches(p: Peripherals) {
        esp_rtos::start(TimerGroup::new(p.TIMG0).timer0);
        let (mut pin, other_pin) = hil_test::common_test_pins!(p);
        let _other_pin = Input::new(other_pin, InputConfig::default().with_pull(Pull::None));
        let touch = Touch::new(p.TOUCH, Config::default()).unwrap();

        // Leave the touch flag of the pad set and the touch interrupt pending.
        {
            let mut pad = touch.pad(pin.reborrow());
            pad.listen(u16::MAX);
            while !pad.is_interrupt_set() {}
            pad.unlisten();
        }

        let touch = touch.into_async();
        let mut pad = touch.pad(pin);

        // No reading is below 0, so the wait must time out.
        let result = select(pad.wait_for_touch(0), Timer::after_millis(300)).await;
        assert!(matches!(result, Either::Second(())));
    }

    #[test]
    #[timeout(5)]
    async fn wait_for_touch_cancel_does_not_leave_stale_touch(p: Peripherals) {
        let timg0 = TimerGroup::new(p.TIMG0);
        esp_rtos::start(timg0.timer0);

        let (pin, other_pin) = hil_test::common_test_pins!(p);
        let _other_pin = Input::new(other_pin, InputConfig::default().with_pull(Pull::None));
        let config = Config::default()
            .with_measurement_duration(0x0800)
            .with_sleep_cycles(0x0020);
        let touch = mk_static!(
            Touch<'static, Async>,
            Touch::new(p.TOUCH, config).unwrap().into_async()
        );
        let pad = touch.pad(pin);

        let mut core0_timer = PeriodicTimer::new(timg0.timer1);
        core0_timer.set_interrupt_handler(core0_preempt_handler);
        core0_timer.listen();
        CORE0_TIMER.with(|slot| {
            core0_timer.start(HalDuration::from_micros(24)).unwrap();
            *slot = Some(core0_timer);
        });

        let timg1 = p.TIMG1;
        let stack = mk_static!(Stack<8192>, Stack::new());
        esp_rtos::start_second_core(p.CPU_CTRL, stack, move || {
            let executor = mk_static!(Executor, Executor::new());
            executor.run(|spawner| {
                spawner.spawn(core1_race_task(pad, timg1).unwrap());
            });
        });

        let res = RACE_DONE.wait().await;

        CORE0_TIMER.with(|slot| {
            if let Some(t) = slot.as_mut() {
                let _ = t.cancel();
                t.clear_interrupt();
            }
        });
        Timer::after_millis(1).await;
        CpuControl::new(unsafe { CPU_CTRL::steal() })
            .park_core(Cpu::AppCpu)
            .keep_parked();

        assert!(res.is_ok(), "{:?}", res);
    }
}

#[cfg(temp_sensor_driver_supported)]
#[embedded_test::tests(default_timeout = 3)]
mod tsens {
    use esp_hal::{
        clock::ll::TsensInstance,
        delay::Delay,
        efuse,
        peripherals::Peripherals,
        time::{Duration, Instant},
        tsens::{Config, MeasurementRange, Temperature, TemperatureSensor},
    };
    use hil_test::{assert, assert_eq};

    const ADC_STEP_CELSIUS: f32 = 0.4386;
    const ADC_ZERO_CELSIUS: f32 = -20.52;

    #[init]
    fn init() -> Peripherals {
        esp_hal::init(esp_hal::Config::default())
    }

    fn check_temperature(sample: &Temperature) {
        let uncalibrated = sample.to_uncalibrated_celsius();
        let calibrated = sample.to_celsius();
        match efuse::temperature_sensor_calibration() {
            Some(calibration) => {
                let celsius = calibrated.unwrap();
                assert!((uncalibrated - celsius - f32::from(calibration) / 10.0).abs() < 0.001);
                assert!((sample.to_fahrenheit().unwrap() - (celsius * 1.8 + 32.0)).abs() < 0.001);
                assert!((sample.to_kelvin().unwrap() - (celsius + 273.15)).abs() < 0.001);
            }
            None => {
                assert_eq!(calibrated, None);
                assert_eq!(sample.to_fahrenheit(), None);
                assert_eq!(sample.to_kelvin(), None);
            }
        }
    }

    #[test]
    fn factory_calibration_and_recreation(mut p: Peripherals) {
        hil_test::init_logger!(p);
        let config = Config::default().with_range(MeasurementRange::Minus10To80C);
        for _ in 0..32 {
            let mut sensor = TemperatureSensor::new(p.TSENS.reborrow(), config).unwrap();
            let sample = sensor.get_temperature();
            let uncalibrated = sample.to_uncalibrated_celsius();
            assert!(uncalibrated > ADC_ZERO_CELSIUS);
            assert!(uncalibrated < f32::from(u8::MAX) * ADC_STEP_CELSIUS + ADC_ZERO_CELSIUS);
            check_temperature(&sample);
            let calibrated = sample.to_celsius();
            // The test boards are at room temperature.
            if let Some(celsius) = calibrated {
                assert!((10.0..45.0).contains(&celsius));
            }
            drop(sensor);
            assert_eq!(sample.to_uncalibrated_celsius(), uncalibrated);
            assert_eq!(sample.to_celsius(), calibrated);
        }
    }

    fn stabilization_duration() -> Duration {
        let frequency = u64::from(TsensInstance::Tsens.sclk_frequency());
        Duration::from_micros((20_000u64 * 1_000_000).div_ceil(frequency).max(
            esp_metadata_generated::property!("temp_sensor.min_stabilization_time_us"),
        ))
    }

    fn check_deferred_stabilization(sensor: &mut TemperatureSensor<'_>, start: Instant) {
        let duration = stabilization_duration();
        while start.elapsed() < duration / 2 {}
        let before_read = Instant::now();
        assert!(before_read - start < duration);
        sensor.get_temperature();
        let after_read = Instant::now();
        assert!(after_read - start >= duration);
        assert!(after_read - before_read < duration);
    }

    #[test]
    fn stabilization_is_deferred_to_read(p: Peripherals) {
        hil_test::init_logger!(p);
        let config = Config::default();
        let start = Instant::now();
        let mut sensor = TemperatureSensor::new(p.TSENS, config).unwrap();
        check_deferred_stabilization(&mut sensor, start);

        let start = Instant::now();
        let config = config.with_range(MeasurementRange::Plus20To100C);
        sensor.apply_config(&config).unwrap();
        check_deferred_stabilization(&mut sensor, start);
    }

    #[cfg(soc_clock_node_tsens_sclk_is_configurable)]
    #[test]
    fn clock_change_during_stabilization(mut p: Peripherals) {
        hil_test::init_logger!(p);
        use esp_hal::tsens::ClockSource;

        let xtal = Config::default().with_clock_source(ClockSource::Xtal);
        let rc_fast = xtal.with_clock_source(ClockSource::RcFast);
        for (from, to) in [(xtal, rc_fast), (rc_fast, xtal)] {
            let mut sensor = TemperatureSensor::new(p.TSENS.reborrow(), from).unwrap();
            let start = Instant::now();
            sensor.apply_config(&to).unwrap();
            check_deferred_stabilization(&mut sensor, start);

            let range = MeasurementRange::Plus20To100C;
            sensor.apply_config(&to.with_range(range)).unwrap();
            Delay::new().delay(stabilization_duration());
            let start = Instant::now();
            sensor.apply_config(&from.with_range(range)).unwrap();
            sensor.get_temperature();
            assert!(start.elapsed() < stabilization_duration());
        }
    }

    #[test]
    fn ranges_and_repeated_configurations(p: Peripherals) {
        hil_test::init_logger!(p);
        let base = Config::default();
        assert_eq!(base.range(), MeasurementRange::Minus10To80C);
        let mut sensor = TemperatureSensor::new(p.TSENS, base).unwrap();
        let baseline = sensor.get_temperature().to_uncalibrated_celsius();
        let minus40_hundredths: u16 =
            esp_metadata_generated::property!("temp_sensor.minus40_to_20c_offset");
        let minus40_offset = f32::from(minus40_hundredths) / 100.0;
        for _ in 0..4 {
            for (range, offset) in [
                (MeasurementRange::Minus40To20C, minus40_offset),
                (MeasurementRange::Minus30To50C, 1.0),
                (MeasurementRange::Minus10To80C, 0.0),
                (MeasurementRange::Plus20To100C, -1.0),
                (MeasurementRange::Plus50To125C, -2.0),
            ] {
                let config = base.with_range(range);
                sensor.apply_config(&config).unwrap();
                let immediate = sensor.get_temperature().to_uncalibrated_celsius();
                Delay::new().delay_millis(20);
                let reference = sensor.get_temperature().to_uncalibrated_celsius();
                assert!((immediate - reference).abs() <= 2.0 * ADC_STEP_CELSIUS + 0.001);
                sensor.apply_config(&config).unwrap();
                let sample = sensor.get_temperature();
                let expected_count =
                    (baseline + offset * 27.88 - ADC_ZERO_CELSIUS) / ADC_STEP_CELSIUS;
                if (2.0..=253.0).contains(&expected_count) {
                    assert!(
                        (sample.to_uncalibrated_celsius() - baseline).abs()
                            < 14.0 * ADC_STEP_CELSIUS
                    );
                }
                check_temperature(&sample);
            }
        }
    }

    #[cfg(soc_clock_node_tsens_sclk_is_configurable)]
    #[test]
    fn clock_sources_preserve_calibration(p: Peripherals) {
        hil_test::init_logger!(p);
        use esp_hal::tsens::ClockSource;

        let config = Config::default();
        let mut sensor = TemperatureSensor::new(p.TSENS, config).unwrap();
        sensor.get_temperature();
        for _ in 0..16 {
            for source in [ClockSource::RcFast, ClockSource::Xtal] {
                sensor
                    .apply_config(&config.with_clock_source(source))
                    .unwrap();
                check_temperature(&sensor.get_temperature());
            }
        }
    }
}

#[cfg(pcnt_driver_supported)]
#[embedded_test::tests(default_timeout = 3)]
mod pcnt {
    use esp_hal::{
        delay::Delay,
        gpio::{AnyPin, Input, InputConfig, Level, Output, OutputConfig, Pin, Pull},
        handler,
        pcnt::{Unit, channel::EdgeMode},
        time::{Duration, Instant},
    };
    use portable_atomic::{AtomicUsize, Ordering};

    static HANDLER_CALLS: AtomicUsize = AtomicUsize::new(0);

    #[handler]
    fn count_calls() {
        HANDLER_CALLS.fetch_add(1, Ordering::Relaxed);
    }

    struct Context<'d> {
        unit0: Unit<'d>,
        unit1: Unit<'d>,
        unit2: Unit<'d>,
        unit3: Unit<'d>,
        input: AnyPin<'d>,
        output: AnyPin<'d>,
        delay: Delay,
    }
    #[init]
    fn init() -> Context<'static> {
        let peripherals = esp_hal::init(esp_hal::Config::default());
        hil_test::init_logger!(peripherals);

        let (din, dout) = hil_test::common_test_pins!(peripherals);

        let din = din.degrade();
        let dout = dout.degrade();

        Context {
            unit0: Unit::new(peripherals.PCNT0_UNIT0),
            unit1: Unit::new(peripherals.PCNT0_UNIT1),
            unit2: Unit::new(peripherals.PCNT0_UNIT2),
            unit3: Unit::new(peripherals.PCNT0_UNIT3),
            input: din,
            output: dout,
            delay: Delay::new(),
        }
    }

    #[test]
    fn test_increment_on_pos_edge(ctx: Context<'static>) {
        let unit = ctx.unit0;

        // Setup channel 0 to increment the count when input changes LOW -> HIGH
        unit.channel0.set_edge_signal(Input::new(
            ctx.input,
            InputConfig::default().with_pull(Pull::Down),
        ));
        unit.channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        let mut output = Output::new(ctx.output, Level::Low, OutputConfig::default());

        unit.resume();

        assert_eq!(0, unit.value());

        output.set_high();
        ctx.delay.delay_micros(1);

        assert_eq!(1, unit.value());

        output.set_low();
        ctx.delay.delay_micros(1);

        assert_eq!(1, unit.value());

        output.set_high();
        ctx.delay.delay_micros(1);

        assert_eq!(2, unit.value());

        output.set_low();
        ctx.delay.delay_micros(1);

        assert_eq!(2, unit.value());
    }

    #[test]
    fn test_increment_on_neg_edge(ctx: Context<'static>) {
        let unit = ctx.unit1;

        // Setup channel 0 to increment the count when input changes HIGH -> LOW
        unit.channel0.set_edge_signal(Input::new(
            ctx.input,
            InputConfig::default().with_pull(Pull::Up),
        ));
        unit.channel0
            .set_input_mode(EdgeMode::Increment, EdgeMode::Hold);

        let mut output = Output::new(ctx.output, Level::High, OutputConfig::default());

        unit.resume();

        assert_eq!(0, unit.value());

        output.set_low();
        ctx.delay.delay_micros(1);

        assert_eq!(1, unit.value());

        output.set_high();
        ctx.delay.delay_micros(1);

        assert_eq!(1, unit.value());

        output.set_low();
        ctx.delay.delay_micros(1);

        assert_eq!(2, unit.value());

        output.set_high();
        ctx.delay.delay_micros(1);

        assert_eq!(2, unit.value());
    }

    #[test]
    fn test_increment_past_high_limit(ctx: Context<'static>) {
        let unit = ctx.unit3;

        unit.set_high_limit(Some(3)).unwrap();

        // Setup channel 0 to increment the count when gpio2 does LOW -> HIGH
        unit.channel0.set_edge_signal(Input::new(
            ctx.input,
            InputConfig::default().with_pull(Pull::Up),
        ));
        unit.channel0
            .set_input_mode(EdgeMode::Increment, EdgeMode::Hold);

        let mut output = Output::new(ctx.output, Level::High, OutputConfig::default());

        unit.resume();

        assert_eq!(0, unit.value());

        output.set_low();
        ctx.delay.delay_micros(1);
        output.set_high();
        ctx.delay.delay_micros(1);

        assert_eq!(1, unit.value());

        output.set_low();
        ctx.delay.delay_micros(1);
        output.set_high();
        ctx.delay.delay_micros(1);

        assert_eq!(2, unit.value());

        output.set_low();
        ctx.delay.delay_micros(1);
        output.set_high();
        ctx.delay.delay_micros(1);

        assert_eq!(0, unit.value());
        assert!(unit.events().high_limit);
        assert!(unit.interrupt_is_set());

        output.set_low();
        ctx.delay.delay_micros(1);
        output.set_high();
        ctx.delay.delay_micros(1);

        assert_eq!(1, unit.value());

        // high limit event remains after next increment.
        assert!(unit.events().high_limit);

        unit.reset_interrupt();
        assert!(!unit.interrupt_is_set());

        // high limit event remains after interrupt is cleared.
        assert!(unit.events().high_limit);
    }

    #[test]
    fn test_increment_past_thresholds(ctx: Context<'static>) {
        let unit = ctx.unit0;

        unit.set_threshold0(Some(2));
        unit.set_threshold1(Some(4));
        // For some reason this is needed for the above thresholds to apply.
        unit.clear();

        // Setup channel 0 to increment the count when gpio2 does LOW -> HIGH
        unit.channel0.set_edge_signal(Input::new(
            ctx.input,
            InputConfig::default().with_pull(Pull::Up),
        ));
        unit.channel0
            .set_input_mode(EdgeMode::Increment, EdgeMode::Hold);

        let mut output = Output::new(ctx.output, Level::High, OutputConfig::default());

        unit.resume();

        assert_eq!(0, unit.value());

        output.set_low();
        ctx.delay.delay_micros(1);
        output.set_high();
        ctx.delay.delay_micros(1);

        assert_eq!(1, unit.value());
        assert!(!unit.interrupt_is_set());
        assert!(!unit.events().threshold0);
        assert!(!unit.events().threshold1);

        output.set_low();
        ctx.delay.delay_micros(1);
        output.set_high();
        ctx.delay.delay_micros(1);

        assert_eq!(2, unit.value());
        assert!(unit.interrupt_is_set());
        assert!(unit.events().threshold0);
        assert!(!unit.events().threshold1);

        unit.reset_interrupt();

        output.set_low();
        ctx.delay.delay_micros(1);
        output.set_high();
        ctx.delay.delay_micros(1);

        assert_eq!(3, unit.value());
        assert!(!unit.interrupt_is_set());
        // threshold event remains after next increment and after interrupt is cleared.
        assert!(unit.events().threshold0);
        assert!(!unit.events().threshold1);

        output.set_low();
        ctx.delay.delay_micros(1);
        output.set_high();
        ctx.delay.delay_micros(1);

        assert_eq!(4, unit.value());
        assert!(unit.interrupt_is_set());
        // threshold event cleared after new event occurs.
        assert!(!unit.events().threshold0);
        assert!(unit.events().threshold1);
    }

    #[test]
    fn test_decrement_past_low_limit(ctx: Context<'static>) {
        let unit = ctx.unit0;

        unit.set_low_limit(Some(-3)).unwrap();
        // For some reason this is needed for the above limit to apply.
        unit.clear();

        // Setup channel 0 to decrement the count when gpio2 does LOW -> HIGH
        unit.channel0.set_edge_signal(Input::new(
            ctx.input,
            InputConfig::default().with_pull(Pull::Up),
        ));
        unit.channel0
            .set_input_mode(EdgeMode::Decrement, EdgeMode::Hold);

        let mut output = Output::new(ctx.output, Level::High, OutputConfig::default());

        unit.resume();

        assert_eq!(0, unit.value());

        output.set_low();
        ctx.delay.delay_micros(1);
        output.set_high();
        ctx.delay.delay_micros(1);

        assert_eq!(-1, unit.value());

        output.set_low();
        ctx.delay.delay_micros(1);
        output.set_high();
        ctx.delay.delay_micros(1);

        assert_eq!(-2, unit.value());

        output.set_low();
        ctx.delay.delay_micros(1);
        output.set_high();
        ctx.delay.delay_micros(1);

        assert_eq!(0, unit.value());
        assert!(unit.events().low_limit);
        assert!(unit.interrupt_is_set());

        output.set_low();
        ctx.delay.delay_micros(1);
        output.set_high();
        ctx.delay.delay_micros(1);

        assert_eq!(-1, unit.value());

        // low limit event remains after next increment.
        assert!(unit.events().low_limit);

        unit.reset_interrupt();
        assert!(!unit.interrupt_is_set());

        // low limit event remains after interrupt is cleared.
        assert!(unit.events().low_limit);
    }

    #[test]
    fn test_unit_count_range(ctx: Context<'static>) {
        let unit = ctx.unit2;

        // Setup channel 1 to increment the count when gpio2 does LOW -> HIGH
        unit.channel1.set_edge_signal(Input::new(
            ctx.input,
            InputConfig::default().with_pull(Pull::Up),
        ));
        unit.channel1
            .set_input_mode(EdgeMode::Increment, EdgeMode::Hold);

        let mut output = Output::new(ctx.output, Level::High, OutputConfig::default());

        unit.resume();

        assert_eq!(0, unit.value());

        for i in (0..=i16::MAX).chain(i16::MIN..0) {
            assert_eq!(i, unit.value());

            output.set_low();
            ctx.delay.delay_micros(1);
            output.set_high();
            ctx.delay.delay_micros(1);
        }

        assert_eq!(0, unit.value());

        // Channel 1 should now decrement.
        unit.channel1
            .set_input_mode(EdgeMode::Decrement, EdgeMode::Hold);

        for i in (0..=i16::MAX).chain(i16::MIN..=0).rev() {
            assert_eq!(i, unit.value());

            output.set_low();
            ctx.delay.delay_micros(1);
            output.set_high();
            ctx.delay.delay_micros(1);
        }
    }

    #[test]
    fn test_unit_counts_after_previous_unit_dropped(ctx: Context<'static>) {
        let input = Input::new(ctx.input, InputConfig::default().with_pull(Pull::Down));
        let mut output = Output::new(ctx.output, Level::Low, OutputConfig::default());

        let unit = ctx.unit0;
        unit.channel0.set_edge_signal(input.peripheral_input());
        unit.channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        output.set_high();
        ctx.delay.delay_micros(1);
        assert_eq!(1, unit.value());

        core::mem::drop(unit);
        output.set_low();
        ctx.delay.delay_micros(1);

        // A unit built from a fresh singleton must count without an explicit resume,
        // the same as after a cold boot.
        let unit = Unit::new(unsafe { esp_hal::peripherals::PCNT0_UNIT0::steal() });
        unit.channel0.set_edge_signal(input.peripheral_input());
        unit.channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        assert_eq!(0, unit.value());

        output.set_high();
        ctx.delay.delay_micros(1);

        assert_eq!(1, unit.value());
    }

    #[test]
    fn test_listening_unit_without_handler_does_not_stall_the_cpu(ctx: Context<'static>) {
        let input = Input::new(ctx.input, InputConfig::default().with_pull(Pull::Down));
        let mut output = Output::new(ctx.output, Level::Low, OutputConfig::default());

        let mut unit0 = ctx.unit0;
        unit0.set_interrupt_handler(count_calls);

        let unit1 = ctx.unit1;
        unit1.channel0.set_edge_signal(input.peripheral_input());
        unit1
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);
        unit1.set_high_limit(Some(1)).unwrap();
        unit1.clear();
        unit1.listen();

        output.set_high();

        let deadline = Instant::now() + Duration::from_millis(50);
        while Instant::now() < deadline {}

        assert_eq!(0, HANDLER_CALLS.load(Ordering::Relaxed));
        assert!(unit0.value() == 0);
    }
}

#[cfg(all(mcpwm_driver_supported, pcnt_driver_supported))]
#[embedded_test::tests(default_timeout = 3)]
mod mcpwm {
    use esp_hal::{
        delay::Delay,
        gpio::{AnyPin, Input, InputConfig, Pin, Pull},
        mcpwm::{McPwm, PeripheralClockConfig, operator::PwmPinConfig, timer::PwmWorkingMode},
        pcnt::{Unit, channel::EdgeMode},
        peripherals::MCPWM0,
        time::Rate,
    };

    struct Context<'d> {
        mcpwm: MCPWM0<'d>,
        unit: Unit<'d>,
        input: AnyPin<'d>,
        output: AnyPin<'d>,
        delay: Delay,
    }

    #[init]
    fn init() -> Context<'static> {
        let peripherals = esp_hal::init(esp_hal::Config::default());
        hil_test::init_logger!(peripherals);

        let (din, dout) = hil_test::common_test_pins!(peripherals);

        Context {
            mcpwm: peripherals.MCPWM0,
            unit: Unit::new(peripherals.PCNT0_UNIT0),
            input: din.degrade(),
            output: dout.degrade(),
            delay: Delay::new(),
        }
    }

    #[test]
    fn output_frequency_follows_peripheral_clock_prescaler(ctx: Context<'static>) {
        // Divide the source clock by 8. On chips that divide the group clock in the PCR, the
        // divider resets to 5, so this tells "prescaler applied" from "reset value left in place".
        let clock_cfg = PeripheralClockConfig::with_prescaler(7);

        let mut mcpwm = McPwm::new(ctx.mcpwm, clock_cfg);
        mcpwm.operator0.set_timer(&mcpwm.timer0);
        let mut pwm_pin = mcpwm
            .operator0
            .with_pin_a(ctx.output, PwmPinConfig::UP_ACTIVE_HIGH);
        pwm_pin.set_timestamp(50);

        // 10 kHz is an exact divisor of the peripheral clock on every chip with MCPWM.
        let timer_clock_cfg = clock_cfg
            .timer_clock_with_frequency(99, PwmWorkingMode::Increase, Rate::from_khz(10))
            .unwrap();

        let unit = ctx.unit;
        unit.channel0.set_edge_signal(Input::new(
            ctx.input,
            InputConfig::default().with_pull(Pull::Down),
        ));
        unit.channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        mcpwm.timer0.start(timer_clock_cfg);

        // 10 ms at 10 kHz is 100 rising edges.
        unit.clear();
        unit.resume();
        ctx.delay.delay_millis(10);
        unit.pause();

        let edges = unit.value();
        hil_test::assert!((98..=102).contains(&edges), "counted {} edges", edges);
    }
}

#[cfg(ledc_driver_supported)]
#[embedded_test::tests(default_timeout = 3)]
mod ledc {
    use esp_hal::{
        gpio::{AnyPin, DriveMode, Input, InputConfig, Pin, Pull},
        ledc::{
            LSGlobalClkSource,
            Ledc,
            LowSpeed,
            channel::{self, ChannelIFace},
            timer::{self, TimerIFace},
        },
        peripherals::LEDC,
        time::{Duration, Instant, Rate},
    };

    struct Context<'d> {
        ledc: LEDC<'d>,
        input: AnyPin<'d>,
        output: AnyPin<'d>,
    }

    #[init]
    fn init() -> Context<'static> {
        let peripherals = esp_hal::init(esp_hal::Config::default());
        hil_test::init_logger!(peripherals);

        let (din, dout) = hil_test::common_test_pins!(peripherals);

        Context {
            ledc: peripherals.LEDC,
            input: din.degrade(),
            output: dout.degrade(),
        }
    }

    #[test]
    fn low_speed_output_frequency_matches_configuration(ctx: Context<'static>) {
        let mut ledc = Ledc::new(ctx.ledc);
        ledc.set_global_slow_clock(LSGlobalClkSource::APBClk);

        let mut timer0 = ledc.timer::<LowSpeed>(timer::Number::Timer0);
        timer0
            .configure(timer::config::Config {
                duty: timer::config::Duty::Duty10Bit,
                clock_source: timer::LSClockSource::APBClk,
                frequency: Rate::from_khz(1),
            })
            .unwrap();

        let mut channel0 = ledc.channel(channel::Number::Channel0, ctx.output);
        channel0
            .configure(channel::config::Config {
                timer: &timer0,
                duty_pct: 50,
                drive_mode: DriveMode::PushPull,
            })
            .unwrap();

        // Not every chip has a PCNT, so count edges by polling.
        let input = Input::new(ctx.input, InputConfig::default().with_pull(Pull::Down));
        let mut edges = 0;
        let mut was_high = input.is_high();
        let deadline = Instant::now() + Duration::from_millis(20);
        while Instant::now() < deadline {
            let is_high = input.is_high();
            if is_high && !was_high {
                edges += 1;
            }
            was_high = is_high;
        }

        // 20 ms at 1 kHz is 20 rising edges.
        hil_test::assert!((19..=21).contains(&edges), "counted {} edges", edges);
    }

    #[test]
    fn fade_with_equal_pwm_duties_sets_duty_immediately(ctx: Context<'static>) {
        let mut ledc = Ledc::new(ctx.ledc);
        ledc.set_global_slow_clock(LSGlobalClkSource::APBClk);

        let mut timer0 = ledc.timer::<LowSpeed>(timer::Number::Timer0);
        timer0
            .configure(timer::config::Config {
                duty: timer::config::Duty::Duty4Bit,
                clock_source: timer::LSClockSource::APBClk,
                frequency: Rate::from_khz(20),
            })
            .unwrap();

        let mut channel0 = ledc.channel(channel::Number::Channel0, ctx.output);
        channel0
            .configure(channel::config::Config {
                timer: &timer0,
                duty_pct: 100,
                drive_mode: DriveMode::PushPull,
            })
            .unwrap();

        let input = Input::new(ctx.input, InputConfig::default().with_pull(Pull::Down));
        let delay = esp_hal::delay::Delay::new();
        for end_duty in [0, 1] {
            channel0.set_duty(100).unwrap();
            delay.delay_micros(200);
            hil_test::assert!(input.is_high());

            // Both 0% and 1% map to a raw duty of zero at 4-bit resolution.
            channel0.start_duty_fade(0, end_duty, 100).unwrap();
            delay.delay_micros(200);
            hil_test::assert!(input.is_low());
            hil_test::assert!(!channel0.is_duty_fade_running());
        }
    }
}

#[cfg(systimer_driver_supported)]
#[embedded_test::tests(default_timeout = 3)]
mod systimer {
    use core::cell::RefCell;

    use critical_section::Mutex;
    use embedded_hal::delay::DelayNs;
    use esp_hal::{
        Blocking,
        delay::Delay,
        handler,
        time::{Duration, Instant},
        timer::{
            Error,
            OneShotTimer,
            PeriodicTimer,
            systimer::{Alarm, SystemTimer, Unit},
        },
    };
    use portable_atomic::{AtomicBool, AtomicUsize, Ordering};

    static ALARM_TARGET: Mutex<RefCell<Option<OneShotTimer<'static, Blocking>>>> =
        Mutex::new(RefCell::new(None));
    static ALARM_PERIODIC: Mutex<RefCell<Option<PeriodicTimer<'static, Blocking>>>> =
        Mutex::new(RefCell::new(None));

    struct Context {
        alarm0: Alarm<'static>,
        alarm1: Alarm<'static>,
        alarm2: Alarm<'static>,
    }

    #[handler(priority = esp_hal::interrupt::Priority::min())]
    fn pass_test_if_called() {
        critical_section::with(|cs| {
            ALARM_TARGET
                .borrow_ref_mut(cs)
                .as_mut()
                .unwrap()
                .clear_interrupt()
        });
        embedded_test::export::check_outcome(());
    }

    #[handler(priority = esp_hal::interrupt::Priority::min())]
    fn handle_periodic_interrupt() {
        critical_section::with(|cs| {
            ALARM_PERIODIC
                .borrow_ref_mut(cs)
                .as_mut()
                .unwrap()
                .clear_interrupt()
        });
    }

    static COUNTER: AtomicUsize = AtomicUsize::new(0);

    #[handler(priority = esp_hal::interrupt::Priority::min())]
    fn pass_test_if_called_twice() {
        critical_section::with(|cs| {
            ALARM_PERIODIC
                .borrow_ref_mut(cs)
                .as_mut()
                .unwrap()
                .clear_interrupt()
        });
        COUNTER.fetch_add(1, Ordering::Relaxed);
        if COUNTER.load(Ordering::Relaxed) == 2 {
            embedded_test::export::check_outcome(());
        }
    }

    #[handler(priority = esp_hal::interrupt::Priority::min())]
    fn target_fail_test_if_called_twice() {
        critical_section::with(|cs| {
            ALARM_TARGET
                .borrow_ref_mut(cs)
                .as_mut()
                .unwrap()
                .clear_interrupt()
        });
        COUNTER.fetch_add(1, Ordering::Relaxed);
        assert!(COUNTER.load(Ordering::Relaxed) != 2);
    }
    #[init]
    fn init() -> Context {
        let peripherals = esp_hal::init(esp_hal::Config::default());
        hil_test::init_logger!(peripherals);
        let systimer = SystemTimer::new(peripherals.SYSTIMER);

        Context {
            alarm0: systimer.alarm0,
            alarm1: systimer.alarm1,
            alarm2: systimer.alarm2,
        }
    }

    #[test]
    fn target_interrupt_is_handled(ctx: Context) {
        let mut alarm0 = OneShotTimer::new(ctx.alarm0);

        critical_section::with(|cs| {
            alarm0.set_interrupt_handler(pass_test_if_called);
            alarm0.listen();
            alarm0.schedule(Duration::from_millis(10)).unwrap();

            ALARM_TARGET.borrow_ref_mut(cs).replace(alarm0);
        });

        // We'll end the test in the interrupt handler.
        loop {}
    }

    #[test]
    fn target_interrupt_is_handled_once(ctx: Context) {
        let mut alarm0 = OneShotTimer::new(ctx.alarm0);
        let mut alarm1 = PeriodicTimer::new(ctx.alarm1);

        COUNTER.store(0, Ordering::Relaxed);

        critical_section::with(|cs| {
            alarm0.set_interrupt_handler(target_fail_test_if_called_twice);
            alarm0.listen();
            alarm0.schedule(Duration::from_millis(10)).unwrap();

            alarm1.set_interrupt_handler(handle_periodic_interrupt);
            alarm1.listen();
            alarm1.start(Duration::from_millis(100)).unwrap();

            ALARM_TARGET.borrow_ref_mut(cs).replace(alarm0);
            ALARM_PERIODIC.borrow_ref_mut(cs).replace(alarm1);
        });

        let mut delay = Delay::new();
        delay.delay_ms(300);
    }

    #[test]
    fn periodic_interrupt_is_handled(ctx: Context) {
        let mut alarm1 = PeriodicTimer::new(ctx.alarm1);

        COUNTER.store(0, Ordering::Relaxed);

        critical_section::with(|cs| {
            alarm1.set_interrupt_handler(pass_test_if_called_twice);
            alarm1.listen();
            alarm1.start(Duration::from_millis(100)).unwrap();

            ALARM_PERIODIC.borrow_ref_mut(cs).replace(alarm1);
        });

        // We'll end the test in the interrupt handler.
        loop {}
    }

    static ALARM_START: Mutex<RefCell<Option<OneShotTimer<'static, Blocking>>>> =
        Mutex::new(RefCell::new(None));
    static ARMED: AtomicBool = AtomicBool::new(false);

    #[handler(priority = esp_hal::interrupt::Priority::min())]
    fn stop_target_alarm() {
        let armed = ARMED.swap(false, Ordering::Relaxed);
        critical_section::with(|cs| {
            let mut alarm = ALARM_TARGET.borrow_ref_mut(cs);
            let alarm = alarm.as_mut().unwrap();
            alarm.clear_interrupt();
            alarm.stop();
            let mut start = ALARM_START.borrow_ref_mut(cs);
            let start = start.as_mut().unwrap();
            start.schedule(Duration::from_micros(40)).unwrap();
        });
        hil_test::assert!(armed, "a stopped alarm fired");
        COUNTER.fetch_add(1, Ordering::Relaxed);
    }

    #[handler(priority = esp_hal::interrupt::Priority::min())]
    fn start_target_alarm() {
        let armed = ARMED.swap(true, Ordering::Relaxed);
        critical_section::with(|cs| {
            let mut start = ALARM_START.borrow_ref_mut(cs);
            start.as_mut().unwrap().clear_interrupt();
            let mut alarm = ALARM_TARGET.borrow_ref_mut(cs);
            let alarm = alarm.as_mut().unwrap();
            alarm.schedule(Duration::from_micros(10)).unwrap();
        });
        hil_test::assert!(!armed, "a started alarm did not fire");
    }

    // Fails if thread code that resets an alarm writes back the enable bit of an alarm that an
    // interrupt handler starts or stops at the same time.
    #[test]
    fn alarm_fires_once_per_start_during_resets(ctx: Context) {
        let mut alarm0 = OneShotTimer::new(ctx.alarm0);
        let mut alarm1 = OneShotTimer::new(ctx.alarm1);
        let mut alarm2 = OneShotTimer::new(ctx.alarm2);

        critical_section::with(|cs| {
            alarm0.set_interrupt_handler(stop_target_alarm);
            alarm0.listen();
            alarm1.set_interrupt_handler(start_target_alarm);
            alarm1.listen();
            alarm1.schedule(Duration::from_micros(40)).unwrap();

            ALARM_TARGET.borrow_ref_mut(cs).replace(alarm0);
            ALARM_START.borrow_ref_mut(cs).replace(alarm1);
        });

        // A critical section around this `schedule` would hide the fault.
        let end = Instant::now() + Duration::from_millis(100);
        while Instant::now() < end {
            alarm2.schedule(Duration::from_secs(1)).unwrap();
        }
        let count = COUNTER.load(Ordering::Relaxed);
        Delay::new().delay_ms(1);
        hil_test::assert!(
            COUNTER.load(Ordering::Relaxed) > count,
            "the alarms stopped"
        );
    }

    #[test]
    fn set_unit_count_does_not_mask_high_bits(_ctx: Context) {
        unsafe {
            SystemTimer::set_unit_value(Unit::Unit0, 1 << 32);
            assert!(SystemTimer::unit_value(Unit::Unit0) >= 1 << 32);
        }
        #[cfg(not(esp32s2))]
        unsafe {
            SystemTimer::set_unit_value(Unit::Unit1, 1 << 32);
            assert!(SystemTimer::unit_value(Unit::Unit1) >= 1 << 32);
        }
    }

    #[test]
    fn schedule_rejects_target_above_counter_limit(ctx: Context) {
        let mut alarm0 = OneShotTimer::new(ctx.alarm0);

        let ticks_per_us = SystemTimer::ticks_per_second() / 1_000_000;
        let longest_delay = Duration::from_micros(SystemTimer::BIT_MASK / ticks_per_us);

        assert_eq!(alarm0.schedule(longest_delay), Err(Error::InvalidTimeout));
    }
}

#[cfg(etm_driver_supported)]
#[embedded_test::tests(default_timeout = 3)]
mod etm {
    use esp_hal::{
        delay::Delay,
        etm::{Channel, Event, Task},
        gpio::{
            Input,
            InputConfig,
            etm::{Channels, OutputConfig},
        },
        peripherals::Peripherals,
        timer::{OneShotTimer, systimer::SystemTimer},
    };
    use hil_test::assert;

    #[init]
    fn init() -> Peripherals {
        esp_hal::init(esp_hal::Config::default())
    }

    // ETM_CH49 is in the second group of channel enable registers.
    #[test]
    fn channel_connects_event_to_task(p: Peripherals) {
        hil_test::init_logger!(p);
        let (output_pin, input_pin) = hil_test::common_test_pins!(p);
        let input = Input::new(input_pin, InputConfig::default());
        let gpio_etm = Channels::new(p.GPIO_SD);
        let _task = gpio_etm
            .channel0_task
            .set(output_pin, OutputConfig::default());
        let systimer = SystemTimer::new(p.SYSTIMER);
        let mut alarm = OneShotTimer::new(systimer.alarm0);

        let mut channel = Channel::new(p.ETM_CH49);
        channel.set_event(Event::SYSTIMER_EVT_CNT_CMP0);
        // SAFETY: The task drives a pin that only this test uses.
        unsafe { channel.set_task(Task::GPIO_TASK_CH0_SET) };

        alarm.delay_micros(100);
        Delay::new().delay_micros(10);
        assert!(input.is_low(), "a disabled channel triggered its task");

        channel.enable();
        assert!(channel.is_enabled());
        alarm.delay_micros(100);
        Delay::new().delay_micros(10);
        assert!(input.is_high(), "the channel did not trigger its task");

        channel.disable();
        assert!(!channel.is_enabled());
    }
}

#[cfg(twai_driver_supported)]
mod twai {
    use esp_hal::{
        Async,
        Blocking,
        DriverMode,
        interrupt,
        interrupt::Priority,
        peripherals::Interrupt::TWAI0,
        system::Cpu,
        timer::timg::TimerGroup,
        twai::{self, ErrorKind, EspTwaiFrame, StandardId, TwaiMode, filter::SingleStandardFilter},
    };
    use nb::block;

    use crate::twai::Priority::Priority3;

    struct Context<D: DriverMode> {
        twai: twai::Twai<'static, D>,
    }

    #[embedded_test::tests(default_timeout = 3)]
    mod blocking_tests {
        use esp_hal::gpio::{Level, NoPin};

        use super::*;

        #[init]
        fn init() -> Context<Blocking> {
            let peripherals = esp_hal::init(esp_hal::Config::default());
            hil_test::init_logger!(peripherals);

            let (loopback_pin, _) = hil_test::common_test_pins!(peripherals);

            let (rx, tx) = unsafe { loopback_pin.split() };

            let mut config = twai::TwaiConfiguration::new(
                peripherals.TWAI0,
                rx,
                tx,
                twai::BaudRate::B1000K,
                TwaiMode::SelfTest,
            );

            config.set_filter(SingleStandardFilter::new(
                b"00000000000",
                b"x",
                [b"xxxxxxxx", b"xxxxxxxx"],
            ));

            let twai = config.start();

            Context { twai }
        }

        #[test]
        fn test_send_receive(mut ctx: Context<Blocking>) {
            let frame = EspTwaiFrame::new_self_reception(StandardId::ZERO, &[1, 2, 3]).unwrap();
            block!(ctx.twai.transmit(&frame)).unwrap();

            let frame = block!(ctx.twai.receive()).unwrap();

            assert_eq!(frame.data(), &[1, 2, 3])
        }

        #[test]
        // The receive FIFO holds 64 bytes, four 8-byte standard frames; later
        // frames overrun it. A blocking receiver must see the overrun once
        // and then an empty FIFO, not the same overrun entry for ever.
        fn test_blocking_receive_releases_overrun(mut ctx: Context<Blocking>) {
            let frame = EspTwaiFrame::new_self_reception(StandardId::ZERO, b"12345678").unwrap();

            const SENT: usize = 10;
            for _ in 0..SENT {
                block!(ctx.twai.transmit(&frame)).unwrap();
            }

            let mut frames = 0;
            let mut overruns = 0;
            loop {
                match ctx.twai.receive() {
                    Ok(received) => {
                        assert_eq!(received.data(), b"12345678");
                        frames += 1;
                    }
                    Err(nb::Error::Other(twai::EspTwaiError::EmbeddedHAL(ErrorKind::Overrun))) => {
                        overruns += 1;
                    }
                    Err(nb::Error::WouldBlock) => break,
                    Err(nb::Error::Other(err)) => panic!("{:?}", err),
                }
                assert!(frames + overruns <= SENT, "the same overrun reported again");
            }

            assert!(frames > 0, "no frame received");
            assert!(overruns > 0, "no overrun reported");
            assert!(frames < SENT, "the FIFO did not overrun");
        }

        #[test]
        // A stopped driver takes a new bitrate and operating mode, and starts
        // again with them.
        fn test_reconfigure_stopped_driver(ctx: Context<Blocking>) {
            let frame = EspTwaiFrame::new_self_reception(StandardId::ZERO, &[1, 2, 3]).unwrap();

            // Normal mode: nobody acknowledges on the loopback pin, so the
            // frame is retried until the peripheral turns error passive and
            // the driver gives up on it. In self-test mode it would have been
            // sent.
            let mut config = ctx.twai.stop();
            config.set_operating_mode(TwaiMode::Normal);
            config.set_baud_rate(twai::BaudRate::B500K);
            let mut twai = config.start();

            block!(twai.transmit(&frame)).unwrap();
            assert_eq!(
                block!(twai.transmit(&frame)),
                Err(twai::EspTwaiError::TransmissionAborted)
            );
            assert!(twai.transmit_error_count() >= 128);
            assert!(
                twai.receive().is_err(),
                "an unacknowledged frame was received"
            );

            // Back to self-test mode at another bitrate: the frame loops back
            let mut config = twai.stop();
            config.set_operating_mode(TwaiMode::SelfTest);
            config.set_baud_rate(twai::BaudRate::B250K);
            let mut twai = config.start();

            let (rx, tx) = twai.split_mut();
            block!(tx.transmit(&frame)).unwrap();
            let received = block!(rx.receive()).unwrap();
            assert_eq!(received.data(), &[1, 2, 3]);

            // The borrowed halves are gone: the driver can be stopped again
            let _config = twai.stop();
        }

        fn no_init() {}

        #[test(init = no_init)]
        // Make sure we don't hang when writing to a bus with no receivers
        // also for non-async
        fn test_write_into_the_void() {
            let peripherals = esp_hal::init(esp_hal::Config::default());
            hil_test::init_logger!(peripherals);

            // The bus is permanently recessive, so every transmission attempt
            // fails immediately (a transmitted dominant bit reads back
            // recessive) and drives the peripheral into the error-passive
            // state, at which point the driver must give up on the pending
            // frame.
            let config = twai::TwaiConfiguration::new(
                peripherals.TWAI0,
                Level::High,
                NoPin,
                twai::BaudRate::B1000K,
                TwaiMode::Normal,
            );

            let mut twai = config.start();

            let frame = EspTwaiFrame::new(StandardId::new(5).unwrap(), b"12345678").unwrap();

            block!(twai.transmit(&frame)).unwrap();
            assert_eq!(
                block!(twai.transmit(&frame)),
                Err(twai::EspTwaiError::TransmissionAborted)
            );
        }
    }

    #[embedded_test::tests(default_timeout = 3, executor = hil_test::Executor::new())]
    mod async_tests {
        use esp_hal::gpio::{Level, NoPin};

        use super::*;

        #[init]
        async fn init() -> Context<Async> {
            let peripherals = esp_hal::init(esp_hal::Config::default());
            hil_test::init_logger!(peripherals);

            let (loopback_pin, _) = hil_test::common_test_pins!(peripherals);

            let (rx, tx) = unsafe { loopback_pin.split() };

            let config = twai::TwaiConfiguration::new(
                peripherals.TWAI0,
                rx,
                tx,
                twai::BaudRate::B1000K,
                TwaiMode::SelfTest,
            );

            let timg0 = TimerGroup::new(peripherals.TIMG0);

            esp_rtos::start(timg0.timer0);

            let twai = config.into_async().start();

            Context { twai }
        }

        async fn transmit_frames(ctx: &mut Context<Async>, frame: &EspTwaiFrame, count: usize) {
            for _ in 0..count {
                ctx.twai.transmit_async(frame).await.unwrap();
            }
        }

        async fn receive_frames(ctx: &mut Context<Async>, expected_count: usize) {
            let mut received_count = 0;
            let mut iterations = 0;

            while received_count < expected_count {
                match ctx.twai.receive_async().await {
                    Ok(_) => received_count += 1,
                    Err(esp_hal::twai::EspTwaiError::EmbeddedHAL(ErrorKind::Overrun)) => {
                        received_count += 1;
                    }
                    Err(err) => panic!("{:#?}", err),
                }
                iterations += 1;
            }

            assert_eq!(expected_count, iterations, "receive_async loop iterations");
            assert_ne!(received_count, 0, "received_count");
        }

        #[test]
        async fn test_async_transmit_and_receive(mut ctx: Context<Async>) {
            let frame =
                EspTwaiFrame::new_self_reception(StandardId::new(0).unwrap(), b"12345678").unwrap();
            transmit_frames(&mut ctx, &frame, 31).await;
            receive_frames(&mut ctx, 31).await;
        }

        #[test]
        // regression test for https://github.com/esp-rs/esp-hal/issues/4235
        async fn test_buffer_overrun_on_empty_queue(mut ctx: Context<Async>) {
            let frame =
                EspTwaiFrame::new_self_reception(StandardId::new(0).unwrap(), b"12345678").unwrap();

            interrupt::disable(Cpu::ProCpu, TWAI0);

            const NUM_SENT_FRAMES: usize = 10;
            for _ in 0..NUM_SENT_FRAMES {
                block!(ctx.twai.transmit(&frame)).unwrap();
            }

            interrupt::enable(TWAI0, Priority3);

            const NUM_ASYNC_SENT_FRAMES: usize = 20;
            transmit_frames(&mut ctx, &frame, NUM_ASYNC_SENT_FRAMES).await;

            receive_frames(&mut ctx, NUM_SENT_FRAMES + NUM_ASYNC_SENT_FRAMES).await;
        }

        #[test]
        async fn test_overruns_are_counted(mut ctx: Context<Async>) {
            let frame =
                EspTwaiFrame::new_self_reception(StandardId::new(0).unwrap(), b"12345678").unwrap();

            // Nothing drains the receive FIFO while the interrupt is off, so
            // it overruns
            interrupt::disable(Cpu::ProCpu, TWAI0);
            const SENT: usize = 10;
            for _ in 0..SENT {
                block!(ctx.twai.transmit(&frame)).unwrap();
            }
            interrupt::enable(TWAI0, Priority3);

            // Let the handler run, then take everything it queued
            transmit_frames(&mut ctx, &frame, 1).await;
            let mut overruns = 0;
            for _ in 0..SENT + 1 {
                match ctx.twai.receive_async().await {
                    Ok(_) => {}
                    Err(esp_hal::twai::EspTwaiError::EmbeddedHAL(ErrorKind::Overrun)) => {
                        overruns += 1
                    }
                    Err(err) => panic!("{:#?}", err),
                }
            }

            assert!(overruns > 0, "the FIFO did not overrun");
            assert_eq!(ctx.twai.error_counts().overrun, overruns);
            assert_eq!(ctx.twai.error_counts().bit, 0);
        }

        fn no_init() {}

        #[test(init = no_init)]
        // Regression test for https://github.com/esp-rs/esp-hal/issues/5307
        async fn test_write_into_the_void() {
            let peripherals = esp_hal::init(esp_hal::Config::default());
            hil_test::init_logger!(peripherals);

            let timg0 = TimerGroup::new(peripherals.TIMG0);
            esp_rtos::start(timg0.timer0);

            // The bus is permanently recessive, so every transmission attempt
            // fails immediately (a transmitted dominant bit reads back
            // recessive) and drives the peripheral into the error-passive
            // state, at which point the driver must give up on the pending
            // frame.
            let config = twai::TwaiConfiguration::new(
                peripherals.TWAI0,
                Level::High,
                NoPin,
                twai::BaudRate::B1000K,
                TwaiMode::Normal,
            );

            let mut twai = config.into_async().start();

            let frame = EspTwaiFrame::new(StandardId::new(5).unwrap(), b"12345678").unwrap();

            assert_eq!(
                twai.transmit_async(&frame).await,
                Err(twai::EspTwaiError::TransmissionAborted)
            );

            // Every attempt read its first dominant bit back recessive: bit
            // errors, one per attempt until the controller went error passive
            let counts = twai.error_counts();
            assert!(counts.bit > 0, "{:?}", counts);
            assert_eq!(counts.acknowledge, 0, "{:?}", counts);
        }
    }
}

#[cfg(lp_timer_driver_supported)]
#[embedded_test::tests(default_timeout = 3)]
mod lp_timekeeping {
    use esp_hal::{
        rtc_cntl::Rtc,
        time::{Duration, Instant},
    };

    #[init]
    fn init() -> Rtc<'static> {
        let peripherals = esp_hal::init(esp_hal::Config::default());
        hil_test::init_logger!(peripherals);

        Rtc::new(peripherals.RTC_TIMER)
    }

    #[test]
    fn returns_correct_timestamp(rtc: Rtc<'static>) {
        let start_rtc = rtc.time_since_power_up();
        let start_instant = Instant::now();
        while start_instant.elapsed() < Duration::from_millis(10) {}

        let rtc_duration = rtc.time_since_power_up() - start_rtc;
        assert!(
            rtc_duration > Duration::from_millis(5),
            "RTC only advanced by {:?}",
            rtc_duration
        );

        // Each gap spans several RTC ticks on every chip, so each read must be newer than the
        // previous one. The varying gap moves the read across the slow-clock period.
        let mut seed = 1u32;
        let mut previous = rtc.time_since_power_up();
        for _ in 0..2000 {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let gap = Duration::from_micros(50 + (seed >> 28) as u64);
            let start = Instant::now();
            while start.elapsed() < gap {}

            let now = rtc.time_since_power_up();
            assert!(now > previous, "stale RTC read: {:?}", now);
            previous = now;
        }
    }
}

#[cfg(assist_debug_has_region_monitor)]
#[embedded_test::tests(default_timeout = 3)]
mod assist_debug {
    #[cfg(all(multi_core, soc_has_cpu_ctrl))]
    use core::hint::spin_loop;
    use core::ptr::addr_of;

    #[cfg(all(multi_core, soc_has_cpu_ctrl))]
    use esp_hal::system::{CpuControl, Stack};
    use esp_hal::{assist_debug::DebugAssist, peripherals::Peripherals};
    use hil_test::mk_static;

    #[esp_hal::ram]
    fn monitored_write(address: u32) {
        unsafe { (address as *mut u32).write_volatile(0x1234_5678) };
    }

    fn assert_pc_in_ram(pc: u32) {
        unsafe extern "C" {
            static _rwtext_start: u8;
            static _rwtext_end: u8;
        }

        let code = addr_of!(_rwtext_start) as u32..addr_of!(_rwtext_end) as u32;
        assert!(
            code.contains(&pc),
            "captured PC {pc:#x} is outside RAM code"
        );
    }

    #[init]
    fn init() -> Peripherals {
        esp_hal::init(esp_hal::Config::default())
    }

    #[test]
    fn region_monitor_pc(p: Peripherals) {
        hil_test::init_logger!(p);
        let address = mk_static!(u32, 0) as *mut u32 as u32;
        let mut da = DebugAssist::new(p.ASSIST_DEBUG);
        da.enable_region0_monitor(address, address + size_of::<u32>() as u32, false, true);

        monitored_write(address);
        assert!(da.is_region0_monitor_interrupt_set());
        let pc = da.region_monitor_pc();
        da.disable_region0_monitor();
        da.clear_region0_monitor_interrupt();

        assert_pc_in_ram(pc);
    }

    #[cfg(all(multi_core, soc_has_cpu_ctrl))]
    #[test]
    fn core1_region_monitor_pc(p: Peripherals) {
        hil_test::init_logger!(p);
        let address = mk_static!(u32, 0) as *mut u32 as u32;
        let mut da = DebugAssist::new(p.ASSIST_DEBUG);
        da.enable_core1_region0_monitor(address, address + size_of::<u32>() as u32, false, true);

        let mut cpu_control = CpuControl::new(p.CPU_CTRL);
        let stack = mk_static!(Stack<8192>, Stack::new());
        let _guard = cpu_control
            .start_app_core(stack, move || {
                monitored_write(address);
                loop {
                    spin_loop();
                }
            })
            .unwrap();

        while !da.is_core1_region0_monitor_interrupt_set() {
            spin_loop();
        }
        let pc = da.core1_region_monitor_pc();
        da.disable_core1_region0_monitor();
        da.clear_core1_region0_monitor_interrupt();

        assert_pc_in_ram(pc);
    }
}

#[cfg(sdmmc_has_gpio_matrix)]
#[embedded_test::tests(default_timeout = 3)]
mod sdmmc_slot_drop {
    use esp_hal::{
        gpio::{OutputSignal, Pin},
        peripherals::GPIO,
        sdmmc::{Config, SdHostController, SlotConfig},
    };

    fn is_plain_gpio_output(pin: u8) -> bool {
        GPIO::regs()
            .func_out_sel_cfg(pin as usize)
            .read()
            .out_sel()
            .bits()
            == OutputSignal::GPIO as _
    }

    #[test]
    fn dropped_slot_disconnects_its_pins() {
        let peripherals = esp_hal::init(esp_hal::Config::default());

        let (mut cmd, _) = hil_test::common_test_pins!(peripherals);
        let cmd_pin = cmd.number();

        let controller = SdHostController::new(peripherals.SDHOST, Config::default()).unwrap();
        // Slot 1 uses the GPIO matrix on each chip that has one.
        let mut slot_peri = peripherals.SDMMC_SLOT1;
        let slot = controller
            .slot(slot_peri.reborrow(), SlotConfig::default())
            .with_cmd(cmd.reborrow());
        assert!(!is_plain_gpio_output(cmd_pin));

        core::mem::drop(slot);
        assert!(is_plain_gpio_output(cmd_pin));

        let slot = controller
            .slot(slot_peri.reborrow(), SlotConfig::default())
            .with_cmd(cmd.reborrow());
        assert!(!is_plain_gpio_output(cmd_pin));
        core::mem::drop(slot);
        assert!(is_plain_gpio_output(cmd_pin));
    }
}

#[cfg(esp32p4)]
#[embedded_test::tests(default_timeout = 10, executor = hil_test::Executor::new())]
mod sdmmc {
    use block_device_adapters::BufStream;
    use embassy_time::Delay;
    use embedded_fatfs::{FileSystem, FsOptions, ReadWriteSeek};
    use embedded_io_async::{Read, Seek, SeekFrom, Write};
    use embedded_partitions::mbr::Scheme;
    use esp_hal::{
        Async,
        sdmmc::{Config, DelayPhase, SdHostController, Slot, SlotConfig},
        timer::timg::TimerGroup,
    };
    use hil_test::mk_static;
    use sdio::{BlockDevice, sd::Card};

    type SdCard = BlockDevice<Card, Slot<'static, 0, Async>, Delay, 512>;

    const CARD_HZ: u32 = 40_000_000;

    // The test writes the file only when it is missing, to limit wear on the card.
    const TEST_FILE: &str = "ESPHIL.TXT";

    // Spans several 512-byte blocks, so reads use the multi-block path.
    const FILE_LEN: usize = 2048;

    // The prime modulus keeps the pattern from lining up with block boundaries.
    const fn pattern_byte(i: usize) -> u8 {
        (i % 251) as u8
    }

    fn expected() -> [u8; FILE_LEN] {
        core::array::from_fn(pattern_byte)
    }

    #[derive(Clone, Copy)]
    enum ReadMethod {
        ReadToEnd,
        ReadExact,
        Chunked,
        Seek,
    }

    #[init]
    async fn init() -> SdCard {
        let peripherals = esp_hal::init(esp_hal::Config::default());
        hil_test::init_logger!(peripherals);

        let timg0 = TimerGroup::new(peripherals.TIMG0);
        esp_rtos::start(timg0.timer0);

        let controller = mk_static!(
            SdHostController<'static>,
            SdHostController::new(peripherals.SDHOST, Config::default()).unwrap()
        );
        let slot = controller
            .slot(
                peripherals.SDMMC_SLOT0,
                SlotConfig::default().with_input_delay_phase(DelayPhase::_0),
            )
            .with_clk(peripherals.GPIO43)
            .with_cmd(peripherals.GPIO44)
            .with_data0(peripherals.GPIO39)
            .with_data1(peripherals.GPIO40)
            .with_data2(peripherals.GPIO41)
            .with_data3(peripherals.GPIO42)
            .into_async();

        BlockDevice::new_sd_card(slot, CARD_HZ, Delay)
            .await
            .unwrap()
    }

    async fn run_on_volume(card: &mut SdCard, method: ReadMethod) {
        let stream = BufStream::<_, 512>::new(card);
        match Scheme::open(stream).await.unwrap() {
            Scheme::Mbr(mut mbr) => {
                let idx = mbr
                    .iter_used()
                    .find(|(_, p)| p.is_fat())
                    .map(|(i, _)| i)
                    .expect("no FAT partition found");
                check_file(mbr.open_partition(idx).await.unwrap(), method).await;
            }
            Scheme::Superfloppy(io) => check_file(io, method).await,
            Scheme::Unknown(_) => panic!("unrecognised volume layout"),
        }
    }

    async fn check_file<IO: ReadWriteSeek>(io: IO, method: ReadMethod) {
        let expected = expected();
        let fs = FileSystem::new(io, FsOptions::new()).await.unwrap();
        {
            let root = fs.root_dir();

            match root.open_file(TEST_FILE).await {
                Ok(_) => {}
                Err(embedded_fatfs::Error::NotFound) => {
                    let mut file = root.create_file(TEST_FILE).await.unwrap();
                    file.write_all(&expected).await.unwrap();
                    file.flush().await.unwrap();
                }
                Err(e) => panic!("open_file failed: {:?}", e),
            }

            let mut file = root.open_file(TEST_FILE).await.unwrap();
            let mut buf = [0u8; FILE_LEN + 1];
            match method {
                ReadMethod::ReadToEnd => {
                    let mut len = 0;
                    loop {
                        match file.read(&mut buf[len..]).await.unwrap() {
                            0 => break,
                            n => len += n,
                        }
                    }
                    assert_eq!(len, FILE_LEN);
                    assert_eq!(&buf[..len], &expected[..]);
                }
                ReadMethod::ReadExact => {
                    file.read_exact(&mut buf[..FILE_LEN]).await.unwrap();
                    assert_eq!(&buf[..FILE_LEN], &expected[..]);
                    assert_eq!(file.read(&mut buf).await.unwrap(), 0);
                }
                ReadMethod::Chunked => {
                    // 100 bytes does not divide the block size, so chunks cross block boundaries.
                    for (i, chunk) in buf[..FILE_LEN].chunks_mut(100).enumerate() {
                        file.read_exact(chunk).await.unwrap();
                        let start = i * 100;
                        assert_eq!(chunk, &expected[start..start + chunk.len()]);
                    }
                }
                ReadMethod::Seek => {
                    file.seek(SeekFrom::Start(700)).await.unwrap();
                    file.read_exact(&mut buf[..1000]).await.unwrap();
                    assert_eq!(&buf[..1000], &expected[700..1700]);

                    file.seek(SeekFrom::End(-10)).await.unwrap();
                    file.read_exact(&mut buf[..10]).await.unwrap();
                    assert_eq!(&buf[..10], &expected[FILE_LEN - 10..]);

                    file.seek(SeekFrom::Start(0)).await.unwrap();
                    file.read_exact(&mut buf[..10]).await.unwrap();
                    assert_eq!(&buf[..10], &expected[..10]);
                }
            }
        }
        fs.unmount().await.unwrap();
    }

    #[test]
    async fn read_to_end(mut card: SdCard) {
        run_on_volume(&mut card, ReadMethod::ReadToEnd).await;
    }

    #[test]
    async fn read_exact(mut card: SdCard) {
        run_on_volume(&mut card, ReadMethod::ReadExact).await;
    }

    #[test]
    async fn read_in_chunks(mut card: SdCard) {
        run_on_volume(&mut card, ReadMethod::Chunked).await;
    }

    #[test]
    async fn seek_and_read(mut card: SdCard) {
        run_on_volume(&mut card, ReadMethod::Seek).await;
    }
}
