//! I2C test
//!
//! Master and slave tests use the runner's I2C pins.

//% CHIP_FILTER: i2c_master_driver_supported
//% FEATURES: unstable embassy
//% FEATURES(busy_poll):
//% FEATURES(embassy_time): esp-hal/embassy-time-05

#![no_std]
#![no_main]
#![cfg_attr(esp32s3, feature(asm_experimental_arch))]

use embassy_futures::select::{Either, select};
use embassy_time::{Duration, Ticker};
use esp_hal::{
    Async,
    Blocking,
    i2c::master::{
        AcknowledgeCheckFailedReason,
        Config,
        Error,
        I2c,
        I2cAddress,
        Operation,
        SoftwareTimeout,
    },
    interrupt::Priority,
    peripherals::FROM_CPU_INTR2,
    time,
    timer::timg::TimerGroup,
};
use esp_rtos::embassy::InterruptExecutor;
use hil_test::mk_static;

struct Context {
    interrupt: FROM_CPU_INTR2<'static>,
    i2c: I2c<'static, Blocking>,
}

fn _async_driver_is_compatible_with_blocking_ehal() {
    fn _with_driver(driver: I2c<'static, Async>) {
        _with_ehal(driver);
    }

    fn _with_ehal(_: impl embedded_hal::i2c::I2c) {}
}

// HIL test device (MCP4725):
const DUT_ADDRESS: u8 = 0x60;
// Fast-mode write setting DAC code 0x800 (2048). On readback, bytes 1 and 2 carry
// D11:D4 = 0x80 and D3:D0 << 4 = 0x00.
const WRITE_COMMAND: &[u8] = &[0x08, 0x00];

const NON_EXISTENT_ADDRESS: u8 = 0x6b;

#[embassy_executor::task]
async fn waiting_blocking_task() {
    esp_hal::delay::Delay::new().delay_millis(10);
}

fn pull_scl_low() {
    let scl = cfg_select! {
        esp32p4 => esp_hal::gpio::InputSignal::I2C0_SCL,
        _ => esp_hal::gpio::InputSignal::I2CEXT0_SCL,
    };
    scl.connect_to(&esp_hal::gpio::Level::Low);
}

#[embedded_test::tests(default_timeout = 3, executor = hil_test::Executor::new())]
mod tests {
    use esp_hal::gpio::{DriveMode, Flex, OutputConfig, Pull};

    use super::*;

    #[init]
    fn init() -> Context {
        let peripherals = esp_hal::init(esp_hal::Config::default());
        hil_test::init_logger!(peripherals);

        let timg0 = TimerGroup::new(peripherals.TIMG0);
        esp_rtos::start(timg0.timer0);
        let (sda, scl) = hil_test::i2c_pins!(peripherals);

        // Test that the pin can be explicitly configured using Flex:
        let mut scl = Flex::new(scl);
        scl.apply_output_config(
            &OutputConfig::default()
                .with_drive_mode(DriveMode::OpenDrain)
                .with_pull(Pull::Up),
        );
        scl.set_input_enable(true);
        scl.set_output_enable(true);
        scl.set_high();

        // Create a new peripheral object with the described wiring and standard
        // I2C clock speed:
        let i2c = I2c::new(peripherals.I2C0, Config::default())
            .unwrap()
            .with_sda(sda)
            .with_scl(scl);

        Context {
            i2c,
            interrupt: peripherals.FROM_CPU_INTR2,
        }
    }

    #[test]
    fn invalid_address_returns_error(mut ctx: Context) {
        assert_eq!(
            ctx.i2c.write(0x80, &[]),
            Err(Error::AddressInvalid(I2cAddress::SevenBit(0x80)))
        );
        assert_eq!(
            ctx.i2c.read(0x80, &mut [0; 1]),
            Err(Error::AddressInvalid(I2cAddress::SevenBit(0x80)))
        );
        assert_eq!(
            ctx.i2c.write_read(0x80, &[0x77], &mut [0; 1]),
            Err(Error::AddressInvalid(I2cAddress::SevenBit(0x80)))
        );
    }

    #[test]
    fn empty_write_returns_ack_error_for_unknown_address(mut ctx: Context) {
        // on some chips we can determine the ack-check-failed reason but not on all
        // chips
        let reason = if cfg!(any(esp32, esp32s2, esp32c2, esp32c3)) {
            AcknowledgeCheckFailedReason::Unknown
        } else {
            AcknowledgeCheckFailedReason::Address
        };

        assert_eq!(
            ctx.i2c.write(NON_EXISTENT_ADDRESS, &[]),
            Err(Error::AcknowledgeCheckFailed(reason))
        );

        assert_eq!(ctx.i2c.write(DUT_ADDRESS, &[]), Ok(()));
    }

    #[test]
    fn test_read(mut ctx: Context) {
        let mut read_data = [0u8; 5];

        // have a failing read which might could leave the peripheral in an undesirable
        // state
        ctx.i2c
            .write_read(NON_EXISTENT_ADDRESS, &[0xaa], &mut read_data)
            .expect_err("Expected error for non-existent address");

        // do the real read which should succeed
        ctx.i2c
            .write_read(DUT_ADDRESS, WRITE_COMMAND, &mut read_data)
            .unwrap();

        assert_eq!((read_data[1], read_data[2] & 0xf0), (0x80, 0x00));
    }

    #[test]
    fn test_read_with_transactions(mut ctx: Context) {
        let mut read_data = [0u8; 5];

        // do the real read which should succeed
        ctx.i2c
            .transaction(
                DUT_ADDRESS,
                &mut [
                    Operation::Write(WRITE_COMMAND),
                    Operation::Read(&mut read_data),
                ],
            )
            .unwrap();

        assert_eq!((read_data[1], read_data[2] & 0xf0), (0x80, 0x00));
    }

    #[test]
    async fn async_empty_write_returns_ack_error_for_unknown_address(ctx: Context) {
        let mut i2c = ctx.i2c.into_async();

        // on some chips we can determine the ack-check-failed reason but not on all
        // chips
        let reason = if cfg!(any(esp32, esp32s2, esp32c2, esp32c3)) {
            AcknowledgeCheckFailedReason::Unknown
        } else {
            AcknowledgeCheckFailedReason::Address
        };

        let should_fail = i2c.write_async(NON_EXISTENT_ADDRESS, &[]).await;
        assert_eq!(should_fail, Err(Error::AcknowledgeCheckFailed(reason)));

        assert_eq!(i2c.write_async(DUT_ADDRESS, &[]).await, Ok(()));
    }

    #[test]
    async fn async_test_read(ctx: Context) {
        let mut i2c = ctx.i2c.into_async();
        let mut read_data = [0u8; 5];

        // have a failing read which might could leave the peripheral in an undesirable
        // state
        i2c.write_read_async(NON_EXISTENT_ADDRESS, &[0xaa], &mut read_data)
            .await
            .expect_err("Expected error for non-existent address");

        // do the real read which should succeed
        i2c.write_read_async(DUT_ADDRESS, WRITE_COMMAND, &mut read_data)
            .await
            .unwrap();

        assert_eq!((read_data[1], read_data[2] & 0xf0), (0x80, 0x00));
    }

    #[test]
    async fn async_test_read_with_transactions(ctx: Context) {
        let mut i2c = ctx.i2c.into_async();
        let mut read_data = [0u8; 5];

        // do the real read which should succeed
        i2c.transaction_async(
            DUT_ADDRESS,
            &mut [
                Operation::Write(WRITE_COMMAND),
                Operation::Read(&mut read_data),
            ],
        )
        .await
        .unwrap();

        assert_eq!((read_data[1], read_data[2] & 0xf0), (0x80, 0x00));
    }

    #[test]
    async fn async_cancellation(ctx: Context) {
        let mut i2c = ctx.i2c.into_async();

        // Read a lot of data to ensure that the transaction is cancelled mid-transfer.
        let mut read_data = [0u8; 220];

        for n_yield in 1..20 {
            defmt::info!("Running transaction to be cancelled");

            // Start a transaction that will be cancelled.
            let select_result = select(
                i2c.transaction_async(
                    DUT_ADDRESS,
                    &mut [
                        Operation::Write(WRITE_COMMAND),
                        Operation::Read(&mut read_data),
                    ],
                ),
                async {
                    // Let the transaction run for a tiny bit.
                    for _ in 0..n_yield {
                        embassy_futures::yield_now().await;
                    }
                },
            )
            .await;

            if matches!(select_result, Either::First(Ok(_))) {
                break;
            }

            // Assert that the I2C transaction was cancelled.
            hil_test::assert_matches!(
                select_result,
                Either::Second(_),
                "({}) Transaction completed with {:?}",
                n_yield,
                select_result
            );

            defmt::info!("Transaction cancelled");

            // Ping the device to ensure we don't randomly get an address failure in the next
            // iteration.
            _ = i2c.write_async(DUT_ADDRESS, &[]).await;
        }

        let mut read_data = [0u8; 5];
        // do the real read which should succeed
        i2c.transaction_async(
            DUT_ADDRESS,
            &mut [
                Operation::Write(WRITE_COMMAND),
                Operation::Read(&mut read_data),
            ],
        )
        .await
        .unwrap();

        assert_eq!((read_data[1], read_data[2] & 0xf0), (0x80, 0x00));
    }

    #[test]
    async fn test_timeout_when_scl_kept_low(ctx: Context) {
        let mut i2c = ctx.i2c.into_async();

        i2c.apply_config(
            &Config::default()
                .with_software_timeout(SoftwareTimeout::PerByte(time::Duration::from_millis(10))),
        )
        .unwrap();

        pull_scl_low();

        let mut read_data = [0u8; 5];
        // will run into an error but it should return at least
        i2c.write_read(DUT_ADDRESS, WRITE_COMMAND, &mut read_data)
            .expect_err("Expected timeout error");
    }

    #[test]
    #[cfg(i2c_master_has_fsm_timeouts)]
    async fn test_timeout_when_scl_kept_low_with_fsm_timeout(ctx: Context) {
        let mut i2c = ctx.i2c.into_async();

        i2c.apply_config(
            &Config::default()
                .with_scl_st_timeout(esp_hal::i2c::master::FsmTimeout::new_const::<16>()),
        )
        .unwrap();

        pull_scl_low();

        let mut read_data = [0u8; 5];
        // will run into an error but it should return at least
        i2c.write_read(DUT_ADDRESS, WRITE_COMMAND, &mut read_data)
            .expect_err("Expected timeout error");
    }

    #[test]
    async fn async_test_timeout_when_scl_kept_low(ctx: Context) {
        let mut i2c = ctx.i2c.into_async();

        i2c.apply_config(
            &Config::default()
                .with_software_timeout(SoftwareTimeout::PerByte(time::Duration::from_millis(10))),
        )
        .unwrap();

        pull_scl_low();

        let mut read_data = [0u8; 5];
        // will run into an error but it should return at least
        i2c.write_read_async(DUT_ADDRESS, WRITE_COMMAND, &mut read_data)
            .await
            .expect_err("Expected timeout error");
    }

    #[test]
    #[timeout(10)]
    async fn no_timeout_when_preempted_for_long_time(ctx: Context) {
        let mut i2c = ctx.i2c.into_async();

        let interrupt_executor =
            mk_static!(InterruptExecutor<2>, InterruptExecutor::new(ctx.interrupt));

        let spawner = interrupt_executor.start(Priority::Priority3);

        let mut ticker = Ticker::every(Duration::from_millis(10));
        for i in 0..100 {
            let mut read_data = [0u8; 5];
            let result = embassy_futures::join::join(
                i2c.write_read_async(DUT_ADDRESS, WRITE_COMMAND, &mut read_data),
                async {
                    for _ in 0..4 {
                        spawner.spawn(waiting_blocking_task().unwrap());
                        embassy_futures::yield_now().await;
                    }
                },
            )
            .await;

            assert!(
                result.0.is_ok(),
                "I2C read failed: {:?} in iteration {}",
                result.0,
                i
            );

            ticker.next().await;
        }
    }
    #[test]
    // Only APB is supported on v1, so skip the test for that version.
    #[cfg(not(i2c_master_version = "1"))]
    fn test_read_with_different_clock_sources(mut ctx: Context) {
        use esp_hal::i2c::master::ClockSource;

        // Bus frequency in kHz for each clock source.
        let configs = cfg_select! {
            any(i2c_master_version = "3", i2c_master_version = "4") => {
                [(ClockSource::Xtal, 100), (ClockSource::RcFast, 100)]
            }
            // At 100 kHz the 1 MHz REF_TICK leaves 5 ticks per half SCL cycle, which
            // puts the SDA sample point no later than the end of the SCL
            // wait-high period.
            _ => [(ClockSource::Apb, 100), (ClockSource::RefTick, 50)],
        };

        for (clock_source, khz) in configs {
            ctx.i2c
                .apply_config(
                    &Config::default()
                        .with_clock_source(clock_source)
                        .with_frequency(time::Rate::from_khz(khz)),
                )
                .unwrap_or_else(|e| panic!("{:?}: failed to apply {:?}", e, clock_source));

            let mut read_data = [0u8; 5];
            ctx.i2c
                .write_read(DUT_ADDRESS, WRITE_COMMAND, &mut read_data)
                .unwrap_or_else(|e| panic!("{:?}: failed to read with {:?}", e, clock_source));

            assert_eq!(
                (read_data[1], read_data[2] & 0xf0),
                (0x80, 0x00),
                "{:?}: read {:?}",
                clock_source,
                read_data
            );
        }
    }

    // Verify that `force_scl_low(true)` drives SCL low, blocking all I2C
    // clocking, and that `force_scl_low(false)` releases the line and
    // restores normal operation.
    #[test]
    fn test_force_scl_low(mut ctx: Context) {
        ctx.i2c
            .apply_config(
                &Config::default().with_software_timeout(SoftwareTimeout::PerByte(
                    time::Duration::from_millis(10),
                )),
            )
            .unwrap();

        ctx.i2c.force_scl_low(true);
        assert_eq!(
            ctx.i2c.write(DUT_ADDRESS, &[]),
            Err(Error::Timeout),
            "expected Timeout with SCL held low by pd_en"
        );

        ctx.i2c.force_scl_low(false);
        ctx.i2c.apply_config(&Config::default()).unwrap();

        let mut read_data = [0u8; 5];
        ctx.i2c
            .write_read(DUT_ADDRESS, WRITE_COMMAND, &mut read_data)
            .expect("bus should work normally after releasing SCL");
        assert_eq!((read_data[1], read_data[2] & 0xf0), (0x80, 0x00));
    }

    // Verify that `force_sda_low(true)` drives SDA low and that
    // `force_sda_low(false)` releases the line and restores normal operation.
    #[test]
    fn test_force_sda_low(mut ctx: Context) {
        ctx.i2c
            .apply_config(
                &Config::default().with_software_timeout(SoftwareTimeout::PerByte(
                    time::Duration::from_millis(10),
                )),
            )
            .unwrap();

        ctx.i2c.force_sda_low(true);
        let mut data = [0xFFu8; 5];
        let result = ctx.i2c.write_read(DUT_ADDRESS, WRITE_COMMAND, &mut data);
        // force_sda_low must have observable effect: either the
        // transaction failed, or it "succeeded" but with all-zero data.
        assert!(
            result.is_err() || data == [0u8; 5],
            "force_sda_low had no observable effect: got Ok with non-zero data {:?}",
            data
        );

        ctx.i2c.force_sda_low(false);
        ctx.i2c.apply_config(&Config::default()).unwrap();

        let mut read_data = [0u8; 5];
        ctx.i2c
            .write_read(DUT_ADDRESS, WRITE_COMMAND, &mut read_data)
            .expect("bus should work normally after releasing SDA");
        assert_eq!((read_data[1], read_data[2] & 0xf0), (0x80, 0x00));
    }
}

#[cfg(lp_i2c_master_driver_supported)]
#[embedded_test::tests(default_timeout = 3)]
mod lp_i2c {
    #[cfg(lp_i2c_master_version = "lp_i2c")]
    use esp_hal::time::Rate;
    #[cfg(lp_i2c_master_version = "rtc_i2c")]
    use esp_hal::{i2c::lp_i2c::Timing, peripherals::RTC_IO, time::Duration};
    use esp_hal::{
        i2c::lp_i2c::{Config, ConfigError, Error, LpI2c},
        peripherals::LP_I2C0,
    };

    #[cfg(lp_i2c_master_version = "rtc_i2c")]
    use super::NON_EXISTENT_ADDRESS;

    fn init_peripherals() -> esp_hal::peripherals::Peripherals {
        esp_hal::init(esp_hal::Config::default())
    }

    #[init]
    fn init() -> LpI2c<'static> {
        let peripherals = init_peripherals();
        let (sda, scl) = hil_test::i2c_pins!(peripherals);
        LpI2c::new(peripherals.LP_I2C0, Config::default(), sda, scl).unwrap()
    }

    #[test(init = init_peripherals)]
    #[cfg(any(lp_i2c_master_version = "rtc_i2c", esp32p4))]
    fn drop_releases_open_drain_pads(peripherals: esp_hal::peripherals::Peripherals) {
        use esp_hal::{
            gpio::{LpPin, Pin},
            peripherals::GPIO,
        };

        #[cfg(esp32p4)]
        {
            let lp_gpio = esp_hal::peripherals::LP_GPIO::regs();
            lp_gpio.clk_en().modify(|_, w| w.reg_clk_en().set_bit());
            while lp_gpio.clk_en().read().reg_clk_en().bit_is_clear() {}
        }

        let (sda, scl) = hil_test::i2c_pins!(peripherals);
        let pads = [
            (sda.lp_number(), sda.number()),
            (scl.lp_number(), scl.number()),
        ]
        .map(|(lp, gpio)| {
            let lp_pin = cfg_select! {
                lp_i2c_master_version = "rtc_i2c" => RTC_IO::regs().pin(lp as usize),
                esp32p4 => esp_hal::peripherals::LP_GPIO::regs().pin(lp as usize),
            };
            (lp_pin, GPIO::regs().pin(gpio as usize))
        });
        for (lp, digital) in pads {
            lp.modify(|_, w| w.pad_driver().clear_bit());
            digital.modify(|_, w| w.pad_driver().set_bit());
        }

        let i2c = LpI2c::new(peripherals.LP_I2C0, Config::default(), sda, scl).unwrap();
        for (lp, _) in pads {
            assert!(lp.read().pad_driver().bit_is_set());
        }

        drop(i2c);
        for (lp, digital) in pads {
            assert!(lp.read().pad_driver().bit_is_clear());
            assert!(digital.read().pad_driver().bit_is_set());
        }
    }

    #[cfg(lp_i2c_master_version = "lp_i2c")]
    fn config_registers() -> [u32; 5] {
        let regs = LP_I2C0::regs();
        [
            regs.scl_low_period().read().bits(),
            regs.scl_high_period().read().bits(),
            regs.sda_hold().read().bits(),
            regs.sda_sample().read().bits(),
            regs.ctr().read().bits(),
        ]
    }

    #[cfg(lp_i2c_master_version = "rtc_i2c")]
    fn config_registers() -> [u32; 6] {
        let regs = LP_I2C0::regs();
        [
            regs.scl_low().read().bits(),
            regs.scl_high().read().bits(),
            regs.sda_duty().read().bits(),
            regs.scl_start_period().read().bits(),
            regs.scl_stop_period().read().bits(),
            regs.to().read().bits(),
        ]
    }

    #[test]
    fn validates_addresses(mut i2c: LpI2c<'static>) {
        assert_eq!(i2c.write(0x80, 0x10, &[]), Err(Error::AddressInvalid));
        assert_eq!(i2c.write(0x80, 0x10, &[0xa5]), Err(Error::AddressInvalid));
        assert_eq!(i2c.read(0x80, 0x10, &mut []), Err(Error::AddressInvalid));
        assert_eq!(i2c.read(0x80, 0x10, &mut [0]), Err(Error::AddressInvalid));

        #[cfg(lp_i2c_master_version = "rtc_i2c")]
        {
            assert_eq!(i2c.write(0x80, 0x10, &[0; 254]), Err(Error::AddressInvalid));
            assert_eq!(
                i2c.write(0x7f, 0x10, &[0; 254]),
                Err(Error::TransactionSizeLimitExceeded)
            );
            let mut oversized = [0; 256];
            assert_eq!(
                i2c.read(0x80, 0x10, &mut oversized),
                Err(Error::AddressInvalid)
            );
            assert_eq!(
                i2c.read(0x7f, 0x10, &mut oversized),
                Err(Error::TransactionSizeLimitExceeded)
            );
        }
    }

    #[test]
    fn empty_read_is_a_noop(mut i2c: LpI2c<'static>) {
        let regs = LP_I2C0::regs();
        let read_setup_command = || {
            cfg_select! {
                lp_i2c_master_version = "rtc_i2c" => regs.cmd(2).read().bits(),
                _ => regs.comd(1).read().bits(),
            }
        };
        let before = read_setup_command();
        assert_eq!(i2c.read(0x7f, 0x10, &mut []), Ok(()));
        assert_eq!(read_setup_command(), before);
    }

    // The MCP4725 read times out on ESP32-S3 and gets a NACK on ESP32-C5.
    #[test]
    #[cfg(not(any(esp32s3, esp32c5)))]
    fn read_from_mcp4725(mut i2c: LpI2c<'static>) {
        use super::{DUT_ADDRESS, WRITE_COMMAND};

        // The MCP4725 has no sub-registers, but `read` always sends a register byte before the
        // repeated start.
        let mut data = [0; 5];
        i2c.read(DUT_ADDRESS, WRITE_COMMAND[0], &mut data).unwrap();

        assert_ne!(data, [0u8; 5]);
    }

    #[test]
    #[cfg(lp_i2c_master_version = "lp_i2c")]
    fn timing_uses_selected_lp_fast_clock(mut i2c: LpI2c<'static>) {
        use esp_hal::clock::ll::{self, ClockTree, LpFastClkConfig};

        let sources = cfg_select! {
            esp32c5 => [
                LpFastClkConfig::RcFast,
                LpFastClkConfig::XtalD2,
                LpFastClkConfig::Xtal,
            ],
            esp32c6 => [LpFastClkConfig::RcFastClk, LpFastClkConfig::XtalD2Clk],
            _ => [LpFastClkConfig::RcFast, LpFastClkConfig::Xtal],
        };
        let original = ClockTree::with(ll::lp_fast_clk_config).unwrap();
        let regs = LP_I2C0::regs();
        for source in sources {
            ClockTree::with(|clocks| ll::configure_lp_fast_clk(clocks, source));
            let source_hz = ll::lp_fast_clk_source_frequency(source);
            for hz in [79_999, 80_000] {
                i2c.apply_config(&Config::default().with_frequency(Rate::from_hz(hz)))
                    .unwrap();
                let half_cycle = source_hz / hz / 2;
                let wait_high = match (hz, source_hz) {
                    (79_999, _) => half_cycle / 4,
                    (80_000, 48_000_000) => 75,
                    _ => half_cycle / 2 - 2,
                };
                let high = regs.scl_high_period().read();
                assert_eq!(
                    regs.scl_low_period().read().scl_low_period().bits() as u32,
                    half_cycle - 1
                );
                assert_eq!(high.scl_high_period().bits() as u32, half_cycle - wait_high);
                assert_eq!(high.scl_wait_high_period().bits() as u32, wait_high);
            }
        }

        ClockTree::with(|clocks| ll::configure_lp_fast_clk(clocks, original));
        i2c.apply_config(&Config::default()).unwrap();
    }

    #[test]
    #[cfg(lp_i2c_master_version = "lp_i2c")]
    fn validates_frequency_limits(mut i2c: LpI2c<'static>) {
        let source = esp_hal::clock::ll::lp_fast_clk_frequency();
        let min_hz = source / 1024 + 1;
        let max_hz = source / 16;
        let before = config_registers();
        for hz in [0, min_hz - 1, max_hz + 1] {
            assert_eq!(
                i2c.apply_config(&Config::default().with_frequency(Rate::from_hz(hz))),
                Err(ConfigError::FrequencyOutOfRange)
            );
            assert_eq!(config_registers(), before);
        }
        for hz in [min_hz, max_hz] {
            i2c.apply_config(&Config::default().with_frequency(Rate::from_hz(hz)))
                .unwrap();
        }
    }

    #[test]
    #[cfg(esp32c6)]
    fn fifo_recovers_after_scl_stall(mut i2c: LpI2c<'static>) {
        use esp_hal::peripherals::LP_IO;

        use super::{DUT_ADDRESS, WRITE_COMMAND};

        let scl = LP_IO::regs().gpio(7);
        let saved = scl.read().bits();
        // Disabling the input makes the controller observe SCL low.
        scl.modify(|_, w| {
            w.fun_ie().clear_bit();
            w.mcu_ie().clear_bit()
        });
        let result = i2c.write(DUT_ADDRESS, WRITE_COMMAND[0], &WRITE_COMMAND[1..]);
        scl.write(|w| unsafe { w.bits(saved) });
        assert_eq!(result, Err(Error::TimeOut));
        let interrupts = LP_I2C0::regs().int_raw().read();
        assert!(!interrupts.scl_st_to().bit());
        assert!(!interrupts.scl_main_st_to().bit());
        i2c.write(DUT_ADDRESS, WRITE_COMMAND[0], &WRITE_COMMAND[1..])
            .unwrap();
    }

    #[test]
    #[cfg(lp_i2c_master_version = "lp_i2c")]
    fn repeated_nacks_report_ack_error(mut i2c: LpI2c<'static>) {
        let mut buf = [0u8; 1];
        for hz in [50_000, 100_000] {
            i2c.apply_config(&Config::default().with_frequency(Rate::from_hz(hz)))
                .unwrap();
            for _ in 0..20 {
                assert_eq!(
                    i2c.write(super::NON_EXISTENT_ADDRESS, 0x00, &[]),
                    Err(Error::AckCheckFailed)
                );
            }
            for _ in 0..10 {
                assert_eq!(
                    i2c.read(super::NON_EXISTENT_ADDRESS, 0x00, &mut buf),
                    Err(Error::AckCheckFailed)
                );
            }
        }
        let regs = LP_I2C0::regs();
        assert!(regs.sr().read().bus_busy().bit_is_clear());
        assert!(regs.int_raw().read().trans_complete().bit_is_clear());
    }

    #[test]
    #[cfg(lp_i2c_master_version = "lp_i2c")]
    fn empty_write_reaches_bus(mut i2c: LpI2c<'static>) {
        assert_eq!(
            i2c.write(super::NON_EXISTENT_ADDRESS, 0x10, &[]),
            Err(Error::AckCheckFailed)
        );
    }

    #[test]
    #[cfg(lp_i2c_master_version = "rtc_i2c")]
    fn rtc_empty_write_sends_register_address(mut i2c: LpI2c<'static>) {
        use super::{DUT_ADDRESS, WRITE_COMMAND};

        // Leave time for targets that stretch SCL before acknowledging.
        i2c.apply_config(&Config::default().with_timeout(Duration::from_millis(1)))
            .unwrap();
        i2c.write(DUT_ADDRESS, WRITE_COMMAND[0], &[]).unwrap();

        let regs = LP_I2C0::regs();
        let write = regs.cmd(0).read();
        let stop = regs.cmd(1).read();
        assert!(write.command_done().bit_is_set());
        assert_eq!(write.command().bits() as u8, 2);
        assert!(stop.command_done().bit_is_set());
        assert_eq!(stop.command().bits() >> 11, 3);
    }

    #[test]
    #[cfg(lp_i2c_master_version = "rtc_i2c")]
    fn rejects_rtc_timeout_before_truncation(mut i2c: LpI2c<'static>) {
        use esp_hal::clock::ll;

        let source = ll::rtc_fast_clk_frequency() as u64;
        let wrap_us = ((1u64 << 32) * 1_000_000).div_ceil(source);
        let limit_us = ((1u64 << 20) * 1_000_000).div_ceil(source);
        let config = Config::default();
        i2c.apply_config(&config.with_timeout(Duration::from_micros(limit_us - 1)))
            .unwrap();
        let before = config_registers();
        let timeout_ticks = LP_I2C0::regs().to().read().time_out().bits();
        assert_eq!(
            u64::from(timeout_ticks),
            (limit_us - 1) * source / 1_000_000
        );

        let timing = config.timing();
        let timing = timing.with_scl_start_period(timing.scl_start_period() + 1);
        let config = config.with_timing(timing);
        for micros in [limit_us, wrap_us] {
            assert_eq!(
                i2c.apply_config(&config.with_timeout(Duration::from_micros(micros))),
                Err(ConfigError::TimeoutTooLong)
            );
            assert_eq!(config_registers(), before);
        }
    }

    #[test]
    #[cfg(lp_i2c_master_version = "rtc_i2c")]
    fn validates_rtc_timing_limits(mut i2c: LpI2c<'static>) {
        let max = (1 << 20) - 1;
        let timing = Timing::default()
            .with_scl_low_period(max)
            .with_scl_high_period(max - 1)
            .with_sda_duty(max - 1)
            .with_scl_start_period(max)
            .with_scl_stop_period(max);
        i2c.apply_config(
            &Config::default()
                .with_timing(timing)
                .with_timeout(Duration::ZERO),
        )
        .unwrap();
        let before = config_registers();
        assert_eq!(before, [max, max - 1, max - 1, max, max, 0]);
        let timing = Timing::standard_mode();
        let overflow = 1 << 20;
        for timing in [
            timing.with_scl_low_period(timing.scl_low_period() + overflow),
            timing.with_scl_start_period(timing.scl_start_period() + overflow),
            timing.with_scl_stop_period(timing.scl_stop_period() + overflow),
            timing.with_scl_stop_period(timing.scl_high_period()),
            timing.with_sda_duty(timing.scl_low_period()),
            timing.with_scl_start_period(8),
            timing
                .with_scl_low_period(21)
                .with_scl_high_period(2)
                .with_sda_duty(15),
            timing.with_sda_duty(14),
        ] {
            assert_eq!(
                i2c.apply_config(&Config::default().with_timing(timing)),
                Err(ConfigError::TimingOutOfRange)
            );
            assert_eq!(config_registers(), before);
        }
    }

    #[test]
    #[cfg(lp_i2c_master_version = "rtc_i2c")]
    fn rtc_timing_presets_with_divided_clock(mut i2c: LpI2c<'static>) {
        use esp_hal::clock::ll::{self, ClockTree, RcFastClkDivNConfig};

        let original = ClockTree::with(|clocks| {
            let original = ll::rc_fast_clk_div_n_config(clocks).unwrap();
            ll::configure_rc_fast_clk_div_n(clocks, RcFastClkDivNConfig::new(3));
            original
        });
        let regs = LP_I2C0::regs();
        let config = Config::default();
        let timeout_ticks = ll::rtc_fast_clk_frequency() * 20 / 1_000_000;
        for config in [config, config.with_timing(Timing::fast_mode())] {
            i2c.apply_config(&config).unwrap();
            assert_eq!(regs.sda_duty().read().num().bits(), 15);
            assert_eq!(regs.to().read().time_out().bits(), timeout_ticks);
        }

        ClockTree::with(|clocks| ll::configure_rc_fast_clk_div_n(clocks, original));
    }

    #[test]
    #[cfg(esp32s3)]
    fn rtc_scl_timeout_applies_during_transfer(mut i2c: LpI2c<'static>) {
        for (micros, error) in [(1, Error::TimeOut), (50, Error::AckCheckFailed)] {
            i2c.apply_config(&Config::default().with_timeout(Duration::from_micros(micros)))
                .unwrap();
            assert_eq!(i2c.write(NON_EXISTENT_ADDRESS, 0x10, &[0xa5]), Err(error));
        }
    }

    #[test]
    #[cfg(esp32s3)]
    fn rtc_recovers_after_scl_stall(mut i2c: LpI2c<'static>) {
        use super::{DUT_ADDRESS, WRITE_COMMAND};

        i2c.apply_config(
            &Config::default()
                .with_timeout(Duration::from_micros(100))
                .with_software_timeout(Duration::from_millis(10)),
        )
        .unwrap();
        let scl = RTC_IO::regs().touch_pad(2);
        let saved = scl.read().bits();
        // Disabling the input makes the controller observe SCL low.
        scl.modify(|_, w| w.fun_ie().clear_bit());
        let result = i2c.write(NON_EXISTENT_ADDRESS, 0x10, &[0xa5, 0x5a]);
        scl.write(|w| unsafe { w.bits(saved) });
        assert_eq!(result, Err(Error::TimeOut));
        i2c.write(DUT_ADDRESS, WRITE_COMMAND[0], &WRITE_COMMAND[1..])
            .unwrap();
    }

    #[test]
    #[cfg(esp32s3)]
    fn rtc_recovers_after_sda_stall(mut i2c: LpI2c<'static>) {
        use esp_hal::{peripherals::SENS, time::Instant};

        use super::{DUT_ADDRESS, WRITE_COMMAND};

        let config = Config::default().with_timeout(Duration::from_millis(30));
        let sens = SENS::regs();
        let sda = RTC_IO::regs().touch_pad(3);
        let saved = sda.read().bits();
        for timeout in [Duration::ZERO, Duration::from_millis(10)] {
            i2c.apply_config(&config.with_software_timeout(timeout))
                .unwrap();
            let before = config_registers();
            // Disabling the input makes the controller observe SDA low.
            sda.modify(|_, w| w.fun_ie().clear_bit());
            let start = Instant::now();
            let result = i2c.read(NON_EXISTENT_ADDRESS, 0x10, &mut [0]);
            let elapsed = start.elapsed();
            sda.write(|w| unsafe { w.bits(saved) });
            assert_eq!(result, Err(Error::TimeOut));
            let ctrl = sens.sar_i2c_ctrl().read();
            assert!(!ctrl.sar_i2c_start().bit());
            assert!(!ctrl.sar_i2c_start_force().bit());
            assert!(
                (timeout..timeout + Duration::from_millis(5)).contains(&elapsed),
                "{elapsed:?}"
            );
            if timeout == Duration::ZERO {
                i2c.apply_config(&config).unwrap();
            }
            i2c.write(DUT_ADDRESS, WRITE_COMMAND[0], &WRITE_COMMAND[1..])
                .unwrap();
            assert_eq!(config_registers(), before);
        }

        let clock_gate = sens.sar_peri_clk_gate_conf();
        let reset = sens.sar_peri_reset_conf();
        assert!(clock_gate.read().rtc_i2c_clk_en().bit_is_set());
        assert!(reset.read().sar_rtc_i2c_reset().bit_is_clear());
        drop(i2c);
        assert!(clock_gate.read().rtc_i2c_clk_en().bit_is_clear());
        assert!(reset.read().sar_rtc_i2c_reset().bit_is_set());
    }
}

#[cfg(i2c_slave_driver_supported)]
#[embedded_test::tests(default_timeout = 3, executor = hil_test::Executor::new())]
mod i2c_slave {
    use core::{
        future::Future,
        sync::atomic::{AtomicBool, Ordering},
    };

    use embassy_time::Timer;
    #[cfg(soc_has_pcr)]
    use esp_hal::peripherals::PCR;
    use esp_hal::{
        delay::Delay,
        gpio::{
            DriveMode,
            Flex,
            Level,
            OutputConfig,
            OutputSignal as GpioOutputSignal,
            Pin,
            Pull,
            interconnect::InputSignal,
        },
        i2c::slave::{
            Command,
            Config,
            ConfigError,
            Error,
            FIFO_SIZE,
            I2cSlave,
            Instance,
            ReadStatus,
        },
        peripherals::{GPIO, I2C0, Peripherals},
    };
    use hil_test::{assert, assert_eq};

    use super::*;
    const ADDRESS: u8 = 0x55;
    const RESPONSE: [u8; 33] = *b"0123456789abcdefghijklmnopqrstuvw";
    const SECOND_RESPONSE: [u8; 4] = [0x91, 0x82, 0x73, 0x64];
    const WRITE_DATA: [u8; 4] = [0xa5, 0x5a, 0xf0, 0x0f];
    const SHORT_READ_LEN: usize = 3;
    const SHORT_READ_STATUS: ReadStatus =
        ReadStatus::LeftoverBytes((RESPONSE.len() - SHORT_READ_LEN) as u16);
    const READ_CASES: [(usize, ReadStatus); 4] = [
        (SHORT_READ_LEN, SHORT_READ_STATUS),
        (FIFO_SIZE - 1, ReadStatus::LeftoverBytes(2)),
        (FIFO_SIZE, ReadStatus::LeftoverBytes(1)),
        (RESPONSE.len(), ReadStatus::Done),
    ];
    const ACK_DELAYS_US: [u64; 4] = [0, 50, 200, 500];
    const ABORT_CASES: [(usize, Option<Command>); 3] = [
        (0, None),
        (3, Some(Command::Read)),
        (6, Some(Command::Write(WRITE_DATA.len()))),
    ];
    const TIMEOUT_CASES: [(bool, u8); 4] = [(false, 14), (true, 14), (false, 22), (true, 22)];
    const MAX_LEFTOVER_BYTES: usize = u16::MAX as usize;
    const SCL_RISE_TIME: time::Duration = time::Duration::from_micros(10);
    static LONG_RESPONSE: [u8; MAX_LEFTOVER_BYTES + 2] = [0x5a; MAX_LEFTOVER_BYTES + 2];
    static MASTER_DONE: AtomicBool = AtomicBool::new(false);
    static MASTER_PAUSED: AtomicBool = AtomicBool::new(false);

    trait TestSlave {
        async fn listen(&mut self, buffer: &mut [u8]) -> Result<Command, Error>;
        async fn respond_to_read(&mut self, buffer: &[u8]) -> Result<ReadStatus, Error>;

        fn apply_config(&mut self, config: &Config) -> Result<(), ConfigError>;
        fn switch_mode(self) -> impl TestSlave;

        async fn expect_read(&mut self, response: &[u8], expected: Result<ReadStatus, Error>) {
            assert_eq!(self.listen(&mut []).await, Ok(Command::Read));
            assert_eq!(self.respond_to_read(response).await, expected);
        }

        async fn expect_write(&mut self, buffer: &mut [u8], expected: &[u8]) {
            assert_eq!(
                self.listen(buffer).await,
                Ok(Command::Write(expected.len()))
            );
            assert_eq!(&buffer[..expected.len()], expected);
        }
    }

    impl TestSlave for I2cSlave<'_, Blocking> {
        async fn listen(&mut self, buffer: &mut [u8]) -> Result<Command, Error> {
            I2cSlave::listen(self, buffer)
        }

        async fn respond_to_read(&mut self, buffer: &[u8]) -> Result<ReadStatus, Error> {
            I2cSlave::respond_to_read(self, buffer)
        }

        fn apply_config(&mut self, config: &Config) -> Result<(), ConfigError> {
            I2cSlave::apply_config(self, config)
        }

        fn switch_mode(self) -> impl TestSlave {
            self.into_async()
        }
    }

    impl TestSlave for I2cSlave<'_, Async> {
        async fn listen(&mut self, buffer: &mut [u8]) -> Result<Command, Error> {
            self.listen_async(buffer).await
        }

        async fn respond_to_read(&mut self, buffer: &[u8]) -> Result<ReadStatus, Error> {
            self.respond_to_read_async(buffer).await
        }

        fn apply_config(&mut self, config: &Config) -> Result<(), ConfigError> {
            I2cSlave::apply_config(self, config)
        }

        fn switch_mode(self) -> impl TestSlave {
            self.into_blocking()
        }
    }

    struct Context<S = I2cSlave<'static, Blocking>> {
        slave: S,
        master: TestMaster,
        spawner: embassy_executor::SendSpawner,
    }

    impl Context {
        fn into_async(self) -> Context<I2cSlave<'static, Async>> {
            Context {
                slave: self.slave.into_async(),
                master: self.master,
                spawner: self.spawner,
            }
        }
    }

    struct SharedLine {
        input: InputSignal<'static>,
        gpio: usize,
        slave_output: u32,
    }

    impl SharedLine {
        fn configure(pin: impl Pin + 'static) -> (InputSignal<'static>, Flex<'static>) {
            let mut pin = Flex::new(pin);
            pin.set_high();
            pin.apply_output_config(
                &OutputConfig::default()
                    .with_drive_mode(DriveMode::OpenDrain)
                    .with_pull(Pull::Up),
            );
            pin.set_output_enable(true);
            (pin.peripheral_input(), pin)
        }

        fn new(input: InputSignal<'static>) -> Self {
            let gpio = input.gpio_number().unwrap() as usize;
            let line = Self {
                input,
                gpio,
                slave_output: GPIO::regs().func_out_sel_cfg(gpio).read().bits(),
            };
            line.set_gpio_latch(Level::Low);
            line
        }

        fn set_gpio_latch(&self, level: Level) {
            let regs = GPIO::regs();
            let mask = 1 << (self.gpio % 32);
            #[cfg(gpio_has_bank_1)]
            if self.gpio >= 32 {
                match level {
                    Level::High => regs.out1_w1ts().write(|w| unsafe { w.bits(mask) }),
                    Level::Low => regs.out1_w1tc().write(|w| unsafe { w.bits(mask) }),
                };
                return;
            }
            match level {
                Level::High => regs.out_w1ts().write(|w| unsafe { w.bits(mask) }),
                Level::Low => regs.out_w1tc().write(|w| unsafe { w.bits(mask) }),
            };
        }

        fn set_low(&mut self) {
            // The master's low overrides the slave. Releasing the line restores the slave's
            // open-drain output so it can ACK, return data, or stretch SCL.
            GPIO::regs().func_out_sel_cfg(self.gpio).write(|w| {
                unsafe { w.out_sel().bits(GpioOutputSignal::GPIO as _) };
                w.oen_sel().set_bit()
            });
        }

        fn set_high(&mut self) {
            GPIO::regs()
                .func_out_sel_cfg(self.gpio)
                .write(|w| unsafe { w.bits(self.slave_output) });
        }

        fn set_level(&mut self, level: Level) {
            match level {
                Level::High => self.set_high(),
                Level::Low => self.set_low(),
            }
        }

        fn is_high(&self) -> bool {
            self.input.is_input_high()
        }

        fn is_low(&self) -> bool {
            !self.is_high()
        }
    }

    impl Drop for SharedLine {
        fn drop(&mut self) {
            self.set_gpio_latch(Level::High);
        }
    }

    struct TestMaster {
        sda: SharedLine,
        scl: SharedLine,
        pause_on_read_stretch: bool,
        service_delay_us: u32,
    }

    impl TestMaster {
        async fn raise_scl(&mut self) {
            self.scl.set_high();
            if self.pause_on_read_stretch
                && I2C0::regs().int_raw().read().slave_stretch().bit_is_set()
                && I2C0::regs().sr().read().slave_rw().bit_is_set()
            {
                self.pause_on_read_stretch = false;
                pause_master().await;
            }
            // SCL can read low for SCL_RISE_TIME after release. That low level is not a stretch.
            let released = time::Instant::now();
            while self.scl.is_low() && released.elapsed() < SCL_RISE_TIME {}
            while self.scl.is_low() {
                Timer::after_micros(50).await;
            }
        }

        async fn clock(&mut self) -> bool {
            // Yield between edges so the blocking slave can service clock stretches.
            Timer::after_micros(50).await;
            self.raise_scl().await;
            Timer::after_micros(50).await;
            let bit = self.sda.is_high();
            self.scl.set_low();
            bit
        }

        async fn start(&mut self) {
            self.sda.set_high();
            Delay::new().delay_micros(50);
            self.raise_scl().await;
            Delay::new().delay_micros(50);
            self.sda.set_low();
            Delay::new().delay_micros(50);
            self.scl.set_low();
        }

        async fn stop(&mut self) {
            self.sda.set_low();
            Timer::after_micros(50).await;
            self.raise_scl().await;
            Timer::after_micros(50).await;
            self.sda.set_high();
            Timer::after_micros(50).await;
        }

        fn stop_without_yield(&mut self) {
            self.sda.set_low();
            Delay::new().delay_micros(50);
            self.scl.set_high();
            Delay::new().delay_micros(50);
            assert!(self.scl.is_high());
            self.sda.set_high();
            Delay::new().delay_micros(50);
        }

        async fn write_bits(&mut self, byte: u8, bits: u8) {
            // Busy-wait so repeated START and address match can be pending together.
            for bit in (8 - bits..8).rev() {
                self.sda.set_level(Level::from(byte & (1 << bit) != 0));
                Delay::new().delay_micros(50);
                self.raise_scl().await;
                Delay::new().delay_micros(50);
                self.scl.set_low();
            }
        }

        async fn write_byte_delayed_ack(&mut self, byte: u8, delay_us: u64) -> bool {
            self.write_bits(byte, 7).await;
            self.sda.set_level(Level::from(byte & 1 != 0));
            Delay::new().delay_micros(50);
            self.raise_scl().await;
            Delay::new().delay_micros(50);
            let status = I2C0::regs().sr().read();
            assert!(status.rxfifo_cnt().bits() > 0);
            assert!(status.slave_addressed().bit_is_set());
            assert!(I2C0::regs().int_raw().read().slave_stretch().bit_is_clear());
            // Let the slave run after FIFO insertion but before ACK stretching.
            Timer::after_micros(delay_us).await;
            self.scl.set_low();
            self.sda.set_high();
            !self.clock().await
        }

        fn delay_slave_service(&self) {
            Delay::new().delay_micros(50);
            if self.service_delay_us > 50
                && I2C0::regs().int_raw().read().slave_stretch().bit_is_set()
            {
                Delay::new().delay_micros(self.service_delay_us - 50);
            }
        }

        async fn write_byte(&mut self, byte: u8) -> bool {
            self.write_bits(byte, 8).await;

            self.sda.set_high();
            self.delay_slave_service();
            self.raise_scl().await;
            Delay::new().delay_micros(50);
            let ack = self.sda.is_low();
            self.scl.set_low();
            ack
        }

        async fn probe(&mut self, address: u8) -> bool {
            self.start().await;
            let ack = self.write_byte(address << 1).await;
            self.stop().await;
            ack
        }

        async fn read(&mut self, buffer: &mut [u8]) {
            self.start().await;
            assert!(self.write_byte((ADDRESS << 1) | 1).await);
            let length = buffer.len();
            for (index, byte) in buffer.iter_mut().enumerate() {
                self.sda.set_high();
                *byte = 0;
                for _ in 0..8 {
                    *byte = (*byte << 1) | u8::from(self.clock().await);
                }

                self.sda.set_level(Level::from(index + 1 == length));
                if index + 1 == length {
                    Timer::after_micros(50).await;
                    self.raise_scl().await;
                    // Leave NACK pending when a repeated START follows immediately.
                    Delay::new().delay_micros(50);
                    self.scl.set_low();
                } else {
                    self.clock().await;
                    if index == 0 {
                        self.delay_slave_service();
                    }
                }
            }

            self.sda.set_high();
        }

        async fn expect_read<const N: usize>(&mut self, expected: &[u8; N]) {
            let mut response = [0; N];
            self.read(&mut response).await;
            assert_eq!(&response, expected);
        }

        async fn write(&mut self, buffer: &[u8]) {
            self.start().await;
            assert!(self.write_byte(ADDRESS << 1).await);
            self.write_data(buffer).await;
        }

        async fn write_data(&mut self, buffer: &[u8]) {
            for &byte in buffer {
                assert!(self.write_byte(byte).await);
            }
        }
    }

    #[cfg(soc_has_pcr)]
    fn function_clock_enabled() -> bool {
        PCR::regs()
            .i2c_sclk_conf(0)
            .read()
            .i2c_sclk_en()
            .bit_is_set()
    }

    #[init]
    fn init() -> Peripherals {
        esp_hal::init(esp_hal::Config::default())
    }

    async fn wait_for_master() {
        while !MASTER_DONE.load(Ordering::SeqCst) {
            embassy_futures::yield_now().await;
        }
    }

    async fn wait_for_pause() {
        while !MASTER_PAUSED.load(Ordering::SeqCst) {
            embassy_futures::yield_now().await;
        }
    }

    fn assert_no_timeout() {
        let raw = I2C0::regs().int_raw().read();
        assert!(raw.time_out().bit_is_clear());
        assert!(raw.scl_st_to().bit_is_clear());
        assert!(raw.scl_main_st_to().bit_is_clear());
    }

    fn assert_scl_stretched(scl: &InputSignal<'_>) {
        // The paused master drives SCL high; allow a released line to rise.
        Delay::new().delay_micros(50);
        assert_eq!(scl.level(), Level::Low);
    }

    async fn wait_for_pending_write() {
        let regs = I2C0::regs();
        while regs.int_raw().read().slave_stretch().bit_is_clear()
            || regs.sr().read().rxfifo_cnt().bits() == 0
        {
            embassy_futures::yield_now().await;
        }
        assert_eq!(regs.sr().read().rxfifo_cnt().bits(), 1);
        assert!(!MASTER_DONE.load(Ordering::SeqCst));
    }

    async fn pause_master() {
        MASTER_PAUSED.store(true, Ordering::SeqCst);
        while MASTER_PAUSED.load(Ordering::SeqCst) {
            Timer::after_micros(50).await;
        }
    }

    fn connect_bus(
        i2c: impl Instance + 'static,
        sda: impl Pin + 'static,
        scl: impl Pin + 'static,
    ) -> (I2cSlave<'static, Blocking>, TestMaster) {
        let (sda, slave_sda) = SharedLine::configure(sda);
        let (scl, slave_scl) = SharedLine::configure(scl);
        let slave = I2cSlave::new(i2c, Config::new(ADDRESS))
            .unwrap()
            .with_sda(slave_sda)
            .with_scl(slave_scl);
        let master = TestMaster {
            sda: SharedLine::new(sda),
            scl: SharedLine::new(scl),
            pause_on_read_stretch: false,
            service_delay_us: 50,
        };
        (slave, master)
    }

    fn setup(peripherals: Peripherals) -> Context {
        hil_test::init_logger!(peripherals);
        MASTER_DONE.store(false, Ordering::SeqCst);
        MASTER_PAUSED.store(false, Ordering::SeqCst);
        let timg = TimerGroup::new(peripherals.TIMG0);
        esp_rtos::start(timg.timer0);

        let (sda, scl) = hil_test::i2c_pins!(peripherals);
        let (slave, master) = connect_bus(peripherals.I2C0, sda, scl);
        // Allow scheduler delays in the software master.
        I2C0::regs()
            .to()
            .modify(|_, w| unsafe { w.time_out_value().bits(18) });

        // The master must preempt blocking slave operations.
        let executor = mk_static!(
            InterruptExecutor<2>,
            InterruptExecutor::new(peripherals.FROM_CPU_INTR2)
        );
        Context {
            slave,
            master,
            spawner: executor.start(Priority::Priority3),
        }
    }

    #[test]
    #[cfg(i2c_slave_i2c1)]
    async fn async_i2c1_write_read(peripherals: Peripherals) {
        hil_test::init_logger!(peripherals);
        esp_rtos::start(TimerGroup::new(peripherals.TIMG0).timer0);
        let (sda, scl) = hil_test::i2c_pins!(peripherals);
        let (slave, mut master) = connect_bus(peripherals.I2C1, sda, scl);
        let mut slave = slave.into_async();

        embassy_futures::join::join(
            async {
                master.write(&WRITE_DATA).await;
                master.expect_read(&SECOND_RESPONSE).await;
                master.stop().await;
            },
            async {
                let mut data = [0; WRITE_DATA.len()];
                slave.expect_write(&mut data, &WRITE_DATA).await;
                slave
                    .expect_read(&SECOND_RESPONSE, Ok(ReadStatus::Done))
                    .await;
            },
        )
        .await;
    }

    #[test]
    #[cfg(soc_has_pcr)]
    fn function_clock_lifetime(peripherals: Peripherals) {
        hil_test::init_logger!(peripherals);
        let mut i2c = peripherals.I2C0;
        // An inherited enabled gate would hide a missing clock request.
        PCR::regs()
            .i2c_sclk_conf(0)
            .modify(|_, w| w.i2c_sclk_en().clear_bit());
        assert!(!function_clock_enabled());

        hil_test::assert_matches!(
            I2cSlave::new(i2c.reborrow(), Config::new(0x80)),
            Err(ConfigError::AddressInvalid)
        );
        assert!(!function_clock_enabled());

        for _ in 0..2 {
            let slave = I2cSlave::new(i2c.reborrow(), Config::new(ADDRESS)).unwrap();
            assert!(function_clock_enabled());
            let slave = slave.into_async();
            assert!(function_clock_enabled());
            let slave = slave.into_blocking();
            assert!(function_clock_enabled());
            drop(slave);
            assert!(!function_clock_enabled());
        }
    }

    #[test]
    fn invalid_config_preserves_state(peripherals: Peripherals) {
        hil_test::init_logger!(peripherals);
        let mut slave = I2cSlave::new(peripherals.I2C0, Config::new(ADDRESS)).unwrap();
        let regs = I2C0::regs();
        regs.data()
            .write(|w| unsafe { w.fifo_rdata().bits(WRITE_DATA[0]) });
        assert_eq!(regs.sr().read().txfifo_cnt().bits(), 1);
        let control = regs.ctr().read().bits();
        let address = regs.slave_addr().read().bits();
        assert_eq!(
            slave.apply_config(&Config::new(0x80)),
            Err(ConfigError::AddressInvalid)
        );
        assert_eq!(regs.sr().read().txfifo_cnt().bits(), 1);
        assert_eq!(regs.ctr().read().bits(), control);
        assert_eq!(regs.slave_addr().read().bits(), address);
    }

    #[embassy_executor::task]
    async fn reconfiguration_master(mut master: TestMaster) {
        Timer::after_micros(50).await;
        master.start().await;
        assert!(master.write_byte(ADDRESS << 1).await);
        master.write_bits(WRITE_DATA[0], 8).await;
        master.sda.set_high();
        pause_master().await;
        master.clock().await;
        for &byte in &WRITE_DATA[1..] {
            let _ = master.write_byte(byte).await;
        }
        master.start().await;
        assert!(master.write_byte((ADDRESS + 1) << 1).await);
        master.write_data(&SECOND_RESPONSE).await;
        master.stop().await;
        MASTER_DONE.store(true, Ordering::SeqCst);
    }

    #[test]
    async fn async_reconfiguration(peripherals: Peripherals) {
        let ctx = setup(peripherals).into_async();
        let mut slave = ctx.slave;
        ctx.spawner
            .spawn(reconfiguration_master(ctx.master).unwrap());
        wait_for_pause().await;
        slave.apply_config(&Config::new(ADDRESS + 1)).unwrap();
        #[cfg(i2c_master_has_arbitration_en)]
        assert!(I2C0::regs().ctr().read().arbitration_en().bit_is_clear());
        MASTER_PAUSED.store(false, Ordering::SeqCst);

        let mut data = [0; SECOND_RESPONSE.len()];
        slave.expect_write(&mut data, &SECOND_RESPONSE).await;
        wait_for_master().await;
    }

    #[embassy_executor::task]
    async fn read_response_master(mut master: TestMaster) {
        Timer::after_micros(50).await;
        // Preempt the slave during address and TX FIFO-empty stretches.
        master.service_delay_us = 20_000;
        for &(length, _) in &READ_CASES {
            let mut response = [0; RESPONSE.len()];
            master.read(&mut response[..length]).await;
            assert_eq!(&response[..length], &RESPONSE[..length]);
        }
        master.service_delay_us = 50;

        // Require NACK to complete the read without another event or timeout.
        I2C0::regs().int_clr().write(|w| {
            w.det_start().clear_bit_by_one();
            w.trans_complete().clear_bit_by_one();
            w.slave_stretch().clear_bit_by_one()
        });
        assert!(I2C0::regs().int_raw().read().nack().bit_is_set());
        assert_no_timeout();
        pause_master().await;

        master.expect_read(&SECOND_RESPONSE).await;
        // A later bus timeout must not replace the completed read's result.
        Delay::new().delay_millis(20);
        assert!(I2C0::regs().int_raw().read().time_out().bit_is_set());

        // Require the response to complete before STOP.
        pause_master().await;
        master.raise_scl().await;
        Timer::after_micros(200).await;
        master.scl.set_low();
        master.stop().await;

        let mut overread = [0; RESPONSE.len() + 2];
        master.read(&mut overread).await;
        assert_eq!(&overread[..RESPONSE.len()], &RESPONSE);
        assert_eq!(&overread[RESPONSE.len()..], &[0xff; 2]);

        // Let the slave process NACK before issuing repeated START.
        Timer::after_micros(200).await;

        master.expect_read(&[0xff; 2]).await;
        master.write(&[]).await;
        master.write_bits(WRITE_DATA[0], 7).await;
        // Repeated START supplies the eighth data clock before ACK.
        master.start().await;
        assert!(!master.write_byte((ADDRESS + 1) << 1).await);
        let raw = I2C0::regs().int_raw().read();
        assert!(raw.nack().bit_is_set());
        assert!(raw.det_start().bit_is_set());
        assert!(raw.trans_complete().bit_is_clear());
        assert_eq!(I2C0::regs().sr().read().rxfifo_cnt().bits(), 1);
        pause_master().await;
        master.stop().await;

        for delay_us in ACK_DELAYS_US {
            master.expect_read(&[0xff]).await;
            master.stop_without_yield();
            master.write(&[]).await;
            assert!(I2C0::regs().int_raw().read().trans_complete().bit_is_set());
            assert!(master.write_byte_delayed_ack(WRITE_DATA[0], delay_us).await);
            assert!(master.write_byte(WRITE_DATA[1]).await);
            Timer::after_micros(500).await;
            master.write_data(&WRITE_DATA[2..]).await;
            master.stop().await;
        }

        master.expect_read(&[LONG_RESPONSE[0]]).await;
        master.expect_read(&[LONG_RESPONSE[0]; 2]).await;
        master.stop().await;
        MASTER_DONE.store(true, Ordering::SeqCst);
    }

    async fn check_read_response(ctx: Context<impl TestSlave>) {
        let mut slave = ctx.slave;
        ctx.spawner.spawn(read_response_master(ctx.master).unwrap());
        let mut data = [0; WRITE_DATA.len()];

        for &(_, expected) in &READ_CASES {
            assert_eq!(slave.listen(&mut data).await, Ok(Command::Read));
            // Exercise address stretching while preparing the response.
            Delay::new().delay_micros(100);
            assert_eq!(slave.respond_to_read(&RESPONSE).await, Ok(expected));
        }

        wait_for_pause().await;
        assert_no_timeout();
        MASTER_PAUSED.store(false, Ordering::SeqCst);

        slave
            .expect_read(&SECOND_RESPONSE, Ok(ReadStatus::Done))
            .await;
        wait_for_pause().await;
        MASTER_PAUSED.store(false, Ordering::SeqCst);
        slave
            .expect_read(&RESPONSE, Ok(ReadStatus::NeedMoreBytes))
            .await;
        slave.expect_read(&[], Ok(ReadStatus::NeedMoreBytes)).await;
        slave.expect_write(&mut data, &WRITE_DATA[..1]).await;
        wait_for_pause().await;
        MASTER_PAUSED.store(false, Ordering::SeqCst);
        for _ in ACK_DELAYS_US {
            slave.expect_read(&[0xff], Ok(ReadStatus::Done)).await;
            slave.expect_write(&mut data, &WRITE_DATA).await;
        }

        for expected in [
            Err(Error::ResponseTooLong),
            Ok(ReadStatus::LeftoverBytes(u16::MAX)),
        ] {
            slave.expect_read(&LONG_RESPONSE, expected).await;
        }
        wait_for_master().await;
    }

    #[test]
    async fn blocking_read_response(peripherals: Peripherals) {
        check_read_response(setup(peripherals)).await;
    }

    #[test]
    async fn async_read_response(peripherals: Peripherals) {
        check_read_response(setup(peripherals).into_async()).await;
    }

    #[embassy_executor::task]
    async fn write_read_master(mut master: TestMaster) {
        Timer::after_micros(50).await;
        for length in [WRITE_DATA.len(), RESPONSE.len()] {
            let request = &RESPONSE[..length];
            master.write(request).await;
            master
                .expect_read(&[length as u8, request[0], request[length - 1]])
                .await;
            master.stop().await;
        }
        MASTER_DONE.store(true, Ordering::SeqCst);
    }

    async fn check_write_read(ctx: Context<impl TestSlave>) {
        let mut slave = ctx.slave;
        ctx.spawner.spawn(write_read_master(ctx.master).unwrap());

        for length in [WRITE_DATA.len(), RESPONSE.len()] {
            let mut request = [0; RESPONSE.len()];
            slave.expect_write(&mut request, &RESPONSE[..length]).await;
            let response = [length as u8, request[0], request[length - 1]];
            slave.expect_read(&response, Ok(ReadStatus::Done)).await;
        }
        wait_for_master().await;
    }

    #[test]
    async fn blocking_write_read(peripherals: Peripherals) {
        check_write_read(setup(peripherals)).await;
    }

    #[test]
    async fn async_write_read(peripherals: Peripherals) {
        check_write_read(setup(peripherals).into_async()).await;
    }

    #[embassy_executor::task]
    async fn receive_overflow_master(mut master: TestMaster) {
        Timer::after_micros(50).await;
        let overflow_data: [u8; FIFO_SIZE * 2 + 1] = core::array::from_fn(|index| index as u8);
        master.write(&overflow_data[..WRITE_DATA.len()]).await;
        master.stop().await;
        master.write(&overflow_data).await;

        master.expect_read(&SECOND_RESPONSE).await;
        master.stop().await;

        master.write(&WRITE_DATA).await;
        master.stop().await;
        MASTER_DONE.store(true, Ordering::SeqCst);
    }

    async fn check_receive_overflow(ctx: Context<impl TestSlave>) {
        let mut slave = ctx.slave;
        ctx.spawner
            .spawn(receive_overflow_master(ctx.master).unwrap());
        let mut data = [0; WRITE_DATA.len()];

        let mut request = [0xff; WRITE_DATA.len() - 1];
        assert_eq!(slave.listen(&mut request).await, Err(Error::Overflow));
        assert_eq!(request, [0, 1, 2]);
        assert_eq!(slave.listen(&mut []).await, Err(Error::Overflow));

        slave
            .expect_read(&SECOND_RESPONSE, Ok(ReadStatus::Done))
            .await;

        slave.expect_write(&mut data, &WRITE_DATA).await;
        wait_for_master().await;
    }

    #[test]
    async fn blocking_receive_overflow(peripherals: Peripherals) {
        check_receive_overflow(setup(peripherals)).await;
    }

    #[test]
    async fn async_receive_overflow(peripherals: Peripherals) {
        check_receive_overflow(setup(peripherals).into_async()).await;
    }

    #[embassy_executor::task]
    async fn hardware_overflow_master(mut master: TestMaster) {
        Timer::after_micros(50).await;
        let overflow_data = [0x5a; FIFO_SIZE + 1];
        // Disable stretching to force a hardware RX FIFO overflow.
        let regs = I2C0::regs();
        regs.scl_stretch_conf().modify(|_, w| {
            w.slave_byte_ack_ctl_en().clear_bit();
            w.slave_scl_stretch_en().clear_bit()
        });
        regs.ctr().modify(|_, w| w.conf_upgate().set_bit());
        master.write(&overflow_data).await;
        assert!(regs.int_raw().read().rxfifo_ovf().bit_is_set());
        master.stop().await;
        // Drain the full FIFO before restoring clock stretching.
        pause_master().await;
        regs.scl_stretch_conf().modify(|_, w| {
            w.slave_byte_ack_ctl_en().set_bit();
            w.slave_scl_stretch_en().set_bit()
        });
        regs.ctr().modify(|_, w| w.conf_upgate().set_bit());
        assert!(master.probe(ADDRESS).await);
        master.write(&WRITE_DATA).await;
        master.stop().await;
        MASTER_DONE.store(true, Ordering::SeqCst);
    }

    async fn check_hardware_overflow(ctx: Context<impl TestSlave>) {
        let mut slave = ctx.slave;
        ctx.spawner
            .spawn(hardware_overflow_master(ctx.master).unwrap());

        let mut request = [0; FIFO_SIZE + 1];
        assert_eq!(slave.listen(&mut request).await, Err(Error::Overflow));
        assert!(I2C0::regs().int_raw().read().slave_stretch().bit_is_clear());
        wait_for_pause().await;
        MASTER_PAUSED.store(false, Ordering::SeqCst);
        wait_for_pending_write().await;
        slave.expect_write(&mut request, &WRITE_DATA).await;
        wait_for_master().await;
    }

    #[test]
    async fn blocking_hardware_overflow(peripherals: Peripherals) {
        check_hardware_overflow(setup(peripherals)).await;
    }

    #[test]
    async fn async_hardware_overflow(peripherals: Peripherals) {
        check_hardware_overflow(setup(peripherals).into_async()).await;
    }

    #[embassy_executor::task]
    async fn consecutive_writes_master(mut master: TestMaster) {
        Timer::after_micros(50).await;
        master.write(&WRITE_DATA[..1]).await;
        let regs = I2C0::regs();
        regs.int_clr().write(|w| w.det_start().clear_bit_by_one());
        master.start().await;
        regs.int_clr()
            .write(|w| w.trans_complete().clear_bit_by_one());
        assert!(regs.int_raw().read().det_start().bit_is_set());
        assert_no_timeout();
        // Require delivery before the next address can resolve the retained match.
        pause_master().await;
        assert!(!master.write_byte((ADDRESS + 1) << 1).await);
        master.stop().await;

        master.start().await;
        assert!(master.write_byte(ADDRESS << 1).await);
        master.stop_without_yield();

        for data in [&WRITE_DATA, &SECOND_RESPONSE] {
            master.write(data).await;
            // Keep STOP pending until the following write stretches SCL.
            master.stop_without_yield();
        }
        master.write(&WRITE_DATA).await;
        master.write(&SECOND_RESPONSE).await;
        master.stop_without_yield();

        master.write(&[]).await;
        master.sda.set_high();
        Delay::new().delay_millis(20);
        assert!(I2C0::regs().int_raw().read().scl_main_st_to().bit_is_set());
        // Let the next listen recover the timed-out request after returning the write.
        while I2C0::regs().sr().read().slave_addressed().bit_is_set() {
            Timer::after_micros(50).await;
        }
        master.stop().await;
        master.expect_read(&SECOND_RESPONSE).await;
        master.stop().await;
        MASTER_DONE.store(true, Ordering::SeqCst);
    }

    async fn check_consecutive_writes(ctx: Context<impl TestSlave>) {
        let mut slave = ctx.slave;
        ctx.spawner
            .spawn(consecutive_writes_master(ctx.master).unwrap());
        let mut data = [0; WRITE_DATA.len() * 2];

        slave.expect_write(&mut data, &WRITE_DATA[..1]).await;
        wait_for_pause().await;
        assert_no_timeout();
        MASTER_PAUSED.store(false, Ordering::SeqCst);
        slave.expect_write(&mut data, &WRITE_DATA).await;
        assert_eq!(slave.listen(&mut []).await, Err(Error::Overflow));
        for expected in [&WRITE_DATA, &SECOND_RESPONSE] {
            slave.expect_write(&mut data, expected).await;
        }
        slave
            .expect_read(&SECOND_RESPONSE, Ok(ReadStatus::Done))
            .await;
        wait_for_master().await;
    }

    #[test]
    async fn blocking_consecutive_writes(peripherals: Peripherals) {
        check_consecutive_writes(setup(peripherals)).await;
    }

    #[test]
    async fn async_consecutive_writes(peripherals: Peripherals) {
        check_consecutive_writes(setup(peripherals).into_async()).await;
    }

    #[embassy_executor::task]
    async fn interrupted_write_master(mut master: TestMaster) {
        Timer::after_micros(50).await;
        for read in [false, true] {
            for prefix in [0, WRITE_DATA.len()] {
                for bits in [6, 7] {
                    master.write(&WRITE_DATA[..prefix]).await;
                    for bit in (8 - bits..8).rev() {
                        master
                            .sda
                            .set_level(Level::from(WRITE_DATA[0] & (1 << bit) != 0));
                        master.clock().await;
                    }
                    if read {
                        master.expect_read(&SECOND_RESPONSE).await;
                    } else {
                        master.stop_without_yield();
                        master.write(&[]).await;
                        assert!(master.write_byte_delayed_ack(SECOND_RESPONSE[0], 200).await);
                        master.write_data(&SECOND_RESPONSE[1..]).await;
                    }
                    master.stop().await;
                }
            }
        }
        MASTER_DONE.store(true, Ordering::SeqCst);
    }

    async fn check_interrupted_write(ctx: Context<impl TestSlave>) {
        let mut slave = ctx.slave;
        ctx.spawner
            .spawn(interrupted_write_master(ctx.master).unwrap());
        let mut data = [0; WRITE_DATA.len() + 1];
        for read in [false, true] {
            for prefix in [0, WRITE_DATA.len()] {
                for bits in [6, 7] {
                    // The boundary supplies the eighth clock after seven data bits.
                    let length = prefix + usize::from(bits == 7);
                    let mut expected = [0; WRITE_DATA.len() + 1];
                    expected[..prefix].copy_from_slice(&WRITE_DATA[..prefix]);
                    expected[prefix] = if read {
                        WRITE_DATA[0]
                    } else {
                        WRITE_DATA[0] & !1
                    };
                    if length > 0 {
                        slave.expect_write(&mut data, &expected[..length]).await;
                    }
                    if read {
                        slave
                            .expect_read(&SECOND_RESPONSE, Ok(ReadStatus::Done))
                            .await;
                    } else {
                        slave.expect_write(&mut data, &SECOND_RESPONSE).await;
                    }
                }
            }
        }
        wait_for_master().await;
    }

    #[test]
    async fn blocking_interrupted_write(peripherals: Peripherals) {
        check_interrupted_write(setup(peripherals)).await;
    }

    #[test]
    async fn async_interrupted_write(peripherals: Peripherals) {
        check_interrupted_write(setup(peripherals).into_async()).await;
    }

    #[embassy_executor::task]
    async fn pending_write_master(mut master: TestMaster) {
        Timer::after_micros(50).await;
        assert!(!master.probe(ADDRESS + 1).await);
        assert!(master.probe(ADDRESS).await);
        let mut response = [0; SHORT_READ_LEN];
        master.read(&mut response).await;
        assert_eq!(response, RESPONSE[..SHORT_READ_LEN]);
        master.start().await;
        assert!(master.write_byte(ADDRESS << 1).await);
        master.service_delay_us = 20_000;
        master.write_data(&WRITE_DATA).await;
        master.stop().await;
        MASTER_DONE.store(true, Ordering::SeqCst);
    }

    async fn check_pending_write(ctx: Context<impl TestSlave>) {
        let mut slave = ctx.slave;
        ctx.spawner.spawn(pending_write_master(ctx.master).unwrap());
        let mut data = [0; WRITE_DATA.len()];

        slave.expect_read(&RESPONSE, Ok(SHORT_READ_STATUS)).await;
        wait_for_pending_write().await;
        Timer::after_millis(20).await;
        assert!(I2C0::regs().int_raw().read().time_out().bit_is_set());

        slave.expect_write(&mut data, &WRITE_DATA).await;
        wait_for_master().await;
    }

    #[test]
    async fn blocking_pending_write(peripherals: Peripherals) {
        check_pending_write(setup(peripherals)).await;
    }

    #[test]
    async fn async_pending_write(peripherals: Peripherals) {
        check_pending_write(setup(peripherals).into_async()).await;
    }

    #[embassy_executor::task]
    async fn mode_change_master(mut master: TestMaster) {
        Timer::after_micros(50).await;
        master.write(&WRITE_DATA).await;
        master.stop().await;

        master.write(&[]).await;
        // Keep STOP as the only pending transaction boundary.
        I2C0::regs()
            .int_clr()
            .write(|w| w.det_start().clear_bit_by_one());
        for bit in (1..8).rev() {
            master
                .sda
                .set_level(Level::from(WRITE_DATA[0] & (1 << bit) != 0));
            master.clock().await;
        }
        // STOP supplies the last data clock before ACK.
        master.stop_without_yield();
        assert_eq!(I2C0::regs().sr().read().rxfifo_cnt().bits(), 1);
        assert!(I2C0::regs().int_raw().read().det_start().bit_is_clear());
        assert!(I2C0::regs().int_raw().read().trans_complete().bit_is_set());
        pause_master().await;

        master.pause_on_read_stretch = true;
        master.expect_read(&SECOND_RESPONSE).await;
        master.stop().await;
        MASTER_DONE.store(true, Ordering::SeqCst);
    }

    async fn check_mode_changes(ctx: Context<impl TestSlave>) {
        let scl = ctx.master.scl.input.clone();
        ctx.spawner.spawn(mode_change_master(ctx.master).unwrap());
        wait_for_pending_write().await;
        let mut slave = ctx.slave.switch_mode();
        let mut data = [0; WRITE_DATA.len()];
        slave.expect_write(&mut data, &WRITE_DATA).await;

        wait_for_pause().await;
        let mut slave = slave.switch_mode();
        slave.expect_write(&mut data, &[WRITE_DATA[0] & !1]).await;
        MASTER_PAUSED.store(false, Ordering::SeqCst);

        wait_for_pause().await;
        let mut slave = slave.switch_mode();
        assert_scl_stretched(&scl);
        assert_eq!(slave.listen(&mut []).await, Ok(Command::Read));
        let mut slave = slave.switch_mode();
        assert_scl_stretched(&scl);
        MASTER_PAUSED.store(false, Ordering::SeqCst);
        assert_eq!(
            slave.respond_to_read(&SECOND_RESPONSE).await,
            Ok(ReadStatus::Done)
        );
        wait_for_master().await;
    }

    #[test]
    async fn pending_requests_from_blocking(peripherals: Peripherals) {
        check_mode_changes(setup(peripherals)).await;
    }

    #[test]
    async fn pending_requests_from_async(peripherals: Peripherals) {
        check_mode_changes(setup(peripherals).into_async()).await;
    }

    #[embassy_executor::task]
    async fn timeout_master(mut master: TestMaster) {
        Timer::after_micros(50).await;
        for (read, timeout) in TIMEOUT_CASES {
            pause_master().await;
            master.start().await;
            assert!(master.write_byte((ADDRESS << 1) | u8::from(read)).await);
            if !read {
                assert!(master.write_byte(WRITE_DATA[0]).await);
            }
            master.sda.set_high();
            master.scl.set_low();
            // The stretch IRQ can be acknowledged before SCL is released.
            let data_phase = if read { 4 } else { 3 };
            while I2C0::regs().int_raw().read().slave_stretch().bit_is_set()
                || I2C0::regs().sr().read().scl_main_state_last().bits() != data_phase
            {
                Timer::after_micros(50).await;
            }
            Delay::new().delay_millis(20);
            let raw = I2C0::regs().int_raw().read();
            assert_eq!(raw.time_out().bit_is_set(), timeout == 14);
            assert!(raw.scl_st_to().bit_is_clear());
            assert_eq!(raw.scl_main_st_to().bit_is_set(), timeout != 14);
            MASTER_PAUSED.store(true, Ordering::SeqCst);
            // Observe recovery before the other timeout can expire.
            Timer::after_millis(20).await;
            assert!(!MASTER_PAUSED.load(Ordering::SeqCst));
            assert!(master.sda.is_high());
            assert!(I2C0::regs().sr().read().slave_addressed().bit_is_clear());
            master.stop().await;
            pause_master().await;

            while !master.probe(ADDRESS).await {
                Timer::after_micros(50).await;
            }

            master.expect_read(&SECOND_RESPONSE).await;
            master.stop().await;
        }
        MASTER_DONE.store(true, Ordering::SeqCst);
    }

    async fn check_recovers_after_timeout(ctx: Context<impl TestSlave>) {
        let mut slave = ctx.slave;
        ctx.spawner.spawn(timeout_master(ctx.master).unwrap());

        for (read, timeout) in TIMEOUT_CASES {
            // Initialize each fault case after checking recovery from the previous one.
            wait_for_pause().await;
            slave.apply_config(&Config::new(ADDRESS)).unwrap();
            // Keep the other timeouts later so each error path is tested separately.
            let main_fsm_timeout = if timeout == 14 { 22 } else { 16 };
            let regs = I2C0::regs();
            regs.to()
                .modify(|_, w| unsafe { w.time_out_value().bits(timeout) });
            regs.scl_st_time_out()
                .write(|w| unsafe { w.scl_st_to().bits(22) });
            regs.scl_main_st_time_out()
                .write(|w| unsafe { w.scl_main_st_to().bits(main_fsm_timeout) });
            MASTER_PAUSED.store(false, Ordering::SeqCst);
            if read {
                slave.expect_read(&[0x00], Err(Error::Timeout)).await;
            } else {
                assert_eq!(slave.listen(&mut [0]).await, Err(Error::Timeout));
            }
            assert_eq!(regs.to().read().time_out_value().bits(), timeout);
            wait_for_pause().await;
            MASTER_PAUSED.store(false, Ordering::SeqCst);
            // Keep the next listen from recovering the controller before the bus check.
            wait_for_pause().await;
            MASTER_PAUSED.store(false, Ordering::SeqCst);
            slave
                .expect_read(&SECOND_RESPONSE, Ok(ReadStatus::Done))
                .await;
        }
        wait_for_master().await;
    }

    #[test]
    async fn blocking_recovers_after_timeout(peripherals: Peripherals) {
        check_recovers_after_timeout(setup(peripherals)).await;
    }

    #[test]
    async fn async_recovers_after_timeout(peripherals: Peripherals) {
        check_recovers_after_timeout(setup(peripherals).into_async()).await;
    }

    #[embassy_executor::task]
    async fn aborted_read_master(mut master: TestMaster) {
        Timer::after_micros(50).await;
        for &(bits, following) in &ABORT_CASES {
            master.read(&mut []).await;
            for _ in 0..bits {
                assert!(master.clock().await);
            }

            // Recovery may reject the following request.
            if let Some(command) = following {
                master.start().await;
                let read = matches!(command, Command::Read);
                let _ = master.write_byte((ADDRESS << 1) | u8::from(read)).await;
                if let Command::Write(length) = command {
                    for &byte in &WRITE_DATA[..length] {
                        let _ = master.write_byte(byte).await;
                    }
                }
            }
            master.stop().await;

            pause_master().await;
            let mut response = [0; SHORT_READ_LEN];
            master.read(&mut response).await;
            assert_eq!(response, RESPONSE[..SHORT_READ_LEN]);
            master.stop().await;
        }
        MASTER_DONE.store(true, Ordering::SeqCst);
    }

    async fn check_aborted_read(ctx: Context<impl TestSlave>) {
        let mut slave = ctx.slave;
        ctx.spawner.spawn(aborted_read_master(ctx.master).unwrap());

        for _ in 0..ABORT_CASES.len() {
            slave.expect_read(&[0xff], Err(Error::ReadAborted)).await;
            wait_for_pause().await;
            MASTER_PAUSED.store(false, Ordering::SeqCst);
            slave.expect_read(&RESPONSE, Ok(SHORT_READ_STATUS)).await;
        }
        wait_for_master().await;
    }

    #[test]
    async fn blocking_aborted_read(peripherals: Peripherals) {
        check_aborted_read(setup(peripherals)).await;
    }

    #[test]
    async fn async_aborted_read(peripherals: Peripherals) {
        check_aborted_read(setup(peripherals).into_async()).await;
    }

    #[embassy_executor::task]
    async fn cancellation_master(mut master: TestMaster) {
        Timer::after_micros(50).await;
        master.write(&[]).await;
        master.write_bits(WRITE_DATA[0], 7).await;
        master.stop_without_yield();
        master.write(&[]).await;
        pause_master().await;
        master.write_data(&WRITE_DATA).await;
        master.stop().await;

        master.write(&RESPONSE).await;
        pause_master().await;
        master.stop().await;
        master.write(&WRITE_DATA).await;
        master.stop().await;

        master.read(&mut []).await;
        for _ in 0..3 {
            assert!(master.clock().await);
        }

        pause_master().await;
        master.stop().await;
        master.expect_read(&SECOND_RESPONSE).await;
        master.stop().await;
        MASTER_DONE.store(true, Ordering::SeqCst);
    }

    async fn expect_cancel(operation: impl Future, until: impl Future<Output = ()>) {
        assert!(matches!(select(operation, until).await, Either::Second(())));
        assert_eq!(I2C0::regs().int_ena().read().bits(), 0);
    }

    #[test]
    async fn async_cancellation(peripherals: Peripherals) {
        let ctx = setup(peripherals);
        let mut slave = ctx.slave.into_async();
        let mut data = [0; RESPONSE.len()];
        let regs = I2C0::regs();
        expect_cancel(slave.listen_async(&mut data), core::future::ready(())).await;
        ctx.spawner.spawn(cancellation_master(ctx.master).unwrap());

        expect_cancel(slave.listen_async(&mut data), wait_for_pause()).await;
        assert!(regs.sr().read().slave_addressed().bit_is_set());
        assert_eq!(regs.sr().read().rxfifo_cnt().bits(), 1);
        let mut slave = slave.into_blocking().into_async();
        MASTER_PAUSED.store(false, Ordering::SeqCst);
        slave.expect_write(&mut data, &[WRITE_DATA[0] & !1]).await;
        slave.expect_write(&mut data, &WRITE_DATA).await;

        expect_cancel(slave.listen_async(&mut data), wait_for_pause()).await;
        assert_eq!(regs.sr().read().rxfifo_cnt().bits(), 0);
        assert!(regs.sr().read().slave_addressed().bit_is_clear());
        MASTER_PAUSED.store(false, Ordering::SeqCst);
        slave.expect_write(&mut data, &WRITE_DATA).await;

        assert_eq!(slave.listen_async(&mut data).await, Ok(Command::Read));
        // Keep SDA high so the master can issue STOP during the partial byte.
        expect_cancel(slave.respond_to_read_async(&[0xff]), wait_for_pause()).await;
        assert_eq!(regs.sr().read().txfifo_cnt().bits(), 0);
        assert!(regs.sr().read().slave_addressed().bit_is_clear());
        MASTER_PAUSED.store(false, Ordering::SeqCst);
        slave
            .expect_read(&SECOND_RESPONSE, Ok(ReadStatus::Done))
            .await;
        wait_for_master().await;
    }
}

#[cfg(esp32s3)]
#[embedded_test::tests(default_timeout = 20)]
mod clock_gate {
    use core::sync::atomic::{AtomicBool, Ordering};

    use esp_hal::{
        analog::adc::{Adc, AdcConfig},
        i2c::lp_i2c::{Config, LpI2c},
        peripherals::SENS,
        system::{CpuControl, Stack},
    };
    use hil_test::mk_static;

    fn clock_gate_matches(expected_enabled: bool) -> bool {
        (0..32).all(|_| {
            SENS::regs()
                .sar_peri_clk_gate_conf()
                .read()
                .rtc_i2c_clk_en()
                .bit_is_set()
                == expected_enabled
        })
    }

    #[test]
    fn concurrent_adc_init_preserves_rtc_i2c_clock_gate() {
        static STOP: AtomicBool = AtomicBool::new(false);
        static STOPPED: AtomicBool = AtomicBool::new(false);

        let mut p = esp_hal::init(esp_hal::Config::default());
        hil_test::init_logger!(p);
        let mut adc = p.ADC1;
        let mut cpu_control = CpuControl::new(p.CPU_CTRL);
        let stack = mk_static!(Stack<8192>, Stack::new());
        let _guard = cpu_control
            .start_app_core(stack, move || {
                // Vary the delay between ADC initializations to exercise more interleavings.
                for nops in (0..32).cycle() {
                    if STOP.load(Ordering::Relaxed) {
                        break;
                    }
                    for _ in 0..nops {
                        unsafe { core::arch::asm!("nop", options(nomem, nostack)) };
                    }
                    let _ = Adc::new(adc.reborrow(), AdcConfig::new()).unwrap();
                }
                STOPPED.store(true, Ordering::Release);
                loop {}
            })
            .unwrap();

        let mut lost_updates = 0u32;
        for _ in 0..100_000 {
            let driver = LpI2c::new(
                p.LP_I2C0.reborrow(),
                Config::default(),
                p.GPIO3.reborrow(),
                p.GPIO2.reborrow(),
            )
            .unwrap();
            lost_updates += u32::from(!clock_gate_matches(true));
            drop(driver);
            lost_updates += u32::from(!clock_gate_matches(false));
        }

        STOP.store(true, Ordering::Relaxed);
        while !STOPPED.load(Ordering::Acquire) {}

        assert_eq!(
            lost_updates, 0,
            "the other core overwrote the RTC I2C clock gate"
        );
    }
}
