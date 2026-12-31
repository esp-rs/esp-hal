//! Regression test for `software_reset()`.
//!
//! On ESP32-C5/C61 a ROM bug leaves the MSPI AXI bus frozen after a core
//! reset, causing the ROM bootloader to hang when reading flash. This test
//! verifies that the chip resets cleanly and boots again after a software
//! reset.
//!
//! Issue: <https://github.com/esp-rs/esp-hal/issues/5703>

//% FEATURES(core0):
//% CHIP_FILTER(core1): multi_core && riscv
//% ENV(core1): RESET_FROM_CORE1 = true

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::{
    delay::Delay,
    main,
    rtc_cntl::{SocResetReason, reset_reason},
    system::{Cpu, software_reset},
    time::Duration,
};

esp_bootloader_esp_idf::esp_app_desc!();

#[main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    esp_log::init_uart!(peripherals);
    let delay = Delay::new();

    // The other CPU can report its individual reset instead of the system reset.
    let caller = match option_env!("RESET_FROM_CORE1") {
        #[cfg(all(multi_core, riscv))]
        Some("true") => Cpu::AppCpu,
        _ => Cpu::ProCpu,
    };
    let reason = reset_reason(caller).unwrap_or(SocResetReason::ChipPowerOn);
    log::info!("reset reason: {:?}", reason);

    match reason {
        SocResetReason::ChipPowerOn => {
            log::info!("calling software_reset()...");
        }
        // CoreUsbUart is produced when flashing via USB; treat as a fresh start.
        #[cfg(not(any(feature = "esp32", feature = "esp32s2", feature = "esp32c2")))]
        SocResetReason::CoreUsbUart => {
            log::info!("calling software_reset()...");
        }
        SocResetReason::CoreSw => {
            log::info!("PASS");
        }
        other => {
            panic!("software_reset() failed; expected CoreSw, got {:?}", other);
        }
    }

    delay.delay(Duration::from_secs(1));
    #[cfg(all(multi_core, riscv))]
    if caller == Cpu::AppCpu {
        use esp_hal::system::{CpuControl, Stack};

        static mut STACK: Stack<8192> = Stack::new();
        let mut control = CpuControl::new(peripherals.CPU_CTRL);
        let _guard = control
            .start_app_core(unsafe { &mut *(&raw mut STACK) }, || software_reset())
            .unwrap();
        loop {
            core::hint::spin_loop();
        }
    }
    software_reset()
}
