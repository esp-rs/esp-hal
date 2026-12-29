#[cfg_attr(esp32, path = "phy_clocks_ll_esp32.rs")]
#[cfg_attr(esp32c2, path = "phy_clocks_ll_esp32c2.rs")]
#[cfg_attr(esp32c3, path = "phy_clocks_ll_esp32c3.rs")]
#[cfg_attr(esp32c5, path = "phy_clocks_ll_esp32c5.rs")]
#[cfg_attr(esp32c6, path = "phy_clocks_ll_esp32c6.rs")]
#[cfg_attr(esp32c61, path = "phy_clocks_ll_esp32c61.rs")]
#[cfg_attr(any(esp32h2, esp32h21), path = "phy_clocks_ll_esp32h2.rs")]
#[cfg_attr(esp32h4, path = "phy_clocks_ll_esp32h4.rs")]
#[cfg_attr(esp32s2, path = "phy_clocks_ll_esp32s2.rs")]
#[cfg_attr(esp32s3, path = "phy_clocks_ll_esp32s3.rs")]
#[cfg_attr(esp32s31, path = "phy_clocks_ll_esp32s31.rs")]
mod phy_clocks_ll;

pub(crate) fn enable_phy(enable: bool) {
    debug!("enable_phy({:?})", enable);
    phy_clocks_ll::enable_phy(enable);
}

cfg_select! {
    all(soc_has_modem_syscon, not(any(esp32h2, esp32h21, esp32h4))) => {
        use phy_clocks_ll::{CALIBRATION_CLK_CONF_MASK, CALIBRATION_CLK_CONF1_MASK};

        /// Enables the modem clocks that the PHY calibration and wake-up sequences access.
        ///
        /// Without them, `phy_wakeup_init` on the ESP32-C61 stalls on every register access for
        /// about 11 ms.
        pub(crate) fn enable_calibration_clocks() {
            let syscon = regs!(MODEM_SYSCON);
            syscon
                .clk_conf()
                .modify(|r, w| unsafe { w.bits(r.bits() | CALIBRATION_CLK_CONF_MASK) });
            syscon
                .clk_conf1()
                .modify(|r, w| unsafe { w.bits(r.bits() | CALIBRATION_CLK_CONF1_MASK) });
        }

        /// Runs `f` with the calibration clocks enabled. Then restores the previous state of the
        /// clocks, because Wi-Fi and BLE own some of them.
        pub(crate) fn with_calibration_clocks<R>(f: impl FnOnce() -> R) -> R {
            let syscon = regs!(MODEM_SYSCON);
            let clk_conf = syscon.clk_conf().read().bits() & CALIBRATION_CLK_CONF_MASK;
            let clk_conf1 = syscon.clk_conf1().read().bits() & CALIBRATION_CLK_CONF1_MASK;

            enable_calibration_clocks();

            let result = f();

            syscon
                .clk_conf()
                .modify(|r, w| unsafe { w.bits(r.bits() & !CALIBRATION_CLK_CONF_MASK | clk_conf) });
            syscon.clk_conf1().modify(|r, w| unsafe {
                w.bits(r.bits() & !CALIBRATION_CLK_CONF1_MASK | clk_conf1)
            });

            result
        }
    }
    _ => {
        /// Does nothing. On this chip, other code already keeps the clocks running that the PHY
        /// accesses.
        pub(crate) fn enable_calibration_clocks() {}

        /// Runs `f`. On this chip, other code already keeps the clocks running that the PHY
        /// accesses.
        pub(crate) fn with_calibration_clocks<R>(f: impl FnOnce() -> R) -> R {
            f()
        }
    }
}
