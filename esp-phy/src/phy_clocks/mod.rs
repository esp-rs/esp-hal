#[cfg_attr(esp32, path = "phy_clocks_ll_esp32.rs")]
#[cfg_attr(esp32c2, path = "phy_clocks_ll_esp32c2.rs")]
#[cfg_attr(esp32c3, path = "phy_clocks_ll_esp32c3.rs")]
#[cfg_attr(esp32c5, path = "phy_clocks_ll_esp32c5.rs")]
#[cfg_attr(esp32c6, path = "phy_clocks_ll_esp32c6.rs")]
#[cfg_attr(esp32c61, path = "phy_clocks_ll_esp32c61.rs")]
#[cfg_attr(esp32h2, path = "phy_clocks_ll_esp32h2.rs")]
#[cfg_attr(esp32h4, path = "phy_clocks_ll_esp32h4.rs")]
#[cfg_attr(esp32s2, path = "phy_clocks_ll_esp32s2.rs")]
#[cfg_attr(esp32s3, path = "phy_clocks_ll_esp32s3.rs")]
#[cfg_attr(esp32s31, path = "phy_clocks_ll_esp32s31.rs")]
mod phy_clocks_ll;

/// Enables or disables the PHY clocks.
///
/// On chips with `MODEM_SYSCON`, esp-hal enables the analog I2C master clock in the same registers
/// before each analog I2C access, with the analog I2C lock held. So the read-modify-writes here
/// hold that lock too, which also keeps them from gating the clock during an access.
pub(crate) fn enable_phy(enable: bool) {
    debug!("enable_phy({:?})", enable);
    cfg_select! {
        soc_has_modem_syscon => {
            crate::common_adapter::with_regi2c_lock(|| phy_clocks_ll::enable_phy(enable));
        }
        _ => phy_clocks_ll::enable_phy(enable),
    }
}

/// Runs `f` with the modem clocks that the PHY initialization and wake-up sequences access.
///
/// Without them, `phy_wakeup_init` on the ESP32-C61 stalls on every register access for about
/// 11 ms. The previous state of the clocks is restored afterwards, because Wi-Fi and BLE own some
/// of them. The radios do not change them meanwhile: wake-up runs with the PHY state locked, and
/// `esp-radio` calibrates before it brings up a radio.
///
/// The calibration runs with interrupts enabled. esp-hal also writes these registers, with the
/// analog I2C lock held, or with interrupts masked on single-core chips. So each read-modify-write
/// here holds the analog I2C lock.
#[cfg(soc_has_modem_syscon)]
pub(crate) fn with_calibration_clocks<R>(f: impl FnOnce() -> R) -> R {
    use phy_clocks_ll::{CALIBRATION_CLK_CONF_MASK, CALIBRATION_CLK_CONF1_MASK};

    use crate::common_adapter::with_regi2c_lock;

    let syscon = regs!(MODEM_SYSCON);
    let set_clocks = |clk_conf: u32, clk_conf1: u32| {
        syscon
            .clk_conf()
            .modify(|r, w| unsafe { w.bits(r.bits() & !CALIBRATION_CLK_CONF_MASK | clk_conf) });
        syscon
            .clk_conf1()
            .modify(|r, w| unsafe { w.bits(r.bits() & !CALIBRATION_CLK_CONF1_MASK | clk_conf1) });
    };

    let (clk_conf, clk_conf1) = with_regi2c_lock(|| {
        let saved = (
            syscon.clk_conf().read().bits() & CALIBRATION_CLK_CONF_MASK,
            syscon.clk_conf1().read().bits() & CALIBRATION_CLK_CONF1_MASK,
        );
        set_clocks(CALIBRATION_CLK_CONF_MASK, CALIBRATION_CLK_CONF1_MASK);
        saved
    });

    let result = f();

    with_regi2c_lock(|| set_clocks(clk_conf, clk_conf1));

    result
}

/// Runs `f`. On this chip, other code already keeps the clocks running that the PHY accesses.
#[cfg(not(soc_has_modem_syscon))]
pub(crate) fn with_calibration_clocks<R>(f: impl FnOnce() -> R) -> R {
    f()
}
