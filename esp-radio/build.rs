use std::error::Error;

use esp_config::generate_config_from_yaml_definition;
use esp_metadata_generated::{Chip, assert_unique_features};

fn main() -> Result<(), Box<dyn Error>> {
    // if using '"rust-analyzer.cargo.buildScripts.useRustcWrapper": true' we can detect this
    // otherwise you can set ESP_RADIO_SUPPRESS_PANICS env var to suppress panics in your IDE
    let suppress_panics = std::env::var("RUSTC_WRAPPER")
        .unwrap_or_default()
        .contains("rust-analyzer")
        || std::env::var("ESP_RADIO_SUPPRESS_PANICS").is_ok();

    // Load the configuration file for the configured device:
    let chip = Chip::from_cargo_feature()?;

    // Define all necessary configuration symbols for the configured device:
    chip.define_cfgs();

    // If some library required unstable make sure unstable is actually enabled.
    if !suppress_panics {
        if cfg!(feature = "requires-unstable") && !cfg!(feature = "unstable") {
            panic!(
                "\n\nThe `unstable` feature is required by a dependent crate but is not enabled.\n\n"
            );
        }

        if cfg!(feature = "__has_unstable_feature_enabled") && !cfg!(feature = "unstable") {
            panic!(
                "\n\nA feature flag which is considered unstable has been enabled, but the `unstable` feature is not selected.\n\n"
            );
        }
    }

    if (cfg!(feature = "ble")
        || cfg!(feature = "coex")
        || cfg!(feature = "csi")
        || cfg!(feature = "esp-now")
        || cfg!(feature = "ieee802154")
        || cfg!(feature = "sniffer")
        || cfg!(feature = "wifi-eap"))
        && !cfg!(feature = "unstable")
        && !suppress_panics
    {
        panic!(
            "\n\nThe `unstable` feature was not provided, but is required for the following features: `ble`, `bredr`, `coex`, `csi`, `esp-now`, `ieee802154`, `sniffer`, `wifi-eap`.\n\n"
        )
    }

    if cfg!(feature = "csi") && !chip.contains("wifi_csi_supported") {
        panic!("\n\nCSI is not supported on this target.\n\n");
    }

    if cfg!(feature = "bredr") && !chip.contains("bt_bredr") {
        panic!("\n\nBluetooth Classic (BR/EDR) is not supported on this target.\n\n");
    }

    // Log and defmt are mutually exclusive features. The main technical reason is
    // that allowing both would make the exact panicking behaviour a fragile
    // implementation detail.
    assert_unique_features!("log-04", "defmt");

    if cfg!(feature = "ble") && !chip.contains("soc_has_bt") {
        panic!(
            r#"

            BLE is not supported on this target.

            "#
        );
    }

    if cfg!(feature = "wifi") && !chip.contains("soc_has_wifi") {
        panic!(
            r#"

            Wi-Fi is not supported on this target.

            "#
        );
    }

    if cfg!(feature = "ieee802154") && !chip.contains("soc_has_ieee802154") {
        panic!(
            r#"

            IEEE 802.15.4 is not supported on this target.

            "#
        );
    }

    if let Ok(level) = std::env::var("OPT_LEVEL")
        && !["2", "3", "s", "z"].contains(&level.as_str())
    {
        let message = format!(
            "esp-radio should be built with optimization level 2, 3, s or z - yours is {level}.
                See https://github.com/esp-rs/esp-hal/tree/main/esp-radio",
        );
        print_warning(message);
    }

    #[cfg(feature = "coex")]
    {
        assert!(
            chip.contains("soc_has_wifi") && chip.contains("soc_has_bt"),
            r#"

            Wi-Fi/Bluetooth coexistence is not supported on this target.

            "#
        );

        #[cfg(not(feature = "wifi"))]
        panic!(
            r#"

            COEX is enabled but Wi-Fi is not

            "#
        );

        #[cfg(not(feature = "ble"))]
        panic!(
            r#"

            COEX is enabled but BLE is not

            "#
        );
    }

    // emit config
    //
    // keep the defaults aligned with `esp_wifi_sys_xy::include::*` e.g.
    // `esp_wifi_sys_xy::include::CONFIG_ESP_WIFI_STATIC_RX_BUFFER_NUM`
    println!("cargo:rerun-if-changed=./esp_config.yml");
    let cfg_yaml = std::fs::read_to_string("./esp_config.yml")
        .expect("Failed to read esp_config.yml for esp-radio");
    let _cfg = generate_config_from_yaml_definition(&cfg_yaml, true, true, Some(chip)).unwrap();

    let out = std::path::PathBuf::from(std::env::var_os("OUT_DIR").unwrap());
    println!("cargo:rustc-link-search={}", out.display());
    chip.linker_script_renderer()
        .render_file("./ld/provides.x", out.join("libesp-radio.a"))?;
    // exploit the fact that linkers treat an unknown library format as a linker
    // script
    println!("cargo:rustc-link-lib=esp-radio");

    Ok(())
}

fn print_warning(message: impl core::fmt::Display) {
    println!("cargo:warning={message}");
}
