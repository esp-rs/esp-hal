fn main() -> Result<(), Box<dyn std::error::Error>> {
    esp_metadata_generated::Chip::from_cargo_feature()?.define_cfgs();

    // Stable rustc does not report the unstable `f` target feature. The ISA string in the target
    // name shows the F extension.
    println!("cargo:rustc-check-cfg=cfg(riscv_has_f)");
    let target = std::env::var("TARGET").unwrap_or_default();
    if target
        .split('-')
        .next()
        .and_then(|arch| arch.strip_prefix("riscv32"))
        .is_some_and(|isa| isa.contains('f'))
    {
        println!("cargo:rustc-cfg=riscv_has_f");
    }

    // Allow building QA tests in CI in debug mode
    println!("cargo:rustc-check-cfg=cfg(is_not_release)");
    println!("cargo:rerun-if-env-changed=CI");
    if std::env::var("CI").is_err() {
        if let Ok(level) = std::env::var("OPT_LEVEL") {
            if level == "0" || level == "1" {
                println!("cargo::rustc-cfg=is_not_release");
            }
        }
    }

    // `qa_test::code_in_psram` and the examples need a cfg for esp-hal's `code-in-psram`.
    println!("cargo:rustc-check-cfg=cfg(code_in_psram)");
    println!("cargo:rerun-if-env-changed=ESP_HAL_CONFIG_CODE_IN_PSRAM");
    if std::env::var("ESP_HAL_CONFIG_CODE_IN_PSRAM").as_deref() == Ok("true") {
        println!("cargo::rustc-cfg=code_in_psram");
    }

    Ok(())
}
