use std::{env, error::Error, fs, ops::Range, path::PathBuf};

use esp_config::generate_config_from_yaml_definition;
use esp_metadata_generated::{Chip, assert_unique_features};
use jiff::Timestamp;

fn main() -> Result<(), Box<dyn Error>> {
    println!("cargo::rustc-check-cfg=cfg(embedded_test)");

    // Log and defmt are mutually exclusive features. The main technical reason is
    // that allowing both would make the exact panicking behaviour a fragile
    // implementation detail.
    assert_unique_features!("log-04", "defmt");

    // `SOURCE_DATE_EPOCH` is defined by the reproducible-builds spec as the number of
    // *seconds* since the Unix epoch.
    println!("cargo:rerun-if-env-changed=SOURCE_DATE_EPOCH");
    let build_time = match env::var("SOURCE_DATE_EPOCH") {
        Ok(val) => Timestamp::from_second(val.parse::<i64>()?)?,
        Err(_) => Timestamp::now(),
    };

    let build_time_formatted = build_time.strftime("%H:%M:%S");
    let build_date_formatted = build_time.strftime("%Y-%m-%d");

    println!("cargo::rustc-env=ESP_BOOTLOADER_BUILD_TIME={build_time_formatted}");
    println!("cargo::rustc-env=ESP_BOOTLOADER_BUILD_DATE={build_date_formatted}");

    // Ensure that exactly one chip has been specified (unless the "std" feature is enabled)
    let chip = if !cfg!(feature = "std") {
        Some(Chip::from_cargo_feature().unwrap())
    } else {
        None
    };

    // Partition and OTA access is built on `esp_hal::flash`, which is unstable, so it needs
    // `unstable-hal`. Host tests replace it with a mock.
    println!("cargo::rustc-check-cfg=cfg(flash_apis)");
    let flash_apis = match chip {
        None => true,
        Some(chip) => cfg!(feature = "unstable-hal") && chip.contains("flash_driver_supported"),
    };
    if flash_apis {
        println!("cargo::rustc-cfg=flash_apis");
    }

    // Host tests run the bootloader update logic on a mock.
    println!("cargo::rustc-check-cfg=cfg(recovery_bootloader)");
    let recovery_bootloader = match chip {
        None => true,
        Some(chip) => flash_apis && chip.contains("rom_has_recovery_bootloader"),
    };
    if recovery_bootloader {
        println!("cargo::rustc-cfg=recovery_bootloader");
    }

    // emit config
    println!("cargo:rerun-if-changed=./esp_config.yml");
    let cfg_yaml = std::fs::read_to_string("./esp_config.yml")
        .expect("Failed to read esp_config.yml for esp-bootloader-esp-idf");
    generate_config_from_yaml_definition(&cfg_yaml, true, true, chip).unwrap();

    if let Some(chip) = chip {
        emit_linker_scripts(chip)?;
    }

    Ok(())
}

/// Renders the linker scripts describing the memory layout the ESP-IDF 2nd-stage bootloader expects
/// into `OUT_DIR`. They include `hal-defaults.x` and the `esp_hal_*.x` fragments from esp-hal's
/// `OUT_DIR`, so no file here may share a name with one there.
fn emit_linker_scripts(chip: Chip) -> Result<(), Box<dyn Error>> {
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    println!("cargo:rustc-link-search={}", out.display());

    let reclaimed = reclaimed_memory(chip);
    println!(
        "cargo::rustc-env=ESP_BOOTLOADER_RECLAIMED_MEMORY_SIZE={}",
        reclaimed.end - reclaimed.start
    );

    let dram = chip.memory_layout().region("dram").unwrap().range();

    let mut renderer = chip.linker_script_renderer();
    renderer
        .string("DRAM_START", format!("{:#X}", dram.start))
        .string("RECLAIMED_MEMORY_START", format!("{:#X}", reclaimed.start))
        .string("RECLAIMED_MEMORY_END", format!("{:#X}", reclaimed.end));
    if chip.is_xtensa() {
        // A gap section in front of `.text` must not be writable, or GNU ld puts it into one RWX
        // segment with `.text`. GNU ld gives an empty `NOLOAD` section write permission. Only
        // `READONLY` drops it, and LLD does not know that keyword. LLD already makes an empty
        // `NOLOAD` section read-only.
        let rom_gap_type = if links_with_lld() {
            "NOLOAD"
        } else {
            "READONLY"
        };
        renderer.string("ROM_GAP_TYPE", rom_gap_type);

        let (irtc, drtc) = if chip == Chip::Esp32s3 {
            ("rtc_fast_seg", "rtc_fast_seg")
        } else {
            ("rtc_fast_iram_seg", "rtc_fast_dram_seg")
        };

        let alias = format!(
            r#"
            REGION_ALIAS("ROTEXT", irom_seg);
            REGION_ALIAS("RWTEXT", iram_seg);
            REGION_ALIAS("RODATA", drom_seg);
            REGION_ALIAS("RWDATA", dram_seg);
            REGION_ALIAS("RTC_FAST_RWTEXT", {irtc});
            REGION_ALIAS("RTC_FAST_RWDATA", {drtc});
        "#
        );

        fs::write(out.join("alias.x"), alias)?;
        renderer.render_dir("ld/xtensa", &out)?;
    } else {
        renderer.render_dir("ld/riscv", &out)?;
    }
    renderer.render_dir("ld/sections", &out)?;
    renderer.render_dir(format!("ld/{}", chip.name()), &out)?;

    Ok(())
}

/// Returns whether an Xtensa application links with LLD rather than GNU ld.
///
/// `-C linker` and `-C linker-flavor` in the rustflags win over the `linker` from Cargo's
/// configuration. Without either, the Xtensa targets link with GNU ld via GCC.
fn links_with_lld() -> bool {
    let rustflags = env::var("CARGO_ENCODED_RUSTFLAGS").unwrap_or_default();

    let mut linker = env::var("RUSTC_LINKER").ok();
    let mut flavor = None;
    for flag in rustflags
        .split('\x1f')
        .map(|flag| flag.strip_prefix("-C").unwrap_or(flag))
    {
        if let Some(value) = flag.strip_prefix("linker=") {
            linker = Some(value.to_string());
        } else if let Some(value) = flag.strip_prefix("linker-flavor=") {
            flavor = Some(value.to_string());
        }
    }

    if let Some(flavor) = flavor {
        return flavor.contains("lld");
    }
    linker.is_some_and(|linker| {
        PathBuf::from(linker)
            .file_stem()
            .is_some_and(|stem| stem.to_string_lossy().contains("lld"))
    })
}

/// Returns the RAM that the 2nd-stage bootloader uses, and that the application can reclaim after
/// the bootloader has started it.
///
/// The start is the start of the bootloader's `iram_loader_seg`. The application's RAM ends there.
/// The end is the start of the RAM that the ROM code uses after the application has started.
fn reclaimed_memory(chip: Chip) -> Range<u32> {
    match chip {
        // After the ROM data and the ROM stacks of both CPUs.
        // See <https://github.com/espressif/esp-idf/blob/ab63aaa4a24a05904da2862d627f3987ecbeafd0/components/heap/port/esp32/memory_layout.c#L137-L157>.
        Chip::Esp32 => 0x3FFE_7E30..0x4000_0000,
        // Start rounded down to 186 KiB of DRAM.
        // See <https://github.com/espressif/esp-idf/blob/63cfb033de58/components/esp_system/ld/esp32c2/memory.ld.in#L22>.
        // See <https://github.com/espressif/esp-idf/blob/63cfb033de58/components/soc/esp32c2/include/soc/soc.h#L194>.
        Chip::Esp32c2 => 0x3FCC_E800..0x3FCD_EB70,
        // Start rounded down to 313 KiB of DRAM.
        // See <https://github.com/espressif/esp-idf/blob/63cfb033de58/components/esp_system/ld/esp32c3/memory.ld.in#L28>.
        // See <https://github.com/espressif/esp-idf/blob/63cfb033de58/components/soc/esp32c3/include/soc/soc.h#L194>.
        Chip::Esp32c3 => 0x3FCC_E400..0x3FCD_E710,
        // See <https://github.com/espressif/esp-idf/blob/03414a15508036c8fc0f51642aed7a264e9527df/components/esp_system/ld/esp32c5/memory.ld.in#L26>.
        Chip::Esp32c5 => 0x4084_E5A0..0x4085_E5A0,
        // See <https://github.com/espressif/esp-idf/blob/03414a15508036c8fc0f51642aed7a264e9527df/components/esp_system/ld/esp32c6/memory.ld.in#L26>.
        Chip::Esp32c6 => 0x4086_E610..0x4087_E610,
        // See <https://github.com/espressif/esp-idf/blob/63cfb033de58/components/bootloader/subproject/main/ld/esp32c61/bootloader.memory.ld.in#L26-L35>.
        // See <https://github.com/espressif/esp-idf/blob/63cfb033de58/components/soc/esp32c61/include/soc/soc.h#L195>.
        Chip::Esp32c61 => 0x4083_E670..0x4084_E670,
        // See <https://github.com/espressif/esp-idf/blob/03414a15508036c8fc0f51642aed7a264e9527df/components/esp_system/ld/esp32h2/memory.ld.in#L26>.
        Chip::Esp32h2 => 0x4083_EFD0..0x4084_FEE0,
        // Ends at the ROM .bss and .data that the ROM keeps using.
        // See <https://github.com/espressif/esp-idf/blob/63cfb033de58/components/esp_system/ld/esp32h21/memory.ld.in#L20>.
        // See <https://github.com/espressif/esp-idf/blob/63cfb033de58/components/bootloader/subproject/main/ld/esp32h21/bootloader.memory.ld.in#L12-L16>.
        Chip::Esp32h21 => 0x4083_BA78..0x4084_FEE0,
        // See <https://github.com/espressif/esp-idf/blob/63cfb033de58/components/bootloader/subproject/main/ld/esp32h4/bootloader.memory.ld.in#L26-L35>.
        // See <https://github.com/espressif/esp-idf/blob/63cfb033de58/components/soc/esp32h4/include/soc/soc.h#L196>.
        Chip::Esp32h4 => 0x4084_F350..0x4085_D350,
        // See <https://github.com/espressif/esp-idf/blob/63cfb033de58/components/bootloader/subproject/main/ld/esp32p4/bootloader.memory.ld.in#L66-L84>.
        Chip::Esp32p4 => 0x4FFA_DFC0..0x4FFB_CFC0,
        // See <https://github.com/espressif/esp-idf/blob/63cfb033de58/components/esp_system/ld/esp32s2/memory.ld.in#L22>.
        // See <https://github.com/espressif/esp-idf/blob/63cfb033de58/components/esp_system/ld/esp32s2/memory.ld.in#L166>.
        Chip::Esp32s2 => 0x3FFD_E000..0x4000_0000,
        // See <https://github.com/espressif/esp-idf/blob/63cfb033de58/components/bootloader/subproject/main/ld/esp32s3/bootloader.memory.ld.in#L13-L16>.
        Chip::Esp32s3 => 0x3FCD_B700..0x3FCE_B710,
        // See <https://github.com/espressif/esp-idf/blob/63cfb033de58/components/bootloader/subproject/main/ld/esp32s31/bootloader.memory.ld.in#L27-L36>.
        // See <https://github.com/espressif/esp-idf/blob/63cfb033de58/components/soc/esp32s31/include/soc/soc.h#L212>.
        Chip::Esp32s31 => 0x2F06_CFB0..0x2F07_CFB0,
    }
}
