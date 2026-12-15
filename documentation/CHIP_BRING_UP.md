# Chip Support Guidelines

This guide aims to reach a chip bring-up state where the basic examples build, flash and print their output, and the watchdogs reboot the chip. The examples log through `esp-log` and esp-hal's `Uart` driver, so this includes the GPIO and UART drivers.

In general, comparison and existing knowledge are key to obtaining all required data. As a first step, determine which already supported chip is most similar to the one being added. In the case of the `ESP32-C5`, the closest references were `ESP32-C6` and/or `ESP32-H2`, and for the `ESP32-H21` it was the `ESP32-H2`. Even if no clearly similar chip exists — simply choose one as a reference and work based on that.

We prefer to trust `ESP-IDF` first and `TRM` second. The reason is simple: `TRM`, unfortunately, might sometimes contain inaccuracies, while `ESP-IDF` code is proven to work — operability is our main priority. As a side task, you may look for inconsistencies in the TRM and report them via GitHub issues (if you are an external contributor) or in the `Documentation` channel (if you are a team member).

## `espflash` And Test Tooling

For bring-up, you will typically need to add support in tooling, otherwise testing will be blocked.

### espflash Support

Do **not** guess which ESP-IDF revision the bootloaders/stubs come from. Instead, refer to the corresponding [`README`](https://github.com/esp-rs/espflash/blob/main/espflash/resources/README.md) in `espflash`, which documents the exact source commit and related build assumptions:

In particular, this page specifies:
- which ESP-IDF branch/commit the bootloaders were built from
- the current MMU page size assumptions (and any resulting flash size configuration requirements)
- where flasher stubs are sourced from

To build a bootloader for your chip, simply open any example folder in `esp-idf`, configure the target chip and run the appropriate command:
```
idf.py set-target <CHIP>
idf.py bootloader
``` 

Also, you will need to implement and define a couple of chip-specific functions in `espflash/src/targets/<chip>.rs`. It is sufficient to use the implementation of already supported chips as a reference.

### probe-rs Support (optional)

If CI testing or debugger are in scope, the new chip must also be supported in [`probe-rs`](https://github.com/probe-rs/probe-rs). Without it, the HIL tests build but cannot run.

As a reference, see the [PR](https://github.com/probe-rs/probe-rs/pull/3635), which added `ESP32-C5` support.

Adding probe-rs support requires a flash loader. You will need to use `esp-flash-loader` to add one. This project has a [guide](https://github.com/esp-rs/esp-flash-loader?tab=readme-ov-file#adding-new-chips) on how to add new chips and build a flash loader. 

Once completed, probe-rs can be used for flashing, debugging, and automated tests.

## PAC And Chip Lists

`esp-hal`, `esp-rom-sys` and `esp-storage` depend on the chip's PAC from [`esp-pacs`](https://github.com/esp-rs/esp-pacs). Until it is on crates.io, use a git dependency with a fixed `rev`.

Add the chip to:

- `esp-metadata/src/lib.rs`: the `Chip` enum and its matches.
- `esp-metadata-generated/Cargo.toml`: `<chip> = ["_device-selected"]`. The rest of that crate is generated.
- `xtask/src/metadata.rs`: the `Chip` enum.
- `.github/chips.json` (CI) and `.github/workflows/issue-handler.yml` (issue labels).
- `.lycheeignore`, while the datasheet and TRM are not published.

## Linker Scripts
In this repository, the work usually begins with linker scripts.

The memory layout depends on the bootloader, so these scripts live in the bootloader support crate:
`esp-bootloader-esp-idf/ld/<chip>/` (`memory.x`, `<chip>.x` and `linkall.x`) and the shared
`esp-bootloader-esp-idf/ld/sections/`. esp-hal only provides `hal-defaults.x` and the fragments
generated from its configuration. See `esp-bootloader-esp-idf/ld/README.md`.

### `memory.x`

`memory.x` does not hardcode the start of the DRAM and the bounds of the memory that the
bootloader uses. The build script of `esp-bootloader-esp-idf` fills them in:

- `${DRAM_START}` is the start of the `dram` range in the chip's `soc.toml` in `esp-metadata`.
- `${RECLAIMED_MEMORY_START}` and `${RECLAIMED_MEMORY_END}` come from `reclaimed_memory()` in
  `esp-bootloader-esp-idf/build.rs`. Add your chip there.

For example, `esp32c6` uses these definitions:
```
RAM : ORIGIN = ${DRAM_START}, LENGTH = ${RECLAIMED_MEMORY_START} - ${DRAM_START}
dram2_seg ( RW ) : ORIGIN = ${RECLAIMED_MEMORY_START}, len = ${RECLAIMED_MEMORY_END} - ${RECLAIMED_MEMORY_START}
```

For `esp32c6`, `${DRAM_START}` is `0x40800000` and `${RECLAIMED_MEMORY_START}` is `0x4086E610`, so the
length of `RAM` is `0x6E610`. In `ESP-IDF` (preferably `master` or the `latest` release), search for
`6E610`. It is unique enough to find relevant matches. The search will lead to:

- `components/bootloader/subproject/main/ld/esp32c6/bootloader.ld.in`
- `components/esp_system/ld/esp32c6/memory.ld.in`

Inside `memory.ld.in`, you will find:

```c
#if !CONFIG_SECURE_ENABLE_TEE
#define SRAM_SEG_START        (0x40800000)
#else
#define SRAM_SEG_START        (0x40800000 + CONFIG_SECURE_TEE_IRAM_SIZE + CONFIG_SECURE_TEE_DRAM_SIZE)
#define FLASH_SEG_OFFSET      (CONFIG_SECURE_TEE_IROM_SIZE + CONFIG_SECURE_TEE_DROM_SIZE)
#endif // CONFIG_SECURE_ENABLE_TEE

#define SRAM_SEG_END       0x4086E610  /* 2nd stage bootloader iram_loader_seg start address */
#define SRAM_SEG_SIZE      SRAM_SEG_END - SRAM_SEG_START
```

Here, `SRAM_SEG_START` corresponds to `${DRAM_START}`, and `SRAM_SEG_END` is the start of the
reclaimed memory. Now look up the corresponding definitions for your new chip.

As an example, in `memory.ld.in` for C5:

```c
#if !CONFIG_SECURE_ENABLE_TEE
#define SRAM_SEG_START        (0x40800000)
#else
#define SRAM_SEG_START        (0x40800000 + CONFIG_SECURE_TEE_IRAM_SIZE + CONFIG_SECURE_TEE_DRAM_SIZE)
#define FLASH_SEG_OFFSET      (CONFIG_SECURE_TEE_IROM_SIZE + CONFIG_SECURE_TEE_DROM_SIZE)
#endif // CONFIG_SECURE_ENABLE_TEE

#define SRAM_SEG_END       0x4084E5A0  /* 2nd stage bootloader iram_loader_seg start address */
#define SRAM_SEG_SIZE      SRAM_SEG_END - SRAM_SEG_START
```

This means:
- The `dram` range in `soc.toml` starts at `0x40800000`.
- The reclaimed memory starts at `0x4084E5A0`.

To verify correctness, search for the `bootloader_iram_loader_seg_start ==` assertion. It should match the start of the reclaimed memory.

The reclaimed memory ends at `SOC_ROM_STACK_START` from ESP-IDF. For C5, this value is `0x4085e5a0`. The entry in `reclaimed_memory()` becomes:
```rust
Chip::Esp32c5 => 0x4084_E5A0..0x4085_E5A0,
```

---

For `ROM` definitions, inspect `drom_seg (R)` and `irom_seg (R)` in `memory.ld.in`. The segment definitions and comments there are sufficient to determine the correct values for `ORIGIN` and `LENGTH`, as well as to understand why an offset of `0x20` is required. The comments in `memory.ld.in` typically explain how flash segments are mapped and why the offset is applied.

For `RTC_FAST` memory mappings, either:

- Look for the `LP RAM (RTC Memory) Layout` comment in `memory.ld.in`, or  
- Inspect the `lp_ram_seg(RW)` definition.

These provide both the origin address and length of the segment.

### `<chip>.x` and `linkall.x`

These linker files are slightly more involved.

It is recommended to copy an existing script (e.g., `esp32c6.x`) and adjust it as needed.

In `linkall.x`, include the required linker scripts as done for other chips (starting with `esp_hal_config.x`, ending with `hal-defaults.x` and `esp_idf_boot.x`), and add a `REGION_ALIAS` for:

- `ROTEXT` / `RODATA`
- `RWTEXT` / `RWDATA`
- `RTC_FAST_RWTEXT` / `RTC_FAST_RWDATA`, if the chip has RTC fast memory

Ensure these map correctly to the memory segments defined in `memory.x`.

For C5 specifically:

- `RTC_FAST` exists  
- `IRAM` / `DRAM` share the same address range  
- `IROM` / `DROM` also share the same address range  

For `<chip>.x`, refer to similar chips (`c6`, `h2`, `c2`) and copy as needed, adjusting addresses where required. In recent Espressif chips, linker structures are typically similar.

--- 

If you want to see the fully expanded linker scripts, build an example `ESP-IDF` project (`hello-world` is enough) for the same chip, then search inside the project’s build/ directory for *.ld.

Those *.ld files are the complete, final linker scripts produced by the build system and passed to the linker. Use them as the “ground truth”, and compare them to the corresponding *.ld.in template inputs to verify your #defines, memory regions, and section placement match what ESP-IDF ends up generating.

### esp-rom-sys

To complete the linker-related bring-up, handle the `esp-rom-sys` crate.

1. Copy all `.ld` files from `esp-idf/components/esp-rom/<CHIP>/ld` except files containing `.libc*` or `.newlib*`. It would be ideal to document which `ESP-IDF` commit you are specifically taking these linker scripts from. The future wireless drivers implementation for [esp-wireless-drivers-3rdparty](https://github.com/esp-rs/esp-wireless-drivers-3rdparty/tree/master) should be taken from the same commit.

2. Place them into:
   `esp-rom-sys/ld/<chip>/rom`

3. Copy `additional.ld` from some existing implementation for other chip into the same directory.

4. In `ESP-IDF`, code-search for all `ROM` functions defined in `additional.ld` and update their addresses for your chip.

5. Copy `rom-functions.x` and `libesp_rom_sys.a` into `esp-rom-sys/ld/<chip>/` and list the chip's ROM scripts in `rom-functions.x`. Create `esp-rom-sys/libs/<chip>/` (an empty `unused` file if there are no ROM patches).

## esp-metadata

The next milestone is adding the new device to metadata. Copy `esp-metadata/devices/<reference chip>/` (`soc.toml`, `clocks.toml`, `gpio.toml`) to `esp-metadata/devices/<chip>/` and adapt it. Verify every value against ESP-IDF: `[device.soc]` flags, the `dram` range in `memory_map` (`SOC_DRAM_LOW` / `SOC_DRAM_HIGH` from `soc.h`), the `peripherals` list, `[device.interrupts]`, and the pins and signals in `gpio.toml` (`io_mux_reg.h`, `gpio_sig_map.h`).

Then run `cargo update-metadata`. It regenerates `esp-metadata-generated` and the support tables in the READMEs. Never edit the generated files by hand.

#### First drivers

For initial bring-up, keep `interrupts`, `systimer`, `timergroup`, `lp_timer`, `gpio` and `uart`. Set `support_status = "not_supported"` on every other driver: esp-hal then does not build it. Code outside a driver that only the driver uses must be gated with its `<driver>_driver_supported` symbol.

## HAL

### Crate Setup

Copy the chip feature and the PAC entries of the reference chip in `esp-hal/Cargo.toml`, and register the chip's modules with `#[cfg_attr(<chip>, path = "...")]` in `soc/mod.rs`, `efuse/mod.rs` and `rtc_cntl/mod.rs`.

### Clocks

`clocks.toml` describes the clock tree, and `soc/<chip>/clocks.rs` implements one `enable_*_impl()` / `configure_*_impl()` function per node. Start from the reference chip and check each node against ESP-IDF's `clk_tree_ll.h`. Also define the `CpuClock` presets and their default (`CpuClock::default()` in `clock/mod.rs`).

If the chip applies bus divider changes only after an update bit (`has_bus_clock_update`), list those nodes in a `BUS_CLOCK_UPDATE` entry of `update_groups`, as the ESP32-H2 does.

The [C5 support PR](https://github.com/esp-rs/esp-hal/pull/4859/changes#diff-75a5e847ec368b58a227b16ea788a0007a569040ed5793bf8cdda6f37676f0f5) shows an early version of this work.

### esp-hal/src/efuse

Open `espflash` in a workspace and run:
```bash
cargo xgenerate-efuse-fields /PATH/TO/LOCAL/esptool/
```

This generates Rust definitions for eFuse fields based on `esptool`.

Copy the field constants of the generated file to `efuse/<chip>/fields.rs` and import `crate::efuse::EfuseField`. The block table is not needed, esp-hal takes the block addresses from the PAC. Then implement required eFuse functions in `efuse/<chip>/mod.rs`.

Use other chips as reference and verify field names and operations against ESP-IDF and `esptool`.

### Interrupts

Specify the correct RISC-V interrupt controller flavour in `[device.interrupts]` within metadata. Add necessary `cfg` gates for the new chip (refer to existing implementations).

### SOC

In `soc/<chip>/mod.rs`, copy the start-up hooks of the reference chip. If the chip has APM, configure it in `pre_init()` as ESP-IDF does.

Also implement `regi2c` functions (`soc/<chip>/regi2c.rs`) using `ESP-IDF` as reference.

### RTC_CNTL

Identify `SocResetReasons` for the new chip and implement the corresponding enumeration. These are typically defined in ESP-IDF under [`reset_reasons.h`](https://github.com/espressif/esp-idf/blob/release/v6.0/components/soc/esp32c5/include/soc/reset_reasons.h).

In `rtc_cntl/rtc/<chip>.rs`, implement `init()` after the analog part of ESP-IDF's `rtc_clk_init()`.

In `rtc_cntl/mod.rs`, ensure watchdog-related functionality (`feed()`, `wakeup_cause()`) is enabled for the new chip.

### GPIO, UART And Logging

`esp_log::init_uart!` logs over UART0 on the chip's default TX pin. For it to work:

- GPIO and UART: complete `[device.gpio]` and `[device.uart]`, add the `UART` clock group to `clocks.toml` and `clock_group = "UART"` to the UART peripherals, and add the clock source selection to `uart/clocks/`.
- `esp-log`: add the chip to `__uart0_pin` in `src/macros.rs` (`uart_pins.h` in ESP-IDF).

## Auxiliary Crates

Add the chip feature to `esp-alloc`, `esp-backtrace`, `esp-bootloader-esp-idf`, `esp-log`, `esp-println`, `esp-rom-sys`, `esp-rtos`, `esp-storage` and `esp-sync`. In most of them a feature is enough. Chip-specific code is in `esp-println` (`src/lib.rs`), `esp-storage` (`src/mmu.rs`) and `esp-rom-sys` (`src/rom/mod.rs`). Verify these values against ESP-IDF.

`esp-bootloader-direct-boot` is optional. Copy its feature and `ld/<chip>/` from the reference chip. If the ROM leaves PMA entries enabled (see ESP-IDF's `cpu_region_protect.c`), set `configures_pma = true` in the chip's `[device.rom]` metadata and add the chip to `src/riscv/pma.rs`. Otherwise the chip hangs at the first `#[ram]` function.

## Examples And Tests

An example, `examples/qa` or `hil-test` with a chip table in `[features]` must list every chip that its `//% CHIP_FILTER` allows, otherwise xtask fails. Per-chip `cfg_select!` arms (UART or USB pins, `console_uart!` in `examples/qa`, the pin macros in `hil-test`) need an arm for the new chip.

`cargo xtask ci <chip>` builds everything that CI builds for the chip.

## Subsequent Addition Of Peripherals
Implementing further peripheral support boils down to a relatively simple loop of actions:
- Define the driver in `metadata`:
   - Describe the peripheral via [device.<peripheral>] following the example of other chips
   - Add the corresponding entry to the clock tree (check if needed clocks are defined).
- Check the driver in `esp-hal` for the presence of `cfg`-gates that restrict your chip, or implement the missing parts of the functionality for it.
- Enable and run the relevant tests and examples.
- If it didn't work and errors were returned, fix them. 
- Set the support status of the driver and link it to the driver's tracking issue:
  `support_status = { status = "partial", issue = <number> }`, or `status = "supported"`. A
  tracking issue covers one driver on all chips and lists the features that are still missing
  on each chip. A supported driver is not necessarily feature complete, so it links to the issue
  too. Add the new chip to the existing tracking issue. If the driver has no tracking issue yet,
  open one.

## Troubleshooting

- **Clocks are not enabled**  
  Make sure the required peripheral clocks are enabled and the module is taken out of reset. Ensure the clock source itself is defined correctly in `metadata`

- **Registers do not match hardware (old ECO / TRM issue)**  
  If register layout or behavior does not match expectations, the `TRM` may be outdated or based on an older ECO. Cross-check against `ESP-IDF` and fix the PAC definitions if necessary.

- **Chip does not boot**  
  Verify basic system configuration. Ensure `UART_SCLK` is enabled. 

- **DMA does not work**  
  Confirm that DMA clocks are enabled and that the memory region used is accessible. Check whether `APM` prevents `DMA` from reading or writing memory.

- **A huge number of errors**
  Sometimes this process does indeed cause dozens or even hundreds of errors, but it is worth checking again to see if most of them can be corrected with a couple of `cfg`-gates.

- **Code has been successfully flashed, but the chip keeps rebooting**
  Make sure you have disabled `WDT`s or are not using `RTC RAM` on a chip that **does not** support this feature — this applies both not enabling the “esp-riscv-rt/rtc-ram” feature for the given chip and to the absence of `RTC-RAM`-related sections in the linker script.
