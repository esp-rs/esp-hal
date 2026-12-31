# Linker scripts

The memory layout depends on how the application gets started, so it is owned by the bootloader
support crate rather than by esp-hal. These scripts describe the layout the ESP-IDF 2nd-stage
bootloader expects. `build.rs` renders them into `OUT_DIR` and puts that directory on the linker
search path; the application passes `-Tlinkall.x` as usual. The renderer evaluates `#IF` and
`${...}` against the chip's esp-metadata symbols. `${DRAM_START}` is the start of the `dram`
memory range in esp-metadata. `${RECLAIMED_MEMORY_START}` and
`${RECLAIMED_MEMORY_END}` are the bounds of the memory that the application can reclaim from the
bootloader. `reclaimed_memory()` in `build.rs` defines them for each chip.

- `<chip>/`: `memory.x`, `<chip>.x` and `linkall.x`, the entry point of the scripts.
- `sections/`: output sections shared by all chips.
- `riscv/`, `xtensa/`: `esp_idf_boot.x` (entry point, `.data` handling) and the parts of the shared
  sections that differ per architecture.

`esp-bootloader-direct-boot` is the other bootloader support crate: the ROM starts the
application directly, and its entry stub copies the RAM sections from flash. An application uses
exactly one bootloader support crate.

## Contract for bootloader support crates

esp-hal's `OUT_DIR` provides these files, so no script in a bootloader support crate may share a
name with them:

- `hal-defaults.x`: interrupt and runtime defaults, includes the PAC's `device.x`.
- `esp_hal_config.x`: esp-hal's configuration as symbols, plus `__stack_chk_guard` and the main stack
  size check. It defines `ESP_HAL_INSTRUCTION_CACHE_SIZE`, `ESP_HAL_DATA_CACHE_SIZE` and
  `ESP_HAL_L2_CACHE_SIZE` (bytes of RAM used as cache) and, on the ESP32,
  `ESP_HAL_BT_RESERVED_DRAM`.
  It also defines `ESP_HAL_CODE_IN_PSRAM`, 1 when `.text` and `.rodata` run from PSRAM, and then
  supplies fallback `PROVIDE`s for `_psram_*` so an unsupported crate reaches its `ASSERT`.
- `esp_hal_rwtext.x` / `esp_hal_rwdata.x`: input sections that esp-hal's configuration places in
  RAM. They contain input section descriptions only.
- `esp_hal_rwtext_sections.x`: output sections in `RWTEXT` that esp-hal defines.
  With code in PSRAM, it also places `.abort` in `RWTEXT`.
- `esp_hal_init_sections.x`: the output sections of the start-up with code in PSRAM. It places
  `.init` and `.init.rust` in `BOOT_FLASH`. Without code in PSRAM, it is empty.
- `esp_hal_rwtext_radio.x` / `esp_hal_text_radio.x`: input sections of the Espressif radio blobs
  that go in RAM and in flash. They contain input section descriptions only.

A bootloader support crate provides `linkall.x`, which must:

- `INCLUDE "esp_hal_config.x"` before `MEMORY`, `INCLUDE "hal-defaults.x"`, and include
  `esp_hal_rwtext.x` inside `.rwtext` and `esp_hal_rwdata.x` inside `.data`. Include
  `esp_hal_rwtext_radio.x` in an output section in `RWTEXT` before `_rwtext_end`, and
  `esp_hal_text_radio.x` inside `.text` before its catch-all.
- Include `esp_hal_rwtext_sections.x` inside `SECTIONS`, after `_rwtext_start` and in front of the
  output section that holds `*(.rwtext.*)`. Derive sizes and addresses from `_rwtext_len` and from
  the crate's own sections, not from a sum of section sizes, so that new esp-hal sections need no
  change here.
- Include `esp_hal_init_sections.x` inside `SECTIONS`, in front of `.text`.
- The sections in `esp_hal_rwtext_sections.x` have no `AT`. A crate that copies RAM code from flash
  must give an `AT` only to the output section in front of them and not to the sections that follow.
  The load addresses then continue from that section, and one copy range from that section to the
  end of `.rwtext` holds all RAM code. GNU ld does not continue the load addresses from an empty
  output section, so that section must contain data, for example `LONG(0)`. `ASSERT` that the
  load addresses are contiguous.
- Name the output sections `.text` (code in flash), `.rodata` (data in flash) and `.rwtext` (code
  in RAM). esp-hal's scripts can refer to them, for example in `NOCROSSREFS_TO`.
- Set `ENTRY(_esp_bootloader_entry)` and define `_esp_bootloader_entry`. Here it is an alias of the
  runtime entry (`_start` from riscv-rt, `Reset` from xtensa-lx-rt), because the 2nd-stage
  bootloader has loaded the runtime and `.data`. A crate whose boot ROM only maps flash defines its
  own entry stub instead: it runs without a stack, copies the RAM sections from flash and then
  jumps to `_start` / `Reset`. On Xtensa `Reset` lives in `.rwtext`, so the copy must happen first.
- If the runtime must copy `.data`, set `__sidata` to the source address and `__sdata` and
  `__edata` to the destination bounds. If `.data` is already in RAM when the runtime starts, set
  all three to zero. On Xtensa, `hal-defaults.x` supplies these zeros by default.
- Define the symbols esp-hal and the runtime crates read: `_stack_start`, `_stack_start_cpu0`,
  `_stack_end`, `_stack_end_cpu0`, `_trap_section_origin`, `_rwtext_start`, `_rwtext_end`,
  `_rwtext_len`, `_data_start`, `_data_end`, `_bss_start`, `_bss_end`, `_noinit_end`,
  `_dram_data_start` (RISC-V), `_dram2_uninit_bss_start` / `_end`, `_rtc_fast_bss_*` /
  `_rtc_fast_persistent_*`, `_rtc_slow_bss_*` / `_rtc_slow_persistent_*` (chips with RTC slow
  memory) and `_uncached_*` (ESP32-P4).
- Place the input sections esp-hal and the runtime crates emit, including `.trap*`, `.rwtext*`,
  `.rtc_fast.*` / `.rtc_slow.*`, `.dram2_uninit*`, `.uncached.*` and `.espressif.metadata`.
- With code in PSRAM, define `_psram_code_end`, `_psram_data_start`, `_psram_bss_start`, and
  `_psram_bss_end`. Place `.psram.data*` after `.text`, in the same image segment. Place
  `.bss.psram*` after the code and `.psram.data*`, in the window that the code runs from, before
  `.bss`. Without code in PSRAM, `.psram.data*` and `.bss.psram*` must be empty. If the crate does
  not support code in PSRAM, fail the link when `ESP_HAL_CODE_IN_PSRAM` is 1.
- Respect the memory protection esp-hal sets up from these symbols (below).

### Memory protection

`esp_hal::init` derives protected ranges from the layout symbols, so the layout has to keep each
range homogeneous:

- PMP, on RISC-V chips other than the ESP32-C2/C3 (`ESP_HAL_CONFIG_ENABLE_PMP`, on by default). Each
  range becomes a locked TOR region. The start is rounded up and the end rounded down to the PMP
  granularity.
  - `_rwtext_start` .. `_rwtext_end`: read and execute, no write. Nothing in it may be written after
    `esp_hal::init`, so keep runtime-written data out. The scripts here keep `.trap` (trap entry and
    vector tables) in front of `_rwtext_start`, and the sections from `esp_hal_rwtext_sections.x`
    behind it.
  - `_stack_end_cpu0` .. `_stack_start_cpu0`: read and write, no execute.
  - `_data_start` .. `_noinit_end`: read and write, no execute. `.data`, `.bss` and `.noinit` must be
    contiguous, with no code in between.
- Data watchpoints:
  - `__stack_chk_guard` (defined by `esp_hal_config.x`), with `ESP_HAL_CONFIG_STACK_GUARD_MONITORING`.
  - From `_trap_section_origin`, the largest power of two not exceeding `_rwtext_len`, with
    `ESP_HAL_CONFIG_WRITE_VEC_TABLE_MONITORING` (ESP32-C2/C3/C6/H2). `_trap_section_origin` must be
    the start of `.trap`, and `_rwtext_len` the size of the code from `ORIGIN(RWTEXT)`.
- esp-riscv-rt's trap entry treats a stack pointer below `_dram_data_start` as a stack overflow, so
  set it to the DRAM address where the RAM code ends (here: the end of `.rwtext`).

### Startup hooks

After the runtime initializes internal RAM, esp-hal clears PSRAM BSS if present.
It then calls this optional hook before the first call into PSRAM:

```rust
unsafe extern "C" fn __esp_bootloader_memory_setup(
    ctx: *mut (),
    read: unsafe extern "C" fn(*mut (), u32) -> u32,
    load: unsafe extern "C" fn(*mut (), u32, u32, u32),
    app: u32,
)
```

`app` is the physical flash offset of the application, or `u32::MAX` if unknown.
`read(ctx, offset)` reads one word. `load(ctx, offset, dst, len)` copies `len` bytes to `dst`.
Use absolute flash offsets and word-aligned addresses and lengths. Call the callbacks one at a
time and do not retain `ctx`. On RISC-V, put the hook in `.init`. With code in PSRAM, the hook
cannot use `.text`, `.rodata`, `.rwtext` or the panic handler. On Xtensa, use ordinary `.text`.

`memory_setup.x` requests the strong symbol with `EXTERN` because `hal-defaults.x` supplies a
no-op. The ESP-IDF hook restores `.rtc_fast.text`, `.rtc_fast.data`, `.rtc_slow.text` and
`.rtc_slow.data` through the last padded word on every boot. It leaves persistent memory intact.
With code in PSRAM, it also loads the image from `ORIGIN(ROM)` to `_psram_code_end`. The HAL checks
the PSRAM bounds.
If all ranges are empty, the hook returns without a flash read. Otherwise, an unknown app offset
or incomplete image stops startup.

Independently, the crate can define `extern "C" fn __esp_bootloader_init()`. esp-hal calls it right before
`main` from `hal_main`, once `.data` and `.bss` are initialized. It defaults to a no-op through
`hal-defaults.x`. Use it for hardware setup the bootloader would otherwise have done and which needs
statics.
