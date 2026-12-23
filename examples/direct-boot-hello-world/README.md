# Direct boot hello world

A hello world that the ROM starts directly, without the ESP-IDF 2nd-stage bootloader, a partition
table or an app image header. It uses `esp-bootloader-direct-boot` instead of
`esp-bootloader-esp-idf`, and checks what direct boot is responsible for: `.data` copied from
flash, `.bss` zeroed, `#[ram]` code running, and interrupts handled. It then enters deep sleep for
5 seconds, to check that initialized RTC fast memory statics keep their values over deep sleep.
esp-hal has no sleep support for the ESP32-H21 yet, so that chip stays awake after the checks.

Direct boot works on every chip except the ESP32 and the ESP32-S2.

## Running

```shell
cargo xtask run direct-boot-hello-world
```

`cargo xtask run` and `cargo run` use `espflash flash --monitor`. The ELF metadata names the
direct-boot image format, and espflash writes that image. Support for the format is not released
yet, so just running the example only works with the unreleased espflash installed locally. A
released espflash still writes an ESP-IDF image, which the ROM does not start directly.

Use a UART port: the USB Serial/JTAG connection drops during deep sleep. The expected output is in
[Monitor](#monitor).

## Building and flashing by hand

The steps below write the same image with a released espflash. They also document the image: the
ELF file's loadable sections at their load addresses, which are flash offsets.

## Prerequisites

- [espflash](https://github.com/esp-rs/espflash). `cargo install espflash --locked` is enough for
  these steps. Just running the example needs the unreleased build installed locally.
- `rust-objcopy`: `cargo install cargo-binutils` and `rustup component add llvm-tools`
- For the ESP32-S3, the `esp` Xtensa toolchain installed via [espup](https://github.com/esp-rs/espup)

## Build

From the repository root:

```shell
cargo xtask build direct-boot-hello-world esp32c6
```

The ELF file ends up in `target/<target>/release/direct-boot-hello-world`:

| Chip                                               | `<target>`                      |
| -------------------------------------------------- | ------------------------------- |
| ESP32-C2, ESP32-C3                                 | `riscv32imc-unknown-none-elf`   |
| ESP32-C5, ESP32-C6, ESP32-C61, ESP32-H2, ESP32-H21 | `riscv32imac-unknown-none-elf`  |
| ESP32-H4, ESP32-P4, ESP32-S31                      | `riscv32imafc-unknown-none-elf` |
| ESP32-S3                                           | `xtensa-esp32s3-none-elf`       |

## Create the flash image

The image is the ELF file's loadable sections at their load addresses, which are flash offsets.
Fill the gaps with `0xff`, the value of erased flash:

```shell
rust-objcopy -O binary --gap-fill 0xff target/riscv32imac-unknown-none-elf/release/direct-boot-hello-world direct-boot-hello-world.bin
```

## Flash

When the chip ran an ESP-IDF image before, erase the flash once, so a stale bootloader or partition
table can't get in the way:

```shell
espflash erase-flash
```

Write the image to flash offset `0x0`:

```shell
espflash write-bin 0x0 direct-boot-hello-world.bin
```

On the ESP32-S3 the ROM looks for the image at `0x400`, and `objcopy` starts the image file at that
offset, so write it to `0x400` instead:

```shell
espflash write-bin 0x400 direct-boot-hello-world.bin
```

## Monitor

```shell
espflash monitor --elf target/riscv32imac-unknown-none-elf/release/direct-boot-hello-world
```

Use a UART port: the USB Serial/JTAG connection drops during deep sleep. Expected output after a
power-on (other resets print their own reset reason):

```text
Hello from direct boot!
reset reason: Some(ChipPowerOn)
[ OK ] .data copied from flash
[ OK ] .bss zeroed
[ OK ] RTC .data copied from flash
[ OK ] .rwtext copied from flash
[ OK ] software interrupt handled
Bing!
Bing!
Bing!
Entering deep sleep for 5 seconds
```

`Bing!` repeats every 5 seconds. A reset during that time means a watchdog the ROM armed is still
running. After the deep-sleep wakeup, the RTC check changes:

```text
Hello from direct boot!
reset reason: Some(CoreDeepSleep)
[ OK ] .data copied from flash
[ OK ] .bss zeroed
[ OK ] RTC .data kept over deep sleep
deep-sleep wakeups since the last reset: 1
...
```

The number of wakeups counts up with every cycle, and starts over after a reset. The ESP32-C2,
ESP32-C61 and ESP32-H4 skip the RTC check.
