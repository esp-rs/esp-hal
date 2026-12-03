# `hil-test`

Hardware-in-loop testing for `esp-hal`.

## Quickstart

We use [embedded-test] as our testing framework. This allows us to write unit and integration tests much in the same way you would for a normal Rust project, when the standard library is available, and to execute them using Cargo's built-in test runner.

[embedded-test]: https://github.com/probe-rs/embedded-test

### Running Tests Locally

We use [probe-rs] for flashing and running the tests on a target device.

```text
cargo install probe-rs-tools \
  --git https://github.com/probe-rs/probe-rs \
  --force --locked
```

Target device **MUST** be connected via its USB-Serial-JTAG port, or if unavailable (eg. ESP32, ESP32-C2, ESP32-S2) then you must connect a compatible debug probe such as an [ESP-Prog].

You can run all tests for a given device by running the following command from the workspace root:

```shell
cargo xtask test $CHIP
```

To run a single test on a target, run the following command from the workspace root:

```shell
# Run GPIO tests for ESP32-C6
cargo xtask test esp32c6 gpio
```

To run only some of the test cases of a binary, add a filter as `binary::filter`:

```shell
# Run the GPIO test cases whose name contains `pad_hold` on ESP32-C6
cargo xtask test esp32c6 gpio::pad_hold
```

If you want to run a test multiple times:

```shell
# Run GPIO tests for ESP32-C6
cargo xtask test esp32c6 gpio --repeat 10
```

Some tests will require physical connections, please see the current [configuration in our runners].

[probe-rs]: https://probe.rs
[ESP-Prog]: https://docs.espressif.com/projects/esp-dev-kits/en/latest/other/esp-prog/user_guide.html
[configuration in our runners]: #running-tests-remotes-ie-on-self-hosted-runners

### Running Tests Remotely (ie. on Self-Hosted Runners)
The [`hil.yml`] workflow builds the test suite for all our available targets and executes them.

Every board carries a pair of connected LP pads and, except for the ESP32, a pair of connected HP
pads. LP and HP pads hold their level through different registers, so the GPIO tests need a
connected pair of each.

Our self-hosted runners have the following setup:
- ESP32-C2 (`esp32c2-jtag`):
  - Devkit: `ESP8684-DevKitM-1` connected via UART (`UART` port).
    - `GPIO18` and `GPIO9` are I2C pins (connected to MCP4725).
    - `GPIO1` is connected to MCP4725 `VOUT` (ADC1).
    - `GPIO2` and `GPIO3` are connected (LP pads).
    - `GPIO10` and `GPIO0` are connected (`GPIO10` is an HP pad, `GPIO0` an LP one - the board
      has no second free HP pad).
  - Probe: `ESP-Prog` connected with the [following connections][connection_c2]
  - RPi: Raspbian 12 configured with the following [setup]
- ESP32-C3 (`rustboard`):
  - Devkit: `ESP32-C3-DevKit-RUST-1` connected via USB-Serial-JTAG (`USB` port).
    - `GPIO4` and `GPIO5` are I2C pins (connected to MCP4725).
    - `GPIO1` is connected to MCP4725 `VOUT` (ADC1).
    - `GPIO2` and `GPIO3` are connected (LP pads).
    - `GPIO6` and `GPIO7` are connected (HP pads).
  - RPi: Raspbian 12 configured with the following [setup]
- ESP32-C5 (`esp32c5-usb`):
  - Devkit: `ESP32-C5-DevKitC-1` connected via USB-Serial-JTAG (`USB` port) and UART (`UART` port).
    - `GPIO2` and `GPIO3` are I2C pins (connected to MCP4725).
    - `GPIO6` is connected to MCP4725 `VOUT` (ADC1).
    - `GPIO9` and `GPIO10` are connected (HP pads).
    - `GPIO4` and `GPIO5` are connected (LP pads).
  - RPi: Raspbian 12 configured with the following [setup]
- ESP32-C6 (`esp32c6-usb`):
  - Devkit: `ESP32-C6-DevKitC-1 V1.2` connected via USB-Serial-JTAG (`USB` port) and UART (`UART` port).
    - `GPIO6` and `GPIO7` are I2C pins (connected to MCP4725).
    - `GPIO4` is connected to MCP4725 `VOUT` (ADC1).
    - `GPIO2` and `GPIO3` are connected (LP pads).
    - `GPIO22` and `GPIO23` are connected (HP pads).
  - RPi: Raspbian 12 configured with the following [setup]
- ESP32-C61 (`esp32c61-usb`):
  - Devkit: `ESP32-C61-DevKitC-1 V2.0` connected via USB-Serial-JTAG (`USB` port) and UART (`UART` port).
    - `GPIO6` and `GPIO7` are I2C pins (connected to MCP4725).
    - `GPIO4` is connected to MCP4725 `VOUT` (ADC1).
    - `GPIO2` and `GPIO3` are connected (LP pads).
    - `GPIO22` and `GPIO23` are connected (HP pads).
  - RPi: Raspbian 12 configured with the following [setup]
- ESP32-H2 (`esp32h2-usb`):
  - Devkit: `ESP32-H2-DevKitM-1` connected via USB-Serial-JTAG (`USB` port) and UART (`UART` port).
    - `GPIO12` and `GPIO22` are I2C pins (connected to MCP4725).
    - `GPIO4` is connected to MCP4725 `VOUT` (ADC1).
    - `GPIO2` and `GPIO3` are connected (HP pads).
    - `GPIO10` and `GPIO11` are connected (LP pads).
  - RPi: Raspbian 12 configured with the following [setup]
- ESP32-H4 (`esp32h4-usb`):
  - Devkit: `ESP32-H4-DevKitC-1` connected via USB-Serial-JTAG (`USB` port) and UART (`UART` port).
    - `GPIO26` and `GPIO27` are I2C pins (connected to MCP4725).
    - `GPIO28` is connected to MCP4725 `VOUT` (ADC1).
    - `GPIO2` and `GPIO3` are connected (LP pads).
    - `GPIO19` and `GPIO20` are connected (HP pads).
  - RPi: Raspbian 12 configured with the following [setup]
- ESP32-P4 (`esp32p4`):
  - Devkit: `ESP32-P4 EV Board 1.6 (rev 3.1)` connected via USB-Serial-JTAG (`USB` port).
    - `GPIO2` and `GPIO3` are I2C pins (connected to MCP4725).
    - `GPIO20` is connected to MCP4725 `VOUT` (ADC1).
    - `GPIO5` and `GPIO6` are connected (LP pads).
    - `GPIO46` and `GPIO53` are connected (HP pads).
    - `Ethernet` cable is connected to the runner
  - RPi: Raspbian 12 configured with the following [setup]
- ESP32-S2 (`esp32s2-jtag`):
  - Devkit: `ESP32-S2-Saola-1` connected via UART (`UART` port).
    - `GPIO2` and `GPIO3` are I2C pins (connected to MCP4725).
    - `GPIO7` is connected to MCP4725 `VOUT` (ADC1).
    - `GPIO9` and `GPIO10` are connected (LP pads).
    - `GPIO37` and `GPIO38` are connected (HP pads).
  - Probe: `ESP-Prog` connected with the [following connections][connection_s2]
  - RPi: Raspbian 12 configured with the following [setup]
- ESP32-S3 (`esp32s3-usb`):
  - Devkit: `ESP32-S3-DevKitC-1` connected via USB-Serial-JTAG (`USB` port) and UART (`UART` port).
    - `GPIO2` and `GPIO3` are I2C pins (connected to MCP4725).
    - `GPIO7` is connected to MCP4725 `VOUT` (ADC1).
    - `GPIO9` and `GPIO10` are connected (LP pads).
    - `GPIO40` and `GPIO41` are connected (HP pads).
  - RPi: Raspbian 12 configured with the following [setup]
- ESP32-S31 (`esp32s31-jtag`):
  - Devkit: `ESP32-S31-Function-CoreBoard-1` connected via USB-Serial-JTAG (`USB` port) and UART (`UART` port).
    - `GPIO0` and `GPIO1` are I2C pins (connected to MCP4725).
    - `GPIO47` is connected to MCP4725 `VOUT` (ADC1).
    - `GPIO2` and `GPIO3` are connected (LP pads).
    - `GPIO43` and `GPIO44` are connected (HP pads).
    - `Ethernet` cable is connected to the runner
  - Probe: `ESP-Prog` connected with the [following connections][connection_s31]
  - RPi: Raspbian 12 configured with the following [setup]
- ESP32 (`esp32-jtag`):
  - Devkit: `ESP32-ETHERNET-A-v1.2` connected via USB-Serial-JTAG (`USB` port).
    - `GPIO32` and `GPIO33` are I2C pins (connected to MCP4725).
    - `GPIO36` is connected to MCP4725 `VOUT` (ADC1).
    - `GPIO2` and `GPIO4` are connected (LP pads). The used devkit exposes no free HP pad, so the HP tests do not run on this chip.
    - `Ethernet` cable is connected to the runner
  - RPi: Raspbian 12 configured with the following [setup]

[connection_s31]: https://docs.espressif.com/projects/esp-idf/en/latest/esp32s31/api-guides/jtag-debugging/configure-other-jtag.html#configure-hardware
[connection_c2]: https://docs.espressif.com/projects/esp-idf/en/stable/esp32c2/api-guides/jtag-debugging/configure-other-jtag.html#configure-hardware
[connection_s2]: https://docs.espressif.com/projects/esp-idf/en/stable/esp32s2/api-guides/jtag-debugging/configure-other-jtag.html#configure-hardware
[`hil.yml`]: https://github.com/esp-rs/esp-hal/blob/main/.github/workflows/hil.yml
[setup]: #rpi-setup

#### RPi Setup
```bash
# Install Rust:
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- --default-toolchain stable -y --profile minimal
# Source the current shell:
. "$HOME/.cargo/env"
# Install dependencies
sudo apt install -y pkg-config libudev-dev uhubctl
# Install probe-rs
cargo install probe-rs-tools --git https://github.com/probe-rs/probe-rs --force
# Add the udev rules
wget -O - https://probe.rs/files/69-probe-rs.rules | sudo tee /etc/udev/rules.d/69-probe-rs.rules > /dev/null
# Add the user to plugdev group
sudo usermod -a -G plugdev $USER
# Install espflash
ARCH=$($HOME/.cargo/bin/rustup show | grep "Default host" | sed -e 's/.* //')
curl -L "https://github.com/esp-rs/espflash/releases/latest/download/espflash-${ARCH}.zip" -o "${HOME}/.cargo/bin/espflash.zip"
unzip "${HOME}/.cargo/bin/espflash.zip" -d "${HOME}/.cargo/bin/"
rm "${HOME}/.cargo/bin/espflash.zip"
chmod u+x "${HOME}/.cargo/bin/espflash"
# Reboot the runner
sudo reboot
```

## Adding New Tests

1. Create a new integration test file (`tests/$PERIPHERAL.rs`)
2. Add a corresponding `[[test]]` entry to `Cargo.toml` (**MUST** set `harness = false`)
3. Write the tests
4. Document any necessary physical connections on boards connected to self-hosted runners
5. Add a header in the test stating which targets support the given tests. The `//% CHIP_FILTER:`
   line is a boolean expression evaluated per chip, where a symbol is either a chip name, a boolean
   cfg name (exactly as it appears in `#[cfg(...)]`), or a key-value cfg name that can be compared
   with `==` / `!=` and a quoted string. It supports `&&`, `||`, `!` and parentheses, so you
   can do any of the following:
```rust
//! Test Name

// An explicit list of chips (OR them together):
//% CHIP_FILTER: esp32 || esp32c3 || esp32c6 || esp32h2 || esp32s2 || esp32s3

// Every chip whose driver/peripheral is supported (preferred — no need to touch this when a new
// chip gains support):
//% CHIP_FILTER: i2c_master_driver_supported

// A capability, but excluding a chip that is otherwise capable yet incompatible with this test:
//% CHIP_FILTER: spi_slave_supports_dma && !esp32

// Combine capabilities and group with parentheses:
//% CHIP_FILTER: adc_driver_supported && (esp32c6 || esp32h2)

// Filter by a key-value cfg symbol (when a boolean flag is not enough):
//% CHIP_FILTER: riscv && interrupt_controller != "clic"
```
If the test is supported by all the targets, you can omit the header. See [`xtask/README.md`](../xtask/README.md) for the full description of the metadata keys.

6. Write some documentation at the top of the `tests/$PERIPHERAL.rs` file with the pins being used and the required connections, if applicable.

## Serial tests

probe-rs cannot run a test that stops the JTAG link or resets the chip, for example a test of light
or deep sleep. Such a test is a plain `#[main]` program with the `serial-test` feature, which
reports its result on UART0:

```rust
//% FEATURES: unstable serial-test

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    hil_test::init_logger!(peripherals);
    // ...
    assert!(ok, "what went wrong");
    hil_test::pass()
}
```

`hil_test::pass()` reports a pass, and a panic reports a failure with its message. The result goes
through the logger, so the test reports nothing before `hil_test::init_logger!`.

xtask runs a serial test with `espflash flash --monitor` through the UART bridge of the board, and
skips the test if no UART bridge has the chip. It uses `ESPFLASH_PORT` if set, otherwise it asks
espflash which UART bridge has the chip. `ESPFLASH_PORT` cannot be a USB-Serial-JTAG port. With
several boards of the chip connected, a terminal gets a prompt and anything else gets an error, so
set `ESPFLASH_PORT`. USB-Serial-JTAG would not do: a
light sleep stops it, and it cannot reset a chip in deep sleep. The serial tests run after the
probe-rs tests. `elfs --runner serial` or `--runner probe-rs` runs only the ELFs of one runner.

After a serial test, xtask erases the header of the app and resets the chip, so that the next
probe-rs test finds it awake. The chip cannot stay in the ROM bootloader instead: the resets of
probe-rs do not read the boot mode pins again, so the chip would wait for a download.

espflash puts its terminal in raw mode, so xtask starts it without a terminal, and Ctrl+C does not
reach it. On Linux it ends with xtask. Elsewhere, stop an espflash that outlives xtask yourself,
because it keeps the port open.

The serial tests need espflash 4.5 or newer on `PATH`, and 4.7 for the ESP32-C61, ESP32-H4 and
ESP32-S31.

## Logging in tests

The tests print [defmt] logs. The default `log-serial` feature prints them through `esp-log`,
on the USB-Serial-JTAG port if the chip has one, and on UART0's default TX pin if not.
`probe-rs run` reads the serial port of the probe and decodes the logs. It shows the log of a test
only if the test fails. Use `--nocapture` to see the logs of all tests.

A test installs the logger with `hil_test::init_logger!(peripherals)` after `esp_hal::init`. The
macro moves the port it logs on out of `peripherals`. The logger uses the unstable UART and
USB-Serial-JTAG drivers, so a test that does not enable `unstable` prints no logs.

If the serial port of the probe is not connected to the chip, for example an ESP-Prog with the
UART of the chip on a separate USB cable, set the port in the probe-rs configuration file:

```toml
[probes."0403:6010".serial]
port = "/dev/ttyUSB2" # or `usb = "VID:PID[:serial]"`
```

A test that uses UART0 or the USB-Serial-JTAG port for itself logs over RTT instead. Polling RTT
halts the cores, so use it only for these tests:

```rust
//% FEATURES: log-rtt
//% DEFAULT-FEATURES: false
```

[defmt]: https://github.com/knurling-rs/defmt
