# Migration Guide from 1.2.0 to 1.3.0

## HMAC driver

### `Hmac::new` takes the `SHA` peripheral

Pass `SHA` as the second argument. The `Hmac` owns `SHA` until the `Hmac` is dropped:

```rust
let mut hmac = Hmac::new(peripherals.HMAC, peripherals.SHA);
```

A program that also uses `Sha` or `ShaBackend` passes `peripherals.SHA.reborrow()` to each driver. Drop the driver that owns `SHA` before you create the other driver:

```rust
let mut hmac = Hmac::new(peripherals.HMAC.reborrow(), peripherals.SHA.reborrow());
// Calculate the HMAC.
drop(hmac);

let mut sha_backend = ShaBackend::new(peripherals.SHA.reborrow());
let _driver = sha_backend.start();
```

## RNG driver

### `TrngSource::new` takes `I2S0` on the ESP32

On the ESP32, pass `I2S0` as the third argument:

```rust
let source = TrngSource::new(peripherals.RNG, peripherals.ADC1, peripherals.I2S0);
```

## DMA

### Burst configuration moved from buffers to the DMA config

Set burst sizes through the driver's `apply_dma_config` instead of on the buffer:

```rust
spi.apply_dma_config(
    &DmaConfig::default().with_external_burst(DmaExternalBurst::Size16),
)?;
```

The available sizes depend on the chip and the DMA engine. `InternalBurstConfig::Enabled` becomes the largest `DmaInternalBurst` variant.

To make sure a buffer allows at least a given burst, build it with `new_with_min_burst(descriptors, buffer, BurstSize::Size32)` instead of `new_with_config`, or use `dma_buffers!(SIZE, burst = Size32)`.

## DMA

### Set the channel priority through the driver

`set_priority` and the chip-wide `DmaPriority` are removed. Set the priority on the driver with `apply_dma_config`, using the driver module's `DmaConfig` and `DmaPriority`:

```diff
-channel.set_priority(DmaPriority::Priority1);
+spi.apply_dma_config(
+    &esp_hal::spi::master::DmaConfig::default()
+        .with_priority(esp_hal::spi::master::DmaPriority::Priority1),
+)?;
```

## Memory-to-memory DMA

### `Mem2Mem` types name their DMA engine

`Mem2Mem`, `Mem2MemRx`, `Mem2MemTx`, their transfer types, `SimpleMem2Mem` and `SimpleMem2MemTransfer` have a new type parameter for the DMA engine of the channel. `Mem2Mem::new` infers it from the channel, so only written types change:

```diff
-let mem2mem: Mem2Mem<'static, Blocking> = Mem2Mem::new(peripherals.DMA_CH0);
+let mem2mem: Mem2Mem<'static, Blocking, AhbGdma> = Mem2Mem::new(peripherals.DMA_CH0);
```

The engines are `AhbGdma`, `AxiGdma` (ESP32-P4/S31), `CopyDma` and `CryptoDma` (ESP32-S2), in `esp_hal::dma`.

## RMT

### `Rmt::new` takes a configuration

```diff
-let rmt = Rmt::new(peripherals.RMT, Rate::from_mhz(80))?;
+let rmt = Rmt::new(peripherals.RMT, RmtConfig::default())?;
```

`RmtConfig::with_frequency` sets the group clock on chips that have a group divider. The driver uses the nearest integer divider, and `Rmt::frequency()` returns the actual frequency.

### Channels come from the channel singletons

```diff
-let channel = rmt.channel0.configure_tx(&TxChannelConfig::default())?;
+let channel = rmt.tx_channel(peripherals.RMT_CH0, TxConfig::default())?;
```

Use `async_tx_channel` and `async_rx_channel` on `Rmt<Async>` for async channels. `Rmt<Async>` also creates blocking channels. To use the channel again after the driver is dropped, pass `peripherals.RMT_CH0.reborrow()`.

### `with_memsize` is replaced by channel tuples

```diff
-let channel = rmt.channel0.configure_tx(&TxChannelConfig::default().with_memsize(2))?;
+let channel = rmt.tx_channel((peripherals.RMT_CH0, peripherals.RMT_CH1), TxConfig::default())?;
```

### Channels take a tick rate instead of a divider

```diff
-TxChannelConfig::default().with_clk_divider(80).with_idle_output(true).with_idle_output_level(Level::Low)
+TxConfig::default().with_tick_rate(Rate::from_mhz(1)).with_idle_level(Level::Low)
```

The idle level is always driven. `TxChannel::tick_rate()` returns the actual rate. The carrier is `with_carrier(CarrierConfig)`, with a frequency and a duty cycle. `RxConfig` takes `with_idle_ns` and `with_min_pulse_ns` instead of tick thresholds.

### Transmit and receive take `&mut self`

```diff
-let transaction = channel.transmit(&data)?;
-channel = transaction.wait()?;
+channel.transmit(&data)?;
```

The async methods are `transmit_async` and `receive_async`. `transmit_continuously` is `transmit_loop`, and it returns a `TxLoop` with `stop` and `stop_next`. `receive` returns the number of codes.

### The driver adds the end marker

Remove the end marker from the end of the data. The `EndMarkerMissing` error is removed. Empty data returns `Ok(())`.

### The RMT errors are split

`Error` is replaced by `TxError` and `RxError`. `ConfigError` has new variants: `UnreachableTickRate`, `UnreachableCarrier` and `RxLimitOutOfRange`.

### `PulseCode::try_new` returns a `Result`

`try_new` returns `Result<PulseCode, PulseCodeError>` instead of `Option<PulseCode>`. The error tells which length is out of range. Code that matches on `Some`/`None` or converts the `Option` must change:

```diff
-let Some(code) = PulseCode::try_new(Level::High, high, Level::Low, low) else {
-    return Err(Error::Timing);
-};
+let code = PulseCode::try_new(Level::High, high, Level::Low, low).map_err(|_| Error::Timing)?;
```

The `PulseCode` field is private: use `PulseCode::from(u32)` and `u32::from(code)` instead.

## USB Serial/JTAG driver

### `new` takes the pins

Pass the D+ and D- pins of the PHY that the controller uses, for example GPIO13 and GPIO12 on ESP32-C6:

```diff
-let usb_serial = UsbSerialJtag::new(peripherals.USB_DEVICE, Config::default())?;
+let usb_serial = UsbSerialJtag::new(
+    peripherals.USB_DEVICE,
+    peripherals.GPIO13,
+    peripherals.GPIO12,
+    Config::default(),
+)?;
```

## USB Serial/JTAG driver

### `new` takes a configuration

```diff
-let usb_serial = UsbSerialJtag::new(peripherals.USB_DEVICE);
+let usb_serial = UsbSerialJtag::new(peripherals.USB_DEVICE, Config::default())?;
```

### Blocking writes time out

To wait forever, as before, use `Config::default().with_tx(TxConfig::default().with_timeout_none())`.

### Error types

The transmitter functions return `TxError`, and the receiver functions return `RxError`. The embedded-io traits of `UsbSerialJtag` use `IoError`. Code that matched on `Infallible`, for example `let Ok(count) = rx.read_buffered(&mut buf);`, must handle the error.

## USB Serial/JTAG driver

### Interrupt functions are only available in `Blocking` mode

In `Async` mode, use `read_async` to wait for data.

## I2C driver

### `Instance` no longer implies `Degrade`

Code that is generic over `i2c::master::Instance` or `i2c::slave::Instance` can no longer call `.degrade()`. Require `Into<AnyI2c>` and use `.into()`:

```diff
-fn erase<'d>(i2c: impl Instance + 'd) -> AnyI2c<'d> {
-    i2c.degrade()
+fn erase<'d>(i2c: impl Into<AnyI2c<'d>>) -> AnyI2c<'d> {
+    i2c.into()
 }
```

`AnyI2c::from(peripherals.I2C0)` and `I2c::new(peripherals.I2C0, config)` do not change.

## PSRAM

### esp-hal must be built at opt-level 2 or 3 to use PSRAM on the ESP32-C5, ESP32-C61, and ESP32-H4

At other levels, the PSRAM start-up can call code in flash while it changes the MSPI clocks. The link then fails with `prohibited cross reference from '.rwtext.checked'`. Set the level for esp-hal in the application's `Cargo.toml`:

```toml
[profile.dev.package.esp-hal]
opt-level = 2
```

## CPU control

### `park_core` returns a guard, and `unpark_core` is removed

`CpuControl::park_core` is safe, takes `&self` and returns a `ParkGuard`. The core runs again when the last guard of it drops.

```diff
-unsafe { cpu_control.park_core(Cpu::AppCpu) };
-// ...
-cpu_control.unpark_core(Cpu::AppCpu);
+let parked = cpu_control.park_core(Cpu::AppCpu);
+// ...
+drop(parked);
```

To keep a core parked after the guard goes out of scope, call `ParkGuard::keep_parked`.

```diff
-unsafe { cpu_control.park_core(Cpu::AppCpu) };
+cpu_control.park_core(Cpu::AppCpu).keep_parked();
```

### Programs that start the APP core need esp-hal at `opt-level` 2 or 3

Set the level for esp-hal in each profile that builds it at a lower level:

```toml
[profile.dev.package.esp-hal]
opt-level = 2
```

## USB Serial/JTAG driver

### `write` returns the number of bytes written

Loop until all data is written, or use `embedded_io::Write::write_all`:

```rust
let mut data: &[u8] = b"Hello, world!";
while !data.is_empty() {
    let written = usb_serial.write(data)?;
    data = &data[written..];
}
usb_serial.flush()?;
```

### Flush to send data

After `write` or `write_async`, call `flush` or `flush_async` when the host must see the data. `write!` and `uwrite!` flush.

### Renamed and removed functions

| Removed | Use |
| --- | --- |
| `flush_tx` | `flush` |
| `flush_tx_nb` | `try_flush`, in a loop until it returns `true` |
| `write_byte_nb` | `write_ready` and `write` |
| `read_byte` | `read_buffered` or `read` |
| `drain_rx_fifo(buf)` | `read_buffered(buf)`, which returns `Result<usize, _>` |

## TSENS driver

### New `Temperature` API

`Temperature` fields are now private. Obtain a sample with `TemperatureSensor::get_temperature()`. Use `to_uncalibrated_celsius()` for the value before factory calibration.

The `to_celsius()`, `to_fahrenheit()`, and `to_kelvin()` methods now return `Option<f32>`. They return `None` when factory calibration data is unavailable.

## Flash

### esp-hal must be built at opt-level 2 or 3 to use `Flash`

If the link fails with `prohibited cross reference from '.rwtext.cache_suspend_safe'`, set the level for esp-hal alone in the application's `Cargo.toml`, in each profile that uses `Flash`:

```toml
[profile.dev.package.esp-hal]
opt-level = 2

[profile.release.package.esp-hal]
opt-level = 2
```

## DAC

### Channel type parameter removed

Replace `Dac<'d, DAC1<'d>>` or `Dac<'d, DAC2<'d>>` with `Dac<'d>` in explicit type annotations.

## ECC

### `Ecc::new`, `Ecc::apply_config` and `EccBackend::new` return a `Result`

```diff
-let mut ecc = Ecc::new(peripherals.ECC, ecc::Config::default());
+let mut ecc = Ecc::new(peripherals.ECC, ecc::Config::default()).unwrap();
```

`Config::default()` now enables enhanced security where the chip revision supports it. A point multiplication then runs in constant time, which protects a private scalar such as an ECDH key or an ECDSA nonce from a timing side channel, and takes longer. Turn the mode off only for a public scalar, such as the one in a signature verification:

```diff
-let config = ecc::Config::default();
+let config = ecc::Config::default().with_enhanced_security(false);
```

`enhanced_security` is an `Option<bool>`, and `Config::enhanced_security()` returns one. `None`, the default, resolves to the mode the chip revision supports, and logs a warning on an ESP32-H2 below revision 1.2, where the mode is unavailable and a private scalar stays exposed. `with_enhanced_security(true)` on that revision is refused with `ConfigError::EnhancedSecurityUnsupported`.

## Sleep

### esp-hal must be built at opt-level 2 or 3 to light-sleep or deep-sleep

If the link fails with `prohibited cross reference from '.rwtext.cache_suspend_safe'`, set the level for esp-hal alone in the application's `Cargo.toml`, in each profile that light-sleeps or deep-sleeps:

```toml
[profile.dev.package.esp-hal]
opt-level = 2

[profile.release.package.esp-hal]
opt-level = 2
```

## DAC

### Dropping a DAC driver disables its output

Keep the `Dac` instance alive for as long as its analog output is needed.

## USB OTG

### High speed needs the `embassy-usb` `high-speed` feature

`embassy-usb` 0.7 takes the device speed from the driver, and `Config::max_speed` is gone. For the HS port, enable the `high-speed` feature of `embassy-usb`, otherwise `Builder::new` panics.

## Clock tree

### `*_config_frequency` no longer takes a `ClockTree`

Remove the `clocks` argument: `phy_pll_refclk_config_frequency(clocks, config)` becomes `phy_pll_refclk_config_frequency(config)`.

## RSA driver

### `Rsa::new` takes a `Config`

`Rsa::new(rsa)` becomes `Rsa::new(rsa, rsa::Config::default())`, which returns a `Result`. The default configuration has constant time on and search acceleration off.

### `Rsa::apply_config` replaces the setters

Set constant time and search acceleration with `rsa::Config`. Turn constant time off, or the search on, only when the exponent is public, such as when verifying a signature. Either makes the run time depend on the exponent, and so exposes a private exponent to the timing side channel that constant time mode prevents.

```rust
// Verifying with a public exponent only.
let config = rsa::Config::default()
    .with_constant_time(false)
    .with_search_acceleration(true);
rsa.apply_config(&config).unwrap();
```

`search_acceleration(x)` becomes `with_search_acceleration(x)`. The old `disable_constant_time(x)` did the opposite of its name: it behaved as `with_constant_time(x)`.

## ECC driver

### ECC error type

Use `OperationError` instead of `KeyLengthMismatch` in type annotations. Match `OperationError::ParameterLengthMismatch` for length errors and handle `OperationError::UnsupportedCurve` in exhaustive matches.

## Temperature sensor

### Mutable reads and driver lifetime

Use a mutable driver binding for `get_temperature()`.

Remove explicit `power_up()` calls. To turn the sensor off, drop the driver. Recreate it to turn it on again.

The constructor includes a 300 µs stabilization wait, so an additional startup delay is no longer required.

## PARL_IO

### ESP32-C5 8-bit RX valid pin

`RxEightBits` contains the valid signal. Use `RxPinConfigIncludingValidPin`. Do not add a separate valid pin.

## GPIO

### ESP32-P4 PARL_IO signal names

Rename `PARLIO_*` GPIO signals to `PARL_*`. `PARLIO_TX_DATA0` is `PARL_TX_DATA0`.

## Flash driver

### `AutoPark` requires the `rt` feature

A build without `rt` has no `MultiCoreStrategy::AutoPark`. Select `Error` or `ignore()`. `Error` is the default.

## Multi-core

### App-core startup enables interrupts

`start_app_core` enables interrupts before the closure. Disable interrupts at the start of the closure when the closure must run with interrupts masked.

## ADC driver

### `Adc::new` and calibrated pin setup now return `Result`

`Adc::new` now returns `Result<Self, Error>` on all chips. `AdcConfig::enable_pin_with_cal` is also fallible.

Update call sites to handle errors with `?` or `match`.

### ADC reads now return errors

Blocking and async reads now return `Result<_, Error>`. Nonblocking reads return `nb::Result<_, Error>`.

Handle read failures, including `ChannelNotConfigured` when a channel is not enabled in `AdcConfig`.

### Calibration voltage lookups now return `Option<u16>`

`rtc_calib_cal_mv` and `AdcCalEfuse::cal_mv` now return `Option<u16>` instead of `u16`.

Handle `None` when the reference voltage is unavailable for the requested attenuation.

## software interrupts

### Reserved `FROM_CPU` lines are not on `Peripherals`

`FROM_CPU_INTR0` carries the context switch on ESP32, ESP32-S3, ESP32-C2, ESP32-C3, ESP32-C6 and ESP32-H2. `FROM_CPU_INTR1` carries the context switch of the second CPU on ESP32 and ESP32-S3. ESP32-S2, ESP32-C5, ESP32-C61, ESP32-P4 and ESP32-S31 switch tasks in a CPU-local interrupt, and keep every `FROM_CPU` line.

On ESP32 and ESP32-S3, a second public line is `FROM_CPU_INTR3`. Elsewhere `FROM_CPU_INTR1` remains public.

### RISC-V `DirectBindableCpuInterrupt`

On ESP32-C2 and ESP32-C3, the context switch takes the first direct-bindable CPU interrupt. That line is gone from `DirectBindableCpuInterrupt`, and the other variants moved one place down: what was `Interrupt1` is now `Interrupt0`. The variant docs name the CPU interrupt each variant binds. Check which line your code needs, and rename the variant accordingly.

### ESP32-S2 and ESP32-S3 `Software0`

esp-hal defines that handler now. Remove your own `Software0` definition, or the two collide at link time.

## PCNT driver

### Construct units from singletons

`Pcnt::new` and the `unit0`…`unitN` fields are gone. Build a `Unit` from a `PCNTn_UNITm` singleton (`PCNT` is block 0). `Unit` no longer has a unit-index type parameter.

```diff
-let pcnt = Pcnt::new(peripherals.PCNT);
-let mut unit0 = pcnt.unit0;
+let mut unit0 = Unit::new(peripherals.PCNT0_UNIT0);
```

On ESP32-S31, `PCNT1_UNIT0`...`PCNT1_UNIT3` is also available.

Register interrupt handlers on the unit (`unit0.set_interrupt_handler(...)`). The hardware still has one IRQ per register block; the driver dispatches to the unit whose status bit is set.
