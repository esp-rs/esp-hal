# Migration Guide from 0.18.0 to 0.19.0

## Deprecation

### Use `esp-log` instead of esp-println

Replace the `esp-println` dependency with `esp-log`, with the chip feature and `log-04` or `defmt`, and enable esp-hal's `unstable` feature. Install the logger after `esp_hal::init`:

```rust
let peripherals = esp_hal::init(esp_hal::Config::default());
esp_log::init_uart!(peripherals); // or `esp_log::init_usb!(peripherals)`
```

Replace `esp_println::println!` with `log::info!` or the matching defmt macro. Output before `esp_hal::init` is not printed.
