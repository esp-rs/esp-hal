# Migration Guide from 1.0.0-beta.0 to 1.0.0-beta.1

## Wi-Fi

### `WifiError::Failed` has been renamed to `WifiError::Other`

Replace all uses of `WifiError::Failed` with `WifiError::Other`.

### ESP-NOW and sniffer no longer borrow `WifiController`

`WifiController::esp_now()` and `WifiController::sniffer()` now return `EspNow` and `Sniffer` without a lifetime parameter. Each instance keeps Wi-Fi initialized until the instance is dropped.

Remove lifetime arguments from ESP-NOW and sniffer types:

```rust
// before
let esp_now = controller.esp_now();
fn task(manager: &'static EspNowManager<'static>) { ... }

// after
let esp_now = controller.esp_now();
fn task(manager: &'static EspNowManager) { ... }
```

You no longer need `mk_static!` on the controller solely to obtain `'static` ESP-NOW or sniffer handles. Drop the controller when you only need the ESP-NOW or sniffer instance:

```rust
let controller = WifiController::new(peripherals.WIFI, Default::default())?;
let esp_now = controller.esp_now();
drop(controller);
// Wi-Fi stays running until `esp_now` is dropped
```

Because the instance no longer borrows the controller, `&mut self` controller methods remain callable while an ESP-NOW or sniffer instance is live. `set_config` can change the mode and restart Wi-Fi, and `set_channel` can move the channel.

### Init-only `ControllerConfig` settings apply only on first Wi-Fi init

When Wi-Fi is already initialized because an ESP-NOW or sniffer guard from a previously dropped controller is still alive, creating a new `WifiController` skips init-only settings: static/dynamic RX and TX buffer counts, `rx_queue_size`, `tx_queue_size`, `rx_ba_win`, `espnow_max_encrypt_num`, and AMPDU/AMSDU settings. Runtime configuration (`set_country_info`, `set_power_saving`, `set_config`, default TX power) is still applied.

### Use `AuthenticationMethodConfig`

```diff
- .with_auth_method(AuthenticationMethod::Wpa2Personal)
- .with_password("PASSWORD".into())
+ .with_authentication(AuthenticationMethodConfig::Wpa2Personal("PASSWORD".try_into()?))
```

Open networks use `AuthenticationMethodConfig::Open`.

### Construct `Ssid` and `Password` with `TryFrom`

```diff
- .with_ssid("SSID")
+ .with_ssid("SSID".try_into()?)
```

SSIDs longer than 32 bytes and passwords longer than 64 bytes now return `WifiError::InvalidSsid` / `WifiError::InvalidPassword` instead of being truncated.

## ESP-NOW

### `ESP_NOW_MAX_DATA_LEN` has been split into `ESP_NOW_MAX_DATA_LEN_V1` and `ESP_NOW_MAX_DATA_LEN_V2`

Replace occurrences of `ESP_NOW_MAX_DATA_LEN` with the `V1` or `V2` const as needed. Note that v1.0 is only used on devices running firmware prior to ESP-IDF v5.4

### ESP-NOW rate configuration

`set_rate(rate)` configured a global STA interface rate via a deprecated IDF function. Rate configuration is now per-peer:

```rust
// Before
esp_now.set_rate(WifiPhyRate::Rate1mL)?;

// After
esp_now.set_peer_rate(
    &peer_address,
    RateConfig {
        phy_mode: PhyMode::_11b,
        rate: WifiPhyRate::Rate1mL,
        ersu: false,
        dcm: false,
    },
)?;
```

The peer must be added with `add_peer` before calling `set_peer_rate`.
