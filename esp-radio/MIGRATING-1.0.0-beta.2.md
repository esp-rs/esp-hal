# Migration Guide from 1.0.0-beta.2 to 1.0.0-rc.0

## Wi-Fi

### `WifiController::new` returns `WifiError::InUse` while Wi-Fi is in use

Creating a `WifiController` while an ESP-NOW or sniffer instance from a dropped controller is still alive now returns `WifiError::InUse`. Before, the controller was created and the init-only `ControllerConfig` settings were ignored. Drop the ESP-NOW and sniffer instances before creating a new controller.

`WifiError::InUse` requires the `unstable` feature, which ESP-NOW and the sniffer already need. Without it, `WifiController::new` panics if a previous controller was leaked, for example with `core::mem::forget`.

### Sniffer `data` and `len` exclude FCS and are empty for miscellaneous or receive-error callbacks

Remove caller-side FCS subtraction.

### Default country is now world safe mode

The default `ControllerConfig::country_info` changed from `"CN"` to `"01"` (world safe mode) with IEEE 802.11d enabled.

An access point on channels 12, 13, 149 or 165 is now rejected with `WifiError::InvalidArguments`, even when a station is connected at the same time. Set a country that allows the channel. This requires the `unstable` feature:

```rust
let config = ControllerConfig::default().with_country_info(CountryInfo::from(*b"CN"));
```

### Explicit countries use the regulatory channel ranges

Previously every country allowed channels 1-13 and IEEE 802.11d was disabled. The channel ranges now come from the driver's regulatory table, for example `"US"` only allows channels 1-11, and 802.11d is enabled. To always use the configured country disable 802.11d:

```rust
let config = ControllerConfig::default()
    .with_country_info(CountryInfo::from(*b"US").with_ieee80211d_enabled(false));
```

### `AccessPointInfo` moved to `scan` module

Replace `esp_radio::wifi::ap::AccessPointInfo` with `esp_radio::wifi::scan::AccessPointInfo`.
