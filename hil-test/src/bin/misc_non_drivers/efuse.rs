//% FEATURES: unstable

#[embedded_test::tests(default_timeout = 2)]
mod tests {
    #[cfg(any(soc_has_wifi, soc_has_bt))]
    use esp_hal::efuse::{self, InterfaceMacAddress, MacAddress};
    use hil_test as _;

    #[init]
    fn init() {
        let peripherals = esp_hal::init(esp_hal::Config::default());
        hil_test::init_logger!(peripherals);
    }

    #[cfg(temp_sensor_driver_supported)]
    #[test]
    fn temperature_calibration_matches_efuse() {
        let Some(calibration) = esp_hal::efuse::temperature_sensor_calibration() else {
            return;
        };
        let (field, mask, sign_bit) = cfg_select! {
            esp32s31 => (esp_hal::efuse::SYS_DATA_PART1_4, 0x3ff, 9),
            esp32p4 => (esp_hal::efuse::TEMPERATURE_SENSOR, 0x3ff, 9),
            esp32h4 => (esp_hal::efuse::TEMP_CALIB, 0x3ff, 9),
            any(esp32c5, esp32c61) => (esp_hal::efuse::TEMPERATURE_SENSOR, 0xffff, 8),
            _ => (esp_hal::efuse::TEMP_CALIB, 0xffff, 8),
        };
        let raw = u32::from(esp_hal::efuse::read_field_le::<u16>(field)) & mask;
        let magnitude = (raw & ((1 << sign_bit) - 1)) as i16;
        let expected = if raw & (1 << sign_bit) == 0 {
            magnitude
        } else {
            -magnitude
        };
        hil_test::assert_eq!(calibration, expected);
    }

    /// All available interface MACs must be distinct from each other.
    #[test]
    fn interface_macs_are_distinct() {
        #[cfg(soc_has_wifi)]
        let sta = efuse::interface_mac_address(InterfaceMacAddress::Station);
        #[cfg(soc_has_wifi)]
        let ap = efuse::interface_mac_address(InterfaceMacAddress::AccessPoint);
        #[cfg(soc_has_bt)]
        let bt = efuse::interface_mac_address(InterfaceMacAddress::Bluetooth);

        #[cfg(soc_has_wifi)]
        assert_ne!(sta, ap);
        #[cfg(all(soc_has_wifi, soc_has_bt))]
        {
            assert_ne!(sta, bt);
            assert_ne!(ap, bt);
        }
    }

    /// The AP MAC must have the locally-administered bit set.
    #[cfg(soc_has_wifi)]
    #[test]
    fn ap_mac_has_local_admin_bit() {
        let ap = efuse::interface_mac_address(InterfaceMacAddress::AccessPoint);
        assert_ne!(ap.as_bytes()[0] & 0x02, 0);
    }

    /// The BT MAC is the controller's public address, so it must keep the base MAC's OUI: the
    /// base MAC on chips without Wi-Fi, base + 1 in the last octet on the ESP32-S31, and base + 2
    /// in the last octet on other chips with Wi-Fi.
    #[cfg(soc_has_bt)]
    #[test]
    fn bt_mac_is_universal() {
        let mut expected: [u8; 6] = efuse::base_mac_address().as_bytes().try_into().unwrap();
        if cfg!(soc_has_wifi) {
            let offset = if cfg!(esp32s31) { 1 } else { 2 };
            expected[5] = expected[5].wrapping_add(offset);
        }

        let bt = efuse::interface_mac_address(InterfaceMacAddress::Bluetooth);
        assert_eq!(bt.as_bytes(), &expected);
    }

    /// Exercises the override flow using unstable helpers:
    /// 1. Station defaults to the eFuse base MAC.
    /// 2. After `override_mac_address`, Station reflects the override.
    /// 3. A second `override_mac_address` returns `AlreadySet`.
    #[cfg(soc_has_wifi)]
    #[test]
    fn set_mac_override_updates_interface_mac() {
        let base = efuse::base_mac_address();
        let sta_before = efuse::interface_mac_address(InterfaceMacAddress::Station);
        assert_eq!(sta_before, base);

        let custom = MacAddress::new_eui48([0x02, 0x00, 0x00, 0x00, 0x00, 0x01]);
        efuse::override_mac_address(custom).expect("first override_mac_address should succeed");

        // Station must now return the overridden MAC
        let sta_after = efuse::interface_mac_address(InterfaceMacAddress::Station);
        assert_eq!(sta_after, custom);
        assert_ne!(sta_after, base);

        // mac_address() must still return the factory eFuse value
        assert_eq!(efuse::base_mac_address(), base);

        // Second set must fail
        let another = MacAddress::new_eui48([0x02, 0x00, 0x00, 0x00, 0x00, 0x02]);
        assert!(efuse::override_mac_address(another).is_err());
    }
}
