//! # Reading of eFuses (ESP32-P4)

use crate::{analog::adc::Attenuation, peripherals::EFUSE};

#[cfg_attr(not(feature = "unstable"), allow(dead_code))]
mod fields;
#[instability::unstable]
pub use fields::*;

/// Returns whether SPI boot encryption is enabled.
#[instability::unstable]
pub fn flash_encryption() -> bool {
    !super::read_field_le::<u8>(SPI_BOOT_CRYPT_CNT)
        .count_ones()
        .is_multiple_of(2)
}

/// Returns the multiplier for the timeout value of the RWDT STAGE 0 register.
#[instability::unstable]
pub fn rwdt_multiplier() -> u8 {
    super::read_field_le::<u8>(WDT_DELAY_SEL)
}

/// Returns the eFuse block version.
///
/// see <https://github.com/espressif/esp-idf/blob/dc016f5987/components/hal/efuse_hal.c#L27-L30>
#[instability::unstable]
pub fn block_version() -> (u8, u8) {
    (
        super::read_field_le::<u8>(BLK_VERSION_MAJOR),
        super::read_field_le::<u8>(BLK_VERSION_MINOR),
    )
}

/// Returns the factory temperature offset to subtract, in tenths of a degree Celsius.
///
/// See <https://github.com/espressif/esp-idf/blob/d445e947156f276dfe0db5804e4edf6ae90fe6fb/components/esp_hal_ana_conv/esp32p4/include/hal/temperature_sensor_ll.h#L273-L279>.
#[instability::unstable]
pub fn temperature_sensor_calibration() -> Option<i16> {
    let value = super::read_field_le::<u16>(TEMPERATURE_SENSOR);
    Some(super::sign_magnitude(u32::from(value), 9) as i16)
}

/// Returns `(dref, mul)` for a 1.8 V output on LDO unit 3 (channel 4).
///
/// This mirrors esp-idf's `ldo_ll_voltage_to_dref_mul`: the eFuse holds a
/// per-unit gain (`K`), offset (`Vos`) and multiplier (`C`) calibration for
/// `Vout = (Vref * K + Vos) * (1 + 0.25 * mul * C)`. Uncalibrated parts fall
/// back to the nominal `dref = 6`, `mul = 5`.
#[allow(dead_code)]
pub(crate) fn ldo_vo4_1v8_dref_mul() -> (u8, u8) {
    let (major, minor) = block_version();
    let calibrated = major != 0 || minor != 0;

    // Fixed-point by 1000, matching esp-idf's integer implementation.
    let mut k_1000 = 1000i32;
    let mut vos_1000 = 0i32;
    let mut c_1000 = 1000i32;

    if calibrated {
        // LDO_VO4_K is the combined 8-bit value: two high bits in
        // `rd_mac_sys_4` and six low bits in `rd_mac_sys_3`.
        let k = super::read_field_le::<u8>(LDO_VO4_K) as i32;
        let vos = super::read_field_le::<u8>(LDO_VO4_VOS) as i32;
        let c = super::read_field_le::<u8>(LDO_VO4_C) as i32;

        if k != 0 {
            k_1000 = if k & 0x80 != 0 {
                975 - (k & 0x7f)
            } else {
                k + 975
            };
        }
        if vos != 0 {
            vos_1000 = if vos & 0x20 != 0 {
                -(vos & 0x1f) - 3
            } else {
                vos - 3
            };
        }
        if c != 0 {
            c_1000 = if c & 0x20 != 0 {
                990 - (c & 0x1f)
            } else {
                c + 990
            };
        }
    }

    // Search the dref/mul grid for the value closest to 1.8 V.
    let mut best_diff = i32::MAX;
    let mut best_dref = 6u8;
    let mut best_mul = 5u8;
    for dref in 0..16i32 {
        let vref_20 = if dref < 9 {
            10 + dref
        } else {
            20 + (dref - 9) * 2
        };
        for mul in 0..8i32 {
            let vout = (vref_20 * k_1000 + 20 * vos_1000) * (4000 + mul * c_1000);
            let diff = (1800 * 80_000 - vout).abs();
            if diff < best_diff {
                best_diff = diff;
                best_dref = dref as u8;
                best_mul = mul as u8;
            }
        }
    }

    (best_dref, best_mul)
}

/// Returns the version of RTC calibration block.
///
/// see <https://github.com/espressif/esp-idf/blob/08e0d30a74a/components/efuse/esp32p4/esp_efuse_rtc_calib.c#L21>
#[instability::unstable]
pub fn rtc_calib_version() -> u8 {
    // Any non-zero block version selects calibration version 1.
    let (major, minor) = block_version();
    if major > 0 || minor > 0 { 1 } else { 0 }
}

/// Returns the major hardware revision.
pub(crate) fn major_chip_version() -> u8 {
    // WAFER_VERSION_MAJOR_HI and WAFER_VERSION_MAJOR_LO are not adjacent.
    // See <https://github.com/espressif/esp-idf/blob/e4df0c12f70/components/hal/esp32p4/include/hal/efuse_ll.h#L81-L84>.
    (super::read_field_le::<u8>(WAFER_VERSION_MAJOR_HI) << 2)
        | super::read_field_le::<u8>(WAFER_VERSION_MAJOR_LO)
}

/// Returns the minor hardware revision.
pub(crate) fn minor_chip_version() -> u8 {
    super::read_field_le(WAFER_VERSION_MINOR)
}

/// Returns the `RECOVERY_BOOTLOADER_FLASH_SECTOR` eFuse value, which is split into six fields.
///
/// See <https://github.com/espressif/esp-idf/blob/63cfb033de58/components/hal/esp32p4/include/hal/efuse_ll.h#L117-L126>.
pub(crate) fn recovery_bootloader_sector() -> u16 {
    (super::read_field_le::<u16>(RECOVERY_BOOTLOADER_FLASH_SECTOR_11_11) << 11)
        | (super::read_field_le::<u16>(RECOVERY_BOOTLOADER_FLASH_SECTOR_8_10) << 8)
        | (super::read_field_le::<u16>(RECOVERY_BOOTLOADER_FLASH_SECTOR_7_7) << 7)
        | (super::read_field_le::<u16>(RECOVERY_BOOTLOADER_FLASH_SECTOR_3_6) << 3)
        | (super::read_field_le::<u16>(RECOVERY_BOOTLOADER_FLASH_SECTOR_2_2) << 2)
        | super::read_field_le::<u16>(RECOVERY_BOOTLOADER_FLASH_SECTOR_0_1)
}

#[derive(Debug, Clone, Copy, strum::FromRepr)]
#[repr(u32)]
pub(crate) enum EfuseBlock {
    Block0,
    Block1,
    Block2,
    Block3,
    Block4,
    Block5,
    Block6,
    Block7,
    Block8,
    Block9,
    Block10,
}

impl EfuseBlock {
    pub(crate) fn address(self) -> *const u32 {
        use EfuseBlock::*;
        let efuse = EFUSE::regs();
        match self {
            Block0 => efuse.rd_wr_dis().as_ptr(),
            Block1 => efuse.rd_mac_sys0().as_ptr(),
            Block2 => efuse.rd_sys_part1_data(0).as_ptr(),
            Block3 => efuse.rd_usr_data(0).as_ptr(),
            Block4 => efuse.rd_key0_data(0).as_ptr(),
            Block5 => efuse.rd_key1_data(0).as_ptr(),
            Block6 => efuse.rd_key2_data(0).as_ptr(),
            Block7 => efuse.rd_key3_data(0).as_ptr(),
            Block8 => efuse.rd_key4_data(0).as_ptr(),
            Block9 => efuse.rd_key5_data(0).as_ptr(),
            Block10 => efuse.rd_sys_part2_data0().as_ptr(),
        }
    }
}

/// Selects which ADC the eFuse calibration data applies to.
#[instability::unstable]
pub enum AdcCalibUnit {
    /// Selects efuse calibration data for ADC1.
    ADC1,
    /// Selects efuse calibration data for ADC2.
    ADC2,
}

/// Returns the ADC initial code for specified attenuation from efuse.
///
/// see <https://github.com/espressif/esp-idf/blob/08e0d30a74a/components/efuse/esp32p4/esp_efuse_rtc_calib.c#L34>
#[instability::unstable]
pub fn rtc_calib_init_code(unit: AdcCalibUnit, atten: Attenuation) -> Option<u16> {
    if rtc_calib_version() != 1 {
        return None;
    }

    let init_code: u16 = super::read_field_le(match (unit, atten) {
        (AdcCalibUnit::ADC1, Attenuation::_0dB) => ADC1_AVE_INITCODE_ATTEN0,
        (AdcCalibUnit::ADC1, Attenuation::_2p5dB) => ADC1_AVE_INITCODE_ATTEN1,
        (AdcCalibUnit::ADC1, Attenuation::_6dB) => ADC1_AVE_INITCODE_ATTEN2,
        (AdcCalibUnit::ADC1, Attenuation::_11dB) => ADC1_AVE_INITCODE_ATTEN3,
        (AdcCalibUnit::ADC2, Attenuation::_0dB) => ADC2_AVE_INITCODE_ATTEN0,
        (AdcCalibUnit::ADC2, Attenuation::_2p5dB) => ADC2_AVE_INITCODE_ATTEN1,
        (AdcCalibUnit::ADC2, Attenuation::_6dB) => ADC2_AVE_INITCODE_ATTEN2,
        (AdcCalibUnit::ADC2, Attenuation::_11dB) => ADC2_AVE_INITCODE_ATTEN3,
    });

    Some(init_code + 1400) // version 1 logic
}

/// Returns the channel specific calibration compensation.
///
/// see <https://github.com/espressif/esp-idf/blob/08e0d30a74a/components/efuse/esp32p4/esp_efuse_rtc_calib.c#L131>
#[instability::unstable]
pub fn rtc_calib_get_chan_compens(
    unit: AdcCalibUnit,
    channel: u16,
    atten: Attenuation,
) -> Option<i32> {
    if rtc_calib_version() != 1 {
        return None;
    }

    let chan_diff: u32 = super::read_field_le(match (unit, channel) {
        (AdcCalibUnit::ADC1, 0) => ADC1_CH0_ATTEN0_INITCODE_DIFF,
        (AdcCalibUnit::ADC1, 1) => ADC1_CH1_ATTEN0_INITCODE_DIFF,
        (AdcCalibUnit::ADC1, 2) => ADC1_CH2_ATTEN0_INITCODE_DIFF,
        (AdcCalibUnit::ADC1, 3) => ADC1_CH3_ATTEN0_INITCODE_DIFF,
        (AdcCalibUnit::ADC1, 4) => ADC1_CH4_ATTEN0_INITCODE_DIFF,
        (AdcCalibUnit::ADC1, 5) => ADC1_CH5_ATTEN0_INITCODE_DIFF,
        (AdcCalibUnit::ADC1, 6) => ADC1_CH6_ATTEN0_INITCODE_DIFF,
        (AdcCalibUnit::ADC1, 7) => ADC1_CH7_ATTEN0_INITCODE_DIFF,
        (AdcCalibUnit::ADC2, 0) => ADC2_CH0_ATTEN0_INITCODE_DIFF,
        (AdcCalibUnit::ADC2, 1) => ADC2_CH1_ATTEN0_INITCODE_DIFF,
        (AdcCalibUnit::ADC2, 2) => ADC2_CH2_ATTEN0_INITCODE_DIFF,
        (AdcCalibUnit::ADC2, 3) => ADC2_CH3_ATTEN0_INITCODE_DIFF,
        (AdcCalibUnit::ADC2, 4) => ADC2_CH4_ATTEN0_INITCODE_DIFF,
        (AdcCalibUnit::ADC2, 5) => ADC2_CH5_ATTEN0_INITCODE_DIFF,
        _ => return None,
    });

    Some(super::sign_magnitude(chan_diff, 3) * (4 - atten as i32))
}

/// Returns the ADC calibration reference point voltage.
///
/// see <https://github.com/espressif/esp-idf/blob/08e0d30a74a/components/efuse/esp32p4/esp_efuse_rtc_calib.c#L88>
#[instability::unstable]
pub fn rtc_calib_cal_mv(_unit: AdcCalibUnit, atten: Attenuation) -> Option<u16> {
    Some(match atten {
        Attenuation::_0dB => 600,
        Attenuation::_2p5dB => 800,
        Attenuation::_6dB => 1200,
        Attenuation::_11dB => 2300,
    })
}

/// Returns the ADC calibration code.
///
/// see <https://github.com/espressif/esp-idf/blob/08e0d30a74a/components/efuse/esp32p4/esp_efuse_rtc_calib.c#L71>
#[instability::unstable]
pub fn rtc_calib_cal_code(unit: AdcCalibUnit, atten: Attenuation) -> Option<u16> {
    if rtc_calib_version() != 1 {
        return None;
    }

    let cal_vol: u16 = super::read_field_le(match (unit, atten) {
        (AdcCalibUnit::ADC1, Attenuation::_0dB) => ADC1_HI_DOUT_ATTEN0,
        (AdcCalibUnit::ADC1, Attenuation::_2p5dB) => ADC1_HI_DOUT_ATTEN1,
        (AdcCalibUnit::ADC1, Attenuation::_6dB) => ADC1_HI_DOUT_ATTEN2,
        (AdcCalibUnit::ADC1, Attenuation::_11dB) => ADC1_HI_DOUT_ATTEN3,
        (AdcCalibUnit::ADC2, Attenuation::_0dB) => ADC2_HI_DOUT_ATTEN0,
        (AdcCalibUnit::ADC2, Attenuation::_2p5dB) => ADC2_HI_DOUT_ATTEN1,
        (AdcCalibUnit::ADC2, Attenuation::_6dB) => ADC2_HI_DOUT_ATTEN2,
        (AdcCalibUnit::ADC2, Attenuation::_11dB) => ADC2_HI_DOUT_ATTEN3,
    });

    let chk_offset = match atten {
        Attenuation::_0dB | Attenuation::_2p5dB => 2300,
        Attenuation::_6dB | Attenuation::_11dB => 2350,
    };

    Some((chk_offset + super::sign_magnitude(cal_vol as u32, 9)) as u16)
}
