use crate::{analog::adc::Attenuation, efuse::EfuseField, peripherals::EFUSE};

#[cfg_attr(not(feature = "unstable"), allow(dead_code))]
mod fields;
#[instability::unstable]
pub use fields::*;

/// Selects which ADC the eFuse calibration data applies to.
#[instability::unstable]
pub enum AdcCalibUnit {
    /// Selects efuse calibration data for ADC1.
    ADC1,
}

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
/// See: <https://github.com/espressif/esp-idf/blob/dc016f5987/components/hal/efuse_hal.c#L27-L30>
#[instability::unstable]
pub fn block_version() -> (u8, u8) {
    (
        super::read_field_le::<u8>(BLK_VERSION_MAJOR),
        super::read_field_le::<u8>(BLK_VERSION_MINOR),
    )
}

/// Returns the factory temperature offset to subtract, in tenths of a degree Celsius.
///
/// See <https://github.com/espressif/esp-idf/blob/d445e947156f276dfe0db5804e4edf6ae90fe6fb/components/esp_hal_ana_conv/esp32h2/include/hal/temperature_sensor_ll.h#L280-L286>.
#[instability::unstable]
pub fn temperature_sensor_calibration() -> Option<i16> {
    let value = super::read_field_le::<u16>(TEMP_CALIB);
    Some(super::sign_magnitude(u32::from(value), 8) as i16)
}

/// Returns the voltage level of the low-power regulator during sleep.
///
/// See <https://github.com/espressif/esp-idf/blob/4a3d9c600b7e06f2745ee9f43dd48f5cb7cb117b/components/esp_hw_support/port/esp32h2/pmu_sleep.c#L31-L49>.
pub(crate) fn sleep_lp_dbias() -> u8 {
    calibrated_dbias(DSLP_DBIAS).unwrap_or(6)
}

/// Returns the voltage level of the high-power regulator while a high-power clock runs.
///
/// See <https://github.com/espressif/esp-idf/blob/4a3d9c600b7e06f2745ee9f43dd48f5cb7cb117b/components/esp_hw_support/port/esp32h2/pmu_param.c#L416-L439>.
pub(crate) fn active_hp_dbias() -> u8 {
    calibrated_dbias(ACTIVE_HP_DBIAS).map_or(17, |dbias| (dbias + 2).min(31))
}

/// Returns the voltage level of the low-power regulator while a high-power clock runs.
///
/// See <https://github.com/espressif/esp-idf/blob/4a3d9c600b7e06f2745ee9f43dd48f5cb7cb117b/components/esp_hw_support/port/esp32h2/pmu_param.c#L441-L464>.
pub(crate) fn active_lp_dbias() -> u8 {
    calibrated_dbias(ACTIVE_LP_DBIAS).map_or(18, |dbias| (dbias + 2).min(31))
}

/// Returns the factory calibration in `field`, or `None` if the chip has none.
fn calibrated_dbias(field: EfuseField) -> Option<u8> {
    if block_version() < (0, 3) {
        return None;
    }
    let dbias: u8 = super::read_field_le(field);
    (dbias != 0).then_some(dbias)
}

/// Returns the version of RTC calibration block.
///
/// See: <https://github.com/espressif/esp-idf/blob/027613140/components/efuse/esp32h2/esp_efuse_rtc_calib.c#L20>
#[instability::unstable]
pub fn rtc_calib_version() -> u8 {
    let (_major, minor) = block_version();
    if minor >= 2 { 1 } else { 0 }
}

/// Returns the ADC initial code for specified attenuation from efuse.
///
/// See: <https://github.com/espressif/esp-idf/blob/027613140/components/efuse/esp32h2/esp_efuse_rtc_calib.c#L33>
#[instability::unstable]
pub fn rtc_calib_init_code(_unit: AdcCalibUnit, atten: Attenuation) -> Option<u16> {
    let version = rtc_calib_version();

    if version != 1 {
        return None;
    }

    // See: <https://github.com/espressif/esp-idf/blob/027613140/components/efuse/esp32h2/esp_efuse_table.csv#L184-L187>
    let init_code: u16 = super::read_field_le(match atten {
        Attenuation::_0dB => ADC1_AVE_INITCODE_ATTEN0,
        Attenuation::_2p5dB => ADC1_AVE_INITCODE_ATTEN1,
        Attenuation::_6dB => ADC1_AVE_INITCODE_ATTEN2,
        Attenuation::_11dB => ADC1_AVE_INITCODE_ATTEN3,
    });

    Some(init_code + 1600)
}

/// Returns the channel specific calibration compensation.
///
/// See: <https://github.com/espressif/esp-idf/blob/027613140/components/efuse/esp32h2/esp_efuse_rtc_calib.c#L58>
#[instability::unstable]
pub fn rtc_calib_get_chan_compens(
    _unit: AdcCalibUnit,
    channel: u8,
    atten: Attenuation,
) -> Option<i32> {
    let chan_diff: u32 = super::read_field_le(match channel {
        0 => ADC1_CH0_ATTEN0_INITCODE_DIFF,
        1 => ADC1_CH1_ATTEN0_INITCODE_DIFF,
        2 => ADC1_CH2_ATTEN0_INITCODE_DIFF,
        3 => ADC1_CH3_ATTEN0_INITCODE_DIFF,
        _ => ADC1_CH4_ATTEN0_INITCODE_DIFF,
    });

    Some(super::sign_magnitude(chan_diff, 3) * (4 - atten as i32))
}

/// Returns the ADC reference point voltage for specified attenuation in millivolts.
///
/// See: <https://github.com/espressif/esp-idf/blob/027613140/components/efuse/esp32h2/esp_efuse_rtc_calib.c#L91>
#[instability::unstable]
pub fn rtc_calib_cal_mv(_unit: AdcCalibUnit, atten: Attenuation) -> Option<u16> {
    let version = rtc_calib_version();
    let input_vout_mv = match version {
        1 => [750, 1000, 1500, 2800],
        _ => {
            // The required efuse bits for this chip are not burnt.
            // 1100 is the middle of the reference voltage range.
            return Some(1100);
        }
    };

    Some(input_vout_mv[atten as usize])
}

/// Returns the calibration code.
///
/// See: <https://github.com/espressif/esp-idf/blob/027613140/components/efuse/esp32h2/esp_efuse_rtc_calib.c#L91>
#[instability::unstable]
pub fn rtc_calib_cal_code(_unit: AdcCalibUnit, atten: Attenuation) -> Option<u16> {
    let version = rtc_calib_version();

    if version != 1 {
        return None;
    }

    let cal_vol: u16 = super::read_field_le(match atten {
        Attenuation::_0dB => ADC1_HI_DOUT_ATTEN0,
        Attenuation::_2p5dB => ADC1_HI_DOUT_ATTEN1,
        Attenuation::_6dB => ADC1_HI_DOUT_ATTEN2,
        Attenuation::_11dB => ADC1_HI_DOUT_ATTEN3,
    });
    let chk_offset = if atten == Attenuation::_6dB {
        2970
    } else {
        2900
    };
    Some((chk_offset + super::sign_magnitude(cal_vol as u32, 9)) as u16)
}

/// Returns the major hardware revision.
#[instability::unstable]
pub fn major_chip_version() -> u8 {
    super::read_field_le(WAFER_VERSION_MAJOR)
}

/// Returns the minor hardware revision.
#[instability::unstable]
pub fn minor_chip_version() -> u8 {
    super::read_field_le(WAFER_VERSION_MINOR)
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
        let efuse = EFUSE::regs();
        match self {
            Self::Block0 => efuse.rd_wr_dis().as_ptr(),
            Self::Block1 => efuse.rd_mac_sys_0().as_ptr(),
            Self::Block2 => efuse.rd_sys_part1_data0().as_ptr(),
            Self::Block3 => efuse.rd_usr_data0().as_ptr(),
            Self::Block4 => efuse.rd_key0_data0().as_ptr(),
            Self::Block5 => efuse.rd_key1_data0().as_ptr(),
            Self::Block6 => efuse.rd_key2_data0().as_ptr(),
            Self::Block7 => efuse.rd_key3_data0().as_ptr(),
            Self::Block8 => efuse.rd_key4_data0().as_ptr(),
            Self::Block9 => efuse.rd_key5_data0().as_ptr(),
            Self::Block10 => efuse.rd_sys_part2_data0().as_ptr(),
        }
    }
}
