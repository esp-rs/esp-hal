//! eFuse fields for the ESP32-P4.
//!
//! This file was generated from espefuse/efuse_defs/esp32p4_v3.0.yaml
//! (eFuse table version 0b11fcae5408d9e48251cefb10178c11).
//!
//! For information on how to regenerate these files, please refer to the
//! `xtask` package's `README.md` file.
use crate::efuse::EfuseField;

/// Disable programming of individual eFuses
pub const WR_DIS: EfuseField = EfuseField::new(0, 0, 0, 32);
/// Disable reading from BlOCK4-10
pub const RD_DIS: EfuseField = EfuseField::new(0, 1, 32, 7);
/// Represents the starting flash sector (flash sector size is 0x1000) of the recovery bootloader
/// used by the ROM bootloader If the primary bootloader fails. 0 and 0xFFF - this feature is
/// disabled
pub const RECOVERY_BOOTLOADER_FLASH_SECTOR_0_1: EfuseField = EfuseField::new(0, 1, 39, 2);
/// Set this bit to disable function of usb switch to jtag in module of usb device
pub const DIS_USB_JTAG: EfuseField = EfuseField::new(0, 1, 41, 1);
/// Represents the starting flash sector (flash sector size is 0x1000) of the recovery bootloader
/// used by the ROM bootloader If the primary bootloader fails. 0 and 0xFFF - this feature is
/// disabled
pub const RECOVERY_BOOTLOADER_FLASH_SECTOR_2_2: EfuseField = EfuseField::new(0, 1, 42, 1);
/// Set this bit to disable USB-Serial-JTAG
pub const DIS_USB_SERIAL_JTAG: EfuseField = EfuseField::new(0, 1, 43, 1);
/// Set this bit to disable the function that forces chip into download mode
pub const DIS_FORCE_DOWNLOAD: EfuseField = EfuseField::new(0, 1, 44, 1);
/// Set this bit to disable accessing MSPI flash/MSPI ram by SYS AXI matrix during
/// boot_mode_download
pub const SPI_DOWNLOAD_MSPI_DIS: EfuseField = EfuseField::new(0, 1, 45, 1);
/// Set this bit to disable TWAI function
pub const DIS_TWAI: EfuseField = EfuseField::new(0, 1, 46, 1);
/// Set this bit to enable selection between usb_to_jtag and pad_to_jtag through strapping gpio25
/// when both EFUSE_DIS_PAD_JTAG and EFUSE_DIS_USB_JTAG are equal to 0
pub const JTAG_SEL_ENABLE: EfuseField = EfuseField::new(0, 1, 47, 1);
/// Set odd bits to disable JTAG in the soft way. JTAG can be enabled in HMAC module
pub const SOFT_DIS_JTAG: EfuseField = EfuseField::new(0, 1, 48, 3);
/// Set this bit to disable JTAG in the hard way. JTAG is disabled permanently
pub const DIS_PAD_JTAG: EfuseField = EfuseField::new(0, 1, 51, 1);
/// Set this bit to disable flash manual encrypt function (except in SPI boot mode)
pub const DIS_DOWNLOAD_MANUAL_ENCRYPT: EfuseField = EfuseField::new(0, 1, 52, 1);
/// Represents the starting flash sector (flash sector size is 0x1000) of the recovery bootloader
/// used by the ROM bootloader If the primary bootloader fails. 0 and 0xFFF - this feature is
/// disabled
pub const RECOVERY_BOOTLOADER_FLASH_SECTOR_3_6: EfuseField = EfuseField::new(0, 1, 53, 4);
/// 0: intphy(gpio24/25) <---> usb_device 1: intphy(26/27) <---> usb_otg11.1: intphy(gpio26/27)
/// <---> usb_device 1: intphy(24/25) <---> usb_otg11
pub const USB_PHY_SEL: EfuseField = EfuseField::new(0, 1, 57, 1);
/// Set the bits to control validation of HUK generate mode. Odd of 1 is invalid; even of 1 is valid
pub const HUK_GEN_STATE: EfuseField = EfuseField::new(0, 1, 58, 5);
/// Represents the starting flash sector (flash sector size is 0x1000) of the recovery bootloader
/// used by the ROM bootloader If the primary bootloader fails. 0 and 0xFFF - this feature is
/// disabled
pub const RECOVERY_BOOTLOADER_FLASH_SECTOR_7_7: EfuseField = EfuseField::new(0, 1, 63, 1);
/// Represents the starting flash sector (flash sector size is 0x1000) of the recovery bootloader
/// used by the ROM bootloader If the primary bootloader fails. 0 and 0xFFF - this feature is
/// disabled
pub const RECOVERY_BOOTLOADER_FLASH_SECTOR_8_10: EfuseField = EfuseField::new(0, 2, 64, 3);
/// Represents the starting flash sector (flash sector size is 0x1000) of the recovery bootloader
/// used by the ROM bootloader If the primary bootloader fails. 0 and 0xFFF - this feature is
/// disabled
pub const RECOVERY_BOOTLOADER_FLASH_SECTOR_11_11: EfuseField = EfuseField::new(0, 2, 67, 1);
/// Set the bits to control key manager random number switch cycle. 0: control by register. 1: 8 km
/// clk cycles. 2: 16 km cycles. 3: 32 km cycles
pub const KM_RND_SWITCH_CYCLE: EfuseField = EfuseField::new(0, 2, 68, 1);
/// EFUSE_KM_DEPLOY_ONLY_ONCE and EFUSE_KM_DEPLOY_ONLY_ONCE_H together form one field:
/// {EFUSE_KM_DEPLOY_ONLY_ONCE_H; EFUSE_KM_DEPLOY_ONLY_ONCE\[3:0\]}. Set each bit to control whether
/// corresponding key can only be deployed once. 1 is true; 0 is false. bit 0: ecsda; bit 1: xts;
/// bit2: hmac; bit3: ds; bit4:psram
pub const KM_DEPLOY_ONLY_ONCE: EfuseField = EfuseField::new(0, 2, 69, 4);
/// EFUSE_FORCE_USE_KEY_MANAGER_KEY and EFUSE_FORCE_USE_KEY_MANAGER_KEY_H together form one field:
/// {EFUSE_FORCE_USE_KEY_MANAGER_KEY_H; EFUSE_FORCE_USE_KEY_MANAGER_KEY\[3:0\]}. Set each bit to
/// control whether corresponding key must come from key manager. 1 is true; 0 is false. bit 0:
/// ecsda; bit 1: xts; bit2: hmac; bit3: ds; bit4:psram
pub const FORCE_USE_KEY_MANAGER_KEY: EfuseField = EfuseField::new(0, 2, 73, 4);
/// Set this bit to disable software written init key; and force use efuse_init_key
pub const FORCE_DISABLE_SW_INIT_KEY: EfuseField = EfuseField::new(0, 2, 77, 1);
/// Set this bit to config flash encryption xts-512 key; else use xts-256 key when using the key
/// manager
pub const KM_XTS_KEY_LENGTH_256: EfuseField = EfuseField::new(0, 2, 78, 1);
/// Set this bit to permanently turn on ECC const-time mode
pub const ECC_FORCE_CONST_TIME: EfuseField = EfuseField::new(0, 2, 79, 1);
/// Set this bit to power on XPD in download mode
pub const DOWNLOAD_MODE_XPD_ON: EfuseField = EfuseField::new(0, 2, 80, 1);
/// Select lp wdt timeout threshold at startup = initial timeout value * (2 ^ (EFUSE_WDT_DELAY_SEL +
/// 1))
pub const WDT_DELAY_SEL: EfuseField = EfuseField::new(0, 2, 81, 1);
/// Set this bit to enable SPI boot encrypt/decrypt. Odd number of 1: enable. even number of 1:
/// disable
pub const SPI_BOOT_CRYPT_CNT: EfuseField = EfuseField::new(0, 2, 82, 3);
/// Revoke 1st secure boot key
pub const SECURE_BOOT_KEY_REVOKE0: EfuseField = EfuseField::new(0, 2, 85, 1);
/// Revoke 2nd secure boot key
pub const SECURE_BOOT_KEY_REVOKE1: EfuseField = EfuseField::new(0, 2, 86, 1);
/// Revoke 3rd secure boot key
pub const SECURE_BOOT_KEY_REVOKE2: EfuseField = EfuseField::new(0, 2, 87, 1);
/// Purpose of Key0
pub const KEY_PURPOSE_0: EfuseField = EfuseField::new(0, 2, 88, 4);
/// Purpose of Key1
pub const KEY_PURPOSE_1: EfuseField = EfuseField::new(0, 2, 92, 4);
/// Purpose of Key2
pub const KEY_PURPOSE_2: EfuseField = EfuseField::new(0, 3, 96, 4);
/// Purpose of Key3
pub const KEY_PURPOSE_3: EfuseField = EfuseField::new(0, 3, 100, 4);
/// Purpose of Key4
pub const KEY_PURPOSE_4: EfuseField = EfuseField::new(0, 3, 104, 4);
/// Purpose of Key5
pub const KEY_PURPOSE_5: EfuseField = EfuseField::new(0, 3, 108, 4);
/// Configures the clock random divide mode to determine the dpa secure level
pub const SEC_DPA_LEVEL: EfuseField = EfuseField::new(0, 3, 112, 2);
/// Reserved; it was created by set_missed_fields_in_regs func
pub const RESERVE_0_114: EfuseField = EfuseField::new(0, 3, 114, 1);
/// Sets this bit to enable xts clock anti-dpa attack function
pub const XTS_DPA_CLK_ENABLE: EfuseField = EfuseField::new(0, 3, 115, 1);
/// Set this bit to enable secure boot
pub const SECURE_BOOT_EN: EfuseField = EfuseField::new(0, 3, 116, 1);
/// Set this bit to enable revoking aggressive secure boot
pub const SECURE_BOOT_AGGRESSIVE_REVOKE: EfuseField = EfuseField::new(0, 3, 117, 1);
/// EFUSE_KM_DEPLOY_ONLY_ONCE and EFUSE_KM_DEPLOY_ONLY_ONCE_H together form one field:
/// {EFUSE_KM_DEPLOY_ONLY_ONCE_H; EFUSE_KM_DEPLOY_ONLY_ONCE\[3:0\]}. Set each bit to control whether
/// corresponding key can only be deployed once. 1 is true; 0 is false. bit 0: ecsda; bit 1: xts;
/// bit2: hmac; bit3: ds; bit4:psram
pub const KM_DEPLOY_ONLY_ONCE_H: EfuseField = EfuseField::new(0, 3, 118, 1);
/// EFUSE_FORCE_USE_KEY_MANAGER_KEY and EFUSE_FORCE_USE_KEY_MANAGER_KEY_H together form one field:
/// {EFUSE_FORCE_USE_KEY_MANAGER_KEY_H; EFUSE_FORCE_USE_KEY_MANAGER_KEY\[3:0\]}. Set each bit to
/// control whether corresponding key must come from key manager. 1 is true; 0 is false. bit 0:
/// ecsda; bit 1: xts; bit2: hmac; bit3: ds; bit4:psram
pub const FORCE_USE_KEY_MANAGER_KEY_H: EfuseField = EfuseField::new(0, 3, 119, 1);
/// Reserved; it was created by set_missed_fields_in_regs func
pub const RESERVE_0_120: EfuseField = EfuseField::new(0, 3, 120, 2);
/// Set this bit to enable ECC for flash boot
pub const FLASH_ECC_EN: EfuseField = EfuseField::new(0, 3, 122, 1);
/// Set this bit to disable download via USB-OTG
pub const DIS_USB_OTG_DOWNLOAD_MODE: EfuseField = EfuseField::new(0, 3, 123, 1);
/// Configures flash waiting time after power-up; in unit of ms. When the value less than 15; the
/// waiting time is the configurable value. Otherwise; the waiting time is 30
pub const FLASH_TPUW: EfuseField = EfuseField::new(0, 3, 124, 4);
/// Set this bit to disable download mode (boot_mode\[3:0\] = 0; 1; 2; 4; 5; 6; 7)
pub const DIS_DOWNLOAD_MODE: EfuseField = EfuseField::new(0, 4, 128, 1);
/// Set this bit to disable direct boot mode
pub const DIS_DIRECT_BOOT: EfuseField = EfuseField::new(0, 4, 129, 1);
/// Set this bit to disable USB-Serial-JTAG print during rom boot
pub const DIS_USB_SERIAL_JTAG_ROM_PRINT: EfuseField = EfuseField::new(0, 4, 130, 1);
/// set this bit to lock the key manager key after deploy
pub const LOCK_KM_KEY: EfuseField = EfuseField::new(0, 4, 131, 1);
/// Set this bit to disable the USB-Serial-JTAG download function
pub const DIS_USB_SERIAL_JTAG_DOWNLOAD_MODE: EfuseField = EfuseField::new(0, 4, 132, 1);
/// Set this bit to enable security download mode
pub const ENABLE_SECURITY_DOWNLOAD: EfuseField = EfuseField::new(0, 4, 133, 1);
/// Set the type of UART printing; 00: force enable printing; 01: enable printing when GPIO8 is
/// reset at low level; 10: enable printing when GPIO8 is reset at high level; 11: force disable
/// printing
pub const UART_PRINT_CONTROL: EfuseField = EfuseField::new(0, 4, 134, 2);
/// Set this bit to force ROM code to send a resume command during SPI boot
pub const FORCE_SEND_RESUME: EfuseField = EfuseField::new(0, 4, 136, 1);
/// Secure version used by ESP-IDF anti-rollback feature
pub const SECURE_VERSION: EfuseField = EfuseField::new(0, 4, 137, 16);
/// Represents whether secure boot do fast verification on wake is disabled. 0: enabled 1: disabled
pub const SECURE_BOOT_DISABLE_FAST_WAKE: EfuseField = EfuseField::new(0, 4, 153, 1);
/// Set bits to enable hysteresis function of PAD0~27
pub const HYS_EN_PAD: EfuseField = EfuseField::new(0, 4, 154, 1);
/// Purpose of Key0. The 5-th bit
pub const KEY_PURPOSE_0_H: EfuseField = EfuseField::new(0, 4, 155, 1);
/// Purpose of Key1. The 5-th bit
pub const KEY_PURPOSE_1_H: EfuseField = EfuseField::new(0, 4, 156, 1);
/// Purpose of Key2. The 5-th bit
pub const KEY_PURPOSE_2_H: EfuseField = EfuseField::new(0, 4, 157, 1);
/// Purpose of Key3. The 5-th bit
pub const KEY_PURPOSE_3_H: EfuseField = EfuseField::new(0, 4, 158, 1);
/// Purpose of Key4. The 5-th bit
pub const KEY_PURPOSE_4_H: EfuseField = EfuseField::new(0, 4, 159, 1);
/// Output LDO VO0 tieh source select. 0: 1'b1 1: sdmmc1 2: reg 3:sdmmc0
pub const PXA0_TIEH_SEL_0: EfuseField = EfuseField::new(0, 5, 160, 2);
/// Represents whether to enable PVT power glitch monitor function.1:Enable. 0:Disable
pub const PVT_GLITCH_EN: EfuseField = EfuseField::new(0, 5, 162, 1);
/// Reserved; it was created by set_missed_fields_in_regs func
pub const RESERVE_0_163: EfuseField = EfuseField::new(0, 5, 163, 1);
/// Purpose of Key5. The 5-th bit
pub const KEY_PURPOSE_5_H: EfuseField = EfuseField::new(0, 5, 164, 1);
/// Reserved; it was created by set_missed_fields_in_regs func
pub const RESERVE_0_165: EfuseField = EfuseField::new(0, 5, 165, 2);
/// EFUSE_KM_DISABLE_DEPLOY_MODE and EFUSE_KM_DISABLE_DEPLOY_MODE_H together form one field:
/// {EFUSE_KM_DISABLE_DEPLOY_MODE_H; EFUSE_KM_DISABLE_DEPLOY_MODE\[3:0\]}. Set each bit to control
/// whether corresponding key's deploy mode of new value deployment is disabled. 1 is true; 0 is
/// false. bit 0: ecsda; bit 1: xts; bit2: hmac; bit3: ds; bit4:psram
pub const KM_DISABLE_DEPLOY_MODE_H: EfuseField = EfuseField::new(0, 5, 167, 1);
/// EFUSE_KM_DISABLE_DEPLOY_MODE and EFUSE_KM_DISABLE_DEPLOY_MODE_H together form one field:
/// {EFUSE_KM_DISABLE_DEPLOY_MODE_H; EFUSE_KM_DISABLE_DEPLOY_MODE\[3:0\]}. Set each bit to control
/// whether corresponding key's deploy mode of new value deployment is disabled. 1 is true; 0 is
/// false. bit 0: ecsda; bit 1: xts; bit2: hmac; bit3: ds; bit4:psram
pub const KM_DISABLE_DEPLOY_MODE: EfuseField = EfuseField::new(0, 5, 168, 4);
/// Reserved; it was created by set_missed_fields_in_regs func
pub const RESERVE_0_172: EfuseField = EfuseField::new(0, 5, 172, 4);
/// Sets this bit to control the xts pseudo-round anti-dpa attack function. 0: controlled by
/// register. 1-3: the higher the value is; the more pseudo-rounds are inserted to the xts-aes
/// calculation
pub const XTS_DPA_PSEUDO_LEVEL: EfuseField = EfuseField::new(0, 5, 176, 2);
/// HP system power source select. 0:LDO 1: DCDC
pub const HP_PWR_SRC_SEL: EfuseField = EfuseField::new(0, 5, 178, 1);
/// Represents whether secure boot using SHA-384 is enabled. 0: disable 1: enable
pub const SECURE_BOOT_SHA384_EN: EfuseField = EfuseField::new(0, 5, 179, 1);
/// Set this bit to disable watch dog
pub const DIS_WDT: EfuseField = EfuseField::new(0, 5, 180, 1);
/// Set bit to disable super-watchdog
pub const DIS_SWD: EfuseField = EfuseField::new(0, 5, 181, 1);
/// Use to configure glitch mode
pub const PVT_GLITCH_MODE: EfuseField = EfuseField::new(0, 5, 182, 2);
/// Reserved; it was created by set_missed_fields_in_regs func
pub const RESERVE_0_184: EfuseField = EfuseField::new(0, 5, 184, 8);
/// MAC address
pub const MAC0: EfuseField = EfuseField::new(1, 0, 0, 32);
/// MAC address
pub const MAC1: EfuseField = EfuseField::new(1, 1, 32, 16);
/// Reserved; it was created by set_missed_fields_in_regs func
pub const RESERVE_1_48: EfuseField = EfuseField::new(1, 1, 48, 16);
/// Minor chip version
pub const WAFER_VERSION_MINOR: EfuseField = EfuseField::new(1, 2, 64, 4);
/// Major chip version (lower 2 bits)
pub const WAFER_VERSION_MAJOR_LO: EfuseField = EfuseField::new(1, 2, 68, 2);
/// Disables check of wafer version major
pub const DISABLE_WAFER_VERSION_MAJOR: EfuseField = EfuseField::new(1, 2, 70, 1);
/// Disables check of blk version major
pub const DISABLE_BLK_VERSION_MAJOR: EfuseField = EfuseField::new(1, 2, 71, 1);
/// BLK_VERSION_MINOR of BLOCK2
pub const BLK_VERSION_MINOR: EfuseField = EfuseField::new(1, 2, 72, 3);
/// BLK_VERSION_MAJOR of BLOCK2
pub const BLK_VERSION_MAJOR: EfuseField = EfuseField::new(1, 2, 75, 2);
/// PSRAM capacity
pub const PSRAM_CAP: EfuseField = EfuseField::new(1, 2, 77, 3);
/// Operating temperature of the ESP chip
pub const TEMP: EfuseField = EfuseField::new(1, 2, 80, 2);
/// PSRAM vendor
pub const PSRAM_VENDOR: EfuseField = EfuseField::new(1, 2, 82, 2);
/// Package version
pub const PKG_VERSION: EfuseField = EfuseField::new(1, 2, 84, 3);
/// Major chip version (MSB)
pub const WAFER_VERSION_MAJOR_HI: EfuseField = EfuseField::new(1, 2, 87, 1);
/// Output VO1 parameter
pub const LDO_VO1_DREF: EfuseField = EfuseField::new(1, 2, 88, 4);
/// Output VO2 parameter
pub const LDO_VO2_DREF: EfuseField = EfuseField::new(1, 2, 92, 4);
/// Output VO1 parameter
pub const LDO_VO1_MUL: EfuseField = EfuseField::new(1, 3, 96, 3);
/// Output VO2 parameter
pub const LDO_VO2_MUL: EfuseField = EfuseField::new(1, 3, 99, 3);
/// Output VO3 calibration parameter
pub const LDO_VO3_K: EfuseField = EfuseField::new(1, 3, 102, 8);
/// Output VO3 calibration parameter
pub const LDO_VO3_VOS: EfuseField = EfuseField::new(1, 3, 110, 6);
/// Output VO3 calibration parameter
pub const LDO_VO3_C: EfuseField = EfuseField::new(1, 3, 116, 6);
/// Output VO4 calibration parameter
pub const LDO_VO4_K: EfuseField = EfuseField::new(1, 3, 122, 8);
/// Output VO4 calibration parameter
pub const LDO_VO4_VOS: EfuseField = EfuseField::new(1, 4, 130, 6);
/// Output VO4 calibration parameter
pub const LDO_VO4_C: EfuseField = EfuseField::new(1, 4, 136, 6);
/// reserved
pub const RESERVED_1_142: EfuseField = EfuseField::new(1, 4, 142, 2);
/// Active HP DBIAS of fixed voltage
pub const ACTIVE_HP_DBIAS: EfuseField = EfuseField::new(1, 4, 144, 4);
/// Active LP DBIAS of fixed voltage
pub const ACTIVE_LP_DBIAS: EfuseField = EfuseField::new(1, 4, 148, 4);
/// reserved
pub const RESERVED_1_152: EfuseField = EfuseField::new(1, 4, 152, 4);
/// DSLP BDG of fixed voltage
pub const DSLP_DBG: EfuseField = EfuseField::new(1, 4, 156, 4);
/// DSLP LP DBIAS of fixed voltage
pub const DSLP_LP_DBIAS: EfuseField = EfuseField::new(1, 5, 160, 5);
/// DBIAS gap between LP and DCDC
pub const LP_DCDC_DBIAS_VOL_GAP: EfuseField = EfuseField::new(1, 5, 165, 5);
/// reserved
pub const RESERVED_1_170: EfuseField = EfuseField::new(1, 5, 170, 1);
/// PVT_DCM_VSET when the CPU is at 400M
pub const PVT_400M_BIAS: EfuseField = EfuseField::new(1, 5, 171, 5);
/// PVT_DCM_VSET corresponding to about 0.9V fixed voltage when the CPU is at 40M
pub const PVT_40M_BIAS: EfuseField = EfuseField::new(1, 5, 176, 5);
/// PVT_DCM_VSET corresponding to about 1.0V fixed voltage when the CPU is at 100M
pub const PVT_100M_BIAS: EfuseField = EfuseField::new(1, 5, 181, 5);
/// reserved
pub const RESERVED_1_186: EfuseField = EfuseField::new(1, 5, 186, 6);
/// Optional unique 128-bit ID
pub const OPTIONAL_UNIQUE_ID: EfuseField = EfuseField::new(2, 0, 0, 128);
/// Average initcode of ADC1 atten0
pub const ADC1_AVE_INITCODE_ATTEN0: EfuseField = EfuseField::new(2, 4, 128, 10);
/// Average initcode of ADC1 atten1
pub const ADC1_AVE_INITCODE_ATTEN1: EfuseField = EfuseField::new(2, 4, 138, 10);
/// Average initcode of ADC1 atten2
pub const ADC1_AVE_INITCODE_ATTEN2: EfuseField = EfuseField::new(2, 4, 148, 10);
/// Average initcode of ADC1 atten3
pub const ADC1_AVE_INITCODE_ATTEN3: EfuseField = EfuseField::new(2, 4, 158, 10);
/// Average initcode of ADC2 atten0
pub const ADC2_AVE_INITCODE_ATTEN0: EfuseField = EfuseField::new(2, 5, 168, 10);
/// Average initcode of ADC2 atten1
pub const ADC2_AVE_INITCODE_ATTEN1: EfuseField = EfuseField::new(2, 5, 178, 10);
/// Average initcode of ADC2 atten2
pub const ADC2_AVE_INITCODE_ATTEN2: EfuseField = EfuseField::new(2, 5, 188, 10);
/// Average initcode of ADC2 atten3
pub const ADC2_AVE_INITCODE_ATTEN3: EfuseField = EfuseField::new(2, 6, 198, 10);
/// HI_DOUT of ADC1 atten0
pub const ADC1_HI_DOUT_ATTEN0: EfuseField = EfuseField::new(2, 6, 208, 10);
/// HI_DOUT of ADC1 atten1
pub const ADC1_HI_DOUT_ATTEN1: EfuseField = EfuseField::new(2, 6, 218, 10);
/// HI_DOUT of ADC1 atten2
pub const ADC1_HI_DOUT_ATTEN2: EfuseField = EfuseField::new(2, 7, 228, 10);
/// HI_DOUT of ADC1 atten3
pub const ADC1_HI_DOUT_ATTEN3: EfuseField = EfuseField::new(2, 7, 238, 10);
/// reserved
pub const RESERVED_2_248: EfuseField = EfuseField::new(2, 7, 248, 8);
/// User data
pub const BLOCK_USR_DATA: EfuseField = EfuseField::new(3, 0, 0, 192);
/// reserved
pub const RESERVED_3_192: EfuseField = EfuseField::new(3, 6, 192, 8);
/// Custom MAC
pub const CUSTOM_MAC: EfuseField = EfuseField::new(3, 6, 200, 48);
/// reserved
pub const RESERVED_3_248: EfuseField = EfuseField::new(3, 7, 248, 8);
/// Key0 or user data
pub const BLOCK_KEY0: EfuseField = EfuseField::new(4, 0, 0, 256);
/// Key1 or user data
pub const BLOCK_KEY1: EfuseField = EfuseField::new(5, 0, 0, 256);
/// Key2 or user data
pub const BLOCK_KEY2: EfuseField = EfuseField::new(6, 0, 0, 256);
/// Key3 or user data
pub const BLOCK_KEY3: EfuseField = EfuseField::new(7, 0, 0, 256);
/// Key4 or user data
pub const BLOCK_KEY4: EfuseField = EfuseField::new(8, 0, 0, 256);
/// Key5 or user data
pub const BLOCK_KEY5: EfuseField = EfuseField::new(9, 0, 0, 256);
/// HI_DOUT of ADC2 atten0
pub const ADC2_HI_DOUT_ATTEN0: EfuseField = EfuseField::new(10, 0, 0, 10);
/// HI_DOUT of ADC2 atten1
pub const ADC2_HI_DOUT_ATTEN1: EfuseField = EfuseField::new(10, 0, 10, 10);
/// HI_DOUT of ADC2 atten2
pub const ADC2_HI_DOUT_ATTEN2: EfuseField = EfuseField::new(10, 0, 20, 10);
/// HI_DOUT of ADC2 atten3
pub const ADC2_HI_DOUT_ATTEN3: EfuseField = EfuseField::new(10, 0, 30, 10);
/// Gap between ADC1_ch0 and average initcode
pub const ADC1_CH0_ATTEN0_INITCODE_DIFF: EfuseField = EfuseField::new(10, 1, 40, 4);
/// Gap between ADC1_ch1 and average initcode
pub const ADC1_CH1_ATTEN0_INITCODE_DIFF: EfuseField = EfuseField::new(10, 1, 44, 4);
/// Gap between ADC1_ch2 and average initcode
pub const ADC1_CH2_ATTEN0_INITCODE_DIFF: EfuseField = EfuseField::new(10, 1, 48, 4);
/// Gap between ADC1_ch3 and average initcode
pub const ADC1_CH3_ATTEN0_INITCODE_DIFF: EfuseField = EfuseField::new(10, 1, 52, 4);
/// Gap between ADC1_ch4 and average initcode
pub const ADC1_CH4_ATTEN0_INITCODE_DIFF: EfuseField = EfuseField::new(10, 1, 56, 4);
/// Gap between ADC1_ch5 and average initcode
pub const ADC1_CH5_ATTEN0_INITCODE_DIFF: EfuseField = EfuseField::new(10, 1, 60, 4);
/// Gap between ADC1_ch6 and average initcode
pub const ADC1_CH6_ATTEN0_INITCODE_DIFF: EfuseField = EfuseField::new(10, 2, 64, 4);
/// Gap between ADC1_ch7 and average initcode
pub const ADC1_CH7_ATTEN0_INITCODE_DIFF: EfuseField = EfuseField::new(10, 2, 68, 4);
/// Gap between ADC2_ch0 and average initcode
pub const ADC2_CH0_ATTEN0_INITCODE_DIFF: EfuseField = EfuseField::new(10, 2, 72, 4);
/// Gap between ADC2_ch1 and average initcode
pub const ADC2_CH1_ATTEN0_INITCODE_DIFF: EfuseField = EfuseField::new(10, 2, 76, 4);
/// Gap between ADC2_ch2 and average initcode
pub const ADC2_CH2_ATTEN0_INITCODE_DIFF: EfuseField = EfuseField::new(10, 2, 80, 4);
/// Gap between ADC2_ch3 and average initcode
pub const ADC2_CH3_ATTEN0_INITCODE_DIFF: EfuseField = EfuseField::new(10, 2, 84, 4);
/// Gap between ADC2_ch4 and average initcode
pub const ADC2_CH4_ATTEN0_INITCODE_DIFF: EfuseField = EfuseField::new(10, 2, 88, 4);
/// Gap between ADC2_ch5 and average initcode
pub const ADC2_CH5_ATTEN0_INITCODE_DIFF: EfuseField = EfuseField::new(10, 2, 92, 4);
/// Temperature calibration data
pub const TEMPERATURE_SENSOR: EfuseField = EfuseField::new(10, 3, 96, 10);
/// reserved
pub const RESERVED_10_106: EfuseField = EfuseField::new(10, 3, 106, 22);
/// Represents the fourth 32-bit of second part of system data
pub const SYS_DATA_PART2_4: EfuseField = EfuseField::new(10, 4, 128, 32);
/// Represents the fifth 32-bit of second part of system data
pub const SYS_DATA_PART2_5: EfuseField = EfuseField::new(10, 5, 160, 32);
/// Power glitch monitor threthold
pub const PVT_LIMIT: EfuseField = EfuseField::new(10, 6, 192, 16);
/// Use to configure voltage monitor limit for charge pump
pub const PVT_PUMP_LIMIT: EfuseField = EfuseField::new(10, 6, 208, 8);
/// Power glitch monitor PVT cell select
pub const PVT_CELL_SELECT: EfuseField = EfuseField::new(10, 6, 216, 7);
/// Reserved; it was created by set_missed_fields_in_regs func
pub const RESERVE_10_223: EfuseField = EfuseField::new(10, 6, 223, 1);
/// Use to configure charge pump voltage gain
pub const PUMP_DRV: EfuseField = EfuseField::new(10, 7, 224, 4);
/// Enable usb device exchange pins of D+ and D-
pub const USB_DEVICE_EXCHG_PINS: EfuseField = EfuseField::new(10, 7, 228, 1);
/// Enable usb otg11 exchange pins of D+ and D-
pub const USB_OTG11_EXCHG_PINS: EfuseField = EfuseField::new(10, 7, 229, 1);
/// usb intphy of usb device single-end input high threshold; 1.76V to 2V. step by 80mV
pub const USB_DEVICE_DREFH: EfuseField = EfuseField::new(10, 7, 230, 2);
/// usb intphy of usb otg11 single-end input high threshold; 1.76V to 2V. step by 80mV
pub const USB_OTG11_DREFH: EfuseField = EfuseField::new(10, 7, 232, 2);
/// usb intphy of usb device single-end input low threshold; 0.8V to 1.04V. step by 80mV
pub const USB_DEVICE_DREFL: EfuseField = EfuseField::new(10, 7, 234, 2);
/// usb intphy of usb otg11 single-end input low threshold; 0.8V to 1.04V. step by 80mV
pub const USB_OTG11_DREFL: EfuseField = EfuseField::new(10, 7, 236, 2);
/// Reserved; it was created by set_missed_fields_in_regs func
pub const RESERVE_10_238: EfuseField = EfuseField::new(10, 7, 238, 18);
