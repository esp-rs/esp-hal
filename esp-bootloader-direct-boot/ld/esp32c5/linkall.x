INCLUDE "esp_hal_config.x"
INCLUDE "direct_boot_memory.x"

/* The symbols let the link reach the assertion, which names the cause. */
PROVIDE(_psram_data_start = 0);
PROVIDE(_psram_bss_start = 0);
PROVIDE(_psram_bss_end = 0);
ASSERT(ESP_HAL_CODE_IN_PSRAM == 0, "esp-bootloader-direct-boot does not support the code-in-psram option of esp-hal")

REGION_ALIAS("ROTEXT", ROM);
REGION_ALIAS("RODATA", ROM);

REGION_ALIAS("RWTEXT", RAM);
REGION_ALIAS("RWDATA", RAM);

/* The ESP32-C2 and ESP32-C3 have interrupt IDs 1-31, this chip also has ID 0. */
PROVIDE(interrupt0 = DefaultHandler);

INCLUDE "direct_boot_header.x"
_direct_boot_rwtext_lma = _direct_boot_ram_lma;
INCLUDE "direct_boot_ram.x"
INCLUDE "direct_boot_rtc_fast.x"
INCLUDE "direct_boot_flash.x"
INCLUDE "direct_boot_common.x"
INCLUDE "hal-defaults.x"
