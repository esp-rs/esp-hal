INCLUDE "esp_hal_config.x"
INCLUDE "memory.x"

REGION_ALIAS("ROTEXT", ROM);
REGION_ALIAS("RODATA", ROM);
/* Flash and PSRAM share the window, so the start-up links in `ROM` before the code. It runs from
   flash until it remaps its own pages. */
REGION_ALIAS("BOOT_FLASH", ROM);

REGION_ALIAS("RWTEXT", RAM);
REGION_ALIAS("RWDATA", RAM);

REGION_ALIAS("RTC_FAST_RWTEXT", RTC_FAST);
REGION_ALIAS("RTC_FAST_RWDATA", RTC_FAST);

INCLUDE "esp32c5.x"
INCLUDE "hal-defaults.x"
INCLUDE "esp_idf_boot.x"
