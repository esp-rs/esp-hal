/* Pull the hook from the archive even when hal-defaults.x provides a fallback. */
EXTERN(__esp_bootloader_memory_setup)

/* Chips without these sections have empty copy ranges. */
PROVIDE(_rtc_fast_text_start = 0);
PROVIDE(_rtc_fast_text_end = 0);
PROVIDE(_rtc_fast_data_start = 0);
PROVIDE(_rtc_fast_data_end = 0);
PROVIDE(_rtc_slow_text_start = 0);
PROVIDE(_rtc_slow_text_end = 0);
PROVIDE(_rtc_slow_data_start = 0);
PROVIDE(_rtc_slow_data_end = 0);
PROVIDE(_psram_image_start = 0);
PROVIDE(_psram_image_end = 0);
