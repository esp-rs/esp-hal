/* Marks the end of `ROM`, for `.bss.psram` in `psram.x`. It must be included after every section
   in `ROM` and every section whose load address is in `ROM`. */
SECTIONS {
  .psram_code_end (NOLOAD) :
  {
    _psram_code_end = ABSOLUTE(.);
  } > ROM
}

_psram_image_start = ORIGIN(ROM);
_psram_image_end = ESP_HAL_CODE_IN_PSRAM ? _psram_code_end : _psram_image_start;
