/* Output sections of the start-up. The bootloader support crate includes this file inside
   `SECTIONS`, in front of `.text`. These sections then get their input sections first. */

#IF ESP_HAL_CONFIG_CODE_IN_PSRAM
/* The start-up up to the copy into PSRAM. It runs from flash. See `esp_hal_checks.x`. */
.init : ALIGN(4)
{
  KEEP(*(.init));
  . = ALIGN(4);
} > BOOT_FLASH

/* `_start_rust` and `hal_main`. `hal_main` calls `.text` after the copy, so the `.init` link check
   does not cover this section. */
.init.rust : ALIGN(4)
{
  KEEP(*(.init.rust));
  /* `.text` must follow without a gap. The image tool starts a new segment at a gap, and the
     bootloader maps two segments. */
  . = ALIGN(ALIGNOF(.text));
} > BOOT_FLASH
#ENDIF
