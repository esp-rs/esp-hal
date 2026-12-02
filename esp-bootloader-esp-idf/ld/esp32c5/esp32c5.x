/* esp32c5 fixups */
/* The ESP32-C2 and ESP32-C3 have interrupt IDs 1-31, while the ESP32-C5 has
   IDs 0-31, so we must define the handler for the one additional interrupt
   ID: */
PROVIDE(interrupt0 = DefaultHandler);

/* `psram.x` must come before `rwdata.x`. See `psram.x`. */
INCLUDE "psram.x"

SECTIONS {
  /* Shared sections - ordering matters */
  INCLUDE "rwtext.x"
  INCLUDE "rwdata.x"
  /* End of Shared sections */
}

SECTIONS {
  /**
   * Bootloader really wants to have separate segments for ROTEXT and RODATA
   * Thus, we need to force a gap here.
   */
  .text_gap (NOLOAD): {
    . = . + 4;
    . = ALIGN(4) + 0x20;
  } > ROM
}
/* The gap goes after the data, so that the start-up in `.init` is in the segment of `.text`. */
INSERT AFTER .rodata.wifi;
/* end of esp32c5 fixups */

/* Shared sections #2 - ordering matters */
INCLUDE "rodata.x"
INCLUDE "text.x"
ASSERT(!ESP_HAL_CODE_IN_PSRAM || ADDR(.text) == ADDR(.init.rust) + SIZEOF(.init.rust), "With code-in-psram, .text must start where .init.rust ends");
INCLUDE "rtc_fast.x"
/* See `psram_code_end.x`. The sections below are in RAM, or are INFO sections at 0. */
INCLUDE "psram_code_end.x"
INCLUDE "stack.x"
INCLUDE "dram2.x"
INCLUDE "metadata.x"
INCLUDE "eh_frame.x"
/* End of Shared sections #2 */

_dram_data_start = ABSOLUTE(ADDR(.rwtext) + SIZEOF(.rwtext));
