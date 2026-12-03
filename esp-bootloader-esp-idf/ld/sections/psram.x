/* The MMU page size. */
_psram_page_size = 0x10000;

/* Statics from `#[ram(unstable(psram, zeroed))]`, zeroed by the start-up after it copies the
   code. Include this file before `rwdata.x`: the first matching output section takes an input
   section, and `.bss` there takes `.bss.*`. The address is a forward reference to the end of
   `ROM`. The linker resolves it because `PSRAM_BSS` has its own location counter. */
SECTIONS {
  .bss.psram ALIGN(_psram_code_end, _psram_page_size) (NOLOAD) :
  {
    _psram_bss_start = ABSOLUTE(.);
    *(.bss.psram .bss.psram.*)
    . = ALIGN(4);
    _psram_bss_end = ABSOLUTE(.);
  } > PSRAM_BSS
}

/* The start-up copies the statics from `#[ram(unstable(psram))]` with the code. The bootloader
   takes exactly two mapped segments, so the image tool must merge `.psram.data` into the segment
   of `.text`. The image tool merges only sections without a gap between them, so
   `.psram.data_merge` pads `.text` to the alignment of `.psram.data`. */
SECTIONS {
  .psram.data_merge : ALIGN(4)
  {
    . = ALIGN(ALIGNOF(.psram.data));
  } > ROM

  .psram.data : ALIGN(4)
  {
    _psram_data_start = ABSOLUTE(.);
    *(.psram.data .psram.data.*)
    . = ALIGN(4);
  } > ROM
}
INSERT AFTER .text;

/* Only code in PSRAM gives PSRAM a fixed address at link time. `ram(unstable(psram))` fails to
   compile without it, so this check is for a hand-written `link_section`. */
ASSERT(ESP_HAL_CODE_IN_PSRAM || SIZEOF(.psram.data) + SIZEOF(.bss.psram) == 0, "Statics in PSRAM need code in PSRAM.");
