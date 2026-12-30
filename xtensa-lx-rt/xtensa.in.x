
/* before memory.x to allow override */
ENTRY(Reset)

INCLUDE memory.x

/* after memory.x to allow override */
PROVIDE(__pre_init = no_init_hook);
/* A loader that initializes a section can override its range with an empty one. */
PROVIDE(__sdata = _data_start);
PROVIDE(__edata = _data_end);
PROVIDE(__sidata = _sidata);
PROVIDE(__sbss = _bss_start);
PROVIDE(__ebss = _bss_end);
PROVIDE(__post_init = no_init_hook);
PROVIDE(_setup_interrupts = _default_setup_interrupts);
PROVIDE(hal_main = _default_hal_main);

INCLUDE exception.x

SECTIONS {
  .text : ALIGN(4)
  {
    _stext = .;
    . = ALIGN (4);
    _text_start = ABSOLUTE(.);
    . = ALIGN (4);
    /* Keep each object's literal pool adjacent to its code. A single
       combined group preserves input-file order in both GNU ld and LLD,
       so every function's `.literal.<f>` stays within L32R reach of its
       `.text.<f>`. Splitting literals and text into separate `*(...)`
       groups instead bunches all literals at the start and can push late
       code past the 256 KB L32R window in large images (see
       `esp-bootloader-esp-idf/ld/sections/text.x`). */
    *(.literal .text .literal.* .text.*)
    _text_end = ABSOLUTE(.);
    _etext = .;
  } > ROTEXT

  .rodata : ALIGN(4)
  {
    _rodata_start = ABSOLUTE(.);
    . = ALIGN (4);
    *(.rodata .rodata.*)
    _rodata_end = ABSOLUTE(.);
  } > RODATA

  .data : ALIGN(4)
  {
    _data_start = ABSOLUTE(.);
    . = ALIGN (4);
    *(.data .data.*)
    _data_end = ABSOLUTE(.);
  } > RWDATA AT > RODATA

  /* LMA of .data */
  _sidata = LOADADDR(.data);

  .bss (NOLOAD) : ALIGN(4)
  {
    _bss_start = ABSOLUTE(.);
    . = ALIGN (4);
    *(.bss .bss.* COMMON)
    _bss_end = ABSOLUTE(.);
  } > RWDATA

  .noinit (NOLOAD) : ALIGN(4)
  {
    . = ALIGN(4);
    *(.noinit .noinit.*)
  } > RWDATA

  .rwtext : ALIGN(4)
  {
    . = ALIGN (4);
    /* Keep each object's literal pool adjacent to its code (see `.text`). */
    *(.rwtext.literal .rwtext .rwtext.literal.* .rwtext.*)
  } > RWTEXT

 /* must be last segment using RWTEXT */
  .text_heap_start (NOLOAD) : ALIGN(4)
  {
    . = ALIGN (4);
    _text_heap_start = ABSOLUTE(.);
  } > RWTEXT

 /* must be last segment using RWDATA */
  .heap_start (NOLOAD) : ALIGN(4)
  {
    . = ALIGN (4);
    _heap_start = ABSOLUTE(.);
  } > RWDATA
}
