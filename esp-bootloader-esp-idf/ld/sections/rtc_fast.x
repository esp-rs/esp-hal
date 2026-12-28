/* The second-stage bootloader skips RTC segments on a deep-sleep wake. Load the initializers
   into ordinary RAM instead. The HAL copies them before the runtime clears .bss. */
#IF xtensa
_rtc_data_size = SIZEOF(.rtc_fast.data) + SIZEOF(.rtc_slow.data);
#ELSE
_rtc_data_size = SIZEOF(.rtc_fast.data);
#ENDIF
/* If .bss is too small, borrow the low end of the stack above the canary. The cache setup
   and copy need a stack even when the application disables the minimum stack check. */
_rtc_data_load = _rtc_data_size <= SIZEOF(.bss) ? ADDR(.bss) : ALIGN(__stack_chk_guard + 4, 4);
ASSERT(_rtc_data_size <= SIZEOF(.bss) || _rtc_data_load + _rtc_data_size + 8K <= _stack_start,
       "Not enough room for the RTC initializers below the startup stack")

SECTIONS {
  .rtc_fast.text : {
   . = ALIGN(4);
   /* Keep each object's literal pool adjacent to its code (see comment in `text.x`). */
   *(.rtc_fast.literal .rtc_fast.text .rtc_fast.literal.* .rtc_fast.text.*)
   . = ALIGN(4);
  } > RTC_FAST_RWTEXT

  .rtc_fast.data : AT(_rtc_data_load)
  {
    . = ALIGN(4);
    _rtc_fast_data_start = ABSOLUTE(.);
    *(.rtc_fast.data .rtc_fast.data.*)
    _rtc_fast_data_end = ABSOLUTE(.);
    . = ALIGN(4);
  } > RTC_FAST_RWDATA

 .rtc_fast.bss (NOLOAD) : AT(ADDR(.rtc_fast.bss))
  {
    . = ALIGN(4);
    _rtc_fast_bss_start = ABSOLUTE(.);
    *(.rtc_fast.bss .rtc_fast.bss.*)
    _rtc_fast_bss_end = ABSOLUTE(.);
    . = ALIGN(4);
  } > RTC_FAST_RWDATA

 .rtc_fast.persistent (NOLOAD) : AT(ADDR(.rtc_fast.persistent))
  {
    . = ALIGN(4);
    _rtc_fast_persistent_start = ABSOLUTE(.);
    *(.rtc_fast.persistent .rtc_fast.persistent.*)
    _rtc_fast_persistent_end = ABSOLUTE(.);
    . = ALIGN(4);
  } > RTC_FAST_RWDATA
}
