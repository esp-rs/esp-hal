PROVIDE(__pre_init = no_init_hook);
/* Both bootloader support crates have .data in RAM before Reset. */
PROVIDE(__sdata = 0);
PROVIDE(__edata = 0);
PROVIDE(__sidata = 0);
__sbss = _bss_start;
__ebss = _bss_end;

/* A bootloader that loads RTC data in place needs no further copy. */
PROVIDE(_rtc_fast_data_start = _bss_start);
PROVIDE(_rtc_fast_data_end = _bss_start);
PROVIDE(_rtc_slow_data_start = _bss_start);
PROVIDE(_rtc_slow_data_end = _bss_start);
_rtc_fast_data_load = DEFINED(_rtc_data_load) ? LOADADDR(.rtc_fast.data) : _rtc_fast_data_start;
_rtc_slow_data_load = DEFINED(_rtc_data_load) ? LOADADDR(.rtc_slow.data) : _rtc_slow_data_start;

PROVIDE(__post_init = no_init_hook);
PROVIDE(_setup_interrupts = _default_setup_interrupts);
PROVIDE(hal_main = main);

/* Called by `hal_main`, right before `main`. A bootloader support crate may define it. */
PROVIDE(__esp_bootloader_init = __esp_bootloader_default_init);

/* Called before a deep sleep. esp-phy may define it to power down the RF. */
PROVIDE(__esp_phy_deep_sleep_prepare = __esp_phy_default_deep_sleep_prepare);

PROVIDE(DefaultHandler = EspDefaultHandler);

PROVIDE(level1_interrupt = DefaultHandler);
PROVIDE(level2_interrupt = DefaultHandler);
PROVIDE(level3_interrupt = DefaultHandler);
PROVIDE(level4_interrupt = DefaultHandler);
PROVIDE(level5_interrupt = DefaultHandler);
PROVIDE(level6_interrupt = DefaultHandler);
PROVIDE(level7_interrupt = DefaultHandler);

/* external interrupts (from PAC) */
INCLUDE "device.x"

INCLUDE "esp_hal_checks.x"
