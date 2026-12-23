/* Output sections in RWTEXT only. The bootloader support crate includes this file inside `SECTIONS`,
   in front of the output section that holds `*(.rwtext.*)`, so these sections get their input
   sections first. */

/* Code that runs while flash cannot be read. `esp_hal_checks.x` forbids references from this
   section to flash and to `.rwtext`. */
.rwtext.checked : ALIGN(4)
{
  *(.rwtext.checked.*)
  /* unconditionally add patched SPI-flash ROM functions (from esp-rom-sys) - the linker is still happy if there are none */
  *:esp_rom_spiflash.*(.literal .text .literal.* .text.*)
  . = ALIGN(4);
} > RWTEXT

#IF ESP_HAL_CONFIG_CODE_IN_PSRAM
/* `_pre_init_trap`, in RAM, because flash is unmapped before the interrupts are set up. A CLIC
   `mtvec` needs a base aligned to 64 bytes. */
.abort : ALIGN(64)
{
  KEEP(*(.text.abort));
  . = ALIGN(4);
} > RWTEXT
#ENDIF
