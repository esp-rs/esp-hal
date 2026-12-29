INCLUDE "memory_setup.x"
ENTRY(_esp_bootloader_entry)
EXTERN(Reset)
_esp_bootloader_entry = Reset;
