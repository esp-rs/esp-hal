MEMORY
{
    /*
        https://github.com/espressif/esptool/blob/10828527038d143e049790d330ac4de76ce987d6/esptool/targets/esp32c2.py#L53-L62
        MEMORY_MAP = [[0x00000000, 0x00010000, "PADDING"],
                      [0x3C000000, 0x3C400000, "DROM"],
                      [0x3FCA0000, 0x3FCE0000, "DRAM"],
                      [0x3FC88000, 0x3FD00000, "BYTE_ACCESSIBLE"],
                      [0x3FF00000, 0x3FF50000, "DROM_MASK"],
                      [0x40000000, 0x40090000, "IROM_MASK"],
                      [0x42000000, 0x42400000, "IROM"],
                      [0x4037C000, 0x403C0000, "IRAM"]]
    */

    ICACHE : ORIGIN = 0x4037C000, LENGTH = 16K
    /* Instruction RAM. Same memory as DRAM, on the instruction bus. */
    IRAM : ORIGIN = 0x4037C000 + LENGTH(ICACHE), LENGTH = ${RECLAIMED_MEMORY_START} - ${DRAM_START}
    /* Data RAM */
    DRAM : ORIGIN = ${DRAM_START}, LENGTH = ${RECLAIMED_MEMORY_START} - ${DRAM_START}

    /* memory available after the 2nd stage bootloader is finished */
    dram2_seg ( RW )       : ORIGIN = ${RECLAIMED_MEMORY_START}, len = ${RECLAIMED_MEMORY_END} - ${RECLAIMED_MEMORY_START}

    /* External flash

     The 0x20 offset is a convenience for the app binary image generation.
     Flash cache has 64KB pages. The .bin file which is flashed to the chip
     has a 0x18 byte file header, and each segment has a 0x08 byte segment
     header. Setting this offset makes it simple to meet the flash cache MMU's
     constraint that (paddr % 64KB == vaddr % 64KB).)
     See <https://github.com/espressif/esp-idf/blob/f82a0593e076/components/esp_system/ld/esp32c2/memory.ld.in#L44-L63>.
    */

    /* Instruction ROM */
    IROM : ORIGIN =   0x42000000 + 0x20, LENGTH = 0x400000 - 0x20
    /* Data ROM */
    DROM : ORIGIN = 0x3C000000 + 0x20, LENGTH = 0x400000 - 0x20
}
