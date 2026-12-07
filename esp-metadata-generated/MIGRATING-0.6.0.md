# Migration Guide from 0.6.0 to 0.7.0

## Memory map

### `memory_range!("DRAM2_UNINIT")` removed

Use `esp_bootloader_esp_idf::RECLAIMED_MEMORY_SIZE` to get the size of the reclaimed memory.
