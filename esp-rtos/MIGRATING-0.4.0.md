# Migration Guide from 0.4.0 to 0.5.0

## start

### `start*` no longer takes a software interrupt

`esp_hal::init` installs IPC. Pass only the timer (and, on the second core, `CPU_CTRL` and the stack).

```rust
// Before
esp_rtos::start(timer, peripherals.FROM_CPU_INTR0);
esp_rtos::start_second_core(cpu, peripherals.FROM_CPU_INTR1, stack, func);
esp_rtos::start_with_idle_hook(timer, peripherals.FROM_CPU_INTR0, hook);

// After
esp_rtos::start(timer);
esp_rtos::start_second_core(cpu, stack, func);
esp_rtos::start_with_idle_hook(timer, hook);
```
