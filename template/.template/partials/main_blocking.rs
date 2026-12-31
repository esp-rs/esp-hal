#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use esp_hal::{
    clock::CpuClock,
    main,
    time::{Duration, Instant},
};
//%if option("defmt")
//+use defmt::info;
//%if !group_selected("panic-handler")
//+use defmt::error;
//%endif !group_selected("panic-handler")
//%else if option("log")
use log::info;
//%if !group_selected("panic-handler")
use log::error;
//%endif !group_selected("panic-handler")
//%else if option("probe-rs")
//+use rtt_target::rprintln;
//%endif !defmt

//%if !group_selected("panic-handler")
//%if option("defmt") || option("log")
//+#[panic_handler]
//+fn panic(panic_info: &core::panic::PanicInfo) -> ! {
//+    error!("{}", panic_info);
//+    loop {}
//+}
//%else if option("probe-rs")
//+#[panic_handler]
//+fn panic(panic_info: &core::panic::PanicInfo) -> ! {
//+    rprintln!("{}", panic_info);
//+    loop {}
//+}
//%else
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {}
}
//%endif
//%else if option("esp-backtrace")
//+use esp_backtrace as _;
//%else if option("panic-rtt-target")
//+use panic_rtt_target as _;
//%endif

//%if option("alloc")
extern crate alloc;
//%endif

// This creates a default app-descriptor required by the esp-idf bootloader.
// For more information see: <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/app_image_format.html#application-description>
esp_bootloader_esp_idf::esp_app_desc!();

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[main]
fn main() -> ! {
    // generator version: {{ generate_version }}
    // generator parameters: {{ generate_parameters }}

    //%if option("probe-rs")
    //%if chip.name == "esp32p4"
    // The debugger reads RTT from physical memory, past the CPU cache, so the control block and
    // the buffers must be in uncached memory.
    //+    let channels = rtt_target::rtt_init! {
    //+        up: {
    //+            0: {
    //+                size: 1024,
    //%if option("defmt")
    //+                name: "defmt",
    //%else
    //+                name: "Terminal",
    //%endif
    //+                section: ".uncached.data",
    //+            }
    //+        }
    //+        section_cb: ".uncached.data"
    //+    };
    //%if option("defmt")
    //+    rtt_target::set_defmt_channel(channels.up.0);
    //%else
    //+    rtt_target::set_print_channel(channels.up.0);
    //%endif
    //%else if option("defmt")
    rtt_target::rtt_init_defmt!();
    //%else
    rtt_target::rtt_init_print!();
    //%endif
    //%endif

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    //%if has_reserved_pins || (!option("probe-rs") && (group_selected("log-frontend") || option("esp-backtrace")))
    let peripherals = esp_hal::init(config);
    //%else
    //+    let _peripherals = esp_hal::init(config);
    //%endif

    //%if !option("probe-rs") && (group_selected("log-frontend") || option("esp-backtrace"))
    //%if chip.soc_has_usb_device
    // Logs on USB-Serial-JTAG. `esp_log::init_uart!` logs on UART0 instead.
    esp_log::init_usb!(peripherals);
    //%else
    //+    // Logs on UART0's default TX pin.
    //+    esp_log::init_uart!(peripherals);
    //%endif
    //%endif

    {{ reserved_gpio_code }}

    //%if option("alloc")
    esp_alloc::heap_allocator!(#[esp_bootloader_esp_idf::reclaimed] size: esp_bootloader_esp_idf::RECLAIMED_MEMORY_SIZE);
    //%endif alloc

    loop {
        //%if option("defmt") || option("log")
        info!("Hello world!");
        //%else if option("probe-rs")
        rprintln!("Hello world!");
        //%endif
        let delay_start = Instant::now();
        while delay_start.elapsed() < Duration::from_millis(500) {}
    }

    // for inspiration have a look at the examples at https://github.com/esp-rs/esp-hal/tree/main/examples
    //%if template_origin == "clone"
    // (this project uses esp-hal commit {{ template_commit }}; the examples at that commit match it exactly)
    //%endif
}
