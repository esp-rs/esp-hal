//! The bootloader support crate selects the ranges to restore. All flash offsets are physical.

type Read = unsafe extern "C" fn(*mut (), u32) -> u32;
type Load = unsafe extern "C" fn(*mut (), u32, u32, u32);

unsafe extern "C" {
    /// The hook may call `read(ctx, offset)` and `load(ctx, offset, destination, len)`
    /// synchronously, one at a time. It must not retain `ctx`. All ranges must be word
    /// aligned and the destination must be writable, disjoint from the stack and live data.
    /// `app` is `u32::MAX` if the bootloader left no mapping for the application header.
    pub(crate) fn __esp_bootloader_memory_setup(ctx: *mut (), read: Read, load: Load, app: u32);
}

#[unsafe(no_mangle)]
#[cfg_attr(code_in_psram, unsafe(link_section = ".init"))]
extern "C" fn __esp_bootloader_default_memory_setup(_: *mut (), _: Read, _: Load, _: u32) {}
