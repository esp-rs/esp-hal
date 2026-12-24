#![allow(dead_code)]

/// C11 `__atomic_*` helpers where the target has no hardware CAS (RISC-V IMC, ESP32-S2).
#[cfg(any(all(target_arch = "riscv32", not(target_feature = "a")), esp32s2))]
pub mod atomic;

pub mod common;
pub mod malloc;
#[cfg(feature = "wifi")]
pub mod misc;
pub mod mutex;
pub mod queue;
pub mod semaphore;

#[cfg(any(
    feature = "wifi",
    all(feature = "ble", any(bt_controller = "npl", bt_controller = "btdm2"))
))]
pub mod timer_compat;

pub(crate) const OSI_FUNCS_TIME_BLOCKING: u32 = u32::MAX;

#[unsafe(no_mangle)]
unsafe extern "C" fn __esp_radio_putchar(_c: u8) {
    #[cfg(feature = "print-logs-from-driver")]
    {
        static mut BUFFER: [u8; 256] = [0u8; 256];
        static mut IDX: usize = 0;

        unsafe {
            let buffer = core::ptr::addr_of_mut!(BUFFER);
            if _c == 0 || _c == b'\n' || IDX == (*buffer).len() - 1 {
                if _c != 0 {
                    BUFFER[IDX] = _c;
                } else {
                    IDX = IDX.saturating_sub(1);
                }

                info!("{}", core::str::from_utf8_unchecked(&BUFFER[..IDX]));
                IDX = 0;
            } else {
                BUFFER[IDX] = _c;
                IDX += 1;
            }
        }
    }
}
