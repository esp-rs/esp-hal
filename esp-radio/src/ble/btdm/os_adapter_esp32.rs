use core::ptr::addr_of_mut;

use procmacros::BuilderLite;

use crate::{
    ble::InvalidConfigError,
    common_adapter::*,
    hal::{interrupt::Priority, peripherals::BT},
    interrupt_dispatch::Handler,
    sys::{c_types::*, include::*},
};

static ISR_INTERRUPT_5: Handler = Handler::new();
static ISR_INTERRUPT_7: Handler = Handler::new();
static ISR_INTERRUPT_8: Handler = Handler::new();

#[repr(C)]
pub(super) struct osi_funcs_s {
    version: u32,
    set_isr: Option<unsafe extern "C" fn(i32, unsafe extern "C" fn(), *const ()) -> i32>,
    ints_on: Option<unsafe extern "C" fn(u32)>,
    interrupt_disable: Option<unsafe extern "C" fn()>,
    interrupt_restore: Option<unsafe extern "C" fn()>,
    task_yield: Option<unsafe extern "C" fn()>,
    task_yield_from_isr: Option<unsafe extern "C" fn()>,
    semphr_create: Option<unsafe extern "C" fn(u32, u32) -> *mut c_void>,
    semphr_delete: Option<unsafe extern "C" fn(*mut c_void)>,
    semphr_take_from_isr: Option<unsafe extern "C" fn(*mut c_void, *mut bool) -> i32>,
    semphr_give_from_isr: Option<unsafe extern "C" fn(*mut c_void, *mut bool) -> i32>,
    semphr_take: Option<unsafe extern "C" fn(*mut c_void, u32) -> i32>,
    semphr_give: Option<unsafe extern "C" fn(*mut c_void) -> i32>,
    mutex_create: Option<unsafe extern "C" fn() -> *const ()>,
    mutex_delete: Option<unsafe extern "C" fn(*const ())>,
    mutex_lock: Option<unsafe extern "C" fn(*const ()) -> i32>,
    mutex_unlock: Option<unsafe extern "C" fn(*const ()) -> i32>,
    queue_create: Option<unsafe extern "C" fn(u32, u32) -> *mut c_void>,
    queue_delete: Option<unsafe extern "C" fn(*mut c_void)>,
    queue_send: Option<unsafe extern "C" fn(*mut c_void, *mut c_void, u32) -> i32>,
    queue_send_from_isr: Option<unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void) -> i32>,
    queue_recv: Option<unsafe extern "C" fn(*mut c_void, *mut c_void, u32) -> i32>,
    queue_recv_from_isr: Option<unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void) -> i32>,
    task_create: Option<
        unsafe extern "C" fn(
            *mut c_void,
            *const c_char,
            u32,
            *mut c_void,
            u32,
            *mut c_void,
            u32,
        ) -> i32,
    >,
    task_delete: Option<unsafe extern "C" fn(*mut ())>,
    is_in_isr: Option<unsafe extern "C" fn() -> i32>,
    cause_sw_intr_to_core: Option<unsafe extern "C" fn(i32, i32) -> i32>,
    malloc: Option<unsafe extern "C" fn(u32) -> *mut c_void>,
    malloc_internal: Option<unsafe extern "C" fn(u32) -> *mut c_void>,
    free: Option<unsafe extern "C" fn(*mut c_void)>,
    read_efuse_mac: Option<unsafe extern "C" fn(*const ()) -> i32>,
    srand: Option<unsafe extern "C" fn(u32)>,
    rand: Option<unsafe extern "C" fn() -> i32>,
    btdm_lpcycles_2_hus: Option<unsafe extern "C" fn(u32, u32) -> u32>,
    btdm_hus_2_lpcycles: Option<unsafe extern "C" fn(u32) -> u32>,
    btdm_sleep_check_duration: Option<unsafe extern "C" fn(i32) -> i32>,
    btdm_sleep_enter_phase1: Option<unsafe extern "C" fn(i32)>,
    btdm_sleep_enter_phase2: Option<unsafe extern "C" fn()>,
    btdm_sleep_exit_phase1: Option<unsafe extern "C" fn()>,
    btdm_sleep_exit_phase2: Option<unsafe extern "C" fn()>,
    btdm_sleep_exit_phase3: Option<unsafe extern "C" fn()>,
    coex_bt_wakeup_request: Option<unsafe extern "C" fn() -> bool>,
    coex_bt_wakeup_request_end: Option<unsafe extern "C" fn()>,
    coex_bt_request: Option<unsafe extern "C" fn(u32, u32, u32) -> i32>,
    coex_bt_release: Option<unsafe extern "C" fn(u32) -> i32>,
    coex_register_bt_cb: Option<unsafe extern "C" fn(unsafe extern "C" fn()) -> i32>,
    coex_bb_reset_lock: Option<unsafe extern "C" fn() -> u32>,
    coex_bb_reset_unlock: Option<unsafe extern "C" fn(u32)>,
    coex_schm_register_btdm_callback: Option<unsafe extern "C" fn(unsafe extern "C" fn()) -> i32>,
    coex_schm_status_bit_clear: Option<unsafe extern "C" fn(u32, u32)>,
    coex_schm_status_bit_set: Option<unsafe extern "C" fn(u32, u32)>,
    coex_schm_interval_get: Option<unsafe extern "C" fn() -> u32>,
    coex_schm_curr_period_get: Option<unsafe extern "C" fn() -> u8>,
    coex_schm_curr_phase_get: Option<unsafe extern "C" fn() -> *mut c_void>,
    coex_wifi_channel_get: Option<unsafe extern "C" fn(*mut u8, *mut u8) -> i32>,
    coex_register_wifi_channel_change_callback:
        Option<unsafe extern "C" fn(unsafe extern "C" fn()) -> i32>,
    set_isr_l3: Option<unsafe extern "C" fn(i32, unsafe extern "C" fn(), *const ()) -> i32>,
    interrupt_l3_disable: Option<unsafe extern "C" fn()>,
    interrupt_l3_restore: Option<unsafe extern "C" fn()>,
    custom_queue_create: Option<unsafe extern "C" fn(u32, u32) -> *mut c_void>,
    coex_version_get: Option<unsafe extern "C" fn(*mut c_uint, *mut c_uint, *mut c_uint) -> c_int>,
    patch_apply: Option<unsafe extern "C" fn()>,
    magic: u32,
}

pub(super) static G_OSI_FUNCS: osi_funcs_s = osi_funcs_s {
    version: 0x00010005,
    set_isr: Some(set_isr),
    ints_on: Some(ints_on),
    interrupt_disable: Some(super::interrupt_disable),
    interrupt_restore: Some(super::interrupt_enable),
    task_yield: Some(super::task_yield),
    task_yield_from_isr: Some(super::task_yield_from_isr),
    semphr_create: Some(semphr_create),
    semphr_delete: Some(semphr_delete),
    semphr_take_from_isr: Some(semphr_take_from_isr),
    semphr_give_from_isr: Some(semphr_give_from_isr),
    semphr_take: Some(semphr_take),
    semphr_give: Some(semphr_give),
    mutex_create: Some(super::mutex_create),
    mutex_delete: Some(super::mutex_delete),
    mutex_lock: Some(super::mutex_lock),
    mutex_unlock: Some(super::mutex_unlock),
    queue_create: Some(queue_create),
    queue_delete: Some(queue_delete),
    queue_send: Some(queue_send),
    queue_send_from_isr: Some(queue_send_from_isr),
    queue_recv: Some(queue_recv),
    queue_recv_from_isr: Some(queue_recv_from_isr),
    task_create: Some(super::task_create),
    task_delete: Some(super::task_delete),
    is_in_isr: Some(is_in_isr),
    cause_sw_intr_to_core: Some(super::cause_sw_intr_to_core),
    malloc: Some(crate::ble::malloc),
    malloc_internal: Some(super::malloc_internal),
    free: Some(crate::ble::free),
    read_efuse_mac: Some(super::read_efuse_mac),
    srand: Some(super::srand),
    rand: Some(super::rand),
    btdm_lpcycles_2_hus: Some(super::btdm_lpcycles_2_hus),
    btdm_hus_2_lpcycles: Some(super::btdm_hus_2_lpcycles),
    btdm_sleep_check_duration: Some(super::btdm_sleep_check_duration),
    btdm_sleep_enter_phase1: Some(super::btdm_sleep_enter_phase1),
    btdm_sleep_enter_phase2: Some(super::btdm_sleep_enter_phase2),
    btdm_sleep_exit_phase1: Some(super::btdm_sleep_exit_phase1),
    btdm_sleep_exit_phase2: Some(super::btdm_sleep_exit_phase2),
    btdm_sleep_exit_phase3: Some(super::btdm_sleep_exit_phase3),
    coex_bt_wakeup_request: Some(super::coex_bt_wakeup_request),
    coex_bt_wakeup_request_end: Some(super::coex_bt_wakeup_request_end),
    coex_bt_request: Some(coex_bt_request),
    coex_bt_release: Some(coex_bt_release),
    coex_register_bt_cb: Some(coex_register_bt_cb),
    coex_bb_reset_lock: Some(coex_bb_reset_lock),
    coex_bb_reset_unlock: Some(coex_bb_reset_unlock),
    coex_schm_register_btdm_callback: Some(coex_schm_register_btdm_callback_wrapper),
    coex_schm_status_bit_clear: Some(coex_schm_status_bit_clear),
    coex_schm_status_bit_set: Some(coex_schm_status_bit_set),
    coex_schm_interval_get: Some(coex_schm_interval_get),
    coex_schm_curr_period_get: Some(coex_schm_curr_period_get),
    coex_schm_curr_phase_get: Some(coex_schm_curr_phase_get),
    coex_wifi_channel_get: Some(coex_wifi_channel_get),
    coex_register_wifi_channel_change_callback: Some(coex_register_wifi_channel_change_callback),
    set_isr_l3: Some(set_isr_l3),
    interrupt_l3_disable: Some(interrupt_l3_disable),
    interrupt_l3_restore: Some(interrupt_l3_restore),
    custom_queue_create: Some(custom_queue_create),
    coex_version_get: Some(coex_version_get_wrapper),
    patch_apply: Some(patch_apply),
    magic: 0xfadebead,
};

unsafe extern "C" fn set_isr_l3(n: i32, handler: unsafe extern "C" fn(), arg: *const ()) -> i32 {
    trace!("set_isr_l3 called {} {:?} {:?}", n, handler, arg);
    unsafe { set_isr(n, handler, arg) }
}

unsafe extern "C" fn interrupt_l3_disable() {
    unsafe { super::interrupt_disable() }
}

unsafe extern "C" fn interrupt_l3_restore() {
    unsafe { super::interrupt_enable() }
}

unsafe extern "C" fn custom_queue_create(_len: u32, _item_size: u32) -> *mut c_void {
    todo!();
}

extern "C" fn patch_apply() {
    trace!("patch apply");

    unsafe extern "C" {
        fn config_ble_funcs_reset();
        #[cfg(feature = "bredr")]
        fn config_bt_funcs_reset();
        fn config_btdm_funcs_reset();
    }

    // The BR/EDR patches apply only when the controller runs BR/EDR.
    // See https://github.com/espressif/esp-idf/blob/051e4c4eb20346e043cdd47bc388fde75ff8af63/components/bt/controller/esp32/bt.c#L1899.
    unsafe {
        config_btdm_funcs_reset();
        #[cfg(feature = "bredr")]
        if BREDR_ENABLED.load(core::sync::atomic::Ordering::Relaxed) {
            config_bt_funcs_reset();
        }
        config_ble_funcs_reset();
    }
}

extern "C" fn coex_version_get_wrapper(major: *mut u32, minor: *mut u32, patch: *mut u32) -> i32 {
    unsafe {
        let mut version = crate::sys::include::coex_version_t {
            major: 0,
            minor: 0,
            patch: 0,
        };
        if coex_version_get_value(&mut version) == 0 {
            debug!(
                "COEX Version {}.{}.{}",
                version.major, version.minor, version.patch
            );

            major.write_volatile(version.major as u32);
            minor.write_volatile(version.minor as u32);
            patch.write_volatile(version.patch as u32);
        } else {
            error!("Unable to get COEX version");
        }
    }

    0
}

#[repr(C)]
struct btdm_dram_available_region_t {
    mode: esp_bt_mode_t,
    start: u32, // ptr
    end: u32,   // ptr
}

const SOC_MEM_BT_DATA_START: u32 = 0x3ffae6e0;
const SOC_MEM_BT_DATA_END: u32 = 0x3ffaff10;
const SOC_MEM_BT_EM_BTDM0_START: u32 = 0x3ffb0000;
const SOC_MEM_BT_EM_BTDM0_END: u32 = 0x3ffb09a8;
const SOC_MEM_BT_EM_BLE_START: u32 = 0x3ffb09a8;
const SOC_MEM_BT_EM_BLE_END: u32 = 0x3ffb1ddc;
const SOC_MEM_BT_EM_BTDM1_START: u32 = 0x3ffb1ddc;
const SOC_MEM_BT_EM_BTDM1_END: u32 = 0x3ffb2730;
const SOC_MEM_BT_EM_BREDR_START: u32 = 0x3ffb2730;
const SOC_MEM_BT_BSS_START: u32 = 0x3ffb8000;
const SOC_MEM_BT_BSS_END: u32 = 0x3ffb9a20;
const SOC_MEM_BT_MISC_START: u32 = 0x3ffbdb28;
const SOC_MEM_BT_MISC_END: u32 = 0x3ffbdb5c;

const SOC_MEM_BT_EM_BREDR_REAL_END: u32 = 0x3ffb6388; //  (SOC_MEM_BT_EM_BREDR_NO_SYNC_END + CONFIG_BTDM_CTRL_BR_EDR_MAX_SYNC_CONN_EFF
// * SOC_MEM_BT_EM_PER_SYNC_SIZE);

static BTDM_DRAM_AVAILABLE_REGION: [btdm_dram_available_region_t; 7] = [
    // following is .data
    btdm_dram_available_region_t {
        mode: esp_bt_mode_t_ESP_BT_MODE_BTDM,
        start: SOC_MEM_BT_DATA_START,
        end: SOC_MEM_BT_DATA_END,
    },
    // following is memory which HW will use
    btdm_dram_available_region_t {
        mode: esp_bt_mode_t_ESP_BT_MODE_BTDM,
        start: SOC_MEM_BT_EM_BTDM0_START,
        end: SOC_MEM_BT_EM_BTDM0_END,
    },
    btdm_dram_available_region_t {
        mode: esp_bt_mode_t_ESP_BT_MODE_BLE,
        start: SOC_MEM_BT_EM_BLE_START,
        end: SOC_MEM_BT_EM_BLE_END,
    },
    btdm_dram_available_region_t {
        mode: esp_bt_mode_t_ESP_BT_MODE_BTDM,
        start: SOC_MEM_BT_EM_BTDM1_START,
        end: SOC_MEM_BT_EM_BTDM1_END,
    },
    btdm_dram_available_region_t {
        mode: esp_bt_mode_t_ESP_BT_MODE_CLASSIC_BT,
        start: SOC_MEM_BT_EM_BREDR_START,
        end: SOC_MEM_BT_EM_BREDR_REAL_END,
    },
    // following is .bss
    btdm_dram_available_region_t {
        mode: esp_bt_mode_t_ESP_BT_MODE_BTDM,
        start: SOC_MEM_BT_BSS_START,
        end: SOC_MEM_BT_BSS_END,
    },
    btdm_dram_available_region_t {
        mode: esp_bt_mode_t_ESP_BT_MODE_BTDM,
        start: SOC_MEM_BT_MISC_START,
        end: SOC_MEM_BT_MISC_END,
    },
];

/// Bluetooth controller configuration.
#[derive(BuilderLite, Clone, Copy, Eq, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// Enables controller modem sleep.
    ///
    /// The low-power clock source comes from the clock tree (`BLE_LP_CLK`).
    /// While the controller sleeps, the chip can also enter automatic light
    /// sleep, but only when `BLE_LP_CLK` runs from a 32 kHz crystal. Set this
    /// before the controller starts. The default is off.
    modem_sleep: bool,

    /// The priority of the RTOS task.
    task_priority: u8,

    /// The stack size of the RTOS task.
    task_stack_size: u16,

    /// The maximum number of simultaneous connections.
    ///
    /// Range: 1 - 9
    max_connections: u8,

    /// Maximum number of devices in scan duplicate filtering list.
    ///
    /// Range: 10 - 1000
    scan_duplicate_list_count: u16,

    /// Scan duplicate filtering list refresh period in seconds.
    ///
    /// Range: 0 - 1000 seconds
    scan_duplicate_refresh_period: u16,

    /// Enable BLE scan backoff.
    ble_scan_backoff: bool,

    /// Minimum encryption key size.
    ///
    /// Range: 7 - 16
    enc_key_sz_min: u8,

    /// Enable verification of the Access Address within the `CONNECT_IND` PDU.
    verify_access_address: bool,

    /// Enable BLE channel assessment.
    channel_assessment: bool,

    /// Enable BLE ping procedure.
    ping: bool,

    /// Disconnect when Instant Passed (0x28) occurs during ACL connection update.
    disconnect_llcp_conn_update: bool,

    /// Disconnect when Instant Passed (0x28) occurs during ACL channel map update.
    disconnect_llcp_chan_map_update: bool,

    /// The maximum number of simultaneous Bluetooth Classic (BR/EDR) ACL
    /// connections.
    ///
    /// 0, the default, starts the controller in BLE-only mode. A value from 1 to 7
    /// starts the controller in dual mode, and the host uses BR/EDR and BLE through the
    /// same HCI.
    ///
    /// With 1, the controller rejects `HCI_Create_Connection` with "Connection Limit
    /// Exceeded", so the device can only accept connections. With 2 or more, the device
    /// can also connect to other devices.
    ///
    /// BR/EDR links are sensitive to interrupt latency. If code keeps interrupts
    /// disabled for some milliseconds, for example to write log lines to a blocking
    /// UART, a BR/EDR link can time out.
    ///
    /// Range: 0 - 7
    #[cfg(feature = "bredr")]
    bredr_max_connections: u8,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            modem_sleep: false,
            task_priority: crate::preempt::max_task_priority()
                .saturating_sub(2)
                .min(255) as u8,
            task_stack_size: 4096,
            max_connections: CONFIG_BTDM_CTRL_BLE_MAX_CONN_EFF as _,
            scan_duplicate_list_count: CONFIG_BTDM_SCAN_DUPL_CACHE_SIZE as _,
            scan_duplicate_refresh_period: SCAN_DUPL_CACHE_REFRESH_PERIOD as _,
            ble_scan_backoff: false,
            enc_key_sz_min: 7,
            verify_access_address: false,
            channel_assessment: false,
            ping: false,
            disconnect_llcp_conn_update: false,
            disconnect_llcp_chan_map_update: false,
            #[cfg(feature = "bredr")]
            bredr_max_connections: 0,
        }
    }
}

impl Config {
    pub(crate) fn validate(&self) -> Result<(), InvalidConfigError> {
        crate::ble::validate_range!(
            self,
            task_priority,
            0,
            crate::preempt::max_task_priority().min(255) as u8
        );
        crate::ble::validate_range!(self, max_connections, 1, 9);
        crate::ble::validate_range!(self, scan_duplicate_list_count, 10, 1000);
        crate::ble::validate_range!(self, scan_duplicate_refresh_period, 0, 1000);
        crate::ble::validate_range!(self, enc_key_sz_min, 7, 16);
        #[cfg(feature = "bredr")]
        crate::ble::validate_range!(self, bredr_max_connections, 0, 7);

        Ok(())
    }

    /// The number of BR/EDR connections, 0 without the `bredr` feature.
    fn bredr_connections(&self) -> u8 {
        cfg_select! {
            feature = "bredr" => self.bredr_max_connections,
            _ => 0,
        }
    }
}

/// Whether the controller is configured with BR/EDR. `patch_apply` reads it, because the
/// controller calls `patch_apply` during `btdm_controller_init` without arguments.
#[cfg(feature = "bredr")]
static BREDR_ENABLED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// Selects the ROM patches for the mode in `cfg`. Call it immediately before
/// `btdm_controller_init` with the same configuration.
#[cfg(feature = "bredr")]
pub(crate) fn select_patches(cfg: &esp_bt_controller_config_t) {
    BREDR_ENABLED.store(
        u32::from(cfg.mode) & esp_bt_mode_t_ESP_BT_MODE_CLASSIC_BT != 0,
        core::sync::atomic::Ordering::Relaxed,
    );
}

/// The controller mode for `btdm_controller_init` and `btdm_controller_enable`.
pub(crate) fn controller_mode(config: &Config) -> esp_bt_mode_t {
    if config.bredr_connections() > 0 {
        esp_bt_mode_t_ESP_BT_MODE_BTDM
    } else {
        esp_bt_mode_t_ESP_BT_MODE_BLE
    }
}

pub(crate) fn create_ble_config(config: &Config) -> esp_bt_controller_config_t {
    // keep them aligned with BT_CONTROLLER_INIT_CONFIG_DEFAULT in ESP-IDF
    // ideally _some_ of these values should be configurable
    esp_bt_controller_config_t {
        controller_task_stack_size: config.task_stack_size,
        controller_task_prio: config.task_priority,

        // We're using VHCI but esp-idf has these defaults:
        hci_uart_no: 1,
        hci_uart_baudrate: 921600,
        // Bluetooth mesh options, currently not supported
        scan_duplicate_mode: 0, // normal mode
        scan_duplicate_type: 0,
        mesh_adv_size: 0,

        normal_adv_size: config.scan_duplicate_list_count,
        send_adv_reserved_size: SCAN_SEND_ADV_RESERVED_SIZE as _,
        controller_debug_flag: BTDM_CTRL_CONTROLLER_DEBUG_FLAG as _,
        mode: controller_mode(config) as _,
        ble_max_conn: config.max_connections,
        bt_max_acl_conn: config.bredr_connections(),
        bt_sco_datapath: 0,
        auto_latency: false,
        bt_legacy_auth_vs_evt: false,
        // `SOC_MEM_BT_EM_BREDR_REAL_END` has no exchange memory for SCO/eSCO links.
        bt_max_sync_conn: 0,
        ble_sca: 1,
        pcm_role: 0,
        pcm_polar: 0,
        hli: false,
        dup_list_refresh_period: config.scan_duplicate_refresh_period,
        ble_scan_backoff: config.ble_scan_backoff,
        pcm_fsyncshp: 0,
        enc_key_sz_min: config.enc_key_sz_min,
        ble_llcp_disc_flag: config.disconnect_llcp_conn_update as u8
            | ((config.disconnect_llcp_chan_map_update as u8) << 1),
        ble_aa_check: config.verify_access_address,
        ble_chan_ass_en: config.channel_assessment as u8,
        ble_ping_en: config.ping as u8,
        magic: ESP_BT_CONTROLLER_CONFIG_MAGIC_VAL,
    }
}

pub(crate) fn btdm_controller_mem_init() {
    unsafe extern "C" {
        static mut _data_start_btdm: u32;
        static mut _data_end_btdm: u32;
        static _data_start_btdm_rom: u32;
    }

    // initialise .data section
    unsafe {
        let data_start = addr_of_mut!(_data_start_btdm).cast::<u8>();
        let data_end = addr_of_mut!(_data_end_btdm).cast::<u8>();

        // `_data_start_btdm_rom` is a pointer to the actual initialization data in the
        // ROM.
        let data_start_rom = _data_start_btdm_rom as *const u8;

        let len = data_end as usize - data_start as usize;

        core::ptr::copy_nonoverlapping(data_start_rom, data_start, len);

        debug!(
            "btdm_controller_mem_init {:?} {:?} {}",
            data_start_rom, data_start, len,
        );
    }

    // initialize em, .bss section
    let btdm_dram_regions = BTDM_DRAM_AVAILABLE_REGION.len();

    #[allow(clippy::needless_range_loop)] // the alternative looks worse
    for i in 1..btdm_dram_regions {
        if BTDM_DRAM_AVAILABLE_REGION[i].mode != esp_bt_mode_t_ESP_BT_MODE_IDLE {
            unsafe {
                core::ptr::write_bytes(
                    BTDM_DRAM_AVAILABLE_REGION[i].start as *mut u8,
                    0x0,
                    (BTDM_DRAM_AVAILABLE_REGION[i].end - BTDM_DRAM_AVAILABLE_REGION[i].start)
                        as usize,
                );
            }
            debug!(
                ".bss initialise {:x} - {:x}\n",
                BTDM_DRAM_AVAILABLE_REGION[i].start, BTDM_DRAM_AVAILABLE_REGION[i].end
            );
        }
    }

    debug!("btdm_controller_mem_init done");
}

pub(crate) fn bt_periph_module_enable() {
    // nothing
}

pub(crate) fn disable_sleep_mode() {
    unsafe extern "C" {
        fn btdm_controller_set_sleep_mode(mode: u8);
    }

    const BTDM_MODEM_SLEEP_MODE_NONE: u8 = 0;
    const BTDM_MODEM_SLEEP_MODE_ORIG: u8 = 1;

    let mode = if crate::ble::modem_sleep_enabled() {
        BTDM_MODEM_SLEEP_MODE_ORIG
    } else {
        BTDM_MODEM_SLEEP_MODE_NONE
    };

    unsafe {
        btdm_controller_set_sleep_mode(mode);
    }
}

extern_coex_fns! {
    fn coex_bt_request(event: u32, latency: u32, duration: u32) -> i32;
    fn coex_bt_release(event: u32) -> i32;
    fn coex_register_bt_cb(callback: unsafe extern "C" fn()) -> i32;
    fn coex_bb_reset_lock() -> u32;
    fn coex_bb_reset_unlock(event: u32);
    fn coex_register_wifi_channel_change_callback(callback: unsafe extern "C" fn()) -> i32;
}

coex_fns! {
    fn coex_schm_status_bit_set(typ: u32, status: u32);
    fn coex_schm_status_bit_clear(typ: u32, status: u32);
    fn coex_schm_interval_get() -> u32;
    fn coex_schm_curr_period_get() -> u8;
    fn coex_schm_curr_phase_get() -> *mut c_void;
}

pub(crate) unsafe extern "C" fn coex_schm_register_btdm_callback_wrapper(
    callback: unsafe extern "C" fn(),
) -> i32 {
    trace!("coex_schm_register_btdm_callback {:?}", callback);

    cfg_select! {
        feature = "coex" => {
            unsafe extern "C" {
                fn coex_schm_register_callback(kind: u32, callback: unsafe extern "C" fn()) -> i32;
            }
            const COEX_SCHM_CALLBACK_TYPE_BT: u32 = 1;
            unsafe { coex_schm_register_callback(COEX_SCHM_CALLBACK_TYPE_BT, callback) }
        }
        _ => 0,
    }
}

#[allow(unused_variables)]
pub(crate) unsafe extern "C" fn coex_wifi_channel_get(
    _primary: *mut u8,
    _secondary: *mut u8,
) -> i32 {
    trace!("coex_wifi_channel_get");

    cfg_select! {
        feature = "coex" => {
            unsafe extern "C" {
                fn coex_wifi_channel_get(_primary: *mut u8, _secondary: *mut u8) -> i32;
            }
            unsafe { coex_wifi_channel_get(_primary, _secondary) }
        }
        _ => -1,
    }
}

// The controller's interrupts must preempt the level-1 handlers (the esp-rtos timer, interrupt
// executors at their lowest priority, async drivers). Xtensa does not nest interrupts of the same
// level, and a delayed end-of-event interrupt fails an assertion in the controller (`lld_evt.c`,
// line 2412).
const CONTROLLER_INTERRUPT_PRIORITY: Priority = Priority::Priority2;

pub(crate) unsafe extern "C" fn set_isr(n: i32, f: unsafe extern "C" fn(), arg: *const ()) -> i32 {
    trace!("set_isr called {} {:?} {:?}", n, f, arg);

    match n {
        5 => unsafe {
            ISR_INTERRUPT_5.set(f as *const c_void, arg.cast());
            BT::steal().enable_rwbt_interrupt(CONTROLLER_INTERRUPT_PRIORITY);
            BT::steal().enable_rwble_interrupt(CONTROLLER_INTERRUPT_PRIORITY);
        },
        7 => ISR_INTERRUPT_7.set(f as *const c_void, arg.cast()),
        8 => unsafe {
            ISR_INTERRUPT_8.set(f as *const c_void, arg.cast());
            BT::steal().enable_bb_interrupt(CONTROLLER_INTERRUPT_PRIORITY);
        },
        _ => panic!("set_isr - unsupported interrupt number {}", n),
    }

    0
}

pub(crate) unsafe extern "C" fn ints_on(mask: u32) {
    trace!("chip_ints_on esp32 {:b}", mask);
    unsafe {
        crate::hal::xtensa_lx::interrupt::enable_mask(mask);
    }
}

#[allow(non_snake_case)]
#[unsafe(no_mangle)]
#[crate::hal::ram]
fn Software0() {
    ISR_INTERRUPT_7.dispatch();
}

#[unsafe(no_mangle)]
#[crate::hal::ram]
extern "C" fn RWBT() {
    ISR_INTERRUPT_5.dispatch();
}

#[unsafe(no_mangle)]
#[crate::hal::ram]
extern "C" fn RWBLE() {
    ISR_INTERRUPT_5.dispatch();
}

#[unsafe(no_mangle)]
#[crate::hal::ram]
extern "C" fn BT_BB() {
    ISR_INTERRUPT_8.dispatch();
}

pub(crate) fn shutdown_ble_isr() {
    unsafe {
        BT::steal().disable_rwbt_interrupt_on_all_cores();
        BT::steal().disable_rwble_interrupt_on_all_cores();
        BT::steal().disable_bb_interrupt_on_all_cores();
    }
}
