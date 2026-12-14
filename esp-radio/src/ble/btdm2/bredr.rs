//! The BR/EDR half of the dual-mode controller.
//!
//! Mirrors ESP-IDF v6.1 `components/bt/porting_btdm/controller/bredr/src/bredr.c`, and the BR/EDR
//! paths of `porting_btdm/transport/driver/vhci/hci_driver_standard.c`.

use core::{
    alloc::Layout,
    mem::{align_of, size_of},
    ptr::NonNull,
    sync::atomic::{AtomicBool, AtomicU16, Ordering},
};

use super::{HciDriverPacket, r_btdm_hci_trans_buf_alloc};
use crate::sys::{c_types::c_void, include::*};

mod crypto;

/// IDF `ESP_BREDR_CTRL_CONFIG_VERSION`.
pub(crate) const CONFIG_VERSION: u32 = 0x2025_0327;
/// IDF `ESP_BREDR_CTRL_CONFIG_MAGIC_VAL`.
pub(crate) const CONFIG_MAGIC: u32 = 0x5A5A_A5A5;

const HCI_DRIVER_TYPE_ACL: u8 = 0x02;
const H4_TYPE_ACL: u8 = 0x02;
const H4_TYPE_SYNC: u8 = 0x03;
const H4_TYPE_EVENT: u8 = 0x04;

/// Whether the controller runs BR/EDR. The HCI path reads it to route ACL data.
static ENABLED: AtomicBool = AtomicBool::new(false);

/// The ACL data length from the controller's `Read_Buffer_Size` response, 0 before the host asked.
///
/// The controller's ACL buffers hold this many data bytes. `send_acl` copies into such a buffer,
/// so it drops longer packets instead of overrunning it.
static ACL_DATA_LEN: AtomicU16 = AtomicU16::new(0);

unsafe extern "C" {
    fn bredr_controller_init(cfg: *mut esp_bredr_controller_config_t) -> i32;
    fn bredr_controller_deinit();
    fn bredr_register_setup_callback(cb: unsafe extern "C" fn() -> i32);
    fn bredr_register_ext_dep_callback(cb: unsafe extern "C" fn() -> i32);
    fn bredr_register_crypto_funcs(ops: *const crypto::CryptoOps) -> i32;
    fn bredr_register_bb_funcs(ops: *const BbOps) -> i32;
    #[cfg(feature = "coex")]
    fn bredr_ctrl_feat_coex_en() -> i32;

    fn bredr_hci_trans_register_tx(acl: *const c_void, sync: *const c_void, evt: *const c_void);
    fn bredr_hci_trans_acl_rx(pkt: *mut HciDriverPacket) -> i32;
    fn bredr_hci_trans_acl_tx_done(pkt: *mut HciDriverPacket);
    fn bredr_hci_trans_sync_tx_done(pkt: *mut HciDriverPacket);
    fn bredr_hci_trans_evt_tx_done(pkt: *mut HciDriverPacket);
    fn bredr_hci_trans_acl_free(pkt: *mut HciDriverPacket) -> i32;
    fn bredr_hci_trans_sync_free(pkt: *mut HciDriverPacket) -> i32;
    fn bredr_hci_trans_evt_free(pkt: *mut HciDriverPacket) -> i32;

    fn bredr_tx_cca_fifo_empty() -> bool;
    fn bredr_tx_cca_fifo_full() -> bool;
    fn bredr_tx_cca_fifo_count() -> u32;
    fn bredr_tx_cca_fifo_read() -> u32;
    fn bredr_tx_cca_period(ru_time: u32, cca_time: u32);
    fn bredr_tx_cca_set(
        enable: u32,
        thresh_low: u32,
        power_drop_0: u32,
        power_high_0: u32,
        power_low_0: u32,
        thresh_high_en: u32,
        thresh_high: u32,
        power_drop1: u32,
        power_high_1: u32,
        power_low_1: u32,
    );
    fn bredr_tx_cca_fifo_reset();
    fn bredr_set_tx_on_delay(delay_us: u32);
}

pub(super) fn enabled() -> bool {
    ENABLED.load(Ordering::Relaxed)
}

/// IDF `struct bredr_bb_cca_set_params`.
#[repr(C)]
struct CcaSetParams {
    enable: u32,
    thresh_low: u32,
    power_drop_0: u32,
    power_high_0: u32,
    power_low_0: u32,
    thresh_high_en: u32,
    thresh_high: u32,
    power_drop1: u32,
    power_high_1: u32,
    power_low_1: u32,
}

/// IDF `struct bredr_bb_ops`.
#[repr(C)]
struct BbOps {
    cca_fifo_empty: unsafe extern "C" fn() -> bool,
    cca_fifo_full: unsafe extern "C" fn() -> bool,
    cca_fifo_count: unsafe extern "C" fn() -> u32,
    cca_fifo_read: unsafe extern "C" fn() -> u32,
    cca_period: unsafe extern "C" fn(u32, u32),
    cca_set: unsafe extern "C" fn(*mut CcaSetParams),
    cca_fifo_reset: unsafe extern "C" fn(),
    set_tx_on_delay: unsafe extern "C" fn(u32),
}

static BB_OPS: BbOps = BbOps {
    cca_fifo_empty: bredr_tx_cca_fifo_empty,
    cca_fifo_full: bredr_tx_cca_fifo_full,
    cca_fifo_count: bredr_tx_cca_fifo_count,
    cca_fifo_read: bredr_tx_cca_fifo_read,
    cca_period: bredr_tx_cca_period,
    cca_set,
    cca_fifo_reset: bredr_tx_cca_fifo_reset,
    set_tx_on_delay: bredr_set_tx_on_delay,
};

unsafe extern "C" fn cca_set(param: *mut CcaSetParams) {
    let Some(p) = (unsafe { param.as_ref() }) else {
        return;
    };
    unsafe {
        bredr_tx_cca_set(
            p.enable,
            p.thresh_low,
            p.power_drop_0,
            p.power_high_0,
            p.power_low_0,
            p.thresh_high_en,
            p.thresh_high,
            p.power_drop1,
            p.power_high_1,
            p.power_low_1,
        )
    }
}

// The controller allocates the pool memory itself and only asks for an allocator on top of it. It
// checks that each block it frees lies inside the pool, so allocations cannot come from the heap.
// IDF uses TLSF here; the allocator's control structure sits at the start of the pool, as it does
// with IDF's `tlsf_create_with_pool`.

/// Covers blocks up to `rlsf::GRANULARITY << 10` (16 KiB), more than the largest pool (11 KiB for
/// 7 links).
type Pool = rlsf::Tlsf<'static, u16, u8, 10, 8>;

const POOL_ALIGN: usize = 8;

static MEMPOOL_OPS: orca_mempool_ops = orca_mempool_ops {
    create_with_pool: Some(pool_create),
    destroy: None,
    malloc: Some(pool_malloc),
    free: Some(pool_free),
};

unsafe extern "C" fn pool_create(mem: *mut c_void, bytes: usize, _max: usize) -> orca_mempool_t {
    let mem = mem.cast::<u8>();
    if mem.is_null() {
        return core::ptr::null_mut();
    }
    let offset = mem.align_offset(align_of::<Pool>());
    let header = offset + size_of::<Pool>();
    if bytes <= header {
        return core::ptr::null_mut();
    }

    unsafe {
        let pool = mem.add(offset).cast::<Pool>();
        pool.write(Pool::new());
        let block =
            NonNull::slice_from_raw_parts(NonNull::new_unchecked(mem.add(header)), bytes - header);
        if (*pool).insert_free_block_ptr(block).is_none() {
            return core::ptr::null_mut();
        }
        pool.cast()
    }
}

unsafe extern "C" fn pool_malloc(pool: orca_mempool_t, size: usize) -> *mut c_void {
    let Some(pool) = (unsafe { pool.cast::<Pool>().as_mut() }) else {
        return core::ptr::null_mut();
    };
    if size == 0 {
        return core::ptr::null_mut();
    }
    let Ok(layout) = Layout::from_size_align(size, POOL_ALIGN) else {
        return core::ptr::null_mut();
    };
    pool.allocate(layout)
        .map_or(core::ptr::null_mut(), |ptr| ptr.as_ptr().cast())
}

unsafe extern "C" fn pool_free(pool: orca_mempool_t, ptr: *mut c_void) {
    let (Some(pool), Some(ptr)) = (unsafe { pool.cast::<Pool>().as_mut() }, NonNull::new(ptr))
    else {
        return;
    };
    unsafe { pool.deallocate(ptr.cast(), POOL_ALIGN) };
}

/// Runs inside `bredr_controller_init`, and enables the optional controller features.
unsafe extern "C" fn setup_callback() -> i32 {
    cfg_select! {
        feature = "coex" => {
            let res = unsafe { bredr_ctrl_feat_coex_en() };
            if res != 0 {
                warn!("bredr_ctrl_feat_coex_en failed {}", res);
            }
            res
        }
        _ => 0,
    }
}

/// Runs inside `bredr_controller_init`, and hands the controller the host services it needs.
unsafe extern "C" fn ext_dep_callback() -> i32 {
    let res = unsafe { bredr_register_crypto_funcs(&raw const crypto::CRYPTO_OPS) };
    if res != 0 {
        warn!("bredr_register_crypto_funcs failed {}", res);
        return res;
    }

    let res = unsafe { bredr_register_bb_funcs(&raw const BB_OPS) };
    if res != 0 {
        warn!("bredr_register_bb_funcs failed {}", res);
    }
    res
}

/// IDF `bredr_osal_elem_calc`: the BR/EDR controller needs four more events.
pub(super) const EXTRA_EVENTS: u16 = 4;

/// IDF `bredr_stack_init`. Runs after `ble_stack_init`.
pub(super) fn stack_init(cfg: *mut esp_bt_controller_config_t) -> i32 {
    unsafe {
        bredr_register_setup_callback(setup_callback);
        bredr_register_ext_dep_callback(ext_dep_callback);

        let bredr = &raw mut (*cfg).bredr;
        // A smaller pool runs out.
        // See https://github.com/espressif/esp-idf/commit/38a277c8a71762d1f1649a37151f4767ef8a82a7.
        let links = u32::from((*bredr).max_acl_conn);
        let shared = if links > 1 { 4 * 1024 } else { 3 * 1024 };
        (*bredr).mempool_size = shared + 1024 * links;
        (*bredr).mempool_ops = (&raw const MEMPOOL_OPS).cast_mut();

        let res = bredr_controller_init(bredr);
        if res != 0 {
            warn!("bredr_controller_init failed {}", res);
            // IDF's `bt_controller_deinit` deinitializes BR/EDR after a failed init, too.
            bredr_controller_deinit();
            return res;
        }
    }

    ENABLED.store(true, Ordering::Relaxed);
    0
}

/// IDF `bredr_stack_deinit`, preceded by the BR/EDR part of `hci_transport_deinit`.
pub(super) fn stack_deinit() {
    if !ENABLED.swap(false, Ordering::Relaxed) {
        return;
    }
    ACL_DATA_LEN.store(0, Ordering::Relaxed);
    unsafe {
        bredr_hci_trans_register_tx(
            tx_dummy as *const c_void,
            tx_dummy as *const c_void,
            tx_dummy as *const c_void,
        );
        bredr_controller_deinit();
    }
}

/// The BR/EDR part of IDF `hci_transport_init`.
pub(super) fn register_hci_tx() {
    if !enabled() {
        return;
    }
    unsafe {
        bredr_hci_trans_register_tx(
            acl_tx as *const c_void,
            sync_tx as *const c_void,
            evt_tx as *const c_void,
        );
    }
}

extern "C" fn tx_dummy(_pkt: *mut HciDriverPacket) -> i32 {
    0
}

/// Queues a packet that the BR/EDR controller sends to the host.
fn deliver(pkt: *mut HciDriverPacket, h4_type: u8) -> Option<*mut HciDriverPacket> {
    let packet = unsafe { pkt.as_ref() }?;
    let payload = unsafe { core::slice::from_raw_parts(packet.data, packet.length as usize) };
    if h4_type == H4_TYPE_EVENT {
        observe_event(payload);
    }
    super::super::queue_rx_packet([&[h4_type][..], payload].into_iter());
    Some(pkt)
}

/// Records the ACL data length from a `Read_Buffer_Size` Command Complete event (event code
/// first).
pub(super) fn observe_event(event: &[u8]) {
    const COMMAND_COMPLETE: u8 = 0x0E;
    const READ_BUFFER_SIZE: u16 = 0x1005;

    // Event code, length, Num_HCI_Command_Packets, opcode (2), status, ACL data packet length (2).
    let [COMMAND_COMPLETE, _, _, op0, op1, 0, len0, len1, ..] = *event else {
        return;
    };
    if u16::from_le_bytes([op0, op1]) == READ_BUFFER_SIZE {
        ACL_DATA_LEN.store(u16::from_le_bytes([len0, len1]), Ordering::Relaxed);
    }
}

extern "C" fn acl_tx(pkt: *mut HciDriverPacket) -> i32 {
    let Some(pkt) = deliver(pkt, H4_TYPE_ACL) else {
        return -1;
    };
    unsafe {
        bredr_hci_trans_acl_tx_done(pkt);
        bredr_hci_trans_acl_free(pkt);
    }
    0
}

extern "C" fn sync_tx(pkt: *mut HciDriverPacket) -> i32 {
    let Some(pkt) = deliver(pkt, H4_TYPE_SYNC) else {
        return -1;
    };
    unsafe {
        bredr_hci_trans_sync_tx_done(pkt);
        bredr_hci_trans_sync_free(pkt);
    }
    0
}

extern "C" fn evt_tx(pkt: *mut HciDriverPacket) -> i32 {
    let Some(pkt) = deliver(pkt, H4_TYPE_EVENT) else {
        return -1;
    };
    unsafe {
        bredr_hci_trans_evt_tx_done(pkt);
        bredr_hci_trans_evt_free(pkt);
    }
    0
}

/// Whether an ACL packet from the host (indicator byte first) goes to the BR/EDR controller.
///
/// BR/EDR connection handles have bit 11 set. Broadcast flag 0b01 marks Active Peripheral
/// Broadcast data, which is BR/EDR only.
pub(super) fn is_acl(packet: &[u8]) -> bool {
    if !enabled() || packet.len() < 3 {
        return false;
    }
    let handle_flags = u16::from_le_bytes([packet[1], packet[2]]);
    (handle_flags >> 14) & 0b11 == 0b01 || handle_flags & 0x0800 != 0
}

/// Sends an ACL packet from the host (indicator byte first) to the BR/EDR controller.
pub(super) fn send_acl(packet: &[u8]) {
    let data = &packet[1..];
    let conn_handle = u16::from_le_bytes([data[0], data[1]]) & 0x0fff;
    let len = data.len() - 4;
    let max = usize::from(ACL_DATA_LEN.load(Ordering::Relaxed));
    if len > max {
        warn!(
            "Dropping BR/EDR ACL packet with {} data bytes, the controller takes {}",
            len, max
        );
        return;
    }
    unsafe {
        let pkt = r_btdm_hci_trans_buf_alloc(HCI_DRIVER_TYPE_ACL, conn_handle);
        if pkt.is_null() {
            super::super::out_of_memory("a BR/EDR ACL buffer", data.len());
        }
        core::ptr::copy_nonoverlapping(data.as_ptr(), (*pkt).data, data.len());
        (*pkt).length = data.len() as u16;
        let res = bredr_hci_trans_acl_rx(pkt);
        if res != 0 {
            warn!("bredr_hci_trans_acl_rx returned {}", res);
        }
    }
}
