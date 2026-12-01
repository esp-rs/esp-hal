//! A discoverable, connectable Bluetooth Classic device.
//!
//! Port of the [`bt-classic` discoverable example](https://github.com/zompinc/bt-classic/blob/master/examples/discoverable.rs),
//! running with the controller in the same chip. It advertises as `bt-classic`, pairs with Just
//! Works, answers SDP, and echoes what a peer sends.
//!
//! [Serial Bluetooth Terminal](https://play.google.com/store/apps/details?id=de.kai_morich.serial_bluetooth_terminal)
//! connects to the Serial Port Profile (`00001101-0000-1000-8000-00805F9B34FB`) on RFCOMM channel
//! 1.
//!
//! Only the ESP32 and the ESP32-S31 have a BR/EDR controller. Build and flash it with:
//!
//! ```sh
//! cargo xtask run discoverable esp32
//! cargo xtask run discoverable esp32s31
//! ```
//!
//! Pair `bt-classic` in the phone's Bluetooth settings. Then open Serial Bluetooth Terminal, switch
//! to the Bluetooth Classic device list, and tap `bt-classic`. A line you send comes back
//! unchanged. Link keys stay in RAM, so a reset forgets the bond: forget the device on the phone
//! before pairing again.
//!
//! Progress is logged at info. `.cargo/config.toml` sets `ESP_LOG` to `warn`, because a log line on
//! the blocking UART while a link comes up keeps interrupts off long enough for the link to time
//! out. The address is logged at warn, once bring-up finishes and before any peer connects.

//% CHIP_FILTER: bt_bredr

#![no_std]
#![no_main]

use bt_classic::{
    gap::{self, ClassOfDevice, ControllerInfo, major},
    host::{self, Handler, Requests, RfcommTx, Stack},
    l2cap::ChannelEvent,
    rfcomm::Dlc,
    rfcomm_service_record,
    sdp::{DataElement, ServiceRecord, uuid},
    security::{MemoryKeyStore, Notice, SecurityConfig},
    transport::SplitAcl,
};
use bt_hci::controller::ExternalController;
use embassy_executor::Spawner;
use esp_alloc as _;
use esp_backtrace as _;
use esp_hal::{
    clock::{ClockConfig, CpuClock},
    timer::timg::TimerGroup,
};
use esp_radio::ble::controller::BleConnector;
use log::{info, warn};

esp_bootloader_esp_idf::esp_app_desc!();

/// Serial Port Profile 1.2. Serial Bluetooth Terminal discovers this record and opens its channel.
static SPP: ServiceRecord<'static> = rfcomm_service_record!(
    handle: 0x0001_0003,
    classes: [DataElement::Uuid16(uuid::SERIAL_PORT)],
    channel: 1,
    name: "Serial Port",
    profiles: [DataElement::Sequence(&[
        DataElement::Uuid16(uuid::SERIAL_PORT),
        DataElement::U16(0x0102),
    ])],
);

static RECORDS: [ServiceRecord<'static>; 1] = [SPP];

/// Logs progress and echoes RFCOMM data.
struct Echo;

impl Handler for Echo {
    fn ready(&mut self, info: &ControllerInfo) {
        // Once, before any link exists, so the UART write cannot starve a connection.
        warn!(
            "ready at {:02X?}, ACL buffers {} x {} bytes",
            info.bd_addr.raw(),
            info.total_num_acl_data_packets,
            info.acl_data_packet_length
        );
    }

    fn channel(&mut self, event: ChannelEvent) {
        info!("L2CAP {event:?}");
    }

    fn events_dropped(&mut self, count: u32) {
        warn!("{count} event(s) dropped");
    }

    fn notice(&mut self, notice: Notice) {
        info!("{notice:?}");
    }

    fn rfcomm_opened(&mut self, dlc: Dlc, _tx: &mut RfcommTx<'_>) {
        info!("RFCOMM channel {} opened", dlc.channel());
    }

    fn rfcomm_data(&mut self, dlc: Dlc, data: &[u8], tx: &mut RfcommTx<'_>) {
        info!("RFCOMM channel {}: {} byte(s)", dlc.channel(), data.len());
        if let Err(e) = tx.send(dlc, data) {
            warn!("echo dropped: {e:?}");
        }
    }

    fn rfcomm_closed(&mut self, dlc: Dlc) {
        info!("RFCOMM channel {} closed", dlc.channel());
    }
}

#[esp_hal::main]
async fn main(_s: Spawner) {
    let peripherals = esp_hal::init(
        esp_hal::Config::default().with_cpu_clock(ClockConfig::from(CpuClock::max())),
    );
    esp_log::init_uart!(peripherals);
    // The ESP32-S31 controller takes its BR/EDR memory and its larger task stack from the heap.
    // The ESP32 controller uses reserved RAM.
    const HEAP_SIZE: usize = if cfg!(feature = "esp32s31") {
        128 * 1024
    } else {
        72 * 1024
    };
    esp_alloc::heap_allocator!(size: HEAP_SIZE);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

    // The default starts the controller in BLE-only mode. Two ACL links is ESP-IDF's BR/EDR
    // default: the device accepts connections, and can also open one.
    let connector = BleConnector::new(
        peripherals.BT,
        esp_radio::ble::Config::default().with_bredr_max_connections(2),
    )
    .unwrap();
    // The ESP32 rejects Host_Buffer_Size, so it may deliver an ACL packet of up to 1021 bytes.
    // bt-hci reads into 259 bytes; SplitAcl breaks a longer packet into continuations.
    let split: SplitAcl<_, 1028> = SplitAcl::new(connector);
    let hci: ExternalController<_, 4> = ExternalController::new(split);

    let config = gap::Config {
        name: "bt-classic",
        // Not a headset: an audio class makes the phone connect for calls, and this device has
        // no audio path. The serial terminal connects from the paired-device list.
        class_of_device: ClassOfDevice::new(0, major::UNCATEGORIZED, 0),
        uuid16: &[uuid::SERIAL_PORT],
        uuid128: &[],
        discoverable: true,
        connectable: true,
        secure_connections: true,
    };

    let mut stack = Stack::new(
        SecurityConfig::default(),
        &RECORDS,
        MemoryKeyStore::<4>::new(),
    );
    stack.rfcomm.register(1);

    warn!("discoverable as bt-classic");
    let mut handler = Echo;
    let requests = Requests::new();
    let error = host::run(&hci, &mut stack, &config, &mut handler, &requests).await;
    panic!("controller failed: {error:?}");
}
