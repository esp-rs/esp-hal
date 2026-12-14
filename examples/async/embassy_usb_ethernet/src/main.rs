//! CDC-NCM example using embassy.
//!
//! This example creates a USB network device with a DHCP server and a simple webserver running on
//! it. Connect your PC to the USB port, and open `http://10.42.0.1` in your browser, to see the
//! "Hello World" output.
//!
//! This example should be built in release mode.
//!
//! The following wiring is assumed:
//! - DP => GPIO20 (GPIO22 on ESP32-H4, GPIO27 on ESP32-P4)
//! - DM => GPIO19 (GPIO21 on ESP32-H4, GPIO26 on ESP32-P4)

//% CHIP_FILTER: usb_otg_driver_supported

#![no_std]
#![no_main]

use embassy_executor::{Spawner, task};
use embassy_net::{
    Stack,
    StackStorage,
    StaticPool,
    iface::dhcpv4_server::DhcpServerConfig,
    tcp::{TcpListener, TcpSocket},
    wire::{IpCidr, Ipv4Addr},
};
use embassy_time::Duration;
use embassy_usb::{
    Builder,
    UsbDevice,
    class::cdc_ncm::device::{
        CdcNcmClass,
        Config as CdcNcmConfig,
        State as CdcNcmState,
        embassy_net::{Device, Runner as NcmRunner, State as NetState},
    },
};
use embedded_io_async::Write;
use esp_backtrace as _;
use esp_hal::{
    timer::timg::TimerGroup,
    usb::otg::{
        Usb,
        embassy_usb_device::{Config, Driver as UsbDriver},
    },
};
use static_cell::{ConstStaticCell, StaticCell};

static CDC_NCM_STATE: StaticCell<CdcNcmState<'_>> = StaticCell::new();
static NET_STATE: StaticCell<NetState<4, 4>> = StaticCell::new();
static NET_DEVICE: StaticCell<Device<'static>> = StaticCell::new();
static STACK: StaticCell<StackStorage<'static>> = StaticCell::new();
static POOL: ConstStaticCell<StaticPool> = ConstStaticCell::new(StaticPool::new());

const GW_IP_ADDR: Ipv4Addr = Ipv4Addr::new(10, 42, 0, 1);
const ETHERNET_MTU: usize = 1514;
const HTTP_PORT: u16 = 80;
const HTTP_RESPONSE: &[u8] =
    b"HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nContent-Length: 11\r\nConnection: close\r\n\r\nHello World";

esp_bootloader_esp_idf::esp_app_desc!();

#[esp_hal::main]
async fn main(spawner: Spawner) -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());

    esp_log::init_uart!(peripherals);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

    let (dp, dm) = cfg_select! {
        feature = "esp32h4" => (peripherals.GPIO22, peripherals.GPIO21),
        feature = "esp32p4" => (peripherals.GPIO27, peripherals.GPIO26),
        _ => (peripherals.GPIO20, peripherals.GPIO19),
    };
    let usb = Usb::new_fs(peripherals.USB_FS, dp, dm);

    // Create the USB device driver.
    static EP_OUT_BUFFER: StaticCell<[u8; 1024]> = StaticCell::new();
    let driver = UsbDriver::new(usb, EP_OUT_BUFFER.init([0u8; 1024]), Config::default());

    // Create embassy-usb Config
    let mut config = embassy_usb::Config::new(0x303A, 0x3001);
    config.manufacturer = Some("Espressif");
    config.product = Some("USB-Ethernet example");
    config.serial_number = Some("12345678");

    // Create embassy-usb DeviceBuilder using the driver and config.
    // It needs some buffers for building the descriptors.
    static CONFIG_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();

    let mut usb_builder = Builder::new(
        driver,
        config,
        CONFIG_DESCRIPTOR.init([0; 256]),
        BOS_DESCRIPTOR.init([0; 256]),
        &mut [], // no msos descriptors
        CONTROL_BUF.init([0; 64]),
    );

    // Host's MAC addr. This is the MAC the host "thinks" its USB-to-ethernet adapter has.
    let host_mac_addr = [0x8A, 0x88, 0x88, 0x88, 0x88, 0x88];
    let our_mac_addr = [0xCA, 0xCC, 0xCC, 0xCC, 0xCC, 0xCC];

    // Create classes on the builder.
    let usb_cdc_ncm = CdcNcmClass::new(
        &mut usb_builder,
        CDC_NCM_STATE.init_with(CdcNcmState::new),
        CdcNcmConfig::new(host_mac_addr),
    );

    let (runner, device) = usb_cdc_ncm.into_embassy_net_device::<4, 4>(
        NET_STATE.init_with(NetState::new),
        our_mac_addr,
        ETHERNET_MTU,
    );

    // Run the USB device.
    spawner.spawn(usb_task(usb_builder.build()).unwrap());
    spawner.spawn(usb_ncm_task(runner).unwrap());

    let (stack, runner) = Stack::new(STACK.init_with(StackStorage::new), POOL.take(), 1234);
    let iface = stack.add_iface_borrowed(NET_DEVICE.init(device)).unwrap();
    iface
        .add_ip_addr(IpCidr::new(GW_IP_ADDR.into(), 24))
        .unwrap();
    iface
        .set_dhcpv4_server(Some(DhcpServerConfig::new(
            Ipv4Addr::new(10, 42, 0, 100),
            Ipv4Addr::new(10, 42, 0, 199),
        )))
        .unwrap();
    spawner.spawn(net_task(runner).unwrap());

    web_server(stack).await
}

#[task]
async fn net_task(mut runner: embassy_net::Runner<'static>) -> ! {
    runner.run().await
}

#[task]
async fn usb_task(mut device: UsbDevice<'static, UsbDriver<'static>>) -> ! {
    device.run().await
}

#[task]
async fn usb_ncm_task(class: NcmRunner<'static, UsbDriver<'static>>) -> ! {
    class.run().await;
}

/// Answers every HTTP request with the same "Hello World" page.
async fn web_server(stack: Stack<'static>) -> ! {
    let mut rx_buffer = [0; 1024];
    let mut tx_buffer = [0; 1024];
    let mut request = [0; 1024];

    let mut listener = TcpListener::new(stack).unwrap();
    listener.listen(HTTP_PORT).unwrap();

    loop {
        let token = match listener.accept().await {
            Ok(token) => token,
            Err(e) => {
                log::warn!("accept error: {e:?}");
                continue;
            }
        };
        let mut socket = TcpSocket::new(stack, &mut rx_buffer, &mut tx_buffer).unwrap();
        socket.set_timeout(Some(Duration::from_secs(10)));
        if let Err(e) = socket.accept(token).await {
            log::warn!("accept error: {e:?}");
            continue;
        }

        // The page doesn't depend on the request, so read it only to let the client finish
        // sending.
        if let Err(e) = socket.read(&mut request).await {
            log::warn!("read error: {e:?}");
            continue;
        }
        if let Err(e) = socket.write_all(HTTP_RESPONSE).await {
            log::warn!("write error: {e:?}");
            continue;
        }
        socket.close();
        let _ = socket.flush().await;
    }
}
