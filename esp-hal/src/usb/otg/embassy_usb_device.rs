//! USB OTG device driver for embassy-usb (Synopsys DWC).

use embassy_usb_driver::{
    EndpointAddress,
    EndpointAllocError,
    EndpointConfig,
    EndpointDisabledError,
    EndpointError,
    Event,
    Speed,
    Unsupported,
};
pub use embassy_usb_synopsys_otg::Config;
use embassy_usb_synopsys_otg::{
    Bus as OtgBus,
    Driver as OtgDriver,
    Endpoint,
    In,
    OtgInstance,
    Out,
    otg_v1::Otg,
};

use crate::usb::otg::{Usb, UsbMutex};

/// Asynchronous USB driver.
pub struct Driver<'d> {
    inner: OtgDriver<'d, UsbMutex>,
    _usb: Usb<'d>,
}

impl<'d> Driver<'d> {
    /// Initializes USB OTG for asynchronous device operation.
    ///
    /// # Arguments
    ///
    /// * `ep_out_buffer` - Buffer for received OUT packets. Must be large enough for all OUT
    ///   endpoint max packet sizes.
    pub fn new(peri: Usb<'d>, ep_out_buffer: &'d mut [u8], config: Config) -> Self {
        let info = peri.info();
        let instance = OtgInstance {
            regs: unsafe { Otg::from_ptr(info.register_ptr.cast_mut()) },
            state: peri.embassy_device_state(),
            fifo_depth_words: info.fifo_depth_words as u16,
            tx_fifo_count: info.tx_fifo_count,
            // The high-speed core misses a bus reset while GATEHCLK is set.
            hclk_gating: false,
            extra_rx_fifo_words: info.rx_fifo_extra_words,
            phy_type: info.phy_type,
            calculate_trdt_fn: |_| 5,
        };
        Self {
            inner: OtgDriver::new(ep_out_buffer, instance, config),
            _usb: peri,
        }
    }
}

impl<'d> embassy_usb_driver::Driver<'d> for Driver<'d> {
    type EndpointOut = Endpoint<'d, Out, UsbMutex>;
    type EndpointIn = Endpoint<'d, In, UsbMutex>;
    type Bus = Bus<'d>;

    fn max_speed(&self) -> Speed {
        self.inner.max_speed()
    }

    fn alloc_endpoint_in(
        &mut self,
        config: &EndpointConfig,
    ) -> Result<Self::EndpointIn, EndpointAllocError> {
        self.inner.alloc_endpoint_in(config)
    }

    fn alloc_endpoint_out(
        &mut self,
        config: &EndpointConfig,
    ) -> Result<Self::EndpointOut, EndpointAllocError> {
        self.inner.alloc_endpoint_out(config)
    }

    fn start(self, control_max_packet_size: u16) -> Self::Bus {
        Bus {
            inner: self.inner.start(control_max_packet_size),
            inited: false,
            _usb: self._usb,
        }
    }
}

/// Asynchronous USB bus used internally by embassy-usb.
pub struct Bus<'d> {
    inner: OtgBus<'d, UsbMutex>,
    inited: bool,
    _usb: Usb<'d>,
}

impl<'d> Bus<'d> {
    fn ensure_init(&mut self) {
        if !self.inited {
            self.init();
            self.inited = true;
        }
    }

    fn init(&mut self) {
        let i = self._usb.info();
        (i.enable_device_mode)();

        let r = unsafe { Otg::from_ptr(i.register_ptr.cast_mut()) };

        self.inner.core_soft_reset();

        self.inner.configure_as_device();
        self.inner.config_v5();

        r.pcgcctl().write(|w| w.0 = 0);

        self._usb.bind_device_interrupt();
    }

    fn disable(&mut self) {
        self._usb.disable_device_interrupt();
        (self._usb.info().platform_bus_disable_on_drop)();
        self.inited = false;
    }
}

impl<'d> embassy_usb_driver::Bus for Bus<'d> {
    async fn poll(&mut self) -> Event {
        self.ensure_init();
        self.inner.poll().await
    }

    fn control_max_packet_size(&self) -> usize {
        self.inner.control_max_packet_size()
    }

    async fn control_data_out(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        self.inner.control_data_out(buf).await
    }

    async fn control_data_in(
        &mut self,
        data: &[u8],
        needs_zlp: bool,
    ) -> Result<(), EndpointDisabledError> {
        self.inner.control_data_in(data, needs_zlp).await
    }

    async fn control_accept(&mut self) {
        self.inner.control_accept().await
    }

    async fn control_reject(&mut self) {
        self.inner.control_reject().await
    }

    async fn control_accept_set_address(&mut self, addr: u8) {
        self.inner.control_accept_set_address(addr).await
    }

    async fn endpoint_set_stalled(&mut self, ep_addr: EndpointAddress, stalled: bool) {
        self.inner.endpoint_set_stalled(ep_addr, stalled).await
    }

    fn endpoint_is_stalled(&mut self, ep_addr: EndpointAddress) -> bool {
        self.inner.endpoint_is_stalled(ep_addr)
    }

    async fn endpoint_set_enabled(&mut self, ep_addr: EndpointAddress, enabled: bool) {
        self.inner.endpoint_set_enabled(ep_addr, enabled).await
    }

    fn endpoint_is_enabled(&mut self, ep_addr: EndpointAddress) -> bool {
        self.inner.endpoint_is_enabled(ep_addr)
    }

    async fn enable(&mut self) {
        self.ensure_init();
        self.inner.enable().await
    }

    async fn disable(&mut self) {
        self.inner.disable().await
    }

    async fn remote_wakeup(&mut self) -> Result<(), Unsupported> {
        self.inner.remote_wakeup().await
    }
}

impl<'d> Drop for Bus<'d> {
    fn drop(&mut self) {
        Bus::disable(self);
    }
}
