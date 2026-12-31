use core::{
    future::poll_fn,
    mem::DropGuard,
    sync::atomic::{Ordering, fence},
    task::Poll,
};

use super::{dma::SpiDma, low_level::SpiClockGuard, *};
use crate::{
    dma::{DmaError, DmaRxBuffer, DmaRxInterrupt, DmaTxBuffer, DmaTxInterrupt},
    pac::spi2::RegisterBlock,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
struct Registers([u32; 8]);

impl Registers {
    fn read(regs: &RegisterBlock) -> Self {
        Self([
            regs.addr().read().bits(),
            regs.ctrl().read().bits(),
            regs.clock().read().bits(),
            regs.user().read().bits(),
            regs.user1().read().bits(),
            regs.user2().read().bits(),
            regs.ms_dlen().read().bits(),
            regs.misc().read().bits(),
        ])
    }

    fn restore(&self, regs: &RegisterBlock) {
        unsafe {
            regs.addr().write(|w| w.bits(self.0[0]));
            regs.ctrl().write(|w| w.bits(self.0[1]));
            regs.clock().write(|w| w.bits(self.0[2]));
            regs.user().write(|w| w.bits(self.0[3]));
            regs.user1().write(|w| w.bits(self.0[4]));
            regs.user2().write(|w| w.bits(self.0[5]));
            regs.ms_dlen().write(|w| w.bits(self.0[6]));
            regs.misc().write(|w| w.bits(self.0[7]));
        }
    }
}

impl<'d, Dm: DriverMode> SpiDma<'d, Dm> {
    /// Starts a configurable segmented DMA transfer.
    ///
    /// The transmit buffer contains configuration headers followed by payloads.
    /// The final header must have `last` set to `true`. The receive buffer must
    /// have enough space for all enabled receive phases, and may be empty if all
    /// segments are write-only. The transmit buffer must contain all headers and
    /// payloads.
    ///
    /// A final full-duplex data segment may not signal segmented completion.
    /// Append a half-duplex header without a data phase to make the hardware
    /// report completion.
    ///
    /// The buffers can be any types implementing [`DmaRxBuffer`] and
    /// [`DmaTxBuffer`].
    ///
    /// Returns a [`SpiDmaSegmentedTransfer`] that owns the driver and buffers.
    /// Completion and cancellation restore the peripheral's prior configuration.
    ///
    /// # Errors
    ///
    /// [`Error::Unsupported`] if `magic_value` exceeds 15.
    /// DMA configuration errors are returned
    /// with the driver and both buffers.
    #[doc_replace(
        "dma_channel" => {
            cfg(spi_master_dma_engine = "AHB_GDMA") => "DMA_CH0",
            cfg(spi_master_dma_engine = "AXI_GDMA") => "DMA_AXI_CH0",
        }
    )]
    #[allow(clippy::type_complexity)]
    #[instability::unstable]
    pub fn segmented_transfer<RX: DmaRxBuffer, TX: DmaTxBuffer>(
        mut self,
        magic_value: u8,
        mut rx: RX,
        mut tx: TX,
    ) -> Result<SpiDmaSegmentedTransfer<'d, Dm, RX, TX>, (Error, Self, RX, TX)> {
        if magic_value > 15 {
            return Err((Error::Unsupported, self, rx, tx));
        }
        let clock = SpiClockGuard::new(self.spi.info());
        let driver = self.driver();
        let regs = driver.regs();
        let saved = SavedRegisters {
            registers: Registers::read(regs),
            slave: regs.slave().read().bits(),
            conf_bitlen: regs.cmd().read().conf_bitlen().bits(),
            dma_conf: regs.dma_conf().read().bits(),
        };
        let dma = self.dma_driver();
        dma.enable_dma();
        let start = (|| {
            unsafe {
                self.channel.rx.prepare_transfer(&mut rx)?;
            }
            unsafe {
                self.channel.tx.prepare_transfer(&mut tx)?;
            }
            self.channel.rx.start_transfer()?;
            self.channel.tx.start_transfer()?;
            Ok::<_, DmaError>(())
        })();
        if let Err(error) = start {
            self.channel.rx.stop_transfer();
            self.channel.tx.stop_transfer();
            unsafe {
                regs.dma_conf().write(|w| w.bits(saved.dma_conf));
            }
            return Err((error.into(), self, rx, tx));
        }
        dma.reset_dma();
        regs.dma_conf().modify(|_, w| w.rx_eof_en().clear_bit());
        regs.dma_int_clr().write(|w| {
            w.dma_seg_trans_done().clear_bit_by_one();
            w.seg_magic_err().clear_bit_by_one();
            w.mst_tx_afifo_rempty_err().clear_bit_by_one();
            w.dma_outfifo_empty_err().clear_bit_by_one()
        });
        regs.cmd().modify(|_, w| unsafe { w.conf_bitlen().bits(0) });
        regs.slave().modify(|_, w| unsafe {
            w.dma_seg_magic_value().bits(magic_value);
            w.usr_conf().set_bit()
        });
        // The initial mode must be half duplex; configuration headers may switch
        // individual segments to full duplex.
        regs.user().modify(|_, w| w.doutdin().clear_bit());
        self.driver().start_operation();
        Ok(SpiDmaSegmentedTransfer {
            spi: Some(self),
            buffers: Some((rx.into_view(), tx.into_view())),
            clock: Some(clock),
            saved,
            result: None,
        })
    }
}

/// A failure during a configurable segmented DMA transfer.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
#[instability::unstable]
pub enum SegmentedTransferError {
    /// A configuration header does not contain the expected magic value.
    MagicMismatch,
    /// The DMA engine rejected a descriptor or exhausted the receive buffer.
    Dma(DmaError),
    /// The transfer was cancelled.
    Cancelled,
}

impl core::fmt::Display for SegmentedTransferError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{self:?}")
    }
}

impl core::error::Error for SegmentedTransferError {}

struct SavedRegisters {
    registers: Registers,
    slave: u32,
    conf_bitlen: u32,
    dma_conf: u32,
}

/// An in-progress configurable segmented DMA transfer.
///
/// Dropping the transfer stops DMA before releasing its buffers.
#[must_use = "the transfer must be waited for or cancelled"]
#[instability::unstable]
pub struct SpiDmaSegmentedTransfer<'d, Dm: DriverMode, RX: DmaRxBuffer, TX: DmaTxBuffer> {
    spi: Option<SpiDma<'d, Dm>>,
    buffers: Option<(RX::View, TX::View)>,
    clock: Option<SpiClockGuard>,
    saved: SavedRegisters,
    result: Option<Result<(), SegmentedTransferError>>,
}

impl<Dm: DriverMode, RX: DmaRxBuffer, TX: DmaTxBuffer> core::fmt::Debug
    for SpiDmaSegmentedTransfer<'_, Dm, RX, TX>
{
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SpiDmaSegmentedTransfer")
            .field("result", &self.result)
            .finish_non_exhaustive()
    }
}

#[cfg(feature = "defmt")]
impl<Dm: DriverMode, RX: DmaRxBuffer, TX: DmaTxBuffer> defmt::Format
    for SpiDmaSegmentedTransfer<'_, Dm, RX, TX>
{
    fn format(&self, fmt: defmt::Formatter<'_>) {
        defmt::write!(
            fmt,
            "SpiDmaSegmentedTransfer {{ result: {:?} }}",
            self.result
        );
    }
}

impl<'d, Dm: DriverMode, RX: DmaRxBuffer, TX: DmaTxBuffer> SpiDmaSegmentedTransfer<'d, Dm, RX, TX> {
    fn status(&self) -> Option<Result<(), SegmentedTransferError>> {
        if self.result.is_some() {
            return self.result;
        }
        let spi = unwrap!(self.spi.as_ref());
        let ints = spi.driver().regs().dma_int_raw().read();
        if ints.seg_magic_err().bit() {
            Some(Err(SegmentedTransferError::MagicMismatch))
        } else if ints.mst_tx_afifo_rempty_err().bit() || ints.dma_outfifo_empty_err().bit() {
            Some(Err(SegmentedTransferError::Dma(DmaError::BufferTooSmall)))
        } else if spi.channel.tx.has_error() || spi.channel.rx.has_error() {
            Some(Err(SegmentedTransferError::Dma(DmaError::DescriptorError)))
        } else if spi.channel.rx.has_dscr_empty_error() {
            Some(Err(SegmentedTransferError::Dma(DmaError::Overflow)))
        } else if ints.dma_seg_trans_done().bit() {
            Some(Ok(()))
        } else {
            None
        }
    }

    /// Returns whether the transfer has completed, failed, or been cancelled.
    #[instability::unstable]
    pub fn is_done(&self) -> bool {
        self.status().is_some()
    }

    /// Provides shared access to the DMA rx buffer view.
    #[instability::unstable]
    pub fn rx_view(&self) -> &RX::View {
        &unwrap!(self.buffers.as_ref()).0
    }

    /// Provides exclusive access to the DMA rx buffer view.
    #[instability::unstable]
    pub fn rx_view_mut(&mut self) -> &mut RX::View {
        &mut unwrap!(self.buffers.as_mut()).0
    }

    /// Provides shared access to the DMA tx buffer view.
    #[instability::unstable]
    pub fn tx_view(&self) -> &TX::View {
        &unwrap!(self.buffers.as_ref()).1
    }

    /// Provides exclusive access to the DMA tx buffer view.
    #[instability::unstable]
    pub fn tx_view_mut(&mut self) -> &mut TX::View {
        &mut unwrap!(self.buffers.as_mut()).1
    }

    fn finish(&mut self, result: Result<(), SegmentedTransferError>) {
        if self.result.is_some() {
            return;
        }
        let spi = unwrap!(self.spi.as_mut());
        let dma = spi.dma_driver();
        let regs = dma.regs();
        if result.is_err() {
            // Reset the FSM as well as DMA: it may be waiting for configuration
            // words, where shortening the data phase cannot end the transfer.
            regs.slave().toggle(|w, bit| w.soft_reset().bit(bit));
            regs.cmd().modify(|_, w| w.usr().clear_bit());
        }
        spi.channel.rx.stop_transfer();
        spi.channel.tx.stop_transfer();
        dma.reset_dma();
        unsafe {
            regs.slave().write(|w| w.bits(self.saved.slave));
            regs.cmd()
                .modify(|_, w| w.conf_bitlen().bits(self.saved.conf_bitlen));
            regs.dma_conf().write(|w| w.bits(self.saved.dma_conf));
        }
        self.saved.registers.restore(regs);
        spi.driver().update();
        regs.dma_int_clr().write(|w| {
            w.dma_seg_trans_done().clear_bit_by_one();
            w.seg_magic_err().clear_bit_by_one();
            w.mst_tx_afifo_rempty_err().clear_bit_by_one();
            w.dma_outfifo_empty_err().clear_bit_by_one()
        });
        fence(Ordering::Acquire);
        self.result = Some(result);
    }

    /// Cancels the transfer and stops both DMA channels.
    ///
    /// A transfer that has already ended retains its result.
    #[instability::unstable]
    pub fn cancel(&mut self) {
        let result = self
            .status()
            .unwrap_or(Err(SegmentedTransferError::Cancelled));
        self.finish(result);
    }

    /// Waits for completion and returns the result, driver, and buffers.
    #[instability::unstable]
    pub fn wait(
        mut self,
    ) -> (
        Result<(), SegmentedTransferError>,
        SpiDma<'d, Dm>,
        RX::Final,
        TX::Final,
    ) {
        let result = loop {
            if let Some(result) = self.status() {
                break result;
            }
        };
        self.finish(result);
        let spi = unwrap!(self.spi.take());
        let (rx_view, tx_view) = unwrap!(self.buffers.take());
        self.clock.take();
        (result, spi, RX::from_view(rx_view), TX::from_view(tx_view))
    }
}

impl<RX: DmaRxBuffer, TX: DmaTxBuffer> SpiDmaSegmentedTransfer<'_, Async, RX, TX> {
    /// Waits asynchronously until the transfer completes or fails.
    ///
    /// # Cancellation Safety
    ///
    /// Dropping this future leaves the transfer running. Dropping the transfer
    /// itself stops DMA before releasing its buffers.
    #[instability::unstable]
    pub async fn wait_for_done(&mut self) -> Result<(), SegmentedTransferError> {
        let this = DropGuard::new(&*self, |this| {
            let spi = unwrap!(this.spi.as_ref());
            spi.driver().enable_listen(
                SpiInterrupt::DmaSegmentedTransferDone
                    | SpiInterrupt::SegmentMagicError
                    | SpiInterrupt::DmaTransmitUnderflow,
                false,
            );
            spi.channel
                .rx
                .unlisten_in(DmaRxInterrupt::DescriptorError | DmaRxInterrupt::DescriptorEmpty);
            spi.channel.tx.unlisten_out(DmaTxInterrupt::DescriptorError);
        });
        let result = poll_fn(|cx| {
            if let Some(result) = this.status() {
                return Poll::Ready(result);
            }
            let spi = unwrap!(this.spi.as_ref());
            spi.driver().state.waker.register(cx.waker());
            spi.channel.rx.waker().register(cx.waker());
            spi.channel.tx.waker().register(cx.waker());
            spi.driver().enable_listen(
                SpiInterrupt::DmaSegmentedTransferDone
                    | SpiInterrupt::SegmentMagicError
                    | SpiInterrupt::DmaTransmitUnderflow,
                true,
            );
            spi.channel.tx.listen_out(DmaTxInterrupt::DescriptorError);
            spi.channel
                .rx
                .listen_in(DmaRxInterrupt::DescriptorError | DmaRxInterrupt::DescriptorEmpty);
            match this.status() {
                Some(result) => Poll::Ready(result),
                None => Poll::Pending,
            }
        })
        .await;
        drop(this);
        self.finish(result);
        result
    }
}

impl<Dm: DriverMode, RX: DmaRxBuffer, TX: DmaTxBuffer> Drop
    for SpiDmaSegmentedTransfer<'_, Dm, RX, TX>
{
    fn drop(&mut self) {
        if self.spi.is_some() {
            self.cancel();
        }
        if let Some((rx_view, tx_view)) = self.buffers.take() {
            let _ = RX::from_view(rx_view);
            let _ = TX::from_view(tx_view);
        }
    }
}
