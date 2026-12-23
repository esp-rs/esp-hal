mod dma;

use core::sync::atomic::{Ordering, compiler_fence};

pub(super) use self::dma::{
    Descriptor,
    MAX_DIMENSION,
    MAX_LINEAR_SIZE,
    PixelPacking,
    is_dma_buffer,
    output_alignment,
};
use super::Subsampling;
use crate::{
    dma2d::{
        AnyDma2dRxChannel,
        AnyDma2dTxChannel,
        BURST_128_BYTES,
        Channels,
        MACRO_BLOCK_NONE,
        invalidate,
        writeback,
    },
    pac::jpeg::{config::W as ConfigWriter, int_raw::R as InterruptStatus},
    peripherals::{DMA2D, JPEG},
    system::{GenericPeripheralGuard, Peripheral, PeripheralClockControl},
    time::{Duration, Instant},
};

const JPEG_TRIGGER: u8 = 0;

enum Reorder {
    Tx { swap_bytes: bool },
    Rx,
}

pub(super) enum TransferError {
    Hardware,
    OutputFull,
    Timeout,
}

#[derive(Debug)]
pub(super) struct Codec<'d> {
    _peripheral: JPEG<'d>,
    _memory: MemoryPower,
    channels: Channels<'d, 1>,
    _guard: GenericPeripheralGuard<{ Peripheral::Jpeg as u8 }>,
    timeout: Option<Duration>,
}

impl<'d> Codec<'d> {
    pub(super) fn new(
        peripheral: JPEG<'d>,
        tx: impl Into<AnyDma2dTxChannel<'d>>,
        rx: impl Into<AnyDma2dRxChannel<'d>>,
    ) -> Self {
        Self {
            _peripheral: peripheral,
            channels: Channels::new([tx.into()], rx),
            _guard: GenericPeripheralGuard::new(),
            _memory: MemoryPower::force_on(),
            timeout: None,
        }
    }

    pub(super) fn set_timeout(&mut self, timeout: Option<Duration>) {
        self.timeout = timeout;
    }

    pub(super) fn prepare_frame(&mut self, configure: impl FnOnce(&mut ConfigWriter)) {
        self.channels.reset();
        let config = JPEG::regs().config();
        config.modify(|_, w| w.soft_rst().set_bit());
        config.modify(|_, w| {
            w.soft_rst().clear_bit();
            w.qnr_precision().clear_bit();
            w.qnr_fifo_en().set_bit();
            configure(w);
            w
        });
    }

    pub(super) fn configure_encoder_dma(&mut self, subsampling: Subsampling, swap_bytes: bool) {
        self.configure_dma(subsampling, Reorder::Tx { swap_bytes });
    }

    pub(super) fn configure_decoder_dma(&mut self, subsampling: Subsampling) {
        self.configure_dma(subsampling, Reorder::Rx);
    }

    fn configure_dma(&mut self, subsampling: Subsampling, reorder: Reorder) {
        let dma = DMA2D::regs();
        let ([tx_channel], rx_channel) = self.channels.indices();
        self.channels.connect([JPEG_TRIGGER], JPEG_TRIGGER);
        let tx_reorder = matches!(reorder, Reorder::Tx { .. });
        if matches!(reorder, Reorder::Tx { swap_bytes: true }) {
            self.channels.swap_tx_pixel_bytes();
        }
        let block_size = sampling_bits(subsampling);
        dma.out_conf0_ch(tx_channel).modify(|_, w| unsafe {
            w.out_reorder_en_ch().bit(tx_reorder);
            w.out_mem_burst_length_ch().bits(BURST_128_BYTES);
            w.out_page_bound_en_ch().set_bit();
            w.out_macro_block_size_ch().bits(if tx_reorder {
                block_size
            } else {
                MACRO_BLOCK_NONE
            });
            w.outdscr_burst_en_ch().set_bit()
        });
        dma.in_conf0_ch(rx_channel).modify(|_, w| unsafe {
            w.in_mem_burst_length_ch().bits(BURST_128_BYTES);
            w.in_page_bound_en_ch().set_bit();
            if !tx_reorder {
                w.in_reorder_en_ch().set_bit();
                w.in_macro_block_size_ch().bits(block_size);
            }
            w.indscr_burst_en_ch().set_bit()
        });
    }

    /// # Safety
    ///
    /// The descriptors must address only the given buffers and permit no DMA access outside them.
    /// The DMA output buffer must cover whole cache lines.
    pub(super) unsafe fn transfer(
        &mut self,
        tx: &mut Descriptor,
        rx: &mut Descriptor,
        input: &[u8],
        output: &mut [u8],
        jpeg_error: fn(&InterruptStatus) -> bool,
    ) -> Result<(), TransferError> {
        writeback(input);
        writeback(output);
        writeback(core::slice::from_ref(tx));
        writeback(core::slice::from_ref(rx));
        JPEG::regs()
            .int_clr()
            .write(|w| unsafe { w.bits(u32::MAX) });
        // SAFETY: The descriptors and buffers stay live through channel cleanup.
        unsafe {
            self.channels.start(
                [(tx as *mut Descriptor) as u32],
                (rx as *mut Descriptor) as u32,
            )
        };
        JPEG::regs()
            .config()
            .modify(|_, w| w.jpeg_start().set_bit());

        let result = self.wait_for_completion(jpeg_error);
        self.channels.reset();
        if result.is_err() {
            PeripheralClockControl::reset(Peripheral::Jpeg);
        }
        // RX can write the output and descriptor before reporting an error.
        // SAFETY: The output and RX descriptor each cover whole cache lines.
        unsafe {
            invalidate(output);
            invalidate(core::slice::from_ref(rx));
        }

        compiler_fence(Ordering::SeqCst);
        result
    }

    fn wait_for_completion(
        &self,
        jpeg_error: fn(&InterruptStatus) -> bool,
    ) -> Result<(), TransferError> {
        let dma = DMA2D::regs();
        let ([tx_channel], rx_channel) = self.channels.indices();
        let timeout = self.timeout.map(|timeout| (Instant::now(), timeout));
        loop {
            let rx = dma.in_int_raw_ch(rx_channel).read();
            let tx = dma.out_int_raw_ch(tx_channel).read();
            let jpeg = JPEG::regs().int_raw().read();
            if rx.in_dscr_err_ch_int_raw().bit()
                || rx.in_err_eof_ch_int_raw().bit()
                || tx.out_dscr_err_ch_int_raw().bit()
                || tx.outfifo_ro_ovf_ch_int_raw().bit()
                || tx.outfifo_ro_udf_ch_int_raw().bit()
                || jpeg_error(&jpeg)
            {
                return Err(TransferError::Hardware);
            }
            if rx.in_suc_eof_ch_int_raw().bit() {
                return Ok(());
            }
            if rx.in_dscr_empty_ch_int_raw().bit() {
                return Err(TransferError::OutputFull);
            }
            if timeout.is_some_and(|(start, timeout)| start.elapsed() >= timeout) {
                return Err(TransferError::Timeout);
            }
            core::hint::spin_loop();
        }
    }
}

pub(super) fn set_picture_size(width: u16, height: u16) {
    JPEG::regs().pic_size().write(|w| unsafe {
        w.ha().bits(width);
        w.va().bits(height)
    });
}

pub(super) enum QuantizationSlot {
    T0,
    T1,
    T2,
    T3,
}

pub(super) fn write_quantization_table(slot: QuantizationSlot, values: &[u8; 64]) {
    let jpeg = JPEG::regs();
    macro_rules! write_table {
        ($register:ident, $field:ident) => {
            for &value in values {
                jpeg.$register()
                    .write(|w| unsafe { w.$field().bits(u32::from(value)) });
            }
        };
    }
    match slot {
        QuantizationSlot::T0 => write_table!(t0qnr, t0_qnr_val),
        QuantizationSlot::T1 => write_table!(t1qnr, t1_qnr_val),
        QuantizationSlot::T2 => write_table!(t2qnr, t2_qnr_val),
        QuantizationSlot::T3 => write_table!(t3qnr, t3_qnr_val),
    }
}

// JPEG SAMPLE_SEL and DMA2D macroblock size use the same encoding for these sampling modes.
pub(super) fn sampling_bits(subsampling: Subsampling) -> u8 {
    match subsampling {
        Subsampling::Grayscale | Subsampling::Yuv444 => 0,
        Subsampling::Yuv422 => 1,
        Subsampling::Yuv420 => 2,
    }
}

cfg_select! {
    esp32s31 => {
        use crate::peripherals::HP_SYS;

        /// Forces the JPEG memory on, and restores its low-power control when dropped.
        #[derive(Debug)]
        struct MemoryPower {
            force_ctrl: bool,
            low_power: bool,
        }

        impl MemoryPower {
            fn force_on() -> Self {
                let memory = HP_SYS::regs().jpeg_mem_lp_ctrl();
                let previous = memory.read();
                memory.modify(|_, w| {
                    w.jpeg_mem_force_ctrl().set_bit();
                    w.jpeg_mem_lp_en().clear_bit()
                });
                Self {
                    force_ctrl: previous.jpeg_mem_force_ctrl().bit(),
                    low_power: previous.jpeg_mem_lp_en().bit(),
                }
            }
        }

        impl Drop for MemoryPower {
            fn drop(&mut self) {
                HP_SYS::regs().jpeg_mem_lp_ctrl().modify(|_, w| {
                    w.jpeg_mem_force_ctrl().bit(self.force_ctrl);
                    w.jpeg_mem_lp_en().bit(self.low_power)
                });
            }
        }
    }
    _ => {
        // The JPEG memory has no software low-power control.
        #[derive(Debug)]
        struct MemoryPower;

        impl MemoryPower {
            fn force_on() -> Self {
                Self
            }
        }
    }
}
