//! DMA2D transmit and receive channels.
//!
//! Drivers take the transmit and receive channel singletons they need. Disjoint
//! channel sets can use the controller concurrently.

use core::sync::atomic::{Ordering, compiler_fence};

pub use self::{rx::AnyDma2dRxChannel, tx::AnyDma2dTxChannel};
#[cfg(esp32s31)]
use crate::peripherals::HP_SYS;
use crate::{
    dma::aligned::region_needs_cache_op,
    peripherals::DMA2D,
    soc::{cache_invalidate_addr, cache_writeback_addr},
    system::{GenericPeripheralGuard, Peripheral},
};

pub(crate) const BURST_128_BYTES: u8 = 4;
pub(crate) const MACRO_BLOCK_NONE: u8 = 3;

macro_rules! define_channel {
    ($channel:ident, $doc:literal, $(($index:literal, $name:ident, $variant:ident)),*) => {
        crate::any_peripheral! {
            #[doc = $doc]
            #[instability::unstable]
            pub peripheral $channel<'d> {
                $($variant(crate::peripherals::$name<'d>),)*
            }
        }

        impl $channel<'_> {
            pub(super) fn index(&self) -> usize {
                match &self.0 {
                    $(any::Inner::$variant(_) => $index,)*
                }
            }
        }
    };
}

mod tx {
    for_each_dma2d_channel! {
        (tx $($channel:tt),*) => {
            define_channel!(AnyDma2dTxChannel, "A DMA2D transmit channel singleton.", $($channel),*);
        };
    }
}

mod rx {
    for_each_dma2d_channel! {
        (rx $($channel:tt),*) => {
            define_channel!(AnyDma2dRxChannel, "A DMA2D receive channel singleton.", $($channel),*);
        };
    }
}

fn init_dma2d() {
    // DMA2D transfers stall while SRAM low-power enable is set.
    #[cfg(esp32s31)]
    HP_SYS::regs()
        .dma2d_mem_lp_ctrl()
        .modify(|_, w| w._2ddma_mem_lp_en().clear_bit());

    let dma = DMA2D::regs();
    dma.rst_conf().modify(|_, w| {
        w.clk_en().set_bit();
        w.axim_rd_rst().set_bit();
        w.axim_wr_rst().set_bit()
    });
    dma.rst_conf().modify(|_, w| {
        w.axim_rd_rst().clear_bit();
        w.axim_wr_rst().clear_bit()
    });
}

pub(crate) enum YuvStandard {
    Bt601,
    Bt709,
}

const fn pack_csc_matrix(rows: [[i32; 4]; 3]) -> [u32; 6] {
    const fn pack_row(row: [i32; 4]) -> (u32, u32) {
        let w0 = ((row[0] as u32) & 0x3ff) | (((row[1] as u32) & 0x7ff) << 10);
        let w1 = ((row[2] as u32) & 0x3ff) | (((row[3] as u32) & 0x3ffff) << 10);
        (w0, w1)
    }
    let (h0, h1) = pack_row(rows[0]);
    let (m0, m1) = pack_row(rows[1]);
    let (l0, l1) = pack_row(rows[2]);
    [h0, h1, m0, m1, l0, l1]
}

// Q2.8 signed coefficients [a, b, c, d] packed into 10/11/10/18-bit two's complement fields.
const YUV444_TO_RGB888_BT601: [u32; 6] = pack_csc_matrix([
    [298, 0, 409, -56906],
    [298, -100, -208, 34707],
    [298, 516, 0, -70836],
]);
const YUV444_TO_RGB888_BT709: [u32; 6] = pack_csc_matrix([
    [298, 0, 459, -63367],
    [298, -55, -136, 19681],
    [298, 541, 0, -73918],
]);

/// `TX` DMA2D transmit channels and one receive channel.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(crate) struct Channels<'d, const TX: usize> {
    tx: [AnyDma2dTxChannel<'d>; TX],
    rx: AnyDma2dRxChannel<'d>,
    _guard: GenericPeripheralGuard<{ Peripheral::Dma2d as u8 }>,
}

impl<'d, const TX: usize> Channels<'d, TX> {
    pub(crate) fn new(
        tx: [AnyDma2dTxChannel<'d>; TX],
        rx: impl Into<AnyDma2dRxChannel<'d>>,
    ) -> Self {
        Self {
            tx,
            rx: rx.into(),
            _guard: GenericPeripheralGuard::new_with(init_dma2d),
        }
    }

    pub(crate) fn indices(&self) -> ([usize; TX], usize) {
        (
            self.tx.each_ref().map(AnyDma2dTxChannel::index),
            self.rx.index(),
        )
    }

    pub(crate) fn reset(&mut self) {
        let dma = DMA2D::regs();
        let (tx_channels, rx) = self.indices();
        for tx in tx_channels {
            dma.out_link_conf_ch(tx)
                .modify(|_, w| w.outlink_stop_ch().set_bit());
            dma.out_conf0_ch(tx)
                .modify(|_, w| w.out_cmd_disable_ch().set_bit());
        }
        dma.in_link_conf_ch(rx)
            .modify(|_, w| w.inlink_stop_ch().set_bit());
        dma.in_conf0_ch(rx)
            .modify(|_, w| w.in_cmd_disable_ch().set_bit());

        // Wait for outstanding AXI transactions before pulsing any channel reset.
        // See <https://github.com/espressif/esp-idf/blob/0e6b480f858c69862ffb6001d96e9eef74599a6e/components/esp_hal_dma/dma2d_hal.c#L17-L31>.
        for tx in tx_channels {
            while !dma.out_state_ch(tx).read().out_reset_avail_ch().bit() {
                core::hint::spin_loop();
            }
        }
        while !dma.in_state_ch(rx).read().in_reset_avail_ch().bit() {
            core::hint::spin_loop();
        }

        for tx in tx_channels {
            dma.out_conf0_ch(tx).modify(|_, w| w.out_rst_ch().set_bit());
            dma.out_conf0_ch(tx)
                .modify(|_, w| w.out_rst_ch().clear_bit());
            dma.out_conf0_ch(tx).reset();
            dma.out_color_convert_ch(tx).reset();
            dma.out_scramble_ch(tx).reset();
            // Disconnect the trigger before another channel can bind to the peripheral.
            dma.out_peri_sel_ch(tx).reset();
            dma.out_int_clr_ch(tx)
                .write(|w| unsafe { w.bits(u32::MAX) });
        }
        dma.in_conf0_ch(rx).modify(|_, w| w.in_rst_ch().set_bit());
        dma.in_conf0_ch(rx).modify(|_, w| w.in_rst_ch().clear_bit());
        dma.in_conf0_ch(rx).reset();
        // Disconnect the trigger before another channel can bind to the peripheral.
        dma.in_peri_sel_ch(rx).reset();
        dma.in_int_clr_ch(rx).write(|w| unsafe { w.bits(u32::MAX) });
    }

    /// # Safety
    ///
    /// All channels must be idle. Their descriptors and buffers must be ready for DMA and remain
    /// valid until the channels stop accessing them.
    #[inline]
    pub(crate) unsafe fn start(&mut self, tx_addresses: [u32; TX], rx_address: u32) {
        let dma = DMA2D::regs();
        let (tx_channels, rx) = self.indices();
        compiler_fence(Ordering::SeqCst);
        for (tx, address) in tx_channels.into_iter().zip(tx_addresses) {
            dma.out_link_addr_ch(tx)
                .write(|w| unsafe { w.outlink_addr_ch().bits(address) });
        }
        dma.in_link_addr_ch(rx)
            .write(|w| unsafe { w.inlink_addr_ch().bits(rx_address) });
        for tx in tx_channels {
            dma.out_link_conf_ch(tx)
                .modify(|_, w| w.outlink_start_ch().set_bit());
        }
        dma.in_link_conf_ch(rx)
            .modify(|_, w| w.inlink_start_ch().set_bit());
    }

    pub(crate) fn connect(&mut self, tx_triggers: [u8; TX], rx_trigger: u8) {
        let dma = DMA2D::regs();
        let (tx_channels, rx) = self.indices();
        for (tx, trigger) in tx_channels.into_iter().zip(tx_triggers) {
            dma.out_peri_sel_ch(tx)
                .write(|w| unsafe { w.out_peri_sel_ch().bits(trigger) });
        }
        dma.in_peri_sel_ch(rx)
            .write(|w| unsafe { w.in_peri_sel_ch().bits(rx_trigger) });
    }
}

impl Channels<'_, 1> {
    /// Configures the idle TX channel to swap the two bytes of each 16-bit pixel until reset.
    pub(crate) fn swap_tx_pixel_bytes(&mut self) {
        let tx = self.tx[0].index();
        let dma = DMA2D::regs();
        dma.out_color_convert_ch(tx).write(|w| unsafe {
            w.out_color_input_sel_ch().bits(2);
            w.out_color_output_sel_ch().bits(2)
        });
        dma.out_scramble_ch(tx)
            .write(|w| unsafe { w.out_scramble_sel_pre_ch().bits(1) });
    }

    /// Configures the idle TX channel to convert limited-range YUV444 to RGB888 until reset.
    ///
    /// See <https://github.com/espressif/esp-idf/blob/ce2100de51a4d9a372f26578fd2ee763ca4b1279/components/esp_hal_dma/esp32p4/include/hal/dma2d_ll.h#L1095-L1152>.
    pub(crate) fn configure_tx_yuv444_to_rgb888(&mut self, standard: YuvStandard) {
        let [h0, h1, m0, m1, l0, l1] = match standard {
            YuvStandard::Bt601 => YUV444_TO_RGB888_BT601,
            YuvStandard::Bt709 => YUV444_TO_RGB888_BT709,
        };

        let tx = self.tx[0].index();
        let dma = DMA2D::regs();
        dma.out_color_param0_ch(tx)
            .write(|w| unsafe { w.out_color_param_h0_ch().bits(h0) });
        dma.out_color_param1_ch(tx)
            .write(|w| unsafe { w.out_color_param_h1_ch().bits(h1) });
        dma.out_color_param2_ch(tx)
            .write(|w| unsafe { w.out_color_param_m0_ch().bits(m0) });
        dma.out_color_param3_ch(tx)
            .write(|w| unsafe { w.out_color_param_m1_ch().bits(m1) });
        dma.out_color_param4_ch(tx)
            .write(|w| unsafe { w.out_color_param_l0_ch().bits(l0) });
        dma.out_color_param5_ch(tx)
            .write(|w| unsafe { w.out_color_param_l1_ch().bits(l1) });
        // Input select 3 = 3-byte/pixel (YUV444), output select 2 = direct 3-byte output (RGB888).
        dma.out_color_convert_ch(tx).write(|w| unsafe {
            w.out_color_input_sel_ch().bits(3);
            w.out_color_3b_proc_en_ch().set_bit();
            w.out_color_output_sel_ch().bits(2)
        });
    }
}

pub(crate) fn writeback<T>(buffer: &[T]) {
    let (address, size) = (buffer.as_ptr() as usize, size_of_val(buffer));
    if region_needs_cache_op(address, size) {
        unsafe { cache_writeback_addr(address as u32, size as u32) };
    }
}

/// # Safety
///
/// The buffer must cover whole cache lines of its memory region, so that the invalidation drops
/// no other data.
pub(crate) unsafe fn invalidate<T>(buffer: &[T]) {
    let (address, size) = (buffer.as_ptr() as usize, size_of_val(buffer));
    if region_needs_cache_op(address, size) {
        unsafe { cache_invalidate_addr(address as u32, size as u32) };
    }
}
