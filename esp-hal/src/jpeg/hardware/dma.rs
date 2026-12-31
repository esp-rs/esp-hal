use core::ptr;

use crate::{
    dma::aligned::region_dma_alignment,
    soc::{is_slice_in_dram, is_slice_in_psram},
};

const DMA_FIELD_BITS: u32 = 14;
const DMA_FIELD_MASK: u32 = (1 << DMA_FIELD_BITS) - 1;
pub(in crate::jpeg) const MAX_DIMENSION: u16 = DMA_FIELD_MASK as u16;
pub(in crate::jpeg) const MAX_LINEAR_SIZE: usize = (1 << (2 * DMA_FIELD_BITS)) - 1;
const DMA_OWNED: u32 = 1 << 31;
const MODE_2D: u32 = 1 << 29;
const MULTIPLE_BLOCKS: u32 = 1 << 28;
const RX_BUFFER_ALIGNMENT: usize = 4;

pub(in crate::jpeg) fn is_dma_buffer(buffer: &[u8]) -> bool {
    is_slice_in_dram(buffer) || is_slice_in_psram(buffer)
}

pub(in crate::jpeg) fn output_alignment(output: &[u8]) -> Option<usize> {
    let address = output.as_ptr() as usize;
    let alignment = region_dma_alignment(address)?.max(RX_BUFFER_ALIGNMENT);
    (is_dma_buffer(output) && address.is_multiple_of(alignment)).then_some(alignment)
}

#[derive(Clone, Copy)]
pub(in crate::jpeg) enum PixelPacking {
    Bits8  = 1,
    Bits12 = 2,
    Bits16 = 3,
    Bits24 = 4,
}

impl PixelPacking {
    pub(in crate::jpeg) fn byte_len(self, pixels: usize) -> usize {
        match self {
            Self::Bits8 => pixels,
            Self::Bits12 => pixels + pixels / 2,
            Self::Bits16 => pixels * 2,
            Self::Bits24 => pixels * 3,
        }
    }
}

// RX writes back the descriptor. Keep it on its own cache line on a cached stack.
#[cfg_attr(soc_internal_memory_cached, repr(C, align(128)))]
#[cfg_attr(not(soc_internal_memory_cached), repr(C, align(64)))]
pub(in crate::jpeg) struct Descriptor([u32; 6]);

impl Descriptor {
    pub(in crate::jpeg) fn image(
        address: u32,
        (width, height): (u16, u16),
        (block_width, block_height): (u32, u16),
        packing: PixelPacking,
    ) -> Self {
        Self([
            DMA_OWNED | MODE_2D | (block_width << DMA_FIELD_BITS) | u32::from(block_height),
            ((packing as u32) << 28) | (u32::from(width) << DMA_FIELD_BITS) | u32::from(height),
            MULTIPLE_BLOCKS,
            address,
            0,
            0,
        ])
    }

    pub(in crate::jpeg) fn linear_rx(address: u32, capacity: usize) -> Self {
        let capacity = capacity as u32;
        Self([
            DMA_OWNED | (capacity & DMA_FIELD_MASK),
            capacity >> DMA_FIELD_BITS,
            0,
            address,
            0,
            0,
        ])
    }

    pub(in crate::jpeg) fn linear_tx(address: u32, length: usize) -> Self {
        let length = length as u32;
        let low = length & DMA_FIELD_MASK;
        let high = length >> DMA_FIELD_BITS;
        Self([
            DMA_OWNED | (low << DMA_FIELD_BITS) | low,
            ((PixelPacking::Bits8 as u32) << 28) | (high << DMA_FIELD_BITS) | high,
            0,
            address,
            0,
            0,
        ])
    }

    pub(in crate::jpeg) fn received_len(&self) -> usize {
        // SAFETY: DMA has stopped and the descriptor was invalidated.
        let word0 = unsafe { ptr::read_volatile(&raw const self.0[0]) };
        let word1 = unsafe { ptr::read_volatile(&raw const self.0[1]) };
        let low = (word0 >> DMA_FIELD_BITS) & DMA_FIELD_MASK;
        let high = (word1 >> DMA_FIELD_BITS) & DMA_FIELD_MASK;
        (low | (high << DMA_FIELD_BITS)) as usize
    }
}
