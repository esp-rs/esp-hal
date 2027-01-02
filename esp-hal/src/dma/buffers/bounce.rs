use super::*;
use crate::{dma::aligned::DmaAlignedMut, soc::is_slice_in_dram};

/// DMA ping-pong bounce transmit buffer.
///
/// Splits an internal-RAM buffer into two equal halves and links them in a
/// closed circular descriptor chain. Sets `suc_eof` on the final descriptor of
/// each half and selects [`OutEofMode::MemoryRead`], so
/// [`DmaTxInterrupt::Eof`](crate::dma::DmaTxInterrupt::Eof) fires each time the
/// DMA engine finishes reading one half from memory.
///
/// While the DMA engine transmits one half to a peripheral FIFO, software
/// refills the other half with [`DmaBounceBufView::refill_with`] or
/// [`DmaBounceBufView::refill`].
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DmaBounceBuf {
    descriptors: DmaAlignedMut<'static, [DmaDescriptor]>,
    buffer: DmaAlignedMut<'static, [u8]>,
    burst_align: Option<BurstSize>,
}

impl DmaBounceBuf {
    /// Creates a new [`DmaBounceBuf`] from `descriptors` and `buffer`.
    ///
    /// Divides `buffer` into two equal halves in internal DRAM. Each half must
    /// satisfy the memory region's DMA alignment.
    ///
    /// # Errors
    ///
    /// - [`DmaBufError::BufferTooSmall`] when `buffer.len() < 2`.
    /// - [`DmaBufError::InvalidAlignment`] when `buffer.len()` is odd, or when the buffer address
    ///   or half length does not satisfy DMA alignment.
    /// - [`DmaBufError::UnsupportedMemoryRegion`] when `descriptors` or `buffer` is outside
    ///   internal DRAM.
    /// - [`DmaBufError::InsufficientDescriptors`] when `descriptors` cannot cover both halves.
    pub fn new(
        descriptors: DmaAlignedMut<'static, [DmaDescriptor]>,
        buffer: DmaAlignedMut<'static, [u8]>,
    ) -> Result<Self, DmaBufError> {
        Self::new_inner(descriptors, buffer, None)
    }

    /// Creates a new [`DmaBounceBuf`] that guarantees a burst alignment of at
    /// least `min` for both halves.
    ///
    /// # Errors
    ///
    /// - [`DmaBufError::BufferTooSmall`] when `buffer.len() < 2`.
    /// - [`DmaBufError::InvalidAlignment`] when `buffer.len()` is odd, or when the buffer address
    ///   or half length does not satisfy the region and burst alignment.
    /// - [`DmaBufError::UnsupportedMemoryRegion`] when `descriptors` or `buffer` is outside
    ///   internal DRAM.
    /// - [`DmaBufError::InsufficientDescriptors`] when `descriptors` cannot cover both halves.
    pub fn new_with_min_burst(
        descriptors: DmaAlignedMut<'static, [DmaDescriptor]>,
        buffer: DmaAlignedMut<'static, [u8]>,
        min: BurstSize,
    ) -> Result<Self, DmaBufError> {
        Self::new_inner(descriptors, buffer, Some(min))
    }

    fn new_inner(
        mut descriptors: DmaAlignedMut<'static, [DmaDescriptor]>,
        mut buffer: DmaAlignedMut<'static, [u8]>,
        min_burst: Option<BurstSize>,
    ) -> Result<Self, DmaBufError> {
        if buffer.len() < 2 {
            return Err(DmaBufError::BufferTooSmall);
        }
        if !buffer.len().is_multiple_of(2) {
            return Err(DmaAlignmentError::Size.into());
        }
        if !is_slice_in_dram(&descriptors) || !is_slice_in_dram(&buffer) {
            return Err(DmaBufError::UnsupportedMemoryRegion);
        }

        let half_len = buffer.len() / 2;
        let addr = buffer.as_ptr() as usize;

        // Each half must individually satisfy its memory region's DMA alignment
        // (for example, a cache line on cached internal SRAM) so cache
        // maintenance on one half never overlaps the other.
        let region_align = crate::dma::aligned::region_dma_alignment(addr)
            .ok_or(DmaBufError::UnsupportedMemoryRegion)?;
        let required_align =
            core::cmp::max(region_align, BurstAlignment(min_burst).min_dram_alignment());
        if !addr.is_multiple_of(required_align) {
            return Err(DmaAlignmentError::Address.into());
        }
        if !half_len.is_multiple_of(required_align) {
            return Err(DmaAlignmentError::Size.into());
        }

        let chunk_size = max_compatible_chunk_size(min_burst);
        let chunks_per_half = crate::dma::descriptor_count(half_len, chunk_size);
        let used_descriptors = 2 * chunks_per_half;
        if descriptors.len() < used_descriptors {
            return Err(DmaBufError::InsufficientDescriptors);
        }

        let (half0, half1) = buffer.split_at_mut(half_len);
        let ring = &mut descriptors[..used_descriptors];
        let (descs0, descs1) = ring.split_at_mut(chunks_per_half);
        for (descs, half) in [(descs0, half0), (descs1, half1)] {
            for (i, (desc, chunk)) in descs
                .iter_mut()
                .zip(half.chunks_mut(chunk_size))
                .enumerate()
            {
                desc.buffer = chunk.as_mut_ptr();
                desc.set_size(chunk.len());
                desc.set_length(chunk.len());
                desc.set_suc_eof(i == chunks_per_half - 1);
                desc.set_owner(Owner::Dma);
            }
        }

        let base = ring.as_mut_ptr();
        for (i, desc) in ring.iter_mut().enumerate() {
            desc.next = base.wrapping_add((i + 1) % used_descriptors);
        }

        let burst_align =
            BurstAlignment(min_burst).guarantee(addr | half_len, half_len, TransferDirection::Out);

        Ok(Self {
            descriptors,
            buffer,
            burst_align,
        })
    }

    /// Consumes the buffer and returns the underlying descriptors and backing
    /// buffer.
    pub fn split(
        self,
    ) -> (
        DmaAlignedMut<'static, [DmaDescriptor]>,
        DmaAlignedMut<'static, [u8]>,
    ) {
        (self.descriptors, self.buffer)
    }

    /// Returns the total byte capacity across both halves.
    pub fn capacity(&self) -> usize {
        self.buffer.len()
    }

    /// Returns the byte length of each bounce half (`capacity() / 2`).
    pub fn bounce_size(&self) -> usize {
        self.buffer.len() / 2
    }

    /// Returns shared slices for both bounce halves.
    pub fn halves(&self) -> (&[u8], &[u8]) {
        self.buffer.split_at(self.bounce_size())
    }

    /// Returns mutable slices for both bounce halves.
    pub fn halves_mut(&mut self) -> (&mut [u8], &mut [u8]) {
        let half = self.bounce_size();
        self.buffer.split_at_mut(half)
    }

    /// Fills both bounce halves in transmission order (first half, then second
    /// half) before starting or restarting a transfer.
    pub fn fill_with(&mut self, mut f: impl FnMut(&mut [u8])) {
        let (first, second) = self.halves_mut();
        f(first);
        f(second);
    }
}

unsafe impl DmaTxBuffer for DmaBounceBuf {
    type View = DmaBounceBufView;
    type Final = DmaBounceBuf;

    fn prepare(&mut self) -> Preparation {
        #[cfg(soc_internal_memory_cached)]
        {
            self.descriptors.writeback();
            self.buffer.writeback();
        }

        Preparation {
            start: self.descriptors.as_mut_ptr(),
            #[cfg(dma_can_access_psram)]
            accesses_psram: false,
            burst_align: self.burst_align,
            // The descriptors loop continuously without software resetting the
            // owner bit, so the DMA must not check it.
            check_owner: Some(false),
            auto_write_back: false,
        }
    }

    fn out_eof_mode(&self) -> OutEofMode {
        OutEofMode::MemoryRead
    }

    fn into_view(self) -> Self::View {
        DmaBounceBufView {
            buf: self,
            second_half: false,
            bounces: 0,
        }
    }

    fn from_view(view: Self::View) -> Self::Final {
        view.buf
    }
}

/// View into an active [`DmaBounceBuf`] transfer.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DmaBounceBufView {
    buf: DmaBounceBuf,
    /// Tracks which half (`false` = first, `true` = second) completed most
    /// recently and must be refilled on the next [`Self::refill_with`] call.
    second_half: bool,
    /// Counts halves refilled since the transfer started or since the last
    /// [`Self::take_bounces`] call.
    bounces: usize,
}

impl DmaBounceBufView {
    /// Returns the byte length of each bounce half.
    pub fn bounce_size(&self) -> usize {
        self.buf.bounce_size()
    }

    /// Returns the number of halves refilled since the transfer started or
    /// since the last [`Self::take_bounces`] call.
    pub fn bounces(&self) -> usize {
        self.bounces
    }

    /// Returns the number of halves refilled since the last call or transfer
    /// start, and resets the counter to `0` without disturbing half tracking.
    pub fn take_bounces(&mut self) -> usize {
        core::mem::replace(&mut self.bounces, 0)
    }

    /// Refills the bounce half that the DMA engine most recently finished
    /// reading.
    ///
    /// Call this once on each
    /// [`DmaTxInterrupt::Eof`](crate::dma::DmaTxInterrupt::Eof) while the DMA
    /// engine transmits the opposite half.
    pub fn refill_with(&mut self, f: impl FnOnce(&mut [u8])) {
        let half_len = self.buf.buffer.len() / 2;
        let half = if self.second_half {
            &mut self.buf.buffer[half_len..]
        } else {
            &mut self.buf.buffer[..half_len]
        };
        f(half);
        #[cfg(soc_internal_memory_cached)]
        super::cache_writeback(half);
        self.second_half = !self.second_half;
        self.bounces = self.bounces.wrapping_add(1);
    }

    /// Copies `data` into the bounce half that the DMA engine most recently
    /// finished reading.
    ///
    /// # Panics
    ///
    /// Panics if `data.len() != self.bounce_size()`.
    pub fn refill(&mut self, data: &[u8]) {
        self.refill_with(|half| half.copy_from_slice(data));
    }
}
