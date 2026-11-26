use super::*;

/// DMA transmit buffer
///
/// This is a contiguous buffer linked together by DMA descriptors of length
/// 4095 at most. It can only be used for transmitting data to a peripheral's
/// FIFO. See [ScopedDmaRxBuf] for receiving data.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(crate) struct ScopedDmaTxBuf<'a> {
    descriptors: DescriptorSet<'a>,
    buffer: DmaAlignedMut<'a, [u8]>,
    alignment: BurstAlignment,
    burst_align: Option<BurstSize>,
}

impl<'a> ScopedDmaTxBuf<'a> {
    /// Creates a new [ScopedDmaTxBuf] from some descriptors and a buffer.
    pub fn new(
        descriptors: DmaAlignedMut<'a, [DmaDescriptor]>,
        buffer: DmaAlignedMut<'a, [u8]>,
    ) -> Result<Self, DmaBufError> {
        Self::new_with_alignment(descriptors, buffer, BurstAlignment::NATURAL)
    }

    /// Creates a new [ScopedDmaTxBuf] that guarantees an alignment of at least `min`.
    pub fn new_with_min_burst(
        descriptors: DmaAlignedMut<'a, [DmaDescriptor]>,
        buffer: DmaAlignedMut<'a, [u8]>,
        min: BurstSize,
    ) -> Result<Self, DmaBufError> {
        Self::new_with_alignment(descriptors, buffer, BurstAlignment(Some(min)))
    }

    /// Creates a new [ScopedDmaTxBuf] with the given alignment rules.
    ///
    /// There must be enough descriptors for the provided buffer.
    /// Depending on alignment requirements, each descriptor can handle at most
    /// 4095 bytes worth of buffer.
    ///
    /// Both the descriptors and buffer must be in DMA-capable memory.
    /// Only DRAM is supported for descriptors.
    fn new_with_alignment(
        descriptors: DmaAlignedMut<'a, [DmaDescriptor]>,
        buffer: DmaAlignedMut<'a, [u8]>,
        alignment: BurstAlignment,
    ) -> Result<Self, DmaBufError> {
        let mut buf = Self {
            descriptors: DescriptorSet::new(descriptors)?,
            buffer,
            alignment,
            burst_align: None,
        };

        let capacity = buf.capacity();
        buf.set_length_fallible(capacity)?;

        let max_chunk_size = alignment.max_chunk_size_for(&buf.buffer, TransferDirection::Out);
        buf.descriptors
            .link_with_buffer(&mut buf.buffer, max_chunk_size)?;

        Ok(buf)
    }

    /// Consumes the buf, returning the descriptors and buffer.
    pub fn split(self) -> (DmaAlignedMut<'a, [DmaDescriptor]>, DmaAlignedMut<'a, [u8]>) {
        (self.descriptors.descriptors, self.buffer)
    }

    /// Returns the size of the underlying buffer.
    pub fn capacity(&self) -> usize {
        self.buffer.len()
    }

    /// Returns the number of bytes that would be transmitted by this buf.
    #[allow(clippy::len_without_is_empty)]
    pub fn len(&self) -> usize {
        self.descriptors
            .linked_iter()
            .map(|d| d.len())
            .sum::<usize>()
    }

    fn set_length_fallible(&mut self, len: usize) -> Result<(), DmaBufError> {
        if len > self.capacity() {
            return Err(DmaBufError::BufferTooSmall);
        }
        let alignment = self.alignment;
        let data = &self.buffer[..len];
        alignment.ensure_buffer_compatible(data, TransferDirection::Out)?;
        self.burst_align = alignment.guarantee(data.as_ptr() as usize, len, TransferDirection::Out);

        let max_chunk_size = alignment.max_chunk_size_for(&self.buffer, TransferDirection::Out);
        self.descriptors.set_tx_length(len, max_chunk_size)?;

        // This only needs to be done once (after every significant length change) as
        // Self::prepare sets Preparation::auto_write_back to false.
        for desc in self.descriptors.linked_iter_mut() {
            // In non-circular mode, we only set `suc_eof` for the last descriptor to signal
            // the end of the transfer.
            desc.reset_for_tx(desc.next.is_null());
        }

        Ok(())
    }

    /// Resets the descriptors to only transmit `len` amount of bytes from this
    /// buf.
    ///
    /// The number of bytes in data must be less than or equal to the buffer
    /// size.
    pub fn set_length(&mut self, len: usize) {
        unwrap!(self.set_length_fallible(len))
    }

    /// Fills the TX buffer with the bytes provided in `data` and reset the
    /// descriptors to only cover the filled section.
    ///
    /// The number of bytes in data must be less than or equal to the buffer
    /// size.
    pub fn fill(&mut self, data: &[u8]) {
        self.set_length(data.len());
        self.as_mut_slice()[..data.len()].copy_from_slice(data);
    }

    /// Returns the buf as a mutable slice that can be written.
    pub fn as_mut_slice(&mut self) -> &mut [u8] {
        &mut self.buffer
    }

    /// Returns the buf as a slice that can be read.
    pub fn as_slice(&self) -> &[u8] {
        &self.buffer
    }
}

unsafe impl<'a> DmaTxBuffer for ScopedDmaTxBuf<'a> {
    type View = BufView<ScopedDmaTxBuf<'a>>;
    type Final = ScopedDmaTxBuf<'a>;

    fn prepare(&mut self) -> Preparation {
        #[cfg(soc_internal_memory_cached)]
        self.descriptors.descriptors.writeback();

        #[cfg(dma_can_access_psram)]
        let is_data_in_psram = !is_valid_ram_address(self.buffer.as_ptr() as usize);

        #[cfg(any(soc_internal_memory_cached, dma_can_access_psram))]
        self.buffer.writeback();

        Preparation {
            start: self.descriptors.head(),
            #[cfg(dma_can_access_psram)]
            accesses_psram: is_data_in_psram,
            burst_align: self.burst_align,
            check_owner: None,
            auto_write_back: false,
        }
    }

    fn into_view(self) -> BufView<ScopedDmaTxBuf<'a>> {
        BufView(self)
    }

    fn from_view(view: Self::View) -> Self {
        view.0
    }
}

/// DMA receive buffer
///
/// This is a contiguous buffer linked together by DMA descriptors of length
/// 4092. It can only be used for receiving data from a peripheral's FIFO.
/// See [ScopedDmaTxBuf] for transmitting data.
#[derive(Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub(crate) struct ScopedDmaRxBuf<'a> {
    descriptors: DescriptorSet<'a>,
    buffer: DmaAlignedMut<'a, [u8]>,
    alignment: BurstAlignment,
    burst_align: Option<BurstSize>,
}

impl<'a> ScopedDmaRxBuf<'a> {
    /// Creates a new [ScopedDmaRxBuf] from some descriptors and a buffer.
    pub fn new(
        descriptors: DmaAlignedMut<'a, [DmaDescriptor]>,
        buffer: DmaAlignedMut<'a, [u8]>,
    ) -> Result<Self, DmaBufError> {
        Self::new_with_alignment(descriptors, buffer, BurstAlignment::NATURAL)
    }

    /// Creates a new [ScopedDmaRxBuf] that guarantees an alignment of at least `min`.
    pub fn new_with_min_burst(
        descriptors: DmaAlignedMut<'a, [DmaDescriptor]>,
        buffer: DmaAlignedMut<'a, [u8]>,
        min: BurstSize,
    ) -> Result<Self, DmaBufError> {
        Self::new_with_alignment(descriptors, buffer, BurstAlignment(Some(min)))
    }

    /// Creates a new [ScopedDmaRxBuf] with the given alignment rules.
    ///
    /// There must be enough descriptors for the provided buffer.
    /// Depending on alignment requirements, each descriptor can handle at most
    /// 4092 bytes worth of buffer.
    ///
    /// Both the descriptors and buffer must be in DMA-capable memory.
    /// Only DRAM is supported for descriptors.
    fn new_with_alignment(
        descriptors: DmaAlignedMut<'a, [DmaDescriptor]>,
        buffer: DmaAlignedMut<'a, [u8]>,
        alignment: BurstAlignment,
    ) -> Result<Self, DmaBufError> {
        let mut buf = Self {
            descriptors: DescriptorSet::new(descriptors)?,
            buffer,
            alignment,
            burst_align: None,
        };

        let capacity = buf.capacity();
        buf.set_length_fallible(capacity)?;

        let max_chunk_size = alignment.max_chunk_size_for(&buf.buffer, TransferDirection::In);
        buf.descriptors
            .link_with_buffer(&mut buf.buffer, max_chunk_size)?;

        Ok(buf)
    }

    /// Consumes the buf, returning the descriptors and buffer.
    pub fn split(self) -> (DmaAlignedMut<'a, [DmaDescriptor]>, DmaAlignedMut<'a, [u8]>) {
        (self.descriptors.descriptors, self.buffer)
    }

    /// Returns the size of the underlying buffer.
    pub fn capacity(&self) -> usize {
        self.buffer.len()
    }

    /// Returns the maximum number of bytes that this buf has been configured to
    /// receive.
    #[allow(clippy::len_without_is_empty)]
    pub fn len(&self) -> usize {
        self.descriptors
            .linked_iter()
            .map(|d| d.size())
            .sum::<usize>()
    }

    fn set_length_fallible(&mut self, len: usize) -> Result<(), DmaBufError> {
        if len > self.capacity() {
            return Err(DmaBufError::BufferTooSmall);
        }
        let alignment = self.alignment;
        let data = &self.buffer[..len];
        alignment.ensure_buffer_compatible(data, TransferDirection::In)?;

        let max_chunk_size = alignment.max_chunk_size_for(data, TransferDirection::In);
        let burst_align = alignment.guarantee(
            data.as_ptr() as usize,
            rx_descriptor_sizes(len, max_chunk_size),
            TransferDirection::In,
        );

        self.descriptors.set_rx_length(len, max_chunk_size)?;
        self.burst_align = burst_align;

        Ok(())
    }

    /// Resets the descriptors to only receive `len` amount of bytes into this
    /// buf.
    ///
    /// The number of bytes in data must be less than or equal to the buffer
    /// size.
    pub fn set_length(&mut self, len: usize) {
        unwrap!(self.set_length_fallible(len));
    }

    /// Returns the entire underlying buffer as a slice that can be read.
    pub fn as_slice(&self) -> &[u8] {
        &self.buffer
    }

    /// Returns the entire underlying buffer as a slice that can be written.
    pub fn as_mut_slice(&mut self) -> &mut [u8] {
        &mut self.buffer
    }

    /// Returns the number of bytes that was received by this buf.
    pub fn number_of_received_bytes(&self) -> usize {
        self.sync_received_from_dma();
        self.descriptors
            .linked_iter()
            .map(|d| d.len())
            .sum::<usize>()
    }

    /// Reads the received data into the provided `buf`.
    ///
    /// If `buf.len()` is less than the amount of received data then only the
    /// first `buf.len()` bytes of received data is written into `buf`.
    ///
    /// Returns the number of bytes written to `buf`.
    pub fn read_received_data(&self, mut buf: &mut [u8]) -> usize {
        // Note that due to an ESP32 quirk, the last received descriptor may not get
        // updated.
        let capacity = buf.len();
        for chunk in self.received_data() {
            if buf.is_empty() {
                break;
            }
            let to_fill;
            (to_fill, buf) = buf.split_at_mut(chunk.len());
            to_fill.copy_from_slice(chunk);
        }

        capacity - buf.len()
    }

    /// Returns the received data as an iterator of slices.
    pub fn received_data(&self) -> impl Iterator<Item = &[u8]> {
        self.sync_received_from_dma();
        self.descriptors.linked_iter().map(|desc| {
            // SAFETY: We set up the descriptor to point to a subslice of the buffer, and
            // here we are only recreating that slice with a perhaps shorter length.
            // We are also not accessing `self.buffer` while this slice is alive, so we
            // are not violating any aliasing rules.
            unsafe { core::slice::from_raw_parts(desc.buffer.cast_const(), desc.len()) }
        })
    }

    /// Reads DMA-written RX data from memory on cached SoCs.
    fn sync_received_from_dma(&self) {
        #[cfg(any(soc_internal_memory_cached, dma_can_access_psram))]
        {
            let descriptors = &*self.descriptors.descriptors;
            unsafe {
                crate::soc::cache_invalidate_addr(
                    descriptors.as_ptr() as u32,
                    core::mem::size_of_val(descriptors) as u32,
                );
            }
            for desc in self.descriptors.linked_iter() {
                let len = desc.len();
                if len > 0 {
                    unsafe {
                        crate::soc::cache_invalidate_addr(desc.buffer as u32, len as u32);
                    }
                }
            }
        }
    }
}

unsafe impl<'a> DmaRxBuffer for ScopedDmaRxBuf<'a> {
    type View = BufView<ScopedDmaRxBuf<'a>>;
    type Final = ScopedDmaRxBuf<'a>;

    fn prepare(&mut self) -> Preparation {
        for desc in self.descriptors.linked_iter_mut() {
            desc.reset_for_rx();
        }

        #[cfg(soc_internal_memory_cached)]
        self.descriptors.descriptors.writeback();

        #[cfg(dma_can_access_psram)]
        let is_data_in_psram = !is_valid_ram_address(self.buffer.as_ptr() as usize);

        #[cfg(any(soc_internal_memory_cached, dma_can_access_psram))]
        self.buffer.invalidate();

        Preparation {
            start: self.descriptors.head(),
            #[cfg(dma_can_access_psram)]
            accesses_psram: is_data_in_psram,
            burst_align: self.burst_align,
            check_owner: None,
            auto_write_back: true,
        }
    }

    fn into_view(self) -> BufView<Self> {
        BufView(self)
    }

    fn from_view(view: Self::View) -> Self {
        view.0
    }
}
