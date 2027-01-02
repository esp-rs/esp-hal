#[embedded_test::tests(default_timeout = 3)]
mod tests {
    const BUFFER_SIZE: usize = 4096;
    const CHUNK_SIZE: usize = 1024;

    // defmt::* is load-bearing, it ensures that the assert in dma_buffers! is not
    // using defmt's non-const assert. Doing so would result in a compile error.
    #[allow(unused_imports)]
    use defmt::*;
    use esp_hal::{
        dma::{
            BurstSize,
            DmaAlignmentError,
            DmaBounceBuf,
            DmaBufError,
            DmaDescriptor,
            DmaRxBuf,
            DmaRxBuffer,
            DmaRxStreamBuf,
            DmaRxStreamBufView,
            DmaTxBuffer,
            DmaTxStreamBuf,
            DmaTxStreamBufView,
            OutEofMode,
            Owner,
            max_compatible_chunk_size,
        },
        dma_rx_buffer,
        dma_tx_buffer,
    };

    use crate::dma_pool::dma_buffer;

    fn chunk_size(descriptors: &[DmaDescriptor]) -> usize {
        descriptors[0].size()
    }

    fn simulate_dma_rx_fill(
        descriptors: &mut [DmaDescriptor],
        buffer: &mut [u8],
        descriptor_index: usize,
        data: &[u8],
        eof: bool,
    ) {
        let chunk = chunk_size(descriptors);
        let offset = descriptor_index * chunk;
        buffer[offset..offset + data.len()].copy_from_slice(data);
        descriptors[descriptor_index].set_length(data.len());
        descriptors[descriptor_index].set_suc_eof(eof);
        descriptors[descriptor_index].set_owner(Owner::Cpu);
    }

    fn with_rx_stream_buffer(f: impl FnOnce(DmaRxStreamBuf)) {
        let (buffer, descriptors) = dma_buffer(BUFFER_SIZE, CHUNK_SIZE);
        f(DmaRxStreamBuf::new(descriptors, buffer).unwrap())
    }
    fn with_tx_stream_buffer(f: impl FnOnce(DmaTxStreamBuf)) {
        let (buffer, descriptors) = dma_buffer(BUFFER_SIZE, CHUNK_SIZE);
        f(DmaTxStreamBuf::new(descriptors, buffer).unwrap())
    }

    fn with_rx_view(initial_data: &[u8], eof: bool, f: impl FnOnce(DmaRxStreamBufView)) {
        with_rx_stream_buffer(|mut buf| {
            buf.prepare();
            let (mut descriptors, mut buffer) = buf.split();
            if !initial_data.is_empty() {
                simulate_dma_rx_fill(&mut descriptors, &mut buffer, 0, initial_data, eof);
                #[cfg(any(soc_internal_memory_cached, dma_can_access_psram))]
                {
                    buffer.writeback();
                    descriptors.writeback();
                }
            }
            let buf = DmaRxStreamBuf::new(descriptors, buffer).unwrap();
            f(buf.into_view());
        })
    }

    fn with_rx_view_multi<F>(fills: &[(&[u8], bool)], f: F)
    where
        F: FnOnce(DmaRxStreamBufView),
    {
        with_rx_stream_buffer(|mut buf| {
            buf.prepare();
            let (mut descriptors, mut buffer) = buf.split();
            for (index, (data, eof)) in fills.iter().enumerate() {
                simulate_dma_rx_fill(&mut descriptors, &mut buffer, index, data, *eof);
            }
            #[cfg(any(soc_internal_memory_cached, dma_can_access_psram))]
            {
                buffer.writeback();
                descriptors.writeback();
            }
            let buf = DmaRxStreamBuf::new(descriptors, buffer).unwrap();
            f(buf.into_view());
        })
    }

    fn with_tx_view(all_cpu_owned: bool, f: impl FnOnce(DmaTxStreamBufView)) {
        with_rx_stream_buffer(|mut buf| {
            buf.prepare();
            let (mut descriptors, buffer) = buf.split();
            if all_cpu_owned {
                for desc in descriptors.iter_mut() {
                    desc.set_owner(Owner::Cpu);
                    desc.set_length(0);
                }
                #[cfg(any(soc_internal_memory_cached, dma_can_access_psram))]
                descriptors.writeback();
            }
            let mut buf = DmaTxStreamBuf::new(descriptors, buffer).unwrap();
            buf.push(&[]);
            f(buf.into_view());
        })
    }

    #[init]
    fn init() {
        // Ensures that watchdogs are disabled
        let peripherals = esp_hal::init(Default::default());
        hil_test::init_logger!(peripherals);
    }

    #[test]
    #[should_panic]
    fn test_dma_rx_buf_min_burst_set_length_keeps_alignment() {
        let (buffer, descriptors) =
            dma_buffer(256, max_compatible_chunk_size(Some(BurstSize::Size64)));
        let mut buf = DmaRxBuf::new_with_min_burst(descriptors, buffer, BurstSize::Size64).unwrap();
        buf.set_length(200);
    }

    #[test]
    fn test_dma_buf_macro_burst_alignment() {
        // A buffer from the macro is aligned to the minimum burst, and guarantees it.
        let mut rx_buf = dma_rx_buffer!(256, burst = Size64).unwrap();
        core::assert!((rx_buf.as_slice().as_ptr() as usize).is_multiple_of(64));
        core::assert_eq!(rx_buf.prepare().burst_align, Some(BurstSize::Size64));

        // Transmit buffers need no aligned length.
        let mut tx_buf = dma_tx_buffer!(200, burst = Size64).unwrap();
        core::assert!((tx_buf.as_slice().as_ptr() as usize).is_multiple_of(64));
        core::assert_eq!(tx_buf.prepare().burst_align, Some(BurstSize::Size64));
    }

    #[test]
    fn test_dma_rx_buf_min_burst_rejects_unaligned_length() {
        let (buffer, descriptors) =
            dma_buffer(200, max_compatible_chunk_size(Some(BurstSize::Size64)));
        match DmaRxBuf::new_with_min_burst(descriptors, buffer, BurstSize::Size64) {
            Err(DmaBufError::InvalidAlignment(DmaAlignmentError::Size)) => (),
            _ => core::panic!("expected InvalidAlignment(Size)"),
        }
    }

    // Without a minimum burst, a receive length that is not a multiple of 4 guarantees no burst
    // alignment. The ESP32 needs word-aligned receive buffers.
    #[test]
    #[cfg(not(esp32))]
    fn test_dma_rx_buf_unaligned_length_has_no_burst_alignment() {
        let (buffer, descriptors) = dma_buffer(255, max_compatible_chunk_size(None));
        let mut rx_buf = DmaRxBuf::new(descriptors, buffer).unwrap();
        core::assert_eq!(rx_buf.prepare().burst_align, None);
    }

    #[test]
    fn test_dma_rx_stream_buf_new() {
        with_rx_stream_buffer(|buf| {
            let (descriptors, buffer) = buf.split();
            core::assert_eq!(buffer.len(), BUFFER_SIZE);
            core::assert_eq!(descriptors.len(), BUFFER_SIZE / CHUNK_SIZE);
            core::assert!(descriptors.len() >= 4);
        })
    }

    #[test]
    fn test_dma_tx_stream_buf_new() {
        with_tx_stream_buffer(|buf| {
            let (descriptors, buffer) = buf.split();
            core::assert_eq!(buffer.len(), BUFFER_SIZE);
            core::assert_eq!(descriptors.len(), BUFFER_SIZE / CHUNK_SIZE);
            core::assert!(descriptors.len() >= 4);
        })
    }

    #[test]
    fn test_dma_rx_stream_buf_insufficient_descriptors_require_at_least_4() {
        let (buffer, descriptors) = dma_buffer(BUFFER_SIZE, CHUNK_SIZE * 2);
        match DmaRxStreamBuf::new(descriptors, buffer) {
            Err(DmaBufError::InsufficientDescriptors) => (),
            _ => core::panic!("expected InsufficientDescriptors"),
        }
    }

    fn assert_descriptors_cover_the_buffer(buf: DmaRxStreamBuf) {
        let (descriptors, buffer) = buf.split();
        let mut next = buffer.as_ptr();
        for desc in descriptors.iter() {
            hil_test::assert_eq!(desc.buffer.cast_const(), next);
            hil_test::assert!(desc.size() <= 4095);
            next = next.wrapping_add(desc.size());
        }
        hil_test::assert_eq!(next, buffer.as_ptr_range().end);
    }

    #[test]
    fn test_dma_rx_stream_buf_descriptors_cover_the_buffer() {
        // Chunk size 7 yields 6 descriptors. 40 is not a multiple of 6.
        let (buffer, descriptors) = dma_buffer(40, 7);
        hil_test::assert_eq!(descriptors.len(), 6);
        assert_descriptors_cover_the_buffer(DmaRxStreamBuf::new(descriptors, buffer).unwrap());
    }

    #[test]
    fn test_dma_rx_stream_buf_descriptors_stay_within_4095_bytes() {
        // Chunk size 4091 yields 4 descriptors. At a 4-byte alignment, putting the
        // excess on the last descriptor makes that descriptor 4100 bytes.
        let (buffer, descriptors) = dma_buffer(16364, 4091);
        hil_test::assert_eq!(descriptors.len(), 4);
        assert_descriptors_cover_the_buffer(DmaRxStreamBuf::new(descriptors, buffer).unwrap());
    }

    #[test]
    fn test_dma_tx_stream_buf_insufficient_descriptors_require_at_least_4() {
        let (buffer, descriptors) = dma_buffer(BUFFER_SIZE, CHUNK_SIZE * 2);
        match DmaTxStreamBuf::new(descriptors, buffer) {
            Err(DmaBufError::InsufficientDescriptors) => (),
            _ => core::panic!("expected InsufficientDescriptors"),
        }
    }

    #[test]
    fn test_dma_rx_stream_buf_prepare_is_idempotent() {
        with_rx_stream_buffer(|mut buf| {
            buf.prepare();
            buf.prepare();
        })
    }

    #[test]
    fn test_dma_tx_stream_buf_prepare_is_idempotent() {
        with_tx_stream_buffer(|mut buf| {
            buf.prepare();
            buf.prepare();
        })
    }

    #[test]
    fn test_dma_tx_stream_buf_push_before_transfer() {
        with_tx_stream_buffer(|mut tx_buf| {
            let first = [1u8, 2, 3, 4, 5];
            let second = [6u8, 7, 8];

            core::assert_eq!(tx_buf.push(&first), first.len());
            core::assert_eq!(tx_buf.push(&second), second.len());

            let (_, buffer) = tx_buf.split();
            core::assert_eq!(&buffer[..first.len()], &first);
            core::assert_eq!(&buffer[first.len()..first.len() + second.len()], &second);
        })
    }

    #[test]
    fn test_dma_tx_stream_buf_push_with_before_transfer() {
        with_tx_stream_buffer(|mut tx_buf| {
            let pushed = tx_buf.push_with(|buf| {
                for (index, byte) in buf.iter_mut().enumerate().take(10) {
                    *byte = index as u8;
                }
                10
            });
            core::assert_eq!(pushed, 10);

            let (_, buffer) = tx_buf.split();
            for (index, byte) in buffer[..10].iter().enumerate() {
                core::assert_eq!(*byte, index as u8);
            }
        })
    }

    #[test]
    fn test_dma_tx_stream_buf_view_unprefilled_has_no_available_space() {
        with_tx_stream_buffer(|mut buf| {
            buf.prepare();
            let mut view = buf.into_view();
            core::assert_eq!(view.available_bytes(), 0);
        })
    }

    #[test]
    fn test_dma_tx_stream_buf_view_available_bytes() {
        with_tx_view(true, |mut view| {
            core::assert_eq!(view.available_bytes(), BUFFER_SIZE);
        });
    }

    #[test]
    fn test_dma_tx_stream_buf_view_push() {
        with_tx_view(true, |mut view| {
            let data = b"hello, dma tx stream";
            let pushed = view.push(data);
            core::assert_eq!(pushed, data.len());
            core::assert_eq!(view.available_bytes(), BUFFER_SIZE - data.len());

            let buf = <DmaTxStreamBuf as DmaTxBuffer>::from_view(view);
            let (_, buffer) = buf.split();
            core::assert_eq!(&buffer[..data.len()], data);
        });
    }

    #[test]
    fn test_dma_tx_stream_buf_view_push_with() {
        with_tx_view(true, |mut view| {
            let pushed = view.push_with(|buf| {
                buf[..3].copy_from_slice(&[10, 11, 12]);
                3
            });
            core::assert_eq!(pushed, 3);
            core::assert_eq!(view.available_bytes(), BUFFER_SIZE - 3);

            let buf = <DmaTxStreamBuf as DmaTxBuffer>::from_view(view);
            let (_, buffer) = buf.split();
            core::assert_eq!(&buffer[..3], &[10, 11, 12]);
        });
    }

    #[test]
    fn test_dma_tx_stream_buf_view_push_respects_available_space() {
        with_tx_view(true, |mut view| {
            let oversized = [0u8; BUFFER_SIZE + 1];
            let pushed = view.push(&oversized);
            core::assert_eq!(pushed, BUFFER_SIZE);
            core::assert_eq!(view.available_bytes(), 0);
        });
    }

    #[test]
    fn test_dma_rx_stream_buf_view_empty() {
        with_rx_view(&[], false, |mut view| {
            core::assert_eq!(view.available_bytes(), 0);
            core::assert_eq!(view.peek(), &[] as &[u8]);
        });
    }

    #[test]
    fn test_dma_rx_stream_buf_view_peek_and_available_bytes() {
        let data = b"peek me";
        with_rx_view(data, false, |mut view| {
            core::assert_eq!(view.available_bytes(), data.len());
            core::assert_eq!(view.peek(), data);
        });
    }

    #[test]
    fn test_dma_rx_stream_buf_view_peek_until_eof() {
        let data = b"eof test";
        with_rx_view(data, true, |mut view| {
            let (slice, eof) = view.peek_until_eof();
            core::assert_eq!(slice, data);
            core::assert!(eof);
        });
    }

    #[test]
    fn test_dma_rx_stream_buf_view_pop() {
        let data = b"pop this data";
        with_rx_view(data, false, |mut view| {
            let mut out = [0u8; 32];
            let popped = view.pop(&mut out);
            core::assert_eq!(popped, data.len());
            core::assert_eq!(&out[..data.len()], data);
            core::assert_eq!(view.available_bytes(), 0);
        });
    }

    #[test]
    fn test_dma_rx_stream_buf_view_consume_partial() {
        let data = b"0123456789";
        with_rx_view(data, false, |mut view| {
            core::assert_eq!(view.peek(), data);
            core::assert_eq!(view.consume(4), 4);
            core::assert_eq!(view.available_bytes(), data.len() - 4);
            core::assert_eq!(view.peek(), &data[4..]);
        });
    }

    #[test]
    fn test_dma_rx_stream_buf_view_consume_full_descriptor() {
        let data = [0xABu8; CHUNK_SIZE];
        with_rx_view(&data, false, |mut view| {
            core::assert_eq!(view.available_bytes(), CHUNK_SIZE);
            core::assert_eq!(view.consume(CHUNK_SIZE), CHUNK_SIZE);
            core::assert_eq!(view.available_bytes(), 0);
        });
    }

    #[test]
    fn test_dma_rx_stream_buf_view_peek_multiple_descriptors() {
        const SECOND_LEN: usize = 128;
        let first = [1u8; CHUNK_SIZE];
        let second = [2u8; SECOND_LEN];
        with_rx_view_multi(&[(&first, false), (&second, false)], |mut view| {
            core::assert_eq!(view.available_bytes(), CHUNK_SIZE + SECOND_LEN);
            let peeked = view.peek();
            core::assert_eq!(peeked.len(), CHUNK_SIZE + SECOND_LEN);
            core::assert_eq!(&peeked[..CHUNK_SIZE], &first);
            core::assert_eq!(&peeked[CHUNK_SIZE..], &second);
        });
    }

    #[test]
    fn test_dma_rx_stream_buf_view_pop_multiple_descriptors() {
        const SECOND_LEN: usize = 64;
        let first = [3u8; CHUNK_SIZE];
        let second = [4u8; SECOND_LEN];
        with_rx_view_multi(&[(&first, false), (&second, false)], |mut view| {
            let mut out = [0u8; CHUNK_SIZE + SECOND_LEN];
            let popped = view.pop(&mut out);
            core::assert_eq!(popped, CHUNK_SIZE + SECOND_LEN);
            core::assert_eq!(&out[..CHUNK_SIZE], &first);
            core::assert_eq!(&out[CHUNK_SIZE..], &second);
        });
    }

    #[test]
    fn test_dma_rx_stream_buf_view_consume_partial_last_descriptor() {
        const LAST_LEN: usize = 100;
        let chunks: [[u8; CHUNK_SIZE]; 4] =
            core::array::from_fn(|c| core::array::from_fn(|i| ((c * CHUNK_SIZE + i) % 251) as u8));
        let fills = [
            (chunks[0].as_slice(), false),
            (chunks[1].as_slice(), false),
            (chunks[2].as_slice(), false),
            (&chunks[3][..LAST_LEN], false),
        ];
        with_rx_view_multi(&fills, |mut view| {
            core::assert_eq!(view.consume(3 * CHUNK_SIZE + 4), 3 * CHUNK_SIZE + 4);
            core::assert_eq!(view.available_bytes(), LAST_LEN - 4);
            core::assert_eq!(view.peek(), &chunks[3][4..LAST_LEN]);
        });
    }

    #[test]
    fn test_dma_rx_stream_buf_from_view() {
        with_rx_view(b"round trip", false, |view| {
            let buf = <DmaRxStreamBuf as DmaRxBuffer>::from_view(view);
            let (descriptors, buffer) = buf.split();
            core::assert_eq!(buffer.len(), BUFFER_SIZE);
            core::assert_eq!(descriptors.len(), BUFFER_SIZE / CHUNK_SIZE);
        });
    }

    #[test]
    fn test_dma_tx_stream_buf_from_view() {
        with_tx_view(true, |view| {
            let buf = <DmaTxStreamBuf as DmaTxBuffer>::from_view(view);
            let (descriptors, buffer) = buf.split();
            core::assert_eq!(buffer.len(), BUFFER_SIZE);
            core::assert_eq!(descriptors.len(), BUFFER_SIZE / CHUNK_SIZE);
        });
    }

    #[test]
    fn test_dma_tx_stream_buf_initial() {
        with_tx_view(false, |mut view| {
            // initially all descriptors are owned by the DMA, so no space should be available
            core::assert_eq!(view.available_bytes(), 0);

            let buf = <DmaTxStreamBuf as DmaTxBuffer>::from_view(view);
            let (mut descriptors, buffer) = buf.split();

            // DMA processed first descriptor, now it should be owned by CPU
            descriptors[0].set_owner(Owner::Cpu);
            #[cfg(any(soc_internal_memory_cached, dma_can_access_psram))]
            descriptors.writeback();

            let buf = DmaTxStreamBuf::new(descriptors, buffer).unwrap();
            let mut view = buf.into_view();

            // the first descriptor is now owned by CPU, so its chunk should be available for
            // writing
            core::assert_eq!(view.available_bytes(), CHUNK_SIZE);

            // we can push more data
            core::assert_eq!(view.push(&[0u8; CHUNK_SIZE]), CHUNK_SIZE);

            // and after pushing, the available space should be reduced accordingly
            core::assert_eq!(view.available_bytes(), 0);
        });
    }

    #[test]
    fn test_dma_tx_stream_buf_prefill() {
        with_tx_stream_buffer(|mut buf| {
            buf.push(&[0xffu8; CHUNK_SIZE * 2]);

            buf.prepare();

            let (descriptors, _buffer) = buf.split();
            core::assert!(matches!(descriptors[0].owner(), Owner::Dma));
            core::assert!(matches!(descriptors[1].owner(), Owner::Dma));
            // Unused descriptors stay CPU-owned so they can be filled before DMA sees them.
            core::assert!(matches!(descriptors[2].owner(), Owner::Cpu));
            core::assert!(matches!(descriptors[3].owner(), Owner::Cpu));
        })
    }

    #[test]
    fn test_dma_tx_stream_buf_partial_prefill_continues_from_remainder() {
        with_tx_stream_buffer(|mut buf| {
            const PREFILL: usize = CHUNK_SIZE * 2 + 128;
            buf.push_with(|buffer| {
                buffer[..PREFILL].fill(1);
                PREFILL
            });
            buf.prepare();

            let mut view = buf.into_view();
            let expected = BUFFER_SIZE - PREFILL;
            core::assert_eq!(view.available_bytes(), expected);

            let pushed = view.push_with(|slice| {
                slice.fill(2);
                slice.len()
            });
            core::assert_eq!(pushed, expected);
            core::assert_ne!(pushed, CHUNK_SIZE);
            core::assert_eq!(view.available_bytes(), 0);

            let buf = <DmaTxStreamBuf as DmaTxBuffer>::from_view(view);
            let (_, buffer) = buf.split();
            core::assert!(buffer[..PREFILL].iter().all(|&b| b == 1));
            core::assert!(buffer[PREFILL..].iter().all(|&b| b == 2));
        });
    }

    #[test]
    fn test_dma_tx_stream_buf_exact_prefill_leaves_unused_descriptors_for_cpu() {
        with_tx_stream_buffer(|mut buf| {
            buf.push(&[0u8; CHUNK_SIZE * 2]);
            buf.prepare();

            let mut view = buf.into_view();
            core::assert_eq!(view.available_bytes(), CHUNK_SIZE * 2);
            core::assert_eq!(view.push_with(|slice| slice.len()), CHUNK_SIZE * 2);

            let buf = <DmaTxStreamBuf as DmaTxBuffer>::from_view(view);
            let (descriptors, _) = buf.split();
            core::assert_eq!(descriptors[0].len(), CHUNK_SIZE);
            core::assert_eq!(descriptors[1].len(), CHUNK_SIZE);
            core::assert!(matches!(descriptors[0].owner(), Owner::Dma));
            core::assert!(matches!(descriptors[1].owner(), Owner::Dma));
            core::assert!(matches!(descriptors[2].owner(), Owner::Dma));
            core::assert!(matches!(descriptors[3].owner(), Owner::Dma));
        });
    }

    #[test]
    fn test_dma_tx_stream_buf_partial_prefill_does_not_give_incomplete_chunk_to_dma() {
        with_tx_stream_buffer(|mut buf| {
            const PREFILL: usize = CHUNK_SIZE * 2 + 128;
            buf.push_with(|buffer| {
                buffer[..PREFILL].fill(1);
                PREFILL
            });
            buf.prepare();

            let (descriptors, _) = buf.split();
            core::assert_eq!(descriptors[0].len(), CHUNK_SIZE);
            core::assert_eq!(descriptors[1].len(), CHUNK_SIZE);
            core::assert!(matches!(descriptors[0].owner(), Owner::Dma));
            core::assert!(matches!(descriptors[1].owner(), Owner::Dma));
            core::assert!(matches!(descriptors[2].owner(), Owner::Cpu));
            core::assert!(matches!(descriptors[3].owner(), Owner::Cpu));
        });
    }

    #[test]
    fn test_dma_tx_stream_buf_reuse_starts_with_empty_prefill() {
        with_tx_stream_buffer(|mut buf| {
            core::assert_eq!(buf.push(&[1u8; BUFFER_SIZE]), BUFFER_SIZE);
            buf.prepare();

            let view = buf.into_view();
            let mut buf = <DmaTxStreamBuf as DmaTxBuffer>::from_view(view);

            // Pushing into a buffer returned by a transfer starts from an empty pre-fill.
            core::assert_eq!(buf.push(&[2u8; CHUNK_SIZE * 2]), CHUNK_SIZE * 2);
            buf.prepare();

            let (descriptors, buffer) = buf.split();
            core::assert!(buffer[..CHUNK_SIZE * 2].iter().all(|&b| b == 2));
            core::assert!(matches!(descriptors[0].owner(), Owner::Dma));
            core::assert!(matches!(descriptors[1].owner(), Owner::Dma));
            // Only the newly pushed bytes are handed to the DMA, not stale data.
            core::assert!(matches!(descriptors[2].owner(), Owner::Cpu));
            core::assert!(matches!(descriptors[3].owner(), Owner::Cpu));
        });
    }

    #[test]
    fn test_dma_bounce_buf_descriptors_and_prepare() {
        const TOTAL_SIZE: usize = 10240;
        const HALF_SIZE: usize = TOTAL_SIZE / 2;
        let (buffer, descriptors) = dma_buffer(TOTAL_SIZE, max_compatible_chunk_size(None));
        let mut buf = DmaBounceBuf::new(descriptors, buffer).unwrap();

        core::assert_eq!(buf.capacity(), TOTAL_SIZE);
        core::assert_eq!(buf.bounce_size(), HALF_SIZE);

        let prep = buf.prepare();
        core::assert_eq!(buf.out_eof_mode(), OutEofMode::MemoryRead);
        core::assert_eq!(prep.check_owner, Some(false));
        core::assert!(!prep.auto_write_back);

        let (descriptors, buffer) = buf.split();
        let used = &descriptors[..4];
        let mut expected_ptr = buffer.as_ptr();
        for (i, desc) in used.iter().enumerate() {
            core::assert_eq!(desc.next.cast_const(), &raw const used[(i + 1) % 4]);
            core::assert_eq!(desc.flags.suc_eof(), i == 1 || i == 3);
            core::assert_eq!(desc.buffer.cast_const(), expected_ptr);
            expected_ptr = expected_ptr.wrapping_add(desc.len());
        }
        core::assert_eq!(expected_ptr, buffer.as_ptr_range().end);
    }

    #[test]
    fn test_dma_bounce_buf_rejects_unaligned_half() {
        let (buffer, descriptors) = dma_buffer(64, 64);
        match DmaBounceBuf::new_with_min_burst(descriptors, buffer, BurstSize::Size64) {
            Err(DmaBufError::InvalidAlignment(DmaAlignmentError::Size)) => (),
            _ => core::panic!("expected InvalidAlignment(Size)"),
        }
    }

    #[test]
    fn test_dma_bounce_buf_fill_and_refill_parity() {
        const TOTAL_SIZE: usize = 128;
        const HALF_SIZE: usize = TOTAL_SIZE / 2;
        let (buffer, descriptors) = dma_buffer(TOTAL_SIZE, max_compatible_chunk_size(None));
        let mut buf = DmaBounceBuf::new(descriptors, buffer).unwrap();

        let mut next_fill = 0xAAu8;
        buf.fill_with(|half| {
            half.fill(next_fill);
            next_fill = 0xBB;
        });
        let (first, second) = buf.halves();
        core::assert!(first.iter().all(|&b| b == 0xAA));
        core::assert!(second.iter().all(|&b| b == 0xBB));

        let mut view = buf.into_view();
        core::assert_eq!(view.bounces(), 0);
        view.refill(&[0x11; HALF_SIZE]);
        view.refill(&[0x22; HALF_SIZE]);
        view.refill(&[0x33; HALF_SIZE]);
        core::assert_eq!(view.take_bounces(), 3);
        core::assert_eq!(view.bounces(), 0);

        view.refill(&[0x44; HALF_SIZE]);
        let buf = <DmaBounceBuf as DmaTxBuffer>::from_view(view);
        let (first, second) = buf.halves();
        core::assert!(first.iter().all(|&b| b == 0x33));
        core::assert!(second.iter().all(|&b| b == 0x44));
    }
}
