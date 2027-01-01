use core::{alloc::Layout, ptr::NonNull};

use esp_config::esp_config_int;
use rlsf::{GRANULARITY, Tlsf};

const MAX_ALLOCATION: usize = esp_config_int!(usize, "ESP_ALLOC_CONFIG_TLSF_MAX_ALLOCATION");

const SLLEN: usize = usize::BITS as usize;

// `Tlsf::allocate` searches for the allocation plus the block header, rounded up to
// `GRANULARITY`. It then rounds that size up to the start of the next second-level list, which can
// be up to `1 / SLLEN` larger. That list's first level must be below `FLLEN`.
const SEARCH_SIZE: usize = (MAX_ALLOCATION + GRANULARITY / 2).next_multiple_of(GRANULARITY);
const LIST_SIZE: usize =
    SEARCH_SIZE.next_multiple_of(1 << SEARCH_SIZE.ilog2().saturating_sub(SLLEN.ilog2()));
const FLLEN: usize = (LIST_SIZE.ilog2() - GRANULARITY.ilog2() + 1) as usize;

type Heap = Tlsf<'static, usize, usize, FLLEN, SLLEN>;

pub(crate) struct TlsfHeap {
    heap: Heap,
    pool: NonNull<[u8]>,
}

// SAFETY: `TlsfHeap` owns its `'static` backing pool and is only accessed
// through external synchronization (such as `NonReentrantMutex`).
unsafe impl Send for TlsfHeap {}

impl TlsfHeap {
    pub unsafe fn new(heap_bottom: *mut u8, size: usize) -> Self {
        let mut heap = Heap::new();

        let bottom = NonNull::new(heap_bottom).expect("heap_bottom must not be null");
        let block = NonNull::slice_from_raw_parts(bottom, size);
        let actual_size = unsafe {
            heap.insert_free_block_ptr(block)
                .expect("heap region is too small for TLSF metadata")
        };

        Self {
            heap,
            pool: NonNull::slice_from_raw_parts(bottom, actual_size.get()),
        }
    }

    pub fn size(&self) -> usize {
        self.pool.len()
    }

    pub fn used(&self) -> usize {
        let mut used = 0;
        for block in unsafe { self.heap.iter_blocks(self.pool) } {
            if block.is_occupied() {
                used += block.size();
            }
        }
        used
    }

    pub fn free(&self) -> usize {
        let mut free = 0;
        for block in unsafe { self.heap.iter_blocks(self.pool) } {
            if !block.is_occupied() {
                free += block.max_payload_size();
            }
        }
        free
    }

    pub fn allocate(&mut self, layout: Layout) -> Option<NonNull<u8>> {
        self.heap.allocate(layout)
    }

    pub(crate) unsafe fn try_deallocate(&mut self, ptr: NonNull<u8>, layout: Layout) -> bool {
        let addr = ptr.addr().get();
        let pool_start = self.pool.addr().get();
        if pool_start <= addr && addr < pool_start + self.pool.len() {
            unsafe { self.heap.deallocate(ptr, layout.align()) };
            true
        } else {
            false
        }
    }
}
