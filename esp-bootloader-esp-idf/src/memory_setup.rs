use core::ops::Range;

use crate::{IMAGE_HEADER_LEN, IMAGE_HEADER_MAGIC, IMAGE_MAX_SEGMENTS};

type Read = unsafe extern "C" fn(*mut (), u32) -> u32;
type Load = unsafe extern "C" fn(*mut (), u32, u32, u32);

// SAFETY: The HAL must supply callbacks and a context valid until this hook returns.
#[cfg(not(feature = "std"))]
#[unsafe(no_mangle)]
#[cfg_attr(target_arch = "riscv32", unsafe(link_section = ".init"))]
unsafe extern "C" fn __esp_bootloader_memory_setup(ctx: *mut (), read: Read, load: Load, app: u32) {
    unsafe extern "C" {
        static _rtc_fast_data_start: u8;
        static _rtc_fast_data_end: u8;
        static _rtc_slow_data_start: u8;
        static _rtc_slow_data_end: u8;
        static _psram_image_start: u8;
        static _psram_image_end: u8;
    }

    let fast = &raw const _rtc_fast_data_start as u32..&raw const _rtc_fast_data_end as u32;
    let slow = &raw const _rtc_slow_data_start as u32..&raw const _rtc_slow_data_end as u32;
    let psram = &raw const _psram_image_start as u32..&raw const _psram_image_end as u32;
    if !unsafe { load_image(ctx, read, load, app, fast, slow, psram) } {
        // Neither the panic handler nor an out-of-line spin hint is safe before PSRAM is ready.
        #[allow(clippy::empty_loop)]
        loop {}
    }
}

#[inline(always)]
unsafe fn load_image(
    ctx: *mut (),
    read: Read,
    load: Load,
    app: u32,
    mut fast: Range<u32>,
    mut slow: Range<u32>,
    mut psram: Range<u32>,
) -> bool {
    if fast.start >= fast.end && slow.start >= slow.end && psram.start >= psram.end {
        return true;
    }
    let (mut offset, overflow) = app.overflowing_add(IMAGE_HEADER_LEN);
    if overflow || app & 3 != 0 {
        return false;
    }
    let header = unsafe { read(ctx, app) };
    let mut remaining = (header >> 8) & 0xff;
    if header & 0xff != IMAGE_HEADER_MAGIC as u32 || remaining > IMAGE_MAX_SEGMENTS as u32 {
        return false;
    }

    while remaining != 0 {
        let (data, overflow) = offset.overflowing_add(8);
        if overflow {
            return false;
        }
        let dst = unsafe { read(ctx, offset) };
        let len = unsafe { read(ctx, offset.wrapping_add(4)) };
        let (next, flash_overflow) = data.overflowing_add(len);
        let (end, dst_overflow) = dst.overflowing_add(len);
        if flash_overflow || dst_overflow || (dst | len) & 3 != 0 {
            return false;
        }

        let segment = Segment { data, dst, end };
        unsafe {
            segment.load(ctx, load, &mut fast);
            segment.load(ctx, load, &mut slow);
            segment.load(ctx, load, &mut psram);
        }
        offset = next;
        remaining = remaining.wrapping_sub(1);
    }
    fast.start >= fast.end && slow.start >= slow.end && psram.start >= psram.end
}

struct Segment {
    data: u32,
    dst: u32,
    end: u32,
}

impl Segment {
    // The image tool can merge RTC text and data, or split data to align a flash segment.
    // Each piece must cover the next missing word. Duplicate bytes cannot fill a gap.
    #[inline(always)]
    unsafe fn load(&self, ctx: *mut (), load: Load, range: &mut Range<u32>) {
        let start = range.start;
        if start >= range.end || start < self.dst || start >= self.end {
            return;
        }
        // The linker pads the last word after the end symbol.
        let limit = range.end.wrapping_add(3) & !3;
        let end = if self.end < limit { self.end } else { limit };
        let src = self.data.wrapping_add(start.wrapping_sub(self.dst));
        unsafe { load(ctx, src, start, end.wrapping_sub(start)) };
        range.start = end;
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::vec::Vec;

    use super::*;

    const APP: u32 = 0x210000;

    #[derive(Default)]
    struct Image {
        words: Vec<u32>,
        reads: Vec<u32>,
        loads: Vec<(u32, u32, u32)>,
    }

    impl Image {
        fn setup(
            &mut self,
            app: u32,
            fast: Range<u32>,
            slow: Range<u32>,
            psram: Range<u32>,
        ) -> bool {
            unsafe extern "C" fn read(ctx: *mut (), offset: u32) -> u32 {
                let image = unsafe { &mut *ctx.cast::<Image>() };
                image.reads.push(offset);
                let index = offset.wrapping_sub(APP) / 4;
                image.words.get(index as usize).copied().unwrap_or_default()
            }

            unsafe extern "C" fn load(ctx: *mut (), src: u32, dst: u32, len: u32) {
                let image = unsafe { &mut *ctx.cast::<Image>() };
                image.loads.push((src, dst, len));
            }

            unsafe { load_image((&raw mut *self).cast(), read, load, app, fast, slow, psram) }
        }
    }

    #[test]
    fn only_requires_the_app_offset_for_nonempty_ranges() {
        let mut image = Image::default();
        assert!(image.setup(u32::MAX, 4..4, 0..0, 0..0));
        assert!(!image.setup(u32::MAX, 4..8, 0..0, 0..0));
        assert!(image.reads.is_empty());
        assert!(image.loads.is_empty());
    }

    #[test]
    fn clips_merged_segments_and_resumes_split_rtc_data() {
        let mut image = Image::default();
        image.words.extend([0x05e9, 0, 0, 0, 0, 0]);
        image.words.extend([0x48000020, 4, 0]);
        image.words.extend([0x1000, 8, 0, 0]);
        image.words.extend([0x40000020, 4, 0]);
        image.words.extend([0x1008, 8, 0, 0]);
        image.words.extend([0x2000, 12, 0, 0, 0]);
        assert!(image.setup(APP, 0x1004..0x100b, 0x2004..0x2005, 0x48000020..0x48000024));
        assert_eq!(
            image.loads,
            [
                (APP + 32, 0x48000020, 4),
                (APP + 48, 0x1004, 4),
                (APP + 72, 0x1008, 4),
                (APP + 92, 0x2004, 4),
            ]
        );
    }

    #[test]
    fn stops_before_a_segment_that_wraps_the_flash_offset() {
        let mut image = Image::default();
        image.words.extend([0x01e9, 0, 0, 0, 0, 0, 0, 0xffff_fffc]);
        assert!(!image.setup(APP, 0x1000..0x1008, 0..0, 0..0));
        assert!(image.loads.is_empty());
    }

    #[test]
    fn duplicate_words_do_not_count_towards_missing_data() {
        let mut image = Image::default();
        image
            .words
            .extend([0x02e9, 0, 0, 0, 0, 0, 0x1000, 4, 0, 0x1000, 4, 0]);
        assert!(!image.setup(APP, 0x1000..0x1008, 0..0, 0..0));
        assert_eq!(image.loads, [(APP + 32, 0x1000, 4)]);
    }
}
